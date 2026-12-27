#include "fas_queue/stepper_queue.h"

#if defined(SUPPORT_RP_PICO_DMA)

#include <pico/stdlib.h>
#include <pico/time.h>

#include <hardware/clocks.h>
#include <hardware/dma.h>
#include <hardware/gpio.h>
#include <hardware/pio.h>
#include <hardware/sync.h>

#if defined(__FREERTOS)
#include <FreeRTOS.h>
#include <task.h>
#endif

#include <string.h>

#include "pd_pico/pico_dma_constants.h"
#include "pd_pico/pico_dma_fill.h"
#include "pd_pico/pico_dma_pio.h"

#define PICO_DMA_FILL_INTERVAL_US 100
#define PICO_DMA_ENGINE_TASK_MS 4

static uint32_t g_ring[PICO_DMA_RING_WORDS]
    __attribute__((aligned(PICO_DMA_RING_WORDS * sizeof(uint32_t))));
static uint16_t g_sign[PICO_DMA_RING_WORDS];
static struct pico_dma_fill_state g_fill;

static PIO g_pio = NULL;
static uint g_sm = 0;
static int8_t g_window_base = -1;
static int g_dma_ch0 = -1;
static int g_dma_ch1 = -1;
static bool g_hw_installed = false;
static bool g_armed = false;
static uint8_t g_allocated_count = 0;

static repeating_timer_t g_fill_timer;
#if !defined(__FREERTOS)
static repeating_timer_t g_stepper_timer;
#endif

static uint16_t hw_dma_ring_index() {
#if PICO_RP2040
  for (uint i = 0; i < 2; i++) {
    int ch = (i == 0) ? g_dma_ch0 : g_dma_ch1;
    if (ch < 0) {
      continue;
    }
    dma_channel_hw_t* hw = dma_channel_hw_addr(ch);
    if (hw->ctrl_trig & DMA_CH0_CTRL_TRIG_BUSY_BITS) {
      uint32_t tc = hw->transfer_count;
      return (uint16_t)(((uint32_t)PICO_DMA_RING_WORDS - tc) &
                        PICO_DMA_RING_MASK);
    }
  }
  return 0;
#else
  if (g_dma_ch0 < 0) {
    return 0;
  }
  uint32_t addr = dma_channel_hw_addr(g_dma_ch0)->read_addr;
  return (uint16_t)((addr >> 2) & PICO_DMA_RING_MASK);
#endif
}

static uint16_t hw_pin_ring_index(uint16_t dma_idx) {
  uint32_t fifo = pio_sm_get_tx_fifo_level(g_pio, g_sm);
  bool stalled =
      (pio_sm_get_pc(g_pio, g_sm) == PICO_DMA_PIO_WRAP_TARGET) &&
      pio_sm_is_tx_fifo_empty(g_pio, g_sm);
  uint32_t sub = fifo + (stalled ? 0u : 1u);
  return (uint16_t)(((uint32_t)dma_idx - sub) & PICO_DMA_RING_MASK);
}

static void dma_configure_idle() {
  dma_channel_config c = dma_channel_get_default_config(g_dma_ch0);
  channel_config_set_read_increment(&c, true);
  channel_config_set_write_increment(&c, false);
  channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
  channel_config_set_ring(&c, false, PICO_DMA_RING_BYTES_BITS);
  channel_config_set_dreq(&c, pio_get_dreq(g_pio, g_sm, true));
#if PICO_RP2040
  channel_config_set_chain_to(&c, g_dma_ch1);
  dma_channel_configure(g_dma_ch0, &c, &g_pio->txf[g_sm], g_ring,
                        PICO_DMA_RING_WORDS, false);

  dma_channel_config c1 = dma_channel_get_default_config(g_dma_ch1);
  channel_config_set_read_increment(&c1, true);
  channel_config_set_write_increment(&c1, false);
  channel_config_set_transfer_data_size(&c1, DMA_SIZE_32);
  channel_config_set_ring(&c1, false, PICO_DMA_RING_BYTES_BITS);
  channel_config_set_dreq(&c1, pio_get_dreq(g_pio, g_sm, true));
  channel_config_set_chain_to(&c1, g_dma_ch0);
  dma_channel_configure(g_dma_ch1, &c1, &g_pio->txf[g_sm], g_ring,
                        PICO_DMA_RING_WORDS, false);
#else
  dma_channel_configure(g_dma_ch0, &c, &g_pio->txf[g_sm], g_ring,
                        dma_encode_endless_transfer_count(), false);
#endif
}

static void dma_abort_all() {
#if PICO_RP2040
  if (g_dma_ch0 >= 0) {
    dma_channel_abort(g_dma_ch0);
  }
  if (g_dma_ch1 >= 0) {
    dma_channel_abort(g_dma_ch1);
  }
#else
  // RP2350-E5: clear enable on the channel and any chained channel before
  // aborting.
  if (g_dma_ch0 >= 0) {
    dma_hw->ch[g_dma_ch0].al1_ctrl &= ~DMA_CH0_CTRL_TRIG_EN_BITS;
    dma_channel_abort(g_dma_ch0);
  }
#endif
}

static void arm_stream() {
  pio_sm_set_enabled(g_pio, g_sm, false);
  pio_sm_clear_fifos(g_pio, g_sm);
  pio_sm_restart(g_pio, g_sm);
  pio_sm_exec(g_pio, g_sm, pio_encode_jmp(PICO_DMA_PIO_WRAP_TARGET));
  dma_configure_idle();
  dma_channel_start(g_dma_ch0);
  pio_sm_set_enabled(g_pio, g_sm, true);
  g_armed = true;
}

static void stop_stream_underrun() {
  // DMA has overtaken the writer. Continuing lets the DMA walk the ring and
  // replay old words while the fill ISR starves the USB IRQ. Stop the stream
  // and clear the state instead of leaving the board unresponsive.
  pio_sm_set_enabled(g_pio, g_sm, false);
  dma_abort_all();
  pio_sm_clear_fifos(g_pio, g_sm);
  pico_dma_pio_set_pins_low(g_pio, g_sm, (uint)g_window_base);
  pio_sm_restart(g_pio, g_sm);
  pio_sm_exec(g_pio, g_sm, pio_encode_jmp(PICO_DMA_PIO_WRAP_TARGET));
  g_armed = false;
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
    pico_dma_fill_set_queue(&g_fill, i, NULL);
  }
  pico_dma_fill_reset(&g_fill);
}

static void fill_tick() {
  if (!g_armed) {
    return;
  }
  uint16_t dma_idx = hw_dma_ring_index();
  uint16_t pin_idx = hw_pin_ring_index(dma_idx);
  pico_dma_fill_run_min_lead(&g_fill, dma_idx, pin_idx,
                             PICO_DMA_MIN_FILL_WORDS);
  if (g_fill.dma_abs > g_fill.write_abs) {
    stop_stream_underrun();
    return;
  }
  uint16_t cur_pin = (uint16_t)(g_fill.pin_abs & PICO_DMA_RING_MASK);
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
    if (g_fill.queue[i] == NULL || !g_fill.queue_enabled[i]) {
      continue;
    }
    if (!pico_dma_is_running_idx(&g_fill, i, cur_pin)) {
      pico_dma_fill_set_queue_enabled(&g_fill, i, false);
    }
  }
}

static bool fill_timer_callback(repeating_timer_t* timer) {
  (void)timer;
  uint32_t save = save_and_disable_interrupts();
  fill_tick();
  restore_interrupts(save);
  return true;
}

static bool clock_divider(uint32_t* div_int, uint8_t* div_frac8) {
  uint32_t sys_clk = clock_get_hz(clk_sys);
  return pico_dma_pio_clkdiv(sys_clk, div_int, div_frac8);
}

static void unlink_all_queues() {
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
    pico_dma_fill_set_queue(&g_fill, i, NULL);
  }
}

static bool install_hardware(uint8_t out_base) {
  uint32_t div_int = 0;
  uint8_t div_frac8 = 0;
  if (!clock_divider(&div_int, &div_frac8)) {
    return false;
  }

  for (uint8_t pi = 0; pi < NUM_PIOS; pi++) {
    PIO pio = pio_get_instance(pi);
    uint gpio_base = pio_get_gpio_base(pio);
    uint pin_base = out_base;
    if (pin_base < gpio_base ||
        pin_base + PICO_DMA_PORT_BITS > gpio_base + 32) {
      continue;
    }
    uint sm = NUM_PIO_STATE_MACHINES;
    for (uint s = 0; s < NUM_PIO_STATE_MACHINES; s++) {
      if (!pio_sm_is_claimed(pio, s)) {
        sm = s;
        break;
      }
    }
    if (sm >= NUM_PIO_STATE_MACHINES) {
      continue;
    }

    uint16_t code[PICO_DMA_PIO_PROGRAM_LENGTH];
    pico_dma_pio_build_program(code);
    pio_program_t prog = {};
    prog.instructions = code;
    prog.length = PICO_DMA_PIO_PROGRAM_LENGTH;
    prog.origin = 0;
    prog.pio_version = 0;
#if PICO_PIO_VERSION > 0
    prog.used_gpio_ranges = 0;
#endif
    if (!pio_can_add_program_at_offset(pio, &prog, 0)) {
      continue;
    }

    pio_sm_claim(pio, sm);

    int ch0 = dma_claim_unused_channel(false);
    if (ch0 < 0) {
      pio_sm_unclaim(pio, sm);
      continue;
    }
    int ch1 = -1;
#if PICO_RP2040
    ch1 = dma_claim_unused_channel(false);
    if (ch1 < 0) {
      dma_channel_unclaim(ch0);
      pio_sm_unclaim(pio, sm);
      continue;
    }
#endif

    if (!pico_dma_pio_load(pio, sm, out_base, div_int, div_frac8)) {
      dma_channel_unclaim(ch0);
#if PICO_RP2040
      dma_channel_unclaim(ch1);
#endif
      pio_sm_unclaim(pio, sm);
      continue;
    }
    pico_dma_pio_configure_pins(pio, sm, out_base);

    g_pio = pio;
    g_sm = sm;
    g_dma_ch0 = ch0;
    g_dma_ch1 = ch1;
    dma_configure_idle();
    g_hw_installed = true;
    g_window_base = (int8_t)out_base;
    return true;
  }
  return false;
}

void StepperQueue::init(uint8_t queue_num, uint8_t step_pin) {
  _index = queue_num;
  _step_pin = step_pin;
}

bool StepperQueue::isValidStepPin(uint8_t step_pin) {
#if PICO_RP2350
  return step_pin < 48;
#else
  return step_pin < 32;
#endif
}

bool StepperQueue::isReadyForCommands() const { return true; }

static bool real_dir_pin(const StepperQueue* q) {
  return (q->dirPin != PIN_UNDEFINED) && ((q->dirPin & PIN_EXTERNAL_FLAG) == 0);
}

void StepperQueue::attachDirPinToStatemachine() {
  if (!real_dir_pin(this) || !g_hw_installed) {
    return;
  }
  if (dirPin != (uint8_t)(_step_pin + 1)) {
    return;
  }
  pio_gpio_init(g_pio, dirPin);
  if (!g_armed) {
    uint64_t bit = (uint64_t)1u << dirPin;
    bool high = dir_gpio_valid ? dir_gpio_high : dirHighCountsUp;
    pio_sm_set_pins_with_mask64(g_pio, g_sm, high ? bit : 0, bit);
    dir_gpio_high = high;
    dir_gpio_valid = true;
  }
}

void StepperQueue::setDirPinState(bool high) {
  if (!real_dir_pin(this)) {
    return;
  }
  dir_gpio_high = high;
  dir_gpio_valid = true;
  if (!g_hw_installed || g_armed) {
    return;
  }
  if (dirPin != (uint8_t)(_step_pin + 1)) {
    return;
  }
  uint64_t bit = (uint64_t)1u << dirPin;
  pio_sm_set_pins_with_mask64(g_pio, g_sm, high ? bit : 0, bit);
}

void StepperQueue::connect() {
  if (!g_hw_installed) {
    return;
  }
  pio_gpio_init(g_pio, _step_pin);
  attachDirPinToStatemachine();
}

void StepperQueue::disconnect() {
  gpio_init(_step_pin);
  if (real_dir_pin(this)) {
    gpio_init(dirPin);
  }
}

AqeResultCode StepperQueue::addDirChangePauseToQueue(
    const struct stepper_command_s* cmd, bool start,
    uint16_t dir_change_delay_ticks) {
  if (cmd->steps == 0) {
    return AQE_OK;
  }
  uint16_t after_delay = dir_change_delay_ticks;
#if defined(AFTER_DIR_CHANGE_DELAY_TICKS)
  after_delay = fas_max(after_delay, (uint16_t)AFTER_DIR_CHANGE_DELAY_TICKS(this));
#endif
  if (after_delay == 0) {
    return AQE_OK;
  }
  after_delay = fas_max(after_delay, (uint16_t)MIN_CMD_TICKS);
  if (queueEntries() >= QUEUE_LEN - 1) {
    return AQE_DIR_PIN_IS_BUSY;
  }
  struct stepper_command_s pause_cmd = {
      .ticks = after_delay, .steps = 0, .count_up = cmd->count_up};
  AqeResultCode res = addQueueEntry(&pause_cmd, start);
  if (res != AQE_OK) {
    return res;
  }
  _injected_pause_ticks = pause_cmd.ticks;
  return AQE_DIR_CHANGE_PAUSE_INJECTED;
}

static void link_queue(StepperQueue* q) {
  if (g_fill.queue[q->_index] != q) {
    pico_dma_fill_set_queue(&g_fill, q->_index, q);
  } else {
    pico_dma_fill_set_queue_enabled(&g_fill, q->_index, true);
  }
}

static void enable_queue(StepperQueue* q) {
  link_queue(q);
  pico_dma_fill_set_queue_enabled(&g_fill, q->_index, true);
}

static void start_one_locked(StepperQueue* q) {
  enable_queue(q);
  if (!g_armed) {
    pico_dma_fill_reset(&g_fill);
    pico_dma_fill_run_min_lead(&g_fill, 0, 0, PICO_DMA_MIN_FILL_WORDS);
    arm_stream();
  } else {
    uint16_t dma_idx = hw_dma_ring_index();
    uint16_t pin_idx = hw_pin_ring_index(dma_idx);
    pico_dma_fill_run_min_lead(
        &g_fill, dma_idx, pin_idx, PICO_DMA_MIN_FILL_WORDS);
  }
}

void StepperQueue::startQueue() {
  if (_step_pin == PIN_UNDEFINED) {
    return;
  }
  uint32_t save = save_and_disable_interrupts();
  _isActive = true;
  start_one_locked(this);
  restore_interrupts(save);
}

void StepperQueue::forceStop() {
  uint32_t save = save_and_disable_interrupts();
  _isActive = false;
  read_idx = next_write_idx;
#if defined(SUPPORT_PAUSE_CMD_COUNTING)
  clear_pause_stats();
#endif

  bool other_running = false;
  if (g_armed) {
    uint16_t dma_idx = hw_dma_ring_index();
    uint16_t pin_idx = hw_pin_ring_index(dma_idx);
    for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
      if (i != _index &&
          pico_dma_is_running_idx(&g_fill, i, pin_idx)) {
        other_running = true;
        break;
      }
    }
  }

  if (!other_running) {
    if (g_armed) {
      pio_sm_set_enabled(g_pio, g_sm, false);
      dma_abort_all();
      pio_sm_clear_fifos(g_pio, g_sm);
      pico_dma_pio_set_pins_low(g_pio, g_sm, (uint)g_window_base);
      pio_sm_restart(g_pio, g_sm);
      pio_sm_exec(g_pio, g_sm, pio_encode_jmp(PICO_DMA_PIO_WRAP_TARGET));
      g_armed = false;
    }
    unlink_all_queues();
    pico_dma_fill_reset(&g_fill);
  } else {
    pico_dma_stop_stepper(&g_fill, _index);
    pico_dma_fill_set_queue_enabled(&g_fill, _index, false);
    uint16_t dma_idx = hw_dma_ring_index();
    uint16_t pin_idx = hw_pin_ring_index(dma_idx);
    pico_dma_fill_run_min_lead(
        &g_fill, dma_idx, pin_idx, PICO_DMA_MIN_FILL_WORDS);
  }
  restore_interrupts(save);
}



bool StepperQueue::isRunning() const {
  if (!g_armed || !g_hw_installed) {
    return false;
  }
  uint32_t save = save_and_disable_interrupts();
  uint16_t dma_idx = hw_dma_ring_index();
  uint16_t pin_idx = hw_pin_ring_index(dma_idx);
  bool running = pico_dma_is_running_idx(&g_fill, _index, pin_idx);
  if (!running && g_fill.queue_enabled[_index]) {
    pico_dma_fill_set_queue_enabled(&g_fill, _index, false);
  }
  restore_interrupts(save);
  return running;
}

int32_t StepperQueue::getCurrentPosition() const {
  if (!g_armed || !g_hw_installed) {
    return queue_end.pos;
  }
  uint32_t save = save_and_disable_interrupts();
  bool running = false;
  uint16_t dma_idx = hw_dma_ring_index();
  uint16_t pin_idx = hw_pin_ring_index(dma_idx);
  if (g_fill.queue[_index] != NULL) {
    running = pico_dma_is_running_idx(&g_fill, _index, pin_idx);
  }
  int32_t pos;
  if (!running) {
    pos = queue_end.pos;
  } else {
    pos = pico_dma_get_current_position(&g_fill, _index, pin_idx);
  }
  restore_interrupts(save);
  return pos;
}

StepperQueue* StepperQueue::tryAllocateQueue(FastAccelStepperEngine* engine,
                                             uint8_t step_pin) {
  (void)engine;
  if (!isValidStepPin(step_pin) || g_allocated_count >= MAX_STEPPER) {
    return nullptr;
  }

  StepperQueue* q = nullptr;
  uint8_t slot = 0;
  for (uint8_t i = 0; i < MAX_STEPPER; i++) {
    if (fas_queue[i]._step_pin == PIN_UNDEFINED) {
      q = &fas_queue[i];
      slot = i;
      break;
    }
  }
  if (q == nullptr) {
    return nullptr;
  }

  if (!g_hw_installed) {
    if (slot != 0) {
      return nullptr;
    }
    if (!install_hardware(step_pin)) {
      return nullptr;
    }
  } else {
    if (g_window_base < 0 ||
        step_pin != (uint8_t)(g_window_base + 2u * slot)) {
      return nullptr;
    }
  }

  q->_initVars();
  q->init(slot, step_pin);
  q->connect();
  g_allocated_count++;
  return q;
}

#if defined(__FREERTOS)
void StepperTask(void* parameter) {
  FastAccelStepperEngine* engine =
      static_cast<FastAccelStepperEngine*>(parameter);
  while (true) {
    engine->manageSteppers();
    const TickType_t delay_time =
        (engine->_task_rate() + portTICK_PERIOD_MS - 1) / portTICK_PERIOD_MS;
    vTaskDelay(delay_time);
  }
}
#else
static bool stepper_timer_callback(repeating_timer_t* timer) {
  static_cast<FastAccelStepperEngine*>(timer->user_data)->manageSteppers();
  return true;
}
#endif

void fas_init_engine(FastAccelStepperEngine* engine) {
  for (uint8_t i = 0; i < NUM_QUEUES; i++) {
    fas_queue[i]._step_pin = PIN_UNDEFINED;
    fas_queue[i]._isActive = false;
  }
  g_pio = NULL;
  g_sm = 0;
  g_window_base = -1;
  g_dma_ch0 = -1;
  g_dma_ch1 = -1;
  g_hw_installed = false;
  g_armed = false;
  g_allocated_count = 0;

  memset(g_ring, 0, sizeof(g_ring));
  memset(g_sign, 0, sizeof(g_sign));
  pico_dma_fill_init(&g_fill, g_ring, g_sign);

  engine->task_rate(PICO_DMA_ENGINE_TASK_MS);
#if defined(__FREERTOS)
#define STACK_SIZE 3000
#define PRIORITY (configMAX_PRIORITIES - 1)
  xTaskCreate(StepperTask, "StepperTask", STACK_SIZE, engine, PRIORITY, NULL);
#else
  add_repeating_timer_us(-(int64_t)engine->_task_rate() * 1000,
                         stepper_timer_callback, engine, &g_stepper_timer);
#endif
  add_repeating_timer_us(-PICO_DMA_FILL_INTERVAL_US, fill_timer_callback, NULL,
                         &g_fill_timer);
}

AqeResultCode FastAccelStepperEngine::_syncStart(
    FastAccelStepper** const nonNullSteppers, uint8_t cnt) {
  uint32_t save = save_and_disable_interrupts();
  bool was_armed = g_armed;
  for (uint8_t i = 0; i < cnt; i++) {
    StepperQueue* q = nonNullSteppers[i]->_queue();
    if (q != nullptr && !q->ignore_commands) {
      enable_queue(q);
    }
  }
  if (!was_armed) {
    pico_dma_fill_reset(&g_fill);
    pico_dma_fill_run_min_lead(&g_fill, 0, 0, PICO_DMA_MIN_FILL_WORDS);
    arm_stream();
  } else {
    uint16_t dma_idx = hw_dma_ring_index();
    uint16_t pin_idx = hw_pin_ring_index(dma_idx);
    pico_dma_fill_run_min_lead(
        &g_fill, dma_idx, pin_idx, PICO_DMA_MIN_FILL_WORDS);
  }
  AqeResultCode rc = AqeResultCode::OK;
  for (uint8_t i = 0; i < cnt; i++) {
    AqeResultCode e = nonNullSteppers[i]->addQueueEntry(NULL, true);
    if (rc == AqeResultCode::OK && e != AqeResultCode::OK) {
      rc = e;
    }
  }
  restore_interrupts(save);
  return rc;
}

#endif  // defined(SUPPORT_RP_PICO_DMA)
