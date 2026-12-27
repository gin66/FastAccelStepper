// test_33: Pico DMA fill source (pure logic, mock consumer).
// TDD for extras/doc/white_paper_pio_dma.md.

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "FastAccelStepper.h"
#include "pd_pico/pico_dma_fill.cpp"

static int test_passed = 0;
static int test_failed = 0;

static void test_result(const char* name, bool passed) {
  if (passed) {
    printf("PASS: %s\n", name);
    test_passed++;
  } else {
    printf("FAIL: %s\n", name);
    test_failed++;
  }
}

static struct pico_dma_fill_state st;
static uint32_t ring[PICO_DMA_RING_WORDS];
static uint16_t sign_bits[PICO_DMA_RING_WORDS];
static StepperQueueBase queues[PICO_DMA_NUM_STEPPERS];

static void setup() {
  memset(&st, 0, sizeof(st));
  memset(ring, 0, sizeof(ring));
  memset(sign_bits, 0, sizeof(sign_bits));
  memset(queues, 0, sizeof(queues));
  pico_dma_fill_init(&st, ring, sign_bits);
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
    queues[i].dirHighCountsUp = true;
    queues[i].max_speed_in_ticks = 80;
    pico_dma_fill_set_queue(&st, i, &queues[i]);
  }
  pico_dma_fill_reset(&st);
}

static void add_cmd(uint8_t idx, uint8_t steps, uint16_t ticks, bool count_up) {
  StepperQueueBase* q = &queues[idx];
  struct queue_entry* e = &q->entry[q->next_write_idx & QUEUE_LEN_MASK];
  e->steps = steps;
  e->ticks = ticks;
  e->countUp = count_up;
  e->hasSteps = steps > 0;
  e->toggle_dir = 0;
  e->dirPinState = (count_up == q->dirHighCountsUp);
  q->next_write_idx++;
  q->queue_end.pos += count_up ? (int32_t)steps : -(int32_t)steps;
  q->queue_end.dir = e->dirPinState;
  q->queue_end.count_up = count_up;
}

// ---------------------------------------------------------------------------
// Mock DMA consumer: walk the produced word stream and decode step timelines
// ---------------------------------------------------------------------------

struct Timeline {
  uint32_t rise[512];
  uint32_t fall[512];
  int rises;
  int falls;
};

static uint16_t step_bits_from_port(uint32_t port) {
  uint16_t m = 0;
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
    if (port & pico_dma_step_bit(i)) {
      m |= (uint16_t)(1u << i);
    }
  }
  return m;
}

// Decode words [from, to) starting at tick t0; returns end tick.
static uint32_t decode_words(struct pico_dma_fill_state* s, uint32_t from,
                             uint32_t to, uint32_t t0,
                             struct Timeline* tl) {
  uint32_t t = t0;
  uint16_t prev = 0;
  if (from != 0) {
    uint32_t pw = s->ring[(from - 1) & PICO_DMA_RING_MASK];
    prev = step_bits_from_port(pico_dma_word_port(pw));
  }
  for (uint32_t k = from; k < to; k++) {
    uint32_t w = s->ring[k & PICO_DMA_RING_MASK];
    uint16_t now = step_bits_from_port(pico_dma_word_port(w));
    uint16_t rising = (uint16_t)(now & ~prev);
    uint16_t falling = (uint16_t)(prev & ~now);
    for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
      if (rising & (1u << i)) {
        tl[i].rise[tl[i].rises++] = t;
      }
      if (falling & (1u << i)) {
        tl[i].fall[tl[i].falls++] = t;
      }
    }
    t += pico_dma_word_duration(w);
    prev = now;
  }
  return t;
}

static void test_single_step_encoding() {
  printf("Running: single step encoding\n");
  setup();
  add_cmd(0, 1, 80, true);
  pico_dma_fill_run(&st, 0, 0);

  bool ok = st.write_abs >= 2;
  uint32_t w0 = ring[0];
  uint32_t w1 = ring[1];
  uint32_t p0 = pico_dma_word_port(w0);
  uint32_t p1 = pico_dma_word_port(w1);

  printf("  write_abs=%" PRIu32 " w0=0x%08" PRIx32 " w1=0x%08" PRIx32 "\n",
         st.write_abs, w0, w1);

  // P=80, one stepper: rise word 40 ticks, fall word 40 ticks.
  ok = ok && pico_dma_word_duration(w0) == 40 &&
       pico_dma_word_duration(w1) == 40;
  // step bit 0, dir bit 1 (dir high counts up).
  ok = ok && p0 == 0x3 && p1 == 0x2;
  ok = ok && sign_bits[0] == 0x1 && sign_bits[1] == 0;
  ok = ok && st.write_tick >= PICO_DMA_HORIZON_TICKS;
  test_result("single step encoding", ok);
}

// ---------------------------------------------------------------------------
// 2. Even stagger: 10 steppers at 200 kHz (period 80), phases 0,8,...,72
// ---------------------------------------------------------------------------

static void test_even_stagger_10_steppers() {
  printf("Running: even stagger 10x80\n");
  setup();
  const int steps = 5;
  const uint16_t period = 80;
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
    uint16_t phase = (uint16_t)(i * 8);
    if (phase > 0) {
      // Leading pause sets the phase.
      add_cmd(i, 0, phase, true);
    }
    add_cmd(i, steps, period, true);
  }
  pico_dma_fill_run(&st, 0, 0);

  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  memset(tl, 0, sizeof(tl));
  decode_words(&st, 0, st.write_abs, 0, tl);

  bool ok = true;
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
    if (tl[i].rises != steps) {
      printf("  stepper %u rises=%d expected %d\n", i, tl[i].rises, steps);
      ok = false;
      continue;
    }
    for (int k = 0; k < steps; k++) {
      uint32_t expect = (uint32_t)i * 8u + (uint32_t)k * period;
      if (tl[i].rise[k] != expect) {
        printf("  stepper %u rise[%d]=%u expected %u\n", i, k,
               tl[i].rise[k], expect);
        ok = false;
      }
    }
    // High time is the gap to the next rise: 8 ticks.
    for (int k = 0; k < steps && k < tl[i].falls; k++) {
      uint32_t high = tl[i].fall[k] - tl[i].rise[k];
      if (high != 8) {
        printf("  stepper %u high[%d]=%u expected 8\n", i, k, high);
        ok = false;
      }
    }
  }
  test_result("even stagger 10x80", ok);
}

// ---------------------------------------------------------------------------
// 3. Horizon and 8-word lead: 255-step command, batch stops at H
// ---------------------------------------------------------------------------

static void test_horizon_batch_255() {
  printf("Running: horizon and 255-step batch\n");
  setup();
  add_cmd(0, 255, 80, true);
  pico_dma_fill_run(&st, 0, 0);

  bool ok = true;
  uint32_t lead = st.write_tick - st.pin_tick;
  if (lead > PICO_DMA_HORIZON_TICKS) {
    printf("  lead=%u > horizon\n", lead);
    ok = false;
  }
  // 51 full periods (4080 ticks) + a 16-tick split prefix.
  if (st.stepper[0].steps_left != 255 - 51 - 1) {
    printf("  steps_left=%u expected %u\n", st.stepper[0].steps_left,
           255 - 51 - 1);
    ok = false;
  }
  for (uint32_t k = 0; k < st.write_abs; k++) {
    uint32_t w = ring[k & PICO_DMA_RING_MASK];
    if (pico_dma_word_delta(w) > PICO_DMA_DELTA_MAX) {
      printf("  word %u delta=%u exceeds max\n", k, pico_dma_word_delta(w));
      ok = false;
      break;
    }
    if (pico_dma_word_duration(w) > PICO_DMA_MAX_WORD_TICKS) {
      printf("  word %u duration exceeds max\n", k);
      ok = false;
      break;
    }
  }
  test_result("horizon and 255-step batch", ok);
}

// ---------------------------------------------------------------------------
// 4. Rise cluster inserts a fall word
// ---------------------------------------------------------------------------

static void test_rise_cluster_fall() {
  printf("Running: rise cluster inserts fall word\n");
  setup();
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
    add_cmd(i, 1, 80, true);
  }
  pico_dma_fill_run(&st, 0, 0);

  bool ok = st.write_abs >= 2;
  uint32_t w0 = ring[0];
  uint32_t w1 = ring[1];
  uint16_t all = (uint16_t)((1u << PICO_DMA_NUM_STEPPERS) - 1u);
  // All 10 rise at tick 0, high until P/2 = 40, explicit fall at 40.
  ok = ok && pico_dma_word_duration(w0) == 40 &&
       pico_dma_word_duration(w1) == 40;
  ok = ok && step_bits_from_port(pico_dma_word_port(w0)) == all;
  ok = ok && sign_bits[0] == all;
  ok = ok && step_bits_from_port(pico_dma_word_port(w1)) == 0;
  ok = ok && sign_bits[1] == 0;
  test_result("rise cluster inserts fall word", ok);
}

// ---------------------------------------------------------------------------
// 5. Unequal periods: one-pattern advance, exact pulses
// ---------------------------------------------------------------------------

static void test_unequal_periods() {
  printf("Running: unequal periods 80 and 120\n");
  setup();
  add_cmd(0, 20, 80, true);
  add_cmd(1, 14, 120, true);
  pico_dma_fill_run(&st, 0, 0);

  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  memset(tl, 0, sizeof(tl));
  decode_words(&st, 0, st.write_abs, 0, tl);

  bool ok = tl[0].rises == 20 && tl[1].rises == 14;
  if (!ok) {
    printf("  rises: s0=%d (expect 20) s1=%d (expect 14)\n", tl[0].rises,
           tl[1].rises);
  }
  for (int k = 0; ok && k < 20; k++) {
    uint32_t expect = (uint32_t)k * 80u;
    if (tl[0].rise[k] != expect) {
      printf("  s0 rise[%d]=%u expected %u\n", k, tl[0].rise[k], expect);
      ok = false;
    }
  }
  for (int k = 0; ok && k < 14; k++) {
    uint32_t expect = (uint32_t)k * 120u;
    if (tl[1].rise[k] != expect) {
      printf("  s1 rise[%d]=%u expected %u\n", k, tl[1].rise[k], expect);
      ok = false;
    }
  }
  test_result("unequal periods 80 and 120", ok);
}

// ---------------------------------------------------------------------------
// 6. Same-period reload keeps phase; changed period starts at next_rise
// ---------------------------------------------------------------------------

static void test_same_period_reload() {
  printf("Running: same-period reload\n");
  setup();
  add_cmd(0, 40, 80, true);
  add_cmd(0, 20, 80, true);
  pico_dma_fill_run(&st, 0, 0);

  // Fill crossed the 4096-tick horizon; consume 40 words (~1600 ticks) and
  // refill so all 60 steps are written.
  static uint16_t mock_dma = 0, mock_pin = 0;
  mock_pin = 40;
  mock_dma = 40;
  pico_dma_fill_run(&st, mock_dma, mock_pin);

  bool ok = st.rises_emitted == 60;
  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  memset(tl, 0, sizeof(tl));
  decode_words(&st, 0, st.write_abs, 0, tl);
  ok = ok && tl[0].rises == 60;
  for (int k = 0; ok && k < 60; k++) {
    uint32_t expect = (uint32_t)k * 80u;
    if (tl[0].rise[k] != expect) {
      printf("  rise[%d]=%u expected %u\n", k, tl[0].rise[k], expect);
      ok = false;
    }
  }
  test_result("same-period reload", ok);
}

static void test_changed_period() {
  printf("Running: changed period rebuilds\n");
  setup();
  add_cmd(0, 2, 80, true);
  add_cmd(0, 2, 120, true);
  pico_dma_fill_run(&st, 0, 0);

  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  memset(tl, 0, sizeof(tl));
  decode_words(&st, 0, st.write_abs, 0, tl);
  bool ok = tl[0].rises == 4;
  uint32_t expect[4] = {0, 80, 160, 280};
  for (int k = 0; ok && k < 4; k++) {
    if (tl[0].rise[k] != expect[k]) {
      printf("  rise[%d]=%u expected %u\n", k, tl[0].rise[k], expect[k]);
      ok = false;
    }
  }
  test_result("changed period rebuilds", ok);
}

// ---------------------------------------------------------------------------
// 7. Maximum period / split words respect the 12-bit delta
// ---------------------------------------------------------------------------

static void test_max_delta_split() {
  printf("Running: max delta split\n");
  setup();
  add_cmd(0, 1, 65535, true);
  static uint32_t pin = 0;
  bool ok = true;
  for (int iter = 0; iter < 20; iter++) {
    pico_dma_fill_run(&st, (uint16_t)(pin & PICO_DMA_RING_MASK),
                      (uint16_t)(pin & PICO_DMA_RING_MASK));
    for (uint32_t k = 0; k < st.write_abs; k++) {
      uint32_t w = ring[k & PICO_DMA_RING_MASK];
      if (pico_dma_word_delta(w) > PICO_DMA_DELTA_MAX) {
        ok = false;
      }
    }
    if (st.write_abs > pin) {
      pin = st.write_abs;
    }
  }
  // Should have emitted the rise and fall chunks enough to cover P.
  ok = ok && st.rises_emitted == 1;
  test_result("max delta split", ok);
}

// ---------------------------------------------------------------------------
// 8. Batch stops at minimum steps_left, remaining stepper keeps phase
// ---------------------------------------------------------------------------

static void test_batch_min_steps() {
  printf("Running: batch stops at min steps_left\n");
  setup();
  add_cmd(0, 100, 80, true);
  add_cmd(1, 0, 8, true);
  add_cmd(1, 30, 80, true);
  pico_dma_fill_run(&st, 0, 0);

  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  memset(tl, 0, sizeof(tl));
  decode_words(&st, 0, st.write_abs, 0, tl);

  bool ok = tl[1].rises == 30;
  for (int k = 0; ok && k < 30; k++) {
    if (tl[1].rise[k] != (uint32_t)(k * 80 + 8)) {
      printf("  s1 rise[%d]=%u\n", k, tl[1].rise[k]);
      ok = false;
    }
  }
  // Stepper 0 continues with its phase preserved (multiples of 80).
  ok = ok && tl[0].rises > 30;
  for (int k = 0; ok && k < tl[0].rises; k++) {
    if (tl[0].rise[k] != (uint32_t)(k * 80)) {
      printf("  s0 rise[%d]=%u expected %u\n", k, tl[0].rise[k],
             (uint32_t)(k * 80));
      ok = false;
    }
  }
  test_result("batch stops at min steps_left", ok);
}

// ---------------------------------------------------------------------------
// 9. Free span keeps 8 words in front of the DMA index
// ---------------------------------------------------------------------------

static void test_free_span_lead() {
  printf("Running: free span 8-word lead\n");
  setup();
  // Period 10, one rise per tick: 10 one-tick words per period. Horizon
  // would allow 4096 words; the free span stops at 4096 - 8.
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
    if (i > 0) {
      add_cmd(i, 0, i, true);
    }
    add_cmd(i, 255, 10, true);
    add_cmd(i, 255, 10, true);
  }
  pico_dma_fill_run(&st, 0, 0);

  bool ok = st.write_abs == PICO_DMA_RING_WORDS - PICO_DMA_LEAD_WORDS;
  ok = ok && st.write_tick < PICO_DMA_HORIZON_TICKS;
  // One-tick words: delta == 0.
  for (uint32_t k = 0; ok && k < st.write_abs; k++) {
    uint32_t w = ring[k & PICO_DMA_RING_MASK];
    if (pico_dma_word_delta(w) != 0) {
      printf("  word %u delta=%u expected 0\n", k, pico_dma_word_delta(w));
      ok = false;
    }
  }
  test_result("free span 8-word lead", ok);
}

// ---------------------------------------------------------------------------
// 10. Direction change and getCurrentPosition
// ---------------------------------------------------------------------------

static void test_dir_change_and_position() {
  printf("Running: direction change and position\n");
  setup();
  add_cmd(0, 2, 80, true);
  add_cmd(0, 2, 80, false);
  pico_dma_fill_run(&st, 0, 0);

  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  memset(tl, 0, sizeof(tl));
  decode_words(&st, 0, st.write_abs, 0, tl);
  bool ok = tl[0].rises == 4;
  uint32_t expect[4] = {0, 80, 160, 240};
  for (int k = 0; ok && k < 4; k++) {
    if (tl[0].rise[k] != expect[k]) {
      printf("  rise[%d]=%u expected %u\n", k, tl[0].rise[k], expect[k]);
      ok = false;
    }
  }
  // Words 0,2 are up (dir bit high), words 4,6 are down (dir bit low).
  for (int k = 0; ok && k < 4; k++) {
    uint32_t w = ring[(k * 2) & PICO_DMA_RING_MASK];
    bool dir_high = (pico_dma_word_port(w) & pico_dma_dir_bit(0)) != 0;
    if (dir_high != (k < 2)) {
      printf("  step %d dir_high=%d\n", k, dir_high);
      ok = false;
    }
  }
  // Position: 0 at start, 2 after two up steps, back to 0 at the end.
  int32_t p0 = pico_dma_get_current_position(&st, 0, 0);
  int32_t p2 = pico_dma_get_current_position(&st, 0, 4);
  int32_t pend =
      pico_dma_get_current_position(&st, 0, (uint16_t)(st.write_abs & PICO_DMA_RING_MASK));
  if (p0 != 0 || p2 != 2 || pend != 0) {
    printf("  positions: start=%d mid=%d end=%d\n", p0, p2, pend);
    ok = false;
  }
  test_result("direction change and position", ok);
}

static void test_position_monotonic() {
  printf("Running: position monotonic and checkpoint walk\n");
  setup();
  const int steps = 10;
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
    uint16_t phase = (uint16_t)(i * 8);
    if (phase > 0) {
      add_cmd(i, 0, phase, true);
    }
    add_cmd(i, steps, 80, true);
  }
  pico_dma_fill_run(&st, 0, 0);

  bool ok = true;
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS && ok; i++) {
    int32_t prev = pico_dma_get_current_position(&st, i, 0);
    if (prev != 0) {
      printf("  s%u start pos=%d\n", i, prev);
      ok = false;
      break;
    }
    for (uint32_t w = 1; w <= st.write_abs; w++) {
      int32_t pos = pico_dma_get_current_position(
          &st, i, (uint16_t)(w & PICO_DMA_RING_MASK));
      if (pos < prev || pos > steps) {
        printf("  s%u word %u pos=%d prev=%d\n", i, w, pos, prev);
        ok = false;
        break;
      }
      prev = pos;
    }
    if (ok && prev != steps) {
      printf("  s%u end pos=%d expected %d\n", i, prev, steps);
      ok = false;
    }
  }
  test_result("position monotonic and checkpoint walk", ok);
}

// ---------------------------------------------------------------------------
// 11. Idle, steps == 0, reset
// ---------------------------------------------------------------------------

static void test_idle_and_reset() {
  printf("Running: idle, steps == 0, reset\n");
  setup();
  add_cmd(0, 0, 500, true);
  pico_dma_fill_run(&st, 0, 0);
  bool ok = st.rises_emitted == 0;
  ok = ok && !pico_dma_is_running(&st, 0);
  ok = ok && st.write_tick >= PICO_DMA_HORIZON_TICKS;
  for (uint32_t k = 0; ok && k < st.write_abs; k++) {
    uint32_t w = ring[k & PICO_DMA_RING_MASK];
    if (step_bits_from_port(pico_dma_word_port(w)) != 0 || sign_bits[k] != 0) {
      ok = false;
    }
  }
  // A pause then a step: the pause delays the first rise by 500 ticks.
  setup();
  add_cmd(0, 0, 500, true);
  add_cmd(0, 1, 80, true);
  pico_dma_fill_run(&st, 0, 0);
  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  memset(tl, 0, sizeof(tl));
  decode_words(&st, 0, st.write_abs, 0, tl);
  ok = ok && tl[0].rises == 1 && tl[0].rise[0] == 500;

  pico_dma_fill_reset(&st);
  ok = ok && st.write_abs == 0 && st.write_tick == 0 &&
       st.rises_emitted == 0 && st.pattern_count == 0;
  test_result("idle, steps == 0, reset", ok);
}

int main() {
  test_single_step_encoding();
  test_even_stagger_10_steppers();
  test_horizon_batch_255();
  test_rise_cluster_fall();
  test_unequal_periods();
  test_same_period_reload();
  test_changed_period();
  test_max_delta_split();
  test_batch_min_steps();
  test_free_span_lead();
  test_dir_change_and_position();
  test_position_monotonic();
  test_idle_and_reset();
  printf("\nTotal: %d  Passed: %d  Failed: %d\n", test_passed + test_failed,
         test_passed, test_failed);
  return test_failed ? 1 : 0;
}
