// test_33: Pico DMA fill source.
// The consumer is a word decoder plus the playhead indices passed to
// pico_dma_fill_run. It is not a DMA, FIFO, or PIO model.
// Contracts follow the 10-stepper port layout in pico_dma_constants.h.

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#define SUPPORT_RP_PICO_DMA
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

static void load_phased(uint8_t n, uint16_t phase_step, uint8_t steps,
                        uint8_t steps2, uint16_t period) {
  for (uint8_t i = 0; i < n; i++) {
    uint16_t phase = (uint16_t)(i * phase_step);
    if (phase > 0) {
      add_cmd(i, 0, phase, true);
    }
    add_cmd(i, steps, period, true);
    if (steps2 > 0) {
      add_cmd(i, steps2, period, true);
    }
  }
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

static bool decode_overflow = false;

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
        if (tl[i].rises >= 512) {
          decode_overflow = true;
        } else {
          tl[i].rise[tl[i].rises++] = t;
        }
      }
      if (falling & (1u << i)) {
        if (tl[i].falls >= 512) {
          decode_overflow = true;
        } else {
          tl[i].fall[tl[i].falls++] = t;
        }
      }
    }
    t += pico_dma_word_duration(w);
    prev = now;
  }
  return t;
}

// Decode [0, write_abs) and require the duration sum to match write_tick.
static bool decode_all(struct Timeline* tl) {
  memset(tl, 0, sizeof(struct Timeline) * PICO_DMA_NUM_STEPPERS);
  decode_overflow = false;
  uint32_t end = decode_words(&st, 0, st.write_abs, 0, tl);
  if (decode_overflow) {
    printf("  timeline overflow\n");
    return false;
  }
  if (end != st.write_tick) {
    printf("  decoded %" PRIu32 " ticks, write_tick %" PRIu32 "\n", end,
           st.write_tick);
    return false;
  }
  return true;
}

static bool expect_rises(const struct Timeline* tl, int n, uint32_t period,
                         uint32_t phase, const char* tag) {
  if (tl->rises != n) {
    printf("  %s rises=%d expected %d\n", tag, tl->rises, n);
    return false;
  }
  for (int k = 0; k < n; k++) {
    uint32_t expect = phase + (uint32_t)k * period;
    if (tl->rise[k] != expect) {
      printf("  %s rise[%d]=%" PRIu32 " expected %" PRIu32 "\n", tag, k,
             tl->rise[k], expect);
      return false;
    }
  }
  return true;
}

static bool expect_uniform_high(const struct Timeline* tl, int n,
                                uint32_t high, const char* tag) {
  if (tl->falls != n) {
    printf("  %s falls=%d expected %d\n", tag, tl->falls, n);
    return false;
  }
  for (int k = 0; k < n; k++) {
    uint32_t got = tl->fall[k] - tl->rise[k];
    if (got != high) {
      printf("  %s high[%d]=%" PRIu32 " expected %" PRIu32 "\n", tag, k, got,
             high);
      return false;
    }
  }
  return true;
}

static bool dense_word_ok(uint32_t abs_i) {
  uint32_t w = ring[abs_i & PICO_DMA_RING_MASK];
  uint8_t s = (uint8_t)(abs_i % PICO_DMA_NUM_STEPPERS);
  uint32_t port = pico_dma_word_port(w);
  if (pico_dma_word_duration(w) != 1) {
    return false;
  }
  if (step_bits_from_port(port) != (uint16_t)(1u << s)) {
    return false;
  }
  if (sign_bits[abs_i & PICO_DMA_RING_MASK] != (uint16_t)(1u << s)) {
    return false;
  }
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
    if ((port & pico_dma_dir_bit(i)) == 0) {
      return false;
    }
  }
  return true;
}

static bool load_dense_and_fill() {
  setup();
  load_phased(PICO_DMA_NUM_STEPPERS, 1, 255, 255, 10);
  pico_dma_fill_run(&st, 0, 0);
  uint32_t cap = PICO_DMA_RING_WORDS - PICO_DMA_LEAD_WORDS;
  if (st.write_abs != cap || st.write_tick != cap) {
    printf("  dense fill abs=%" PRIu32 " tick=%" PRIu32 " expected %" PRIu32
           "\n",
           st.write_abs, st.write_tick, cap);
    return false;
  }
  return true;
}

// Advance the playhead to the write head until write_tick reaches min_tick.
// Used for pulses longer than one horizon. The ring is not wrapped.
static bool fill_to_tick(uint32_t min_tick) {
  uint32_t prev_abs = 0xffffffffu;
  for (int iter = 0; iter < 64; iter++) {
    if (st.write_abs > 256) {
      printf("  fill exceeded 256 words before tick %" PRIu32 "\n", min_tick);
      return false;
    }
    uint16_t idx = (uint16_t)(st.write_abs & PICO_DMA_RING_MASK);
    pico_dma_fill_run(&st, idx, idx);
    if (st.write_tick >= min_tick) {
      return true;
    }
    if (st.write_abs == prev_abs) {
      return false;
    }
    prev_abs = st.write_abs;
  }
  return false;
}

static bool level_holds(uint8_t stepper, uint32_t t0, uint32_t t1, bool high) {
  if (st.write_tick < t1) {
    printf("  stream ends at %" PRIu32 " before %" PRIu32 "\n", st.write_tick,
           t1);
    return false;
  }
  uint32_t t = 0;
  for (uint32_t k = 0; k < st.write_abs; k++) {
    uint32_t d = pico_dma_word_duration(ring[k & PICO_DMA_RING_MASK]);
    if (t < t1 && (t + d) > t0) {
      bool bit = (pico_dma_word_port(ring[k & PICO_DMA_RING_MASK]) &
                  pico_dma_step_bit(stepper)) != 0;
      if (bit != high) {
        printf("  t=%" PRIu32 " stepper %u level %d expected %d\n", t, stepper,
               bit, high);
        return false;
      }
    }
    t += d;
    if (t >= t1) {
      return true;
    }
  }
  return false;
}

static bool boundary_at(uint32_t tick) {
  uint32_t t = 0;
  for (uint32_t k = 0; k < st.write_abs; k++) {
    if (t == tick) {
      return true;
    }
    uint32_t d = pico_dma_word_duration(ring[k & PICO_DMA_RING_MASK]);
    if (d > PICO_DMA_MAX_WORD_TICKS) {
      return false;
    }
    t += d;
    if (t > tick) {
      return false;
    }
  }
  return t == tick;
}

// One step of `period` ticks: rise at 0, fall at period/2, fragments sum
// back to `period`, and no word is longer than the 12-bit delta.
static bool expect_one_pulse(uint16_t period) {
  setup();
  add_cmd(0, 1, period, true);
  if (!fill_to_tick(period)) {
    printf("  period %u stopped at tick %" PRIu32 " abs %" PRIu32 "\n", period,
           st.write_tick, st.write_abs);
    return false;
  }
  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  if (!decode_all(tl)) {
    return false;
  }
  uint32_t half = (uint32_t)period / 2u;
  if (st.rises_emitted != 1 || tl[0].rises != 1 || tl[0].falls != 1 ||
      tl[0].rise[0] != 0 || tl[0].fall[0] != half) {
    printf("  period %u emitted=%" PRIu32 " rise=%d fall=%d at %" PRIu32
           "/%" PRIu32 "\n",
           period, st.rises_emitted, tl[0].rises, tl[0].falls,
           tl[0].rises ? tl[0].rise[0] : 0, tl[0].falls ? tl[0].fall[0] : 0);
    return false;
  }
  for (uint8_t i = 1; i < PICO_DMA_NUM_STEPPERS; i++) {
    if (tl[i].rises != 0) {
      printf("  period %u stepper %u rose\n", period, i);
      return false;
    }
  }
  int signs = 0;
  for (uint32_t k = 0; k < st.write_abs; k++) {
    uint32_t d = pico_dma_word_duration(ring[k]);
    if (d == 0 || d > PICO_DMA_MAX_WORD_TICKS) {
      printf("  period %u word %" PRIu32 " duration %" PRIu32 "\n", period, k,
             d);
      return false;
    }
    if (sign_bits[k] & 1u) {
      signs++;
    }
  }
  if (signs != 1) {
    printf("  period %u sign words=%d\n", period, signs);
    return false;
  }
  if (!level_holds(0, 0, half, true) || !level_holds(0, half, period, false)) {
    return false;
  }
  if (!boundary_at(period)) {
    printf("  period %u has no word boundary at the period\n", period);
    return false;
  }
  return true;
}

static void test_single_step_encoding() {
  printf("Running: single step encoding\n");
  setup();
  add_cmd(0, 1, 80, true);
  pico_dma_fill_run(&st, 0, 0);

  uint32_t w0 = ring[0];
  uint32_t w1 = ring[1];
  uint32_t p0 = pico_dma_word_port(w0);
  uint32_t p1 = pico_dma_word_port(w1);

  printf("  write_abs=%" PRIu32 " w0=0x%08" PRIx32 " w1=0x%08" PRIx32 "\n",
         st.write_abs, w0, w1);

  // P=80: rise 40, fall 40, then one idle word fills the horizon.
  bool ok = st.write_abs == 3 && st.write_tick == PICO_DMA_HORIZON_TICKS;
  ok = ok && st.rises_emitted == 1;
  ok = ok && pico_dma_word_duration(w0) == 40 &&
       pico_dma_word_duration(w1) == 40 &&
       pico_dma_word_duration(ring[2]) == PICO_DMA_HORIZON_TICKS - 80;
  // step bit 0, dir bit 1 (dir high counts up). Idle keeps the dir bit.
  ok = ok && p0 == 0x3 && p1 == 0x2 && pico_dma_word_port(ring[2]) == 0x2;
  ok = ok && sign_bits[0] == 0x1 && sign_bits[1] == 0 && sign_bits[2] == 0;
  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  ok = ok && decode_all(tl);
  ok = ok && expect_rises(&tl[0], 1, 80, 0, "s0");
  ok = ok && expect_uniform_high(&tl[0], 1, 40, "s0");
  int32_t p_start = pico_dma_get_current_position(&st, 0, 0);
  int32_t p_rise = pico_dma_get_current_position(&st, 0, 1);
  int32_t p_end = pico_dma_get_current_position(&st, 0, 3);
  if (p_start != 0 || p_rise != 1 || p_end != 1) {
    printf("  positions %d %d %d\n", p_start, p_rise, p_end);
    ok = false;
  }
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
  load_phased(PICO_DMA_NUM_STEPPERS, 8, steps, 0, period);
  pico_dma_fill_run(&st, 0, 0);

  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  bool ok = decode_all(tl);
  // 10 words of 8 ticks, repeated 5 times, then one idle word to the horizon.
  const uint32_t pattern_words = 10u * (uint32_t)steps;
  if (st.write_abs != pattern_words + 1 ||
      st.write_tick != PICO_DMA_HORIZON_TICKS) {
    printf("  abs=%" PRIu32 " tick=%" PRIu32 "\n", st.write_abs, st.write_tick);
    ok = false;
  }
  for (uint32_t k = 0; ok && k < pattern_words; k++) {
    uint32_t w = ring[k];
    uint16_t bit = (uint16_t)(1u << (k % 10u));
    if (pico_dma_word_duration(w) != 8 ||
        step_bits_from_port(pico_dma_word_port(w)) != bit ||
        sign_bits[k] != bit) {
      printf("  pattern word %" PRIu32 " dur=%" PRIu32 " step=0x%x sign=0x%x\n",
             k, pico_dma_word_duration(w),
             step_bits_from_port(pico_dma_word_port(w)), sign_bits[k]);
      ok = false;
      break;
    }
    if (k >= 10 && (ring[k] != ring[k % 10u] || sign_bits[k] != sign_bits[k % 10u])) {
      printf("  word %" PRIu32 " does not repeat the first period\n", k);
      ok = false;
      break;
    }
  }
  if (ok && (pico_dma_word_duration(ring[pattern_words]) !=
                 PICO_DMA_HORIZON_TICKS - pattern_words * 8u ||
             step_bits_from_port(pico_dma_word_port(ring[pattern_words])) != 0 ||
             sign_bits[pattern_words] != 0)) {
    printf("  idle tail is not one silent word\n");
    ok = false;
  }
  for (uint8_t i = 0; ok && i < PICO_DMA_NUM_STEPPERS; i++) {
    char tag[8];
    snprintf(tag, sizeof(tag), "s%u", i);
    uint32_t phase = (uint32_t)i * 8u;
    if (!expect_rises(&tl[i], steps, period, phase, tag) ||
        !expect_uniform_high(&tl[i], steps, 8, tag)) {
      ok = false;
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

  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  bool ok = decode_all(tl);
  // 51 full periods (4080 ticks) + a 16-tick split of the next rise.
  const int rises = 52;
  if (st.write_tick != PICO_DMA_HORIZON_TICKS) {
    printf("  write_tick=%" PRIu32 "\n", st.write_tick);
    ok = false;
  }
  if (st.stepper[0].steps_left != 255 - rises) {
    printf("  steps_left=%u expected %u\n", st.stepper[0].steps_left,
           255 - rises);
    ok = false;
  }
  ok = ok && expect_rises(&tl[0], rises, 80, 0, "s0");
  ok = ok && tl[0].falls == rises - 1;
  ok = ok && expect_uniform_high(&tl[0], rises - 1, 40, "s0-full");
  if (ok && (tl[0].rise[rises - 1] != 51u * 80u ||
             st.write_tick - tl[0].rise[rises - 1] != 16)) {
    printf("  partial rise at %" PRIu32 " write_tick %" PRIu32 "\n",
           tl[0].rise[rises - 1], st.write_tick);
    ok = false;
  }
  int32_t p0 = pico_dma_get_current_position(&st, 0, 0);
  int32_t pend = pico_dma_get_current_position(
      &st, 0, (uint16_t)(st.write_abs & PICO_DMA_RING_MASK));
  if (p0 != 0 || pend != rises) {
    printf("  positions start=%d end=%d\n", p0, pend);
    ok = false;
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

  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  uint16_t all = (uint16_t)((1u << PICO_DMA_NUM_STEPPERS) - 1u);
  // All 10 rise at tick 0, high until P/2 = 40, then one idle word.
  bool ok = st.write_abs == 3 && st.write_tick == PICO_DMA_HORIZON_TICKS;
  ok = ok && st.rises_emitted == PICO_DMA_NUM_STEPPERS;
  ok = ok && pico_dma_word_duration(ring[0]) == 40 &&
       pico_dma_word_duration(ring[1]) == 40 &&
       pico_dma_word_duration(ring[2]) == PICO_DMA_HORIZON_TICKS - 80;
  ok = ok && step_bits_from_port(pico_dma_word_port(ring[0])) == all;
  ok = ok && sign_bits[0] == all && sign_bits[1] == 0 && sign_bits[2] == 0;
  ok = ok && step_bits_from_port(pico_dma_word_port(ring[1])) == 0;
  ok = ok && step_bits_from_port(pico_dma_word_port(ring[2])) == 0;
  ok = ok && decode_all(tl);
  for (uint8_t i = 0; ok && i < PICO_DMA_NUM_STEPPERS; i++) {
    char tag[8];
    snprintf(tag, sizeof(tag), "s%u", i);
    if (!expect_rises(&tl[i], 1, 80, 0, tag) ||
        !expect_uniform_high(&tl[i], 1, 40, tag)) {
      ok = false;
    }
    if (pico_dma_get_current_position(&st, i, 0) != 0) {
      ok = false;
    }
  }
  for (uint8_t i = 0; ok && i < PICO_DMA_NUM_STEPPERS; i++) {
    if (pico_dma_get_current_position(&st, i, 3) != 1) {
      printf("  s%u end pos=%d\n", i,
             pico_dma_get_current_position(&st, i, 3));
      ok = false;
    }
  }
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
  bool ok = decode_all(tl);
  ok = ok && expect_rises(&tl[0], 20, 80, 0, "s0");
  ok = ok && expect_rises(&tl[1], 14, 120, 0, "s1");
  // Shared edges must not clear the other pin before period/2.
  ok = ok && expect_uniform_high(&tl[0], 20, 40, "s0");
  ok = ok && expect_uniform_high(&tl[1], 14, 60, "s1");
  for (uint8_t i = 2; ok && i < PICO_DMA_NUM_STEPPERS; i++) {
    if (tl[i].rises != 0) {
      printf("  stepper %u rose\n", i);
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

  // The first fill stops on the horizon. Consume 40 words (20 periods of
  // the 40-tick rise/fall pair) so the rest of the 60 steps can be written.
  pico_dma_fill_run(&st, 40, 40);

  bool ok = st.rises_emitted == 60;
  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  ok = ok && decode_all(tl);
  ok = ok && expect_rises(&tl[0], 60, 80, 0, "s0");
  ok = ok && expect_uniform_high(&tl[0], 60, 40, "s0");
  test_result("same-period reload", ok);
}

static void test_changed_period() {
  printf("Running: changed period rebuilds\n");
  setup();
  add_cmd(0, 2, 80, true);
  add_cmd(0, 2, 120, true);
  pico_dma_fill_run(&st, 0, 0);

  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  bool ok = decode_all(tl);
  uint32_t rise_at[4] = {0, 80, 160, 280};
  uint32_t fall_at[4] = {40, 120, 220, 340};
  if (tl[0].rises != 4 || tl[0].falls != 4) {
    printf("  rises=%d falls=%d\n", tl[0].rises, tl[0].falls);
    ok = false;
  }
  for (int k = 0; ok && k < 4; k++) {
    if (tl[0].rise[k] != rise_at[k] || tl[0].fall[k] != fall_at[k]) {
      printf("  edge[%d] rise=%" PRIu32 " fall=%" PRIu32 "\n", k, tl[0].rise[k],
             tl[0].fall[k]);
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
  // 65535 splits both halves. 8193 keeps a 4096-tick rise and splits the
  // 4097-tick low side, so a 1-tick remainder has to survive.
  bool ok = expect_one_pulse(65535);
  ok = expect_one_pulse(8193) && ok;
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
  bool ok = decode_all(tl);
  // 30 shared periods (s0 high is the 8-tick gap), then s0 alone at
  // period/2, then a 16-tick prefix of the next rise. 30+21+1 = 52.
  const int shared = 30;
  const int solo_full = 21;
  const int s0_rises = shared + solo_full + 1;
  ok = ok && st.write_tick == PICO_DMA_HORIZON_TICKS;
  ok = ok && expect_rises(&tl[0], s0_rises, 80, 0, "s0");
  ok = ok && expect_rises(&tl[1], shared, 80, 8, "s1");
  ok = ok && expect_uniform_high(&tl[1], shared, 40, "s1");
  if (tl[0].falls != s0_rises - 1) {
    printf("  s0 falls=%d expected %d\n", tl[0].falls, s0_rises - 1);
    ok = false;
  }
  for (int k = 0; ok && k < shared; k++) {
    if (tl[0].fall[k] - tl[0].rise[k] != 8) {
      printf("  s0 shared high[%d]=%" PRIu32 "\n", k,
             tl[0].fall[k] - tl[0].rise[k]);
      ok = false;
    }
  }
  for (int k = shared; ok && k < shared + solo_full; k++) {
    if (tl[0].fall[k] - tl[0].rise[k] != 40) {
      printf("  s0 solo high[%d]=%" PRIu32 "\n", k,
             tl[0].fall[k] - tl[0].rise[k]);
      ok = false;
    }
  }
  if (ok && st.write_tick - tl[0].rise[s0_rises - 1] != 16) {
    printf("  s0 partial tail=%" PRIu32 "\n",
           st.write_tick - tl[0].rise[s0_rises - 1]);
    ok = false;
  }
  for (uint8_t i = 2; ok && i < PICO_DMA_NUM_STEPPERS; i++) {
    if (tl[i].rises != 0) {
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
  bool ok = load_dense_and_fill();
  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  if (ok) {
    ok = decode_all(tl);
  }
  for (uint32_t k = 0; ok && k < st.write_abs; k++) {
    if (!dense_word_ok(k)) {
      uint32_t w = ring[k & PICO_DMA_RING_MASK];
      printf("  word %" PRIu32 " dur=%" PRIu32 " step=0x%x sign=0x%x\n", k,
             pico_dma_word_duration(w),
             step_bits_from_port(pico_dma_word_port(w)),
             sign_bits[k & PICO_DMA_RING_MASK]);
      ok = false;
    }
  }
  uint8_t last = (uint8_t)((st.write_abs - 1) % PICO_DMA_NUM_STEPPERS);
  for (uint8_t i = 0; ok && i < PICO_DMA_NUM_STEPPERS; i++) {
    char tag[8];
    snprintf(tag, sizeof(tag), "s%u", i);
    int rises = (int)((st.write_abs - 1 - i) / 10u) + 1;
    int falls = (i == last) ? rises - 1 : rises;
    if (!expect_rises(&tl[i], rises, 10, i, tag) ||
        !expect_uniform_high(&tl[i], falls, 1, tag)) {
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
  bool ok = decode_all(tl);
  uint32_t rise_at[4] = {0, 80, 160, 240};
  uint32_t fall_at[4] = {40, 120, 200, 280};
  if (tl[0].rises != 4 || tl[0].falls != 4) {
    printf("  rises=%d falls=%d\n", tl[0].rises, tl[0].falls);
    ok = false;
  }
  for (int k = 0; ok && k < 4; k++) {
    if (tl[0].rise[k] != rise_at[k] || tl[0].fall[k] != fall_at[k]) {
      printf("  edge[%d] rise=%" PRIu32 " fall=%" PRIu32 "\n", k, tl[0].rise[k],
             tl[0].fall[k]);
      ok = false;
    }
  }
  int seen = 0;
  for (uint32_t k = 0; ok && k < st.write_abs; k++) {
    if ((sign_bits[k] & 1u) == 0) {
      continue;
    }
    bool dir_high = (pico_dma_word_port(ring[k]) & pico_dma_dir_bit(0)) != 0;
    if (dir_high != (seen < 2)) {
      printf("  rise %d dir_high=%d\n", seen, dir_high);
      ok = false;
    }
    seen++;
  }
  if (seen != 4) {
    printf("  sign rises=%d\n", seen);
    ok = false;
  }
  // 0, then +2 after the up pair, +1 after the first down step, 0 at the end.
  int32_t p0 = pico_dma_get_current_position(&st, 0, 0);
  int32_t p4 = pico_dma_get_current_position(&st, 0, 4);
  int32_t p6 = pico_dma_get_current_position(&st, 0, 6);
  int32_t pend = pico_dma_get_current_position(
      &st, 0, (uint16_t)(st.write_abs & PICO_DMA_RING_MASK));
  if (p0 != 0 || p4 != 2 || p6 != 1 || pend != 0) {
    printf("  positions %d %d %d %d\n", p0, p4, p6, pend);
    ok = false;
  }
  test_result("direction change and position", ok);
}

static void test_position_monotonic() {
  printf("Running: position matches consumed rises\n");
  setup();
  const int steps = 10;
  load_phased(PICO_DMA_NUM_STEPPERS, 8, steps, 0, 80);
  pico_dma_fill_run(&st, 0, 0);

  // Every stepper is read at the same pin index before the index advances.
  // Position must equal the sign bits consumed so far, and finish at `steps`.
  bool ok = st.write_abs > 0 && st.write_abs < PICO_DMA_RING_WORDS;
  int32_t expect[PICO_DMA_NUM_STEPPERS];
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
    expect[i] = 0;
  }
  for (uint32_t w = 0; ok && w <= st.write_abs; w++) {
    uint16_t pin = (uint16_t)(w & PICO_DMA_RING_MASK);
    for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
      int32_t pos = pico_dma_get_current_position(&st, i, pin);
      if (pos != expect[i]) {
        printf("  s%u pin %u pos=%d expected %d\n", i, pin, pos, expect[i]);
        ok = false;
        break;
      }
    }
    if (!ok || w == st.write_abs) {
      break;
    }
    uint16_t bits = sign_bits[w & PICO_DMA_RING_MASK];
    for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
      if (bits & (uint16_t)(1u << i)) {
        expect[i]++;
      }
    }
  }
  for (uint8_t i = 0; ok && i < PICO_DMA_NUM_STEPPERS; i++) {
    if (expect[i] != steps) {
      printf("  s%u consumed %d expected %d\n", i, expect[i], steps);
      ok = false;
    }
  }
  test_result("position matches consumed rises", ok);
}

static void test_checkpoint_walk_bounded() {
  printf("Running: checkpoint walk bounded\n");
  setup();
  add_cmd(0, 40, 80, true);
  pico_dma_fill_run(&st, 0, 0);

  bool ok = st.write_abs > 80;
  if (ok && sign_bits[64] != 1) {
    printf("  sign[64]=%u\n", sign_bits[64]);
    ok = false;
  }
  // Words before the checkpoint must not be read. Stuffing them would
  // change the position if the walk started at word 0.
  if (ok) {
    for (uint32_t k = 0; k < 64; k++) {
      sign_bits[k] = 0xffff;
    }
    int32_t p64 = pico_dma_get_current_position(&st, 0, 64);
    int32_t p80 = pico_dma_get_current_position(&st, 0, 80);
    if (p64 != 32 || p80 != 40) {
      printf("  prefix corrupted: p64=%d p80=%d\n", p64, p80);
      ok = false;
    }
  }
  if (ok) {
    sign_bits[64] = 0;
    int32_t p80 = pico_dma_get_current_position(&st, 0, 80);
    if (p80 != 39) {
      printf("  window word ignored: p80=%d\n", p80);
      ok = false;
    }
  }
  test_result("checkpoint walk bounded", ok);
}

// ---------------------------------------------------------------------------
// 11. Idle, steps == 0, reset
// ---------------------------------------------------------------------------

static void test_idle_and_reset() {
  printf("Running: idle, steps == 0, reset\n");
  setup();
  add_cmd(0, 0, 500, true);
  pico_dma_fill_run(&st, 0, 0);
  bool ok = st.rises_emitted == 0 && st.write_abs == 1 &&
            st.write_tick == PICO_DMA_HORIZON_TICKS;
  ok = ok && !pico_dma_is_running(&st, 0);
  ok = ok && pico_dma_word_duration(ring[0]) == PICO_DMA_HORIZON_TICKS;
  ok = ok && pico_dma_word_port(ring[0]) == 0 && sign_bits[0] == 0;
  // A pause then a step: the pause delays the first rise by 500 ticks.
  setup();
  add_cmd(0, 0, 500, true);
  add_cmd(0, 1, 80, true);
  pico_dma_fill_run(&st, 0, 0);
  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  ok = ok && decode_all(tl);
  ok = ok && expect_rises(&tl[0], 1, 80, 500, "s0");
  ok = ok && expect_uniform_high(&tl[0], 1, 40, "s0");

  pico_dma_fill_reset(&st);
  ok = ok && st.write_abs == 0 && st.write_tick == 0 &&
       st.rises_emitted == 0 && st.pattern_count == 0;
  ok = ok && !pico_dma_is_running(&st, 0);
  // Reset drops the old time base. The next move starts at tick 0.
  add_cmd(0, 2, 80, true);
  pico_dma_fill_run(&st, 0, 0);
  ok = ok && decode_all(tl);
  ok = ok && expect_rises(&tl[0], 2, 80, 0, "s0-reset");
  ok = ok && expect_uniform_high(&tl[0], 2, 40, "s0-reset");
  test_result("idle, steps == 0, reset", ok);
}

// ---------------------------------------------------------------------------
// Pause, playhead, running, and dir polarity
// ---------------------------------------------------------------------------

static void test_pause_between_commands() {
  printf("Running: pause between commands\n");
  setup();
  add_cmd(0, 2, 80, true);
  add_cmd(0, 0, 500, true);
  add_cmd(0, 2, 80, true);
  add_cmd(1, 5, 80, true);
  pico_dma_fill_run(&st, 0, 0);

  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  bool ok = decode_all(tl);
  uint32_t s0_rise[4] = {0, 80, 660, 740};
  uint32_t s0_fall[4] = {40, 120, 700, 780};
  if (tl[0].rises != 4 || tl[0].falls != 4) {
    printf("  s0 rises=%d falls=%d\n", tl[0].rises, tl[0].falls);
    ok = false;
  }
  for (int k = 0; ok && k < 4; k++) {
    if (tl[0].rise[k] != s0_rise[k] || tl[0].fall[k] != s0_fall[k]) {
      printf("  s0 edge[%d] rise=%" PRIu32 " fall=%" PRIu32 "\n", k,
             tl[0].rise[k], tl[0].fall[k]);
      ok = false;
    }
  }
  ok = ok && expect_rises(&tl[1], 5, 80, 0, "s1");
  ok = ok && expect_uniform_high(&tl[1], 5, 40, "s1");
  for (uint8_t i = 2; ok && i < PICO_DMA_NUM_STEPPERS; i++) {
    if (tl[i].rises != 0) {
      ok = false;
    }
  }
  test_result("pause between commands", ok);
}

static void test_dma_ahead_of_writer() {
  printf("Running: dma ahead of writer\n");
  setup();
  add_cmd(0, 4, 80, true);
  pico_dma_fill_run(&st, 5, 0);
  bool ok = st.write_abs == 0 && st.rises_emitted == 0 && st.write_tick == 0;
  test_result("dma ahead of writer writes nothing", ok);
}

static void test_playhead_lead_and_wrap() {
  printf("Running: playhead lead and ring wrap\n");
  bool ok = load_dense_and_fill();
  const uint32_t filled = PICO_DMA_RING_WORDS - PICO_DMA_LEAD_WORDS;
  const uint16_t consume = 100;
  uint32_t saved_word[PICO_DMA_LEAD_WORDS];
  uint16_t saved_sign[PICO_DMA_LEAD_WORDS];
  if (ok) {
    for (uint8_t i = 0; i < PICO_DMA_LEAD_WORDS; i++) {
      uint16_t slot = (uint16_t)(consume - PICO_DMA_LEAD_WORDS + i);
      saved_word[i] = ring[slot];
      saved_sign[i] = sign_bits[slot];
    }
    pico_dma_fill_run(&st, consume, consume);
    if (st.write_abs != filled + consume || st.dma_abs != consume ||
        st.pin_abs != consume || st.write_tick != filled + consume) {
      printf("  abs=%" PRIu32 " dma=%" PRIu32 " pin=%" PRIu32 " tick=%" PRIu32
             "\n",
             st.write_abs, st.dma_abs, st.pin_abs, st.write_tick);
      ok = false;
    }
  }
  if (ok && st.write_abs - st.dma_abs != filled) {
    printf("  lead words=%" PRIu32 " expected %" PRIu32 "\n",
           st.write_abs - st.dma_abs, filled);
    ok = false;
  }
  for (uint8_t i = 0; ok && i < PICO_DMA_LEAD_WORDS; i++) {
    uint16_t slot = (uint16_t)(consume - PICO_DMA_LEAD_WORDS + i);
    if (ring[slot] != saved_word[i] || sign_bits[slot] != saved_sign[i]) {
      printf("  protected slot %u was overwritten\n", slot);
      ok = false;
    }
  }
  // Slots 0..91 now hold the wrapped tail. Check from the first surviving
  // original word through the new words past 4096.
  for (uint32_t k = consume - PICO_DMA_LEAD_WORDS; ok && k < st.write_abs;
       k++) {
    if (!dense_word_ok(k)) {
      printf("  wrapped word %" PRIu32 " broke the period-10 pattern\n", k);
      ok = false;
    }
  }
  test_result("playhead keeps 8 words and wraps", ok);
}

static void test_pin_lag_horizon() {
  printf("Running: horizon binds on pin lag\n");
  bool ok = load_dense_and_fill();
  const uint32_t filled = PICO_DMA_RING_WORDS - PICO_DMA_LEAD_WORDS;
  const uint16_t dma = 100;
  const uint16_t pin = 90;
  const uint32_t room = PICO_DMA_HORIZON_TICKS - (filled - pin);
  uint32_t saved_word[16];
  uint16_t saved_sign[16];
  if (ok) {
    for (uint16_t slot = pin; slot < dma; slot++) {
      saved_word[slot - pin] = ring[slot];
      saved_sign[slot - pin] = sign_bits[slot];
    }
    pico_dma_fill_run(&st, dma, pin);
    if (st.pin_tick != pin || st.dma_abs != dma ||
        st.write_tick - st.pin_tick != PICO_DMA_HORIZON_TICKS ||
        st.write_abs != filled + room) {
      printf("  pin_tick=%" PRIu32 " dma=%" PRIu32 " tick=%" PRIu32
             " abs=%" PRIu32 " room=%" PRIu32 "\n",
             st.pin_tick, st.dma_abs, st.write_tick, st.write_abs, room);
      ok = false;
    }
  }
  for (uint16_t slot = pin; ok && slot < dma; slot++) {
    if (ring[slot] != saved_word[slot - pin] ||
        sign_bits[slot] != saved_sign[slot - pin]) {
      printf("  slot %u overwritten while dma was at %u\n", slot, dma);
      ok = false;
    }
  }
  for (uint32_t k = filled; ok && k < st.write_abs; k++) {
    if (!dense_word_ok(k)) {
      printf("  word %" PRIu32 " after the pin lag is not period 10\n", k);
      ok = false;
    }
  }
  test_result("horizon binds on the pin lag", ok);
}

static void test_direction_polarity() {
  printf("Running: direction polarity\n");
  setup();
  queues[1].dirHighCountsUp = false;
  add_cmd(0, 4, 80, true);
  add_cmd(1, 4, 80, true);
  add_cmd(2, 4, 80, false);
  pico_dma_fill_run(&st, 0, 0);

  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  bool ok = decode_all(tl);
  ok = ok && st.write_abs == 9 && st.rises_emitted == 12;
  ok = ok && expect_rises(&tl[0], 4, 80, 0, "s0");
  ok = ok && expect_rises(&tl[1], 4, 80, 0, "s1");
  ok = ok && expect_rises(&tl[2], 4, 80, 0, "s2");
  ok = ok && expect_uniform_high(&tl[0], 4, 40, "s0");
  ok = ok && expect_uniform_high(&tl[1], 4, 40, "s1");
  ok = ok && expect_uniform_high(&tl[2], 4, 40, "s2");
  for (uint32_t k = 0; ok && k < 8; k++) {
    uint32_t port = pico_dma_word_port(ring[k]);
    bool d0 = (port & pico_dma_dir_bit(0)) != 0;
    bool d1 = (port & pico_dma_dir_bit(1)) != 0;
    bool d2 = (port & pico_dma_dir_bit(2)) != 0;
    uint16_t steps = step_bits_from_port(port);
    if (d0 != true || d1 != false || d2 != false) {
      printf("  word %" PRIu32 " dir %d %d %d\n", k, d0, d1, d2);
      ok = false;
    }
    uint16_t want_steps = (k % 2u == 0) ? 0x7 : 0;
    if (steps != want_steps || sign_bits[k] != want_steps) {
      printf("  word %" PRIu32 " steps=0x%x sign=0x%x\n", k, steps,
             sign_bits[k]);
      ok = false;
    }
  }
  const uint16_t pins[3] = {0, 2, 8};
  const int32_t want[3][3] = {{0, 0, 0}, {1, 1, -1}, {4, 4, -4}};
  for (int p = 0; ok && p < 3; p++) {
    for (uint8_t i = 0; i < 3; i++) {
      int32_t pos = pico_dma_get_current_position(&st, i, pins[p]);
      if (pos != want[p][i]) {
        printf("  s%u pin %u pos=%d expected %d\n", i, pins[p], pos,
               want[p][i]);
        ok = false;
      }
    }
  }
  test_result("direction polarity", ok);
}

static void test_is_running() {
  printf("Running: is_running follows consumed rises\n");
  setup();
  add_cmd(0, 3, 80, true);
  pico_dma_fill_run(&st, 0, 0);
  bool ok = st.write_abs > 5;
  ok = ok && pico_dma_is_running(&st, 0);
  ok = ok && pico_dma_is_running(&st, 1);
  ok = ok && pico_dma_is_running(&st, 4);
  ok = ok && !pico_dma_is_running(&st, 5);
  ok = ok && !pico_dma_is_running(&st, (uint16_t)st.write_abs);
  if (!ok) {
    printf("  finished command abs=%" PRIu32 "\n", st.write_abs);
  }

  setup();
  add_cmd(0, 255, 80, true);
  pico_dma_fill_run(&st, 0, 0);
  if (!pico_dma_is_running(&st, 0) ||
      !pico_dma_is_running(&st, (uint16_t)st.write_abs)) {
    printf("  unfinished command abs=%" PRIu32 " not running\n", st.write_abs);
    ok = false;
  }
  test_result("is_running follows consumed rises", ok);
}

static void test_min_lead_and_playhead_jitter() {
  printf("Running: min lead and playhead jitter\n");
  setup();
  add_cmd(0, 1, 16000, true);
  pico_dma_fill_run(&st, 0, 0);
  bool ok = st.write_abs < PICO_DMA_MIN_FILL_WORDS;

  setup();
  add_cmd(0, 1, 16000, true);
  pico_dma_fill_run_min_lead(&st, 0, 0, PICO_DMA_MIN_FILL_WORDS);
  ok = ok && st.write_abs >= PICO_DMA_MIN_FILL_WORDS;
  static struct Timeline tl[PICO_DMA_NUM_STEPPERS];
  ok = ok && decode_all(tl);
  ok = ok && tl[0].rises == 1 && tl[0].rise[0] == 0;
  for (uint32_t k = 0; ok && k < st.write_abs; k++) {
    uint32_t d = pico_dma_word_duration(ring[k]);
    if (d == 0 || d > PICO_DMA_MAX_WORD_TICKS) {
      printf("  word %" PRIu32 " duration %" PRIu32 "\n", k, d);
      ok = false;
    }
  }
  test_result("min lead fills past horizon", ok);

  printf("Running: min lead keeps slow multi-word pattern valid\n");
  setup();
  add_cmd(0, 8, 3200, true);
  pico_dma_fill_run_min_lead(&st, 0, 0, PICO_DMA_MIN_FILL_WORDS);
  ok = decode_all(tl);
  ok = ok && st.rises_emitted >= 1 &&
       st.write_abs >= PICO_DMA_MIN_FILL_WORDS;
  test_result("min lead keeps slow multi-word pattern valid", ok);

  printf("Running: min lead unequal periods\n");
  setup();
  add_cmd(0, 200, 160, true);
  add_cmd(1, 200, 320, true);
  for (int iter = 0; iter < 1000 && st.rises_emitted < 400; iter++) {
    uint16_t idx = (uint16_t)(st.write_abs & PICO_DMA_RING_MASK);
    pico_dma_fill_run_min_lead(&st, idx, idx, PICO_DMA_MIN_FILL_WORDS);
  }
  ok = decode_all(tl);
  ok = ok && st.rises_emitted == 400 && tl[0].rises == 200 &&
       tl[1].rises == 200;
  for (int k = 0; ok && k < 10; k++) {
    if (tl[0].rise[k] != (uint32_t)k * 160u ||
        tl[1].rise[k] != (uint32_t)k * 320u) {
      printf("  k=%d A=%" PRIu32 " B=%" PRIu32 "\n", k, tl[0].rise[k],
             tl[1].rise[k]);
      ok = false;
    }
  }
  test_result("min lead unequal periods", ok);

  printf("Running: second period continues after first finishes\n");
  setup();
  add_cmd(0, 200, 160, true);
  add_cmd(1, 200, 320, true);
  uint32_t pin_abs = 0;
  for (int iter = 0; iter < 2000 && st.rises_emitted < 400; iter++) {
    uint32_t used = 0;
    while (pin_abs < st.write_abs) {
      uint32_t dur = pico_dma_word_duration(
          ring[pin_abs & PICO_DMA_RING_MASK]);
      if (used + dur > 1600) break;
      used += dur;
      pin_abs++;
    }
    uint16_t p = (uint16_t)(pin_abs & PICO_DMA_RING_MASK);
    pico_dma_fill_run_min_lead(&st, p, p, PICO_DMA_MIN_FILL_WORDS);
  }
  ok = decode_all(tl);
  ok = ok && st.rises_emitted == 400 && tl[0].rises == 200 &&
       tl[1].rises == 200;
  test_result("second period continues after first finishes", ok);

  printf("Running: pause is not skipped by pattern reuse\n");
  setup();
  add_cmd(0, 5, 640, true);
  add_cmd(0, 0, 12800, true);
  add_cmd(0, 5, 640, true);
  pico_dma_fill_run_min_lead(&st, 0, 0, PICO_DMA_MIN_FILL_WORDS);
  ok = decode_all(tl);
  ok = ok && tl[0].rises == 5;
  for (int k = 0; ok && k < 5; k++) {
    if (tl[0].rise[k] != (uint32_t)k * 640u) {
      printf("  rise[%d]=%" PRIu32 "\n", k, tl[0].rise[k]);
      ok = false;
    }
  }
  test_result("pause is not skipped by pattern reuse", ok);

  printf("Running: playhead jitter does not move backwards\n");
  setup();
  add_cmd(0, 255, 80, true);
  pico_dma_fill_run(&st, 0, 0);
  pico_dma_fill_run(&st, 12, 10);
  uint32_t pabs = st.pin_abs;
  uint32_t ptick = st.pin_tick;
  uint32_t wabs = st.write_abs;
  pico_dma_fill_run(&st, 12, 9);
  ok = st.pin_abs == pabs && st.pin_tick == ptick &&
       st.write_abs == wabs && st.pin_abs == 10;
  test_result("playhead jitter does not move backwards", ok);

  printf("Running: pin poll does not advance dma_abs\n");
  setup();
  add_cmd(0, 255, 80, true);
  pico_dma_fill_run(&st, 0, 0);
  pico_dma_is_running(&st, 40);
  pico_dma_fill_run(&st, 60, 40);
  ok = st.pin_abs == 40 && st.dma_abs == 60;
  test_result("pin poll does not advance dma_abs", ok);

  printf("Running: disabled queue is not drained\n");
  setup();
  add_cmd(0, 1, 80, true);
  pico_dma_fill_set_queue_enabled(&st, 0, false);
  pico_dma_fill_run_min_lead(&st, 0, 0, PICO_DMA_MIN_FILL_WORDS);
  ok = st.rises_emitted == 0 && !pico_dma_is_running_idx(&st, 0, 0);
  pico_dma_fill_reset(&st);
  ok = ok && st.queue_enabled[0];
  test_result("disabled queue is not drained", ok);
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
  test_pause_between_commands();
  test_dma_ahead_of_writer();
  test_playhead_lead_and_wrap();
  test_pin_lag_horizon();
  test_dir_change_and_position();
  test_direction_polarity();
  test_position_monotonic();
  test_checkpoint_walk_bounded();
  test_is_running();
  test_idle_and_reset();
  test_min_lead_and_playhead_jitter();
  printf("\nTotal: %d  Passed: %d  Failed: %d\n", test_passed + test_failed,
         test_passed, test_failed);
  return test_failed ? 1 : 0;
}
