#if defined(SUPPORT_RP_PICO_DMA)

#include <stdint.h>
#include <string.h>

#include "FastAccelStepper.h"
#include "fas_queue/base.h"
#include "pd_pico/pico_dma_fill.h"

static struct queue_entry* cur_entry(StepperQueueBase* q) {
  return &q->entry[q->read_idx & QUEUE_LEN_MASK];
}

static void rebuild_patterns(struct pico_dma_fill_state* s);

void pico_dma_fill_init(struct pico_dma_fill_state* state, uint32_t* ring,
                        uint16_t* sign) {
  memset(state, 0, sizeof(*state));
  state->ring = ring;
  state->sign = sign;
  pico_dma_fill_reset(state);
}

void pico_dma_fill_set_queue(struct pico_dma_fill_state* state, uint8_t idx,
                             StepperQueueBase* q) {
  if (idx >= PICO_DMA_NUM_STEPPERS) {
    return;
  }
  state->queue[idx] = q;
  state->queue_enabled[idx] = (q != NULL);
  memset(&state->stepper[idx], 0, sizeof(state->stepper[idx]));
  state->rebuild = true;
}

void pico_dma_fill_set_queue_enabled(struct pico_dma_fill_state* state,
                                     uint8_t idx, bool enabled) {
  if (idx >= PICO_DMA_NUM_STEPPERS) {
    return;
  }
  state->queue_enabled[idx] = enabled;
  if (!enabled) {
    memset(&state->stepper[idx], 0, sizeof(state->stepper[idx]));
    state->level &= (uint16_t)~(1u << idx);
    state->level_port &= ~pico_dma_step_bit(idx);
  }
  state->rebuild = true;
}

void pico_dma_fill_reset(struct pico_dma_fill_state* state) {
  StepperQueueBase* saved[PICO_DMA_NUM_STEPPERS];
  uint32_t* ring = state->ring;
  uint16_t* sign = state->sign;
  memcpy(saved, state->queue, sizeof(saved));
  memset(state, 0, sizeof(*state));
  state->ring = ring;
  state->sign = sign;
  memcpy(state->queue, saved, sizeof(saved));
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
    state->queue_enabled[i] = (state->queue[i] != NULL);
  }
  state->rebuild = true;
  state->checkpoint_index[0] = 0;
}

static uint16_t active_mask(const struct pico_dma_fill_state* s) {
  uint16_t m = 0;
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
    if (s->stepper[i].active) {
      m |= (uint16_t)(1u << i);
    }
  }
  return m;
}

static uint32_t expand_steps(uint16_t step_mask) {
  uint32_t port = 0;
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
    if (step_mask & (1u << i)) {
      port |= (uint32_t)pico_dma_step_bit(i);
    }
  }
  return port;
}

static bool stepper_counts_up_port(const struct pico_dma_fill_state* s,
                                   uint8_t i, uint32_t port) {
  bool dir_high = ((port & pico_dma_dir_bit(i)) != 0);
  StepperQueueBase* q = s->queue[i];
  bool dir_high_counts_up = (q != NULL) ? q->dirHighCountsUp : true;
  return dir_high == dir_high_counts_up;
}

static inline void write_word_port(struct pico_dma_fill_state* s, uint32_t port,
                            uint16_t sign, uint32_t duration) {
  if (duration > PICO_DMA_MAX_WORD_TICKS) {
    duration = PICO_DMA_MAX_WORD_TICKS;
  }
  uint16_t idx = (uint16_t)(s->write_abs & PICO_DMA_RING_MASK);
  s->ring[idx] = pico_dma_make_word(port, (uint16_t)(duration - 1u));
  s->sign[idx] = sign;
  s->write_abs++;
  s->write_tick += duration;

  uint16_t bits = sign;
  while (bits) {
    uint8_t i = 0;
    uint16_t b = bits;
    while ((b & 1u) == 0) {
      b >>= 1;
      i++;
    }
    bits &= (uint16_t)(bits - 1u);
    bool is_up = s->stepper[i].count_up;
    s->emitted_signed[i] += is_up ? 1 : -1;
    s->rises_emitted++;
    if (s->stepper[i].steps_left > 0) {
      s->stepper[i].steps_left--;
      if (s->stepper[i].steps_left == 0) {
        s->finished_mask |= (uint16_t)(1u << i);
      }
    }
    s->stepper[i].next_rise += s->stepper[i].period;
    StepperQueueBase* q = s->queue[i];
    if (q != NULL) {
      struct queue_entry* e = cur_entry(q);
      if (e->steps > 0) {
        e->steps--;
      }
    }
  }

  if ((s->write_abs % PICO_DMA_CHECKPOINT_WORDS) == 0) {
    uint8_t slot = (uint8_t)((s->write_abs / PICO_DMA_CHECKPOINT_WORDS) %
                             PICO_DMA_CHECKPOINT_COUNT);
    s->checkpoint_index[slot] = (uint16_t)(s->write_abs & PICO_DMA_RING_MASK);
    s->checkpoint_rises[slot] = s->rises_emitted;
    for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
      s->checkpoint[slot][i] = s->emitted_signed[i];
    }
  }
}



// Pull queue entries for stepper i until the next rise command is found.
// Leading pauses advance `base`. Returns true if a rise command was loaded.
static bool refill_stepper(struct pico_dma_fill_state* s, uint8_t i,
                           uint32_t base) {
  StepperQueueBase* q = s->queue[i];
  struct pico_dma_stepper_state* st = &s->stepper[i];
  st->active = false;
  if (q == NULL) {
    return false;
  }
  while (q->read_idx != q->next_write_idx) {
    struct queue_entry* e = cur_entry(q);
    if (e->steps == 0) {
      q->read_idx = (uint8_t)(q->read_idx + 1);
      base += e->ticks;
      continue;
    }
    bool new_dir = e->dirPinState != 0;
    if (new_dir != st->dir_state) {
      st->dir_state = new_dir;
      if (new_dir) {
        s->dir_port |= pico_dma_dir_bit(i);
      } else {
        s->dir_port &= ~pico_dma_dir_bit(i);
      }
    }
    st->period = e->ticks;
    st->count_up = e->countUp != 0;
    st->steps_left = e->steps;
    st->next_rise = base;
    st->active = true;
    return true;
  }
  return false;
}

static bool sync_steppers(struct pico_dma_fill_state* s) {
  bool changed = false;
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
    StepperQueueBase* q = s->queue[i];
    if (q == NULL || !s->queue_enabled[i] || s->stepper[i].active) {
      continue;
    }
    if (q->read_idx == q->next_write_idx) {
      continue;
    }
    if (refill_stepper(s, i, s->write_tick)) {
      changed = true;
    }
  }
  return changed;
}

static void finish_entry(struct pico_dma_fill_state* s, uint8_t i) {
  StepperQueueBase* q = s->queue[i];
  struct pico_dma_stepper_state* st = &s->stepper[i];
  // The pulse of the just-finished last repetition falls at the period
  // boundary (write_tick).
  s->level &= (uint16_t)~(1u << i);
  s->level_port &= ~pico_dma_step_bit(i);
  s->finished_mask &= (uint16_t)~(1u << i);
  if (q != NULL) {
    q->read_idx = (uint8_t)(q->read_idx + 1);
  }
  uint32_t base = st->next_rise;
  st->active = false;
  if (!refill_stepper(s, i, base)) {
    // Stay inactive; bit already cleared.
  }
  s->rebuild = true;
}

static void process_pattern_boundary(struct pico_dma_fill_state* s,
                                     struct pico_dma_pattern* pat) {
  uint16_t bits = pat->member_mask;
  while (bits) {
    uint8_t i = 0;
    uint16_t b = bits;
    while ((b & 1u) == 0) {
      b >>= 1;
      i++;
    }
    bits &= (uint16_t)(bits - 1u);
    if (s->stepper[i].steps_left == 0) {
      finish_entry(s, i);
    }
  }
}

static void rebuild_patterns(struct pico_dma_fill_state* s) {
  // Keep existing patterns whose members, periods, and phases are unchanged.
  // This preserves any word split or cycle in progress for other patterns.
  bool reuse[PICO_DMA_NUM_STEPPERS];
  uint8_t old_count = s->pattern_count;
  uint16_t covered = 0;
  for (uint8_t p = 0; p < old_count; p++) {
    struct pico_dma_pattern* pat = &s->pattern[p];
    bool ok = pat->active;
    if (ok) {
      uint16_t mm = pat->member_mask;
      uint32_t min_next = 0xffffffffu;
      bool have_min = false;
      uint16_t member_periods[PICO_DMA_NUM_STEPPERS];
      for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
        member_periods[i] = 0;
      }
      for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
        if ((mm & (1u << i)) == 0) {
          continue;
        }
        uint8_t rc = pat->member_rise_count[i];
        if (rc == 0) {
          ok = false;
          continue;
        }
        uint16_t pi = (uint16_t)(pat->period / rc);
        member_periods[i] = pi;
        if (!s->stepper[i].active || s->stepper[i].period != pi) {
          ok = false;
        } else if ((uint16_t)(s->stepper[i].next_rise % pi) !=
                   pat->member_phase[i]) {
          ok = false;
        } else {
          uint32_t t = s->stepper[i].next_rise;
          if (!have_min || (int32_t)(t - min_next) < 0) {
            min_next = t;
            have_min = true;
          }
        }
      }
      // A newly active stepper sharing a member period must be regrouped.
      for (uint8_t j = 0; j < PICO_DMA_NUM_STEPPERS && ok; j++) {
        if ((s->stepper[j].active == false) || (mm & (1u << j))) {
          continue;
        }
        for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
          if (member_periods[i] == s->stepper[j].period) {
            ok = false;
            break;
          }
        }
      }
      if (ok && have_min && pat->pos == 0 && pat->word_written == 0 &&
          pat->next_edge != min_next) {
        // Same phase but a pause/entry boundary moved the next rise: keep the
        // pattern words, but rebuild so the gap is emitted before them.
        ok = false;
      }
    }
    reuse[p] = ok;
  }
  // Compact reusable patterns to the front.
  uint8_t wi = 0;
  for (uint8_t p = 0; p < old_count; p++) {
    if (!reuse[p]) {
      continue;
    }
    if (wi != p) {
      s->pattern[wi] = s->pattern[p];
    }
    covered |= s->pattern[wi].member_mask;
    wi++;
  }
  s->pattern_count = wi;
  // Drop stale level bits for steppers whose patterns are being rebuilt.
  uint16_t stale = (uint16_t)(active_mask(s) & ~covered);
  s->level &= (uint16_t)~stale;
  s->level_port &= ~expand_steps(stale);

  uint16_t remaining = (uint16_t)(active_mask(s) & ~covered);
  while (remaining) {
    // Seed: lowest-numbered active stepper among the remaining set.
    uint8_t seed = 0;
    while ((remaining & (1u << seed)) == 0) {
      seed++;
    }
    uint16_t period = s->stepper[seed].period;
    uint32_t origin = s->stepper[seed].next_rise;
    // Use the earliest next_rise among same-period steppers as origin.
    for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
      if ((remaining & (1u << i)) == 0) {
        continue;
      }
      if (s->stepper[i].period != period) {
        continue;
      }
      uint32_t t = s->stepper[i].next_rise;
      if ((int32_t)(t - origin) < 0) {
        origin = t;
      }
    }

    // Steppers of this period whose next rise lies in the same period window.
    uint16_t group = 0;
    for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
      if ((remaining & (1u << i)) == 0) {
        continue;
      }
      if (s->stepper[i].period != period) {
        continue;
      }
      uint32_t t = s->stepper[i].next_rise;
      if ((int32_t)(t - origin) < 0 ||
          (uint32_t)(t - origin) >= (uint32_t)period) {
        continue;
      }
      group |= (uint16_t)(1u << i);
    }
    if (group == 0) {
      group = (uint16_t)(1u << seed);
    }
    remaining &= (uint16_t)~group;

    // Extend with aligned harmonic-period steppers into one shared pattern
    // base, so the fast batch path can emit all of them together.
    bool aligned = true;
    for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
      if ((group & (1u << i)) != 0 &&
          s->stepper[i].next_rise != origin) {
        aligned = false;
      }
    }
    if (aligned) {
      bool grew = true;
      while (grew) {
        grew = false;
        for (uint8_t j = 0; j < PICO_DMA_NUM_STEPPERS; j++) {
          if ((remaining & (1u << j)) == 0) {
            continue;
          }
          if (s->stepper[j].next_rise != origin) {
            continue;
          }
          uint32_t a = period;
          uint32_t b = s->stepper[j].period;
          if (a == 0 || b == 0) {
            continue;
          }
          uint32_t ga = a;
          uint32_t gb = b;
          while (gb != 0) {
            uint32_t t = ga % gb;
            ga = gb;
            gb = t;
          }
          uint32_t lcm = (a / ga) * b;
          if (lcm > PICO_DMA_HORIZON_TICKS) {
            continue;
          }
          uint16_t ng = (uint16_t)(group | (1u << j));
          bool ok = true;
          uint32_t rise_sum = 0;
          for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
            if ((ng & (1u << i)) == 0) {
              continue;
            }
            uint16_t pi = s->stepper[i].period;
            if (pi == 0 || (lcm % pi) != 0) {
              ok = false;
              break;
            }
            uint32_t rc = lcm / pi;
            rise_sum += rc;
            uint32_t left = s->stepper[i].steps_left;
            if (rc == 0 || left == 0 || (left % rc) != 0) {
              ok = false;
              break;
            }
          }
          if (!ok || rise_sum == 0 ||
              2u * rise_sum > PICO_DMA_MAX_PATTERN_WORDS) {
            continue;
          }
          period = (uint16_t)lcm;
          group = ng;
          remaining &= (uint16_t)~group;
          grew = true;
        }
      }
    }

    // Build sorted rise slots relative to origin. A stepper whose period is
    // a proper fraction of the shared pattern base can rise several times.
    uint32_t slot_time[PICO_DMA_MAX_PATTERN_WORDS];
    uint16_t slot_mask[PICO_DMA_MAX_PATTERN_WORDS];
    uint8_t slot_count = 0;
    for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
      if ((group & (1u << i)) == 0) {
        continue;
      }
      uint16_t pi = s->stepper[i].period;
      if (pi == 0) {
        continue;
      }
      uint32_t first = s->stepper[i].next_rise - origin;
      for (uint32_t t = first; t < (uint32_t)period; t += pi) {
        uint8_t k = 0;
        while (k < slot_count && slot_time[k] < t) {
          k++;
        }
        if (k < slot_count && slot_time[k] == t) {
          slot_mask[k] |= (uint16_t)(1u << i);
          continue;
        }
        for (uint8_t j = slot_count; j > k; j--) {
          slot_time[j] = slot_time[j - 1];
          slot_mask[j] = slot_mask[j - 1];
        }
        slot_time[k] = t;
        slot_mask[k] = (uint16_t)(1u << i);
        slot_count++;
      }
    }

    // Events: rises and explicit falls when high would exceed period/2.
    uint32_t ev_time[PICO_DMA_MAX_PATTERN_WORDS];
    uint16_t ev_mask[PICO_DMA_MAX_PATTERN_WORDS];
    uint16_t ev_sign[PICO_DMA_MAX_PATTERN_WORDS];
    uint8_t ev_count = 0;
    uint16_t high = 0;
    uint32_t deadline[PICO_DMA_NUM_STEPPERS];
    uint32_t half[PICO_DMA_NUM_STEPPERS];
    for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
      half[i] = (uint32_t)(s->stepper[i].period / 2u);
    }

    for (uint8_t k = 0; k < slot_count; k++) {
      uint32_t t = slot_time[k];
      while (high != 0) {
        uint32_t md = 0xffffffffu;
        uint16_t clear = 0;
        for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
          if ((high & (1u << i)) == 0) {
            continue;
          }
          if (deadline[i] < md) {
            md = deadline[i];
            uint16_t next = (uint16_t)(1u << i);
            clear = next;
          } else if (deadline[i] == md) {
            clear |= (uint16_t)(1u << i);
          }
        }
        if ((int32_t)(t - md) <= 0) {  // md is not strictly before t
          break;
        }
        high &= (uint16_t)~clear;
        ev_time[ev_count] = md;
        ev_mask[ev_count] = high;
        ev_sign[ev_count] = 0;
        ev_count++;
      }
      high = slot_mask[k];
      for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
        if (slot_mask[k] & (1u << i)) {
          deadline[i] = t + half[i];
        }
      }
      ev_time[ev_count] = t;
      ev_mask[ev_count] = slot_mask[k];
      ev_sign[ev_count] = slot_mask[k];
      ev_count++;
    }
    while (high != 0) {
      uint32_t md = 0xffffffffu;
      uint16_t clear = 0;
      for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
        if ((high & (1u << i)) == 0) {
          continue;
        }
        if (deadline[i] < md) {
          md = deadline[i];
          clear = (uint16_t)(1u << i);
        } else if (deadline[i] == md) {
          clear |= (uint16_t)(1u << i);
        }
      }
      if ((int32_t)((uint32_t)period - md) <= 0) {
        break;
      }
      high &= (uint16_t)~clear;
      ev_time[ev_count] = md;
      ev_mask[ev_count] = high;
      ev_sign[ev_count] = 0;
      ev_count++;
    }

    struct pico_dma_pattern* pat = &s->pattern[s->pattern_count];
    pat->active = true;
    pat->period = period;
    pat->member_mask = group;
    pat->member_port_mask = expand_steps(group);
    for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
      uint16_t pi = s->stepper[i].period;
      pat->member_phase[i] =
          (pi != 0) ? (uint16_t)(s->stepper[i].next_rise % pi) : 0;
    }
    pat->next_edge = origin;
    pat->pos = 0;
    pat->word_written = 0;
    pat->word_count = ev_count;
    for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
      pat->member_rise_word[i] = 0;
      pat->member_rise_bits[i] = 0;
      pat->member_rise_count[i] = 0;
    }
    pat->prefix_rises[0] = 0;
    for (uint8_t j = 0; j < ev_count; j++) {
      uint32_t next_t = (j + 1 < ev_count) ? ev_time[j + 1] : period;
      uint32_t dur = next_t - ev_time[j];
      if (dur == 0) {
        dur = 1;
      }
      pat->words[j].step_mask = ev_mask[j];
      pat->words[j].sign = ev_sign[j];
      pat->words[j].duration = (uint16_t)dur;
      pat->words[j].step_port = expand_steps(ev_mask[j]);
      if (dur <= PICO_DMA_MAX_WORD_TICKS) {
        pat->words[j].ring_word = pico_dma_make_word(
            pat->words[j].step_port, (uint16_t)(dur - 1u));
      } else {
        pat->words[j].ring_word = 0;
      }
      uint16_t bits = ev_sign[j];
      while (bits) {
        uint8_t i = 0;
        uint16_t b = bits;
        while ((b & 1u) == 0) {
          b >>= 1;
          i++;
        }
        bits &= (uint16_t)(bits - 1u);
        pat->member_rise_word[i] = j;
        pat->member_rise_bits[i] |= (1u << j);
        pat->member_rise_count[i]++;
      }
      pat->prefix_rises[j + 1] = (uint16_t)(
          pat->prefix_rises[j] + __builtin_popcount((unsigned)ev_sign[j]));
    }
    s->pattern_count++;
  }
}

static uint32_t free_words(const struct pico_dma_fill_state* s) {
  if (s->dma_abs > s->write_abs) {
    return 0;
  }
  uint32_t used = s->write_abs - s->dma_abs;
  uint32_t cap = PICO_DMA_RING_WORDS - PICO_DMA_LEAD_WORDS;
  return used < cap ? cap - used : 0;
}

static void update_pin_playhead(struct pico_dma_fill_state* s,
                                uint16_t pin_r) {
  uint16_t dpin = (uint16_t)((pin_r - s->last_pin_ring) & PICO_DMA_RING_MASK);
  // The hardware pin index is an instantaneous estimate from the DMA index,
  // FIFO level and SM PC. Those reads are not atomic with each other, so the
  // estimate can jitter backwards by a word. Treat a delta beyond half the
  // ring as backwards jitter, not as a forward jump of the modulo index.
  if (dpin >= PICO_DMA_RING_WORDS / 2u) {
    // Backwards jitter from the non-atomic hardware estimate: keep the last
    // accepted ring index so catching up does not count the same word twice.
    return;
  }
  uint32_t new_pin = s->pin_abs + dpin;
  for (uint32_t k = s->pin_abs; k < new_pin; k++) {
    s->pin_tick += pico_dma_word_duration(s->ring[k & PICO_DMA_RING_MASK]);
  }
  s->pin_abs = new_pin;
  s->last_pin_ring = pin_r;
}

static void update_playheads(struct pico_dma_fill_state* s, uint16_t dma_index,
                             uint16_t pin_index) {
  uint16_t dma_r = (uint16_t)(dma_index & PICO_DMA_RING_MASK);
  uint16_t pin_r = (uint16_t)(pin_index & PICO_DMA_RING_MASK);
  update_pin_playhead(s, pin_r);

  uint16_t ddma = (uint16_t)((dma_r - s->last_dma_ring) & PICO_DMA_RING_MASK);
  if (ddma >= PICO_DMA_RING_WORDS / 2u) {
    ddma = 0;
  } else {
    s->dma_abs += ddma;
    s->last_dma_ring = dma_r;
  }
  if (s->dma_abs < s->pin_abs) {
    s->dma_abs = s->pin_abs;
  }
}

static bool pattern_fits_one_word(const struct pico_dma_pattern* pat) {
  for (uint8_t w = 0; w < pat->word_count; w++) {
    if (pat->words[w].duration > PICO_DMA_MAX_WORD_TICKS) {
      return false;
    }
  }
  return true;
}

void pico_dma_fill_run_min_lead(struct pico_dma_fill_state* state,
                                uint16_t dma_index, uint16_t pin_index,
                                uint8_t min_lead_words) {
  update_playheads(state, dma_index, pin_index);

  uint32_t guard = 0;
  for (; guard < 2 * PICO_DMA_RING_WORDS; guard++) {
    if (state->rebuild) {
      sync_steppers(state);
      rebuild_patterns(state);
      state->rebuild = false;
    }

    uint32_t fw = free_words(state);
    if (fw == 0) {
      break;
    }
    struct pico_dma_pattern* pat = NULL;
    uint32_t next_edge = 0;
    bool have_pattern = false;
    struct pico_dma_pattern* qscan = state->pattern;
    for (uint8_t p = 0; p < state->pattern_count; p++, qscan++) {
      struct pico_dma_pattern* q = qscan;
      if (!q->active) {
        continue;
      }
      if (state->pattern_count == 1) {
        pat = q;
      }
      if (!have_pattern || (int32_t)(q->next_edge - next_edge) < 0) {
        next_edge = q->next_edge;
      }
      have_pattern = true;
    }
    int32_t lead = (int32_t)(state->write_tick - state->pin_tick);
    uint32_t words_ahead = state->write_abs - state->pin_abs;
    bool need_ticks = lead < PICO_DMA_HORIZON_TICKS;
    bool need_words = words_ahead < min_lead_words;
    bool need_tail = !have_pattern &&
                     (state->idle_tail_words < min_lead_words);
    if (!need_ticks && !need_words && !need_tail) {
      break;
    }
    uint32_t rem_ticks = need_ticks
                             ? (uint32_t)(PICO_DMA_HORIZON_TICKS - lead)
                             : PICO_DMA_MAX_WORD_TICKS;

    if (!have_pattern) {
      state->level = 0;
      state->level_port = 0;
      while (free_words(state) > 0) {
        int32_t idle_lead =
            (int32_t)(state->write_tick - state->pin_tick);
        uint32_t idle_words = state->write_abs - state->pin_abs;
        bool idle_ticks = idle_lead < PICO_DMA_HORIZON_TICKS;
        bool idle_need_words = idle_words < min_lead_words;
        bool idle_tail = state->idle_tail_words < min_lead_words;
        if (!idle_ticks && !idle_need_words && !idle_tail) {
          break;
        }
        uint32_t idle_rem = idle_ticks
                                ? (uint32_t)(PICO_DMA_HORIZON_TICKS -
                                             idle_lead)
                                : PICO_DMA_MAX_WORD_TICKS;
        uint32_t dur = idle_rem < PICO_DMA_MAX_WORD_TICKS
                           ? idle_rem
                           : PICO_DMA_MAX_WORD_TICKS;
        if (dur == 0) {
          break;
        }
        write_word_port(state, state->dir_port, 0, dur);
        state->idle_tail_words++;
      }
      continue;
    }
    state->idle_tail_words = 0;

    if ((int32_t)(next_edge - state->write_tick) > 0) {
      uint32_t gap = next_edge - state->write_tick;
      uint32_t dur = gap < rem_ticks ? gap : rem_ticks;
      if (dur > PICO_DMA_MAX_WORD_TICKS) {
        dur = PICO_DMA_MAX_WORD_TICKS;
      }
      if (dur == 0) {
        break;
      }
      state->level = 0;
      state->level_port = 0;
      write_word_port(state, state->dir_port, 0, dur);
      continue;
    }

    // Single-pattern batch copy from pos == 0.
    if (pat != NULL && pat->pos == 0 && pat->word_written == 0 &&
        pat->period <= rem_ticks && pattern_fits_one_word(pat)) {
      uint32_t reps = 0xffffffffu;
      bool any_member = false;
      for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
        if (pat->member_mask & (1u << i)) {
          any_member = true;
          uint8_t rc = pat->member_rise_count[i];
          if (rc > 0) {
            uint32_t max_reps = state->stepper[i].steps_left / rc;
            if (max_reps < reps) {
              reps = max_reps;
            }
          }
        }
      }
      if (!any_member) reps = 0;
      uint32_t rfree = fw / pat->word_count;
      uint32_t rticks = rem_ticks / pat->period;
      if (rfree < reps) reps = rfree;
      if (rticks < reps) reps = rticks;
      if (reps > 0) {
        const uint32_t dir_port = state->dir_port;
        const uint8_t n = pat->word_count;
        const uint32_t total_words = reps * (uint32_t)n;
        const uint32_t start_abs = state->write_abs;
        const uint32_t end_abs = start_abs + total_words;
        uint32_t abs = start_abs;
        uint32_t idx = abs & PICO_DMA_RING_MASK;
        for (uint32_t r = 0; r < reps; r++) {
          for (uint8_t w = 0; w < n; w++) {
            state->ring[idx] = pat->words[w].ring_word | dir_port;
            state->sign[idx] = pat->words[w].sign;
            idx = (idx + 1u) & PICO_DMA_RING_MASK;
          }
        }
        state->write_abs = end_abs;
        state->write_tick += (uint32_t)reps * pat->period;

        uint32_t ck = (start_abs + PICO_DMA_CHECKPOINT_WORDS) -
                      ((start_abs + PICO_DMA_CHECKPOINT_WORDS) %
                       PICO_DMA_CHECKPOINT_WORDS);
        for (; ck <= end_abs; ck += PICO_DMA_CHECKPOINT_WORDS) {
          uint32_t offset = ck - start_abs;
          uint32_t full_reps = offset / n;
          uint8_t rem = (uint8_t)(offset % n);
          uint8_t slot = (uint8_t)((ck / PICO_DMA_CHECKPOINT_WORDS) %
                                   PICO_DMA_CHECKPOINT_COUNT);
          state->checkpoint_index[slot] =
              (uint16_t)(ck & PICO_DMA_RING_MASK);
          state->checkpoint_rises[slot] =
              state->rises_emitted +
              (uint32_t)full_reps *
                  (uint32_t)pat->prefix_rises[n] +
              pat->prefix_rises[rem];
          for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
            int32_t emitted = state->emitted_signed[i];
            if (pat->member_mask & (1u << i)) {
              uint32_t mask = (rem == 0) ? 0u
                                         : ((rem >= 32) ? 0xffffffffu
                                                        : ((1u << rem) - 1u));
              uint32_t cnt =
                  full_reps * (uint32_t)pat->member_rise_count[i] +
                  (uint32_t)__builtin_popcount(
                      pat->member_rise_bits[i] & mask);
              emitted += state->stepper[i].count_up
                             ? (int32_t)cnt
                             : -(int32_t)cnt;
            }
            state->checkpoint[slot][i] = emitted;
          }
        }

        uint16_t bits = pat->member_mask;
        while (bits) {
          uint8_t i = 0;
          uint16_t b = bits;
          while ((b & 1u) == 0) {
            b >>= 1;
            i++;
          }
          bits &= (uint16_t)(bits - 1u);
          bool is_up = state->stepper[i].count_up;
          uint32_t used = reps * (uint32_t)pat->member_rise_count[i];
          state->emitted_signed[i] +=
              is_up ? (int32_t)used : -(int32_t)used;
          if (state->stepper[i].steps_left > 0) {
            state->stepper[i].steps_left =
                (used >= state->stepper[i].steps_left)
                    ? 0
                    : (uint16_t)(state->stepper[i].steps_left - used);
            if (state->stepper[i].steps_left == 0) {
              state->finished_mask |= (uint16_t)(1u << i);
            }
          }
          state->stepper[i].next_rise +=
              (uint32_t)reps * (uint32_t)pat->period;
          StepperQueueBase* q = state->queue[i];
          if (q != NULL) {
            struct queue_entry* e = cur_entry(q);
            if (e->steps > 0) {
              e->steps = (used >= e->steps) ? 0
                                            : (uint8_t)(e->steps - used);
            }
          }
        }
        state->rises_emitted +=
            (uint32_t)reps * (uint32_t)pat->prefix_rises[n];
        state->level = (uint16_t)((state->level & ~pat->member_mask) |
                                  pat->words[n - 1].step_mask);
        state->level_port =
            (state->level_port & ~pat->member_port_mask) |
            expand_steps(pat->words[n - 1].step_mask);
        pat->next_edge += (uint32_t)reps * pat->period;
        process_pattern_boundary(state, pat);
        continue;
      }
    }

    // Hardware lead mode: avoid splitting a fast repeated pattern at the
    // horizon boundary. Leaving less than one period unused keeps pos == 0
    // so the next call can batch-copy full repetitions again.
    if (pat != NULL && min_lead_words != 0 && !need_words &&
        pat->pos == 0 && pat->word_written == 0 &&
        pat->period <= PICO_DMA_HORIZON_TICKS &&
        lead >= PICO_DMA_HORIZON_TICKS / 2 &&
        rem_ticks < pat->period) {
      break;
    }

    // Merged per-word path (partial repetitions, splitting, unequal periods).
    // Apply every pattern that starts (or continues) a word at write_tick
    // simultaneously, then emit until the earliest of their word ends.
    uint32_t rem_now = rem_ticks;
    uint32_t fw_now = fw;
    uint32_t lead_now = lead;
    uint32_t words_now = words_ahead;
    const uint32_t dir_port_const = state->dir_port;
    while (fw_now > 0) {
      uint32_t emit_d = rem_now;
      if (emit_d > PICO_DMA_MAX_WORD_TICKS) {
        emit_d = PICO_DMA_MAX_WORD_TICKS;
      }
      uint16_t sign_union = 0;
      uint16_t participating = 0;
      uint32_t start_tick = state->write_tick;
      struct pico_dma_pattern* q = state->pattern;
      uint16_t pbit = 1;
      for (uint8_t p = 0; p < state->pattern_count; p++, q++, pbit++) {
        if (!q->active) {
          continue;
        }
        if ((int32_t)(q->next_edge - start_tick) != 0) {
          continue;
        }
        participating |= pbit;
        if (q->word_written == 0) {
          sign_union |= q->words[q->pos].sign;
          state->level =
              (uint16_t)((state->level & ~q->member_mask) |
                         q->words[q->pos].step_mask);
          state->level_port =
              (state->level_port & ~q->member_port_mask) |
              q->words[q->pos].step_port;
        }
        uint32_t full_dur = q->words[q->pos].duration;
        uint32_t rem_d = full_dur - q->word_written;
        if (rem_d < emit_d) {
          emit_d = rem_d;
        }
      }
      if (participating == 0 || emit_d == 0) {
        break;
      }
      write_word_port(state, state->level_port | dir_port_const, sign_union,
                      emit_d);
      lead_now += emit_d;
      words_now++;
      fw_now--;
      q = state->pattern;
      pbit = 1;
      for (uint8_t p = 0; p < state->pattern_count; p++, q++, pbit++) {
        if ((participating & pbit) == 0) {
          continue;
        }
        uint32_t full_dur = q->words[q->pos].duration;
        q->next_edge += emit_d;
        q->word_written += emit_d;
        if (q->word_written == full_dur) {
          q->word_written = 0;
          q->pos++;
          if (q->pos >= q->word_count) {
            q->pos = 0;
            if ((q->member_mask & state->finished_mask) != 0) {
              process_pattern_boundary(state, q);
            }
          }
        }
      }
      if (state->rebuild) {
        break;
      }
      bool ticks2 = (int32_t)lead_now < PICO_DMA_HORIZON_TICKS;
      bool words_need2 = words_now < min_lead_words;
      if (!ticks2 && !words_need2) {
        break;
      }
      rem_now = ticks2 ? (uint32_t)(PICO_DMA_HORIZON_TICKS - lead_now)
                       : PICO_DMA_MAX_WORD_TICKS;
    }
  }
}

void pico_dma_fill_run(struct pico_dma_fill_state* state, uint16_t dma_index,
                       uint16_t pin_index) {
  pico_dma_fill_run_min_lead(state, dma_index, pin_index, 0);
}

static uint32_t current_pin_abs(struct pico_dma_fill_state* s,
                                uint16_t pin_index) {
  uint16_t pin_r = (uint16_t)(pin_index & PICO_DMA_RING_MASK);
  uint16_t delta =
      (uint16_t)((pin_r - s->last_pin_ring) & PICO_DMA_RING_MASK);
  if (delta != 0) {
    update_pin_playhead(s, pin_r);
  }
  return s->pin_abs;
}

static int32_t consumed_signed_at(const struct pico_dma_fill_state* state,
                                  uint8_t idx, uint32_t pin) {
  uint32_t boundary = pin - (pin % PICO_DMA_CHECKPOINT_WORDS);
  uint8_t slot = (uint8_t)((boundary / PICO_DMA_CHECKPOINT_WORDS) %
                           PICO_DMA_CHECKPOINT_COUNT);
  int32_t consumed = state->checkpoint[slot][idx];
  for (uint32_t w = boundary; w < pin; w++) {
    uint32_t word = state->ring[w & PICO_DMA_RING_MASK];
    uint16_t sign = state->sign[w & PICO_DMA_RING_MASK];
    if (sign & (1u << idx)) {
      consumed += stepper_counts_up_port(state, idx, word) ? 1 : -1;
    }
  }
  return consumed;
}

int32_t pico_dma_get_current_position(struct pico_dma_fill_state* state,
                                      uint8_t idx, uint16_t pin_index) {
  if (idx >= PICO_DMA_NUM_STEPPERS || state->queue[idx] == NULL) {
    return 0;
  }
  uint32_t pin = current_pin_abs(state, pin_index);
  int32_t consumed = consumed_signed_at(state, idx, pin);
  int32_t in_flight = state->emitted_signed[idx] - consumed;

  StepperQueueBase* q = state->queue[idx];
  int32_t pending = 0;
  uint8_t rp = q->read_idx;
  uint8_t wp = q->next_write_idx;
  while (rp != wp) {
    const struct queue_entry* e = &q->entry[rp & QUEUE_LEN_MASK];
    pending += e->countUp ? (int32_t)e->steps : -(int32_t)e->steps;
    rp++;
  }
  return q->queue_end.pos - pending - in_flight;
}

bool pico_dma_is_running_idx(struct pico_dma_fill_state* state, uint8_t idx,
                             uint16_t pin_index) {
  if (idx >= PICO_DMA_NUM_STEPPERS || state->queue[idx] == NULL ||
      !state->queue_enabled[idx]) {
    return false;
  }
  uint32_t pin = current_pin_abs(state, pin_index);
  int32_t consumed = consumed_signed_at(state, idx, pin);
  if (consumed != state->emitted_signed[idx]) {
    return true;
  }
  StepperQueueBase* q = state->queue[idx];
  return q->read_idx != q->next_write_idx;
}

bool pico_dma_is_running(struct pico_dma_fill_state* state,
                         uint16_t pin_index) {
  for (uint8_t i = 0; i < PICO_DMA_NUM_STEPPERS; i++) {
    if (pico_dma_is_running_idx(state, i, pin_index)) {
      return true;
    }
  }
  return false;
}

void pico_dma_stop_stepper(struct pico_dma_fill_state* state, uint8_t idx) {
  if (idx >= PICO_DMA_NUM_STEPPERS) {
    return;
  }
  state->stepper[idx].active = false;
  state->stepper[idx].waiting = false;
  state->stepper[idx].steps_left = 0;
  state->level &= (uint16_t)~(1u << idx);
  state->level_port &= ~pico_dma_step_bit(idx);
  state->rebuild = true;
}

#endif  // defined(SUPPORT_RP_PICO_DMA)
