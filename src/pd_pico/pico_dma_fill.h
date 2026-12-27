#ifndef PD_PICO_PICO_DMA_FILL_H
#define PD_PICO_PICO_DMA_FILL_H

#include <stdint.h>

#include "fas_queue/base.h"
#include "pd_pico/pico_dma_constants.h"

struct pico_dma_pattern_word {
  uint16_t step_mask;  // 10-bit step level mask
  uint16_t sign;       // bit i set only on stepper i's rising edge
  uint16_t duration;   // ticks, 1..65535 (split at write time)
  uint32_t step_port;  // step_mask expanded to the 20-bit port layout
  uint32_t ring_word;  // prebuilt word when duration fits one word
};

struct pico_dma_pattern {
  bool active;
  uint16_t period;
  uint8_t word_count;
  uint8_t pos;
  uint16_t member_mask;
  uint32_t member_port_mask;
  uint16_t member_phase[PICO_DMA_NUM_STEPPERS];  // next_rise % period
  uint8_t member_rise_word[PICO_DMA_NUM_STEPPERS];
  uint32_t member_rise_bits[PICO_DMA_NUM_STEPPERS];
  uint8_t member_rise_count[PICO_DMA_NUM_STEPPERS];
  uint16_t prefix_rises[PICO_DMA_MAX_PATTERN_WORDS + 1];
  uint32_t next_edge;     // absolute tick of pattern.words[pos]
  uint32_t word_written;  // ticks of the current word already emitted (split)
  struct pico_dma_pattern_word words[PICO_DMA_MAX_PATTERN_WORDS];
};

struct pico_dma_stepper_state {
  bool active;   // a rise is scheduled in a pattern
  bool waiting;  // waiting for a pause/changed command to start at next_rise
  bool dir_state;  // physical dir pin level (high = dir bit set)
  uint16_t period;
  uint16_t steps_left;  // remaining rises of the current command
  uint32_t next_rise;   // absolute tick of the next rise (or wait_until)
  bool count_up;
};

struct pico_dma_fill_state {
  StepperQueueBase* queue[PICO_DMA_NUM_STEPPERS];
  uint32_t* ring;
  uint16_t* sign;

  int32_t emitted_signed[PICO_DMA_NUM_STEPPERS];
  int32_t checkpoint[PICO_DMA_CHECKPOINT_COUNT][PICO_DMA_NUM_STEPPERS];
  uint16_t checkpoint_index[PICO_DMA_CHECKPOINT_COUNT];
  uint32_t checkpoint_rises[PICO_DMA_CHECKPOINT_COUNT];
  uint32_t rises_emitted;

  struct pico_dma_pattern pattern[PICO_DMA_NUM_STEPPERS];
  uint8_t pattern_count;
  bool queue_enabled[PICO_DMA_NUM_STEPPERS];
  struct pico_dma_stepper_state stepper[PICO_DMA_NUM_STEPPERS];
  uint16_t level;  // current step level mask (bit i = stepper i)
  uint32_t level_port;  // level expanded to the 20-bit port layout
  uint32_t dir_port;  // current dir bits expanded to the 20-bit port layout
  uint16_t finished_mask;  // steppers whose steps_left reached zero
  uint16_t idle_tail_words;  // consecutive idle words appended at the tail

  uint32_t write_abs;  // monotonic word index of next write
  uint32_t dma_abs;    // monotonic word index the DMA will read next
  uint32_t pin_abs;    // monotonic word index the pin has reached
  uint32_t write_tick;
  uint32_t pin_tick;
  uint16_t last_dma_ring;
  uint16_t last_pin_ring;
  bool rebuild;
};

void pico_dma_fill_init(struct pico_dma_fill_state* state, uint32_t* ring,
                        uint16_t* sign);
void pico_dma_fill_set_queue(struct pico_dma_fill_state* state, uint8_t idx,
                             StepperQueueBase* q);
void pico_dma_fill_set_queue_enabled(struct pico_dma_fill_state* state,
                                     uint8_t idx, bool enabled);
void pico_dma_fill_reset(struct pico_dma_fill_state* state);

// Advance the playhead inputs and write words into the ring.
// Both indices are the low 12 bits of the monotonic word counter.
void pico_dma_fill_run(struct pico_dma_fill_state* state, uint16_t dma_index,
                       uint16_t pin_index);

// As above, but keep at least min_lead_words written ahead of the pin
// playhead even when the horizon H is already reached. The DMA prefetches the
// TX FIFO (8 words) plus the word in the SM, so a hardware stream must never
// stop with fewer than that many valid words ahead of the pin.
void pico_dma_fill_run_min_lead(struct pico_dma_fill_state* state,
                                uint16_t dma_index, uint16_t pin_index,
                                uint8_t min_lead_words);

int32_t pico_dma_get_current_position(struct pico_dma_fill_state* state,
                                      uint8_t idx, uint16_t pin_index);
bool pico_dma_is_running(struct pico_dma_fill_state* state, uint16_t pin_index);
bool pico_dma_is_running_idx(struct pico_dma_fill_state* state, uint8_t idx,
                             uint16_t pin_index);
void pico_dma_stop_stepper(struct pico_dma_fill_state* state, uint8_t idx);

#endif  // PD_PICO_PICO_DMA_FILL_H
