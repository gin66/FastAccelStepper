#ifndef PD_PICO_PICO_DMA_CONSTANTS_H
#define PD_PICO_PICO_DMA_CONSTANTS_H

#include <stdint.h>

// One PIO state machine, one DMA-fed ring, up to 10 steppers (step+dir pairs).
// Source of truth: extras/doc/white_paper_pio_dma.md (updated layout).

#define PICO_DMA_NUM_STEPPERS 10
#define PICO_DMA_PORT_BITS 20
#define PICO_DMA_STEPPER_BITS 2  // step and dir per stepper

#define PICO_DMA_DELTA_BITS 12
#define PICO_DMA_DELTA_SHIFT PICO_DMA_PORT_BITS
#define PICO_DMA_DELTA_MAX ((1u << PICO_DMA_DELTA_BITS) - 1u)
#define PICO_DMA_MAX_WORD_TICKS (PICO_DMA_DELTA_MAX + 1u)  // 4096 ticks
#define PICO_DMA_PORT_MASK ((1u << PICO_DMA_PORT_BITS) - 1u)

#define PICO_DMA_RING_WORDS 4096
#define PICO_DMA_RING_MASK (PICO_DMA_RING_WORDS - 1)
// Hardware wrap is on the byte address: 4096 words = 16384 bytes.
#define PICO_DMA_RING_BYTES_BITS 14
// Free span keeps 8 words in front of the DMA index.
#define PICO_DMA_LEAD_WORDS 8
// TX FIFO depth with PIO_FIFO_JOIN_TX, plus the SM and slack for the
// one-word lag of the non-atomic hardware playhead read.
#define PICO_DMA_FIFO_WORDS 8
#define PICO_DMA_MIN_FILL_WORDS (PICO_DMA_FIFO_WORDS + 3)
// Fill-ahead horizon in FAS ticks (256 us at 16 MHz).
#define PICO_DMA_HORIZON_TICKS 4096
// Position checkpoint spacing.
#define PICO_DMA_CHECKPOINT_WORDS 32
#define PICO_DMA_CHECKPOINT_COUNT \
  (PICO_DMA_RING_WORDS / PICO_DMA_CHECKPOINT_WORDS)

// A period pattern holds at most 10 rises + 10 explicit falls.
#define PICO_DMA_MAX_PATTERN_WORDS 32

// Word layout: [delta:12][port:20].
// Port bits: bit (2*i) = stepper i step, bit (2*i+1) = stepper i dir.
// Word lasts (delta + 1) ticks.
static inline uint32_t pico_dma_make_word(uint32_t port, uint16_t delta) {
  return ((uint32_t)delta << PICO_DMA_DELTA_SHIFT) |
         (port & PICO_DMA_PORT_MASK);
}
static inline uint32_t pico_dma_word_port(uint32_t word) {
  return word & PICO_DMA_PORT_MASK;
}
static inline uint16_t pico_dma_word_delta(uint32_t word) {
  return (uint16_t)(word >> PICO_DMA_DELTA_SHIFT);
}
static inline uint32_t pico_dma_word_duration(uint32_t word) {
  return (uint32_t)pico_dma_word_delta(word) + 1u;
}
static inline uint32_t pico_dma_step_bit(uint8_t stepper) {
  return (1u << (2u * stepper));
}
static inline uint32_t pico_dma_dir_bit(uint8_t stepper) {
  return (1u << (2u * stepper + 1u));
}

// Slots moved from the CPU GPIO dir to the port mask. Kept as a name for the
// queue layer; no separate CPU drain macro is needed once the dir bit is in
// the stream.
#define PICO_DMA_DIR_DRAIN_TICKS 0

#endif  // PD_PICO_PICO_DMA_CONSTANTS_H
