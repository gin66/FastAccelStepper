#ifndef PD_PICO_PICO_DMA_PIO_H
#define PD_PICO_PICO_DMA_PIO_H

#include <stdint.h>

#include "hardware/pio.h"
#include "pd_pico/pico_dma_constants.h"

// Program words, origin 0. See extras/doc/white_paper_pio_dma.md (updated
// 12-bit delta / 20-bit port layout):
//   0: pull block
//   1: out pins, 20
//   2: out y, 12
//   3: jmp !y, 5
//   4: jmp y--, 6
//   5: jmp 0
//   6: jmp 4 [3]
// wrap_target = 0, wrap_at = 4. Each word lasts 5 * (delta + 1) PIO cycles.
#define PICO_DMA_PIO_PROGRAM_LENGTH 7
#define PICO_DMA_PIO_WRAP_TARGET 0
#define PICO_DMA_PIO_WRAP 4

void pico_dma_pio_build_program(
    uint16_t code[PICO_DMA_PIO_PROGRAM_LENGTH]);

bool pico_dma_pio_clkdiv(uint32_t sys_clk_hz, uint32_t* div_int,
                         uint8_t* div_frac8);

// Load the program at offset 0 and configure the state machine (disabled).
bool pico_dma_pio_load(PIO pio, uint sm, uint out_base, uint32_t div_int,
                       uint8_t div_frac8);

// Configure the 20-pin output window and drive it low.
void pico_dma_pio_configure_pins(PIO pio, uint sm, uint out_base);
void pico_dma_pio_set_pins_low(PIO pio, uint sm, uint out_base);

#endif  // PD_PICO_PICO_DMA_PIO_H
