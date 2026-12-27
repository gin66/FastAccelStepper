#if defined(SUPPORT_RP_PICO_DMA)

#include "pd_pico/pico_dma_pio.h"

#include "hardware/clocks.h"

void pico_dma_pio_build_program(uint16_t code[PICO_DMA_PIO_PROGRAM_LENGTH]) {
  code[0] = (uint16_t)pio_encode_pull(false, true);
  code[1] = (uint16_t)pio_encode_out(pio_pins, PICO_DMA_PORT_BITS);
  code[2] = (uint16_t)pio_encode_out(pio_y, PICO_DMA_DELTA_BITS);
  code[3] = (uint16_t)pio_encode_jmp_not_y(5);
  code[4] = (uint16_t)pio_encode_jmp_y_dec(6);
  code[5] = (uint16_t)pio_encode_jmp(0);
  code[6] = (uint16_t)(pio_encode_jmp(4) | pio_encode_delay(3));
}

bool pico_dma_pio_clkdiv(uint32_t sys_clk_hz, uint32_t* div_int,
                         uint8_t* div_frac8) {
  if (sys_clk_hz == 0) {
    return false;
  }
  uint64_t scaled = (uint64_t)sys_clk_hz * 256ull;
  if ((scaled % 80000000ull) != 0) {
    return false;
  }
  uint64_t div = scaled / 80000000ull;
  uint32_t integer = (uint32_t)(div >> 8);
  uint8_t frac = (uint8_t)(div & 0xff);
  if (integer == 0 || integer > 65535u) {
    return false;
  }
  *div_int = integer;
  *div_frac8 = frac;
  return true;
}

bool pico_dma_pio_load(PIO pio, uint sm, uint out_base, uint32_t div_int,
                       uint8_t div_frac8) {
  uint16_t code[PICO_DMA_PIO_PROGRAM_LENGTH];
  pico_dma_pio_build_program(code);

  pio_program_t program = {};
  program.instructions = code;
  program.length = PICO_DMA_PIO_PROGRAM_LENGTH;
  program.origin = 0;
  program.pio_version = 0;
#if PICO_PIO_VERSION > 0
  program.used_gpio_ranges = 0;
#endif
  if (!pio_can_add_program_at_offset(pio, &program, 0)) {
    return false;
  }
  int offset = pio_add_program_at_offset(pio, &program, 0);
  if (offset != 0) {
    return false;
  }

  pio_sm_config c = pio_get_default_sm_config();
  sm_config_set_wrap(&c, PICO_DMA_PIO_WRAP_TARGET, PICO_DMA_PIO_WRAP);
  sm_config_set_out_pins(&c, out_base, PICO_DMA_PORT_BITS);
  sm_config_set_out_shift(&c, true, false, 32);
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
  sm_config_set_clkdiv_int_frac8(&c, div_int, div_frac8);
  if (pio_sm_init(pio, sm, 0, &c) != PICO_OK) {
    return false;
  }
  return true;
}

void pico_dma_pio_configure_pins(PIO pio, uint sm, uint out_base) {
  for (uint i = 0; i < PICO_DMA_PORT_BITS; i++) {
    pio_gpio_init(pio, out_base + i);
  }
  pio_sm_set_consecutive_pindirs(pio, sm, out_base, PICO_DMA_PORT_BITS, true);
  pico_dma_pio_set_pins_low(pio, sm, out_base);
}

void pico_dma_pio_set_pins_low(PIO pio, uint sm, uint out_base) {
  uint64_t mask = ((uint64_t)1u << PICO_DMA_PORT_BITS) - 1u;
  pio_sm_set_pins_with_mask64(pio, sm, 0, mask << out_base);
}

#endif  // defined(SUPPORT_RP_PICO_DMA)
