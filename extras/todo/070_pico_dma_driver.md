# 070 — Pico DMA driver: one PIO state machine for 16 steppers

**Tokens** ~150 k  **Effort** 2–3 d

## Problem

The current Pico driver (`src/pd_pico/`) uses **one PIO state machine per
stepper** and claims every free state machine of a PIO block
(`claim_pio_resources()`, `pico_queue.cpp:95-162`): 4 steppers per block,
8 steppers on RP2040, 12 on RP2350 — and all PIO blocks of the chip are
consumed. The CPU feeds every command into the TX FIFO from a level IRQ.

An alternative: **one** state machine, **DMA-driven**, serving up to
**16 steppers** — more steppers than today, one SM instead of eight, and
the other PIO blocks stay free for the application.

Design (source of truth: [white_paper_pio_dma.md](../doc/white_paper_pio_dma.md)):

- One 32-bit word = **16-bit GPIO mask + 16-bit delta**; the PIO program
  (`pull` / `out pins,16` / `out y,16` / delay loop) reads the next word
  and drives all 16 pins in parallel. Event-driven variant of the ESP32
  `i2s_mux` idea (reference only — no I2S here), with time deltas instead
  of a fixed sample grid.
- Delta in FAS ticks: word = `(delta + 1) × 1/16 MHz`, SM clocked to
  80 MHz (5 cycles = 1 tick), so `pull`/`out` overhead is absorbed into
  the encoding; integer conversion everywhere; delta ≤ 4.096 ms.
- **One DMA channel, one power-of-two ring buffer, hardware address wrap**
  (`channel_config_set_ring()` — no descriptor chain, no ping-pong).
  Playhead = live `dma_hw->ch[ch].read_addr`.
- The filler polls all active steppers for the next L→H time and an H→L
  range `[MIN_HIGH, period/2]` (the range lets a falling edge merge with
  the next event's word), merges them into one timeline, and never writes
  more than a fill-ahead horizon H ahead of the playhead.
- Dir stays a CPU GPIO (drain pause like `I2S_DIR_DRAIN_US`); position is
  computed in software from the consumed words (sign side array) —
  bounded-time `getCurrentPosition()`, no FIFO drain loop (todo 185
  class).

## Plan

### Phase 1 — PC-based test (first)

- `extras/tests/pc_based/test_33.cpp` (+ `test_34` if split): include the
  pure fill source (`pico_dma_fill.cpp`), mock the DMA consumer, decode
  the word stream back to 16 pin timelines.
- Assert: pulse widths in `[MIN_HIGH, period/2]`, cycle-exact step
  periods, delta ≤ 65535, horizon respected, idle and `steps == 0`
  handling, dir drain honored, `forceStop()` reset, monotonic and
  bounded-time `getCurrentPosition()` during a move, and a 16-stepper
  200 kHz fill-deadline stress.
- Pattern: `test_21.cpp`/`test_22.cpp` (mock manager + included fill
  logic). Gate: `make -C extras/tests/pc_based`.

### Phase 2 — HW implementation

- `src/pd_pico/pico_dma_{constants,fill,pio,queue}.*` +
  `pd_config_dma.h`; dispatch via `SUPPORT_RP_PICO_DMA` in
  `fas_arch/common_rp_pico.h` and `fas_queue/stepper_queue.h`; sibling
  arm in `queue_add_entry.cpp`.
- PlatformIO envs from `extras/ci/build_matrix.yaml`
  (`-DSUPPORT_RP_PICO_DMA`); flash on RP2040 + RP2350, smoke test.

### Phase 3 — Saleae-based test

- Register driver `pio_dma` in the harness (channel map = the 16 GPIOs of
  the window); run SR_00–SR_31 + `scale`/`sync`.
- New scenarios: reversal (measure dir drain → set
  `PICO_DMA_DIR_DRAIN_TICKS`), `POS` during a move (feeds todo 185),
  underrun soak, 16-stepper max-rate scale, first-step skew.
- Hardware measurements: DMA burst / `read_addr` lead, loop calibration
  at 125/150 MHz, fill cadence vs. horizon.

### Phase 4 — docs/CI

- Whitepaper → implemented; `platforms/pico.md` limits, `README.md`
  table, example, CI envs.

## Open items (measurement, not design)

1. DMA burst length / FIFO lead of `read_addr` vs. the wire (datasheet
   insufficient — HW test).
2. Exact instruction-level delta fit (`Y = delta - 1`, delay fields).
3. clkdiv fallback for clk_sys not a multiple of 80 MHz (e.g. 133 MHz).
4. Fill-ahead horizon H + fill cadence; dir drain static vs. dynamic.
