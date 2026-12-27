# 070 — Pico DMA driver: one PIO state machine for 16 steppers

**Tokens** ~150 k  **Effort** 2–3 d

## Problem

The current Pico driver (`src/pd_pico/`) uses **one PIO state machine per
stepper** and claims every free state machine of a PIO block
(`claim_pio_resources()`, `pico_queue.cpp:95-162`): 4 steppers per block,
8 steppers on RP2040, 12 on RP2350 (7 and 11 with FreeRTOS). The CPU feeds
every command into the TX FIFO from a level IRQ.

An alternative: **one** state machine, **DMA-driven**, serving up to
**16 steppers** — more steppers than today, one SM instead of eight, and
the other PIO blocks stay free for the application.

Design (source of truth: [white_paper_pio_dma.md](../doc/white_paper_pio_dma.md)):

- One 32-bit word = **16-bit GPIO mask + 16-bit delta**; the PIO program
  (origin 0: `pull` / `out pins,16` / `out y,16` / `jmp !y` / `jmp y--`)
  drives all 16 pins. Word lasts `(delta + 1)` ticks, minimum 1 tick.
  Event-driven variant of the ESP32 `i2s_mux` idea (reference only — no
  I2S here).
- **4096-word ring** (index mask 12 bits, indices 0…4095). DMA `size_bits`
  is 14 because the wrap is in bytes (16384, 16384-aligned). `size_bits`
  12 would wrap every 1024 words. The mask does not reload `TRANS_COUNT`.
  RP2350: one channel, endless mode. RP2040: two channels, each counted
  for one lap of 4096, chained. A write to `TRANS_COUNT` while busy
  stores the reload only, so the live count cannot be topped up. Not
  `TRANS_COUNT = 0xFFFFFFFF`.
- Playhead: `TRANS_COUNT` on RP2040 (erratum E12), `READ_ADDR` on RP2350,
  then minus the TX FIFO and the word already pulled.
- Worst case: 16 steppers at 200 kHz (80 ticks) with distinct rise ticks
  of that same period. Falls merge into the next rise, so one 16-word
  pattern repeats at 3.2M words/s. A 256-word ring is 16 periods (80 µs,
  12.5 kHz) and is filled by copying that pattern (target under 10
  cycles/word, about 20 µs of CPU for those 80 µs). The allocated ring is
  4096 words: 640 µs at the 32-word / 6.4M pattern, 1.28 ms at the 16-word
  pattern. The fill timer stays at 100 µs.
  Unequal periods are one pattern each, and a word advances only the
  pattern that is due. Horizon H = 256 µs.
- Dir stays a CPU GPIO (drain pause like `I2S_DIR_DRAIN_US`); position is
  computed in software from the consumed words (sign side array) —
  bounded-time `getCurrentPosition()`, no FIFO drain loop (todo 185
  class).

## Plan

### Phase 1 — PC-based test (first)

- `extras/tests/pc_based/test_33.cpp` (+ `test_34` if split): include the
  pure fill source (`pico_dma_fill.cpp`), mock the DMA consumer, decode
  the word stream back to 16 pin timelines.
- Assert: even-stagger 16×80 ticks → 16 words/period, duration 5, one-bit
  masks, rise-to-rise 80, and that stream is one pattern repeated. The
  same `ticks` reloads `steps_left` without a rebuild; a new period, a
  pause, or `toggle_dir` rebuilds. A batch stops at min `steps_left`, at
  H, and 8 words before the playhead. A rise cluster inserts one fall so
  high time stays ≤ `period/2`; `delta = T - 1` including 0; horizon
  ≤ 4096 ticks; idle, `steps == 0`, dir drain, `forceStop()`, position
  walk ≤ 32 words. Cycle counts are a Pico measurement, not a PC timing.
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

- Register driver `pio_dma` in the harness. The Saleae has 8 channels, so
  a capture probes 8 pins of the window. Run SR_00–SR_31 + `scale`/`sync`
  on that probe. 16×200 kHz is the on-board filler benchmark.
- New scenarios: reversal (measure dir drain → set
  `PICO_DMA_DIR_DRAIN_TICKS`), `POS` during a move (feeds todo 185),
  underrun soak, 16-stepper max-rate scale, first-step skew.
- Hardware measurements: FIFO lead of the playhead over the pin, loop
  calibration at 125/150 MHz, filler cycles (equal-period copy vs. 10
  cycles/word; 16 distinct periods near 80 ticks on the §8.3 path).

### Phase 4 — docs/CI

- Whitepaper → implemented; `platforms/pico.md` limits, `README.md`
  table, example, CI envs.

## Open items (measurement)

1. FIFO lead of the playhead index over the pin (§6.4 of the whitepaper).
2. §5.2 on the wire at 125/150 MHz (one `clk_sys` of fractional-divider jitter).
3. Filler cycles. Equal period: under 10 cycles/word (§8.2 of the
   whitepaper). Sixteen distinct periods near 80 ticks: the one-pattern
   advance. A miss is fixed in the filler; 16×200 kHz stays required.
4. Dir drain static vs. dynamic, after the lead measurement.
