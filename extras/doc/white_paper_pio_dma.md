# White paper: Pico DMA driver — one PIO state machine for 16 steppers

[Back to README](../../README.md) | [Pico platform](platforms/pico.md) | [Current PIO driver](pico_pio.md)

Status: design, not yet implemented. This document is the source of truth for
the `pico_dma` driver (compile-time flag `SUPPORT_RP_PICO_DMA`). The todo
entry is [070_pico_dma_driver.md](../todo/070_pico_dma_driver.md).

## 1. Summary

An alternative driver for RP2040/RP2350:

- **One PIO state machine**, fed by **one DMA channel** from a **single
  ring buffer with hardware address wrap**.
- Up to **16 steppers** share that state machine — more than the current
  driver (4 state machines per PIO block → 8 steppers on RP2040), while
  leaving the remaining PIO blocks free for the application.
- The DMA streams 32-bit words: **16-bit GPIO mask + 16-bit time delta**.
  The PIO program just reads the next word and drives all 16 pins in
  parallel — an event-driven variant of the ESP32 `i2s_mux` idea, but with
  per-event time deltas instead of a fixed sample grid.
- Direction pins stay plain CPU GPIOs, written by the filler ("controller"
  control, as in the other drivers). No position counting in PIO:
  `getCurrentPosition()` is derived in software from the DMA playhead.

The ESP32 I2S driver (`i2s_fill.cpp`, `i2s_manager.cpp`) is **reference
only** — this driver uses no I2S peripheral.

## 2. Goals / non-goals

Goals:

1. 16 steppers on a single state machine, step rates up to the library
   maximum (200 kHz, `max_speed_in_ticks = 80`).
2. CPU load proportional to fill cadence, not to step rate (no per-step
   interrupt, no per-step FIFO put).
3. Deterministic, bounded-time `getCurrentPosition()` (no FIFO drain loop —
   the todo 185 failure class).
4. `forceStop()` aborts the stream: no leaked in-flight steps (better than
   the I2S drivers).
5. Testable on PC first (pure fill logic + mock DMA consumer), then on
   hardware with the Saleae harness.

Non-goals:

- Multiple state machines / multiple DMA streams (design keeps the door
  open, v1 is exactly one SM).
- Direction or position inside the PIO program.
- A `.pio` source file — the program is assembled at runtime like
  `stepper_make_program()` (`src/pd_pico/pico_pio.cpp:92`).

## 3. Architecture

```mermaid
flowchart LR
  subgraph CPU
    E[FasNAxis / RampGenerator] --> Q[16x StepperQueue ring]
    Q --> F[Event-merge filler<br/>pico_dma_fill.cpp]
    F -->|writes| R[(Ring buffer<br/>power-of-two, DMA wrap)]
    F -->|GPIO writes| D[Dir pins<br/>CPU GPIO]
    T[Fill cadence<br/>timer / DMA IRQ] --> F
    R -->|read_addr| P[Playhead → position]
  end
  R -->|DREQ paced| DMA[DMA channel]
  DMA -->|32-bit words| FIFO[TX FIFO 4/8 words]
  FIFO --> SM[PIO SM @ 80 MHz]
  SM -->|OUT PINS 16| G[GPIO window, 16 step pins]
```

Data flow: the filler polls all active queues for their next rising edge,
merges them into one timeline, and writes words into the ring. The DMA
streams the ring into the PIO TX FIFO, paced by `DREQ_PIOx_TX0`. The PIO
applies each word's mask to 16 pins and waits out its delta.

## 4. Word format

```
bit 31          16 15           0
    [ delta, 16 bits ][ mask, 16 bits ]
```

| Field | Bits | Meaning |
| --- | --- | --- |
| `mask` | 15:0 | Level of the 16 GPIOs of the window during this word's interval. Bit i = stepper i's step pin. |
| `delta` | 31:16 | Duration of the interval, in FAS ticks of 1/16 MHz — see §5. Word lasts `(delta + 1)` ticks. |

`out` shifts the OSR to the right (SDK default), so the low half (`mask`)
comes out first.

Semantics: the mask is applied, then held for the delta. A step pulse is
therefore two events: a rise word (step bit set) and a fall word (bit
cleared); a fall may merge with another stepper's rise in one word.

## 5. Timing model

### 5.1 State machine clock = 80 MHz

The SM is clocked with `sm_config_set_clkdiv()` so that **1 PIO cycle =
12.5 ns**, i.e. exactly **5 PIO cycles = 1 FAS tick (1/16 MHz)**.

| clk_sys | clkdiv = clk_sys / 80 MHz | exact in 16.8 fixed point? |
| --- | --- | --- |
| 100 MHz | 1.25 | yes (320/256) |
| 120 MHz | 1.5 | yes (384/256) |
| 125 MHz (RP2040 default) | 1.5625 | yes (400/256) |
| 150 MHz (RP2350 default) | 1.875 | yes (480/256) |
| 160 MHz | 2.0 | yes (512/256) |
| 133 MHz | 1.6625 | **no** (425.6) |

Init checks `clk_sys % 80 MHz` representability and falls back (documented
limitation; the default clocks of both chips are exact).

Note on the existing driver: `pio_calc_loops()` (`pico_pio.cpp:54-78`)
names its result `cycles_in_80MHz`, but it converts to **clk_sys** cycles.
The name is historical. The new driver really runs the SM at 80 MHz.

### 5.2 Word duration = (delta + 1) × 1/16 MHz

Because the SM runs at 80 MHz and the delay loop advances 5 cycles per
iteration, the delay field is expressed directly in FAS ticks — the
internal resolution of FastAccelStepper (`TICKS_PER_S = 16000000`).
Conversion from queue ticks is plain integer arithmetic; no fractional
carry is needed anywhere.

Candidate program (5 words, runtime-assembled):

```
0: pull block       ; 1 cycle — stalls when the FIFO is empty
1: out pins, 16     ; 1 cycle — apply mask
2: out y, 16        ; 1 cycle — delta into Y
3: jmp y-- [4]      ; 5 cycles per execution (delay field 4)
4: jmp 0 [1]        ; 2 cycles — back to pull
```

Cycle accounting (`jmp y--` semantics: test, then decrement; jump taken
when the value was non-zero before the decrement — see `pico_pio.md`
"Cycle rules"): with `Y = delta`, the loop executes `delta + 1` times.

```
overhead  = pull + out + out + jmp 0   = 1 + 1 + 1 + 2      = 5 cycles = 1 tick
loop      = (delta + 1) x 5                                       = (delta + 1) ticks
total     = (delta + 2) ticks  →  program Y = delta - 1
```

So the filler writes `Y = delta - 1` and the word lasts exactly
`(delta + 1)` ticks. **`delta >= 1`**; the minimum word is 2 ticks =
125 ns. The exact instruction-level fit (delay fields, `Y = delta - 1`)
is confirmed by the PC cycle-accounting test and Saleae measurement, in
the same way `LOOP_OVERHEAD`/`LOOP_PREAMBLE` are calibrated for the
current driver.

The "+1 tick for pull/out" is the design point: `pull` and `out` are not
free, but they are absorbed into the encoding instead of being tracked as
a remainder.

### 5.3 Delta range

| | |
| --- | --- |
| min delta | 1 → word = 2 ticks = 125 ns |
| max delta | 65535 → word = 65536 ticks = **4.096 ms** |
| max word rate | 80 MHz / 10 cycles = 8 M words/s |

Longer intervals are split into several words by the filler (§8).

## 6. DMA: one ring buffer, hardware wrap

### 6.1 Wrap

From `src/rp2_common/hardware_dma/include/hardware/dma.h`,
`channel_config_set_ring()`:

> Size of address wrap region. If 0, don't wrap. For values n > 0, only
> the lower n bits of the address will change. This wraps the address on
> a (1 << n) byte boundary, facilitating access to naturally-aligned ring
> buffers. Ring sizes between 2 and 32768 bytes are possible (size_bits
> from 1 - 15)

The DMA is configured with `channel_config_set_ring(&c, false, size_bits)`
(read side), `channel_config_set_read_increment(&c, true)`, 32-bit
transfers, and `channel_config_set_dreq(&c, DREQ_PIOx_TX0)`. The read
pointer cycles through one power-of-two buffer forever — **no descriptor
chain, no ping-pong, no second buffer**. Largest ring: 32768 bytes =
8192 words.

### 6.2 Refill cadence — options

The filler must keep the region between `read_addr` and the write head
valid. Options:

| # | Mechanism | Pros | Cons |
| --- | --- | --- | --- |
| A | `TRANS_COUNT` very large (RP2040: up to 2²³² words; RP2350 endless mode), refill from a 1–2 ms fill call that reads `read_addr` | No DMA IRQ at all; nothing can stop the stream; simplest | Fill cadence is timer-driven; must stay ahead of `read_addr` |
| B | `TRANS_COUNT` = segment size, completion IRQ rewrites the count and fills the freed segment | IRQ cadence = segment cadence | DMA stops at count 0; the gap (IRQ latency) must be bridged by the TX FIFO; count must be rewritten first in the handler |
| C | Two channels chained over the same buffer | Hardware chaining, no stop between segments | Two channels, count reload race on self-retrigger; more complex |

**Recommendation: A.** The stream never stops, `read_addr` is always
available, and the fill call can be shared with the existing
`manageSteppers()` cadence or run on its own repeating timer. Option B is
the fallback if measurement shows cadence A cannot keep the fill-ahead
horizon.

### 6.3 Force stop and errata

`forceStop()`: `dma_channel_abort()`, clear the PIO TX FIFO, force all 16
pins low (`pio_sm_set_pins` + pindirs), reset filler and scan state.

- **RP2040-E13**: aborting a channel with transfers in flight may raise a
  spurious completion IRQ — disable/ack/re-enable the channel IRQ around
  the abort (pattern in the `dma_channel_abort()` SDK documentation).
- **RP2350-E5**: clear the enable bit of the aborted channel and any
  chained channels before the abort.

Unlike the I2S drivers (which stream from a DMA buffer and leak the
in-flight steps, see AGENTS.md SR_25/SR_30), aborting here discards the
ring contents: no steps after `forceStop()`.

### 6.4 Open: does the DMA prefetch?

The DMA performs one read and one write per clock and has a `BURST_LEN`
field in `CTRL`; the PIO TX FIFO holds 4 words (8 with
`pio_sm_set_fifo_join(..., PIO_FIFO_JOIN_TX)`). How far `read_addr` leads
the actual pin output — burst length + FIFO occupancy + the word
currently executing — is **not derivable from the datasheet alone** and
is a hardware measurement item (§13).

## 7. Playhead and getCurrentPosition()

**Which address is being processed?** `dma_hw->ch[ch].read_addr` is a live
register, readable at any time, plus `dma_channel_is_busy()`. With the
ring wrap it is directly convertible to an index into the ring. That is
the playhead.

Lead of `read_addr` over the wire = (measured, §6.4) FIFO depth + burst +
current word.

Software position, no PIO involvement:

- The filler records `emitted_signed[i]` per stepper at every rise it
  writes (±1 from `count_up`).
- Each ring region carries a **sign side array** (`uint16_t` per word,
  bit i = sign of stepper i's rise in that word), written alongside the
  words.
- A scan advances from the last scanned index up to the word at
  `read_addr` (completed words + offset within the current word) and
  updates `consumed_signed[i]` from mask bits + signs.
- `getCurrentPosition() = queue_end.pos - (emitted_signed - consumed_signed)`
  read under `fasDisableInterrupts()`.

The scan runs in the fill cadence and on demand; the on-demand delta is
bounded by one cadence period (worst case one ring's worth of words, still
a bounded loop — never a "drain until empty" loop like the 2.0.1 bug,
todo 185). The `pos_offset` reconciliation hook of
`queue_add_entry.cpp:71-76` is reused.

## 8. Fill algorithm (pure logic, PC-testable)

`src/pd_pico/pico_dma_fill.cpp` — no hardware includes, modeled on
`i2s_fill.cpp` but event-driven instead of frame-gridded.

Per stepper (16): countdown to the next **L→H** edge, step period,
`steps_left` in the current queue entry, high/low phase, mask bit, dir
level.

Loop until the write head reaches the fill-ahead horizon or the ring is
full:

1. Pull queue entries as needed (`steps == 0` entries are pure delays;
   `toggle_dir` entries write the dir GPIO — §9).
2. **Poll all active steppers**: next event = `min(t_rise, t_fall)`.
3. Emit one word: `mask` = steppers currently high, `delta` = time to the
   next event (split so no word exceeds the remaining horizon).
4. On a rise, choose the high time within the **range
   `[MIN_HIGH_US, period/2]`**: if the next global event falls inside the
   range, place the falling edge there so the fall merges into that
   event's word; otherwise use `MIN_HIGH_US`. The range is what makes the
   merge possible — a fixed pulse width would not.
5. Idle (no queued work): emit `mask = 0` words up to the horizon.

### Fill-ahead horizon H (replaces a block budget)

The filler never writes more than **H of wall time** ahead of
`read_addr`:

- DMA can never reach not-yet-written words (no stale data),
- `getCurrentPosition()`/dir logic know the exact worst-case lead,
- the dir drain pause (§9) is bounded by H,
- injection latency for new commands = H.

H is a constant in ticks (e.g. ~2–3 ms; must stay below 65535 ticks =
4.096 ms so the drain pause fits `uint16_t`). There is **no per-block
time budget**: block/segment structure only exists as the refill cadence
(§6.2), and idle words are capped by H, not by a block size.

Capacity: at the library maximum, 16 steppers × 200 kHz × 2 words =
6.4 M words/s worst case (unsynchronized phases); the format allows 8 M
words/s (10 cycles/word at 80 MHz) — feasible with margin. Ring capacity
at full load (8192 words) = ~1.3 ms of stream, i.e. the ring itself caps
H below the horizon constant; the effective lead is
`min(H, ring_words / word_rate)`.

## 9. Direction

Dir pins are **not** in the mask. The filler writes them as CPU GPIOs
(`SET_DIRECTION_PIN_STATE`) when it reaches a `toggle_dir` queue entry —
the `i2s_fill.cpp:136-141` pattern.

Because the write happens at fill time, it leads the wire by the
fill-ahead horizon W. The classic buffered-driver drain pause applies:
the planner injects a pause of at least W before the direction change
(`addDirChangePauseToQueue()`, `BEFORE_DIR_CHANGE_DELAY_TICKS(q)`), so
that all old-direction steps have played by the time the GPIO flips.
Reference values: I2S uses `I2S_DIR_DRAIN_US = 1200` for a measured lead
of 677…1096 µs (`i2s_constants.h:41-46`).

Options:

- **Static**: `PICO_DMA_DIR_DRAIN_TICKS = H + margin` (constant, simple).
- **Dynamic**: the macro computes the live fill-ahead from `read_addr`
  and the write head at the moment of the dir change.

`AFTER_DIR_CHANGE_DELAY_TICKS` ≈ 0: the drain pause already covers
`MIN_DIR_DELAY_US` of setup before the first new-direction step. Dir
setup time before the first new step is guaranteed by the pause plus the
horizon.

v2 option (not in v1): align dir changes to refill boundaries and flip
from the fill call that starts that segment → drain drops to the fill
cadence.

## 10. Lifecycle

- `startQueue()`: pre-fill the region ahead of `read_addr`, arm the DMA
  (§6.2-A), enable the SM.
- `isRunning()`: DMA busy or write head ahead of the playhead with pending
  work.
- Fill cadence: dedicated 1–2 ms repeating timer, or the existing
  `manageSteppers()` source (`fas_init_engine()`, FreeRTOS task or alarm
  pool — shared with the current driver) if measurement shows 4 ms plus a
  larger H is acceptable.
- **Underrun**: `pull block` stalls and the pins hold the last mask; a
  stall during a high phase means a stretched pulse. Mitigations: the
  horizon keeps the DMA fed, the FIFO (8 words) bridges cadence jitter,
  plus an underrun counter (diagnostic) and an optional watchdog that
  forces pins low. Known failure mode, documented like the I2S leaked
  steps.

## 11. Resources

| Resource | Amount |
| --- | --- |
| PIO state machines | 1 (any PIO block with a free SM) |
| PIO program | 5 words |
| DMA channels | 1 |
| Ring buffer | ≤ 8192 words (32768 bytes wrap limit); proposed 2048–4096 words |
| Sign side array | 2 bytes × ring words |
| Queues | `NUM_QUEUES = 16`, `QUEUE_LEN = 32` |
| Pins | 16 contiguous GPIOs (window base configurable, default 0), dir pins arbitrary |
| IRQs | none required (option A); DMA IRQ0 if option B |

## 12. Comparison with the current Pico driver

| | current `pd_pico` | `pico_dma` |
| --- | --- | --- |
| Steppers per SM | 1 | up to 16 |
| Steppers per chip | 8 (RP2040) / 12 (RP2350) | 16 |
| Feeding | CPU per command (TX FIFO IRQ) | DMA, fill per cadence |
| CPU cost vs. step rate | per FIFO put | independent |
| Dir | CPU GPIO, FIFO-drain pause (4 words) | CPU GPIO, horizon drain pause |
| Position | PIO pushes to RX FIFO | software scan of consumed words |
| forceStop | clears FIFO, in-flight command lost | aborts DMA, ring discarded |
| PIO blocks consumed | all free SMs of a block | 1 |

## 13. Verification plan

### Phase 1 — PC-based test (first)

`extras/tests/pc_based/test_33.cpp` (+ `test_34`), following the
`test_21`/`test_22` pattern (include the pure fill source, mock the
consumption side):

- mock DMA consumer walks the word stream, reconstructs the 16 pin
  timelines;
- assert: pulse widths within `[MIN_HIGH, period/2]`, step periods equal
  to the commanded ticks (cycle-exact, including the `delta - 1`
  encoding), no delta > 65535, horizon respected, idle handling,
  `steps == 0` pauses, dir stable per direction run and drain pause
  honored, `forceStop()` resets state;
- `getCurrentPosition()` monotonic and bounded-time during a move
  (arch-independent form of todo 185);
- stress: 16 steppers at 200 kHz — fill time per cadence measured against
  the cadence budget.
- Run: `make -C extras/tests/pc_based`.

### Phase 2 — hardware implementation

Queue/DMA/PIO glue per §3–§11; PlatformIO envs from
`extras/ci/build_matrix.yaml` (`-DSUPPORT_RP_PICO_DMA`); smoke test on
RP2040 and RP2350.

### Phase 3 — hardware measurements + Saleae test

- **Measure `read_addr` lead** (§6.4): toggle a spare GPIO in the fill
  call, snapshot `read_addr`, capture with the Saleae; vary load.
- **Measure dir drain** (§9): reversal scenario → set
  `PICO_DMA_DIR_DRAIN_TICKS` from the measurement (as I2S did).
- **Verify loop calibration** (§5.2): pulse width and period on the wire
  vs. the PC model, at several clocks (125/150 MHz).
- Register driver `pio_dma` in the harness (`common/saleae_app.cpp`,
  `--driver pio_dma`); the channel map must use the 16 GPIOs of the
  window. Run SR_00–SR_31 plus `scale`/`sync`, and new scenarios:
  reversal, `POS` during a move, long-run underrun soak, 16-stepper
  max-rate scale, first-step skew. Regenerate
  `reports/rpipico2_platform_matrix.md`.

### Phase 4 — documentation and CI

This whitepaper → implemented status; `platforms/pico.md` usage limits
(16 steppers, 1 SM, trade-offs); `README.md` driver table; example
sketch; CI envs.

## 14. Open questions

1. DMA burst behavior and exact `read_addr` lead (§6.4) — measurement.
2. Exact instruction-level delta fit (§5.2) — PC cycle test.
3. clkdiv fallback for non-multiple clk_sys (e.g. 133 MHz) — reject or
   convert with carry?
4. H (fill-ahead horizon) and fill cadence values — measurement (§13).
5. Dir drain static vs. dynamic (§9).
6. Ring size (words) vs. memory — 2048 vs 4096 vs 8192.

## 15. Alternatives considered

- **Descriptor chain / ping-pong (I2S style)**: works, but needs N
  buffers and N descriptors where the ring wrap needs one buffer —
  rejected per the wrap capability of the DMA.
- **Fixed sample grid (I2S mux style)**: frame-quantized timing, minimum
  speed limits (I2S mux: 400 ticks) — rejected; event deltas have no
  quantization floor beyond the 125 ns minimum word.
- **Dir in the mask**: perfect synchronization, but halves the stepper
  count to 8 and the user explicitly keeps dir on a CPU GPIO — rejected
  for v1.
- **Per-block time budget**: replaced by the fill-ahead horizon (§8) —
  the horizon bounds what actually matters (lead, injection latency, dir
  drain) without fixing a block's wall time.
