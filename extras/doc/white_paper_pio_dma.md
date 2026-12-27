# White paper: Pico DMA driver — one PIO state machine

[Back to README](../../README.md) | [Pico platform](platforms/pico.md) | [Current PIO driver](pico_pio.md)

Status: implemented as an optional driver behind `-DSUPPORT_RP_PICO_DMA`
(`src/pd_pico/pico_dma_*.cpp`). Verified on RP2040 hardware with the PC tests
(`extras/tests/pc_based/test_33`) and Saleae tests; RP2350 is compile-verified
so far. The implementation uses 10 steppers rather than the original 16:
each word is `[delta:12][port:20]` with two adjacent port bits per stepper
(step and dir), one 4096-word aligned ring (`size_bits = 14`), a 4096-tick
horizon filled every 100 us, and a fixed 16 MHz tick. RP2040 chains two
4096-lap DMA channels; RP2350 uses one endless channel. The pin window is one
consecutive 20-GPIO block with step at `base+2i` and dir at `base+2i+1`.
`src/pd_pico/pico_dma_constants.h` is the source of truth for the implemented
layout and limits; sections below that still describe the original 16-stepper
/ 16-bit-mask design are historical design notes where they differ. The todo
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
2. No per-step interrupt and no per-step FIFO put. The filler runs on a
   timer and writes the ring in batches. At the worst rate a batch is a
   copy of one repeated pattern (§8.2).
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
    R -->|count or READ_ADDR| P[Playhead → position]
  end
  R -->|DREQ paced| DMA[DMA channel]
  DMA -->|32-bit words| FIFO[TX FIFO 4/8 words]
  FIFO --> SM[PIO SM @ 80 MHz]
  SM -->|OUT PINS 16| G[GPIO window, 16 step pins]
```

Data flow: while the active steppers share one period, the filler builds
one pattern of their rises and copies it into the ring (§8.2). Falls merge
into the next rise. Steppers on other periods are further patterns, merged
by which pattern is due next (§8.3). The DMA streams the ring into the PIO
TX FIFO, paced by `DREQ_PIOx_TX0`.
The PIO applies each word's mask to 16 pins and holds it for
`(delta + 1)` ticks.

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

Semantics: the mask is applied, then held for `(delta + 1)` ticks. A falling
edge is merged into the next rise word (§8). A word that only clears bits
is emitted when the gap to the next rise would hold a pin high for longer
than `period/2`. The worst case is one word per distinct rise, not two
words per step.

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

Init accepts the divider when `(clk_sys * 256) / 80 MHz` is an integer
(the 16.8 fixed-point value). That is not "`clk_sys` is a multiple of
80 MHz": 125 MHz is not, and the table is exact. A non-representable
clock (133 MHz) is rejected. Fractional dividers are exact on average;
an edge moves by one `clk_sys`. The PC model counts PIO cycles. A Saleae
check at 125 or 150 MHz allows that one-cycle jitter. Integer dividers
(80 MHz, 160 MHz) do not jitter.

Note on the existing driver: `pio_calc_loops()` (`pico_pio.cpp:54-78`)
names its result `cycles_in_80MHz`, but it converts to **clk_sys** cycles.
The name is historical. The new driver really runs the SM at 80 MHz.

### 5.2 Word duration = (delta + 1) × 1/16 MHz

The SM runs at 80 MHz, so 5 PIO cycles are 1 FAS tick
(`TICKS_PER_S = 16000000`). The stored field is loaded straight into `Y`.
`out` shifts right (set explicitly; do not rely on the SDK default) and
autopull is off. `out y, 16` zero-extends, which the loop needs: a
finished countdown leaves `Y = 0xFFFFFFFF`.

Program (5 words, origin 0, runtime-assembled). Wrap target 0, wrap at 4.
Wrap costs no cycle.

```
0: pull block          ; 1 cycle — stalls when the FIFO is empty
1: out pins, 16        ; 1 — apply mask
2: out y, 16           ; 1 — Y = delta
3: jmp !y, 0 [1]       ; 2 — delta 0: back to pull. Path sum = 5
4: jmp y--, 4 [4]      ; 5 — runs `delta` times, then wraps to pull
```

`jmp y--` tests, then decrements, and is taken when the value was
non-zero (`pico_pio.md`, "Cycle rules"). Delay cycles apply whether or
not the jump is taken. `jmp !y, 0` is an absolute address, so v1 loads
this program at origin 0. A block whose cycle-counter program already
occupies instructions 0–4 cannot host it; pick another PIO block.

| `delta` | path | cycles | ticks |
| --- | --- | --- | --- |
| 0 | `pull`, `out`, `out`, `jmp !y` taken | 5 | 1 |
| n > 0 | those 5, then `jmp y--` n times, wrap | 5 × (n + 1) | n + 1 |

The filler stores `delta = T - 1` for a gap of `T` ticks (`T >= 1`). The
word lasts `(delta + 1)` ticks. There is no second encoding and no
`delta - 1` stored on top of that. The PC test counts these cycles; Saleae
confirms the wire the same way `LOOP_OVERHEAD` / `LOOP_PREAMBLE` were
confirmed for the current driver.

`pull` and `out` are not free. They are the 1-tick floor of every word,
including a 1-tick word, instead of a remainder carried between commands.

### 5.3 Delta range

| | |
| --- | --- |
| min delta | 0 → word = 1 tick = 62.5 ns |
| max delta | 65535 → word = 65536 ticks = **4.096 ms** |
| max word rate | 80 MHz / 5 cycles = 16 M words/s |

Longer intervals are split by the filler (§8). The merged-fall case
(§8.1) is 3.2M words/s. A separate fall per stepper is 6.4M. Both are far
below 16M. The filler sustains them by copying one repeated pattern
(§8.2). The ring is 4096 words: 640 µs of playback at 6.4M words/s.

## 6. DMA: one ring buffer, hardware wrap

### 6.1 Wrap

From `src/rp2_common/hardware_dma/include/hardware/dma.h`,
`channel_config_set_ring()`:

> Size of address wrap region. If 0, don't wrap. For values n > 0, only
> the lower n bits of the address will change. This wraps the address on
> a (1 << n) byte boundary, facilitating access to naturally-aligned ring
> buffers. Ring sizes between 2 and 32768 bytes are possible (size_bits
> from 1 - 15)

Ring: **4096 words** (word-index mask `0xFFF`, indices 0…4095). That is
16384 bytes, so `channel_config_set_ring(&c, false, 14)` — the hardware
mask is on the **byte** address, `size_bits = 14`. The word index is 12
bits. The buffer is 16384-byte aligned. `malloc` is not. `size_bits = 12`
wraps every 4096 bytes, which is 1024 words. The maximum wrap is 32768
bytes (`size_bits = 15`), so 16384 is inside the hardware limit.

```
word index = (dma_addr - base) >> 2     // low 12 bits while size_bits is 14
```

Configuration: read increment, 32-bit transfers, `DREQ_PIOx_TX0`. One
buffer. No descriptor list and no second copy of the samples.

The sign side array is a second allocation of `uint16_t[4096]` (8 KB). It
is not interleaved into the DMA window. Ring plus sign array is 24 KB.

### 6.2 The ring mask does not reload TRANS_COUNT

`channel_config_set_ring` wraps the address only. A 12-bit word index
does not reload `TRANS_COUNT` and does not by itself keep the channel
running.

- **RP2350 can.** Bits 31:28 of `TRANS_COUNT` are `MODE`. Mode `0xF`
  (endless) does not decrement the count. The channel transfers until
  abort, raises no completion interrupt, and does not chain. One channel.
  The ring mask is what returns the address to `base`. Mode `0x0` is the
  RP2040 behaviour: a 28-bit count that halts at 0. Mode `0x1`
  (trigger self) still counts down, then reloads and retriggers, and does
  raise the completion interrupt. v1 uses mode `0xF`. A trigger with mode
  `0xF` and a count of 0 halts immediately, so the count field is written
  non-zero.
- **RP2040 cannot.** `TRANS_COUNT` is a 32-bit count with no mode field.
  It decrements on every transfer and the channel halts at 0. `CHAIN_TO`
  set to the same channel means "do not chain", not self-retrigger. A
  count of `0xFFFFFFFF` only postpones the halt (about 22 minutes at
  3.2M words/s, about 11 minutes at 6.4M) and is not the design.

A write to `TRANS_COUNT` while the channel is busy does not extend the
live remainder. The read returns the live count. The write stores the
reload value, visible in `DBG_TCR`, and that value is copied into the
live counter only when the channel is triggered. A trigger is ignored
while `BUSY` is set, so the CPU cannot top the count up on a running
channel. Letting it reach 0 and retriggering from the completion IRQ is
a restart after the halt. The joined TX FIFO is 8 words, 1.25 µs at
6.4M words/s, and the filler holds interrupts off for up to one pattern
repetition, so that restart does not keep the PIO fed.

RP2040 keeps the stream running with **two channels and one ring**. The
PIO sees a continuous feed. Each channel does reach a count of 0; the
chain starts the other one, and the TX FIFO still holds words across
that handoff.

Each channel's reload count is 4096 (one lap). They chain to each other,
and both are enabled before the first trigger. The CPU triggers only the
first. Both start at `base` with the same read-side wrap. When one live
count reaches 0 it triggers the other, which is idle, and that trigger
loads the reload count. A chain trigger aimed at a channel that is still
busy is ignored, so the two lap counts stay equal. The ring wrap has
already returned the address to `base`. No CPU write is required to
continue. `DREQ` keeps the joined TX FIFO near full (8 words, 1.25 µs at
6.4M words/s), which covers the few bus cycles of the handoff. The
completion IRQ is optional; continuity does not depend on it.

### 6.3 Force stop and errata

Order:

1. Disable the state machine.
2. `dma_channel_abort()` on both channels when two are armed.
3. Clear the PIO FIFOs.
4. Drive the 16 pins low with `pio_sm_set_pins` while the SM is still
   disabled. A live `out pins` would put the old mask back.
5. Reset the filler pattern and the position cursor.

The word already pulled into the SM can still reach `out pins` until
step 1. Abort discards the rest of the ring.

- **RP2040-E13**: aborting a channel with a transfer in flight can raise a
  spurious completion IRQ. Disable, abort, ack, re-enable
  (`dma_channel_abort()` in the SDK).
- **RP2350-E5**: clear the enable bit of the aborted channel and any
  chained channel before the abort.

`i2s_direct` keeps stepping after `XSTOP` because its DMA buffer is
already filled: 67 steps on SR_30, where RMT and MCPWM/PCNT emit 0
(`extras/tests/saleae_based/AGENTS.md`). This driver discards the ring.
The root `AGENTS.md` is not part of the tree.

### 6.4 How far the playhead leads the pin

The RP2040 channel control register has no `BURST_LEN`. A channel issues
one read and one write. The lead is:

- the TX FIFO (4 words, or 8 with `PIO_FIFO_JOIN_TX`),
- one in-flight bus transfer,
- the word the SM has already pulled, if it is not stalled on `pull`.

**RP2040-E12**: do not use `READ_ADDR` / `WRITE_ADDR` to watch progress.
Use `TRANS_COUNT`. With a lap count of 4096 on the busy channel:

```
ring index = 4096 - live TRANS_COUNT     // 0 when the lap has just ended
```

**RP2350** endless mode does not decrement `TRANS_COUNT`, so the index
comes from `READ_ADDR` (the next address the DMA will read). E12 is an
RP2040 erratum.

Pin index = that DMA index, minus the TX level in `FLEVEL`, minus 1 when
the SM is not stalled on `pull`. Those words have been read and have not
reached `out pins`. Phase 3 measures this lead; the formula is what the
measurement checks.

## 7. Playhead and getCurrentPosition()

The playhead is the ring index of §6.4 (count on RP2040, `READ_ADDR` on
RP2350), then adjusted back by the FIFO and the word in the SM. It is not
`READ_ADDR` on both chips, and it is not the pin by itself.

Software position, no PIO position register:

- `emitted_signed[i]` is an `int32_t`, updated by ±1 from `count_up` when
  the filler writes a rise.
- The sign side array is one `uint16_t` per ring word. Bit i is set only
  on the word whose `out pins` is stepper i's rising edge. A pin that
  stays high across a later word has its bit clear. Counting mask levels
  would count that step again.
- Every 32 words the filler stores a checkpoint: the 16 `int32_t`
  consumed-so-far values and the ring index. `getCurrentPosition()` walks
  from the latest checkpoint to the pin index and applies sign bits.
  That walk is at most 32 words, under `fasDisableInterrupts()`.
- `getCurrentPosition() = queue_end.pos - (emitted_signed - consumed_signed)`.

`isRunning()` is true while a rise has been written and not yet consumed,
or a queue entry has steps not yet written. DMA busy is the wrong signal:
idle low words keep the channel busy, and RP2350 endless mode stays busy
forever.

The `pos_offset` store at `queue_add_entry.cpp:71-76` is compiled under
`SUPPORT_RP_PICO`. The DMA arm defines that macro or duplicates the store.
`forceStop()` counts rises whose `out pins` has already executed and
discards the rest.

## 8. Fill algorithm (pure logic, PC-testable)

`src/pd_pico/pico_dma_fill.cpp` — no hardware includes, modeled on
`i2s_fill.cpp` but event-driven instead of frame-gridded.

### 8.1 Worst case

Library maximum: `max_speed_in_ticks = 80` → 200 kHz → **80 ticks**, 5 µs.
Sixteen steppers can place their rising edges on sixteen different ticks
of that same period. The fall of a pulse is merged into the next rise
word, so the stream is **16 words per 80 ticks**.

Even stagger, phases 0, 5, 10, …, 75:

| | |
| --- | --- |
| words | 16 per period, each of duration 5 (`delta = 4`) |
| mask | one bit set; the previous bit clears in that same word |
| high time | 5 ticks = 312.5 ns |
| word rate | 16 × 200 kHz = **3.2M words/s** |

Those 16 words are one pattern, and the pattern repeats for as long as
every stepper keeps this period. A 256-word ring holds 256/16 = 16
periods = **80 µs**. The DMA walks that ring at 12.5 kHz. The filler's
work for one refill is sixteen copies of the same 16 words (§8.2), and
that copy fits in the 80 µs.

A gap longer than `period/2` on a pin that is still high inserts one fall
word (mask clears that bit, sign bit clear, no step). Sixteen rises
crammed into a few ticks, then silence, produce 17 words in the period
(3.4M words/s). One fall for every stepper, on ticks that hit no rise,
produces 32 words in the period (6.4M words/s). Both are still one
repeated pattern, and the same copy writes them. 256 words of the 32-word
pattern are 8 periods, 40 µs of playback.

The ring that is allocated is **4096 words** (§6.1), word-index mask 12
bits:

| pattern | rate | playback of 4096 words |
| --- | --- | --- |
| 16 words/period, falls merged | 3.2M words/s | 256 periods = **1.28 ms** |
| 32 words/period, one fall each | 6.4M words/s | 128 periods = **640 µs** |

640 µs is the refill window for the heavier pattern: a full ring plays
for that long, and the copy has to land inside it. The fill timer stays
at 100 µs and writes the free span, past the 8-word FIFO lead. 100 µs at
6.4M words/s is 640 words, so a full ring is rewritten across several
ticks rather than emptied between them.

Two rises on adjacent ticks are two 1-tick words (`delta = 0`); the
program in §5.2 can represent that. Rises on the same tick share one word
and both step counts decrement.

This high time is the gap to the next rise. It is not a 1–2 µs
`MIN_HIGH`. Sixteen staggered 200 kHz steppers produce 312.5 ns pulses.
A driver that needs a longer step-high will not accept that waveform;
the encoder does not delay the next stepper to stretch it.

### 8.2 Equal period: copy the pattern

One pattern per distinct period. The worst case is a single pattern.

```
struct pattern_word {
  uint32_t word;  // (delta << 16) | mask
  uint16_t sign;  // bit i set only when stepper i rises in this word
};
```

Build, when the set of (stepper, period, phase) changes:

1. Take every active stepper whose queue period is P and whose
   `steps_left > 0`. Phase is the tick of its next rise, modulo P.
2. Sort by phase. Equal phases are one slot: the rise bits are OR-ed,
   and each of those steppers loses one step per repetition.
3. Walk the slots. The gap from one slot to the next is at least 1; the
   last gap wraps by P. If a pin is still high and `last_rise + P/2`
   falls strictly before the next slot, emit a fall word there first
   (sign 0). Then emit the rise word.
4. `delta = gap_ticks - 1`. The running level mask clears bits that fall
   and sets bits that rise. Store the word and the sign.
5. N is at most 32 (16 rises + 16 falls). The even stagger stores N = 16,
   every gap 5, every `delta` 4, one sign bit per word.

A queue period fits in `uint16_t` (max 65535), so a gap inside one period
needs no split. A pause or an idle hold longer than 65536 ticks is
consecutive words with the same mask, `delta` 65535 then the remainder.

Each stepper holds `steps_left`, `count_up`, and the absolute tick
`next_rise`. The pattern is cyclic: the stored masks already include the
gap that wraps to the first slot, so repeating the N words is a closed
period.

Fill, while one pattern is current:

1. If `pat_pos != 0`, finish that repetition before any batch. Copy from
   `pat_pos` toward N until the repetition ends or the free span / H
   ends. Each copied sign bit decrements that stepper, applies ±1 to
   `emitted_signed`, and adds P to its `next_rise`. A stop in the middle
   leaves the new `pat_pos`. Batches run only from `pat_pos == 0`, where
   every stepper still has the same number of rises ahead.
2. `reps` = the minimum `steps_left`. Clamp it to the free span (stop 8
   words before the playhead) and to horizon H (§8.4). At P = 80, H
   allows 51 repetitions (4080 ticks).
3. Copy `pattern[0..N)` into the ring `reps` times, and copy the sign
   halfwords to the same indices. A wrap is two copies.
4. For each stepper in the pattern, `steps_left -= reps`,
   `emitted_signed ±= reps` from `count_up`, and `next_rise += reps * P`.
   Each repetition rises once per stepper, including a pattern that
   contains fall words.
5. Free words after that batch are a prefix, written in the same call.
   Copy from `pat_pos` (0 after a batch) and apply the sign bits of the
   copied words, the same as step 1. The DMA reads a contiguous span, so
   the prefix is not left for the next tick. `pat_pos` stops on the first
   word not copied. The next fill starts at step 1.
6. Write the §7 checkpoint every 32 words. Interrupts stay off for at
   most one repetition (N ≤ 32 words).

A stepper that hits 0 is reloaded from its next queue entry before the
next copy:

- same `ticks`, `steps > 0`, `toggle_dir` clear: `steps_left` becomes
  that entry's `steps`. The phase does not move. The pattern stays.
- any other entry (`ticks` changed, `steps == 0`, or `toggle_dir`): stop
  the copy and rebuild. A delay and a direction change are §9.

Coast commands already carry the long count. `queue_entry.steps` is a
`uint8_t`, and the ramp caps a command at 255
(`fas_min(255, steps)` in `RampControl.cpp`, after
`planning_steps = (TICKS_PER_S / 500) / curr_ticks` for
`curr_ticks < TICKS_PER_S / 1000`). At 80 ticks that planning value is
400, so the queued command is 255 steps: 1.275 ms, one reload per
stepper per 255 periods. `QUEUE_LEN` 32 of those commands is 40.8 ms.
The 100 µs filler copies words; it does not pull a command per rise.

Copy cost, from the Cortex-M0+ load/store-multiple timing (LDM and STM
are 1+N cycles). Four-word bursts move the pattern at 2.5 cycles/word,
and the sign halfwords are a second copy of the same kind. The fill
target, including the wrap and the once-per-batch subtracts, is **under
10 cycles/word**:

| | |
| --- | --- |
| 3.2M words/s × 10 cycles | 32M cycles/s, a quarter of a 125 MHz core |
| 6.4M words/s × 10 cycles | 64M cycles/s, about half of a 125 MHz core |
| 256 words × 10 cycles | 2560 cycles ≈ 20 µs, against 80 µs of playback |
| 4096 words × 10 cycles | 40960 cycles ≈ 328 µs, against 640 µs at 6.4M words/s |
| one 100 µs tick at 6.4M (640 words) | 6400 cycles ≈ 51 µs of that tick |

The 12.5 kHz refill spends about 20 µs of the 80 µs it is refilling.
Phase 3 times this loop on both chips. A result over 10 cycles/word is
fixed in the copy. 16 × 200 kHz stays the requirement.

Idle (no rise queued): one `mask = 0` word covering the rest of the
horizon, split at 65536 ticks. No pattern.

### 8.3 Unequal periods

A period that differs is a second pattern, with its own `next_edge`
(the absolute tick of `pattern[pat_pos]`). A full repetition uses the
§8.2 batch only when that repetition ends at or before every other
pattern's `next_edge`. The all-equal worst case is one pattern, so the
batch always runs.

Otherwise the filler writes one prebuilt word from the pattern with the
earliest `next_edge` and adds that word's duration to the edge. The sign
bits of that word update those steppers (`steps_left`, `emitted_signed`,
`next_rise += P`). A fall word has sign 0 and updates none. Other
patterns are not loaded. Unsigned `uint32_t` subtraction orders the
edges. Every scheduled time stays within a few seconds of now, inside
half of the `uint32` range.

Sixteen different periods near 80 ticks are sixteen one-rise patterns
(plus a fall word when the high would exceed `period/2`). The word rate
is the sum of the step rates: 3.2M words/s when each rate is 200 kHz.
Phase 3 times this run on the RP2040 and the RP2350. The rate stays the
requirement; a slow loop is rewritten.

A scan that subtracts a delta from all 16 remainders is not used on
either path.

### 8.4 Fill-ahead horizon H

The filler never writes more than **H** ahead of the pin playhead (§6.4),
and never into the 8 words in front of the DMA index.

- The DMA cannot read a word that has not been written.
- Dir drain (§9) and injection latency are H.
- **H = 256 µs = 4096 ticks.** A full ring plays for 1.28 ms at the
  16-word rate and 640 µs at the 32-word rate, so H sits inside it. The
  free-span rule caps the write when a pattern's words are shorter than
  that. H fits the `uint16_t` dir-pause field (ceiling 65535 ticks).

There is no per-block time budget. A fill period longer than the 640 µs
playback empties the ring on the 32-word pattern. `manageSteppers()` at
4 ms refills the command queues; it is not the word-ring filler.

## 9. Direction

Dir pins are **not** in the mask. The filler writes them as CPU GPIOs
(`SET_DIRECTION_PIN_STATE`) when it reaches a `toggle_dir` queue entry —
the `i2s_fill.cpp:136-141` pattern.

Because the write happens at fill time, it leads the wire by H. The
planner injects a pause of at least H before the direction change
(`addDirChangePauseToQueue()`, `BEFORE_DIR_CHANGE_DELAY_TICKS(q)`), so
the old-direction rises have reached `out pins` before the GPIO flips.
The horizon is measured to the pin index of §6.4, not to the raw DMA
address: the FIFO sits between those two.
Reference values: I2S uses `I2S_DIR_DRAIN_US = 1200` for a measured lead
of 677…1096 µs (`i2s_constants.h:41-46`).

Options:

- **Static**: `PICO_DMA_DIR_DRAIN_TICKS = H` plus the measured FIFO lead
  (§13). H is 4096 ticks.
- **Dynamic**: the macro reads the live gap from the pin index to the
  write head at the dir change.

`AFTER_DIR_CHANGE_DELAY_TICKS` ≈ 0: the drain pause already covers
`MIN_DIR_DELAY_US` of setup before the first new-direction step. Dir
setup time before the first new step is guaranteed by the pause plus the
horizon.

v2 option (not in v1): align dir changes to refill boundaries and flip
from the fill call that starts that segment → drain drops to the fill
cadence.

## 10. Lifecycle

- `startQueue()`: pre-fill H ahead of the pin index, arm the DMA
  (§6.2), enable the SM.
- `isRunning()`: §7. Not "DMA busy".
- Fill cadence: a 100 µs repeating timer. A full ring plays for 640 µs at
  6.4M words/s and 1.28 ms at 3.2M, so each tick rewrites a fraction of
  it. `manageSteppers()` is 4 ms in the current engine and is slower than
  either playback.
- **Underrun**: `pull block` stalls and the pins hold the last mask. A
  stall during a high phase stretches the pulse. The horizon and the
  8-word FIFO are what prevent it. An underrun counter is the diagnostic.
  A watchdog that forces the pins low is optional and must disable the SM
  first, same as `forceStop()`.

## 11. Resources

| Resource | Amount |
| --- | --- |
| PIO state machines | 1, program at origin 0 (instructions 0–4 must be free) |
| PIO program | 5 words |
| DMA channels | 1 on RP2350 (endless); 2 chained laps on RP2040 |
| Ring buffer | 4096 words, 16384 bytes, 16384-byte aligned, `size_bits = 14` |
| Sign side array | 2 bytes × 4096 = 8 KB, not inside the DMA window |
| Position checkpoints | 16 × `int32_t` every 32 words |
| Queues | `NUM_QUEUES = 16`, `QUEUE_LEN = 32` |
| Pins | 16 contiguous GPIOs. Base 0 fits PIO0/PIO1 only. PIO2's window starts at GPIO 16. Dir and enable pins are outside the window; `out pins` would overwrite them |
| IRQs | none for continuity; optional lap IRQ on RP2040 |

## 12. Comparison with the current Pico driver

| | current `pd_pico` | `pico_dma` |
| --- | --- | --- |
| Steppers per SM | 1 | up to 16 |
| Steppers per chip | 8 (RP2040) / 12 (RP2350); FreeRTOS connects 7 and 11 | 16 |
| Feeding | CPU per command (TX FIFO IRQ) | DMA; the filler copies a repeated pattern |
| CPU cost vs. step rate | per FIFO put | one copy of the rise pattern (§8.2) |
| Dir | CPU GPIO, FIFO-drain pause (4 words) | CPU GPIO, horizon drain pause |
| Position | PIO pushes to RX FIFO | checkpointed scan of sign bits |
| forceStop | clears FIFO, in-flight command lost | SM disabled, DMA aborted, ring discarded |
| PIO words | 27, relocatable, every free SM of a block | 5, fixed at origin 0, one SM |

## 13. Verification plan

### Phase 1 — PC-based test (first)

`extras/tests/pc_based/test_33.cpp` (+ `test_34`), following the
`test_21`/`test_22` pattern (include the pure fill source, mock the
consumption side):

- mock DMA consumer walks the word stream, reconstructs the 16 pin
  timelines;
- encoding: a gap of T ticks stores `delta = T - 1` and the model holds
  the mask for `delta + 1` ticks, including `delta = 0` (1 tick);
- even stagger, 16 steppers, period 80: exactly 16 words per period,
  each duration 5, one-bit rotating masks, rise-to-rise 80, high time 5;
- that stream is one 16-word pattern repeated. A following command with
  the same `ticks` reloads `steps_left` and does not rebuild. A different
  `ticks`, a `steps == 0` entry, or `toggle_dir` rebuilds;
- a batch stops at the minimum `steps_left`, at horizon H, and 8 words
  before the playhead. A 255-step command copies many repetitions before
  the next queue pop;
- a cluster of 16 rises followed by silence inserts one fall word so no
  high time exceeds `period/2`;
- no delta above 65535, horizon ≤ 4096 ticks, idle and `steps == 0`
  handled, dir stable across a direction run, drain pause honored,
  `forceStop()` resets state;
- `getCurrentPosition()` monotonic, and the on-demand walk is ≤ 32 words;
- Run: `make -C extras/tests/pc_based`.

The PC test checks the word stream. The cycle count of the copy is
measured on the Pico (§8.2).

### Phase 2 — hardware implementation

Queue/DMA/PIO glue per §3–§11; PlatformIO envs from
`extras/ci/build_matrix.yaml` (`-DSUPPORT_RP_PICO_DMA`); smoke test on
RP2040 and RP2350.

### Phase 3 — hardware measurements + Saleae test

- **Measure the FIFO lead** (§6.4): toggle a spare GPIO in the fill
  call, snapshot the playhead index, capture with the Saleae.
- **Measure dir drain** (§9): reversal scenario → set
  `PICO_DMA_DIR_DRAIN_TICKS` from the measurement (as I2S did).
- **Verify §5.2**: pulse width and period on the wire vs. the PC model,
  at 125 and 150 MHz, allowing one `clk_sys` of fractional-divider jitter.
- **Time the filler** at 16 × 200 kHz, equal period: the §8.2 copy, target
  under 10 cycles/word. Time 16 distinct periods near 80 ticks: the §8.3
  one-pattern advance. A miss is fixed in that loop.
- Register driver `pio_dma` in the harness (`common/saleae_app.cpp`,
  `--driver pio_dma`). The analyzer has 8 channels, so a capture probes
  8 pins of the window, not all 16. Run SR_00–SR_31 plus `scale`/`sync`
  within that probe, and new scenarios: reversal, `POS` during a move,
  long-run underrun soak, first-step skew. The 16-stepper rate is the
  on-board filler benchmark, not a 16-channel capture. Regenerate
  `reports/rpipico2_platform_matrix.md`.

### Phase 4 — documentation and CI

This whitepaper → implemented status; `platforms/pico.md` usage limits
(16 steppers, 1 SM, trade-offs); `README.md` driver table; example
sketch; CI envs.

## 14. Open questions

1. FIFO lead of the §6.4 index over the pin — measurement. The formula
   is fixed; the number is not.
2. §5.2 on the wire at 125/150 MHz — Saleae, one `clk_sys` of jitter.
3. Filler cycles. Equal period: the §8.2 copy against 10 cycles/word.
   Sixteen distinct periods near 80 ticks: the §8.3 advance. Both rates
   stay the requirement; a miss is rewritten in the filler.
4. Dir drain static vs. dynamic (§9), after the lead measurement.
5. clkdiv for a non-representable `clk_sys` (133 MHz): reject, which is
   what §5.1 specifies, unless a board actually needs 133 MHz.

## 15. Alternatives considered

- **Descriptor chain / ping-pong (I2S style)**: works, but needs N
  buffers and N descriptors where the ring wrap needs one buffer —
  rejected per the wrap capability of the DMA.
- **Fixed sample grid (I2S mux style)**: frame-quantized timing, minimum
  speed limits (I2S mux: 400 ticks) — rejected; event deltas have no
  quantization floor beyond the 1-tick (62.5 ns) minimum word.
- **`TRANS_COUNT = 0xFFFFFFFF`**: rejected. The ring mask wraps the
  address and the count still halts the channel. RP2350 uses endless
  mode. RP2040 chains two lap-sized counts on the same ring (§6.2).
- **Top up the live count on a running RP2040 channel**: a write to
  `TRANS_COUNT` while `BUSY` stores the reload only. The live remainder
  changes on a trigger, and a trigger is ignored while `BUSY`. Rejected
  (§6.2).
- **Ring depth as the worst-case strategy**: a larger ring only lengthens
  playback. The 16 × 200 kHz case is the copied pattern (§8.2). The
  allocated depth is 4096 words so the 32-word pattern plays for 640 µs
  (§6.1, §8.1).
- **Scan all 16 remainders per word**: sixteen loads per word at 3.2M
  words/s. Rejected. The equal-period path copies a built pattern; the
  unequal path advances one pattern (§8.3).
- **Per-word tournament on the equal-period peak**: the peak repeats, so
  the compares are wasted. The copy is that path (§8.2).
- **Dir in the mask**: perfect synchronization, but halves the stepper
  count to 8 and the user explicitly keeps dir on a CPU GPIO — rejected
  for v1.
- **Per-block time budget**: replaced by the fill-ahead horizon (§8.4) —
  the horizon bounds what actually matters (lead, injection latency, dir
  drain) without fixing a block's wall time.
