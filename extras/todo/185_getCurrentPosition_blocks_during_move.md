# 185 — `getCurrentPosition()` blocks during a move (rp2040/rp2350, 2.0.1) — test gap

**Tokens** ~50 k  **Effort** 1 d

## Problem

In **2.0.1**, `StepperQueue::getCurrentStepCount()` (Pico PIO port) drained the
PIO RX FIFO with a `while (!pio_sm_is_rx_fifo_empty(pio, sm))` loop. The period
loop pushes every 3 cycles — faster than the read can pop — so the FIFO never
emptied while the motor was moving, and the call **blocked for the rest of the
move**. Fixed in 2.0.2 (`4035cc92`) to pop at most 4 words (the FIFO depth), then
poll at most 4 times for one new push.

## Why the Saleae fixture did not catch it

The Saleae-based test harness measures **step pulses on the wire** (via a Saleae
logic analyzer), **not** the return value of `getCurrentPosition()`. Three
reasons:

1. **No scenario calls `getCurrentPosition()` during a running move.** The
   firmware's `POS` command exists and returns the position, but it is only used
   in the `DONE` response *after* the move completes. No scenario invokes it
   while `isRunning()` is true.

2. **The harness asserts wire output, not position values.** Every SR scenario
   measures the step pulses on the physical pins (pulse shape, timing,
   inter-step jitter, cross-stepper skew). The `getCurrentPosition()` return
   value is never compared against the wire — so even if called during a move,
   a wrong value would not fail the test.

3. **The bug is platform-specific (Pico PIO).** The generic `getCurrentPosition()`
   reads from the queue ring buffer and never blocks. Only the Pico PIO port
   reads from the hardware shift register via the RX FIFO. Saleae tests on other
   platforms (AVR, ESP32) use different queue backends that do not call this
   path.

## Why the Saleae fixture did not catch it (continued)

The Saleae harness is **arch-independent** in its design: it tests the same
`addQueueEntry()` path on every platform. The 2.0.1 bug was in the Pico-specific
`getCurrentStepCount()` — a hardware register read that blocks. The Saleae
harness never calls `getCurrentPosition()` during a move, so the bug was never
exercised, regardless of platform.

## Plan

### Create an arch-independent test that calls `getCurrentPosition()` during a move

Add a test (PC-based `test_32.cpp` + Saleae harness extension) that:

1. **Starts a move** (`move(1000)` at moderate speed).
2. **Calls `getCurrentPosition()` in a loop** while `isRunning()` is true.
3. **Asserts the call returns within a bounded time** (does not block/hang).
4. **Asserts the returned value is reasonable** (monotonically increasing, within
   tolerance of `targetPos()`).

The test is **arch-independent** — it exercises the same code path on every
platform. The **outcome differs**:

- **Pico 2.0.1:** test **fails** (hangs/blocks) — Pico-specific failure.
- **All other platforms (PC, AVR, ESP32, Pico 2.0.2+):** test **passes**.

The failure is Pico-specific; the test is not.

### PC-based test (test_32.cpp)

Add `extras/tests/pc_based/test_32.cpp` using the existing
`FastAccelStepper` + `SimPort` infrastructure:

- Starts a move, calls `getCurrentPosition()` in a loop during `isRunning()`.
- Asserts the returned value is within a reasonable range of `targetPos()`.
- On PC (SimPort): passes — the generic path reads the ring buffer, never
  blocks.
- On Pico 2.0.1: would hang if compiled for Pico (but PC test doesn't run on
  Pico hardware).

### Saleae harness extension

Extend the Saleae harness to call `POS` *during* a running move (not just after
`DONE`) and assert the call returns within a bounded time. This would be a new
scenario (e.g. `SR_32`) that runs on every platform:

- Pico 2.0.1: fails (hangs) — Pico-specific.
- All other platforms: passes.

### Saleae harness documentation update

Update `extras/tests/saleae_based/AGENTS.md` to note that this test gap exists
and that the harness does not exercise `getCurrentPosition()` during a move.
This is a known limitation of the harness design, not a bug in the library.
