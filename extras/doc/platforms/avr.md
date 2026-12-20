# AVR (ATmega) Platform

[Back to README](../../../README.md) | [Platform index](../hardware.md)

## Usage limits

### ATmega 168/168P/328/328P

* allows up to 50000 generated steps per second for single stepper operation, 37000 for dual stepper
* supports up to two stepper motors using Step/Direction/Enable Control (Direction and Enable is optional)
* Step signal only on Pin 9 and 10
* Uses `F_CPU` Macro for the relation tick value to time, so it should now not be limited to 16 MHz CPU frequency (untested)
* Steppers' command queue depth: 16

### ATmega 32u4

* allows up to 50000 generated steps per second for single stepper operation, 37000 for dual stepper and 20000 for three steppers
* supports up to three stepper motors using Step/Direction/Enable Control (Direction and Enable is optional)
* Step signal only on Pin 9, 10 and 11
* Uses `F_CPU` Macro for the relation tick value to time, so it should now not be limited to 16 MHz CPU frequency (untested)
* Steppers' command queue depth: 16

### ATmega 2560

* allows up to 50000 generated steps per second for single stepper operation, 37000 for dual stepper and 20000 for three steppers
* supports up to three stepper motors using Step/Direction/Enable Control (Direction and Enable is optional)
* Step signal only on Pin 6, 7 and 8 by default
* Uses `F_CPU` Macro for the relation tick value to time, so it should now not be limited to 16 MHz CPU frequency (untested)
* Steppers' command queue depth: 16
* This device has four 16 bit timers, so extension up to 12 steppers should be possible (not implemented)

## Selecting the timer (ATmega2560)

By default timer 4 is used. For users of platformio, the used timer can be
changed to either 1, 3, 4 or 5. For e.g. timer module 3 add to platformio.ini
under `build_flags`:

```
build_flags = -DFAS_TIMER_MODULE=3
```

or better:

```
build_flags = -Werror -Wall -DFAS_TIMER_MODULE=3
```

For arduino users, the same can be done by defining the flag *before* including
the `FastAccelStepperEngine.h` header (as per info ixil), but apparently to
[issue #50](https://github.com/gin66/FastAccelStepper/issues/50), this approach
does not work for everyone. e.g.

```
sketch.ino
----------
#include <Arduino.h>
#define FAS_TIMER_MODULE 3
#include <FastAccelStepper.h>
/* ... */
```

This allows to change the timer to other triples: 11/12/13 Timer 1, 5/2/3
Timer 3 or 46/45/44 Timer 5 with the `FAS_TIMER_MODULE` setting.

## Any-pin mode (ATmega2560)

On boards whose step pins are plain port pins and not timer outputs
(RAMPS-style boards such as the RAMPS 1.4 or the MKS Gen L), the any-pin mode
lets a stepper step on any digital pin. The timer's compare unit only raises
an interrupt, and the interrupt makes the step pulse on the pin. The ramp
generator and the queues are the same as in the default mode.

The mode is selected with compiler flags, for platformio under `build_flags`:

```
build_flags = -DFAS_AVR_ANY_PIN -DFAS_TIMER_MODULE=4
```

| Flag | Meaning |
|------|---------|
| `FAS_AVR_ANY_PIN` | any-pin mode; three steppers on the compare channels A, B and C of `FAS_TIMER_MODULE` |
| `FAS_TIMER_MODULE2=n` | optional second timer (1, 3, 4 or 5, not `FAS_TIMER_MODULE`): six steppers |
| `FAS_ANY_PIN_QUEUES=4` or `5` | with `FAS_TIMER_MODULE2`: only four or five steppers; the second timer's channel C (and B for four) stay with the application |

These must be compiler flags: a `#define` in the sketch does not reach the
library's own source files, which then build the default mode, and
`stepperConnectToPin()` returns `NULL` for a pin that is not a timer output.
In the Arduino IDE there is no per-project way to add a compiler flag (see
[issue #376](https://github.com/gin66/FastAccelStepper/issues/376)).

The steppers get the compare channels in the order they are connected:
A, B, C of `FAS_TIMER_MODULE`, then A, B, C of `FAS_TIMER_MODULE2`. The AVR
serves pending interrupts in vector order, so the first stepper connected has
the highest priority. This applies to pending interrupts and step pulses: a
later stepper's interrupt can still come in during an earlier stepper's
queue update (see below).

* Step rate: 50000 steps/s for one stepper, 37000 for two, 20000 for three
  and 10000 each for four to six steppers.
* Step pulse: high for about 2 us (the interrupt's first instructions). This
  covers the A4988 (1 us) and the TMC2208 (0.1 us); the DRV8825 asks for
  1.9 us, which is close.
* A step is late by the time the CPU needs to enter its interrupt (other
  interrupts, code with interrupts off).
* `synchronizedStart()` arms all queues together, but their step
  interrupts run one after another: the first steps come within a few
  microseconds, not at the same instant as in the default mode.
* A compare event that was missed entirely is moved to just ahead of the
  counter: the step comes late instead of one timer period (4 ms) later.
* After the step pulse, the interrupt's queue update at the end of a queue
  entry runs with interrupts enabled (up to 13 us in the simavr tests).
  The other step interrupts and the application's interrupts can come in
  meanwhile; only the queue fill is held off. The interrupts may nest up
  to six deep. Each level that is in a queue update takes 23 bytes of
  stack, and the innermost step on top of them 9 more: about 150 bytes
  for six steppers, more if the compiler makes the queue update push
  registers, plus the queue fill's frame and the application's interrupt
  handlers.
* An application interrupt handler must stay well below one timer period
  (4 ms): one that runs longer during a queue update can let the same
  compare channel match again before its interrupt has returned.

From an interrupt handler in any-pin mode, `stopMove()` and `forceStop()`
can still be called: they only set flags. Do not call
`forceStopAndNewPosition()`, or anything that adds commands to the queue
(`move()`, `moveTo()`, `runForward()`, `addQueueEntry()` and the like), from
an interrupt handler: it could run in the middle of a step interrupt's queue
update of the same stepper, which then writes back a stale queue position.

Timers shared with the application: the timers stay in normal mode with
prescaler 1 and must not be reconfigured. On a timer the library uses, the
application may use the channels the library does not own
(`FAS_ANY_PIN_QUEUES`): it must write their 16-bit registers (`OCRnx`) and
change `TIMSKn` and `TCCRnA` with interrupts off, because the library's
interrupts use the timer's shared 16-bit `TEMP` register and the same
mask and control registers. The library's interrupt vectors of those timers
cannot be used for anything else: with `FAS_TIMER_MODULE2=5` the Arduino
`Servo` library, which takes timer 5 first on the ATmega2560, does not link.

## Implementation

### ATmega168/328 and ATmega32u4

The timer 1 is used with prescaler 1. With the arduino nano running at 16 MHz,
timer overflow interrupts are generated every ~4 ms. This timer overflow
interrupt is used for adjusting the speed.

The timer compare unit toggles the step pin from Low to High precisely. The
transition High to Low is done in the timer compare interrupt routine, thus the
High state is only few us.

After stepper movement is completed, the timer compare unit is disconnected from
the step pin. Thus the application could change the state freely, while the
stepper is not controlled by this library.

Measurement of the acceleration/deacceleration aka timer overflow interrupt
yields: one calculation round needs around 300us. Thus it can keep up with the
chosen 10 ms planning ahead time.

### ATmega2560

Similar to ATmega328, but instead of timer 1, timer 4 is used.

See [Selecting the timer](#selecting-the-timer-atmega2560) above.
