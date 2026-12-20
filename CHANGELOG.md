pre-V2.1.0:
- avr: any-pin mode for the ATmega2560 (`FAS_AVR_ANY_PIN`): steppers step on any digital pin from the timer's compare interrupts, for RAMPS-style boards whose step pins are not timer outputs; up to six steppers with a second timer (`FAS_TIMER_MODULE2`). The queue update at the end of an entry runs with interrupts enabled; from an interrupt handler only `stopMove()` and `forceStop()` may be called in this mode. See extras/doc/platforms/avr.md
- naxes: `FasTimed::pump()` no longer calls `synchronizedStart()` while a command is held for a retry, and waits for every participating queue to hold its first command before kicking off. A queue that returned a retryable code no longer starts on its own one pump later, out of sync with the others; a new plan also waits while a previous queue (RMT: empty but still playing) is running, instead of prefilling into it (#380)
- naxes: `FasTimed::syncFromSteppers()` / `setCurrentPosition()` take each axis's direction from its queue (`getCurrentDirection()`) instead of resetting it to up. A leading timekeeping pause after a down move no longer flips DIR, and the next down step no longer fails with `DirChangePauseInjected` (#379)
- API: `FastAccelStepper::getCurrentDirection()` returns the direction of the last command in the queue (`queue_end.count_up`), so a coordinated planner can keep a timekeeping pause in the queue's direction
- API: `FastAccelStepperEngine::synchronizedStart()` now rejects the call and starts no queue if any listed queue is already running, returning `AQE_ERROR_QUEUE_ALREADY_RUNNING`. Previously a running stepper was skipped and the remaining queues were started. Unconnected steppers and empty queues are still skipped. `FasNAxis::pump()` and `FasTimed::pump()` treat the rejection as "not kicked off" and retry on the next pump (#377, PR #378)

2.0.2:
- pico: `getCurrentPosition()` during a move no longer drains the PIO RX FIFO until it is empty. The period loop pushes every 3 cycles, so that loop stayed full until the state machine stalled on `pull` and the call blocked for the rest of the move. The drain now pops at most the 4-deep FIFO, then polls at most 4 times for one new push. The longest gap between pushes while another command is waiting is 25 cycles, and one poll is an APB read, so four polls cover it
- pico: without `__FREERTOS`, RP2350 supports 12 steppers and RP2040 8
- pico: with `__FREERTOS`, RP2350 supports 11 steppers and RP2040 7
- pico: a direction change needs four pause commands, each at least `MIN_CMD_TICKS`. `addQueueEntry()` inserts any missing ones and returns `AQE_DIR_CHANGE_PAUSE_INJECTED`; retry until `AQE_OK` to queue the command
- esp32: Fix the `gpio_iomux_in()` deprecation warning on ESP-IDF >= 5.5.0 (IDF 5 branch) with the equivalent inline GPIO LL writes. RISK: the IDF 5.5+ behavior has not been retested on hardware yet (build-only verification so far)
- ci: Test Arduino core 3.x via `espressif32 @ 8.0.0` for ESP32/S3/C6 instead of pioarduino 53.03.11; H2 stays on pioarduino 55.03.312 (Arduino 3.3.12) because platform-espressif32 8.0.0 ships no H2 board
- pico: fix loop timing in pio code and remove the dropped instruction. Verified on hardware.

2.0.1:
- esp32: Add missing `IRAM_ATTR` to I2S driver functions (`fill_i2s_buffer`, `i2sMuxSetBit`, `i2sMuxGetBit`) and RMT v1 header declarations (`stop_rmt`, `rmt_fill_buffer`, `rmt_apply_command`) — functions called from ISR context must reside in IRAM to avoid cache-miss-induced timing errors.

2.0.0:
- Breaking: `FasNAxis::clearFault()` and `getDirChangeBeforePauseCount()` removed; `addQueueEntry()` now returns `AQE_ERROR_COMMANDS_SUSPENDED` for a refused command instead of `AQE_OK` (see the individual entries below)
- pico: `addQueueEntry(cmd, start=false)` no longer starts an idle queue (the PIO feeder was started unconditionally), so "fill the queue, then start it" — `QFILL`, `FasNAxis` → `synchronizedStart()` — works on RP2040/RP2350
- pico: `getCurrentStepCount()` no longer reads the PIO RX FIFO before testing it, and no longer treats a stale sample as current: the PIO's non-blocking position push leaves old samples in the FIFO once it fills, so `getCurrentPosition()` returned 0 during a run (measured `POS 0` in 15 of 40 RP2350 SR_30 aborts against ~1270 steps on the wire). A running read now discards the stale samples and waits for a current push; a stopped queue returns `queue_end.pos`, since `forceStop()` restarts the SM and clears the position in the shift register
- naxes: FasNAxis::clearFault() removed from API — it could only resume a plan whose position model was stale; use syncFromSteppers()
- naxes: fix a re-sync undone by the next pump(): clearing the fault left the stop cause pending
- addQueueEntry() returns AQE_ERROR_COMMANDS_SUSPENDED instead of AQE_OK for a command it refused, so a caller can tell queued from refused; resumeCommands() rearms
- esp32: Fix the MCPWM/PCNT driver on ESP-IDF 5/6 running away with more than one stepper: every stepper after the first emitted continuously and never stopped, so a second stepper produced unbounded motion. All six queues now work
- getDirChangeBeforePauseCount() removed from API
- esp32: Fix the RMT direction change on ESP-IDF 5/6 landing before the previous segment finished stepping: trailing steps of the old segment went out in the new direction, or the first segment of a move went out backwards
- esp32: Fix a NULL config in the RMT synchronized-start path causing every first `synchronizedStart()` on ESP32 classic to silently fail

1.4.0:
- naxes: experimental timed trajectory (EXPERIMENTAL): header-only FasTimed, separate from FasNAxis. A waypoint is per-axis delta steps in [-128, 128] and one shared duration in [MIN_CMD_TICKS, 65535] ticks. One call is one rate; a rate the motors cannot reach is TimingNotAchievable
- naxes: experimental multi-axis planner (EXPERIMENTAL): header-only FasNAxis driving N time-synchronized FastAccelStepper queues from one polyline, Linear/Overshoot lookahead with no float/int division in the hot path, dwells, and external stop-cause hook with planner abort
- FastAccelStepperEngine::synchronizedStart(FastAccelStepper** const, uint8_t): start several steppers' queues in one engine operation, so their first steps share one start event
- avr: AVR synchronized start: two-phase arm + trigger — arm all channels with one shared compare value, then clear all flags and enable all compare interrupts in one critical section (328P: two steppers A/B directly; 2560/32U4: bitmask for A/B/C)
- esp32: experimental RMT synchronized start (EXPERIMENTAL): IDF5/6 native release via `rmt_new_sync_manager()` + `rmt_sync_reset()` — all RMT channels on one peripheral trigger simultaneously
- esp32: Fix a sporadic extra step on the ESP-IDF 5/6 RMT driver. IDF5/6 encodes the queue directly instead of filling fixed RMT halves. 20× seq_02 and 20× seq_03 passed on IDF5 RMT
- naxes: FasNAxis takes the engine in its constructor and uses the engine's synchronized start for its kick-off

1.3.4:
- Teensy 4.0/4.1 support (EXPERIMENTAL): new pd_teensy backend, up to 16 steppers via the i.MX RT1062 QuadTimer modules
- getDirChangeBeforeTicks() / getDirChangeBeforePauseCount() / getDirChangeAfterTicks(): planner-facing DIR pause budget (driver drain + user dir_change_delay from setDirectionPin())

1.3.3:
- moveTimed(steps, duration, actual_duration, start=true, prepare_revert=false): a pause (steps=0) uses last queued direction XOR prepare_revert. Default false keeps DIR; true issues the pause in the opposite direction.

1.3.2:
- moveTimed(): on DirChangePauseInjected / DirPin2msPauseAdded, *actual_duration reports the injected pause ticks (previously left at 0)

1.3.1:
- esp32: attachToPulseCounter() accepts invert_step_pulse to count inverted step pulses
- StepperDemo: `pi<n>[,l,h]` attaches the pulse counter with inverted step pulse
- esp32: IDF4 MCPWM/PCNT inserts one MIN_CMD_TICKS pause (old DIR) before a direction change so DIR is not toggled while STEP is still high (#370)
- esp32_hw_based: seq_08 inverted pulse-counter attach (`pi7`) on every motor/driver

1.3.0:
- esp32: ESP-IDF 6.1 now supports the MCPWM/PCNT and I2S drivers
- esp32: Enable attachToPulseCounter() on ESP-IDF 6
- esp32: attachToPulseCounter() on ESP-IDF 5 no longer resets step/dir GPIO
- esp32: IDF 5 MCPWM/PCNT fix time base mismatch
- esp32: IDF 5 MCPWM/PCNT pauses briefly before a direction change so the direction pin settles before the next step (IDF 4 already does this)
- esp32: Fix a spurious step at the start of a move on IDF 5/6 MCPWM/PCNT (#370)
- esp32: Fix a wrong step count after a direction-change pause on MCPWM/PCNT, where a following move reused the previous move's step count
- The direction-pin change delay (third parameter of setDirectionPin()) is now applied consistently on all platforms (AVR, SAM, SAMD, Pico and ESP32 RMT/I2S/MCPWM)
- addQueueEntry() may now return AQE_DIR_CHANGE_PAUSE_INJECTED when a direction-change pause is inserted instead of the command; the caller must retry

1.2.8:
- Fix moveTimed(): reserve 2 queue slots for direction-change pause commands so
  a move is only admitted (and stays atomic) when it plus the direction pauses
  fits into the queue, instead of silently dropping steps (#370)
- Document the capacity contract: a move may generate at most QUEUE_LEN - 2
  queue commands; for streaming keep well below QUEUE_LEN/2 and split large
  moves on the application side (#370)
- samd51: New platform port (Microchip SAMD51, Arduino SAMD51 core) (#317)
  - TCC PWM pulse driver: one TCC instance per stepper, hardware-timed pulse edges via buffered `PERBUF`/`CCBUF` registers
  - 16 MHz tick timebase from DFLL48M divided by 3 on a dedicated GCLK generator
  - ~4 ms ramp tick driven by a plain TC instance (TC3 default, compile-time override)
  - Workaround for silicon erratum DS80000748 (SYNCBUSY/buffer-latch race on abort)
  - Up to 3 steppers on SAMD51G, up to 5 on SAMD51J/N/P; SAMD21 not supported
  - ADR 0001/0002 document the port design decisions

1.2.7:
- esp32_idf: Fix StepperDemo.cpp build for ESP-IDF 6 (uses `esp_task_wdt_init(const esp_task_wdt_config_t*)` API via `ESP_IDF_VERSION_MAJOR >= 5` guard)
- ci: Switch IDF build flags from `-Wno-error=attributes` to `-Wno-attributes` to silence `'noreturn' attribute does not apply to types` warning emitted by ESP-IDF 6 `hal/assert.h`

1.2.6:
- esp32: Fix ESP-IDF 6 RMT header include (#366)

1.2.5:
- ESP32: Enable MCPWM/PCNT driver for IDF 5.3+ on ESP32-S3, ESP32-C6, ESP32-H2
- Add driverType()/driverTypeString() API to query ESP32 driver at runtime
- StepperDemo: guard against selecting unconnected stepper motors
- ESP32: Convert hardware test scripts from grabserial to Python (single serial session)
- Fix moveTimed() using wrong variable in actual_duration calculation
- Update documentation for IDF 5.3+ MCPWM/PCNT support

1.2.4:
- Rework of the complete init system across all platforms:
  - `StepperQueue::init()` and `FastAccelStepper::init()` return type changed from `bool` to `void`
  - `_initVars()` moved from `init()` to `tryAllocateQueue()` for all platform drivers
  - Static queue arrays initialized in engine `init()` via `_initVars()`
  - All member initialization consolidated into `_pd_initVars()` and `_base_initVars()`
  - `__builtin_memset` used for zeroing structures instead of manual field-by-field init
  - `_dirPinPort`/`_dirPinMask` moved from base class to AVR and SAM drivers
  - `max_speed_in_ticks` default moved from in-class initializer to `_pd_initVars()`
  - ESP32: remove unused static `initVars()` method
- avr: fix init() along with SAM
- sam: fix init() regression from init system rework
- pico: fix init issue and initVars()
- esp32: guard `FasDriver` enum members against zero queue counts
- avr: store result code strings in PROGMEM via `FAS_PSTR()` macro to save RAM
- optimize `queue_end_s`: use bitfields for `count_up` and `dir`
- fix `log2_pow_div_3()` for negative input values
- simplify `ramp_rw_s::init()`/`stopRamp()` and `ramp_parameters_s::init()`
- various code optimizations and simavr timing expectation adjustments

1.2.3:
- esp32: Fix null result from `stepperConnectToPin()` due to `_step_pin` not initialized to `PIN_UNDEFINED` (#352)

1.2.2:
- samx3-due: Fix null result from `tryAllocateQueue()` (#351)

1.2.1:
- pico: Fix crash in stepperConnectToPin() due to null pointer dereference in PIO resource claiming (#350)

1.2.0:
- esp32: Fix I2S MUX slot-to-bit mapping to use direct (non-mirrored) assignment (#338)

1.1.0:
- Refactor external direction pin handling:
  - Remove `repeat_entry` mechanism from queue (queue no longer knows about external pins)
  - Remove `externalDirPinChangeCompletedIfNeeded()` function
  - Remove `isOnRepeatingEntry()`, `clearRepeatingFlag()`, `dirPinState()` queue methods
  - Add `ExtDirPendingState` enum to track pending external dir pin changes
  - External dir pin changes now handled entirely in `addQueueEntry()`
  - Return `AQE_DIR_PIN_2MS_PAUSE_ADDED` for external pin waits (vs `AQE_DIR_PIN_IS_BUSY` for shared pins)
  - Simplified engine task loop - just calls `fill_queue()` directly
- Add `hasStepsInQueue()` method to check if queue contains entries with steps

1.0.0:
- add memory report script
- rename old pmf/PMF to log2/LOG2 representation and define type `log2_value_t`
- add timing plot `to extras/tests/simavr_based`
- major refactoring of the code
- esp32: new platformio project in extras/Esp32StepperDemo for esp32 stepper configuration
- esp32-idf5: implement I2S-module in DIRECT mode to drive one stepper up to 200 kHz (1-3 modules depending on esp32 variant)
- esp32-idf5: use I2S-module in MUX mode (16bit/stereo) to drive up to 32 steppers (or less if direction/enable on mux) (#338)
- Add const qualifier to function declaration if appropriate

0.34.0:
- Major internal refactoring: reorganize code into subdirectories
  - `fas_queue/` - queue implementation
  - `fas_ramp/` - ramp calculation
  - `log2/` - Log2Representation
  - `pd_avr/`, `pd_esp32/`, `pd_pico/`, `pd_sam/` - pulse drivers (pd = pulse driver, platform driver fits too)
- Remove circular dependencies between headers
- No API changes, fully backwards compatible

0.33.14:
- #348: Fix for unexpected motor stop at slow speed

0.33.13:
- pico: Fill pio-TX-queue by interrupt and not by a RTOS-Task (#345)
- #347: fix ramp control to avoid overflow in multiplication
- fix: make `forward/backwardStep()` operational right after `forceStop()`

0.33.12:
- esp32: change minimum period to 4 from 2 in order to fix #306
- esp32: fix error in `esp32xx_rmt`
- StepperDemo: modify for esp32C6 using espidf
- `test_18`: add command line switch for RMT symbol dumping

0.33.11:
- pico: introduce setDirPinState() for #343 avoiding gpio writes to direction pin altogether.

0.33.10:
- pico: fix issue as reported in #343. Apparently digitalRead()-library implementation has changed.

0.33.9:
- pico: stabilize stepper frequency by time compensation and fix calculation
- pico: retry claiming of new state machine on failure

0.33.8:
- esp32: Avoid calling `rmt_disable()` on an already disabled channel in `forceStopAndNewPosition()` (#337)

0.33.7:
- esp32: Fix overwriting of max speed with 1kstep/s. esp32 issue reported in #335

0.33.6:
- pico2: support for PICO 2350 SDK (#334)

0.33.5:
- pico: Fix pio/sm allocation scheme (#331)

0.33.4:
- pico: Fix direction pin handling (#329)

0.33.3:
- pico: Improve `getCurrentPosition()` and make `setCurrentPosition()` functional

0.33.2:
- pico: Update forceStop & getCurrentPosition to use `stepper_make_fifo_entry` instead of hardcoded shift (#327)

0.33.1:
- esp32 rmt: Fix freeze on esp32c3 (#325)

0.33.0:
- rename RampConstAcceleration to RampControl
- rename PoorManFloat to Log2Representation

0.32.0:
- replace result codes to enum Class for better type safety with convenience function to convert to string
	- AQE results from addQueueEntry are now AqeResultCode
	- Move results from move, moveTo,... are now MoveResultCode
	- Timed move results from moveTimed are now MoveTimedResultCode
        - setDelayToEnable returns DelayResultCode
- esp32: stepperConnectToPin() expects a FasDriver constant and not just an `uint8_t`

0.31.8:
- esp32 rmt: Fix rmt driver implementation for high speeds (#320) and unify implementation across all esp32 variants with rmt.
- esp32: attachToPulseCounter() extended by another parameter to specify `dir_pin_readback` (#319)

0.31.7:
- Beta version of raspberry pi pico and pico 2 support

0.31.6:
- esp32: fix for direction toggle issue as reported in (#316)

0.31.5:
- initial and untested version of `moveTimed()`
- add esp32p4
- remove arduino-esp32 dependency for espidf only projects (#217)

0.31.4:
- fix race condition in engine.init. Only applicable for esp32 (#300)
- fix name of arduino component in CMakeLists.txt for espidf compilation (#300)
- remove unused `cpu_core` parameter in `fas_engine_init()` for avr/due (#301)

0.31.3:
- esp32: add `engine->task_rate(uint8_t delay_ms)` function to adjust the stepper task rate to e.g. 1ms (see #288 for reference)

0.31.2:
- Move constants out of PoorManFloat.h and autogenerate these
- Fix pmfl constant used by SAM Due aka 21MHz
- Update doc in PoorManFloat.cpp

0.31.1:
- Fix for issue #280: stopMove() is interrupted if followed by update of speed/acceleration
- Related to issue #280: `isStopping()` did not work as expected and this should be fixed, too.

0.31.0:
- Fix missing parenthesis in preprocessor macro (#271)
- Position parameter for `forceStopAndNewPosition()` changed from `uint32_t` to `int32_t` (#268)
- Add `stepsToStop()` to predict motor stop position
- compatibility with esp-idf 5.3.0 (not working with 5.0.x to 5.2.x)
  `pio run -e esp32_idf_V6_8_1` in `pio_espidf/UsageExample` works.
- Drop support for esp-idf 3.x.y versions
- Add github build tests for esp32c6 with espidf5
- StepperDemo can be compiled with esp-idf4/5 without arduino
- idf5 version yields mismatch with pulse counter. not ready for use
- esp32: dirPin toggle in ISR should not cause cache error due to use of `gpio_ll` routines

0.30.15:
- Fix missing initialization in `getCurrentSpeedInTicks()` (#262)

0.30.14:
- Fix typo in library.properties. No functional changes

0.30.13:
- avr: rework Stepper-ISR routine. It should now be robust against interrupt blockage in regard to steps lost. If interrupt blockage is too long, then 4ms paus could occur between two steps.
- avr: Interrupt blockage of 30us tested and passed
- Add configurable forward planning time for filling the stepper queue (#253)
- avr: make `setAbsoluteSpeedLimit()` available

0.30.12:
- esp32: fix deprecation warning for `rmt_memory_rw_rst()`
- esp32: add build test for platform espressif v6.6.0 with arduino core (#251)
- simavr-tests: automatically create links/makefiles
- avr: Fix issue #250
- avr: In course of issue #250, interrupt blocks of 20us from application are tested.

0.30.11:
- esp32s3: add support for rmt from patch #225

0.30.10:
- Unify code in stepperConnectToPin to fix bug mentioned in #221
  This ensures setting of per stepper speed limit is working for avr variants without side effect
  of uncontrolled write to I/O-region
- rename `common.h` to `fas_common.h` as proposed in #220

0.30.9:
- Fix esp32s3 to support the fourth stepper (issue #212)

0.30.8:
- Implement `setAbsoluteSpeedLimit(uint16_t max_speed_in_ticks)` as proposed by issue #210

0.30.7:
- Fix for issue #208: the sign of current speed may be incorrect close to direction change 
- The functions `getCurrentSpeedInMilliHz()` and `getCurrentSpeedInUs()` have been extended to supply a bool parameter about being realtime.

0.30.6:
- Support for ESP32C3
- Fix for missing `_stepper_cnt` initialization (patch #204)

0.30.5:
- Fix target position for a move() interrupting the keep running mode
- Fix issue #199: add initialization of `_enablePinHighActive` and `_enablePinLowActive`

0.30.4:
- Fix for issue #178: speed does not decelerate but jumps to lower value

0.30.3:
- esp32s2: Add an explicit start for rmt module, which is for esp32 not needed

0.30.2:
- Fix compile error for esp32 arduino V3.4.0

0.30.1:
- Fix compile error for esp32s2/s3 in rmt module

0.30.0:
- fix issue #172: `move()` during ramping down of `stopMove()` has used old target position as reference
- fix issue #173: After `forceStopWithNewPosition()` next `move()` was not executed properly
- fix issue #173: After `forceStop()` target position was not updated
- Fix: With high acceleration and jump start value, the speed could be too high for the motor. Now is limited
- hot fix for issue #174: esp32-rmt module has not changed direction under high load
- esp32s2: Enable pulse counter support
- remove ramp state `RAMP_STATE_DECELERATE_TO_STOP`
- Fix for command errors at very high acceleration as detected by issue #174

0.29.2:
- add `stepperConnectToPin(pin, driver_type)` to allow the module selection
- fix issue #170 and use consequently `fas_max()` instead of `max()`
- add `setJumpStart(jump_step)` to start the ramp with higher speed
- StepperDemo: Add j<steps> command to set steps for jump start

0.29.1:
- improve rounding for log2/pow2 conversion
- avr: reduce max speed for single stepper use down to 50kSteps/s from 70kSteps/s
- implement linear acceleration from/to standstill - configurable by setLinearAcceleration()
- StepperDemo: Add J<steps> command to set linear acceleration

0.29.0:
- replace former PoorManFloat implementation `ump_float` being exponent+mantissa with `pmfl_logarithmic` as log2 representation
- avr: reduce max speed for 3 steppers to 20kSteps/s from 25kSteps/s
- The tests `simavr_based/test_sd_12_328p` and`simavr_based/test_sd_14_328p` yield significant different results than before.
  Current assumption is, that the new behavior is correct in regard to acceleration/deceleration.

0.28.4:
- include esp32s3 port

0.28.3:
- reduce AVR max single stepper speed to 70kSteps/s due to issue [Issue #152](https://github.com/gin66/FastAccelStepper/issues/152)

0.28.2:
- fix for issue [Issue #150](https://github.com/gin66/FastAccelStepper/issues/150) for low speed not reducing below startup speed

0.28.1:
- try to fix [Issue #142](https://github.com/gin66/FastAccelStepper/issues/142) for esp32 mcpwm/pcnt and format code

0.28.0:
- esp32: fix for compile issue on arduino 1.8.19 as reported by [Issue #127](https://github.com/gin66/FastAccelStepper/issues/127)
- remove deprecated isMotorRunning()
- external callback for pins are now defined on the engine level. This allows generalization for enable and direction pins for esp32 and avr (not atmega32u4). This will break existing code, which has used external enable pin.

0.27.5:
- esp32: fix for compile issue on arduino 1.8.19 as reported by [Issue #117](https://github.com/gin66/FastAccelStepper/issues/117) 

0.27.4:
- esp32s2: fix not moving stepper after forcestop as reported by [Issue #101](https://github.com/gin66/FastAccelStepper/issues/101)

0.27.3:
- esp32/esp32s2: enable all 8/4 rmt backed steppers

0.27.2:
- esp32/esp32s2: fix compilation error of 0.27.1

0.27.1:
- esp32/esp32s2: disable test probes

0.27.0:
- esp32: StepperDemo make p<n> command work again
- esp32: check step pin is a valid gpio output pin
- esp32: Support rmt device with two steppers. so in total 8 steppers for now
- esp32s2: experimental support
- new return code for `addQueueEntry()`: `AQE_DEVICE_NOT_READY`
- `move()` and `moveTo()` expect an optional parameter to opt for blocking operation
- add more `ìnline` in FastAccelStepper.h for short routines to be inlined
- StepperDemo: fix output of usage config

0.26.1:
- after forceStop, the first command was lost

0.26.0:
- avr: Max stepper speed depending on number of assigned steppers:
		1 stepper  => ~76 kHz
		2 steppers => ~37 kHz
		3 steppers => ~25 kHz
- API: add getMaxSpeedIn...() functions
- Remove `MIN_DELTA_TICKS` constant

0.25.7:
- atmega32u4: Disable direct port access function in StepperDemo to free up program memory

0.25.6:
- Internal refactoring: separate RampGenerator and Constant Acceleration Ramp Calculation
- StepperDemo extended:
	- h<speed>: Set the speed in Steps/1000s
- Fix an issue, which has appeared on simavr with overshooting ramp end (test seq 06).
  Actually only the overshoot is avoided, the different behavior avr vs pc-based tests to be analyzed

0.25.5:
- esp32: use busy wait in forwardStep()/backwardStep() instead of yield() as proposed by [Issue #115](https://github.com/gin55/FastAccelStepper/issues/115)
- remove blockingWait for forceStop() in move/moveTo/... as this is actually not required. 

0.25.4:
- Add new function forceStop() as solution for [Issue #116](https://github.com/gin66/FastAccelStepper/issues/116)
- esp32: use yield() instead of vTaskDelay(1) as proposed by [Issue #115](https://github.com/gin55/FastAccelStepper/issues/115)

0.25.3:
- esp32: fix [Issue #113](https://github.com/gin66/FastAccelStepper/issues/113):
    Stepper can fail to start as regression introduced in 0.25.0 and present up to 0.25.2
- sam: fix [Issue #111](https://github.com/gin66/FastAccelStepper/issues/111):
    Stepper can fail to start as regression introduced in 0.25.0 and present up to 0.25.2

0.25.2:
- Fix sketch name of RawOneTurn example
- Fix overshooting due to clipping error
- Minor reverse sqrt-table rework

0.25.1:
- expose internal functions for retrieving queue status as requested by [Issue #112](https://github.com/gin66/FastAccelStepper/issues/112):
	ticksInQueue()
	hasTicksInQueue()
	queueEntries()
- SAM: StepperDemo output function was not defined for this architecture
- Fix for compilation error [Issue #113](https://github.com/gin66/FastAccelStepper/issues/113)
    eventually name clash for min()/max()-definition. Renamed own version to fas_min/fas_max.

0.25.0:
- esp32 changes in response to [Issue #106](https://github.com/gin66/FastAccelStepper/issues/106):
	- Select CPU core to run the StepperTask on by using init(cpu)
	- Trigger the watchdog in the StepperTask
	- Ensure that vDelayTask is not called with zero value,
	  which could be the case for portTICK_PERIOD_MS > 5
- SAM Due: fix issue that call to isRunning() after forceStopAndNewPosition() has returned true
  [Issue #111](https://github.com/gin66/FastAccelStepper/issues/111).
- Rework/simplify internal implementation of queue start for the different architectures.
- ensure forceStopAndNewPosition() is really safe to be called from interrupt
- Refactor internal code for less microcontroller dependency
- isMotorRunning() declared as deprecated and add isQueueRunning() as replacement

0.24.2:
- arduino library manager has not taken up the last minute change
  => bump version witout change

0.24.1:
- Add support for atmega32u4, leonardo
- Reorganized StepperDemo to fit in smaller device like atmega32u4
- support for espidf4.4 for arduino
- experimental (broken ?) support for espidf4.4

0.24.0:
- Implement configurable delay after direction pin change and first step in new direction
  [Issue #83](https://github.com/gin66/FastAccelStepper/issues/83).
  The value is set by the third parameter of setDirectionPin().
- Add table of timing values in FastAccelStepper.h for the architectures
- StepperDemo extended:
	- add config mode (press c) for direction pin configuration
- Support changed mpcwpm-definitions in esp-idf v4.4
- Fix warning identified in this [Issue #98](https://github.com/gin66/FastAccelStepper/issues/98) for `fas_abs()` usage


0.23.5:
- Add missing initialization of dir pin to be `PIN_UNDEFINED`.
  With two or more steppers without dir pin, the steppers have run only sequential and not in parallel.

0.23.4:
- Add support for SAM Due (https://github.com/gin66/FastAccelStepper/pull/82)

0.23.3:
- Add CMakeLists.txt for ESP-IDF (https://github.com/gin66/FastAccelStepper/pull/81)
- avr: use reentrant version for disable/enable interrupts [Issue #75](https://github.com/gin66/FastAccelStepper/issues/75)

0.23.2:
- StepperDemo extended:
	- add test sequence 11 for issue #68
- Fix issue #68: getCurrentPosition() could be off by one command's step amount

0.23.1:
- get actual speed from queue if current and next command has at least one step
- improve accuracy for setSpeedInHz() and setSpeedInMilliHz() and use rounding in addition (issue #56)
- Fix issue #67: If the speed changes are below the minimum speed after one step, then the speed will not change

0.23.0:
- getRampState(): Add two flags for current direction
- add function: getCurrentAcceleration()
- `setAcceleration(uint32_t)` changed to `setAcceleration(int32_t)`. Only positive values allowed.
  This way getCurrentAcceleration() can return negative values without range problems
- add function: getCurrentSpeedInUs(), getCurrentSpeedInMilliHz(), getSpeedInMilliHz()
- restructure tests
- StepperDemo extended:
	- esp32 only: Add command reset, which causes a watchdog reset
	- auto switch between speed in milliSteps/s and us/step depending on command H or V

0.22.2:
- esp32: getCurrentPosition() does take current command's pulse count into consideration
- fix issue #57: counter clear needs a strobe on a bit and not only being set


0.22.1:
- disableOutputs() will return false, if called on a running motor with
  autoEnable set to true
- esp32: replace `pcnt_counter_clear()` by preprocessor-directive in relation to issue #55
- esp32: put const table into RAM due to issue #55

0.22.0:
- Internal code clean up/polishing
- replace getPeriodAfterCommandsCompleted() by
	getPeriodInUsAfterCommandsCompleted() and getPeriodInTicksAfterCommandsCompleted()
- StepperDemo outputs for a running motor the period in us and in ticks

0.21.4:
- PoorManFloat changed from 8bit to 9bit mantissa (implicit msb=1)
   => speed steps with acceleration=1 hardly noticeable
- PoorManFloat new functions for reciprocal calculations

0.21.3:
-  Unidirectional mode: moveByAcceleration() with negative values has used previous acceleration till stop

0.21.2:
- Two new API functions: setSpeedInTicks() and getSpeedInTicks()
- setSpeedInHz() and setSpeedInMilliHz() uses higher resolution than us
- esp32: the spare pulse counter attached to a stepper can now be configured and cleared.
- StepperDemo extended:
	- esp32 only: Add command p<n>,<l>,<h> to configure limits for attached pulse counter
	- esp32 only: Add command pc to clear an attachedPulseCounter
	- H<speed>: Set the speed in Steps/s
- Revert change in 0.21.0 for better resolution of calculate ramp speed => new more tests
- Fix bugs in clipping code, which has caused speed jumps
- Ensure no illegal command in coasting after acceleration change

0.21.1:
- RampGenerator uses now the delayed start feature of the queue
- Fix invalid command generated due to upm calculation tolerance at higher speed

0.21.0:
- StepperDemo extended with test sequence 10 for issue #44
- avr: Avoid ClearInterruptFlag() in ISR, which is needed by simavr due to implementation bug
- eliminate need for FOC workaround by updated simavr
- Better resolution of calculate ramp speed to reduce steps of constant speed while accelerating or decelerating.
  Cost is slower execution of ramp generation.
- Fix a minor bug, that while deleration to a slower set speed, the deceleration could overshoot,
  which requires short acceleration
- StepperDemo extended:
	- command u to put selected stepper into unidirectional mode (need reset to restore)
- Fix for issue #47: Restart in unidirectional mode and position count down
- addQueueEntry returns `AQE_ERROR_NO_DIR_PIN_TO_TOGGLE`, if command defines count down and direction pin is undefined

0.20.2:
- Fix for issue #45: if enablePinHighActive has been set to `PIN_UNDEFINED`,
  the externalEnableCall was cleared even if enablePinLowActive still in use.
- Bugfix for issue #46: Avoid creation of invalid command in ramp generator while decelerating

0.20.1:
- few minor speed ups
- StepperDemo extended:
	- avr only: command 'r' toggles erroneous digitalRead() to stepperpin
	- command 'e' toggles interrupt block of ~100us

0.20.0:
- rename setSpeed to setSpeedInUs
- add setSpeedInHz() and setSpeedInMilliHz()
- RampGenerator code reworked and simplified

0.19.0:
- avoid overflow in setSpeed for super slow speed
- setSpeed and setAcceleration return status code
- moveByAcceleration(): check if direction pin is defined for reverse
- add getter functions: getSpeedInUS(), getAcceleration()
- StepperDemo extended:
	- move/moveTo/moveByAcceleration => verbose error code
	- setSpeed/setAcceleration => report invalid data error
	- motor info with speed/acceleration
	- less verbose: if any motor is running, only info for running motor
- fix issue #43: Issue on moveTo() to exactly same target after a completion of stopMove()


0.18.13:
- Add fix for issue #41: High acceleration and high speed

0.18.12:
- Issue #40 fixed:
	- moveTo() has started ramp generator, even if on target position
	- avoid recalculation of ramp on setAcceleration, if unchanged value

0.18.11:
- Remove obsolete `queue_end` variables ticks and `ticks_from_last_step`
- Fix for issue #33: pulse counter needed to be cleared at motor start

0.18.10:
- Reapply modified fix, which was reverted in 0.18.9

0.18.9:
- Fixed esp32 high speed step loss: partial reverted this fix for now

0.18.8:
- New API-function: isStopping()
- Fixed esp32 high speed step loss

0.18.7
- Fix compile error on esp32

0.18.6
- Running forward/backward could start with previous speed in
  opposite direction due to two missing initialization, which are
  present for move/moveTo

0.18.5
- replace 16bit division with `upm_float` division
- ramp generator packs per command steps for 2 ms or more. 
  Before this was 1ms. This change makes huge difference on Atmega2560

0.18.4:
- avr: Step ISR code optimization e.g. get rid of digitalRead/Write
- esp32: get rid of digitalRead/Write, too
- replave 32bit division with 16bit => much better timing on avr

0.18.3:
- esp32: extend API to attach free pulse counter for debugging
- StepperDemo extended for esp32:
	- p<n>: Attach pulse counter n to the selected stepper

0.18.2:
- extend addQueueEntry() with a start flag. This allows to first fill the queue
  and then start the queue. If several motor are started one after the other
  (with interrupts disabled), a nearly synchronous start is possible.
  Which is required for coordinated axis movement
- make use of this in enqueueing commands from ramp generator

0.18.1:
- `moveByAcceleration()` returns `int8_t` result code
- `setDelayToEnable()` returns an `int8_t` instead of int

0.18.0:
- StepperDemo extended:
	- w<ms>: Option to wait in input processing for some ms
	- test sequence 07 added, which fails on esp32
	- avr: free RAM by usage of `output_msg()`
    - tests can return failure, which is displayed at test end
- Rework RampGenerator: pauses are now after the step and not before. This removes
  some irregularity between steps.
- Rework esp32 interrupt code.
- Fix issue #29 and a slow start of a ramp (identified by #29)
- RampGenerator: Support coasting at lower speed for a couple of steps
  to limit interrupt rate for esp32 (or even rejected commands)
- More tests
- esp32: forceStopAndNewPosition() has not emptied the queue
- fixed: In reversing at max speed an abrupt stop could be initiated
- update FastAccelStepper.h: stopMove() does not make new acceleration value valid
- protect non application fields, which are for test purposes

0.17.1:
- esp32: Fixed one/two spurious step pulses after reset mainly (issue #29)
- avr: reworked ISR for more reliable operation (correct steps). (issue #31)
  Remaining risk (primarily three steppers in parallel in 2560) can cause
  an CPU overload and stepper stopping/not running smooth
- Fix issue #32
- Remove interrupts/noInterrupts protection for shared auto enable function.
  => Thus there is a small time window during auto disable, that a new command issued
     may loose steps. This will be addressed in a subsequent release

0.17.0:
- avr: stepper definition support via AVRStepperPins.h
- 2560: all timers and channels are checked with one test
- addQueueEntry(): remove test for steps >= 128
- new function moveByAcceleration() to control stepper speed by positive and
  negative acceleration values.
- stopMove() will not run to stop, if any move command is called afterwards.
  The error code `MOVE_ERR_STOP_ONGOING` has been removed.
- StepperDemo extended:
	- a: Allows to control the stepper speed by positive/negative acceleration values

0.16.8:
- Fix for issue #30: for dirPin undefined, digitalWrite/pinMode was called

0.16.7:
- Avoid unnecessary direction pin toggle on direction change after motor stop
- Fix `MAX_STEPPER` for atmega2560
- Extend simavr tests for atmega2560 and one test for each timer for both varians

0.16.6:
- bugfix in setEnablePin(): if called with `PIN_UNDEFINED`, that value was used with pinMode and digitalWrite()
- Use simavr to perform regression test for avr on HW-simulation
- Reworked the avr ISR code to avoid steps being lost, if the command queue is running out of commands and a new command comes in with steps to be generated
- Extended the planning ahead time to 20ms.... possibly the load for avr is bit high !? 

0.16.5:
- esp32: forwardStep()/backwardStep() works again
- Fix for issue #25: RampGenerator was irritated, if interrupt has processed command too fast.
- Rework definition of isRunning() for esp32 to make it more like avr

0.16.4:
- Example code for platformio (built with ci/build-platformio.sh) references the library code
  via platformio.ini option and not via symbolic links.
- StepperDemo test mode extended:
	- x: Allows to exit test mode
    - I: Allows to toggle motor info while test sequence is running
    - New test sequence 06 due to issue #24
- Fix for issue #24: unplanned stop due to speed changes during ramp down

0.16.3:
- Add another test case for speed reduction, while running (see issue #23)
  This has identified a bug in the ramp generator impacting esp32/avr. This bug is now fixed.

0.16.2:
- Add comments to example RawAccessWithPause (renamed from RawAccessWithDelay)
- addQueueEntry() expects now a const pointer instead of just a pointer
- Rework RawAccess example and test on hw

0.16.1:
- Usage example in readme has not worked due to a bug in the auto enable/disable variable setting.
  => Added the UsageExample under examples

0.16.0:
- disableOutputs() returns boolean success value
- The external enable output routine will be called regularly in case of disable, too
- esp32: fixed loss of pauses in command queue due to pcnt/mcpwm timer interaction.
   This caused V4100 being faster than V4000, even so it should be slower
- ramp generator: fix for high accelerations to have stop command effective

0.15.2:
- Assume for now, that atmega328 and ATmega2560 uses always same pins for OC1A and OC1B

0.15.1:
- Remove the check for specific avr board. This assumes, that all avr boards
  uses Pin 9 and Pin 10 for OC1A and OC1B respectively

0.15.0:
- For the commands in the queue, the minimum time in ticks to execute
  a command is limited to 10 * `MIN_DELTA_TICKS`. For esp32 this relates to
  the time between interrupts of one channel
- `AQE_ERROR_TICKS_TOO_HIGH` removed, because it is already limited by the data type `uint16_t`
- esp32: Change from mcpwm up count mode to up-down count mode
- avr: adjust implementation to esp32: pulse at start of ticks period of a command
- merge pull request from ixil see (https://github.com/gin66/FastAccelStepper/pull/19)

0.14.0:
- Direction pins can be shared by several steppers
- enableOutputs() returns bool to indicate, output was enabled
- Possibility to supply external enable output control
- AddQueueEntry() return values changed: >0 => retry again, <0 => error
- ATmega2560: Allow to change the used timer module with preprocesser variable `FAS_TIMER_MODULE`

0.13.4:
- Automated github test identified a compile error introduced in 0.13.3

0.13.3:
- esp32: Cyclic rate increased from 10ms to 4ms.
	With a planning ahead time of 10ms, there was the risk
	of running out of commands as identified in issue #18

0.13.2:
- StepperDemo: Compact output for stopped motor
- Fixed a bug, where stepper 4-6 misconfigured stepper 1-3 pcnt.
	=> stepper 4-6 had erroneous behavior for speed <500us
    => stepper 1-3 could in trouble, if corresponding stepper 4-6 was running

0.13.1:
- try a mechanism to include application defined config file
- StepperDemo: for avr move messages into program code to reduce RAM usage

0.13.0:
- Support ATmega2560 for three steppers linked to timer 4 (currently hardcoded)

0.12.2:
- StepperDemo modification:
    - Enable direct drive feature in StepperDemo for esp32
    - While direct driving, check if the signals can be applied
    - Add test mode (enter with t). Here can select stepper, a test sequence and run it
    - In total four test sequences implemented until now
- Add detachFromPin() and reattachToPin() to the API. Shouldn't be used from an application.

0.12.1:
- implement runForward()/runBackward()
- avr: fix interrupt for direction change
- StepperDemo modification:
    - r: Call ESP.restart() to check for issue #6

0.12.0:
- reduce data type for command queue entries' ticks value from `uint32_t` to `uint16_t`
   => remove `ABS_MAX_AQE_TICKS`
- each command in queue can now emit up to 255 steps
- StepperDemo modification:
    - r: Call ESP.restart() to check for issue #6
    - Disable direct drive for esp32
- AutoEnable-Pin can be shared by steppers
- avr: fix interrupt for direction change

0.11.3:
- `ABSOLUTE_MAX_AQE_TICKS` is now 65535

0.11.2:
- auto enable on delay implemented by filling the queue with pause
  This allows approx. 60/120 ms delay for avr/esp32
- esp32: two motors in parallel could lead to uncontrolled running steppers.
         Reason was the wrong registration of the shared interrupt service routine

0.11.1:
- AVR works again
- Limit auto enable on delay to approx. 16ms due to further bugs

0.11.0:
- BROKEN ON AVR
- Slowest speed is `TICKS_PER_S`/0xffffffff, which is ~268s between steps
- `ABS_MAX_TICKS` renamed to `ABS_MAX_AQE_TICKS`. Only applicable to raw commands
- Done: Extend command queue entry to perform delay only without step (steps=0) to reduce the 1.0 steps/s

0.10.0:
- setSpeed() silently imposes lower limit for period
- esp32: step pulse length is for high speed with 50% duty cycle and for low speed fixed at 2ms
- addQueueEntry() receives a `stepper_command_s` struct
- esp32: Task priority of ramp generator task has been set to max Priority.
- StepperDemo extended:
	- Q: Quiet the usage info, which takes time to be transmitted.
      Try this NEMA-17 without load:
			M1 A1000000 V20 P1000 W P0 W P500 W P-500 W P0

0.9.5:
- Fix sudden CPU reset on high interrupt load for avr variant. Issue #12

0.9.4:
- Fix possible race condition in `check_for_auto_disable()`
- StepperDemo extended:
	- blocking wait for stepper stop by press W (dangerous: can deadlock)

0.9.3:
- Fix auto on delay: Delay way always replied, even if the output is still enabled

0.9.2:
- Implement new function applySpeedAcceleration()
- StepperDemo extended:
	- trigger applySpeedAcceleration by press U
- fix possible bug in move/moveTo while keepRunning is set

0.9.1:
- reduce interrupt load on esp32

0.9.0:
- implement forceStopAndNewPosition()
- StepperDemo extended:
	- trigger forceStopAndNewPosition by press X
    - set position with press @
    - keep motor running with press K
- addQueueEntry() returns now an `int8_t` instead of an int
- move and moveTo goes to the closest position (+/-2147483647).
  This means continues move(1000) will let the stepper turn in same direction,
  while the position wraps around: 0,1,...,2147483647,-2147483648,-2147483647,...,-1,0,1,...
- add keepRunning() to let the motor continuously run in same direction.
- rename isrSpeedControlEnabled() to isRampGeneratorActive()

0.8.3:
- AVR: timer compare interrupts are only enabled, if stepper is running.
- AVR: on arrival of a command, the queue is started with few µs delay
- Implement backwardStep() and forwardStep()
- Bug solved: Speed changes at very low speed with high acceleration values are not always performed
  Actually speed with period times > 268436µs has not worked at all before.

0.8.2:
- Solved issue: Queue is filled too much, which cause slow response to speed/acceleration changes
  => Queue is filled to max ~10ms into the future.

0.8.1:
- Fix issue #8: Long step times are less accurate than short ones
  => All time delta between steps are cycle accurate
- Add getPeriodAfterCommandsCompleted() to API
- Fix bug due to AutoEnable at ramp start (can find at low speeds)
- StepperDemo outputs: `F_CPU`/`TICKS_PER_S` and stepper period at queue end

0.8.0:
- Change direction with running motor is possible !!!
- stopMove() can be called from interrupt routine
- Refactor ramp generation code into RampGenerator.h/cpp
- StepperDemo: ramp state is written as plain text
- Mention platformio in README

0.7.1:
- StepperDemo extended with commands to 
		return status code from move/moveTo
		toggle motor info (I) to suppress info while steppers are running
		output usage (?)
		output motor info with usage
		test direct drive of stepper by port manipulation bypassing the library (T)
- move/moveTo return error codes

0.7.0: Changes towards 0.6.15
- Fix possible floating point exception (divide by zero), which could happen rarely in `isr_single_fill_queue`
- Remove deprecated functions:
	addQueueStepperStop()
    isStopped()
- internal: remove obsolete `_stepper_num variable`
