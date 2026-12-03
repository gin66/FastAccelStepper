# FastAccelStepper

FastAccelStepper is a high speed alternative for the
[AccelStepper library](http:www.airspayce.com/mikem/arduino/AccelStepper/).
Supported are avr (ATmega 168/328/P, ATmega2560), esp32 and atmelsam due.

Here is a basic example to run a stepper from position 0 to 1000 and back
again to 0.
```

FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper *stepper = NULL;

#define dirPinStepper    5
#define enablePinStepper 6
#define stepPinStepper   9
void setup() {
   engine.init();
   stepper = engine.stepperConnectToPin(stepPinStepper);
   if (stepper) {
      stepper->setDirectionPin(dirPinStepper);
      stepper->setEnablePin(enablePinStepper);
      stepper->setAutoEnable(true);

      stepper->setSpeedInHz(500);
      stepper->setAcceleration(100);
      stepper->moveTo(1000, true);
      stepper->moveTo(0, true);
   }
}

void loop() {}
```

## FastAccelStepperEngine

This engine - actually a factory - provides you with instances of steppers.
### Initialization

The FastAccelStepperEngine is declared with FastAccelStepperEngine().
This is to occupy the needed memory.
```cpp
FastAccelStepperEngine engine = FastAccelStepperEngine();
```
But it still needs to be initialized.
For this init shall be used:
```cpp
void setup() {
   engine.init();
}
```
In a multitasking and multicore system like ESP32, the steppers are
controlled by a continuously running task. This task can be fixed to one
CPU core with this modified init()-call. ESP32 implementation detail: For
values 0 and 1, xTaskCreatePinnedToCore() is used, or else xTaskCreate()
```cpp
  void init(uint8_t cpu_core = 255);
#else
  void init();
#endif
```
### Creation of FastAccelStepper

Using a call to `stepperConnectToPin()` a FastAccelStepper instance is
created. This call tells the stepper, which step pin to use. As the
hardware may have limitations - e.g. no stepper resources anymore, or the
step pin cannot be used, then NULL is returned. So it is advised to check
the return value of this call.
```cpp
#if defined(SUPPORT_SELECT_DRIVER_TYPE)
```
For e.g. esp32, there are two types of driver.
One using mcpwm and pcnt module. And another using rmt module.
This call allows to select the respective driver
```cpp
#define DRIVER_MCPWM_PCNT FasDriver::MCPWM_PCNT
#define DRIVER_RMT FasDriver::RMT
#if defined(SUPPORT_ESP32_I2S)
```
For esp32, there is also an I2S based driver available.
DRIVER_I2S_DIRECT uses the I2S module directly.
DRIVER_I2S_MUX uses the I2S module with a multiplexer.
initI2sMux() must be called before using DRIVER_I2S_MUX.
```cpp
#define DRIVER_I2S_DIRECT FasDriver::I2S_DIRECT
#define DRIVER_I2S_MUX FasDriver::I2S_MUX
  bool initI2sMux(uint8_t data_pin, uint8_t bclk_pin, uint8_t ws_pin);
  void i2sMuxSetBit(uint8_t slot, bool value);
  bool i2sMuxGetBit(uint8_t slot);
#endif
#define DRIVER_DONT_CARE FasDriver::DONT_CARE
  FastAccelStepper* stepperConnectToPin(
      uint8_t step_pin, FasDriver driver_type = DRIVER_DONT_CARE);
#else
  FastAccelStepper* stepperConnectToPin(uint8_t step_pin);
#endif
```
Comments to valid pins:

| Device          | Comment                                                                                           |
|:----------------|:--------------------------------------------------------------------------------------------------|
| ESP32           | Every output capable GPIO can be used                                                             |
| ESP32S2         | Every output capable GPIO can be used                                                             |
| Atmega168/328/p | Only the pins connected to OC1A and OC1B are allowed                                              |
| Atmega2560      | Only the pins connected to OC4A, OC4B and OC4C are allowed.                                       |
| Atmega32u4      | Only the pins connected to OC1A, OC1B and OC1C are allowed                                        |
| Atmel SAM       | This can be one of each group of pins: 34/67/74/35, 17/36/72/37/42, 40/64/69/41, 9, 8/44, 7/45, 6 |
For e.g. esp32 the repetition rate of the stepper task can be changed.
The default delay is 4ms.

The steppertask is looping with:
      manageSteppers()
      wdt_reset()
      delay()

The actual repetition rate of the stepper task is delay + execution time of
manageSteppers()

This function is primary of interest in conjunction with
setForwardPlanningTimeInMs(). If the delay is larger then forward planning
time, then the stepper queue will always run out of commands, which lead to
a sudden stop of the motor. If the delay is 0, then the stepper task will
constantly looping, which may lead to the task blocking other tasks.
Consequently, this function is intended for advanced users.

There is not planned to test this functionality, because automatic testing
is only available for avr devices and those continue to use fixed 4ms rate.

Please be aware, that the configured tick rate aka portTICK_PERIOD_MS is
relevant. Apparently, arduino-esp32 has FreeRTOS configured to have a
tick-rate of 1000Hz
```cpp
  void task_rate(uint8_t delay_ms) { _delay_ms = delay_ms; };
  uint8_t _task_rate() const { return _delay_ms; };
```
## External Pins

If the direction/enable pins are e.g. connected via external HW (shift
registers), then an external callback function can be supplied. The
supplied value is either LOW or HIGH. The return value shall be the status
of the pin (false for LOW or true for HIGH). If returned value and supplied
value do not match, the stepper does not continue, but calls this function
again.

This function is called from cyclic task/interrupt with 4ms rate, which
creates the commands to put into the command queue. Thus the supplied
function should take much less time than 4ms. Otherwise there is risk, that
other running steppers are running out of commands in the queue. If this
takes longer, then the function should be offloaded and return the new
status, after the pin change has been successfully completed.

The callback has to be called on the FastAccelStepperEngine.
See examples/ExternalCall

Stepperpins (enable or direction), which should use this external callback,
need to be or'ed with PIN_EXTERNAL_FLAG ! FastAccelStepper uses this flag
to determine, if a pin is external or internal.
```cpp
  void setExternalCallForPin(bool (*func)(uint8_t pin, uint8_t value));
```
### Debug LED

If blinking of a LED is required to indicate, the stepper controller is
still running, then the port. to which the LED is connected, can be told to
the engine. The periodic task will let the associated LED blink with 1 Hz
```cpp
  static void setDebugLed(uint8_t ledPin);
```
### Synchronized start

Starts the queues of the steppers in steppers[] in one engine operation,
so their first command starts on one event. The engine pre-checks the
queues; the platform-specific start lives in the pd_*/pd_*.cpp file of the
build.
If any queue is already running, the call is rejected and no queue is
started; it returns AqeResultCode::ErrorQueueAlreadyRunning.
Unconnected steppers and empty queues are skipped and do not stop the
others.
Otherwise returns AqeResultCode::OK or the first non-OK code of a
per-stepper addQueueEntry(NULL, true) call.
```cpp
  AqeResultCode synchronizedStart(FastAccelStepper** const steppers,
                                  uint8_t cnt);
```
### Return codes of calls to `move()` and `moveTo()`

The defined preprocessor macros are MOVE_xxx:
MOVE_OK: All is OK:
MOVE_ERR_NO_DIRECTION_PIN: Negative direction requested, but no direction pin
MOVE_ERR_SPEED_IS_UNDEFINED: The maximum speed has not been set yet
MOVE_ERR_ACCELERATION_IS_UNDEFINED: The acceleration to use has not been set
yet
### Return codes of `rampState()`

The return value is an uint8_t, which consist of two fields:

| Bit 7   | Bits 6-5  | Bits 4-0 |
|:--------|:----------|:---------|
|Always 0 | Direction | State    |

The bit mask for direction and state:
```cpp
#define RAMP_DIRECTION_MASK (32 + 64)
#define RAMP_STATE_MASK (1 + 2 + 4 + 8 + 16)
```
The defined ramp states are:
```cpp
#define RAMP_STATE_IDLE 0
#define RAMP_STATE_COAST 1
#define RAMP_STATE_ACCELERATE 2
#define RAMP_STATE_DECELERATE 4
#define RAMP_STATE_REVERSE (4 + 8)
#define RAMP_STATE_ACCELERATING_FLAG 2
#define RAMP_STATE_DECELERATING_FLAG 4
```
And the two directions of a move
```cpp
#define RAMP_DIRECTION_COUNT_UP 32
#define RAMP_DIRECTION_COUNT_DOWN 64
```
A ramp state value of 2 is set after any move call on a stopped motor
and until the stepper task is serviced. The stepper task will then
control the direction flags

## Timing values - Architecture dependent

### AVR
|VARIABLE         | Value       | Unit                    |
|:----------------|------------:|:------------------------|
|TICKS_PER_S      | 16_000_000  | [ticks/s]               |
|MIN_CMD_TICKS    |  640        | [1/TICKS_PER_S seconds] |
|MIN_DIR_DELAY_US |   40        | [µs]                    |
|MAX_DIR_DELAY_US | 4095        | [µs]                    |

### ESP32
|VARIABLE         | Value       | Unit                    |
|:----------------|------------:|:------------------------|
|TICKS_PER_S      | 16_000_000  | [ticks/s]               |
|MIN_CMD_TICKS    | 3200        | [1/TICKS_PER_S seconds] |
|MIN_DIR_DELAY_US |  200        | [µs]                    |
|MAX_DIR_DELAY_US | 4095        | [µs]                    |

### SAM DUE
|VARIABLE         | Value       | Unit                    |
|:----------------|------------:|:------------------------|
|TICKS_PER_S      | 21_000_000  | [ticks/s]               |
|MIN_CMD_TICKS    | 4200        | [1/TICKS_PER_S seconds] |
|MIN_DIR_DELAY_US |  200        | [µs]                    |
|MAX_DIR_DELAY_US | 3120        | [µs]                    |

# FastAccelStepper
Is this pin number an I2S mux slot rather than a GPIO?

The low five bits are the slot and PIN_I2S_FLAG marks it, so a mux slot is
`0x40 | slot` -- 64 and up, which is not a pin on any ESP32. Callers that
would otherwise hand such a value to the GPIO driver have to ask this first:
the flag is *kept* on a mux direction/enable pin (the queue needs it to find
the bit in the frame), so stripping it on the way in would lose the slot.
Every platform without I2S answers false, so the call sites need no #if.

Off ESP32 there is no PIN_I2S_FLAG at all, so nothing can be a mux slot.
```cpp
static bool isI2sMuxPin(uint8_t pin) {
#if defined(PIN_I2S_FLAG)
  return (pin & PIN_I2S_FLAG) != 0;
#else
  (void)pin;
  return false;
#endif
}
```
## Step Pin
step pin is defined at creation. Here can retrieve the pin
```cpp
  uint8_t getStepPin() const;
```
## Direction Pin
if direction pin is connected, call this function.

If the pin number is >= 128, then the direction pin is assumed to be
external and the external callback function (set by
`setExternalCallForPin()`) is used to set the pin. For direction pin, this
is implemented for esp32 and its supported derivates, and avr and its
derivates except atmega32u4

For slow driver hardware the first step after any polarity change of the
direction pin can be delayed by the value dir_change_delay_us. The allowed
range is MIN_DIR_DELAY_US and MAX_DIR_DELAY_US. The special value of 0
means, that no delay is added. Values 1 up to MIN_DIR_DELAY_US will be
clamped to MIN_DIR_DELAY_US. Values above MAX_DIR_DELAY_US will be clamped
to MAX_DIR_DELAY_US. For external pins, dir_change_delay_us is ignored,
because the mechanism applied for external pins provides already pause
in the range of ms or more.

ESP32 I2S_DIRECT requires a GPIO (or external pin >= 128). I2S mux slots
(`pin | PIN_I2S_FLAG`) are valid only with I2S_MUX.

ESP32 MCPWM/PCNT inserts one MIN_CMD_TICKS pause (old DIR) before a
direction change. apply_command() runs at MCPWM compare (tick 1, TEA),
when STEP has just gone high; STEP stays high until TEP. The pause
defers the DIR toggle to TEA of that pause, with STEP already low
(#370). Independent of dir_change_delay_us.

ESP-IDF 5+ also latches generator actions at TEZ/TEP (one-command
pipeline). startQueue applies the first command with immediate update
so leftover utea=2 cannot pulse during a leading pause.
```cpp
  void setDirectionPin(uint8_t dirPin, bool dirHighCountsUp = true,
                       uint16_t dir_change_delay_us = 0);
  uint8_t getDirectionPin() const { return _dirPin; }
  bool directionPinHighCountsUp() const { return _dirHighCountsUp; }
```
Ticks of the pause to issue *before* a direction change (old DIR), for
pipeline drain (RMT/I2S/MCPWM). 0 means none, so it is also the pause
count: one pause of this length, or none. Coordinated n-axis planners
should emit it on every axis, not wait for inject.
```cpp
  uint16_t getDirChangeBeforeTicks() const;
```
Ticks of the pause that carries the new DIR: max of the user
`dir_change_delay_us` from `setDirectionPin()` and the driver's
after-delay. External DIR pins return 2 ms. 0 means none.
```cpp
  uint16_t getDirChangeAfterTicks() const;
```
## Enable Pin
if enable pin is connected, then use this function.

If the pin number is >= 128, then the enable pin is assumed to be
external and the external callback function (set by
`setExternalCallForPin()`) is used to set the pin.

In case there are two enable pins: one low and one high active, then
these calls are valid and both pins will be operated:
   setEnablePin(pin1, true);
   setEnablePin(pin2, false);
If pin1 and pin2 are same, then the last call will be used.
```cpp
  void setEnablePin(uint8_t enablePin, bool low_active_enables_stepper = true);
  uint8_t getEnablePinHighActive() const { return _enablePinHighActive; }
  uint8_t getEnablePinLowActive() const { return _enablePinLowActive; }
```
using enableOutputs/disableOutputs the stepper can be enabled and disabled
For a running motor with autoEnable set, disableOutputs() will return false
  bool enableOutputs();returns true, if enabled
  bool disableOutputs();returns true, if disabled
In auto enable mode, the stepper is enabled before stepping and disabled
afterwards. The delay from stepper enabled till first step and from
last step to stepper disabled can be separately adjusted.

setDelayToEnable() sets the delay from enable to first step.
Return values:
  - DelayResultCode::OK:       Delay accepted
  - DelayResultCode::TOO_LOW:  Delay is 0 (minimum is 1µs)
  - DelayResultCode::TOO_HIGH: Delay exceeds MAX_ON_DELAY_TICKS
                               (~120ms ESP32, ~60ms AVR @ 16MHz)

setDelayToDisable() sets the delay from last step to disable.
This is executed in the periodic stepper task (~4-10ms rate) and thus
has several ms of jitter.
```cpp
  void setAutoEnable(bool auto_enable);
  DelayResultCode setDelayToEnable(uint32_t delay_us);
  void setDelayToDisable(uint16_t delay_ms);
```
## Stepper Position
Retrieve the current position of the stepper.

While a move is running, this value leads the step pin. The driver
accepts steps into its pipeline before those pulses are emitted. At
high speed the lead is large: on ESP32 RMT one step can be a single
symbol, and a full symbol block plus the next chunk can already be
committed. getCurrentPosition() does not estimate how far that
pipeline has played out.

If the pulses that have already left the pin are what matters,
attach a pulse counter and use readPulseCounter(). Counters 6 and 7
are not used by the stepper drivers.
```cpp
  int32_t getCurrentPosition() const;
```
Set the current position of the stepper - either in standstill or while
moving.
   for esp32: the implementation uses getCurrentPosition(), which does not
              consider the steps of the current command
              => recommend to use only in standstill
```cpp
  void setCurrentPosition(int32_t new_pos);
```
Direction of the last command accepted by the queue: true = count up.
This is the value the DIR-change logic compares against, so a coordinated
planner that re-syncs uses it for a timekeeping pause, which must repeat
queue_end.count_up.
```cpp
  bool getCurrentDirection() const;
```
## Stepper running status
is true while the stepper is running or ramp generation is active
```cpp
  bool isRunning() const;
```
## Speed
For stepper movement control by FastAccelStepper's ramp generator

Speed can be defined in four different units:
- In Hz: This means steps/s
- In millHz: This means in steps/1000s
- In us: This means in us/step

For the device's maximum allowed speed, the following calls can be used.
```cpp
  uint16_t getMaxSpeedInUs() const;
  uint16_t getMaxSpeedInTicks() const;
  uint32_t getMaxSpeedInHz() const;
  uint32_t getMaxSpeedInMilliHz() const;
```
For esp32 and avr, the device's maximum allowed speed can be overridden.
Allocating a new stepper will override any absolute speed limit.
This is absolutely untested, no error checking implemented.
Use at your own risk !
```cpp
#if defined(SUPPORT_UNSAFE_ABS_SPEED_LIMIT_SETTING)
  void setAbsoluteSpeedLimit(uint16_t max_speed_in_ticks);
#endif
```
Setting the speed can be done with the four `setSpeed...()` calls.
The new value will be used only after call of these functions:

- `move()`
- `moveTo()`
- `runForward()`
- `runBackward()`
- `applySpeedAcceleration()`
- `moveByAcceleration()`

Note: no update on `stopMove()`

Returns 0 on success, or -1 on invalid value.
Invalid is faster than MaxSpeed or slower than ~250 Mio ticks/step.
```cpp
  int8_t setSpeedInUs(uint32_t min_step_us);
  int8_t setSpeedInTicks(uint32_t min_step_ticks);
  int8_t setSpeedInHz(uint32_t speed_hz);
  int8_t setSpeedInMilliHz(uint32_t speed_mhz);
```
To retrieve current set speed. This means, while accelerating and/or
decelerating, this is NOT the actual speed !
```cpp
  uint32_t getSpeedInUs() const { return _rg.getSpeedInUs(); }
  uint32_t getSpeedInTicks() const { return _rg.getSpeedInTicks(); }
  uint32_t getSpeedInMilliHz() const { return _rg.getSpeedInMilliHz(); }
```
If the current speed is needed, then use `getCurrentSpeed...()`. This
retrieves the actual speed.

| value | description                  |
|:-----:|:-----------------------------|
|   = 0 | while not moving             |
|   > 0 | while position counting up   |
|   < 0 | while position counting down |

If the parameter realtime is true, then the most actual speed
from the stepper queue is derived. This works only, if the queue
does not contain pauses, which is normally the case for slow speeds.
Otherwise the speed from the ramp generator is reported, which is
done always in case of `realtime == false`. That speed is typically
the value of the speed a couple of milliseconds later.

The drawback of `realtime == true` is, that the reported speed
may either come from the queue or from the ramp generator.
This means the returned speed may have jumps during
acceleration/deceleration.

For backward compatibility, the default is true.
```cpp
  int32_t getCurrentSpeedInUs(bool realtime = true) const;
  int32_t getCurrentSpeedInMilliHz(bool realtime = true) const;
```
## Acceleration
 setAcceleration() expects as parameter the change of speed
 as step/s².
 If for example the speed should ramp up from 0 to 10000 steps/s within
 10s, then the acceleration is 10000 steps/s / 10s = 1000 steps/s²

New value will be used after call to
move/moveTo/runForward/runBackward/applySpeedAcceleration/moveByAcceleration

note: no update on stopMove()

Returns 0 on success, or -1 on invalid value (<=0)
```cpp
  int8_t setAcceleration(int32_t step_s_s) {
    return _rg.setAcceleration(step_s_s);
  }
  uint32_t getAcceleration() const { return _rg.getAcceleration(); }
```
getCurrentAcceleration() retrieves the actual acceleration.
   = 0 while idle or coasting
   > 0 while speed is changing towards positive values
   < 0 while speed is changing towards negative values
```cpp
  int32_t getCurrentAcceleration() const {
    return _rg.getCurrentAcceleration();
  }
```
## Linear Acceleration
 setLinearAcceleration expects as parameter the number of steps,
 where the acceleration is increased linearly from standstill up to the
 configured acceleration value. If this parameter is 0, then there will be
 no linear acceleration phase

 If for example the acceleration should ramp up from 0 to 10000 steps/s^2
 within 100 steps, then call setLinearAcceleration(100)

 The speed at which linear acceleration turns into constant acceleration
 can be calculated from the parameter linear_acceleration_steps.
 Let's call this parameter `s_h` for handover steps.
 Then the speed is:
      `v_h = sqrt(1.5 * a * s_h)`

New value will be used after call to
move/moveTo/runForward/runBackward/applySpeedAcceleration/moveByAcceleration

note: no update on stopMove()
```cpp
  void setLinearAcceleration(uint32_t linear_acceleration_steps) {
    _rg.setLinearAcceleration(linear_acceleration_steps);
  }
```
## Jump Start
setJumpStart expects as parameter the ramp step to start from standstill.

The speed at which the stepper will start can be calculated like this:
- If linear acceleration is not in use:
      start speed `v = sqrt(2 * a * jump_step)`
- If linear acceleration is in use and `jump_step <= s_h`:
      start speed `v = sqrt(1.5*a)/s_h^(1/6) * jump_step^(2/3)`
- If linear acceleration is in use and `jump_step > s_h`:
      start speed `v = sqrt(2 * a * (jump_step - s_h/4))`


New value will be used after call to
move/moveTo/runForward/runBackward
```cpp
  void setJumpStart(uint32_t jump_step) { _rg.setJumpStart(jump_step); }
```
## Apply new speed/acceleration value
This function applies new values for speed/acceleration.
This is convenient especially, if the stepper is set to continuous running.
```cpp
  void applySpeedAcceleration();
```
## Move commands
### move() and moveTo()
start/move the stepper for (move) steps or to an absolute position.

If the stepper is already running, then the current running move will be
updated together with any updated values of acceleration/speed. The move is
relative to the target position of any ongoing move ! If the new
move/moveTo for an ongoing command would reverse the direction, then the
command is silently ignored.
return values are the MOVE_... constants
```cpp
  MoveResultCode move(int32_t move, bool blocking = false);
  MoveResultCode moveTo(int32_t position, bool blocking = false);
```
### keepRunning()
This command flags the stepper to keep run continuously into current
direction. It can be stopped by stopMove.
Be aware, if the motor is currently decelerating towards reversed
direction, then keepRunning() will speed up again and not finish direction
reversal first.
```cpp
  void keepRunning();
  bool isRunningContinuously() const { return _rg.isRunningContinuously(); }
```
### runForward() and runBackwards()
These commands just let the motor run continuously in one direction.
If the motor is running in the opposite direction, it will reverse
return value as with move/moveTo
```cpp
  MoveResultCode runForward();
  MoveResultCode runBackward();
```
### forwardStep() and backwardStep()
forwardStep()/backwardstep() can be called, while stepper is not moving
If stepper is moving, this is a no-op.
backwardStep() is a no-op, if no direction pin defined
It will immediately let the stepper perform one single step.
If blocking = true, then the routine will wait till isRunning() is false
```cpp
  void forwardStep(bool blocking = false);
  void backwardStep(bool blocking = false);
```
### moveByAcceleration()
moveByAcceleration() can be called, if only the speed of the stepper
is of interest and that speed to be controlled by acceleration.
The maximum speed (in both directions) to be set by setSpeedInUs() before.
The behaviour will be:
   acceleration > 0  => accelerate towards positive maximum speed
   acceleration = 0  => keep current speed
   acceleration < 0
       => accelerate towards negative maximum speed if allow_reverse
       => decelerate towards motor stop if allow_reverse = false
return value as with move/moveTo
```cpp
  MoveResultCode moveByAcceleration(int32_t acceleration,
                                    bool allow_reverse = true);
```
### stopMove()
Stop the running stepper with normal deceleration.
This only sets a flag and can be called from an interrupt !
```cpp
  void stopMove();
  bool isStopping() const { return _rg.isStopping(); }
```
### stepsToStop()
This returns the current step value of the ramp.
This equals the number of steps for a motor to
reach the current position and speed from standstill
and to come to standstill with deceleration if stopped
immediately.
This value is valid with or without linear acceleration
being used.
Primary use is to forecast possible stop position.
The stop position is:
   getCurrentPosition() + stepsToStop()
in case of a motor running in positive direction.
```cpp
  uint32_t stepsToStop() const { return _rg.stepsToStop(); }
```
### forceStop()
Abruptly stop the running stepper without deceleration.
This can be called from an interrupt !

The stepper command queue will be processed, but no further commands are
added. This means, that the stepper can be expected to stop within approx.
20ms.
```cpp
  void forceStop();
```
abruptly stop the running stepper without deceleration.
This can be called from an interrupt !

No further step will be issued. As this is aborting all commands in the
queue, the actual stop position is lost (recovering this position cannot be
done within an interrupt). So the new position after stop has to be
provided and will be set as current position after stop.
```cpp
  void forceStopAndNewPosition(int32_t new_pos);
```
Return the cause of the last stop and clear it. For a planner that shares
the queue with the ramp API: it polls this to notice that a member axis
was stopped manually (stopMove) or abruptly (forceStop /
forceStopAndNewPosition) and then aborts the coordinated plan.
```cpp
  StepperStopCause takeStopCause();
  StepperStopCause getStopCause() const {
    return (StepperStopCause)_stop_cause;
  }
```
### resumeCommands()
Rearm the queue after forceStop() or forceStopAndNewPosition().

Both stops set a queue admission latch: addQueueEntry() then refuses every
command with AQE_ERROR_COMMANDS_SUSPENDED, including
addQueueEntry(NULL, start). The latch is a backstop against a planner whose
own stop flag is wrong, so it stays set until a caller explicitly rearms.

This is the public key to it, and it is required by the low-level
addQueueEntry() API: without it, a caller that aborted cannot queue again
on the same connection. The high-level API needs no call -- the ramp clears
the latch itself on the next fill_queue() pass.

Note this does not resume motion. After forceStopAndNewPosition() the queue
was emptied and the position was overwritten, so the caller owns the
coordinate from here (see setCurrentPosition()).

Not for clearing a stop mid-flight: to abort, use forceStop() or
forceStopAndNewPosition().
```cpp
  void resumeCommands();
```
True while commands are refused. See resumeCommands().
```cpp
  bool areCommandsSuspended() const;
```
get the target position for the current move.
As of now, this position is the view of the stepper task.
This means, the value will stay unchanged after a move/moveTo until the
stepper task is executed.
In keep running mode, the targetPos() is not updated
```cpp
  int32_t targetPos() const { return _rg.targetPosition(); }
```
### Task planning
The stepper task adds commands to the stepper queue until
either at least two commands are planned, or the commands
cover sufficient time into the future. Default value for that time is 20ms.

The stepper task is cyclically executed every ~4ms.
Especially for avr, the step interrupts puts a significant load on the uC,
so the cyclical stepper task can even run for 2-3 ms. On top of that,
other interrupts caused by the application could increase the load even
further.

Consequently, the forward planning should fill the queue for ideally two
cycles, this means 8ms. This means, the default 20ms provide a sufficient
margin and even a missed cycle is not an issue.

The drawback of the 20ms is, that any change in speed/acceleration are
added after those 20ms and for an application, requiring fast reaction
times, this may impact the expected performance.

Due to this the forward planning time can be adjusted with the following
API call for each stepper individually.

### Driver in-flight (read-ahead) contract
`fill_queue()` fills the queue to `_forward_planning_in_ticks` (default
20 ms), and while a move is running the queue MUST NOT run low. A pulse
driver, though, drains commands out of the queue into its own hardware
pipeline "in flight" ahead of the pin, so the queue only needs to keep
commands for *that* pipeline fed. The contract is therefore:

  forward_planning_ticks  >  driver's maximum in-flight time

Otherwise the driver can drain the whole queue mid-move, find it empty
and stop/under-run. Each driver must state how much it will drain at
most (in flight):
  - AVR / SAM / SAMD / Teensy / Pico: no buffered pipeline; at most one
    command at a time is consumed, so in-flight is one command.
  - ESP32 I2S: the DMA blocks, I2S_BLOCK_COUNT*I2S_BLOCK_TICKS = 1 ms.
  - ESP32 MCPWM/PCNT: generator actions latch at TEZ/TEP, so the timer
    holds about one command in its shadow/active registers plus the
    period being generated; in-flight is ~one command.
  - ESP32 RMT (IDF4): the half filler ping-pongs one PART_SIZE-symbol
    half per threshold; the RMT memory holds two halves, so in-flight is
    the playback time of 2*PART_SIZE symbols (bounded by the command
    periods, which the fill routine limits).
  - ESP32 RMT (IDF5/6): rmt_encode_fill() caps every RMT sub-entry (the
    step high and every low chunk) at RMT_MAX_SYMBOL_TICKS
    (= RMT_BLOCK_TICKS/(2*PART_SIZE)). A symbol holds TWO sub-entries, so a
    symbol is at most 2*RMT_MAX_SYMBOL_TICKS and one RMT half
    (PART_SIZE symbols) spans at most RMT_BLOCK_TICKS = 8000 ticks =
    0.5 ms. The channel's mem_block_symbols = 2*PART_SIZE buffer therefore
    holds at most RMT_BUFFER_TICKS = 16000 ticks = 1 ms, and that is the
    driver's in-flight. The direction-change drain must exceed it, because
    the DIR toggle is executed while encoding, not while playing: see
    esp32_before_pause_ticks(). See
    extras/doc/implemented/040_idf6_rmt_slow.md.

Attention:
- This is only for advanced users: no error checking is implemented.
- Only change the forward planning time, if the stepper is not running.
- It must stay above the used driver's maximum in-flight time, otherwise
  the queue can drain mid-move.
- Too small values bear the risk of a stepper running at full speed
  suddenly stopping
  due to lack of commands in the queue.
```cpp
  void setForwardPlanningTimeInMs(uint8_t ms) {
    _forward_planning_in_ticks = ms;
```
    _forward_planning_in_ticks *= TICKS_PER_S / 1000;ticks per ms
```cpp
  }
```
## Intermediate Level Stepper Control for Advanced Users

The main purpose is to bypass the ramp generator as mentioned in
[#299](https:github.com/gin66/FastAccelStepper/issues/299).
This shall allow to run consecutive small moves with fixed speed.
The parameters are steps (which can be 0) and duration in ticks.
steps=0 makes sense in order to keep the time running and not
getting out of sync.
Due to integer arithmetics the actual duration may be off by a small value.
That's why the actual_duration in TICKS is returned.
The application should consider this for the next runTimed move.

The optional parameter is a boolean called start. This allows for the first
invocation to not start the queue yet. This is for managing steppers in
parallel. It allows to fill all steppers' queues and then kick it off by a
call to `moveTimed(0,0,NULL,true)`. Successive invocations can keep true.

In order to not have another lightweight ramp generator running in
background interrupt, the expecation to the application is, that this
function is frequently enough called without the queue being emptied.

The current implementation immediately starts with a step, if there should
be one. Perhaps performing the step in the middle of the duration is more
appropriate ?

A pause (steps = 0, duration > 0) uses the last queued direction, XOR
prepare_revert (default false). So a normal pause does not toggle DIR;
moveTimed(0, dt, ..., true) is a pause in the opposite direction.

A move that changes direction makes the queue driver inject a pause command
(see "Capacity and direction-change pauses" below). These pauses extend the
time the move takes and they consume queue slots. If a pause is injected,
moveTimed() returns AQE_DIR_CHANGE_PAUSE_INJECTED or
AQE_DIR_PIN_2MS_PAUSE_ADDED and the command was NOT enqueued; in this case
*actual_duration carries the ticks of the one injected pause. The
application accumulates this value per retry (e.g. an "extra" variable) and
computes the drift only after the move is accepted. The application has to
account for the pauses - e.g. when scheduling the next timed move or when
deciding that a stepper has finished - in order to not get out of sync with
the stepper timing. Coordinated multi-axis motion can issue a
prepare_revert pause on the reversing axis and the same duration as a
normal pause on the others.

Recommended retry pattern:
  uint32_t actual = 0, extra = 0;
  for (;;) {
    rc = stepper.moveTimed(steps, duration, &actual);
    if (rc == DirChangePauseInjected || rc == DirPin2msPauseAdded) {
      extra += actual;
      continue;
    }
    if (rc == MOVE_TIMED_OK || rc == MOVE_TIMED_EMPTY) {
      drift = (int32_t)(duration - (actual + extra));
      break;
    }
    ... other retry codes unchanged ...
  }

### MoveTimedResultCode - Return codes for moveTimed()

This enum extends AqeResultCode with additional codes:

Positive values (retry later):
- MOVE_TIMED_BUSY (7):      Queue too full to append this timed move
- MOVE_TIMED_EMPTY (8):     Queue ran empty, but move was appended
- AQE_DIR_CHANGE_PAUSE_INJECTED (6): Direction-change pause injected, the
  move command was NOT enqueued. *actual_duration holds the injected pause
  ticks. Accumulate and retry the same move.
- AQE_DIR_PIN_2MS_PAUSE_ADDED (5): 2ms pause for an external direction pin
  inserted, the move command was NOT enqueued. *actual_duration holds the
  injected pause ticks. Accumulate and retry the same move.
- (plus AQE_QUEUE_FULL, AQE_DIR_PIN_IS_BUSY,
  AQE_WAIT_FOR_ENABLE_PIN_ACTIVE, AQE_DEVICE_NOT_READY from
  AqeResultCode)

Zero:
- MOVE_TIMED_OK (0):        Move successfully appended

Negative values (errors):
- MOVE_TIMED_TOO_LARGE_ERROR (-4): Move exceeds queue capacity.
  Queue depth is 32 (ESP32/SAM) or 16 (AVR). Each entry emits max 255
  steps. For slow speeds (>65535 ticks/step), pauses are needed, reducing
  capacity. Recommendation: keep duration in the range of milliseconds.

### Capacity and direction-change pauses

A direction change makes the queue driver inject pause commands on top of
the step command itself: buffered drivers (ESP32 RMT, I2S) first drain
their output pipeline so no step in the old direction is emitted after the
change, and every driver enforces a configured direction-pin delay with a
pause command that carries the change. At most one pause is injected per
addQueueEntry()/moveTimed() call; the total number over the course of a
move is driver dependent (e.g. the ESP32 RMT driver needs up to three
pauses across retries). moveTimed() therefore reserves two extra slots up
front and only admits a move when the whole move plus the reserved slots
fits into the queue at once (atomic append). Otherwise it returns
MOVE_TIMED_BUSY instead of silently dropping steps mid-append (see
Issue 370).

As a consequence a single move may use at most QUEUE_LEN - 2 queue
entries. For streaming at fixed speed it is recommended to keep the number
of queue commands a move generates well below QUEUE_LEN/2 and to split
larger moves on the application side, so the reserved slots never block a
steady feed.
- (plus AQE_ERROR_TICKS_TOO_LOW, AQE_ERROR_EMPTY_QUEUE_TO_START,
   AQE_ERROR_NO_DIR_PIN_TO_TOGGLE from AqeResultCode)
```cpp
  MoveTimedResultCode moveTimed(int16_t steps, uint32_t duration,
                                uint32_t* actual_duration, bool start = true,
                                bool prepare_revert = false);
```
## Low Level Stepper Queue Management (low level access)

This interface bypasses the ramp generator and writes raw commands into
the per-stepper queue. It gives full control over position, speed and
direction, but the application is responsible for the ramp. It is meant
for applications doing their own motion planning, e.g. a G-code
interpreter.

The high level interface always ends a move at speed ~0 at the target
position and does not expose the exact position/speed/acceleration
relation while running. To chain segments without stopping in between,
this low level interface (or a planner built on it) is required.

For coordinated multi-axis motion prefer the planners that sit on top of
this interface: FasNAxis (polyline, as fast as possible) and FasTimed
(constant speed for a given duration). They use the queues below and
complement the raw interface, so they should be the first choice unless
fully custom commands are needed.

To stay tick-exact, the queue must not run empty and interrupts must be
serviced in time. Do not block interrupts for long. On esp32, do not write
to flash while a stepper is running (e.g. an OTA update): motion continues
but is noticeably bumpy.

If the queue is already running, then the start parameter is obsolete.
But the queue may run out of commands while executing addQueueEntry,
so it is better to set start=true to automatically restart/continue
a running queue.

If the queue is not running, then the start parameter defines starting it
or not. The latter case is of interest to first fill the queue and then
start it.

The call addQueueEntry(NULL, true) just starts the queue. A synchronized
start of several steppers is the single engine operation
FastAccelStepperEngine::synchronizedStart(), which releases the listed
queues in one engine operation. The per-stepper call should still return
very fast, too, in case the queue is full and not started.
### Direction Change Delay Enforcement

If the new command's direction differs from the previous command,
addQueueEntry() will automatically insert pause commands to ensure
sufficient delay before the first step in the new direction:

- For external direction pins (pin >= 128): The direction pin is controlled
  via an external callback (e.g., to an I/O expander). To avoid steps in
  the wrong direction, the queue must be empty of steps before the
  direction change. If steps are present or the external callback is still
  pending, a 2ms pause is inserted and AQE_DIR_PIN_2MS_PAUSE_ADDED is
  returned. The caller should retry until the queue drains and the callback
  completes.

- For regular direction pins: If a pause is required (a configured
  dir_change_delay_us > 0 and/or the driver needs to drain its output
  pipeline before the change), one or more pause commands are queued and
  AQE_DIR_CHANGE_PAUSE_INJECTED is returned WITHOUT enqueueing the
  submitted command. The caller must retry (the same as for
  AQE_DIR_PIN_2MS_PAUSE_ADDED); moveTimed() and the internal queue fill
  do so automatically. On the retry the direction already matches, or the
  pauses are skipped, and the command is enqueued.

  ESP32 I2S GPIO DIR is async at fill time, so both DMA blocks must be
  pause (2*I2S_BLOCK_TICKS before the change). I2S mux-slot DIR is valid
  only with I2S_MUX and needs I2S_BLOCK_TICKS after the change (the mask
  applies to the next buffer). I2S_DIRECT direction pins are GPIO.

- For autoEnable mode: The enable-on delay is extended to at least
  dir_change_delay_ticks if a direction change occurs.

### stepper_command_s structure

This structure defines a low-level stepper motor command for
addQueueEntry():

- `ticks`: Number of ticks between each step. Must be >=
getMaxSpeedInTicks().
  There are TICKS_PER_S ticks per second (platform dependent).

- `steps`: Number of steps to send. If 0, this is a pause command lasting
  for `ticks` ticks.

- `count_up`: Direction. True = direction pin HIGH, False = direction pin
LOW.

Constraint: `ticks * steps` must be >= MIN_CMD_TICKS.

Example: ticks=TICKS_PER_S/1000, steps=3, count_up=true means:
1. Direction pin set to HIGH
2. One step is generated
3. Exactly 1ms after the first step, the second step
4. Exactly 1ms after the second step, the third step
5. The stepper waits for 1ms
6. The next command is processed

A command with steps=N and ticks=T occupies N*T ticks: N steps spaced T
apart, plus a trailing wait of T after the last step. The next command
then starts right after that, so its first step is T ticks after the last
step of the previous command.

### Slow step rates and the uint16_t ticks limit

`ticks` is a uint16_t, so the longest gap between two steps is 65535
ticks (~4.1ms at 16MHz). Slower stepping is done by inserting pause
commands (steps = 0) between steps, because the queue time is the sum of
all commands. Example: 3 steps every 10ms at TICKS_PER_S=16MHz:

- ticks=40000, steps=1, count_up=true   (first step)
- ticks=40000, steps=0, count_up=true   (pause)
- ticks=40000, steps=0, count_up=true   (pause)
- ticks=40000, steps=0, count_up=true   (pause)
- ticks=40000, steps=1, count_up=true   (second step)
- ... and so on for the third step

The 16 bit limit is deliberate: the esp32 pulse generator registers are
16 bit and this keeps AVR and esp32 on the same code path. The queue holds
only ~10ms of commands, so the application can react to position, speed
and acceleration changes almost instantly; wider tick values would only
make the driver slower.

### AqeResultCode - Return codes for addQueueEntry()

Positive values indicate the caller should retry later:
- AQE_OK (0):                      Command added successfully
- AQE_QUEUE_FULL (1):              Queue is full, retry later
- AQE_DIR_PIN_IS_BUSY (2):         Direction pin is busy, retry later
- AQE_WAIT_FOR_ENABLE_PIN_ACTIVE (3): Waiting for enable delay, retry later
- AQE_DEVICE_NOT_READY (4):        Device not ready, retry later
- AQE_DIR_PIN_2MS_PAUSE_ADDED (5): 2ms pause queued for an external dir
  pin; retry until the callback completes
- AQE_DIR_CHANGE_PAUSE_INJECTED (6): dir-change pause(s) queued; retry to
  enqueue the submitted command

Negative values indicate errors (do not retry):
- AQE_ERROR_TICKS_TOO_LOW (-1):        the command is too fast to be
  queued. Two separate checks, and the second is the one that surprises:
  ticks must be >= getMaxSpeedInTicks(), AND the command's total duration
  must be >= MIN_CMD_TICKS (200us, i.e. TICKS_PER_S / 5000). The duration
  is ticks * steps for a multi-step command, so a command of `steps` steps
  at period `ticks` is accepted when ticks * steps >= MIN_CMD_TICKS. A
  pause (steps == 0) and a single-step command have duration == ticks, so
  for those two the period itself must clear MIN_CMD_TICKS: a single step
  cannot be queued faster than 200us, however fast the driver is.
  Consequence: getMaxSpeedInTicks() is the fastest *period*, not the
  fastest value that can appear as `ticks` on its own. To run at that
  period, put enough steps in the command to reach MIN_CMD_TICKS.
- AQE_ERROR_EMPTY_QUEUE_TO_START (-2): Empty command with start=true, but
queue empty
- AQE_ERROR_NO_DIR_PIN_TO_TOGGLE (-3): count_up=false without direction pin

### aqeRetry() / aqeRetryImmediately() / aqeIsOk() - helpers for
AqeResultCode

aqeRetry(code) returns true for all positive codes, i.e. every code that
indicates the caller should retry addQueueEntry() later. Negative codes
(errors) and AQE_OK return false.

aqeRetryImmediately(code) returns true only for
AQE_DIR_CHANGE_PAUSE_INJECTED. This code means a direction-change pause
was queued but the submitted command was not yet enqueued, so the caller
should retry addQueueEntry() immediately (without waiting) to enqueue it.
All other codes return false.

aqeIsOk(code) returns true only for AQE_OK, i.e. the command was added
successfully.
```cpp
  AqeResultCode addQueueEntry(const struct stepper_command_s* cmd,
                              bool start = true);
```
### check functions for command queue being empty, full or running.
```cpp
  bool isQueueEmpty() const;
  bool isQueueFull() const;
  bool isQueueRunning() const;
```
### functions to get the fill level of the queue

To retrieve the forward planning time in the queue, ticksInQueue()
can be used. It sums up all ticks of the not yet processed commands.
For commands defining pauses, the summed up value is entry.ticks.
For commands with steps, the summed up value is entry.steps*entry.ticks
```cpp
  uint32_t ticksInQueue() const;
```
This function can be used to check, if the commands in the queue
will last for <min_ticks> ticks. This is again without the
currently processed command.
```cpp
  bool hasTicksInQueue(uint32_t min_ticks) const;
```
This function allows to check the number of commands in the queue.
This is including the currently processed command.
```cpp
  uint8_t queueEntries() const;
```
Get the future position of the stepper after all commands in queue are
completed
```cpp
  int32_t getPositionAfterCommandsCompleted() const;
```
Get the future speed of the stepper after all commands in queue are
completed. This is in µs. Returns 0 for stopped motor

This value comes from the ramp generator and is not valid for raw command
queue
==> Will be renamed in future release
```cpp
  uint32_t getPeriodInUsAfterCommandsCompleted() const;
  uint32_t getPeriodInTicksAfterCommandsCompleted() const;
```
Set the future position of the stepper after all commands in queue are
completed. This has immediate effect to getCurrentPosition().
```cpp
  void setPositionAfterCommandsCompleted(int32_t new_pos);
```
This function provides info, in which state the high level stepper control
is operating. The return value is an `or` of RAMP_STATE_... and
RAMP_DIRECTION_... flags. Definitions are above
```cpp
  uint8_t rampState() const { return _rg.rampState(); }
```
returns true, if the ramp generation is active
```cpp
  bool isRampGeneratorActive() const {
    return _rg.isRampGeneratorActive();
  }
```
These functions allow to detach and reAttach a step pin for other use.
Pretty low level, use with care or not at all
```cpp
  void detachFromPin();
  void reAttachToPin();
```
## ESP32 only: Free pulse counter
These four functions are only available on esp32.
The first can attach any of the eight pulse counters to this stepper.
The second then will read the current pulse counter value

The user is responsible to not use a pulse counter, which is occupied by a
stepper and by this render the stepper or even blow up the uC.

Pulse counter 6 and 7 are not used by the stepper library and are judged as
available. If only five steppers are defined, then 5 gets available. If
four steppers are defined, then 4 is usable,too.

These functions are the way to read the pulses that have already left
the step pin. getCurrentPosition() leads that pin while a move is
running, because the driver pipelines steps. readPulseCounter() is
the count of edges already emitted. The same hooks are used by the
hardware tests.

The pulse counter counts up towards high_value.
If the high_value is reached, then the pulse counter is reset to 0.
Similarly, if direction pin is configured and set to count down,
then the pulse counter counts towards low_value. When the low value is hit,
the pulse counter is reset to 0.

If low_value and high_value are set to zero, then the pulse counter is just
counting like any int16_t counter: 0...32767,-32768,-32767,...,0 and
backwards accordingly

Possible application:
Assume the stepper, to which the pulse counter attached to, needs 3200
steps/revolution. If now attachToPulseCounter is called with -3200 and 3200
for the low and high values respectively, then the momentary angle of the
stepper (at exact this moment) can be retrieved just by reading the pulse
counter. If the value is negative, then just add 3200.

In case external direction pin is used and the dir pin is available on one
of the GPIOs, then the additional dir_pin_readback parameter informs
about this pin.

By default the pulse counter increments on the rising edge of the step
pulse (low-to-high). Set invert_step_pulse to true to increment on the
falling edge instead, for inverted step polarity.

Update for idf5/idf6 version:
The pcnt_unit value is not used, because the available units are managed
by the system. The parameter is kept for compatibility.

```cpp
#if defined(SUPPORT_ESP32_PULSE_COUNTER) && (ESP_IDF_VERSION_MAJOR >= 5)
  bool attachToPulseCounter(uint8_t unused_pcnt_unit = 0,
                            int16_t low_value = -16384,
                            int16_t high_value = 16384,
                            uint8_t dir_pin_readback = PIN_UNDEFINED,
                            bool invert_step_pulse = false);
  int16_t readPulseCounter();
  void clearPulseCounter();
  bool pulseCounterAttached() { return _attached_pulse_unit != NULL; }
#endif
#if defined(SUPPORT_ESP32_PULSE_COUNTER) && (ESP_IDF_VERSION_MAJOR == 4)
  bool attachToPulseCounter(uint8_t pcnt_unit, int16_t low_value = -16384,
                            int16_t high_value = 16384,
                            uint8_t dir_pin_readback = PIN_UNDEFINED,
                            bool invert_step_pulse = false);
  int16_t readPulseCounter();
  void clearPulseCounter();
  bool pulseCounterAttached() { return _attached_pulse_cnt_unit >= 0; }
#endif
```
Get the driver type (RMT, MCPWM_PCNT, I2S_DIRECT, I2S_MUX) used by this
stepper. Only available on ESP32 when multiple driver types are supported.
```cpp
  FasDriver driverType() const;
  const char* driverTypeString() const;
#endif
```
Last stop cause, set by the stop API and cleared by takeStopCause().
volatile because stopMove()/forceStop() may be called from an interrupt.

Keep this at the end of the member list. Adding it in the middle shifted
the byte members above and measurably changed AVR FillISR/StepISR timing
(test_sd_04_timing_2560: StepA Total High 355083us -> 451756us). Layout is
semantically irrelevant, so it lives at the tail to keep the hot members'
offsets stable.
```cpp
  volatile uint8_t _stop_cause;
```
