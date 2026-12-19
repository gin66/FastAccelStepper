// Any-pin mode (FAS_AVR_ANY_PIN): steps 2500 us apart, which is 40000 timer
// ticks at 16 MHz.  A compare time more than 32767 ticks ahead must not be
// taken for one that has already passed, which would step in bursts.
#include <Arduino.h>

#include "FastAccelStepper.h"
#ifdef SIMULATOR
#include <avr/sleep.h>
#endif

#define stepPin A0  // PF0, not a timer output
#define dirPin 21
#define enablePin 19

FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper *stepper;

void setup() {
  engine.init();
  stepper = engine.stepperConnectToPin(stepPin);
  stepper->setDirectionPin(dirPin);
  stepper->setEnablePin(enablePin, true);
  stepper->setAutoEnable(true);
  stepper->setSpeedInHz(400);
  stepper->setAcceleration(1000000);  // 400 steps/s within the first step
  stepper->runForward();
  delay(500);
  stepper->forceStop();
#ifdef SIMULATOR
  delay(100);
  noInterrupts();
  sleep_cpu();
#endif
}

void loop() {}
