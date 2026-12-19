// Any-pin mode (FAS_AVR_ANY_PIN): one stepper on a plain port pin at
// 50 kHz, the speed limit for a single stepper.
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
  stepper->setSpeedInHz(50000);
  stepper->setAcceleration(1000000);  // 50 kHz after 1250 steps
  stepper->move(20000);
  while (stepper->isRunning()) {
    // wait for the move to complete
  }
#ifdef SIMULATOR
  delay(100);
  noInterrupts();
  sleep_cpu();
#endif
}

void loop() {}
