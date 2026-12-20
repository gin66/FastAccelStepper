// Any-pin mode (FAS_AVR_ANY_PIN): steppers are stopped in the middle of a
// move and sent back, while the others keep stepping, so that the step
// interrupts' queue updates nest and the queue fill is held off and given
// back many times.  Every stepper must end at position 0 on its pin.
#include <Arduino.h>

#include "FastAccelStepper.h"
#ifdef SIMULATOR
#include <avr/sleep.h>
#endif

FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper *s[3];
const uint8_t step_pin[3] = {A0, A6, 26};  // not timer outputs
const uint8_t dir_pin[3] = {21, 20, 42};
const uint8_t enable_pin[3] = {19, 18, 43};

static bool all_stopped() {
  for (uint8_t i = 0; i < 3; i++) {
    if (s[i]->isRunning()) {
      return false;
    }
  }
  return true;
}

void setup() {
  engine.init();
  for (uint8_t i = 0; i < 3; i++) {
    s[i] = engine.stepperConnectToPin(step_pin[i]);
    s[i]->setDirectionPin(dir_pin[i]);
    s[i]->setEnablePin(enable_pin[i], true);
    s[i]->setAutoEnable(true);
    s[i]->setSpeedInHz(20000);
    s[i]->setAcceleration(200000);
  }
  const uint32_t deadline = millis() + 8000;
  for (uint8_t round = 0; round < 6; round++) {
    // all three run; then one of them is stopped dead and sent back
    for (uint8_t i = 0; i < 3; i++) {
      s[i]->moveTo(4000);
    }
    delay(40 + 7 * round);
    FastAccelStepper *v = s[round % 3];
    v->forceStop();
    while (v->isRunning()) {
    }
    v->moveTo(0);
    while (!all_stopped() && (int32_t)(millis() - deadline) < 0) {
    }
    for (uint8_t i = 0; i < 3; i++) {
      s[i]->moveTo(0);
    }
    while (!all_stopped() && (int32_t)(millis() - deadline) < 0) {
    }
  }
  // slow: the queue fill is short and the step interrupts mostly come in
  // from the main code, so they must hand the fill back every time
  for (uint8_t i = 0; i < 3; i++) {
    s[i]->setSpeedInHz(500 + 300 * i);
    s[i]->setAcceleration(5000);
    s[i]->moveTo(300);
  }
  while (!all_stopped() && (int32_t)(millis() - deadline) < 0) {
  }
  for (uint8_t i = 0; i < 3; i++) {
    s[i]->moveTo(0);
  }
  while (!all_stopped() && (int32_t)(millis() - deadline) < 0) {
  }
#ifdef SIMULATOR
  delay(100);
  noInterrupts();
  sleep_cpu();
#endif
}

void loop() {}
