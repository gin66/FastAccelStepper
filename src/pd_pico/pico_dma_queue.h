#ifndef PD_PICO_PICO_DMA_QUEUE_H
#define PD_PICO_PICO_DMA_QUEUE_H

#include "FastAccelStepper.h"
#include "fas_queue/base.h"
#include "pd_pico/pico_dma_constants.h"

class StepperQueue : public StepperQueueBase {
 public:
#include "../fas_queue/protocol.h"

  bool _isActive;
  uint8_t _step_pin;
  uint8_t _index;
  bool dir_gpio_valid;
  bool dir_gpio_high;

  inline void _pd_initVars() {
    _step_pin = PIN_UNDEFINED;
    _isActive = false;
    _index = 0;
    max_speed_in_ticks = 80;
    dir_gpio_valid = false;
    dir_gpio_high = false;
  }

  bool isRunning() const;
  bool isReadyForCommands() const;
  void attachDirPinToStatemachine();
  void setDirPinState(bool high);
  void setDirPin(uint8_t dir_pin, bool _dirHighCountsUp) {
    dirPin = dir_pin;
    dirHighCountsUp = _dirHighCountsUp;
    attachDirPinToStatemachine();
  }
  static bool isValidStepPin(uint8_t step_pin);
};

#define SET_DIRECTION_PIN_STATE(q, high) (q)->setDirPinState(high)

#define SET_ENABLE_PIN_STATE(q, pin, high) \
  digitalWrite((pin), (high) ? HIGH : LOW)

#endif  // PD_PICO_PICO_DMA_QUEUE_H
