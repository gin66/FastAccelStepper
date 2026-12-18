#ifndef PD_AVR_QUEUE_H
#define PD_AVR_QUEUE_H

#include "FastAccelStepper.h"
#include "fas_queue/base.h"

//==========================================================================
//
// AVR derivate ATmega 168/328/P
//
//==========================================================================
#if (defined(__AVR_ATmega168__) || defined(__AVR_ATmega168P__) || \
     defined(__AVR_ATmega328__) || defined(__AVR_ATmega328P__))
#define fas_queue_A fas_queue[0]
#define fas_queue_B fas_queue[1]
enum class channels : uint8_t { channelA, channelB };
//==========================================================================
//
// AVR derivate ATmega 2560
//
//==========================================================================
#elif defined(__AVR_ATmega2560__)
#define fas_queue_A fas_queue[0]
#define fas_queue_B fas_queue[1]
#define fas_queue_C fas_queue[2]
enum class channels : uint8_t { channelA, channelB, channelC };
//==========================================================================
//
// AVR derivate ATmega 32U4
//
//==========================================================================
#elif defined(__AVR_ATmega32U4__)
#define fas_queue_A fas_queue[0]
#define fas_queue_B fas_queue[1]
#define fas_queue_C fas_queue[2]
enum class channels : uint8_t { channelA, channelB, channelC };
#endif

class StepperQueue : public StepperQueueBase {
 public:
#include "../fas_queue/protocol.h"

  volatile bool _noMoreCommands;
  volatile bool _isRunning;
  inline bool isRunning() const { return _isRunning; }
  inline bool isReadyForCommands() const { return true; }
  channels channel;

  volatile uint8_t* _dirPinPort;
  uint8_t _dirPinMask;
  volatile uint8_t* _dirTogglePinPort;
  uint8_t _dirTogglePinMask;

#if defined(FAS_AVR_ANY_PIN)
  // Any-pin mode: the compare interrupt makes the step pulse on a GPIO.
  // _stepArmed says whether the next compare event is a step (the
  // equivalent of the fixed-pin mode's "output one" compare setting).
  volatile bool _stepArmed;
  volatile uint8_t* _stepPinToggle;  // PINx: writing the mask toggles
  uint8_t _stepPinMask;
  volatile uint16_t* _ocr;   // this queue's output compare register
  volatile uint16_t* _tcnt;  // and its timer's counter
  volatile uint8_t* _timsk;  // interrupt mask register of that timer
  volatile uint8_t* _tifr;   // interrupt flag register of that timer
  uint8_t _compareMask;      // OCIEnX, which is also OCFnX
#endif

  inline void _pd_initVars() {
    _dirPinPort = NULL;
    _dirTogglePinPort = NULL;
#if defined(FAS_AVR_ANY_PIN)
    _stepArmed = false;
    _stepPinToggle = NULL;
#endif
  }

  void setDirPin(uint8_t dir_pin, bool _dirHighCountsUp) {
    dirPin = dir_pin;
    dirHighCountsUp = _dirHighCountsUp;
    if ((dir_pin != PIN_UNDEFINED) && ((dir_pin & PIN_EXTERNAL_FLAG) == 0)) {
      _dirPinPort = portOutputRegister(digitalPinToPort(dir_pin));
      _dirPinMask = digitalPinToBitMask(dir_pin);
      _dirTogglePinPort = portInputRegister(digitalPinToPort(dir_pin));
      _dirTogglePinMask = digitalPinToBitMask(dir_pin);
    }
  }

  void adjustSpeedToStepperCount(uint8_t steppers);

 private:
  static int8_t queueNumForStepPin(uint8_t step_pin);
};

#if defined(FAS_AVR_ANY_PIN)
// In any-pin mode the compare interrupts toggle direction pins (the
// toggle_dir of a queue entry) through PINx; a port read-modify-write here
// would undo a toggle that lands in between, so it is done with interrupts
// off.  (Step pulses cannot be lost this way: each one goes up and down
// within one interrupt.)
#define SET_DIRECTION_PIN_STATE(q, high)        \
  do {                                          \
    fasDisableInterrupts();                     \
    if (high) {                                 \
      *((q)->_dirPinPort) |= (q)->_dirPinMask;  \
    } else {                                    \
      *((q)->_dirPinPort) &= ~(q)->_dirPinMask; \
    }                                           \
    fasEnableInterrupts();                      \
  } while (0)
#else
#define SET_DIRECTION_PIN_STATE(q, high)        \
  do {                                          \
    if (high) {                                 \
      *((q)->_dirPinPort) |= (q)->_dirPinMask;  \
    } else {                                    \
      *((q)->_dirPinPort) &= ~(q)->_dirPinMask; \
    }                                           \
  } while (0)
#endif

#define SET_ENABLE_PIN_STATE(q, pin, high) \
  digitalWrite((pin), (high) ? HIGH : LOW)

inline AqeResultCode StepperQueue::addDirChangePauseToQueue(
    const struct stepper_command_s* cmd, bool start,
    uint16_t dir_change_delay_ticks) {
  if (dir_change_delay_ticks == 0) {
    return AQE_OK;
  }
  if ((cmd->steps == 0) && (cmd->ticks >= dir_change_delay_ticks)) {
    return AQE_OK;
  }
  uint16_t pause_ticks = dir_change_delay_ticks;
  if (cmd->steps == 0) {
    pause_ticks = dir_change_delay_ticks - cmd->ticks;
  }
  struct stepper_command_s pause_cmd = {
      .ticks = (uint16_t)fas_max(pause_ticks, MIN_CMD_TICKS),
      .steps = 0,
      .count_up = cmd->count_up};
  AqeResultCode res = addQueueEntry(&pause_cmd, start);
  if (res != AQE_OK) {
    return res;
  }
  _injected_pause_ticks = pause_cmd.ticks;
  return AQE_DIR_CHANGE_PAUSE_INJECTED;
}

#endif  // PD_AVR_QUEUE_H
