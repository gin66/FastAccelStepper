// Any-pin mode for the ATmega2560 (FAS_AVR_ANY_PIN).
//
// The fixed-pin mode lets the timer's compare unit drive the OC pin, which
// ties every stepper to one of three pins of FAS_TIMER_MODULE.  In any-pin
// mode the compare channels of FAS_TIMER_MODULE (and, if defined, of
// FAS_TIMER_MODULE2) only raise an interrupt, and the interrupt makes the
// step pulse on any digital pin.  The queue and ramp logic are unchanged:
// the interrupts below are the fixed-pin interrupts with "output one" and
// "output zero" replaced by _stepArmed.
//
// Build flags:
//   -DFAS_AVR_ANY_PIN                 any-pin mode, queues on FAS_TIMER_MODULE
//   -DFAS_TIMER_MODULE=4              first timer (1, 3, 4 or 5)
//   -DFAS_TIMER_MODULE2=5             optional second timer: six queues
//   -DFAS_ANY_PIN_QUEUES=5            with FAS_TIMER_MODULE2: use only 4 or 5
//                                     queues; the second timer's channel C
//                                     (and B for 4) stay free: their
//                                     interrupts, compare registers and
//                                     enable bits are the application's
//
// The queues are handed out in the order the steppers are connected: queue
// 0..2 are channels A..C of FAS_TIMER_MODULE, queue 3..5 those of
// FAS_TIMER_MODULE2.  The AVR serves pending interrupts in vector order, so
// the first stepper connected has the highest priority.
//
// Timing: the step pulse starts when the interrupt starts, so a step is
// late by the time the CPU needs to enter the interrupt (other interrupts,
// code with interrupts off).  The pulse is high for the interrupt's first
// instructions: 2.0 to 2.4 us at 16 MHz, measured with a logic analyser on
// an ATmega2560 (A4988 needs 1 us, DRV8825 1.9 us, TMC2208 0.1 us).  If a
// compare event was missed entirely, the interrupt moves the next compare
// a little into the future instead of waiting a full timer period.
#if defined(ARDUINO_ARCH_AVR) && defined(FAS_AVR_ANY_PIN)
#include <stddef.h>

#include "fas_queue/stepper_queue.h"
#include "pd_avr/avr_timer.h"

// The next compare must be at least this many ticks ahead when written.
#define ANY_PIN_MIN_LEAD 32

// The next compare event is `ticks` after this one.  A compare time that
// has already passed would only match after a full timer period (4 ms), so
// it is moved to just ahead of the counter: the step comes late instead.
// "Passed" is decided from the time since this compare (unsigned, small:
// the interrupt runs soon after its compare), never from the signed
// distance to the next one: commands can be up to 65535 ticks long, and
// anything over 32767 would read as passed (a burst of steps at the slow
// ends of every ramp).
#define ANY_PIN_NEXT_COMPARE(T, CHANNEL, TICKS)              \
  {                                                          \
    const uint16_t now = TCNT##T;                            \
    const uint16_t elapsed = now - OCR##T##CHANNEL;          \
    if ((uint16_t)(elapsed + ANY_PIN_MIN_LEAD) >= (TICKS)) { \
      OCR##T##CHANNEL = now + ANY_PIN_MIN_LEAD;              \
    } else {                                                 \
      OCR##T##CHANNEL += (TICKS);                            \
    }                                                        \
  }

// The queue fill's interrupt mask register (the overflow of
// FAS_TIMER_MODULE, AVR_CYCLIC_ISR in avr_queue.cpp).  TOIEn is bit 0 on
// every timer, so _BV(TOIE1) is the bit for any of them.
#define ANY_PIN_TIMSK_(T) TIMSK##T
#define ANY_PIN_TIMSK(T) ANY_PIN_TIMSK_(T)
#define ANY_PIN_FILL_TIMSK ANY_PIN_TIMSK(FAS_TIMER_MODULE)

// The queue update after a compare event, for every case the assembly path
// in ANY_PIN_ISR does not handle itself; the step pulse, if any, has already
// been made.  It is inlined with a constant queue, so every queue field is
// a fixed address.  It mirrors the fixed-pin interrupt in avr_queue.cpp, and
// returns the ticks to the next compare event, or 0 when the queue has stopped.
static inline __attribute__((always_inline)) uint16_t any_pin_isr_body(
    StepperQueue& q, volatile uint8_t& timsk, uint8_t compare_mask) {
  uint8_t rp = q.read_idx;
  const uint8_t wp = q.next_write_idx;
  if (rp == wp) {
    // queue is empty: stop.  The other compare interrupts of this timer can
    // come in here (see ANY_PIN_ISR) and change the same mask register.
    fasDisableInterrupts();
    timsk &= ~compare_mask;
    fasEnableInterrupts();
    q._stepArmed = false;
    q._isRunning = false;
    q._noMoreCommands = false;
    return 0;
  }
  struct queue_entry* e = &q.entry[rp & QUEUE_LEN_MASK];
  const uint8_t steps = e->steps;
  uint16_t ticks = e->ticks;
  if (steps > 1) {
    // perform another step with this queue entry
    e->steps = steps - 1;
    q._stepArmed = true;
    return ticks;
  }
  // either pause command or no more steps
  if (q._noMoreCommands) {
    // new command received after running out of commands
    q._noMoreCommands = false;
    if (steps != 0) {
      // New command needs steps, so do it immediately
      ticks = 10;
    }
  } else {
    rp++;
    q.read_idx = rp;
    if (rp == wp) {
      // queue is empty, wait this command to complete, then stop
      q._noMoreCommands = true;
      q._stepArmed = false;
      return ticks;
    }
    e = &q.entry[rp & QUEUE_LEN_MASK];
  }
  if (e->toggle_dir) {
    *q._dirTogglePinPort = q._dirTogglePinMask;
  }
  q._stepArmed = e->steps != 0;
  return ticks;
}

// The simavr ISR time markers (avr_timer.h) as instructions that leave
// SREG and every register alone. With more than one stepper a nested step
// interrupt's cbi ends the outer one's marker early, so the StepISR times
// are only exact in single-stepper tests.
#if defined(SIMAVR_TIME_MEASUREMENT)
#define ANY_PIN_ENTER_ASM "sbi %[portb], 3\n\t"
#define ANY_PIN_EXIT_ASM "cbi %[portb], 3\n\t"
#else
#define ANY_PIN_ENTER_ASM
#define ANY_PIN_EXIT_ASM
#endif

// The interrupt. The common case (a step of an entry that has more steps
// left) is a short assembly path that saves six registers; it is the C body
// above for that case, instruction for instruction:
//   pulse up, entry = queue entry at read_idx, entry->steps--, pulse down,
//   and ANY_PIN_NEXT_COMPARE.
// Every other case lowers the pulse if it raised it and calls the C body
// (with the pulse already made), saving the registers a call needs.  The
// C body runs with interrupts enabled, so the other step interrupts and
// the application's interrupts are not held up by it; only the queue fill
// (the timer's overflow interrupt) is masked meanwhile, as it works on the
// same queues.  The compare update after it runs with interrupts off.
// Queue entry layout used here: steps at offset 0, ticks at offset 2.
// The interrupt is naked; its extended asm takes only constant operands
// (addresses and numbers), so the compiler needs no registers or frame for
// it, and the asm saves every register it uses.
#define ANY_PIN_ISR(T, CHANNEL, Q)                                            \
  extern "C" void fas_any_pin_slow_##T##CHANNEL(void)                         \
      __attribute__((used, noinline));                                        \
  /* Called with interrupts enabled; returns with them disabled. */           \
  void fas_any_pin_slow_##T##CHANNEL(void) {                                  \
    const uint16_t ticks =                                                    \
        any_pin_isr_body(fas_queue[Q], TIMSK##T, _BV(OCIE##T##CHANNEL));      \
    /* the 16-bit compare update uses the timer's shared TEMP byte */         \
    cli();                                                                    \
    if (ticks) {                                                              \
      ANY_PIN_NEXT_COMPARE(T, CHANNEL, ticks);                                \
    }                                                                         \
  }                                                                           \
  ISR(TIMER##T##_COMP##CHANNEL##_vect, ISR_NAKED) {                           \
    asm volatile(                                                           \
        ANY_PIN_ENTER_ASM                                                   \
        "push r24\n\t"                                                      \
        "in r24, __SREG__\n\t"                                              \
        "push r24\n\t"                                                      \
        "push r25\n\t"                                                      \
        "push r26\n\t"                                                      \
        "push r30\n\t"                                                      \
        "push r31\n\t"                                                      \
        "lds r26, %[armed]\n\t"                                             \
        "tst r26\n\t"                                                       \
        "brne 6f\n\t"                                                      \
        "rjmp 5f\n"                                                         \
        "6:\n\t"                                                       \
        "lds r30, %[tog]\n\t"                                               \
        "lds r31, %[tog]+1\n\t"                                             \
        "lds r24, %[mask]\n\t"                                              \
        "st Z, r24\n\t" /* step pulse up */                                 \
        "lds r24, %[rp]\n\t"                                                \
        "lds r25, %[wp]\n\t"                                                \
        "cp r24, r25\n\t"                                                   \
        "brne 7f\n\t"                                                      \
        "rjmp 4f\n"                                                         \
        "7:\n\t"                                                       \
        "andi r24, %[lenmask]\n\t"                                          \
        "mov r25, r24\n\t"                                                  \
        "lsl r25\n\t"                                                       \
        "add r24, r25\n\t" /* 3 * idx */                                    \
        "lsl r24\n\t"      /* 6 * idx */                                    \
        "ldi r30, lo8(%[entry])\n\t"                                        \
        "ldi r31, hi8(%[entry])\n\t"                                        \
        "add r30, r24\n\t"                                                  \
        "brcc 1f\n\t"                                                       \
        "inc r31\n"                                                         \
        "1:\n\t"                                                            \
        "ld r26, Z\n\t" /* steps */                                         \
        "cpi r26, 2\n\t"                                                    \
        "brsh 8f\n\t"                                                      \
        "rjmp 4f\n"                                                         \
        "8:\n\t"                                                       \
        "dec r26\n\t"                                                       \
        "st Z, r26\n\t"                                                     \
        "ldd r24, Z+2\n\t" /* ticks */                                      \
        "ldd r25, Z+3\n\t"                                                  \
        "lds r30, %[tog]\n\t"                                               \
        "lds r31, %[tog]+1\n\t"                                             \
        "lds r26, %[mask]\n\t"                                              \
        "st Z, r26\n\t" /* step pulse down */                               \
        /* elapsed + lead = TCNT - OCR + lead, unsigned */                 \
        "lds r26, %[tcnt]\n\t"                                              \
        "lds r30, %[tcnt]+1\n\t"                                            \
        "lds r31, %[ocr]\n\t"                                               \
        "sub r26, r31\n\t"                                                  \
        "lds r31, %[ocr]+1\n\t"                                             \
        "sbc r30, r31\n\t"                                                  \
        "subi r26, lo8(-(%[lead]))\n\t"                                     \
        "sbci r30, hi8(-(%[lead]))\n\t"                                     \
        "cp r26, r24\n\t"                                                   \
        "cpc r30, r25\n\t"                                                  \
        "brlo 2f\n\t"                                                       \
        /* the next compare time has passed: just ahead of the counter, */ \
        /* OCR + elapsed + lead */                                         \
        "lds r31, %[ocr]\n\t"                                               \
        "add r26, r31\n\t"                                                  \
        "lds r31, %[ocr]+1\n\t"                                             \
        "adc r30, r31\n\t"                                                  \
        "sts %[ocr]+1, r30\n\t"                                             \
        "sts %[ocr], r26\n\t"                                               \
        "rjmp 3f\n"                                                          \
        "2:\n\t" /* OCR += ticks */                                         \
        "lds r26, %[ocr]\n\t"                                               \
        "lds r30, %[ocr]+1\n\t"                                             \
        "add r24, r26\n\t"                                                  \
        "adc r25, r30\n\t"                                                  \
        "sts %[ocr]+1, r25\n\t"                                             \
        "sts %[ocr], r24\n"                                                 \
        "3:\n\t"                                                            \
        "pop r31\n\t"                                                       \
        "pop r30\n\t"                                                       \
        "pop r26\n\t"                                                       \
        "pop r25\n\t"                                                       \
        "pop r24\n\t"                                                       \
        "out __SREG__, r24\n\t"                                             \
        "pop r24\n\t"                                                       \
        ANY_PIN_EXIT_ASM                                                    \
        "reti\n"                                                            \
        "4:\n\t" /* other cases with the pulse up: lower it first */        \
        "lds r30, %[tog]\n\t"                                               \
        "lds r31, %[tog]+1\n\t"                                             \
        "lds r24, %[mask]\n\t"                                              \
        "st Z, r24\n"                                                       \
        "5:\n\t" /* the C body, with the registers a call may change */     \
        "push r0\n\t"                                                       \
        "push r1\n\t"                                                       \
        "clr r1\n\t"                                                        \
        "push r18\n\t"                                                      \
        "push r19\n\t"                                                      \
        "push r20\n\t"                                                      \
        "push r21\n\t"                                                      \
        "push r22\n\t"                                                      \
        "push r23\n\t"                                                      \
        "push r27\n\t"                                                      \
        "in r24, %[rampz]\n\t"                                              \
        "push r24\n\t"                                                      \
        /* The step is made: other interrupts may come in while the C  */ \
        /* body runs, except the queue fill, which shares the queues.    */ \
        "lds r24, %[fillmsk]\n\t"                                           \
        "mov r25, r24\n\t"                                                  \
        "andi r24, %[toie]\n\t"                                             \
        "push r24\n\t"                                                      \
        "andi r25, ~(%[toie])\n\t"                                          \
        "sts %[fillmsk], r25\n\t"                                           \
        "sei\n\t"                                                           \
        "call fas_any_pin_slow_" #T #CHANNEL "\n\t" /* returns irqs off */  \
        "pop r24\n\t"                                                       \
        "lds r25, %[fillmsk]\n\t"                                           \
        "or r25, r24\n\t"                                                   \
        "sts %[fillmsk], r25\n\t"                                           \
        "pop r24\n\t"                                                       \
        "out %[rampz], r24\n\t"                                             \
        "pop r27\n\t"                                                       \
        "pop r23\n\t"                                                       \
        "pop r22\n\t"                                                       \
        "pop r21\n\t"                                                       \
        "pop r20\n\t"                                                       \
        "pop r19\n\t"                                                       \
        "pop r18\n\t"                                                       \
        "pop r1\n\t"                                                        \
        "pop r0\n\t"                                                        \
        "rjmp 3b\n\t" ::[armed] "i"(&fas_queue[Q]._stepArmed),              \
        [tog] "i"(&fas_queue[Q]._stepPinToggle),                            \
        [mask] "i"(&fas_queue[Q]._stepPinMask),                             \
        [rp] "i"(&fas_queue[Q].read_idx),                                   \
        [wp] "i"(&fas_queue[Q].next_write_idx),                             \
        [entry] "i"(&fas_queue[Q].entry[0]),                                \
        [lenmask] "M"(QUEUE_LEN_MASK),                                      \
        [ocr] "n"(_SFR_MEM_ADDR(OCR##T##CHANNEL)),                          \
        [tcnt] "n"(_SFR_MEM_ADDR(TCNT##T)),                                 \
        [lead] "M"(ANY_PIN_MIN_LEAD),                                       \
        [rampz] "I"(_SFR_IO_ADDR(RAMPZ)),                                   \
        [portb] "I"(_SFR_IO_ADDR(PORTB)),                                   \
        [fillmsk] "n"(_SFR_MEM_ADDR(ANY_PIN_FILL_TIMSK)),                   \
        [toie] "M"(_BV(TOIE1))); \
  }

// The entry layout the assembly path relies on.
static_assert(sizeof(struct queue_entry) == 6, "queue_entry size");
static_assert(offsetof(struct queue_entry, steps) == 0, "queue_entry steps");
static_assert(offsetof(struct queue_entry, ticks) == 2, "queue_entry ticks");
static_assert(QUEUE_LEN <= 16, "index math");
static_assert(TOIE1 == 0 && TOIE3 == 0 && TOIE4 == 0 && TOIE5 == 0,
              "the queue fill's enable bit");

#define ANY_PIN_ISR_GEN(T, CHANNEL, Q) ANY_PIN_ISR(T, CHANNEL, Q)
ANY_PIN_ISR_GEN(FAS_TIMER_MODULE, A, 0)
ANY_PIN_ISR_GEN(FAS_TIMER_MODULE, B, 1)
ANY_PIN_ISR_GEN(FAS_TIMER_MODULE, C, 2)
#if defined(FAS_TIMER_MODULE2)
#if FAS_TIMER_MODULE2 == FAS_TIMER_MODULE
#error "FAS_TIMER_MODULE2 must differ from FAS_TIMER_MODULE"
#endif
#if FAS_TIMER_MODULE2 != 1 && FAS_TIMER_MODULE2 != 3 && \
    FAS_TIMER_MODULE2 != 4 && FAS_TIMER_MODULE2 != 5
#error "FAS_TIMER_MODULE2 must be one of the 16-bit timers 1, 3, 4 or 5"
#endif
ANY_PIN_ISR_GEN(FAS_TIMER_MODULE2, A, 3)
#if NUM_QUEUES > 4
ANY_PIN_ISR_GEN(FAS_TIMER_MODULE2, B, 4)
#endif
#if NUM_QUEUES > 5
ANY_PIN_ISR_GEN(FAS_TIMER_MODULE2, C, 5)
#endif
#endif

#define ANY_PIN_REGS(q, T, X)            \
  {                                      \
    (q)->_ocr = &OCR##T##X;              \
    (q)->_tcnt = &TCNT##T;               \
    (q)->_timsk = &TIMSK##T;             \
    (q)->_tifr = &TIFR##T;               \
    (q)->_compareMask = _BV(OCIE##T##X); \
  }
#define ANY_PIN_REGS_GEN(q, T, X) ANY_PIN_REGS(q, T, X)

// Set-up of the channels the queues own (bits: 1 = A, 2 = B, 4 = C): no
// compare interrupt yet, and the compare units do not drive their pins.
// Channels not owned are left as the application set them.
#define ANY_PIN_OWNED(OWNED, BIT, MASK) (((OWNED) & (BIT)) ? (MASK) : 0)
#define ANY_PIN_TIMER_SETUP(T, OWNED)                                  \
  {                                                                    \
    TIMSK##T &= ~(ANY_PIN_OWNED(OWNED, 1, _BV(OCIE##T##A)) |           \
                  ANY_PIN_OWNED(OWNED, 2, _BV(OCIE##T##B)) |           \
                  ANY_PIN_OWNED(OWNED, 4, _BV(OCIE##T##C)));           \
    TCCR##T##A &=                                                      \
        ~(ANY_PIN_OWNED(OWNED, 1, _BV(COM##T##A1) | _BV(COM##T##A0)) | \
          ANY_PIN_OWNED(OWNED, 2, _BV(COM##T##B1) | _BV(COM##T##B0)) | \
          ANY_PIN_OWNED(OWNED, 4, _BV(COM##T##C1) | _BV(COM##T##C0))); \
    ConfigureTimer(T);                                                 \
  }
#define ANY_PIN_TIMER_SETUP_GEN(T, OWNED) ANY_PIN_TIMER_SETUP(T, OWNED)

#define EnableOverflowInterruptGen(T) EnableOverflowInterrupt(T)

static bool any_pin_timers_ready = false;

// The timer set-up is the same as in the fixed-pin mode: normal mode,
// prescaler 1.  The registers are shared with steppers already running and
// with channels the application owns, so they change with interrupts off.
static void any_pin_setup_timers() {
  if (any_pin_timers_ready) {
    return;
  }
  any_pin_timers_ready = true;
  prepareISRtimeMeasurement();
  fasDisableInterrupts();
  ANY_PIN_TIMER_SETUP_GEN(FAS_TIMER_MODULE, 7)
#if defined(FAS_TIMER_MODULE2)
  ANY_PIN_TIMER_SETUP_GEN(FAS_TIMER_MODULE2, (1 << (NUM_QUEUES - 3)) - 1)
#endif
  // the cyclic task (avr_queue.cpp) runs on the first timer's overflow
  EnableOverflowInterruptGen(FAS_TIMER_MODULE);
  fasEnableInterrupts();
}

void StepperQueue::init(uint8_t queue_num, uint8_t step_pin) {
  any_pin_setup_timers();
  digitalWrite(step_pin, LOW);
  pinMode(step_pin, OUTPUT);
  _stepPinToggle = portInputRegister(digitalPinToPort(step_pin));
  _stepPinMask = digitalPinToBitMask(step_pin);
  _stepArmed = false;
  switch (queue_num) {
    case 0:
      ANY_PIN_REGS_GEN(this, FAS_TIMER_MODULE, A)
      break;
    case 1:
      ANY_PIN_REGS_GEN(this, FAS_TIMER_MODULE, B)
      break;
    case 2:
      ANY_PIN_REGS_GEN(this, FAS_TIMER_MODULE, C)
      break;
#if defined(FAS_TIMER_MODULE2)
    case 3:
      ANY_PIN_REGS_GEN(this, FAS_TIMER_MODULE2, A)
      break;
#if NUM_QUEUES > 4
    case 4:
      ANY_PIN_REGS_GEN(this, FAS_TIMER_MODULE2, B)
      break;
#endif
#if NUM_QUEUES > 5
    case 5:
      ANY_PIN_REGS_GEN(this, FAS_TIMER_MODULE2, C)
      break;
#endif
#endif
  }
  fasDisableInterrupts();
  *_timsk &= ~_compareMask;
  fasEnableInterrupts();
}

void StepperQueue::startQueue() {
  uint8_t rp = read_idx;
  const struct queue_entry* e = &entry[rp & QUEUE_LEN_MASK];
  _isRunning = true;
  if (e->toggle_dir) {
    *_dirTogglePinPort = _dirTogglePinMask;
  }
  fasDisableInterrupts();
  _stepArmed = e->steps != 0;
  *_tifr = _compareMask;  // clear a stale compare flag
  *_ocr = *_tcnt + ANY_PIN_MIN_LEAD;
  *_timsk |= _compareMask;
  fasEnableInterrupts();
}

void StepperQueue::forceStop() {
  fasDisableInterrupts();
  *_timsk &= ~_compareMask;
  _stepArmed = false;
  fasEnableInterrupts();
  _isRunning = false;

  // empty the queue
  read_idx = next_write_idx;
}

static uint8_t stepper_allocated_mask = 0;

StepperQueue* StepperQueue::tryAllocateQueue(FastAccelStepperEngine* engine,
                                             uint8_t step_pin) {
  (void)engine;
  if (step_pin >= NUM_DIGITAL_PINS || digitalPinToPort(step_pin) == NOT_A_PIN) {
    return nullptr;
  }
  for (uint8_t idx = 0; idx < NUM_QUEUES; idx++) {
    if (stepper_allocated_mask & (1 << idx)) {
      if (fas_queue[idx]._stepPinToggle ==
              portInputRegister(digitalPinToPort(step_pin)) &&
          fas_queue[idx]._stepPinMask == digitalPinToBitMask(step_pin)) {
        return nullptr;  // pin already in use
      }
      continue;
    }
    fas_queue[idx]._initVars();
    fas_queue[idx].init(idx, step_pin);
    stepper_allocated_mask |= (1 << idx);
    return &fas_queue[idx];
  }
  return nullptr;
}

// All queues are armed with the same delay from their own timer's counter,
// read one after another.  The step pulses come from interrupts that run
// one after another too, so the first steps fall within a few microseconds,
// not at the same instant as in the fixed-pin mode.
#define AVR_SYNC_ARM_DELAY 400
AqeResultCode FastAccelStepperEngine::_syncStart(
    FastAccelStepper** const nonNullSteppers, uint8_t cnt) {
  AqeResultCode rc = AqeResultCode::OK;

  if (cnt == 1) {
    rc = nonNullSteppers[0]->addQueueEntry(NULL, true);
    return rc;
  }

  fasDisableInterrupts();
  for (uint8_t i = 0; i < cnt; i++) {
    StepperQueue* q = nonNullSteppers[i]->_queue();
    const struct queue_entry* e = &q->entry[q->read_idx & QUEUE_LEN_MASK];
    q->_isRunning = true;
    if (e->toggle_dir) {
      *q->_dirTogglePinPort = q->_dirTogglePinMask;
    }
    q->_stepArmed = e->steps != 0;
    *q->_ocr = *q->_tcnt + AVR_SYNC_ARM_DELAY;
  }
  for (uint8_t i = 0; i < cnt; i++) {
    StepperQueue* q = nonNullSteppers[i]->_queue();
    *q->_tifr = q->_compareMask;
    *q->_timsk |= q->_compareMask;
  }
  fasEnableInterrupts();
  return rc;
}
#endif
