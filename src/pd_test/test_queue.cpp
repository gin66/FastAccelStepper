// src/pd_test/test_queue.cpp - Test platform synchronized start
//
// Mirrors the platform-specific _syncStart pattern: disable interrupts,
// call addQueueEntry(NULL, true) for each stepper, re-enable interrupts,
// return the first non-OK result.  Interrupt macros are no-ops on PC
// but the structure matches real platforms for API consistency.

#include "FastAccelStepper.h"

#if defined(TEST)

AqeResultCode FastAccelStepperEngine::_syncStart(
    FastAccelStepper** const nonNullSteppers, uint8_t cnt) {
  AqeResultCode rc = AqeResultCode::OK;
  fasDisableInterrupts();
  for (uint8_t i = 0; i < cnt; i++) {
    AqeResultCode e = nonNullSteppers[i]->addQueueEntry(NULL, true);
    if (rc == AqeResultCode::OK && e != AqeResultCode::OK) {
      rc = e;
    }
  }
  fasEnableInterrupts();
  return rc;
}

#endif  // TEST
