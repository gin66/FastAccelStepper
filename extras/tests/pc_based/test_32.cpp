// test_32: FastAccelStepperEngine::synchronizedStart() pre-check
//
// A running queue rejects the whole call: nothing is started and the caller
// gets AQE_ERROR_QUEUE_ALREADY_RUNNING. Unconnected steppers and empty queues
// are skipped and do not stop the others.

#include <stdio.h>

#include "FastAccelStepper.h"
#include "fas_queue/stepper_queue.h"

static int failures = 0;
static void check(bool cond, const char* msg) {
  if (!cond) {
    printf("FAIL: %s\n", msg);
    failures++;
  }
}

extern void fas_reset_stepper_allocation();

void inject_fill_interrupt(int mark) {}
void noInterrupts() {}
void interrupts() {}

static FastAccelStepperEngine engine;
static FastAccelStepper s0;
static FastAccelStepper s1;

static struct stepper_command_s cmd = {80, 40, true};

static void connect() {
  fas_reset_stepper_allocation();
  fas_queue[0]._initVars();
  fas_queue[1]._initVars();
  s0.init(&engine, 0, 0);
  s0.setDirectionPin(PIN_UNDEFINED, false);
  s0.setSpeedInTicks(80);
  s1.init(&engine, 1, 1);
  s1.setDirectionPin(PIN_UNDEFINED, false);
  s1.setSpeedInTicks(80);
}

// A: a running queue rejects the call before any other queue is started.
static void a_running_rejects_all() {
  connect();
  check(s0.addQueueEntry(&cmd, false) == AQE_OK, "A: s0 prefill accepted");
  check(s1.addQueueEntry(&cmd, true) == AQE_OK, "A: s1 started");
  check(s1.isQueueRunning(), "A: s1 is running");

  FastAccelStepper* list[2] = {&s0, &s1};
  AqeResultCode rc = engine.synchronizedStart(list, 2);
  check(rc == AQE_ERROR_QUEUE_ALREADY_RUNNING,
        "A: running queue rejects with ErrorQueueAlreadyRunning");
  check(!s0.isQueueRunning(), "A: the other queue was not started");
}

// B: an empty queue is skipped, the non-empty one is started.
static void b_empty_is_skipped() {
  connect();
  check(s0.addQueueEntry(&cmd, false) == AQE_OK, "B: s0 prefill accepted");
  check(s1.isQueueEmpty(), "B: s1 is empty");

  FastAccelStepper* list[2] = {&s0, &s1};
  AqeResultCode rc = engine.synchronizedStart(list, 2);
  check(rc == AQE_OK, "B: empty queue does not fail the call");
  check(s0.isQueueRunning(), "B: the non-empty queue was started");
  check(!s1.isQueueRunning(), "B: the empty queue was not started");
}

// C: a nullptr entry is skipped.
static void c_nullptr_is_skipped() {
  connect();
  check(s0.addQueueEntry(&cmd, false) == AQE_OK, "C: s0 prefill accepted");

  FastAccelStepper* list[2] = {&s0, nullptr};
  AqeResultCode rc = engine.synchronizedStart(list, 2);
  check(rc == AQE_OK, "C: nullptr entry does not fail the call");
  check(s0.isQueueRunning(), "C: the connected queue was started");
}

// D: nothing startable is not an error, and nothing starts.
static void d_nothing_to_start() {
  connect();
  FastAccelStepper* list[2] = {&s0, nullptr};
  AqeResultCode rc = engine.synchronizedStart(list, 2);
  check(rc == AQE_OK, "D: all-empty/null call returns OK");
  check(!s0.isQueueRunning(), "D: no queue was started");

  rc = engine.synchronizedStart(list, 0);
  check(rc == AQE_OK, "D: cnt=0 returns OK");
}

// E: the code has its own value and a readable string.
static void e_code_value() {
  check(static_cast<int8_t>(AQE_ERROR_QUEUE_ALREADY_RUNNING) == -6,
        "E: the AQE code is -6");
  check(static_cast<int8_t>(AQE_ERROR_QUEUE_ALREADY_RUNNING) !=
            static_cast<int8_t>(AQE_ERROR_COMMANDS_SUSPENDED),
        "E: distinct from ErrorCommandsSuspended");
}

int main() {
  a_running_rejects_all();
  b_empty_is_skipped();
  c_nullptr_is_skipped();
  d_nothing_to_start();
  e_code_value();
  if (failures != 0) {
    printf("%d failure(s)\n", failures);
    return 1;
  }
  printf("TEST_32 PASSED\n");
  return 0;
}
