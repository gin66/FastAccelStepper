#include <stdint.h>

#include "fas_queue/stepper_queue.h"

AqeResultCode StepperQueue::addQueueEntry(const struct stepper_command_s* cmd,
                                          bool start) {
  // The admission latch gates the whole function, before every side effect.
  //
  // It used to sit at the pointer advance, which made it three separate bugs:
  // a refused command still drove the DIR pin and updated queue_end.dir, still
  // counted towards the pause statistics, and -- via the cmd == NULL path --
  // still let a suspended queue be started. It also returned AQE_OK, so the
  // caller advanced its own position model by steps that were never queued.
  //
  // Checked first, before isReadyForCommands(), so the reason reported is the
  // one that needs acting on: a suspended queue stays suspended until
  // resumeCommands(), whereas DEVICE_NOT_READY is a retry.
  if (ignore_commands) {
    return AQE_ERROR_COMMANDS_SUSPENDED;
  }
  // Just to check if, if the struct has the correct size
  // if (sizeof(entry) != 6 * QUEUE_LEN) {
  //  return -1;
  //}
  if (!isReadyForCommands()) {
    return AQE_DEVICE_NOT_READY;
  }
  if (cmd == NULL) {
    if (start && !isRunning()) {
      if (next_write_idx == read_idx) {
        return AQE_ERROR_EMPTY_QUEUE_TO_START;
      }
      startQueue();
    }
    return AQE_OK;
  }
  if (isQueueFull()) {
    return AQE_QUEUE_FULL;
  }
  uint16_t period = cmd->ticks;
  uint8_t steps = cmd->steps;

// #define TRACE
#ifdef TRACE
  Serial.print(':');
  Serial.print(start ? "START" : "PUSH");
  Serial.print(':');
  Serial.print(cmd->count_up ? 'U' : 'D');
  Serial.print(':');
  Serial.print(steps);
  Serial.print(':');
  Serial.print(period);
  Serial.print('X');
#endif

  uint32_t command_rate_ticks = period;
  if (steps > 1) {
    command_rate_ticks *= steps;
  }
  if (command_rate_ticks < MIN_CMD_TICKS) {
    return AQE_ERROR_TICKS_TOO_LOW;
  }

  uint8_t wp = next_write_idx;
  struct queue_entry* e = &entry[wp & QUEUE_LEN_MASK];
  bool dir = (cmd->count_up == dirHighCountsUp);
  bool toggle_dir = false;
#if defined(SUPPORT_PAUSE_CMD_COUNTING)
  bool dir_changed = false;
#endif
#if defined(SUPPORT_RP_PICO) && !defined(SUPPORT_RP_PICO_DMA)
  if (isQueueEmpty() && !isRunning()) {
    // store the offset from pico sm's step count and position
    pos_offset = queue_end.pos - getCurrentStepCount();
  }
#endif
  if (dirPin != PIN_UNDEFINED) {
#if !defined(SUPPORT_PAUSE_CMD_COUNTING)
    bool dir_changed;
#endif
    dir_changed = (dir != queue_end.dir);
    if ((isQueueEmpty() && !isRunning()) &&
        ((dirPin & PIN_EXTERNAL_FLAG) == 0)) {
      // set the dirPin here. Necessary with shared direction pins
      SET_DIRECTION_PIN_STATE(this, dir);
#if defined(AFTER_SET_DIR_PIN_DELAY_US) && AFTER_SET_DIR_PIN_DELAY_US > 0
      delayMicroseconds(AFTER_SET_DIR_PIN_DELAY_US);
#endif
      queue_end.dir = dir;
    } else {
      toggle_dir = dir_changed;
    }
  }

  e->steps = steps;
  e->dirPinState = dir;
  e->toggle_dir = toggle_dir;
  e->countUp = cmd->count_up ? 1 : 0;
  e->hasSteps = steps > 0 ? 1 : 0;
  e->ticks = period;
  struct queue_end_s next_queue_end = queue_end;
#if defined(SUPPORT_QUEUE_ENTRY_START_POS_U16)
  e->start_pos_last16 = (uint32_t)next_queue_end.pos & 0xffff;
#endif
  next_queue_end.pos = next_queue_end.pos + (cmd->count_up ? steps : -steps);
#if defined(SUPPORT_QUEUE_ENTRY_END_POS_U16)
  e->end_pos_last16 = (uint32_t)next_queue_end.pos & 0xffff;
#endif
  next_queue_end.dir = dir;
  next_queue_end.count_up = cmd->count_up;

  // Advance write pointer (wp may have been incremented for a pause entry).
  // The admission latch was checked at the top, so there is no branch here for
  // it: a suspended queue never reaches this point.
  fasDisableInterrupts();
  if (isReadyForCommands()) {
    next_write_idx = wp + 1;
    queue_end = next_queue_end;
  } else {
    fasEnableInterrupts();
    return AQE_DEVICE_NOT_READY;
  }
  fasEnableInterrupts();

  if (!isRunning() && start) {
    // stepper is not yet running and start is requested
#ifdef TRACE
    Serial.print('S');
#endif
    startQueue();
  } else {
#if defined(SUPPORT_RP_PICO) && !defined(SUPPORT_RP_PICO_DMA)
    // With PIO the feeder runs from the FIFO-not-full interrupt, which disables
    // itself once the ring drains. Re-arm it here for a queue that is already
    // running -- but only then. This branch is reached for start=false too, and
    // an unconditional startQueue() made start=false a lie on Pico: a queue
    // that was not running began stepping, so "fill the queue, then start it
    // later" (QFILL, FasNAxis prefill -> synchronizedStart) could not work.
    // start=false on an idle queue must leave it idle (FastAccelStepper.h:
    // "If the queue is not running, then the start parameter defines starting
    // it or not").
    if (isRunning()) {
      startQueue();
    }
#endif
#ifdef TRACE
    // WHY IS start 0 in seq_01c
    Serial.print(isRunning() ? 'R' : 'T');
    Serial.print(start ? '1' : '0');
    Serial.println('N');
#endif
  }
#if defined(SUPPORT_PAUSE_CMD_COUNTING)
  if ((steps > 0) || dir_changed) {
    clear_pause_stats();
  } else {
    if (_nr_of_pauses < 255) {
      _nr_of_pauses++;
    }
    if (65535 - _last_pause_ticks >= period) {
      _last_pause_ticks += period;
    } else {
      _last_pause_ticks = 65535;
    }
  }
#endif
  return AQE_OK;
}
