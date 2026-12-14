// Copyright 2026 Hannes Janetzek
// SPDX-License-Identifier: ISC

#ifndef JALV_AUTOMATION_H
#define JALV_AUTOMATION_H

#include "attributes.h"
#include "types.h"

#include "lv2/atom/forge.h"

#include <stdbool.h>
#include <stdint.h>

JALV_BEGIN_DECLS

/**
   @defgroup automation Timed automation

   Timed and ramped control values from a TPI area (tpi.h): a memfd or POSIX
   shared memory object given on the command line (--automation-fd,
   --automation-shm), or a private area made on the first command line
   "at", "ramp" or "release". The process callback reads the area's rings
   every cycle and applies their records:
   - control ports: per block, ramps evaluated at the block start;
   - properties (patch:writable): a patch:Set on the control input at the
     record's frame (ramps: one per block, at its start).
   Automated controls get no #CTR> echo. The command line writes ring
   TPI_SLOT_CLI.
   @{
*/

typedef struct JalvAutomationImpl JalvAutomation;

/// A patch:Set for the control input, at a frame of the current cycle
typedef struct {
  uint32_t frame;
  uint32_t control;
  float    value;
} JalvAutomationEvent;

/**
   Map the area given with --automation-fd or --automation-shm and attach to
   it (the controls must exist). Prints "#AUT> ready v1 N" (N controls), or
   "#AUT> error ..." and runs without automation.
*/
void
jalv_automation_open(Jalv* jalv);

/// Unmap the area (after the process thread is stopped)
void
jalv_automation_close(Jalv* jalv);

/**
   Read and apply the records due in this cycle (process thread).

   Sets automated control ports to their values at the cycle start and
   collects the properties' patch:Set events (jalv_automation_events()).

   @param f0 Frame time of the cycle's first frame.
   @param t0_us CLOCK_MONOTONIC us of the cycle's first frame.
   @param nframes Frames in the cycle.
*/
void
jalv_automation_run(Jalv* jalv, uint32_t f0, int64_t t0_us, uint32_t nframes);

/**
   The patch:Set events of the current cycle, by frame (process thread,
   after jalv_automation_run()).

   @param n Set to the number of events.
*/
const JalvAutomationEvent*
jalv_automation_events(const Jalv* jalv, uint32_t* n);

/**
   Write an event of jalv_automation_events() as a patch:Set atom.

   @param buf At least JALV_AUTOMATION_ATOM_SIZE bytes.
   @return The atom in buf, or NULL.
*/
#define JALV_AUTOMATION_ATOM_SIZE 128U

const LV2_Atom*
jalv_automation_forge(const Jalv*                jalv,
                      const JalvAutomationEvent* ev,
                      void*                      buf);

/// True if the plugin's echo of a control's value must not be printed (#CTR>): it is automated
bool
jalv_automation_suppresses_echo(const Jalv* jalv, uint32_t control_index);

/// Tell the UI about automated control port values (process thread, when UI updates are due)
void
jalv_automation_update_ui(Jalv* jalv);

/**
   Run a command line command of the automation, if it is one.

   at T set N V | at T ramp N V DUR | at T release N | ramp N V DUR [at T] |
   release N [at T] | automation stats. T: CLOCK_MONOTONIC us, +us from now,
   or @frames (a JACK frame time); DUR in us.

   @return true if cmd was an automation command (done, or an error printed).
*/
bool
jalv_automation_command(Jalv* jalv, const char* cmd);

/// CLOCK_MONOTONIC in microseconds
int64_t
jalv_monotonic_us(void);

/**
   @}
*/

JALV_END_DECLS

#endif // JALV_AUTOMATION_H
