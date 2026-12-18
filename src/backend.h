// Copyright 2007-2022 David Robillard <d@drobilla.net>
// SPDX-License-Identifier: ISC

#ifndef JALV_BACKEND_H
#define JALV_BACKEND_H

#include "attributes.h"
#include "types.h"

#include <stdint.h>

JALV_BEGIN_DECLS

// Interface that must be implemented by audio/MIDI backends

/// Initialize the audio and MIDI systems
JalvBackend*
jalv_backend_init(Jalv* jalv);

/// Activate the backend and start processing audio
void
jalv_backend_activate(Jalv* jalv);

/// Deactivate the backend and stop processing audio
void
jalv_backend_deactivate(Jalv* jalv);

/// Close the backend
void
jalv_backend_close(Jalv* jalv);

/// Expose a port to the system (if applicable) and connect it to its buffer
void
jalv_backend_activate_port(Jalv* jalv, uint32_t port_index);

/**
   Register the order port (--automation-order): an input that carries no data.

   A writer of the automation area that is a client of the same audio graph
   (a native modulation renderer) connects an output to it, so the graph runs
   the writer before this plugin in every cycle, and the records the writer
   stamps with the cycle's own frames are due in the same cycle. The port is
   never read.

   @return The port's full name, or NULL (no such port in this backend, or
   its registration failed).
*/
const char*
jalv_backend_register_order_port(Jalv* jalv);

JALV_END_DECLS

#endif // JALV_BACKEND_H
