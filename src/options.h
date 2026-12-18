// Copyright 2007-2022 David Robillard <d@drobilla.net>
// SPDX-License-Identifier: ISC

#ifndef JALV_OPTIONS_H
#define JALV_OPTIONS_H

#include "attributes.h"

#include <stdint.h>

JALV_BEGIN_DECLS

typedef struct {
  char*    name;            ///< Client name
  int      name_exact;      ///< Exit if name is taken
  char*    load;            ///< Path for state to load
  char*    preset;          ///< URI of preset to load
  char*    preset_path;     ///< Default path to save presets (ZYNTHIAN)
  char*    bundles;         ///< Bundle directories to load instead of LV2_PATH
  char**   controls;        ///< Control values
  uint32_t buffer_size;     ///< Plugin <=> UI communication buffer size
  double   update_rate;     ///< UI update rate in Hz
  double   scale_factor;    ///< UI scale factor
  int      dump;            ///< Dump communication iff true
  int      trace;           ///< Print trace log iff true
  int      generic_ui;      ///< Use generic UI iff true
  int      show_hidden;     ///< Show controls for notOnGUI ports
  int      no_menu;         ///< Hide menu iff true
  int      show_ui;         ///< Show non-embedded UI
  int      hide_ui;         ///< Start with the UI window hidden; closing it hides it
  int      print_controls;  ///< Print control changes to stdout
  int      non_interactive; ///< Do not listen for commands on stdin
  char*    ui_uri;          ///< URI of UI to load
  int      unset_default;   ///< Unset controls are defaulted when loading preset
  int      automation_fd;   ///< Timed automation area (tpi.h) as an inherited fd, 0: none
  char*    automation_shm;  ///< Timed automation area as a POSIX shared memory name
  int      jack_metadata;   ///< Set JACK port metadata (order, pretty name, CV type)
  int      automation_order; ///< Register the order port automation_in (no data)
} JalvOptions;

JALV_END_DECLS

#endif // JALV_OPTIONS_H
