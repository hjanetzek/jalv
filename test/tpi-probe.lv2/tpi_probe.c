// Copyright 2026 Hannes Janetzek
// SPDX-License-Identifier: ISC

// TPI probe: an LV2 plugin that shows on audio outputs what it gets, frame by
// frame, for jalv's timed automation tests:
// - ctl_out: the control port ctl as read at the start of run();
// - param_out: the parameter param, applying each patch:Set at its frame;
// - cv_out: a copy of the CV input (0 if not connected);
// - runs_out: the frame's index within its run() (0 where a run starts).
// A patch:Set of param is echoed on notify (as many plugins do), and a
// patch:Get answered with the current value.

#include "lv2/atom/atom.h"
#include "lv2/atom/forge.h"
#include "lv2/atom/util.h"
#include "lv2/core/lv2.h"
#include "lv2/midi/midi.h"
#include "lv2/patch/patch.h"
#include "lv2/urid/urid.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define PROBE_URI "urn:jalv-test:tpi-probe"
#define PARAM_URI PROBE_URI "#param"

enum { P_CTL, P_CONTROL, P_NOTIFY, P_CTL_OUT, P_PARAM_OUT, P_CV, P_CV_OUT, P_RUNS_OUT, N_PORTS };

typedef struct {
  LV2_URID atom_Float;
  LV2_URID atom_Double;
  LV2_URID atom_Int;
  LV2_URID atom_Object;
  LV2_URID atom_URID;
  LV2_URID patch_Get;
  LV2_URID patch_Set;
  LV2_URID patch_property;
  LV2_URID patch_value;
  LV2_URID param;
} Urids;

typedef struct {
  const float*             ctl;
  const LV2_Atom_Sequence* control;
  LV2_Atom_Sequence*       notify;
  float*                   ctl_out;
  float*                   param_out;
  const float*             cv;
  float*                   cv_out;
  float*                   runs_out;
  LV2_Atom_Forge           forge;
  Urids                    urids;
  float                    param;
} Probe;

static LV2_Handle
instantiate(const LV2_Descriptor*     descriptor,
            double                    rate,
            const char*               bundle_path,
            const LV2_Feature* const* features)
{
  (void)descriptor;
  (void)rate;
  (void)bundle_path;
  LV2_URID_Map* map = NULL;
  for (int i = 0; features[i]; ++i) {
    if (!strcmp(features[i]->URI, LV2_URID__map)) {
      map = (LV2_URID_Map*)features[i]->data;
    }
  }
  if (!map) {
    return NULL;
  }

  Probe* const self = (Probe*)calloc(1, sizeof(Probe));
  Urids* const u    = &self->urids;
  u->atom_Float     = map->map(map->handle, LV2_ATOM__Float);
  u->atom_Double    = map->map(map->handle, LV2_ATOM__Double);
  u->atom_Int       = map->map(map->handle, LV2_ATOM__Int);
  u->atom_Object    = map->map(map->handle, LV2_ATOM__Object);
  u->atom_URID      = map->map(map->handle, LV2_ATOM__URID);
  u->patch_Get      = map->map(map->handle, LV2_PATCH__Get);
  u->patch_Set      = map->map(map->handle, LV2_PATCH__Set);
  u->patch_property = map->map(map->handle, LV2_PATCH__property);
  u->patch_value    = map->map(map->handle, LV2_PATCH__value);
  u->param          = map->map(map->handle, PARAM_URI);
  lv2_atom_forge_init(&self->forge, map);
  return self;
}

static void
connect_port(LV2_Handle instance, uint32_t port, void* data)
{
  Probe* const self = (Probe*)instance;
  switch (port) {
  case P_CTL: self->ctl = (const float*)data; break;
  case P_CONTROL: self->control = (const LV2_Atom_Sequence*)data; break;
  case P_NOTIFY: self->notify = (LV2_Atom_Sequence*)data; break;
  case P_CTL_OUT: self->ctl_out = (float*)data; break;
  case P_PARAM_OUT: self->param_out = (float*)data; break;
  case P_CV: self->cv = (const float*)data; break;
  case P_CV_OUT: self->cv_out = (float*)data; break;
  case P_RUNS_OUT: self->runs_out = (float*)data; break;
  default: break;
  }
}

static void
send_param(Probe* const self, const int64_t frame)
{
  LV2_Atom_Forge_Frame f;
  lv2_atom_forge_frame_time(&self->forge, frame);
  lv2_atom_forge_object(&self->forge, &f, 0, self->urids.patch_Set);
  lv2_atom_forge_key(&self->forge, self->urids.patch_property);
  lv2_atom_forge_urid(&self->forge, self->urids.param);
  lv2_atom_forge_key(&self->forge, self->urids.patch_value);
  lv2_atom_forge_float(&self->forge, self->param);
  lv2_atom_forge_pop(&self->forge, &f);
}

static void
fill(float* const out, const uint32_t from, const uint32_t to, const float value)
{
  if (out) {
    for (uint32_t i = from; i < to; ++i) {
      out[i] = value;
    }
  }
}

static void
run(LV2_Handle instance, uint32_t n_samples)
{
  Probe* const self = (Probe*)instance;
  const Urids* u    = &self->urids;

  // The control port as this run() sees it
  fill(self->ctl_out, 0, n_samples, self->ctl ? *self->ctl : 0.0f);
  for (uint32_t i = 0; self->runs_out && i < n_samples; ++i) {
    self->runs_out[i] = (float)i;
  }
  for (uint32_t i = 0; self->cv_out && i < n_samples; ++i) {
    self->cv_out[i] = self->cv ? self->cv[i] : 0.0f;
  }

  // Notifications go to the output sequence
  if (self->notify) {
    const uint32_t capacity = self->notify->atom.size;
    lv2_atom_forge_set_buffer(&self->forge, (uint8_t*)self->notify, capacity);
    LV2_Atom_Forge_Frame seq;
    lv2_atom_forge_sequence_head(&self->forge, &seq, 0);

    // The parameter, changing at each patch:Set's frame
    uint32_t pos = 0;
    if (self->control) {
      LV2_ATOM_SEQUENCE_FOREACH (self->control, ev) {
        if (ev->body.type != u->atom_Object) {
          continue;
        }
        const LV2_Atom_Object* const obj = (const LV2_Atom_Object*)&ev->body;
        uint32_t frame = (uint32_t)ev->time.frames;
        if (frame > n_samples) {
          frame = n_samples;
        }
        if (obj->body.otype == u->patch_Set) {
          const LV2_Atom* property = NULL;
          const LV2_Atom* value    = NULL;
          lv2_atom_object_get(obj, u->patch_property, &property, u->patch_value, &value, 0);
          if (property && property->type == u->atom_URID &&
              ((const LV2_Atom_URID*)property)->body == u->param && value) {
            fill(self->param_out, pos, frame, self->param);
            pos = frame;
            if (value->type == u->atom_Float) {
              self->param = ((const LV2_Atom_Float*)value)->body;
            } else if (value->type == u->atom_Double) {
              self->param = (float)((const LV2_Atom_Double*)value)->body;
            } else if (value->type == u->atom_Int) {
              self->param = (float)((const LV2_Atom_Int*)value)->body;
            }
            send_param(self, frame < n_samples ? frame : n_samples - 1);
          }
        } else if (obj->body.otype == u->patch_Get) {
          send_param(self, frame < n_samples ? frame : n_samples - 1);
        }
      }
    }
    fill(self->param_out, pos, n_samples, self->param);
    lv2_atom_forge_pop(&self->forge, &seq);
  } else {
    fill(self->param_out, 0, n_samples, self->param);
  }
}

static void
cleanup(LV2_Handle instance)
{
  free(instance);
}

static const LV2_Descriptor descriptor = {
  PROBE_URI, instantiate, connect_port, NULL, run, NULL, cleanup, NULL};

LV2_SYMBOL_EXPORT const LV2_Descriptor*
lv2_descriptor(uint32_t index)
{
  return index == 0 ? &descriptor : NULL;
}
