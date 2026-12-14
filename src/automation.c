// Copyright 2026 Hannes Janetzek
// SPDX-License-Identifier: ISC

#define _GNU_SOURCE

#include "automation.h"

#include "control.h"
#include "jalv_internal.h"
#include "log.h"
#include "port.h"
#include "tpi.h"
#include "urids.h"

#include "lv2/atom/atom.h"
#include "lv2/atom/forge.h"

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

/// Most patch:Set events per cycle; more are applied in the next cycle
#define MAX_EVENTS 256U

/// Most records read per cycle (bounds the time spent in the process thread)
#define MAX_RECORDS_PER_CYCLE 4096U

/// A control's automation state (process thread)
typedef struct {
  int64_t a0;         ///< Segment start (absolute frame)
  int64_t a1;         ///< Segment end (absolute frame; a SET: a1 = a0)
  int64_t hold_until; ///< Echoes suppressed until this absolute frame
  float   v0;         ///< Value at a0
  float   v1;         ///< Value from a1 on
  float   sent;       ///< Properties: the value last sent as patch:Set
  bool    active;     ///< Has a segment (automated)
  bool    log;        ///< Geometric ramp
  bool    sent_valid; ///< sent is set
} Target;

struct JalvAutomationImpl {
  void*         mem;     ///< The area
  size_t        size;    ///< Its size
  bool          private_area; ///< Allocated here (free), else mapped (munmap)
  tpi_header*   hdr;
  tpi_ring_view views[TPI_WRITERS];
  uint32_t      n_targets;
  Target*       targets;

  // Process thread
  int64_t             abs_f0;   ///< Frame time of the cycle, not wrapping
  uint32_t            last_f0;  ///< The last cycle's f0
  bool                have_f0;  ///< last_f0 is set
  uint32_t            invalid;  ///< Records with an invalid target or kind
  uint64_t            cycles;   ///< Cycles read
  JalvAutomationEvent events[MAX_EVENTS];
  uint32_t            n_events;

  // Command line thread
  bool cli_claimed;
};

static JalvAutomation*
get_automation(const Jalv* const jalv)
{
  return __atomic_load_n(&jalv->automation, __ATOMIC_ACQUIRE);
}

int64_t
jalv_monotonic_us(void)
{
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}

//-----------------------------------------------------------------------------
// Opening and closing
//-----------------------------------------------------------------------------

/// Attach to a checked area: targets, n_targets, reader pid
static JalvAutomation*
automation_new(Jalv* const       jalv,
               void* const       mem,
               const size_t      size,
               const bool        private_area,
               const char** const error)
{
  tpi_header* const hdr = tpi_check(mem, size);
  if (!hdr) {
    *error = "not a TPI v1 area (magic, version or layout)";
    return NULL;
  }

  JalvAutomation* const aut = (JalvAutomation*)calloc(1, sizeof(JalvAutomation));
  const uint32_t        n   = (uint32_t)jalv->controls.n_controls;
  aut->targets = (Target*)calloc(n ? n : 1U, sizeof(Target));
  if (!aut->targets) {
    free(aut);
    *error = "out of memory";
    return NULL;
  }

  aut->mem          = mem;
  aut->size         = size;
  aut->private_area = private_area;
  aut->hdr          = hdr;
  aut->n_targets    = n;
  for (uint32_t i = 0U; i < TPI_WRITERS; ++i) {
    aut->views[i] = tpi_view(hdr, i);
  }

  // The memory is read in the process thread: keep it in RAM
  mlock(mem, size);
  mlock(aut->targets, (n ? n : 1U) * sizeof(Target));
  mlock(aut, sizeof(*aut));

  atomic_store(&hdr->reader_pid, (uint32_t)getpid());
  atomic_store(&hdr->n_targets, n);
  return aut;
}

static void
automation_free(JalvAutomation* const aut)
{
  if (!aut) {
    return;
  }
  if (aut->private_area) {
    free(aut->mem);
  } else if (aut->mem) {
    munmap(aut->mem, aut->size);
  }
  free(aut->targets);
  free(aut);
}

/// Map a shared memory object (fd), read and write
static void*
map_fd(const int fd, size_t* const size, const char** const error)
{
  struct stat st;
  if (fstat(fd, &st) || st.st_size <= 0) {
    *error = "can't stat the area (bad fd?)";
    return NULL;
  }
  void* const mem =
    mmap(NULL, (size_t)st.st_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  if (mem == MAP_FAILED) {
    *error = "can't map the area";
    return NULL;
  }
  *size = (size_t)st.st_size;
  return mem;
}

void
jalv_automation_open(Jalv* const jalv)
{
  const int         fd       = jalv->opts.automation_fd;
  const char* const shm_name = jalv->opts.automation_shm;
  if (fd <= 0 && !shm_name) {
    return;
  }

  const char* error = NULL;
  size_t      size  = 0U;
  void*       mem   = NULL;
  if (fd > 0) {
    mem = map_fd(fd, &size, &error);
    close(fd); // the mapping stays
  } else {
    const int shm_fd = shm_open(shm_name, O_RDWR, 0);
    if (shm_fd < 0) {
      error = "can't open the shared memory object";
    } else {
      mem = map_fd(shm_fd, &size, &error);
      close(shm_fd);
    }
  }

  JalvAutomation* aut = NULL;
  if (mem) {
    if (!(aut = automation_new(jalv, mem, size, false, &error))) {
      munmap(mem, size);
    }
  }

  if (!aut) {
    fprintf(stdout, "#AUT> error %s\n", error ? error : "unknown");
    fflush(stdout);
    return;
  }

  __atomic_store_n(&jalv->automation, aut, __ATOMIC_RELEASE);
  fprintf(stdout, "#AUT> ready v%u %u\n", TPI_VERSION, aut->n_targets);
  fflush(stdout);
}

/// The area for the command line, made on its first use
static JalvAutomation*
automation_for_cli(Jalv* const jalv)
{
  JalvAutomation* aut = get_automation(jalv);
  if (aut) {
    return aut;
  }

  const size_t size = tpi_area_size(256U);
  void*        mem  = NULL;
  if (posix_memalign(&mem, TPI_ALIGN, size)) {
    return NULL;
  }
  memset(mem, 0, size);
  tpi_init(mem, size, 256U);

  const char* error = NULL;
  if (!(aut = automation_new(jalv, mem, size, true, &error))) {
    free(mem);
    fprintf(stderr, "error: automation: %s\n", error);
    return NULL;
  }

  // Published to the process thread with all its contents
  __atomic_store_n(&jalv->automation, aut, __ATOMIC_RELEASE);
  return aut;
}

void
jalv_automation_close(Jalv* const jalv)
{
  JalvAutomation* const aut = get_automation(jalv);
  __atomic_store_n(&jalv->automation, NULL, __ATOMIC_RELEASE);
  automation_free(aut);
}

//-----------------------------------------------------------------------------
// Process thread
//-----------------------------------------------------------------------------

static float
segment_value(const Target* const t, const int64_t x)
{
  if (x >= t->a1 || t->a1 <= t->a0) {
    return x < t->a0 ? t->v0 : t->v1;
  }
  if (x <= t->a0) {
    return t->v0;
  }
  return tpi_ramp_value(
    t->v0, t->v1, (double)(x - t->a0) / (double)(t->a1 - t->a0), t->log);
}

/// The control's value now: of its segment at x, else the plugin's
static float
current_value(const Jalv* const      jalv,
              const Target* const    t,
              const ControlID* const control,
              const int64_t          x)
{
  if (t->active) {
    return segment_value(t, x);
  }
  if (control->type == PORT) {
    return jalv->ports[control->index].control;
  }
  return t->sent_valid ? t->sent : control->fval;
}

static void
add_event(JalvAutomation* const aut,
          const uint32_t        frame,
          const uint32_t        control,
          const float           value)
{
  if (aut->n_events < MAX_EVENTS) {
    JalvAutomationEvent* const ev = &aut->events[aut->n_events++];
    ev->frame                     = frame;
    ev->control                   = control;
    ev->value                     = value;
  }
}

/// A target the records may set: a writable control port or float property
static bool
valid_target(const Jalv* const jalv, const uint32_t index)
{
  if (index >= jalv->controls.n_controls) {
    return false;
  }
  const ControlID* const control = jalv->controls.controls[index];
  if (control->type == PORT) {
    const struct Port* const port = &jalv->ports[control->index];
    return port->type == TYPE_CONTROL && port->flow == FLOW_INPUT;
  }
  return control->type == PROPERTY && control->is_writable &&
         control->value_type != jalv->forge.Path &&
         control->value_type != jalv->forge.String &&
         control->value_type != jalv->forge.URID &&
         control->value_type != 0;
}

/// Apply a record due at frame (of the cycle; < 0: before it)
static void
apply_record(Jalv* const            jalv,
             JalvAutomation* const  aut,
             const tpi_event* const ev,
             const int64_t          frame,
             const uint32_t         nframes)
{
  Target* const          t       = &aut->targets[ev->target];
  const ControlID* const control = jalv->controls.controls[ev->target];
  const bool             is_prop = control->type == PROPERTY;
  const int64_t          at      = aut->abs_f0 + frame;

  switch (ev->kind) {
  case TPI_SET:
  case TPI_RAMP:
    if (ev->kind == TPI_RAMP && ev->dur_us) {
      // From the value it has at the ramp's start to the record's value
      const int64_t dur =
        (int64_t)((double)ev->dur_us * jalv->sample_rate / 1e6 + 0.5);
      t->v0 = current_value(jalv, t, control, at);
      t->v1 = ev->value;
      t->a0 = at;
      t->a1 = at + (dur > 0 ? dur : 0);
    } else {
      t->v0 = t->v1 = ev->value;
      t->a0 = t->a1 = at;
    }
    t->log    = (ev->flags & TPI_LOG) != 0;
    t->active = true;
    if (t->a1 == t->a0) {
      // A step: a property's patch:Set at its frame, a port's value in this block
      // (from its start: the block its time falls in)
      if (is_prop) {
        add_event(aut, frame < 0 ? 0U : (uint32_t)frame, ev->target, ev->value);
        t->sent       = ev->value;
        t->sent_valid = true;
      } else {
        jalv->ports[control->index].control = ev->value;
      }
    }
    // A ramp starts from where the target is at its start, and is sampled at the
    // block starts from then on (a late one at this block's start, by now)
    break;
  case TPI_RELEASE:
    if (t->active) {
      t->v0 = t->v1 = current_value(jalv, t, control, at);
      t->a0 = t->a1 = at;
    }
    t->active = false;
    // Echoes of the last automated value still come: one more block without them
    t->hold_until = aut->abs_f0 + 2 * (int64_t)nframes;
    break;
  default:
    ++aut->invalid;
    return;
  }

  if (t->active) {
    t->hold_until = INT64_MAX;
  }
}

/// The automated targets' values at the cycle start: control ports set, ramping
/// properties a patch:Set at frame 0 (if their value changed)
static void
sample_segments(Jalv* const jalv, JalvAutomation* const aut)
{
  for (uint32_t i = 0U; i < aut->n_targets; ++i) {
    Target* const t = &aut->targets[i];
    if (!t->active) {
      continue;
    }
    const ControlID* const control = jalv->controls.controls[i];
    if (control->type == PORT) {
      jalv->ports[control->index].control = segment_value(t, aut->abs_f0);
    } else if (t->a1 > t->a0 && aut->abs_f0 > t->a0) {
      const float v = segment_value(t, aut->abs_f0);
      if (!t->sent_valid || v != t->sent) {
        add_event(aut, 0U, i, v);
        t->sent       = v;
        t->sent_valid = true;
      }
    }
  }
}

static void
sort_events(JalvAutomation* const aut)
{
  // Insertion sort, stable: few events, nearly sorted
  for (uint32_t i = 1U; i < aut->n_events; ++i) {
    const JalvAutomationEvent ev = aut->events[i];
    uint32_t                  j  = i;
    for (; j > 0U && aut->events[j - 1U].frame > ev.frame; --j) {
      aut->events[j] = aut->events[j - 1U];
    }
    aut->events[j] = ev;
  }
}

void
jalv_automation_run(Jalv* const    jalv,
                    const uint32_t f0,
                    const int64_t  t0_us,
                    const uint32_t nframes)
{
  JalvAutomation* const aut = get_automation(jalv);
  if (!aut) {
    return;
  }

  // Frame times wrap at 2^32: count on in 64 bits
  if (aut->have_f0) {
    aut->abs_f0 += (uint32_t)(f0 - aut->last_f0);
  } else {
    aut->abs_f0  = f0;
    aut->have_f0 = true;
  }
  aut->last_f0  = f0;
  aut->n_events = 0U;
  ++aut->cycles;
  atomic_fetch_add_explicit(&aut->hdr->reader_alive, 1U, memory_order_relaxed);

  // The records due in this cycle, merged by time: first those due at or before its
  // start (late, ASAP), then the segments are sampled at the start, then the records
  // due within the cycle (a ramp starting there must not move the value at the start)
  const tpi_cycle cycle   = {f0, nframes, t0_us, jalv->sample_rate};
  bool            sampled = false;
  for (uint32_t n = 0U; n < MAX_RECORDS_PER_CYCLE; ++n) {
    if (aut->n_events >= MAX_EVENTS) {
      break; // the rest in the next cycle
    }
    int64_t   frame = 0;
    const int slot  = tpi_next_due(aut->views, TPI_WRITERS, &cycle, &frame);
    if (!sampled && (slot < 0 || frame > 0)) {
      sample_segments(jalv, aut);
      sampled = true;
    }
    if (slot < 0) {
      break;
    }

    const tpi_event ev   = *tpi_peek(aut->views[slot]); // a copy: the writer may reuse it
    tpi_ring* const ring = aut->views[slot].ring;
    tpi_pop(aut->views[slot]);
    if (!valid_target(jalv, ev.target) || ev.target >= aut->n_targets) {
      ++aut->invalid;
      continue;
    }
    if (frame < 0 && !(ev.flags & TPI_ASAP)) {
      atomic_fetch_add_explicit(&ring->late, 1U, memory_order_relaxed);
    }
    apply_record(jalv, aut, &ev, frame, nframes);
    atomic_fetch_add_explicit(&ring->applied, 1U, memory_order_relaxed);
  }
  if (!sampled) {
    sample_segments(jalv, aut);
  }

  sort_events(aut);
}

const JalvAutomationEvent*
jalv_automation_events(const Jalv* const jalv, uint32_t* const n)
{
  const JalvAutomation* const aut = get_automation(jalv);
  *n                              = aut ? aut->n_events : 0U;
  return aut ? aut->events : NULL;
}

const LV2_Atom*
jalv_automation_forge(const Jalv* const                jalv,
                      const JalvAutomationEvent* const ev,
                      void* const                      buf)
{
  // A copy of the forge: it is the main thread's too (its buffer pointer)
  LV2_Atom_Forge       forge = jalv->forge;
  LV2_Atom_Forge_Frame frame;
  lv2_atom_forge_set_buffer(&forge, (uint8_t*)buf, JALV_AUTOMATION_ATOM_SIZE);

  const ControlID* const control = jalv->controls.controls[ev->control];
  if (!lv2_atom_forge_object(&forge, &frame, 0, jalv->urids.patch_Set)) {
    return NULL;
  }
  lv2_atom_forge_key(&forge, jalv->urids.patch_property);
  lv2_atom_forge_urid(&forge, control->property);
  lv2_atom_forge_key(&forge, jalv->urids.patch_value);
  // A float, as "set N V" sends
  lv2_atom_forge_float(&forge, ev->value);
  lv2_atom_forge_pop(&forge, &frame);
  return (const LV2_Atom*)buf;
}

bool
jalv_automation_suppresses_echo(const Jalv* const jalv, const uint32_t control_index)
{
  const JalvAutomation* const aut = get_automation(jalv);
  if (!aut || control_index >= aut->n_targets) {
    return false;
  }
  const Target* const t = &aut->targets[control_index];
  return t->active || aut->abs_f0 < t->hold_until;
}

void
jalv_automation_update_ui(Jalv* const jalv)
{
  const JalvAutomation* const aut = get_automation(jalv);
  if (!aut || !jalv->has_ui) {
    return;
  }
  for (uint32_t i = 0U; i < aut->n_targets; ++i) {
    const ControlID* const control = jalv->controls.controls[i];
    if (aut->targets[i].active && control->type == PORT) {
      jalv_write_control(
        jalv, jalv->plugin_to_ui, control->index, jalv->ports[control->index].control);
    }
  }
}

//-----------------------------------------------------------------------------
// Command line
//-----------------------------------------------------------------------------

/// Parse a time: CLOCK_MONOTONIC us, +us from now, or @frames. Returns the number of chars read, 0 on error
static int
parse_time(const char* const s, tpi_event* const ev)
{
  int                n = 0;
  unsigned long long v = 0;
  if (s[0] == '@') {
    if (sscanf(s + 1, "%llu%n", &v, &n) != 1) {
      return 0;
    }
    ev->t_frames = (uint32_t)v;
    ev->flags |= TPI_FRAMES;
    return n + 1;
  }
  if (s[0] == '+') {
    if (sscanf(s + 1, "%llu%n", &v, &n) != 1) {
      return 0;
    }
    ev->t_us = (uint64_t)jalv_monotonic_us() + v;
    return n + 1;
  }
  if (sscanf(s, "%llu%n", &v, &n) != 1) {
    return 0;
  }
  ev->t_us = v;
  return n;
}

static void
print_stats(const JalvAutomation* const aut)
{
  if (!aut) {
    fprintf(stdout, "#AUT> stats none\n");
    return;
  }
  uint32_t applied = 0U;
  uint32_t late    = 0U;
  uint32_t dropped = 0U;
  char     slots[256];
  int      len = 0;
  for (uint32_t i = 0U; i < TPI_WRITERS; ++i) {
    const tpi_ring* const r = aut->views[i].ring;
    const uint32_t        a = atomic_load(&r->applied);
    const uint32_t        l = atomic_load(&r->late);
    const uint32_t        d = atomic_load(&r->dropped);
    applied += a;
    late += l;
    dropped += d;
    len += snprintf(slots + len,
                    sizeof(slots) - (size_t)len,
                    " s%u=%u/%u/%u",
                    i,
                    a,
                    l,
                    d);
  }
  fprintf(stdout,
          "#AUT> stats applied=%u late=%u dropped=%u invalid=%u cycles=%" PRIu64
          "%s\n",
          applied,
          late,
          dropped,
          aut->invalid,
          aut->cycles,
          slots);
}

bool
jalv_automation_command(Jalv* const jalv, const char* const cmd)
{
  if (!strcmp(cmd, "automation stats\n")) {
    print_stats(get_automation(jalv));
    fflush(stdout);
    return true;
  }

  tpi_event   ev   = {0U, 0U, 0U, TPI_ASAP, 0U, 0.0f, 0U, 0U};
  const char* s    = cmd;
  bool        at   = false;
  unsigned    index = 0U;
  float       value = 0.0f;
  unsigned    dur   = 0U;
  int         n     = 0;

  // "at T " prefix
  if (!strncmp(s, "at ", 3)) {
    const int len = parse_time(s + 3, &ev);
    if (!len || s[3 + len] != ' ') {
      fprintf(stderr, "error: automation: bad time\n");
      return true;
    }
    ev.flags &= (uint16_t)~TPI_ASAP;
    at = true;
    s += 3 + len + 1;
  }

  if (at && sscanf(s, "set %u %f%n", &index, &value, &n) == 2) {
    ev.kind = TPI_SET;
  } else if (sscanf(s, "ramp %u %f %u%n", &index, &value, &dur, &n) == 3) {
    ev.kind = TPI_RAMP;
  } else if (sscanf(s, "release %u%n", &index, &n) == 1) {
    ev.kind = TPI_RELEASE;
  } else if (at) {
    fprintf(stderr, "error: automation: expected set, ramp or release after the time\n");
    return true;
  } else {
    return false; // not an automation command
  }
  s += n;

  // "ramp ... at T" / "release N at T" suffix
  if (!at && !strncmp(s, " at ", 4)) {
    const int len = parse_time(s + 4, &ev);
    if (!len) {
      fprintf(stderr, "error: automation: bad time\n");
      return true;
    }
    ev.flags &= (uint16_t)~TPI_ASAP;
    s += 4 + len;
  }
  if (!strncmp(s, " log", 4)) {
    ev.flags |= TPI_LOG;
    s += 4;
  }
  if (*s != '\n' && *s != '\0') {
    fprintf(stderr, "error: automation: unexpected `%s'\n", s);
    return true;
  }

  if (index >= jalv->controls.n_controls) {
    fprintf(stderr, "error: control index out of range\n");
    return true;
  }

  JalvAutomation* const aut = automation_for_cli(jalv);
  if (!aut) {
    fprintf(stderr, "error: automation: no ring\n");
    return true;
  }
  if (!aut->cli_claimed) {
    if (tpi_claim(aut->hdr, TPI_SLOT_CLI, (uint32_t)getpid())) {
      fprintf(stderr, "error: automation: the command line ring is taken\n");
      return true;
    }
    aut->cli_claimed = true;
  }

  ev.target = index;
  ev.value  = value;
  ev.dur_us = dur;
  if (tpi_write(aut->views[TPI_SLOT_CLI], &ev, 1U) != 1U) {
    fprintf(stderr, "error: automation: ring full\n");
  }
  return true;
}
