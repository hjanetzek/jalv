#!/usr/bin/env python3
# Copyright 2026 Hannes Janetzek
# SPDX-License-Identifier: ISC

"""End-to-end test of jalv's timed automation (tpi.h) on a running JACK server.

Runs jalv with the test plugin tpi-probe.lv2 (test/tpi-probe.lv2, built with
-Dtests=enabled), hands it an automation area (a memfd, --automation-fd), and
records the probe's outputs in a JACK client of its own, frame by frame:
- ctl_out: the control port "ctl" as the plugin read it at run();
- param_out: the property "param", changed at each patch:Set's frame.
It writes SET, RAMP and RELEASE records (frame-stamped and CLOCK_MONOTONIC) and
"at"/"ramp"/"release" commands, and checks where the values appear, that
automated values have no #CTR> echo, that the plain command line still works,
the #AUT> lines, and xruns.

The order port (--automation-order): a writer that is a JACK client of its own
(as a native modulation renderer) stamps a SET with its own cycle's first frame
in every cycle. Connected to jalv's automation_in, it runs before jalv and the
plugin sees each value in the same cycle (0 frames late, nothing late in the
ring); not connected, it stamps one period ahead and the plugin sees each value
exactly one period later.

Needs: JACK-Client (python3 -m jack), a JACK server (jackd2 or pipewire-jack).
The area is written from Python (mmap + struct), which relies on the x86
memory order (stores are not reordered): run it on x86-64.

  LV2_PATH=build/test python3 test/test_automation_e2e.py --jalv build/jalv

Exit status 0 if all checks pass; a JSON summary on stdout with --json.
"""

import argparse
import json
import mmap
import os
import statistics
import struct
import subprocess
import sys
import threading
import time
from array import array

import jack

TPI_MAGIC = 0x31495054
TPI_VERSION = 1
TPI_WRITERS = 4
TPI_SET, TPI_RAMP, TPI_RELEASE = 1, 2, 3
TPI_ASAP, TPI_FRAMES, TPI_LOG = 1, 2, 4
HEADER = 64
RING = 64
RECORD = 32
CAPACITY = 1024

CTL = 0     # control index of the port "ctl"
PARAM = 1   # of the property "param"


def mono_us():
    return time.monotonic_ns() // 1000


class Area:
    """A TPI area in a memfd (tpi.h layout v1), written from Python (x86 only, see above)"""

    def __init__(self, capacity=CAPACITY):
        self.capacity = capacity
        self.size = HEADER + RING * TPI_WRITERS + TPI_WRITERS * capacity * RECORD
        self.fd = os.memfd_create("jalv-tpi-test", 0)
        os.ftruncate(self.fd, self.size)
        self.mem = mmap.mmap(self.fd, self.size)
        struct.pack_into("<5I", self.mem, 0, TPI_MAGIC, TPI_VERSION, HEADER + RING * TPI_WRITERS,
                         RECORD, self.size)
        for i in range(TPI_WRITERS):
            off = HEADER + RING * i
            struct.pack_into("<II", self.mem, off + 24, capacity,
                             HEADER + RING * TPI_WRITERS + i * capacity * RECORD)

    def ring(self, i, field):
        names = ("claimed", "write_idx", "read_idx", "dropped", "late", "applied")
        return struct.unpack_from("<I", self.mem, HEADER + RING * i + 4 * names.index(field))[0]

    def n_targets(self):
        return struct.unpack_from("<I", self.mem, 20)[0]

    def reader_alive(self):
        return struct.unpack_from("<I", self.mem, 24)[0]

    def write(self, slot, records):
        """records: [(kind, flags, target, value, t_us, t_frames, dur_us)]"""
        base = HEADER + RING * slot
        w = struct.unpack_from("<I", self.mem, base + 4)[0]
        r = struct.unpack_from("<I", self.mem, base + 8)[0]
        assert self.capacity - (w - r) >= len(records), "ring full"
        roff = struct.unpack_from("<I", self.mem, base + 28)[0]
        for i, (kind, flags, target, value, t_us, t_frames, dur_us) in enumerate(records):
            idx = (w + i) & (self.capacity - 1)
            struct.pack_into("<QIHHIfII", self.mem, roff + idx * RECORD, int(t_us), t_frames & 0xFFFFFFFF,
                             kind, flags, target, value, dur_us, w + i)
        # The write index last (x86: not reordered before the records)
        struct.pack_into("<I", self.mem, base + 4, (w + len(records)) & 0xFFFFFFFF)


class Recorder:
    """A JACK client recording the probe's outputs with their frame times"""

    def __init__(self, name="tpi-e2e"):
        self.client = jack.Client(name, no_start_server=True)
        self.ports = [self.client.inports.register(n) for n in ("ctl_in", "param_in", "runs_in")]
        self.cycles = []        # (f0, n, ctl array, param array)
        self.clock = []         # (f0, cycle start in CLOCK_MONOTONIC us), estimated
        self.xruns = 0
        self.recording = False
        self.client.set_process_callback(self.process)
        self.client.set_xrun_callback(self.xrun)
        self.rate = self.client.samplerate

    def process(self, frames):
        now = mono_us()
        f0 = self.client.last_frame_time
        since = self.client.frames_since_cycle_start
        self.clock.append((f0, now - since * 1e6 / self.rate))
        if len(self.clock) > 400:
            del self.clock[:200]
        if self.recording:
            self.cycles.append((f0, frames, array("f", bytes(self.ports[0].get_buffer())),
                                array("f", bytes(self.ports[1].get_buffer()))))

    def xrun(self, delay):
        self.xruns += 1

    def frame_now(self):
        return self.client.frame_time

    def mono_of_frame(self, frame):
        """CLOCK_MONOTONIC us of a frame time, from the recent cycles (median offset)"""
        clock = list(self.clock[-100:])
        offsets = [t - f * 1e6 / self.rate for f, t in clock]
        return statistics.median(offsets) + frame * 1e6 / self.rate

    def first_frame(self, which, pred, after=0):
        """The first frame time at or after `after` where the output (0 ctl, 1 param) satisfies pred"""
        for f0, n, *bufs in self.cycles:
            buf = bufs[which]
            for i in range(n):
                f = f0 + i
                if f >= after and pred(buf[i]):
                    return f
        return None

    def block_of(self, frame):
        for f0, n, *_ in self.cycles:
            if f0 <= frame < f0 + n:
                return f0, n
        return None

    def value_at(self, which, frame):
        for f0, n, *bufs in self.cycles:
            if f0 <= frame < f0 + n:
                return bufs[which][frame - f0]
        return None

    def block_starts(self, start, end):
        return [(f0, n, c[0], p[0]) for f0, n, c, p in self.cycles if start <= f0 < end]


class OrderWriter:
    """A JACK client writing a frame-stamped SET of the control "ctl" in every cycle: the
    value is its cycle's first frame (mod 2^24, exact as a float), due at that frame plus
    delay. Its output order_out carries zeros, for jalv's order port"""

    def __init__(self, area, slot=1, name="tpi-order"):
        self.area = area
        self.slot = slot
        self.delay = 0
        self.active = False
        self.client = jack.Client(name, no_start_server=True)
        self.port = self.client.outports.register("order_out")
        self.client.set_process_callback(self.process)

    def process(self, frames):
        buf = self.port.get_buffer()
        buf[:] = bytes(len(buf))
        if self.active:
            f0 = self.client.last_frame_time
            self.area.write(self.slot, [(TPI_SET, TPI_FRAMES, CTL, float(f0 & 0xFFFFFF), 0,
                                         (f0 + self.delay) & 0xFFFFFFFF, 0)])


class Jalv:
    def __init__(self, path, area, name="tpi-probe", order=False, metadata=False):
        args = [path, "-n", name]
        if metadata:
            args.append("--jack-metadata")
        pass_fds = ()
        if area is not None:
            args += ["--automation-fd", str(area.fd)]
            pass_fds = (area.fd,)
        if order:
            args.append("--automation-order")
        args.append("urn:jalv-test:tpi-probe")
        self.proc = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, text=True, bufsize=1, pass_fds=pass_fds)
        self.lines = []
        self.start_output = []
        while True:
            line = self.proc.stdout.readline()
            if not line:
                raise RuntimeError("jalv ended before its prompt:\n" + "".join(self.start_output))
            if line.strip() == ">":
                break
            self.start_output.append(line.rstrip("\n"))
        self.lock = threading.Lock()
        self.thread = threading.Thread(target=self.read, daemon=True)
        self.thread.start()
        self.jack_name = name
        for line in self.start_output:
            if line.lower().startswith("jack name:"):
                self.jack_name = line.split(":", 1)[1].strip()
                if self.jack_name == "pw-" + name:
                    self.jack_name = name

    def read(self):
        for line in self.proc.stdout:
            with self.lock:
                self.lines.append((time.monotonic(), line.rstrip("\n")))

    def cmd(self, line):
        self.proc.stdin.write(line + "\n")
        self.proc.stdin.flush()

    def output_since(self, t):
        with self.lock:
            return [line for ts, line in self.lines if ts >= t]

    def wait_line(self, prefix, timeout=2.0, since=0.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for line in self.output_since(since):
                if line.startswith(prefix):
                    return line
            time.sleep(0.01)
        return None

    def stop(self):
        self.proc.terminate()
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.proc.kill()


class Checks:
    def __init__(self):
        self.results = []

    def check(self, name, ok, detail=""):
        self.results.append({"name": name, "ok": bool(ok), "detail": detail})
        print(f"{'ok  ' if ok else 'FAIL'} {name}{': ' + detail if detail else ''}", file=sys.stderr)
        return ok

    @property
    def ok(self):
        return all(r["ok"] for r in self.results)


def run(args):
    checks = Checks()
    summary = {"server": args.server}
    rec = Recorder()
    rate = rec.rate
    area = Area()
    jalv = Jalv(args.jalv, area)
    summary["start_output"] = [l for l in jalv.start_output if l.startswith("#AUT>")]
    checks.check("#AUT> ready", f"#AUT> ready v1 2" in jalv.start_output, str(summary["start_output"]))
    checks.check("n_targets in the area", area.n_targets() == 2, str(area.n_targets()))

    rec.client.activate()
    for src, dst in (("ctl_out", "ctl_in"), ("param_out", "param_in"), ("runs_out", "runs_in")):
        rec.client.connect(f"{jalv.jack_name}:{src}", f"{rec.client.name}:{dst}")
    time.sleep(0.3)
    alive0 = area.reader_alive()
    time.sleep(0.2)
    checks.check("reader_alive counts cycles", area.reader_alive() > alive0)
    summary["rate"] = rate
    summary["blocksize"] = rec.client.blocksize

    rec.recording = True
    lead = int(0.25 * rate)
    errors = {"ctl_frames": [], "param_frames": [], "ctl_mono": [], "param_mono": []}

    # 1. Frame-stamped SETs: ctl in the block of F, param at F exactly
    for k in range(args.repeat):
        F = rec.frame_now() + lead
        v = 10.0 + k
        area.write(0, [(TPI_SET, TPI_FRAMES, CTL, v, 0, F, 0),
                       (TPI_SET, TPI_FRAMES, PARAM, v, 0, F + 37, 0)])
        time.sleep(lead / rate + 0.1)
        fc = rec.first_frame(0, lambda x, v=v: x == v)
        fp = rec.first_frame(1, lambda x, v=v: x == v)
        blk = rec.block_of(F)
        if fc is not None and blk:
            errors["ctl_frames"].append(fc - blk[0])
        if fp is not None:
            errors["param_frames"].append(fp - (F + 37))
    checks.check("frame-stamped SET: ctl at its block's start",
                 errors["ctl_frames"] and all(e == 0 for e in errors["ctl_frames"]),
                 str(errors["ctl_frames"]))
    checks.check("frame-stamped SET: param at its frame",
                 errors["param_frames"] and all(e == 0 for e in errors["param_frames"]),
                 str(errors["param_frames"]))

    # 2. CLOCK_MONOTONIC SETs: the mapping (offset per cycle); the expected frame from our
    # own estimate of the clock, which has the jitter of this Python callback
    for k in range(args.repeat):
        F = rec.frame_now() + lead
        t = rec.mono_of_frame(F)
        v = 100.0 + k
        area.write(0, [(TPI_SET, 0, CTL, v, t, 0, 0), (TPI_SET, 0, PARAM, v, t, 0, 0)])
        time.sleep(lead / rate + 0.1)
        fc = rec.first_frame(0, lambda x, v=v: x == v)
        fp = rec.first_frame(1, lambda x, v=v: x == v)
        blk = rec.block_of(F)
        if fc is not None and blk:
            errors["ctl_mono"].append(fc - blk[0])
        if fp is not None:
            errors["param_mono"].append(fp - F)
    tol = max(16, int(rate * 0.0005))    # 0.5 ms: our clock estimate's jitter
    pm = errors["param_mono"]
    checks.check("MONOTONIC SET: param within 0.5 ms of its frame",
                 pm and max(abs(e) for e in pm) <= tol, str(pm))
    bs = rec.client.blocksize
    cm = errors["ctl_mono"]
    # (the neighbour block when F is within our estimate's error of a block edge)
    checks.check("MONOTONIC SET: ctl at its block's start (or a neighbour's, at a block edge)",
                 cm and all(e in (0, bs, -bs) for e in cm) and sum(e != 0 for e in cm) <= len(cm) // 3,
                 str(cm))
    summary["errors"] = errors

    # 3. RAMP: ctl 0 -> 1000 in 200 ms from F; at each block start the linear value
    F = rec.frame_now() + lead
    dur = 200000
    area.write(0, [(TPI_SET, TPI_FRAMES, CTL, 0.0, 0, F - 1, 0), (TPI_SET, TPI_FRAMES, PARAM, 0.0, 0, F - 1, 0),
                   (TPI_RAMP, TPI_FRAMES, CTL, 1000.0, 0, F, dur), (TPI_RAMP, TPI_FRAMES, PARAM, 1000.0, 0, F, dur)])
    time.sleep(lead / rate + dur / 1e6 + 0.15)
    n_dur = dur * rate / 1e6
    worst_c = worst_p = 0.0
    steps = 0
    for f0, n, c0, p0 in rec.block_starts(F, F + int(n_dur) + 2 * bs):
        x = min(max((f0 - F) / n_dur, 0.0), 1.0)
        expect = 1000.0 * x
        worst_c = max(worst_c, abs(c0 - expect))
        # param: one patch:Set at each block start (the block after the ramp's start on)
        if f0 > F + bs:
            worst_p = max(worst_p, abs(p0 - expect))
        steps += 1
    checks.check("RAMP: ctl at block starts on the line", steps > 5 and worst_c < 0.01,
                 f"{steps} blocks, worst {worst_c:.4f}")
    checks.check("RAMP: param at block starts on the line", steps > 5 and worst_p < 0.01,
                 f"worst {worst_p:.4f}")
    end_val = rec.value_at(0, F + int(n_dur) + 2 * bs)
    checks.check("RAMP: ends at its value", end_val == 1000.0, str(end_val))

    # 4. Echo: while param is automated no #CTR> for it; after RELEASE a plain "set" echoes
    t_mark = time.monotonic()
    time.sleep(0.2)
    echoes = [l for l in jalv.output_since(0) if l.startswith("#CTR> 1#param")]
    checks.check("no #CTR> echo of automated param", not echoes, str(echoes[:3]))
    F = rec.frame_now() + lead // 4
    area.write(0, [(TPI_RELEASE, TPI_FRAMES, PARAM, 0.0, 0, F, 0), (TPI_RELEASE, TPI_FRAMES, CTL, 0.0, 0, F, 0)])
    time.sleep(0.3)
    t_mark = time.monotonic()
    jalv.cmd("set 1 5.5")
    line = jalv.wait_line("#CTR> 1#param", since=t_mark)
    checks.check("plain set of a released property echoes #CTR>", line is not None and "=5.5" in line, str(line))
    t_mark = time.monotonic()
    jalv.cmd("set 0 7.25")
    time.sleep(0.2)
    checks.check("plain set of a released port reaches the plugin",
                 rec.first_frame(0, lambda x: x == 7.25) is not None)

    # 5. The command line front end: "at @F set", "ramp ... at", "release"
    F = rec.frame_now() + lead
    jalv.cmd(f"at @{F} set 0 42")
    jalv.cmd(f"ramp 1 -50 100000 at @{F}")
    time.sleep(lead / rate + 0.25)
    fc = rec.first_frame(0, lambda x: x == 42.0)
    blk = rec.block_of(F)
    checks.check("at @F set: ctl at its block's start", fc is not None and blk and fc == blk[0],
                 f"{fc} vs block {blk}")
    checks.check("ramp at @F: param reaches -50", rec.first_frame(1, lambda x: x == -50.0, after=F) is not None)
    jalv.cmd("release 0")
    jalv.cmd("release 1")
    time.sleep(0.1)

    # 6. Commands unchanged, and errors
    t_mark = time.monotonic()
    jalv.cmd("set 99 1")
    jalv.cmd("controls")
    time.sleep(0.3)
    out = jalv.output_since(t_mark)
    checks.check("set N out of range is an error", any("control index out of range" in l for l in out), str(out[:4]))
    checks.check("controls prints the controls", any(l.startswith("#CTR> 0#ctl=") for l in out) and
                 any(l.startswith("#CTR> 1#param=") for l in out), str(out[:6]))
    t_mark = time.monotonic()
    jalv.cmd("at x set 0 1")
    jalv.cmd("at +10 frobnicate 0")
    time.sleep(0.2)
    out = jalv.output_since(t_mark)
    checks.check("bad automation commands are errors", sum("error: automation" in l for l in out) == 2, str(out))

    # 7. Stats
    t_mark = time.monotonic()
    jalv.cmd("automation stats")
    line = jalv.wait_line("#AUT> stats", since=t_mark)
    summary["stats"] = line
    applied = area.ring(0, "applied")
    written = area.ring(0, "write_idx")
    checks.check("all records applied, none dropped", applied == written and area.ring(0, "dropped") == 0,
                 f"applied {applied} of {written}")
    checks.check("#AUT> stats", line is not None and f"s0={applied}/" in line, str(line))
    summary["late"] = area.ring(0, "late")

    rec.recording = False
    summary["xruns"] = rec.xruns
    if args.jackd_log:
        # jackd2 names the client that wasn't finished: this Python recorder's late cycles
        # (its callback runs Python code) are not jalv's
        with open(args.jackd_log, errors="replace") as f:
            log = f.read()
        jalv_xruns = log.count(f"XRun: client = {jalv.jack_name} ")
        summary["xruns_jalv"] = jalv_xruns
        summary["xruns_recorder"] = log.count(f"XRun: client = {rec.client.name} ")
        checks.check("no xruns caused by jalv", jalv_xruns == 0,
                     f"jalv {jalv_xruns}, recorder {summary['xruns_recorder']}, all {rec.xruns}")
    else:
        checks.check("no xruns", rec.xruns == 0, str(rec.xruns))
    jalv.stop()
    rc = jalv.proc.returncode
    checks.check("jalv exits cleanly", rc == 0, str(rc))
    rec.client.deactivate()
    rec.client.close()

    # 8. Without --automation-fd: no #AUT> ready, and stdin works as before
    jalv = Jalv(args.jalv, None, name="tpi-probe-plain")
    checks.check("no #AUT> without an area", not any(l.startswith("#AUT>") for l in jalv.start_output))
    t_mark = time.monotonic()
    jalv.cmd("set 0 3")
    jalv.cmd("controls")
    time.sleep(0.3)
    out = jalv.output_since(t_mark)
    checks.check("plain jalv: set and controls", any(l.startswith("#CTR> 0#ctl=3.0") for l in out), str(out[:3]))
    jalv.stop()

    # 9. The order port: a writer client stamping its own cycle's frames
    run_order(args, checks, summary)

    summary["checks"] = checks.results
    summary["ok"] = checks.ok
    return summary


def run_order(args, checks, summary):
    """--automation-order: the order port, and the latency of a same-cycle writer with and
    without its connection (stamped one period ahead without)"""
    area = Area()
    # (with --jack-metadata: the order port's signal-type, as the plugin's ports, only then)
    jalv = Jalv(args.jalv, area, name="tpi-probe-order", order=True, metadata=True)
    port = f"{jalv.jack_name}:automation_in"
    checks.check("#AUT> order line", f"#AUT> order {port}" in jalv.start_output,
                 str([l for l in jalv.start_output if l.startswith("#AUT>")]))
    rec = Recorder("tpi-e2e-order")
    writer = OrderWriter(area)
    ports = rec.client.get_ports(f"^{jalv.jack_name}:automation_in$")
    checks.check("automation_in is an audio input", len(ports) == 1 and ports[0].is_audio and ports[0].is_input,
                 str(ports))
    try:
        prop = jack.get_property(ports[0].uuid, "http://jackaudio.org/metadata/signal-type") if ports else None
    except Exception as e:
        prop = e
    checks.check("automation_in has signal-type order", prop is not None and not isinstance(prop, Exception)
                 and prop[0] == b"order", str(prop))
    rec.client.activate()
    writer.client.activate()
    rec.client.connect(f"{jalv.jack_name}:ctl_out", f"{rec.client.name}:ctl_in")
    bs = rec.client.blocksize
    order = {}
    for label, connected, delay in (("edge", True, 0), ("no_edge", False, bs)):
        if connected:
            writer.client.connect(f"{writer.client.name}:order_out", port)
        writer.delay = delay
        late0 = area.ring(1, "late")
        writer.active = True
        time.sleep(0.3)
        rec.cycles = []
        rec.recording = True
        time.sleep(args.order_seconds)
        rec.recording = False
        writer.active = False
        time.sleep(0.1)
        late = area.ring(1, "late") - late0
        hist = {}
        for f0, n, ctl, _ in rec.cycles:
            lat = ((f0 & 0xFFFFFF) - int(ctl[0])) % (1 << 24)
            hist[lat] = hist.get(lat, 0) + 1
        order[label] = {"blocks": len(rec.cycles), "latency_frames_histogram": hist, "late": late}
        expected = 0 if connected else bs
        checks.check(f"order port, {'connected' if connected else 'not connected (+1 period)'}: "
                     f"every block {expected} frames late, no late records",
                     hist and set(hist) == {expected} and late == 0, f"{hist}, late {late}")
        if connected:
            writer.client.disconnect(f"{writer.client.name}:order_out", port)
    summary["order"] = order
    for c in (writer.client, rec.client):
        c.deactivate()
        c.close()
    jalv.stop()
    checks.check("jalv with --automation-order exits cleanly", jalv.proc.returncode == 0, str(jalv.proc.returncode))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--jalv", default="jalv")
    parser.add_argument("--server", default=os.environ.get("TPI_SERVER", "unknown"),
                        help="a label for the summary (jackd2, pipewire-jack)")
    parser.add_argument("--repeat", type=int, default=10)
    parser.add_argument("--order-seconds", type=float, default=3.0,
                        help="recording time per order-port case")
    parser.add_argument("--jackd-log", help="jackd2's output: count the xruns jalv caused (not the recorder's)")
    parser.add_argument("--json", help="write the summary to this file")
    args = parser.parse_args()
    summary = run(args)
    if args.json:
        with open(args.json, "w") as f:
            json.dump(summary, f, indent=1)
    print(("PASS" if summary["ok"] else "FAIL") + f" ({args.server})", file=sys.stderr)
    sys.exit(0 if summary["ok"] else 1)


if __name__ == "__main__":
    main()
