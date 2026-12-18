#!/usr/bin/env python3
# Copyright 2026 Hannes Janetzek
# SPDX-License-Identifier: ISC

"""End-to-end test: many jalvs ending at once close their JACK clients in time.

A host replacing its plugins (zynthian loading a snapshot) sends SIGTERM to a dozen
jalvs at once. With JACK port metadata, jackd2 (1.9.22) sends every client a
notification for each port with properties that goes away, also clients that are
closing themselves and no longer read their notifications; their sockets fill and
jackd's server thread blocks until such a client dies. The jalvs then end by their
exit timeout (status 3) without their close finished, and the audio stalls.

Starts N jalvs with tpi-probe.lv2 (6 JACK ports, an audio and a CV kind), checks
that they set no port metadata by default (and do with --jack-metadata, unless
--skip-metadata-check), sends them all SIGTERM, and checks that all end with
status 0 within a second, and that a new JACK client can open and activate at once.
Needs a JACK server (jackd2: the problem doesn't show with pipewire-jack) and
JACK-Client (python3 -m jack).

  LV2_PATH=build/test python3 test/test_concurrent_close_e2e.py --jalv build/jalv

Exit status 0 if all checks pass.
"""

import argparse
import signal
import subprocess
import sys
import time

import jack


def start_jalv(path, name, extra=()):
    proc = subprocess.Popen([path, "-n", name, *extra, "urn:jalv-test:tpi-probe"],
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True, bufsize=1)
    output = []
    while True:
        line = proc.stdout.readline()
        if not line:
            raise RuntimeError(f"jalv {name} ended before its prompt:\n" + "".join(output))
        if line.strip() == ">":
            return proc
        output.append(line)


def port_properties(client, name):
    return sum(len(jack.get_properties(port.uuid)) for port in client.get_ports(name + ":"))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--jalv", default="build/jalv")
    parser.add_argument("-n", type=int, default=16, help="jalvs (default 16)")
    parser.add_argument("--skip-metadata-check", action="store_true")
    args = parser.parse_args()
    failed = []

    def check(what, ok, detail=""):
        print(f"{'ok  ' if ok else 'FAIL'} {what}{(': ' + detail) if detail and not ok else ''}")
        if not ok:
            failed.append(what)

    client = jack.Client("close-test", no_start_server=True)
    if not args.skip_metadata_check:
        proc = start_jalv(args.jalv, "close-test-meta", ["--jack-metadata"])
        check("--jack-metadata sets port metadata", port_properties(client, "close-test-meta") > 0)
        proc.stdin.close()
        proc.send_signal(signal.SIGTERM)
        proc.wait(timeout=10)

    procs = [start_jalv(args.jalv, f"close-test-{i:02d}") for i in range(args.n)]
    check("no port metadata by default", port_properties(client, "close-test-00") == 0)
    client.close()
    time.sleep(0.5)

    t = time.monotonic()
    for proc in procs:
        proc.stdin.close()
        proc.send_signal(signal.SIGTERM)
    statuses = []
    for proc in procs:
        try:
            statuses.append(proc.wait(timeout=10))
        except subprocess.TimeoutExpired:
            proc.kill()
            statuses.append(proc.wait())
    elapsed = time.monotonic() - t
    check(f"{args.n} jalvs ended with status 0", all(s == 0 for s in statuses), str(statuses))
    check(f"{args.n} jalvs ended within 1 s", elapsed < 1.0, f"{elapsed:.2f} s")

    t = time.monotonic()
    client = jack.Client("close-test-new", no_start_server=True)
    client.inports.register("in")
    client.activate()
    elapsed = time.monotonic() - t
    client.deactivate()
    client.close()
    check("a new client activates at once", elapsed < 0.5, f"{elapsed:.2f} s")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
