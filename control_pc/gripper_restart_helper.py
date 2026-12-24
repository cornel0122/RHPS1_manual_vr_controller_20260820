#!/usr/bin/env python3
"""Control PC: restart one Sake2 gripper driver when the RViz Avatar/Experiment button asks for it.

The controller (same PC) writes a request file {"id", "side", "time"}; this helper runs
``bash <sake script> <mode> <side>`` once per new request and writes a status file
{"helper_time", "helper_mode", "id", "side", "state", "message"} that the RViz panel shows.
state: running -> ok | error | ignored. The status file is also refreshed every second as a heartbeat.

Run it as root (the sake script kills/starts the driver with sudo), see run_gripper_restart_helper.
Standard library only, Python >= 3.6.
"""

import argparse
import json
import os
import signal
import subprocess
import sys
import time

SIDES = ("left", "right")
MODES = ("leash", "sleep", "full", "orig")


def default_script():
    user = os.environ.get("SUDO_USER") or ""
    home = os.path.expanduser("~" + user) if user else os.path.expanduser("~")
    return os.path.join(home, "sake_patch", "v4", "sake_v4.sh")


def read_json(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def write_json(path, data):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(data, f)
        f.write("\n")
    os.chmod(tmp, 0o644)
    os.replace(tmp, path)


def log(logfile, text):
    line = "{} {}".format(time.strftime("%F %T"), text)
    print(line, flush=True)
    if logfile:
        try:
            with open(logfile, "a") as f:
                f.write(line + "\n")
        except OSError:
            pass


def summarize(output, ok):
    lines = [l.strip() for l in output.splitlines() if l.strip()]
    if ok:
        for l in reversed(lines):
            if "running pid" in l or "dry run" in l:
                return l
    else:
        for l in reversed(lines):
            if "ERROR" in l:
                return l
    return lines[-1] if lines else ""


class Helper:
    def __init__(self, args):
        self.args = args
        self.status = {"id": "", "side": "", "state": "", "message": "helper started"}
        self.seen_id = None
        self.stop = False

    def write_status(self):
        data = dict(self.status)
        data["helper_time"] = time.time()
        data["helper_mode"] = self.args.mode + (" (dry run)" if self.args.dry_run else "")
        data["helper_pid"] = os.getpid()
        try:
            write_json(self.args.status_file, data)
        except OSError as e:
            log(self.args.log, "cannot write {}: {}".format(self.args.status_file, e))

    def set_state(self, req_id, side, state, message):
        self.status = {"id": req_id, "side": side, "state": state, "message": message,
                       "finished_time": time.time() if state != "running" else 0.0}
        self.write_status()
        log(self.args.log, "[{}] {} {}: {}".format(req_id, side, state, message))

    def run_restart(self, req_id, side):
        cmd = ["bash", self.args.script, self.args.mode, side]
        env = dict(os.environ)
        if self.args.dry_run:
            env["DRY"] = "1"
        if self.args.leash is not None:
            env["LEASH"] = str(self.args.leash)
        self.set_state(req_id, side, "running", " ".join(cmd))
        start = time.time()
        try:
            # The sake script asks "Gripper(s) empty, someone at the e-stop?": the double press in RViz is that answer.
            proc = subprocess.run(cmd, input="y\n", stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                  universal_newlines=True, env=env, timeout=self.args.timeout)
        except subprocess.TimeoutExpired as e:
            out = e.output or ""
            if isinstance(out, bytes):
                out = out.decode(errors="replace")
            self.print_output(out)
            self.set_state(req_id, side, "error", "timed out after {:.0f} s (check {} status)".format(
                self.args.timeout, self.args.script))
            return
        except OSError as e:
            self.set_state(req_id, side, "error", str(e))
            return
        self.print_output(proc.stdout)
        ok = proc.returncode == 0
        message = summarize(proc.stdout, ok)
        message = "{} ({:.1f} s)".format(message, time.time() - start)
        self.set_state(req_id, side, "ok" if ok else "error",
                       message if ok else "exit {}: {}".format(proc.returncode, message))

    def print_output(self, out):
        for l in (out or "").splitlines():
            log(self.args.log, "    | " + l)

    def handle(self, req):
        req_id = str(req.get("id", ""))
        if not req_id or req_id == self.seen_id:
            return
        self.seen_id = req_id
        side = req.get("side")
        try:
            age = time.time() - float(req.get("time", 0.0))
        except (TypeError, ValueError):
            age = float("inf")
        if side not in SIDES:
            self.set_state(req_id, str(side), "ignored", "unknown side")
        elif age > self.args.max_age or age < -5.0:
            self.set_state(req_id, side, "ignored", "request is {:.0f} s old".format(age))
        else:
            self.run_restart(req_id, side)

    def loop(self):
        a = self.args
        old = read_json(a.request_file)
        if isinstance(old, dict):
            # Never act on a request left over from before this helper started.
            self.seen_id = str(old.get("id", ""))
        log(a.log, "gripper restart helper: pid {}, uid {}, mode {}{}, script {}".format(
            os.getpid(), os.getuid(), a.mode, " DRY RUN" if a.dry_run else "", a.script))
        log(a.log, "  request {}  status {}  log {}".format(a.request_file, a.status_file, a.log))
        if not os.path.isfile(a.script):
            log(a.log, "WARNING: {} not found; requests will fail".format(a.script))
        if os.getuid() != 0 and not a.dry_run:
            log(a.log, "WARNING: not root; the sake script's sudo may ask for a password and time out")
        self.write_status()
        last_beat = time.time()
        while not self.stop:
            req = read_json(a.request_file)
            if isinstance(req, dict):
                self.handle(req)
            if time.time() - last_beat >= 1.0:
                self.write_status()
                last_beat = time.time()
            time.sleep(a.poll)
        self.status = dict(self.status, message="helper stopped")
        try:
            os.remove(a.status_file)
        except OSError:
            pass
        log(a.log, "gripper restart helper stopped")


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--script", default=default_script(), help="sake driver script (default %(default)s)")
    p.add_argument("--mode", choices=MODES, default="leash", help="sake script mode (default %(default)s)")
    p.add_argument("--leash", type=int, default=None, help="LEASH value for the script (default: script default)")
    p.add_argument("--dry-run", action="store_true", help="DRY=1: the script only prints the kill/start commands")
    p.add_argument("--request-file", default="/tmp/ana_gripper_restart_request.json")
    p.add_argument("--status-file", default="/tmp/ana_gripper_restart_status.json")
    p.add_argument("--log", default="/tmp/ana_gripper_restart_helper.log")
    p.add_argument("--max-age", type=float, default=10.0, help="ignore requests older than this [s]")
    p.add_argument("--timeout", type=float, default=60.0, help="script timeout [s]")
    p.add_argument("--poll", type=float, default=0.2)
    args = p.parse_args()
    helper = Helper(args)

    def on_signal(*_):
        helper.stop = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    helper.loop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
