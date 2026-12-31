#!/usr/bin/env python3
"""Verify the required-process shutdown guard, without running Gazebo.

--unit-only: AST-extracted production callback with lightweight stubs.
Default: after the unit check, two bounded local ROS/Nav2 launches replacing
gzserver with a dummy process. Requires an actual ROS 2 Humble environment,
the built fleet_control package and a completed run directory. Run only on a
machine where all project simulations have already stopped. Never edits the
project's launch file, removes shared-memory files, or kills unrelated jobs.
"""
import argparse
import ast
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
GAZEBO_ARGV = (
    "'gzserver', '--verbose', '--seed', context.launch_configurations['seed'], "
    "'-s', 'libgazebo_ros_init.so', os.path.join(run, 'run.world'), "
    "'--ros-args', '--params-file', shared"
)

def unit_check(source):
    tree = ast.parse(source)
    factory, = [
        n for n in tree.body
        if isinstance(n, ast.FunctionDef) and n.name == "_required_exit_handler"
    ]
    class StubShutdown:
        def __init__(self, *, reason):
            self.reason = reason

    env = {"Shutdown": StubShutdown}
    exec(compile(ast.Module(body=[factory], type_ignores=[]),
                 "extracted production callback", "exec"), env)
    make = env["_required_exit_handler"]
    running = SimpleNamespace(is_shutdown=False)
    stopping = SimpleNamespace(is_shutdown=True)

    def verify(condition, message):
        if not condition:
            raise AssertionError(message)

    end = make()
    controller, navigation = end("R02 controller"), end("R04 navigation")
    first = controller(None, running)
    verify(len(first) == 1 and isinstance(first[0], StubShutdown)
           and first[0].reason == "R02 controller ended",
           "first required exit did not issue Shutdown")
    verify(navigation(None, running) == [],
           "second required exit while first shutdown event still queued")
    verify(controller(None, stopping) == [],
           "duplicate callback during teardown")
    end = make()
    verify(end("controller")(None, stopping) == [],
           "external shutdown must not issue another global Shutdown")
    first = end("map")(None, running)
    verify(len(first) == 1 and first[0].reason == "map ended",
           "factory state leaked or suppressed first real fault")
    print("PASS: guard unit check (stub Shutdown and LaunchContext only)")

def alive_group(pgid):
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    return True

def wait_group(pgid, timeout):
    deadline = time.monotonic() + timeout
    while alive_group(pgid) and time.monotonic() < deadline:
        time.sleep(0.1)
    return not alive_group(pgid)

def launch_case(mode, args, source, root, run, out, robots):
    if mode not in ("external_sigint", "required_exit"):
        raise ValueError(mode)
    marker = out / (mode + ".exit")
    log = out / (mode + ".log")
    launch_copy = out / (mode + ".launch.py")
    sentinel = (
        "import pathlib,signal,sys,time\n"
        "signal.signal(signal.SIGINT, lambda *_:sys.exit(0))\n"
        "signal.signal(signal.SIGTERM, lambda *_:sys.exit(0))\n"
        "while not pathlib.Path(sys.argv[1]).exists(): time.sleep(.05)\n"
    )
    root_decl = "os.path.dirname(os.path.dirname(os.path.abspath(__file__)))"
    if source.count(GAZEBO_ARGV) != 1 or source.count(root_decl) != 1:
        raise ValueError("unexpected fleet.launch.py; refusing to run any simulator")
    text = source.replace(root_decl, repr(str(root)), 1).replace(
        GAZEBO_ARGV, ", ".join(map(repr, [sys.executable, "-c", sentinel, str(marker)])), 1
    )
    if "'gzserver'" in text or '"gzserver"' in text:
        raise ValueError("gzserver command remained in test launch")
    launch_copy.write_text(text)
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain))
    started = time.monotonic()
    ready = False
    reason = None
    forced_cleanup = False
    trigger_sent = False
    with log.open("w") as stream:
        child = subprocess.Popen([
            "ros2", "launch", str(launch_copy), "run:=" + str(run),
            "sigterm_timeout:=5", "sigkill_timeout:=5"
        ], stdout=stream, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        try:
            deadline = time.monotonic() + args.ready_timeout
            while child.poll() is None and time.monotonic() < deadline:
                text = log.read_text(errors="replace")
                active = set(re.findall(
                    r"^\[([^]]+)\].*Managed nodes are active", text, re.MULTILINE))
                if len(active) >= len(robots) + 1:
                    ready = True
                    break
                time.sleep(0.2)
            if not ready:
                reason = "ROS fleet did not become active within bounded startup"
            elif child.poll() is not None:
                reason = "launch exited before trigger"
            else:
                if mode == "external_sigint":
                    child.send_signal(signal.SIGINT)
                else:
                    # Only this test's dummy process sees this private marker.
                    # Its normal required-process exit must initiate the fleet stop.
                    marker.touch(exist_ok=False)
                trigger_sent = True
                try:
                    child.wait(args.stop_timeout)
                except subprocess.TimeoutExpired:
                    reason = "launch did not exit after trigger within timeout"
        except KeyboardInterrupt:
            reason = "operator interrupted test"
        finally:
            # Do not let any unsuccessful test strand this process group.
            if child.poll() is None:
                forced_cleanup = True
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(10)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait(timeout=5)
            if not wait_group(child.pid, 2):
                forced_cleanup = True
                os.killpg(child.pid, signal.SIGKILL)
                wait_group(child.pid, 2)
    raw = log.read_text(errors="replace")
    started_names = set(re.findall(
        r"^\[INFO\] \[([^]]+)\]: process started with pid", raw, re.MULTILINE))
    clean_names = set(re.findall(
        r"^\[INFO\] \[([^]]+)\]: process has finished cleanly", raw, re.MULTILINE))
    expected = 3 + 2*len(robots)  # dummy + map + lifecycle manager + controller/container pairs
    errors = raw.count("Caught exception in launch")
    adapter_errors = raw.count("Cannot shutdown a ROS adapter that is not running")
    fatal = bool(re.search(r"process has died|Traceback \(most recent call last\)|"
                           r"segmentation fault|sending signal 'SIGKILL'", raw, re.I))
    result = {
        "mode": mode, "ready": ready, "trigger_sent": trigger_sent,
        "launch_returncode": child.returncode,
        "required_process_count": expected,
        "started_names": sorted(started_names), "clean_names": sorted(clean_names),
        "launch_exceptions": errors, "duplicate_adapter_exceptions": adapter_errors,
        "fatal_log": fatal, "forced_cleanup": forced_cleanup,
        "process_group_gone": not alive_group(child.pid),
        "reason": reason, "wall_s": round(time.monotonic()-started, 2),
        "log": str(log)
    }
    ok = (
        ready and trigger_sent and child.returncode == 0 and
        len(started_names) == expected and started_names == clean_names and
        not errors and not adapter_errors and not fatal and not forced_cleanup
        and result["process_group_gone"] and reason is None
    )
    result["result"] = "PASS" if ok else "FAIL"
    print(f"{result['result']}: {mode}; {len(clean_names)}/{expected} clean exits; "
          f"launch exceptions {errors}; {result['wall_s']}s; log {log}")
    return result

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--launch", type=Path, default=ROOT/"launch/fleet.launch.py")
    parser.add_argument("--unit-only", action="store_true")
    parser.add_argument("--project-root", type=Path, default=ROOT)
    parser.add_argument("--run", type=Path)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--domain", type=int, default=97)
    parser.add_argument("--ready-timeout", type=float, default=40)
    parser.add_argument("--stop-timeout", type=float, default=25)
    args = parser.parse_args()
    source = args.launch.read_text()
    unit_check(source)
    if args.unit_only:
        return 0
    if not args.run or not args.out:
        parser.error("--run and --out are required for native ROS tests")
    if not (1 <= args.ready_timeout <= 60 and 1 <= args.stop_timeout <= 30):
        parser.error("timeouts must remain bounded (ready 1..60s; stop 1..30s)")
    if subprocess.run(["pgrep", "-x", "gzserver"], stdout=subprocess.DEVNULL).returncode == 0:
        parser.error("Gazebo is active; stop all simulations before testing shutdown")
    run, out = args.run.resolve(), args.out.resolve()
    robots = sorted(p.stem for p in run.glob("R*.yaml") if re.fullmatch(r"R\d\d", p.stem))
    if not (run/"controllers.json").is_file() or not (1 <= len(robots) <= 8):
        parser.error("need an existing completed run folder with controllers.json and robot YAMLs")
    out.mkdir(parents=True, exist_ok=False)
    result = {
        "unit_only": False, "source_sha256": hashlib.sha256(source.encode()).hexdigest(),
        "ros_domain": args.domain, "robots": robots, "gazebo_started": False,
        "cases": []
    }
    for mode in ("external_sigint", "required_exit"):
        case = launch_case(mode, args, source, args.project_root.resolve(), run, out, robots)
        result["cases"].append(case)
        # Fail fast. No second launch if first did not shut down cleanly.
        if case["result"] != "PASS":
            break
    result["result"] = ("PASS" if len(result["cases"]) == 2 and
                       all(x["result"] == "PASS" for x in result["cases"]) else "FAIL")
    (out/"shutdown_regression.json").write_text(json.dumps(result, indent=2) + "\n")
    print(result["result"], out/"shutdown_regression.json")
    return int(result["result"] != "PASS")

if __name__ == "__main__":
    raise SystemExit(main())
