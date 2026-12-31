#!/usr/bin/env python3
"""Tests the one launch command the way a user runs it: from an empty shell environment, with the Gazebo window. Needs a desktop. Takes about 12 minutes.
1. Default command, whole demo to the end, then Ctrl-C.   2. Again; the start is made to fail once and has to be repeated by the launcher itself; then the window is closed while robots are driving.
After each: the launcher has to be gone, and nothing it started may be left. Writes results/launcher.json.
usage: check_launcher.py [--short] [--film NAME]      --film: the first start also records the film of the whole demo, into results/NAME"""
import ctypes
import json
import os
import re
import signal
import subprocess
import sys
import time
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); CMD = '~/warehouse_fleet_phase6_1/scripts/launch.sh --dashboard'; checks = {}


def left():
    """Processes that carry this project's FLEET marker in their environment (set by env.sh, inherited by everything it starts)."""
    out = []
    for p in filter(str.isdigit, os.listdir('/proc')):
        try:
            if {f'FLEET={ROOT}'.encode(), f'FLEET={ROOT}/.frozen'.encode()} & set(open(f'/proc/{p}/environ', 'rb').read().split(b'\0')):
                out.append(f"{p} {open(f'/proc/{p}/comm').read().strip()}")
        except OSError:
            pass
    return out


def window():
    """X id of the largest visible Gazebo window."""
    tree = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True, text=True).stdout; best = (0, None)
    for m in re.finditer(r'(0x[0-9a-f]+) "Gazebo".*?(\d+)x(\d+)\+', tree):
        info = subprocess.run(['xwininfo', '-id', m[1]], capture_output=True, text=True).stdout
        if 'IsViewable' in info:
            best = max(best, (int(m[2])*int(m[3]), m[1]))
    return best[1]


def close(xid):
    """The message a window manager sends when the user clicks the X."""
    x = ctypes.cdll.LoadLibrary('libX11.so.6'); x.XOpenDisplay.restype = ctypes.c_void_p; x.XInternAtom.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]; x.XInternAtom.restype = ctypes.c_ulong
    x.XSendEvent.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_long, ctypes.c_void_p]; x.XFlush.argtypes = [ctypes.c_void_p]

    class Msg(ctypes.Structure):
        _fields_ = [('type', ctypes.c_int), ('serial', ctypes.c_ulong), ('send_event', ctypes.c_int), ('display', ctypes.c_void_p), ('window', ctypes.c_ulong), ('message_type', ctypes.c_ulong), ('format', ctypes.c_int), ('data', ctypes.c_long*5), ('pad', ctypes.c_long*12)]
    d = x.XOpenDisplay(None); m = Msg(type=33, send_event=1, display=d, window=int(xid, 16), message_type=x.XInternAtom(d, b'WM_PROTOCOLS', 0), format=32); m.data[0] = x.XInternAtom(d, b'WM_DELETE_WINDOW', 0); x.XSendEvent(d, int(xid, 16), 0, 0, ctypes.byref(m)); x.XFlush(d)


def start(name, extra=''):
    """The launch command in a fresh login-like shell: no ROS sourced, nothing inherited but the desktop session."""
    log = open(f'{ROOT}/logs/{name}.log', 'w'); env = [f'{k}={os.environ[k]}' for k in ('HOME', 'USER', 'DISPLAY', 'XAUTHORITY') if k in os.environ]
    return subprocess.Popen(['env', '-i', *env, 'TERM=xterm', 'PATH=/usr/local/bin:/usr/bin:/bin', 'bash', '-c', 'exec '+CMD+extra], stdout=log, stderr=log, start_new_session=True), log.name


def board():
    """Does the live dashboard answer, does it know eight robots, and is the page with the decision cards there?"""
    try:
        return len(json.load(urllib.request.urlopen('http://127.0.0.1:8090/data', timeout=3))['robots']) == 8 and b'Fleet hub' in urllib.request.urlopen('http://127.0.0.1:8090/', timeout=3).read() and b'Every decision stays' in urllib.request.urlopen('http://127.0.0.1:8090/auctions', timeout=3).read()
    except OSError:
        return False


def wait_for(word, log, p, limit):
    end = time.time()+limit
    while time.time() < end and p.poll() is None:
        if word in open(log).read():
            return True
        time.sleep(.5)
    return False


def gone(p, log, limit=30):
    t = time.time()
    try:
        p.wait(limit)
    except subprocess.TimeoutExpired:
        return f'FAIL: launcher still running after {limit} s'
    took = time.time()-t; time.sleep(1); rest = left(); run = re.findall(r'results in (\S+)', open(log).read())[-1]; ros = open(run+'/launch.log', errors='replace').read(); died = re.findall(r'\[([\w.-]+)\]: process has died .*?exit code (-?\d+)', ros)
    return f"{'FAIL' if rest or died else 'PASS'}: exited after {took:.0f} s, left running: {rest or 'nothing'}, {ros.count('finished cleanly')} ROS processes ended normally, crashed or killed: {died or 'none'}"


if __name__ == '__main__':
    assert not left(), f'already running: {left()}'
    film = f' --film --name {sys.argv[sys.argv.index("--film")+1]}' if '--film' in sys.argv else ''; p, log = start('launcher_1', film); checks['starts from an empty shell, robots ready'] = 'PASS' if wait_for('READY', log, p, 400) else 'FAIL'; xid = window(); checks['Gazebo window visible'] = 'PASS' if xid else 'FAIL'; time.sleep(25); checks['live dashboard and auction page answer'] = 'PASS' if board() else 'FAIL'
    if xid:
        subprocess.run(['gst-launch-1.0', '-q', 'ximagesrc', f'xid={xid}', 'num-buffers=1', '!', 'videoconvert', '!', 'pngenc', '!', 'filesink', f'location={ROOT}/results/launcher_window.png'], timeout=20)
    done = wait_for('finished; close', log, p, 2400); score = re.search(r'^(PASS|FAIL).*', open(log).read(), re.M); checks['whole demo runs with the window open'] = score[0] if done and score else 'FAIL: did not finish'; demo = re.findall(r'results in (\S+)', open(log).read())
    os.killpg(p.pid, signal.SIGINT); checks['Ctrl-C'] = gone(p, log); checks['dashboard gone too'] = 'FAIL' if board() else 'PASS'
    if '--short' not in sys.argv:
        p, log = start('launcher_2'); wait_for('results in', log, p, 60); ros = re.findall(r'results in (\S+)', open(log).read())[-1]+'/launch.log'; end = time.time()+20
        while time.time() < end and 'starting again' not in open(log).read() and os.path.exists(ros):      # what ROS writes when a robot will never come up
            open(ros, 'a').write('\ntest: failed to send response to /R01/nav/_container/load_node (timeout)\n'); time.sleep(.1)
        again = wait_for('starting again', log, p, 30); ready = wait_for('READY', log, p, 400); checks['a robot does not come up: starts again by itself'] = 'PASS' if again and ready else 'FAIL'; time.sleep(20); xid = window(); checks['window closed while robots drive'] = 'FAIL: no window'
        if ready and xid:
            close(xid); checks['window closed while robots drive'] = gone(p, log)
        else:
            os.killpg(p.pid, signal.SIGINT); gone(p, log)
    bad = [k for k, v in checks.items() if not v.startswith('PASS')]; json.dump({'result': 'FAIL' if bad else 'PASS', 'command': CMD, 'first_start_also_with': film.strip(), 'run': demo and os.path.relpath(demo[-1], ROOT+'/results'), 'checks': checks}, open(ROOT+'/results/launcher.json', 'w'), indent=1); print(json.dumps(checks, indent=1)); sys.exit(bool(bad))
