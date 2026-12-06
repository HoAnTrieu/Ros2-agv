#!/usr/bin/env bash
# One entrypoint: restart only the mobile gateway + its managed SLAM stack.
# Python is embedded so deployment remains a single .sh file (standard library only).
set -e
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec python3 - "$DIR" <<'PYTHON'
import http.cookiejar
import json
import os
from pathlib import Path
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request

BASE = 'http://127.0.0.1:8001/api/mobile/'


def require_tools():
    for tool in ('tmux', 'bash', 'python3'):
        if not shutil.which(tool):
            raise RuntimeError('Thieu chuong trinh: ' + tool)
    if os.geteuid() == 0:
        raise RuntimeError('Chay bang user thuong, khong dung sudo/root.')


def tmux(*args, check=True):
    return subprocess.run(['tmux', *args], check=check, capture_output=True,
                          text=True, timeout=8)


def session_exists(name):
    return tmux('has-session', '-t', '=' + name, check=False).returncode == 0


def request(client, path, data=None):
    body = None if data is None else json.dumps(data).encode()
    req = urllib.request.Request(BASE + path, data=body, headers={
        'Content-Type': 'application/json', 'Origin': 'http://127.0.0.1:8001'})
    try:
        with client.open(req, timeout=6) as response:
            return json.load(response)
    except urllib.error.HTTPError as error:
        raise RuntimeError('API %s: HTTP %s %s' % (
            path, error.code, error.read(2048).decode(errors='replace'))) from None


def new_client():
    return urllib.request.build_opener(
        urllib.request.ProxyHandler({}),
        urllib.request.HTTPCookieProcessor(http.cookiejar.CookieJar()))


def gateway_responding():
    try:
        return isinstance(request(new_client(), 'status'), dict)
    except (OSError, ValueError, RuntimeError):
        return False


def authenticate():
    pin = (Path.home() / '.config/agv-mobile/pin').read_text().strip()
    client = new_client()
    request(client, 'login', {'pin': pin})
    return client


def proc_identity(pid):
    try:
        fields = Path('/proc/%s/stat' % pid).read_text().rsplit(')', 1)[1].split()
        return None if fields[0] == 'Z' else (int(fields[1]), fields[19])
    except (OSError, IndexError, ValueError):
        return None


def stop_session(name):
    if not session_exists(name):
        return
    roots = {int(p) for p in tmux('list-panes', '-s', '-t', '=' + name,
                                 '-F', '#{pane_pid}').stdout.split()}
    identities = {int(p.name): proc_identity(int(p.name))
                  for p in Path('/proc').iterdir() if p.name.isdigit()}
    owned = set(roots)
    while True:
        children = {pid for pid, info in identities.items() if info and info[0] in owned}
        if children <= owned:
            break
        owned |= children
    # Signal only the captured descendants, never a broad process-name match.
    for pid in sorted(owned - roots) + sorted(roots):
        if identities.get(pid) and proc_identity(pid) == identities[pid]:
            try:
                os.kill(pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        alive = [pid for pid in owned if identities.get(pid)
                 and proc_identity(pid) == identities[pid]]
        if not alive:
            if session_exists(name):
                tmux('kill-session', '-t', '=' + name)
            return
        time.sleep(.2)
    raise RuntimeError('Tien trinh cu chua dung: %s. Khong khoi dong ban thu hai.' % alive)


def assert_port_free():
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        with socket.socket() as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                sock.bind(('0.0.0.0', 8001))
                return
            except OSError:
                pass
        time.sleep(.25)
    raise RuntimeError('Cong 8001 dang bi chiem; khong tu y tat dich vu la.')


def start_gateway(directory):
    # A subshell closes the orchestration lock FD before starting long-lived tmux.
    command = ('cd %s && MOBILE_TELEOP_DRY_RUN=0 bash ./start_mobile_teleop.sh >> %s 2>&1'
               % (shlex.quote(str(directory)), shlex.quote(str(directory / 'mobile_web.log'))))
    tmux('new-session', '-d', '-s', 'mobile_gateway', '-c', str(directory),
         'bash', '-lc', command)


def wait_gateway():
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        if gateway_responding():
            return
        if not session_exists('mobile_gateway'):
            break
        time.sleep(.5)
    raise RuntimeError('Web chua san sang; xem mobile_web.log.')


def wait_ready(client):
    deadline = time.monotonic() + 75
    while time.monotonic() < deadline:
        status = request(client, 'status')
        if not status.get('stopped', False):
            request(client, 'stop', {})
            raise RuntimeError('Trang thai STOP bi thay doi; da gui STOP lai.')
        if status.get('stack_ready') and status.get('mode') == 'mapping':
            return True
        time.sleep(.5)
    return False


def run(directory):
    require_tools()
    if not (directory / 'start_mobile_teleop.sh').is_file():
        raise RuntimeError('Dat script canh start_mobile_teleop.sh trong thu muc robot.')
    managed = session_exists('mobile_gateway')
    responding = gateway_responding()
    if responding and not managed:
        raise RuntimeError('Web khong thuoc session mobile_gateway; khong tu y tat.')
    if responding:
        print('[1/4] Gui STOP cho gateway cu...', flush=True)
        request(authenticate(), 'stop', {})
        # Give the existing zero publisher several cycles before stopping ROS.
        time.sleep(.5)
    print('[2/4] Dung stack va gateway cu (neu co)...', flush=True)
    stop_session('agv_mobile')
    stop_session('mobile_gateway')
    assert_port_free()
    print('[3/4] Khoi dong web...', flush=True)
    start_gateway(directory)
    wait_gateway()
    client = authenticate()
    request(client, 'stop', {})
    lease = request(client, 'lease', {})
    if not lease.get('owned'):
        raise RuntimeError('Client khac dang giu quyen. Robot van STOP; hay chay lai.')
    print('[4/4] Khoi dong SLAM, cho fresh odom...', flush=True)
    try:
        request(client, 'mode', {'mode': 'mapping'})
        if not wait_ready(client):
            raise RuntimeError('SLAM chua ready sau 75s. Robot van STOP; xem log/status.')
    finally:
        request(client, 'stop', {})
    print('SAN SANG - STOP. http://<PI-LAN-IP>:8001/')
    print('PIN: cat ~/.config/agv-mobile/pin')
    print('Tren dien thoai: dang nhap, Chiem quyen, kiem tra neutral, tu bam MO KHOA.')
    print('Map da luu duoc giu nguyen. Phien SLAM chua luu truoc restart khong duoc giu.')


if __name__ == '__main__':
    import fcntl
    directory = Path(sys.argv[1]).resolve()
    config = Path.home() / '.config/agv-mobile'
    config.mkdir(mode=0o700, parents=True, exist_ok=True)
    try:
        with (config / 'mapping-launcher.lock').open('w') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError('Mot lan khoi dong khac dang chay.') from None
            run(directory)
    except (Exception, KeyboardInterrupt) as error:
        print('LOI: %s' % error, file=sys.stderr)
        print('Log: tail -n 80 %s/mobile_web.log' % directory, file=sys.stderr)
        sys.exit(1)
PYTHON
