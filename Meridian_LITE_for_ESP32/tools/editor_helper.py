#!/usr/bin/env python3
# Build helper for meridian_config_editor.html
#  - A browser cannot run commands, so the editor asks this helper to run "pio run"
#  - Listens on 127.0.0.1 only and accepts requests from the editor (file://, Origin "null") only.
#    Origin "null" can also come from any web site (sandboxed iframe), so every request must carry the
#    per-launch token (?token=<hex>) that the helper writes to Meridian_LITE_for_ESP32/.helper_token.js:
#    only a page that can read this folder (the editor / console opened from it) knows it.
#    A page of another copy of Meridian_LITE that sends a wrong token gets the token written into its own
#    Meridian_LITE_for_ESP32 folder (the page loads it again and retries), so one helper serves every copy
#  - Also relays UDP for meridian_console_lite.html (WebSocket /udp), which a browser cannot use itself:
#    WebSocket /udp <-> UDP (receives on PC_RECV_PORT, sends to BOARD_RECV_PORT of the board)
#  - And Valkey (Windows: Garnet) for its "-> Valkey" / "<- Valkey" (WebSocket /valkey <-> TCP 127.0.0.1:VALKEY_PORT),
#    the same server and keys as Meridian_console.py; it also starts / stops that server
#  - Started by the PlatformIO task "Open Config Editor" / "Open Console", by hand (python3 tools/editor_helper.py),
#    or from the editor through the meridian-helper:// link. Register the link once with:
#      python3 tools/editor_helper.py --register      (remove it with --unregister)
#  - Builds the project next to the editor that asks (any copy of Meridian_LITE), so a copy distributed
#    without .pio works too: the first "pio run" downloads the libraries and creates .pio
#  - Exits by itself when the editor has not been seen for a while
#  - PC-specific absolute paths are kept in .env next to meridian_config_editor.html (see .env.example):
#      PLATFORMIO_CORE_DIR  folder of PlatformIO (default ~/.platformio)
#    The helper writes .env when the editor saves config.h and there is none yet

import argparse
import base64
import errno
import hashlib
import hmac
import ipaddress
import json
import os
import plistlib
import re
import secrets
import shlex
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError
from urllib.parse import parse_qs, urlencode, urlparse
from urllib.request import urlopen

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mrd_keys  # noqa: E402  (tools/mrd_keys.py: keys.h from keys.h.example)

PORT = 22230                 # must match HELPER_URL in meridian_config_editor.html
IDLE_EXIT_SEC = 15 * 60      # the editor pings every minute while it is open
ANSI_ESCAPE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
SCHEME = "meridian-helper"   # the editor opens meridian-helper://start to launch this helper
APP_NAME = "Meridian Editor Helper"
HELPER_PROJECT = Path(__file__).resolve().parent.parent  # Meridian_LITE_for_ESP32 of this helper
MSG_BUFF = 180                         # bytes of Meridim90 (90 x int16)
PC_RECV_PORT = 22222     # the board sends to this port of the PC (UDP_SEND_PORT in keys.h, same as Meridian_console)
BOARD_RECV_PORT = 22224  # the PC sends to this port of the board (UDP_RECV_PORT in keys.h)
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"  # RFC 6455
ENV_FILE_NAME = ".env"                 # next to meridian_config_editor.html
CORE_DIR_KEY = "PLATFORMIO_CORE_DIR"   # same name as the environment variable of PlatformIO
TOKEN_FILE_NAME = ".helper_token.js"   # in HELPER_PROJECT; the pages load it with <script src=...> (gitignored)
TOKEN_RE = re.compile(r'window\.MERIDIAN_HELPER_TOKEN\s*=\s*"([0-9a-f]+)"')
WS_MAX_PAYLOAD = 4096                  # largest WebSocket message accepted from the browser (Meridim90: 180)
BOARD_SWITCH_SEC = 2.0                 # the UDP relay follows another source only after the current one is silent
# The board is on the LAN: the UDP relay talks only to these IPv4 networks (private, link-local, loopback)
BOARD_NETWORKS = [ipaddress.ip_network(n) for n in
                  ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16", "169.254.0.0/16", "127.0.0.0/8")]
# Valkey of Meridian_console.py (REDIS_HOST / REDIS_PORT). Windows has no Valkey: Garnet (Valkey compatible) instead
VALKEY_HOST = "127.0.0.1"
VALKEY_PORT = 6379
VALKEY_WORDS = 90                      # a key holds a hash "0".."89" (Meridim90 / 100, the checksum as is)
VALKEY_KEY_MAX = 200                   # longest key name accepted from the page
VALKEY_RETRY_SEC = 1.0                 # a server that is off is tried again only after this (not at every frame)
GARNET_EXE = "GarnetServer.exe"
GARNET_WINGET_ID = "Microsoft.Garnet.DN8"


# ---- Per-launch token (the pages read it from .helper_token.js) ----

def token_path(project=HELPER_PROJECT):
    return project / TOKEN_FILE_NAME


def write_token_file(token, project=HELPER_PROJECT):
    # Atomic: a page never loads a half-written file
    path = token_path(project)
    fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=TOKEN_FILE_NAME + ".", suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as f:
            f.write(f'window.MERIDIAN_HELPER_TOKEN = "{token}";\n')
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def read_token_file(project=HELPER_PROJECT):
    try:
        match = TOKEN_RE.search(token_path(project).read_text(encoding="utf-8"))
    except OSError:
        return ""
    return match.group(1) if match else ""


def remove_token_file(token, project=HELPER_PROJECT):
    # Best effort; only our own token (a newer helper of this folder may have written its own)
    if read_token_file(project) == token:
        try:
            token_path(project).unlink()
        except OSError:
            pass


def share_token(server, query):
    # A page of another Meridian_LITE copy sent a wrong token: write our token next to that copy, so that the
    # page loads it and retries (it does so once after a 403 "token"). Only real Meridian_LITE folders
    # (project_from_query), so the token still reaches only pages that can read such a folder
    project = project_from_query(query, None)
    if project is None or read_token_file(project) == server.token:
        return
    try:
        write_token_file(server.token, project)
    except OSError:
        return  # e.g. a read-only folder: the page shows that another folder's helper is running
    with server.lock:
        server.token_projects.add(project)


# ---- .env: PC-specific absolute paths ----

def env_file(project):
    return project.parent / ENV_FILE_NAME


def read_env_file(path):
    # KEY=VALUE lines; blank lines and comments (#) are skipped
    values = {}
    try:
        lines = path.read_text(encoding="utf-8").splitlines()
    except OSError:
        return values
    for line in lines:
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        values[key.strip()] = value.strip().strip('"').strip("'")
    return values


def env_core_dir():
    # PlatformIO folder written in .env of this helper's copy, or None
    value = read_env_file(env_file(HELPER_PROJECT)).get(CORE_DIR_KEY)
    return Path(value).expanduser() if value else None


def platformio_core_dir():
    # .env, then the environment variable, then the default folder of PlatformIO
    value = env_core_dir() or os.environ.get(CORE_DIR_KEY)
    return Path(value).expanduser() if value else Path.home() / ".platformio"


def pio_environ():
    # Environment of "pio run": PlatformIO uses the folder of .env too
    environ = {**os.environ, "PYTHONIOENCODING": "utf-8"}
    core_dir = env_core_dir()
    if core_dir:
        environ[CORE_DIR_KEY] = str(core_dir)
    return environ


def query_core_dir(pio):
    # Asked to PlatformIO itself, so that a pio found on PATH reports its own folder too
    if not pio:
        return None
    try:
        result = subprocess.run(
            pio + ["system", "info", "--json-output"], capture_output=True, text=True, timeout=60,
            env=pio_environ(), creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0)
        return json.loads(result.stdout)["core_dir"]["value"]
    except (OSError, ValueError, KeyError, subprocess.SubprocessError):
        return None


def write_env_file(project, pio):
    # Asked by the editor after Save Config; an existing .env is kept as it is
    path = env_file(project)
    if path.exists():
        return {"written": False, "path": str(path)}
    core_dir = query_core_dir(pio)
    if not core_dir:
        return {"written": False, "error": "PlatformIO was not found"}
    path.write_text("# PC-specific paths for Meridian_LITE. Not shared (see .env.example)\n"
                    "# Written by tools/editor_helper.py when the config editor saved config.h\n"
                    f"{CORE_DIR_KEY}={core_dir}\n", encoding="utf-8")
    return {"written": True, "path": str(path)}


def find_pio(python):
    # Command prefix that runs PlatformIO, or None.
    # The Python of PlatformIO runs "python -m platformio" without any PATH setup
    core_python = platformio_python()
    if core_python:
        return [str(core_python), "-m", "platformio"]
    if python:
        return [python, "-m", "platformio"]
    for name in ("pio", "platformio"):
        found = shutil.which(name)
        if found:
            return [found]
    return None


def project_from_query(query, default):
    # The editor sends the folder of its project, e.g. /Users/me/Meridian_LITE/Meridian_LITE_for_ESP32
    # (on Windows /C:/Users/... from the file:// URL). Only a Meridian_LITE project is accepted, because
    # "pio run" executes the Python scripts of the project (extra_scripts)
    value = parse_qs(query).get("project", [""])[0]
    if not value:
        return default
    if re.match(r"^/[A-Za-z]:", value):
        value = value[1:]
    # A network path (\\host\share, //host/share, \\?\UNC\...) is refused before it is touched: checking it would
    # already make Windows connect to that host (and send the user's credentials)
    if value.startswith(("\\\\", "//", "\\/", "/\\")):
        return None
    try:
        project = Path(value).resolve()
    except (OSError, ValueError):
        return None
    meridian = ((project / "platformio.ini").is_file() and (project / "tools" / "editor_helper.py").is_file()
                and (project.parent / "meridian_config_editor.html").is_file())
    return project if meridian else None


def built_envs(project):
    return [env for env in read_envs(project) if (project / ".pio" / "build" / env / "firmware.bin").is_file()]


def read_firmware(project, env):
    # The build written by the editor, so that the editor does not have to ask for the project folder.
    # mtimes are in ms (JavaScript time); the editor warns when config.h / keys.h are newer than the build
    build = project / ".pio" / "build" / env
    try:
        parts = {name: base64.b64encode((build / f"{name}.bin").read_bytes()).decode("ascii")
                 for name in ("bootloader", "partitions", "firmware")}
        built_at = (build / "firmware.bin").stat().st_mtime * 1000
    except OSError:
        return None
    sources = {}
    for name in ("config.h", "keys.h"):
        try:
            sources[name] = (project / "src" / name).stat().st_mtime * 1000
        except OSError:
            pass
    return {"env": env, "built_at": built_at, "sources": sources, **parts}


def read_envs(project):
    try:
        text = (project / "platformio.ini").read_text(encoding="utf-8")
    except OSError:
        return []
    return re.findall(r"^\[env:([^\]]+)\]", text, re.MULTILINE)


class Builder:
    def __init__(self, pio):
        self.project = None
        self.pio = pio
        self.lock = threading.Lock()
        self.log = ""
        self.env = ""
        self.running = False
        self.code = None

    def start(self, env, project):
        with self.lock:
            if self.running:
                return False
            self.log = ""
            self.env = env
            self.project = project
            self.running = True
            self.code = None
        threading.Thread(target=self._run, daemon=True).start()
        return True

    def _append(self, text):
        with self.lock:
            self.log += ANSI_ESCAPE.sub("", text)

    def _run(self):
        code = -1
        try:
            cmd = self.pio + ["run", "-e", self.env]
            self._append(f"> {' '.join(cmd)}\n")
            proc = subprocess.Popen(
                cmd, cwd=self.project, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, encoding="utf-8", errors="replace", bufsize=1,
                env=pio_environ(),
                # Started without a console (pythonw), so do not let pio open a console window
                creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0)
            for line in proc.stdout:
                self._append(line)
            code = proc.wait()
        except OSError as e:
            self._append(f"Cannot run PlatformIO: {e}\n")
        except Exception as e:  # never leave running=True behind: the editor could not build again
            self._append(f"Build failed: {e!r}\n")
        finally:
            with self.lock:
                self.code = code
                self.running = False

    def snapshot(self, start):
        with self.lock:
            return {"text": self.log[start:], "next": len(self.log), "running": self.running,
                    "code": self.code, "env": self.env, "project": str(self.project or "")}


# ---- Servo settings of config.h from the console (Save to EEPROM) ----

SERVO_SLOTS = 15
PWM_SERVO_TYPES = (1, 11)  # PWM slots (main-board pins / PCA9685), see mrd_servo_is_pwm_type()
PRESETS_RE = re.compile(r"/\*MERIDIAN_PRESETS_BEGIN\r?\n(.*?)\r?\nMERIDIAN_PRESETS_END\*/", re.S)
LAST_PRESET_RE = re.compile(r'/\*MERIDIAN_LAST_PRESET (".*?")\*/')
SERVO_LOCK = threading.Lock()  # one /servo at a time: read-modify-write of config.h


def servo_array_values(content, name):
    # Values of "int IXL_ID[IXL_MAX] = { ... };" (one value per line, as the editor writes them)
    match = re.search(r"\b%s\s*\[\s*\w+\s*\]\s*=\s*\{(.*?)\};" % name, content, re.S)
    if not match:
        return None, None
    values = re.findall(r"^\s*(-?\d+(?:\.\d+)?)", match.group(1), re.M)
    return match, values


def replace_servo_array(content, name, values):
    match, old = servo_array_values(content, name)
    if not match or len(old) != len(values):
        raise ValueError(f"{name} in config.h has an unexpected format")
    lines = iter(values)
    body = re.sub(r"^(\s*)-?\d+(?:\.\d+)?", lambda m: m.group(1) + next(lines), match.group(1), flags=re.M)
    return content[:match.start(1)] + body + content[match.end(1):]


def update_servo_config(project, data):
    with SERVO_LOCK:
        return _update_servo_config(project, data)


def _update_servo_config(project, data):
    # data: {"L": {"mount": [bool], "id": [int], "cw": [1 | -1], "trim": [int, degree x100]}, "R": {...}},
    # the values written to EEPROM. Updates the C arrays and the servo arrays of the selected preset,
    # which the editor applies over the arrays when it opens config.h
    if not isinstance(data, dict):
        raise ValueError("a JSON object is needed")
    path = project / "src" / "config.h"
    # newline="": the file keeps its own line endings (no \r\n <-> \n conversion on Windows)
    with open(path, encoding="utf-8", newline="") as f:
        content = f.read()
    newline = "\r\n" if "\r\n" in content else "\n"
    arrays = {}
    for side in ("L", "R"):
        values = data.get(side) or {}
        if not isinstance(values, dict):
            raise ValueError(f"{side}: a JSON object is needed")
        mount, ids, cws, trims = (values.get(k) for k in ("mount", "id", "cw", "trim"))
        if not all(isinstance(v, list) and len(v) == SERVO_SLOTS for v in (mount, ids, cws, trims)):
            raise ValueError(f"{side}: {SERVO_SLOTS} values each of mount, id, cw and trim are needed")
        # type() is int: bool (True) and float (1.0) are not accepted as numbers
        if not all(type(m) is bool for m in mount) \
                or not all(type(i) is int and 0 <= i <= 127 for i in ids) \
                or not all(type(c) is int and c in (1, -1) for c in cws) \
                or not all(type(t) is int and -32768 <= t <= 32767 for t in trims):
            raise ValueError(f"{side}: value out of range")
        # Mount: EEPROM has on / off only, so a mounted servo keeps its type (MOUNT_SERVO_TYPE_x when it was 0)
        _, old_mt = servo_array_values(content, f"IX{side}_MT")
        if old_mt is None or len(old_mt) != SERVO_SLOTS:
            raise ValueError(f"IX{side}_MT in config.h has an unexpected format")
        default = re.search(r"^#define\s+MOUNT_SERVO_TYPE_%s\s+(\d+)" % side, content, re.M)
        default_mt = int(default.group(1)) if default else 0
        # PWM slots (type 1 / 11) are never mounted in EEPROM (the firmware drives them apart from the line),
        # so they keep their type
        arrays[f"IX{side}_MT"] = [int(o) if int(o) in PWM_SERVO_TYPES else (int(o) or default_mt) if m else 0
                                  for m, o in zip(mount, old_mt)]
        arrays[f"IX{side}_ID"] = ids
        arrays[f"IX{side}_CW"] = cws
        arrays[f"IX{side}_TRIM"] = [t / 100 for t in trims]
    for name, values in arrays.items():
        text = [f"{v:.2f}" for v in values] if name.endswith("TRIM") else [str(v) for v in values]
        content = replace_servo_array(content, name, text)
    preset = ""
    match, last = PRESETS_RE.search(content), LAST_PRESET_RE.search(content)
    if match and last:
        presets = json.loads(match.group(1))
        preset = json.loads(last.group(1))
        if isinstance(presets, dict) and isinstance(preset, str) and isinstance(presets.get(preset), dict):
            servo = presets[preset].setdefault("servoArrays", {})
            for name, values in arrays.items():
                # same numbers as the editor's JSON.stringify: 0.5, 2 (not 2.0)
                servo[name] = [int(v) if float(v).is_integer() else round(v, 2) for v in values]
            # "*/" in a name would close the comment block; "*\/" is the same JSON string (as the editor writes it)
            dumped = json.dumps(presets, indent=2, ensure_ascii=False).replace("*/", "*\\/").replace("\n", newline)
            content = content[:match.start(1)] + dumped + content[match.end(1):]
        else:
            preset = ""
    # Unique temp name in the same folder, then os.replace: never a half-written config.h
    fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=path.name + ".", suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="") as f:
            f.write(content)
        try:
            os.chmod(tmp, os.stat(path).st_mode & 0o7777)  # mkstemp makes 0600
        except OSError:
            pass
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise
    return {"ok": True, "path": str(path), "preset": preset,
            "arrays": {k: [int(v) if float(v).is_integer() else round(v, 2) for v in vs] for k, vs in arrays.items()}}


# ---- UDP relay for the browser console ----

def is_board_ip(text):
    # True for an IPv4 address of BOARD_NETWORKS, so that a web page cannot use the relay to send to the internet
    try:
        ip = ipaddress.ip_address(text)
    except ValueError:
        return False
    return ip.version == 4 and any(ip in net for net in BOARD_NETWORKS)


def local_ip(target):
    # IP of the interface used to reach the board (connect() of UDP sends nothing)
    for dest in (target, "8.8.8.8"):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            try:
                s.connect((dest, 80))
                ip = s.getsockname()[0]
                if ip and not ip.startswith(("0.", "127.")):
                    return ip
            except OSError:
                pass
    return ""


def default_gateway():
    # IPv4 default gateway of this PC (the router), the candidate of FIXED_IP_GATEWAY in keys.h
    if sys.platform == "darwin":
        cmd, pattern = ["route", "-n", "get", "default"], r"gateway:\s*(\d+\.\d+\.\d+\.\d+)"
    elif sys.platform.startswith("win"):
        cmd, pattern = ["route", "print", "-4", "0.0.0.0"], r"^\s*0\.0\.0\.0\s+0\.0\.0\.0\s+(\d+\.\d+\.\d+\.\d+)"
    else:
        cmd, pattern = ["ip", "-4", "route", "show", "default"], r"default via (\d+\.\d+\.\d+\.\d+)"
    try:
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=3,
                                creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0)
    except (OSError, subprocess.SubprocessError):
        return ""
    match = re.search(pattern, result.stdout, re.M)
    return match.group(1) if match else ""


def port_owners(port):
    # Processes using the UDP port (lsof: macOS / Linux only)
    try:
        result = subprocess.run(["lsof", "-nP", f"-iUDP:{port}"], capture_output=True, text=True, timeout=3)
    except (OSError, subprocess.SubprocessError):
        return []
    return [f"PID {cols[1]} ({cols[0]})" for cols in (line.split() for line in result.stdout.splitlines()[1:])
            if len(cols) >= 2]


class WebSocket:
    # Minimal RFC 6455 server side: the browser sends masked frames, the server sends unmasked ones
    def __init__(self, rfile, wfile):
        self.rfile = rfile
        self.wfile = wfile
        self.lock = threading.Lock()  # the UDP thread and the request thread both send
        self.closed = False           # a close frame was sent: nothing may follow it

    def _send_frame(self, opcode, data):
        header = bytes([0x80 | opcode])
        if len(data) < 126:
            header += bytes([len(data)])
        elif len(data) < 65536:
            header += bytes([126]) + struct.pack(">H", len(data))
        else:
            header += bytes([127]) + struct.pack(">Q", len(data))
        with self.lock:
            if self.closed:
                raise BrokenPipeError("WebSocket closed")
            if opcode == 0x8:
                self.closed = True
            self.wfile.write(header + data)

    def send_binary(self, data):
        self._send_frame(0x2, data)

    def send_json(self, body):
        self._send_frame(0x1, json.dumps(body).encode("utf-8"))

    def close(self, code=None, payload=None):
        # Close frame (once): with a status code (1002 protocol error, 1009 too big), or the browser's own
        # close payload echoed back
        if payload is None:
            payload = struct.pack(">H", code) if code else b""
        try:
            self._send_frame(0x8, payload)
        except OSError:
            pass

    def _read(self, n):
        data = self.rfile.read(n)
        if len(data) < n:
            raise ConnectionError("WebSocket closed")
        return data

    @staticmethod
    def _unmask(data, mask):
        # XOR of the whole payload as one big integer (a byte-wise loop in Python is slow)
        n = len(data)
        if not n:
            return b""
        key = (mask * (n // 4 + 1))[:n]
        return (int.from_bytes(data, "big") ^ int.from_bytes(key, "big")).to_bytes(n, "big")

    def receive(self):
        # (opcode, payload) of the next data frame; None when the connection is to be closed (the browser
        # closed it, or it broke the protocol: then a close frame with the reason was sent)
        while True:
            b0, b1 = self._read(2)
            fin, rsv, opcode = b0 & 0x80, b0 & 0x70, b0 & 0x0F
            masked, length = b1 & 0x80, b1 & 0x7F
            control = opcode >= 0x8
            # Client frames must be masked; no extensions; fragmented messages are not used by the pages
            if not masked or rsv or opcode not in (0x1, 0x2, 0x8, 0x9, 0xA) or not fin \
                    or (control and length > 125):
                self.close(1002)
                return None
            if length == 126:
                length = struct.unpack(">H", self._read(2))[0]
            elif length == 127:
                length = struct.unpack(">Q", self._read(8))[0]
            if length > WS_MAX_PAYLOAD:
                self.close(1009)  # never read a huge payload
                return None
            mask = self._read(4)
            payload = self._unmask(self._read(length), mask)
            if opcode == 0x8:
                # Answer the close handshake with the browser's status code
                self.close(payload=payload[:2] if len(payload) >= 2 else b"")
                return None
            if opcode == 0x9:
                self._send_frame(0xA, payload)  # pong
            elif opcode in (0x1, 0x2):
                return opcode, payload


def relay_udp(handler, ws, board_ip, recv_port, send_port):
    # Board -> browser on a thread, browser -> board on the request thread
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("", recv_port))  # all interfaces, like Meridian_console
    except OSError as e:
        sock.close()
        owners = port_owners(recv_port) if e.errno == errno.EADDRINUSE else []
        ws.send_json({"type": "error", "port": recv_port, "in_use": e.errno == errno.EADDRINUSE,
                      "owners": owners, "error": str(e)})
        ws.close()
        return
    sock.settimeout(0.5)
    with handler.server.lock:
        handler.server.relays += 1  # the helper does not exit while a console is connected
    ws.send_json({"type": "hello", "local_ip": local_ip(board_ip), "board_ip": board_ip,
                  "recv_port": recv_port, "send_port": send_port})
    running = True
    # The IP the data actually comes from, so a mistyped Board IP still gets replies. The first source of a valid
    # frame is kept; another host takes over only after the current one has been silent for BOARD_SWITCH_SEC,
    # so a single datagram from some other LAN host cannot redirect the commands
    reply_to = [board_ip]
    reply_seen = [None]  # time.monotonic() of the last frame from reply_to[0]; None until the first frame

    def board_to_browser():
        while running:
            try:
                data, addr = sock.recvfrom(MSG_BUFF)
            except socket.timeout:
                continue
            except OSError:
                # Transient errors (e.g. Windows reports an unreachable port of an earlier send here)
                # must not stop the relay; only closing the socket does
                if not running:
                    break
                time.sleep(0.01)
                continue
            handler.server.last_seen = time.time()
            if len(data) != MSG_BUFF or not is_board_ip(addr[0]):
                continue  # not Meridim90, or not from the LAN: the commands never follow such a host
            now = time.monotonic()
            if addr[0] != reply_to[0] and reply_seen[0] is not None and now - reply_seen[0] < BOARD_SWITCH_SEC:
                continue  # another host while the current board is sending: ignored
            try:
                if addr[0] != reply_to[0]:
                    reply_to[0] = addr[0]
                    ws.send_json({"type": "board", "ip": addr[0]})
                reply_seen[0] = now
                ws.send_binary(data)
            except OSError:
                break  # the browser is gone

    thread = threading.Thread(target=board_to_browser, daemon=True)
    thread.start()
    try:
        while True:
            frame = ws.receive()
            if frame is None:
                break
            opcode, payload = frame
            if opcode == 0x2 and len(payload) == MSG_BUFF:
                try:
                    sock.sendto(payload, (reply_to[0], send_port))
                except OSError:
                    pass  # e.g. ENOBUFS / EHOSTUNREACH on WiFi for a moment: drop this frame, keep relaying
    except (OSError, ConnectionError):
        pass
    finally:
        running = False
        thread.join(timeout=1)
        sock.close()
        ws.close()
        with handler.server.lock:
            handler.server.relays -= 1
        handler.server.last_seen = time.time()


# ---- Valkey / Garnet (WebSocket /valkey) ----
def valkey_server_name():
    return "Garnet" if os.name == "nt" else "Valkey"


def valkey_os_name():
    return "windows" if os.name == "nt" else ("mac" if sys.platform == "darwin" else "linux")


def valkey_online():
    # Something answers on the port (same check as the status of Meridian_console.py)
    try:
        socket.create_connection((VALKEY_HOST, VALKEY_PORT), timeout=0.2).close()
        return True
    except OSError:
        return False


def find_program(name):
    # PATH, then Homebrew (a helper started from the meridian-helper:// link may not have Homebrew in PATH)
    found = shutil.which(name)
    if found:
        return found
    for folder in ("/opt/homebrew/bin", "/usr/local/bin"):
        path = os.path.join(folder, name)
        if os.path.isfile(path) and os.access(path, os.X_OK):
            return path
    return None


def find_garnet():
    # GarnetServer.exe on PATH, else in the winget package folder (as Meridian_console.py)
    found = shutil.which(GARNET_EXE)
    if found:
        return found
    for root in (os.path.join(os.environ.get("LOCALAPPDATA", ""), "Microsoft", "WinGet", "Packages"),
                 os.path.join(os.environ.get("ProgramFiles", ""), "WinGet", "Packages")):
        hits = sorted(Path(root).glob(f"{GARNET_WINGET_ID}_*/*/{GARNET_EXE}"), reverse=True) if root else []
        if hits:
            return str(hits[0])
    return None


def valkey_server_command():
    # Same as [Start Valkey] of Meridian_console.py: memory only. Garnet listens on all networks unless --bind
    if os.name == "nt":
        exe = find_garnet()
        return [exe, "--port", str(VALKEY_PORT), "--bind", "127.0.0.1"] if exe else None
    server = find_program("valkey-server")
    return ([server, "--port", str(VALKEY_PORT), "--save", "", "--dir", "/tmp", "--dbfilename", "valkey_meridis.rdb"]
            if server else None)


class RespError(Exception):
    pass  # an error reply of the server (the connection is still usable)


class ValkeyConn:
    # Minimal RESP2 client (the Python of PlatformIO has no valkey package). One request at a time
    def __init__(self, timeout=0.5):
        self.timeout = timeout
        self.sock = None
        self.reader = None
        self.next_try = 0.0  # time.monotonic() before which a refused connect is not tried again

    def close(self):
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = self.reader = None

    def _connect(self):
        if self.sock:
            return
        if time.monotonic() < self.next_try:
            raise ConnectionError("server off")
        try:
            self.sock = socket.create_connection((VALKEY_HOST, VALKEY_PORT), timeout=self.timeout)
        except OSError:
            self.next_try = time.monotonic() + VALKEY_RETRY_SEC
            raise
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.reader = self.sock.makefile("rb")

    def _reply(self):
        line = self.reader.readline()
        if not line.endswith(b"\r\n"):
            raise ConnectionError("connection closed")
        kind, body = line[:1], line[1:-2]
        if kind == b"+":
            return body.decode("utf-8", "replace")
        if kind == b"-":
            raise RespError(body.decode("utf-8", "replace"))
        if kind == b":":
            return int(body)
        if kind == b"$":
            n = int(body)
            if n < 0:
                return None
            data = self.reader.read(n + 2)
            if len(data) != n + 2:
                raise ConnectionError("connection closed")
            return data[:-2].decode("utf-8", "replace")
        if kind == b"*":
            n = int(body)
            return None if n < 0 else [self._reply() for _ in range(n)]
        raise ConnectionError(f"unexpected reply {line[:20]!r}")

    def command(self, *words):
        self._connect()
        parts = [str(w).encode("utf-8") for w in words]
        request = b"*%d\r\n" % len(parts) + b"".join(b"$%d\r\n%s\r\n" % (len(w), w) for w in parts)
        try:
            self.sock.sendall(request)
            return self._reply()
        except RespError:
            raise
        except (OSError, ValueError):
            self.close()
            raise ConnectionError("connection lost")


def valkey_init_keys(keys):
    # The keys of the page as a hash of 90 zeros, only when they do not exist yet (as Meridian_console.py)
    conn = ValkeyConn()
    try:
        zeros = [w for i in range(VALKEY_WORDS) for w in (i, 0)]
        for key in keys:
            if conn.command("EXISTS", key) == 0:
                conn.command("HSET", key, *zeros)
    finally:
        conn.close()


def valkey_start(keys):
    # {"ok", "message"}; a server already answering is used as it is
    name = valkey_server_name()
    if not valkey_online():
        cmd = valkey_server_command()
        if cmd is None:
            hint = (f"winget install {GARNET_WINGET_ID}" if os.name == "nt" else
                    "brew install valkey" if sys.platform == "darwin" else "sudo apt install valkey-server valkey-tools")
            return {"ok": False, "message": f"{name} is not installed ({hint})"}
        kwargs = {"stdin": subprocess.DEVNULL, "stdout": subprocess.DEVNULL, "stderr": subprocess.DEVNULL}
        if os.name == "nt":  # no window, and not part of the helper's console
            kwargs["creationflags"] = (getattr(subprocess, "CREATE_NO_WINDOW", 0)
                                       | getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0))
        else:
            kwargs["start_new_session"] = True  # keeps running when the helper exits
        try:
            proc = subprocess.Popen(cmd, **kwargs)
        except OSError as e:
            return {"ok": False, "message": f"{name} did not start: {e}"}
        until = time.monotonic() + 15  # Garnet: .NET starts slowly the first time
        while not valkey_online():
            if proc.poll() is not None:
                return {"ok": False, "message": f"{name} exited at once (code {proc.returncode}; port {VALKEY_PORT} in use?)"}
            if time.monotonic() > until:
                return {"ok": False, "message": f"{name} did not answer within 15 s"}
            time.sleep(0.1)
    try:
        valkey_init_keys(keys)
    except (OSError, RespError, ConnectionError) as e:
        return {"ok": False, "message": f"{name} is running, but the keys were not created: {e}"}
    return {"ok": True, "message": f"{name} is running (port {VALKEY_PORT})"}


def garnet_stop():
    # Garnet has no SHUTDOWN command: stops the GarnetServer.exe that listens on VALKEY_PORT (never another program)
    flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    try:
        out = subprocess.run(["netstat", "-ano", "-p", "TCP"], capture_output=True, text=True, timeout=5,
                             creationflags=flags).stdout
    except (OSError, subprocess.SubprocessError) as e:
        return {"ok": False, "message": f"netstat failed: {e}"}
    pids = {cols[4] for cols in (line.split() for line in out.splitlines())
            if len(cols) == 5 and cols[1].endswith(f":{VALKEY_PORT}") and cols[3] == "LISTENING"}
    if not pids:
        return {"ok": True, "message": "Garnet is not running"}
    for pid in pids:
        try:
            owner = subprocess.run(["tasklist", "/FI", f"PID eq {pid}", "/FO", "CSV", "/NH"], capture_output=True,
                                   text=True, timeout=5, creationflags=flags).stdout
            if GARNET_EXE.lower() not in owner.lower():
                return {"ok": False, "message": f"port {VALKEY_PORT} is used by another program (PID {pid}): not stopped"}
            subprocess.run(["taskkill", "/PID", pid, "/F"], capture_output=True, timeout=5, creationflags=flags)
        except (OSError, subprocess.SubprocessError) as e:
            return {"ok": False, "message": f"could not stop PID {pid}: {e}"}
    return {"ok": True, "message": "Garnet stopped"}


def valkey_shutdown(conn):
    if os.name == "nt":
        return garnet_stop()
    if not valkey_online():
        return {"ok": True, "message": "Valkey is not running"}
    try:
        conn.command("SHUTDOWN")  # the server closes the connection instead of answering
    except ConnectionError:
        pass
    except (OSError, RespError) as e:
        return {"ok": False, "message": f"shutdown failed: {e}"}
    conn.close()
    for _ in range(20):
        if not valkey_online():
            return {"ok": True, "message": "Valkey stopped"}
        time.sleep(0.1)
    return {"ok": False, "message": "Valkey is still running"}


def valkey_key_ok(key):
    # 1-200 characters without control characters (the same rule as vk_key_ok of the console page)
    return (isinstance(key, str) and 0 < len(key) <= VALKEY_KEY_MAX
            and not any(ord(c) < 32 or ord(c) == 127 for c in key))


def valkey_values(data):
    # HGETALL reply (flat list) -> 90 floats, or None when the key does not hold "0".."89" (as get_data of the console)
    if not data:
        return None
    fields = dict(zip(data[0::2], data[1::2]))
    try:
        values = [float(fields[str(i)]) for i in range(len(fields))]
    except (KeyError, ValueError):
        return None
    return values if len(values) == VALKEY_WORDS else None


def relay_valkey(handler, ws):
    # JSON messages {"op": ...}; pub (every frame) is not answered, the others are. start runs on a thread
    conn = ValkeyConn()
    with handler.server.lock:
        handler.server.relays += 1  # the helper does not exit while a console is connected
    ws.send_json({"type": "hello", "server": valkey_server_name(), "os": valkey_os_name(), "port": VALKEY_PORT})
    pub_error = [None]  # last error of pub, sent once when it changes

    def answer(body):
        try:
            ws.send_json(body)
        except OSError:
            pass

    def start(keys):
        result = valkey_start(keys)
        conn.next_try = 0.0  # a server that was off is tried again at once (not after VALKEY_RETRY_SEC)
        answer({"type": "start", **result, "online": valkey_online()})

    try:
        while True:
            frame = ws.receive()
            if frame is None:
                break
            handler.server.last_seen = time.time()
            try:
                msg = json.loads(frame[1])
                op = msg.get("op")
            except (ValueError, AttributeError):
                continue
            key = msg.get("key")
            try:
                if op == "pub":
                    values = msg.get("values")
                    if not valkey_key_ok(key) or not isinstance(values, list) or len(values) != VALKEY_WORDS:
                        continue
                    fields = [w for i, v in enumerate(values) for w in (i, repr(float(v)))]
                    try:
                        conn.command("HSET", key, *fields)
                        error = None
                    except (ConnectionError, OSError, RespError) as e:
                        error = str(e)
                    if error != pub_error[0]:
                        pub_error[0] = error
                        answer({"type": "pub", "ok": error is None, "error": error})
                elif op == "sub":
                    if not valkey_key_ok(key):
                        continue
                    try:
                        answer({"type": "sub", "key": key, "values": valkey_values(conn.command("HGETALL", key))})
                    except (ConnectionError, OSError, RespError) as e:
                        answer({"type": "sub", "key": key, "values": None, "error": str(e)})
                elif op == "status":
                    online = valkey_online()
                    if online:
                        conn.next_try = 0.0  # started elsewhere (setup, Meridian_console.py): connect at once
                    answer({"type": "status", "online": online, "server": valkey_server_name()})
                elif op == "start":
                    keys = [k for k in msg.get("keys", []) if valkey_key_ok(k)][:100]
                    threading.Thread(target=start, args=(keys,), daemon=True).start()
                elif op == "reset":
                    conn.command("FLUSHALL")
                    answer({"type": "reset", "ok": True, "message": "all keys deleted (FLUSHALL)"})
                elif op == "shutdown":
                    answer({"type": "shutdown", **valkey_shutdown(conn), "online": valkey_online()})
                elif op == "keys":
                    answer({"type": "keys", "keys": sorted(conn.command("KEYS", "*") or [])})
            except (ConnectionError, OSError, RespError) as e:
                answer({"type": op or "error", "ok": False, "message": f"not connected: {e}", "online": valkey_online()})
    except (OSError, ConnectionError):
        pass
    finally:
        conn.close()
        ws.close()
        with handler.server.lock:
            handler.server.relays -= 1
        handler.server.last_seen = time.time()


class Handler(BaseHTTPRequestHandler):
    server_version = "MeridianEditorHelper/1"

    def log_message(self, fmt, *args):
        pass  # keep the detached helper quiet

    def _allowed(self):
        # Only the editor opened from a file (Origin "null"; "file://" for WebSocket) or a local tool
        # without Origin. The Host check blocks web pages that rename themselves to 127.0.0.1 (DNS rebinding)
        host = self.headers.get("Host", "")
        return (self.headers.get("Origin") in (None, "null", "file://")
                and host in (f"127.0.0.1:{PORT}", f"localhost:{PORT}"))

    def _token_ok(self, query):
        # ?token=<hex> of .helper_token.js (Origin "null" alone does not prove the request comes from the editor)
        given = parse_qs(query).get("token", [""])[0]
        return hmac.compare_digest(given.encode("utf-8"), self.server.token.encode("utf-8"))

    def _check(self, url):
        # Origin / Host, then the token; answers 403 itself. OPTIONS (preflight) does not come here
        if not self._allowed():
            self._send(403, {"error": "forbidden"})
            return False
        if not self._token_ok(url.query):
            share_token(self.server, url.query)
            self._send(403, {"error": "token"})
            return False
        return True

    def _send(self, status, body):
        data = json.dumps(body).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        if self.headers.get("Origin") == "null":
            self.send_header("Access-Control-Allow-Origin", "null")
        self.end_headers()
        self.wfile.write(data)

    def do_OPTIONS(self):
        if not self._allowed():
            self._send(403, {"error": "forbidden"})
            return
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "null")
        self.send_header("Access-Control-Allow-Methods", "GET, POST")
        self.send_header("Access-Control-Allow-Private-Network", "true")
        self.end_headers()

    def _open_udp_relay(self, query):
        # WebSocket /udp?ip=<board IP>[&recv_port=&send_port=]: Meridim90 (180 bytes) as binary messages
        params = parse_qs(query)
        board_ip = params.get("ip", [""])[0]
        try:
            if not is_board_ip(board_ip):
                raise ValueError
            recv_port = int(params.get("recv_port", [PC_RECV_PORT])[0])
            send_port = int(params.get("send_port", [BOARD_RECV_PORT])[0])
            if not (1024 <= recv_port <= 65535 and 1024 <= send_port <= 65535):
                raise ValueError
        except ValueError:
            self._send(400, {"error": "ip must be the LAN IPv4 address of the board (10.x, 172.16-31.x, 192.168.x, "
                                      "169.254.x, 127.x), ports 1024-65535"})
            return
        ws = self._upgrade_websocket()
        if ws:
            relay_udp(self, ws, board_ip, recv_port, send_port)

    def _upgrade_websocket(self):
        # Answers the WebSocket handshake; None (after a 400) when the request is not a WebSocket upgrade
        key = self.headers.get("Sec-WebSocket-Key", "")
        if self.headers.get("Upgrade", "").lower() != "websocket" or not key:
            self._send(400, {"error": "WebSocket only"})
            return None
        accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode("ascii")).digest()).decode("ascii")
        self.protocol_version = "HTTP/1.1"  # browsers accept the WebSocket upgrade from HTTP/1.1 only
        self.send_response(101)
        self.send_header("Upgrade", "websocket")
        self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", accept)
        self.end_headers()
        self.wfile.flush()
        self.close_connection = True
        try:
            self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)  # small frames go out at once
        except OSError:
            pass
        return WebSocket(self.rfile, self.wfile)

    def do_GET(self):
        url = urlparse(self.path)
        if not self._check(url):
            return
        self.server.last_seen = time.time()
        builder = self.server.builder
        if url.path == "/udp":
            self._open_udp_relay(url.query)
            return
        if url.path == "/valkey":
            ws = self._upgrade_websocket()
            if ws:
                relay_valkey(self, ws)
            return
        if url.path == "/status":
            project = project_from_query(url.query, self.server.default_project)
            if project is None:
                self._send(400, {"error": "not a Meridian_LITE project folder"})
                return
            # "projects": this helper builds the project of the asking editor (older helpers did not)
            self._send(200, {"ok": True, "projects": True, "project": str(project), "envs": read_envs(project),
                             "built": built_envs(project), "pio": bool(builder.pio),
                             "running": builder.snapshot(0)["running"]})
        elif url.path == "/firmware":
            project = project_from_query(url.query, self.server.default_project)
            env = parse_qs(url.query).get("env", [""])[0]
            if project is None:
                self._send(400, {"error": "not a Meridian_LITE project folder"})
            elif env not in read_envs(project):
                self._send(400, {"error": f"unknown environment: {env}"})
            else:
                firmware = read_firmware(project, env)
                if firmware:
                    self._send(200, firmware)
                else:
                    self._send(404, {"error": f"no {env} build yet", "nobuild": True})
        elif url.path == "/net":
            self._send(200, {"gateway": default_gateway(), "local_ip": local_ip("8.8.8.8")})
        elif url.path == "/build/log":
            try:
                start = int(parse_qs(url.query).get("from", ["0"])[0] or 0)
            except ValueError:
                self._send(400, {"error": "from must be a number"})
                return
            self._send(200, builder.snapshot(max(0, start)))
        else:
            self._send(404, {"error": "not found"})

    def do_POST(self):
        url = urlparse(self.path)
        if not self._check(url):
            return
        self.server.last_seen = time.time()
        builder = self.server.builder
        if url.path == "/env":
            project = project_from_query(url.query, self.server.default_project)
            if project is None:
                self._send(400, {"error": "not a Meridian_LITE project folder"})
            else:
                self._send(200, write_env_file(project, builder.pio))
            return
        if url.path == "/servo":
            project = project_from_query(url.query, self.server.default_project)
            if project is None:
                self._send(400, {"error": "not a Meridian_LITE project folder"})
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 <= length <= 65536:  # a negative length would make read() wait for the end of the stream
                    raise ValueError("Content-Length must be 0-65536")
                data = json.loads(self.rfile.read(length) or b"{}")
                self._send(200, update_servo_config(project, data))
            except (ValueError, OSError) as e:  # JSONDecodeError is a ValueError
                self._send(400, {"error": str(e)})
            return
        if url.path != "/build":
            self._send(404, {"error": "not found"})
            return
        env = parse_qs(url.query).get("env", [""])[0]
        project = project_from_query(url.query, self.server.default_project)
        if project is None:
            self._send(400, {"error": "not a Meridian_LITE project folder"})
        elif env not in read_envs(project):  # only environments of platformio.ini
            self._send(400, {"error": f"unknown environment: {env}"})
        elif not builder.pio:
            self._send(500, {"error": "PlatformIO (pio) was not found"})
        elif not builder.start(env, project):
            self._send(409, {"error": "a build is already running"})
        else:
            self._send(200, {"started": True, "env": env})


class HelperServer(ThreadingHTTPServer):
    if os.name == "nt":
        # On Windows SO_REUSEADDR lets a second helper bind the same port (both would answer);
        # SO_EXCLUSIVEADDRUSE makes the second bind fail, as on POSIX
        allow_reuse_address = False

        def server_bind(self):
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            super().server_bind()


def already_running():
    # The running helper of this folder wrote its token. A helper of another folder answers 403 "token"
    # and writes its token into this folder (share_token), so it serves the pages of this folder too
    query = urlencode({"token": read_token_file(), "project": str(HELPER_PROJECT)})
    try:
        with urlopen(f"http://127.0.0.1:{PORT}/status?{query}", timeout=1) as res:
            return json.load(res).get("ok", False)
    except HTTPError as e:
        try:
            return e.code == 403 and json.load(e).get("error") == "token"
        except (OSError, ValueError, AttributeError):
            return False
    except (OSError, ValueError):
        return False


# ---- meridian-helper:// link registration (once per PC) ----

def platformio_python():
    # Python of PlatformIO, which runs "python -m platformio" without any PATH setup
    scripts, exe = ("Scripts", "python.exe") if os.name == "nt" else ("bin", "python")
    penv = platformio_core_dir() / "penv" / scripts / exe
    return penv if penv.exists() else None


# The link starts the helper without a project: it builds the project of whichever editor asks
def launch_command():
    python = platformio_python()
    cmd = [str(python or Path(sys.executable)), str(Path(__file__).resolve())]
    if python:
        cmd += ["--python", str(python)]
    return cmd


def register_windows(cmd):
    import winreg
    pythonw = Path(cmd[0]).with_name("pythonw.exe")  # no console window
    if pythonw.exists():
        cmd = [str(pythonw)] + cmd[1:]
    with winreg.CreateKey(winreg.HKEY_CURRENT_USER, rf"Software\Classes\{SCHEME}") as key:
        winreg.SetValueEx(key, None, 0, winreg.REG_SZ, f"URL:{APP_NAME}")
        winreg.SetValueEx(key, "URL Protocol", 0, winreg.REG_SZ, "")
        with winreg.CreateKey(key, r"shell\open\command") as command:
            winreg.SetValueEx(command, None, 0, winreg.REG_SZ, subprocess.list2cmdline(cmd))


def unregister_windows():
    import winreg
    base = rf"Software\Classes\{SCHEME}"
    for sub in (r"\shell\open\command", r"\shell\open", r"\shell", ""):
        try:
            winreg.DeleteKey(winreg.HKEY_CURRENT_USER, base + sub)
        except OSError:
            pass


def mac_app_path():
    return Path.home() / "Applications" / f"{APP_NAME}.app"


LSREGISTER = ("/System/Library/Frameworks/CoreServices.framework/Frameworks/"
              "LaunchServices.framework/Support/lsregister")


def register_mac(cmd):
    # A small AppleScript app receives the link and starts the helper in the background
    app = mac_app_path()
    shell = "nohup " + " ".join(shlex.quote(c) for c in cmd) + " > /dev/null 2>&1 &"
    shell = shell.replace("\\", "\\\\").replace('"', '\\"')
    script = (f'on open location theURL\n\tstartHelper()\nend open location\n'
              f'on run\n\tstartHelper()\nend run\n'
              f'on startHelper()\n\tdo shell script "{shell}"\nend startHelper\n')
    if app.exists():
        shutil.rmtree(app)
    app.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile("w", suffix=".applescript", delete=False, encoding="utf-8") as f:
        f.write(script)
    try:
        subprocess.run(["osacompile", "-o", str(app), f.name], check=True)
    finally:
        os.unlink(f.name)
    info_path = app / "Contents" / "Info.plist"
    with open(info_path, "rb") as f:
        info = plistlib.load(f)
    info.update({
        "CFBundleIdentifier": "org.meridian.editorhelper",
        "CFBundleName": APP_NAME,
        "CFBundleURLTypes": [{"CFBundleURLName": APP_NAME, "CFBundleURLSchemes": [SCHEME]}],
        "LSUIElement": True,  # no Dock icon
    })
    with open(info_path, "wb") as f:
        plistlib.dump(info, f)
    # Info.plist was changed after osacompile signed the app; sign it again (needed on Apple Silicon)
    subprocess.run(["codesign", "--force", "--deep", "-s", "-", str(app)], check=False)
    subprocess.run([LSREGISTER, "-f", str(app)], check=False)


def unregister_mac():
    app = mac_app_path()
    if app.exists():
        subprocess.run([LSREGISTER, "-u", str(app)], check=False)
        shutil.rmtree(app)


def linux_desktop_path():
    return Path.home() / ".local" / "share" / "applications" / "meridian-editor-helper.desktop"


def register_linux(cmd):
    def quote(arg):
        # Exec of the Desktop Entry spec: " ` $ \ get a backslash inside "...", then every backslash is doubled
        # (the string escape of the file is undone first when it is read), and % is written %% (field codes)
        arg = re.sub(r'(["`$\\])', r"\\\1", arg).replace("\\", "\\\\")
        return '"' + arg.replace("%", "%%") + '"'
    desktop = linux_desktop_path()
    desktop.parent.mkdir(parents=True, exist_ok=True)
    desktop.write_text(
        "[Desktop Entry]\nType=Application\n"
        f"Name={APP_NAME}\nExec={' '.join(quote(c) for c in cmd)}\n"
        f"NoDisplay=true\nTerminal=false\nMimeType=x-scheme-handler/{SCHEME};\n", encoding="utf-8")
    run_if_present(["xdg-mime", "default", desktop.name, f"x-scheme-handler/{SCHEME}"])
    # Some desktops look the handler up in the cache of the applications folder, not only in mimeapps.list
    run_if_present(["update-desktop-database", str(desktop.parent)])


def run_if_present(cmd):
    if shutil.which(cmd[0]):
        subprocess.run(cmd, check=False)
    else:
        print(f"{cmd[0]} was not found; skipped")


def unregister_linux():
    linux_desktop_path().unlink(missing_ok=True)
    run_if_present(["update-desktop-database", str(linux_desktop_path().parent)])


def registration_record():
    # Where the registered helper is: written by register(), so that a moved or deleted folder can be noticed
    return platformio_core_dir() / "meridian-editor-helper.json"


def registered_helper():
    """Path of the helper the meridian-helper:// link starts, or None if unknown (not registered by this version)."""
    try:
        return Path(json.loads(registration_record().read_text(encoding="utf-8"))["helper"])
    except (OSError, ValueError, KeyError, TypeError):
        return None


def ensure_registered():
    """Registers this helper if the registered one is unknown, was moved / deleted or is a different helper
    (another copy of another version).
    Returns True if registered.
    Called before every PlatformIO run (pio_config_tools.py), so moving or renaming the folder needs no manual step."""
    if os.environ.get("CI") or os.environ.get("MERIDIAN_NO_REGISTER") == "1":
        return False  # GitHub Actions etc. (no browser), or turned off by the user
    try:
        helper = registered_helper()
        this = Path(__file__).resolve()
        if helper is not None and helper.is_file():
            # Another copy with the same helper serves this copy too (project_from_query, share_token): kept, so that
            # two copies do not take the registration from each other at every build. Another version is replaced
            if helper.resolve() == this or helper.read_bytes() == this.read_bytes():
                return False
        register(quiet=True)
    except Exception as e:  # e.g. plistlib / winreg errors: a failed registration must never stop a build
        print(f"WARNING: could not register {SCHEME}:// ({e!r}). Run: python tools/editor_helper.py --register "
              f"(MERIDIAN_NO_REGISTER=1 turns this off)")
        return False
    if helper is None:
        was = "not recorded"
    elif helper.is_file():
        was = "of another copy: " + str(helper)
    else:
        was = "not found: " + str(helper)
    print(f"Registered {SCHEME}:// for this folder (the registered helper was {was}).")
    return True


def register(quiet=False):
    cmd = launch_command()
    if os.name == "nt":
        register_windows(cmd)
    elif sys.platform == "darwin":
        register_mac(cmd)
    else:
        register_linux(cmd)
    record = registration_record()
    record.parent.mkdir(parents=True, exist_ok=True)
    record.write_text(json.dumps({"helper": str(Path(__file__).resolve())}), encoding="utf-8")
    if quiet:
        return
    print(f"Registered {SCHEME}:// (helper: {Path(__file__).resolve()})")
    print("The Build button of any copy of the editor now starts the helper (the browser asks once whether to open it).")
    print("If this folder is moved or deleted, the next PlatformIO build or task registers the new folder again.")
    if not platformio_python():
        print("PlatformIO's Python was not found; the helper uses pio from PATH.")


def unregister():
    if os.name == "nt":
        unregister_windows()
    elif sys.platform == "darwin":
        unregister_mac()
    else:
        unregister_linux()
    try:
        registration_record().unlink()
    except OSError:
        pass
    print(f"Removed {SCHEME}://")


def main():
    parser = argparse.ArgumentParser(description="Build helper for meridian_config_editor.html")
    parser.add_argument("--project", default=str(HELPER_PROJECT),
                        help="project built when the editor does not say which (Meridian_LITE_for_ESP32)")
    parser.add_argument("--python", default="", help="Python of PlatformIO (runs python -m platformio)")
    parser.add_argument("--register", action="store_true",
                        help=f"register {SCHEME}:// so that the editor can start this helper")
    parser.add_argument("--unregister", action="store_true", help=f"remove {SCHEME}://")
    args = parser.parse_args()

    project = Path(args.project).resolve()
    # keys.h is made from the example if it does not exist (never overwritten), so that the editor can load it
    created = mrd_keys.ensure_keys(str(project / "src"))
    if created:
        print(f"Created {created} from keys.h.example. Set your WiFi settings in it.")
    if args.register:
        register()
        return 0
    if args.unregister:
        unregister()
        return 0
    try:
        server = HelperServer(("127.0.0.1", PORT), Handler)
    except OSError:
        if already_running():
            print(f"Editor helper is already running on port {PORT}.")
            return 0
        print(f"Port {PORT} is used by another program; the editor cannot build.", file=sys.stderr)
        return 1
    server.builder = Builder(find_pio(args.python))
    server.default_project = project
    server.last_seen = time.time()
    server.relays = 0
    server.lock = threading.Lock()  # relays and token_projects are changed by the request threads
    server.token_projects = set()   # other copies that got our token (share_token); cleaned up at exit
    # Written only after the port is ours, so a second helper never replaces the token of the running one
    server.token = secrets.token_hex(16)
    try:
        write_token_file(server.token)
    except OSError as e:
        print(f"Cannot write {token_path()} ({e}): the editor and the console cannot use this helper.",
              file=sys.stderr)
    # SIGTERM / SIGHUP (logout, kill): exit through the finally below, which removes the token file
    for name in ("SIGTERM", "SIGHUP"):
        if hasattr(signal, name):
            try:
                signal.signal(getattr(signal, name), lambda *_: sys.exit(0))
            except (OSError, ValueError):
                pass
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"Editor helper: http://127.0.0.1:{PORT} (default project {project})")

    try:
        while True:
            time.sleep(5)
            idle = time.time() - server.last_seen
            if idle > IDLE_EXIT_SEC and not server.builder.snapshot(0)["running"] and not server.relays:
                break
    except KeyboardInterrupt:
        pass
    finally:
        remove_token_file(server.token)
        with server.lock:
            others = list(server.token_projects)
        for other in others:
            remove_token_file(server.token, other)
        server.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
