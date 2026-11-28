# keys.h (WiFi SSID / password, PC IP) for Meridian_LITE. Used by pio_config_tools.py (before a build)
# and editor_helper.py (when the editor's helper starts). Same behavior on Windows / macOS / Ubuntu.
#  - keys.h is made from keys.h.example only when it does not exist. An existing keys.h is never overwritten.
#  - Before a build, the settings the firmware needs (WiFi SSID and PC IP, fixed IP, wired LAN) are checked.
#  - keys.h holds the WiFi password, so it must not be tracked by Git (.gitignore).

import os
import re
import shutil
import subprocess

KEYS_NAME = "keys.h"
EXAMPLE_NAME = "keys.h.example"
IPV4_RE = re.compile(r"^(25[0-5]|2[0-4]\d|1\d\d|[1-9]?\d)(\.(25[0-5]|2[0-4]\d|1\d\d|[1-9]?\d)){3}$")
# host name for WIFI_SEND_IP (the firmware resolves it with WiFi.hostByName): labels of letters, digits and "-"
HOST_RE = re.compile(r"^(?=.{1,253}$)[A-Za-z0-9]([A-Za-z0-9-]{0,61}[A-Za-z0-9])?(\.[A-Za-z0-9]([A-Za-z0-9-]{0,61}[A-Za-z0-9])?)*$")
MAC_RE = re.compile(r"^[0-9A-Fa-f]{2}(:[0-9A-Fa-f]{2}){5}$")


def parsed_ipv4_ok(text):
    """True if the firmware's mrd_parse_ip_addr (src/mrd_ether.h) accepts text: it skips spaces and tabs,
    then needs 4 numbers 0-255 separated by dots (e.g. "255.255.255. 0" is fine).
    Used for FIXED_IP_* and ETHER_*; WIFI_SEND_IP is read by IPAddress.fromString, which allows no spaces."""
    parts = text.replace(" ", "").replace("\t", "").split(".")
    return len(parts) == 4 and all(p.isdigit() and p.isascii() and int(p) <= 255 for p in parts)


def ensure_keys(src_dir):
    """Makes src/keys.h from src/keys.h.example if keys.h does not exist.
    Returns the path of the new keys.h, or None (already there, or no example)."""
    keys_path = os.path.join(src_dir, KEYS_NAME)
    example_path = os.path.join(src_dir, EXAMPLE_NAME)
    if os.path.exists(keys_path) or not os.path.isfile(example_path):
        return None
    try:
        # "x": fails if keys.h appeared in the meantime, so an existing file is never overwritten
        with open(example_path, "rb") as src, open(keys_path, "xb") as dst:
            shutil.copyfileobj(src, dst)
    except FileExistsError:
        return None
    return keys_path


def read_defines(path, strings=False):
    """#define NAME value of a header. With strings=True, "..." values are returned without the quotes.
    Lines in /* */ blocks (the editor's presets) and // comments are skipped."""
    defines = {}
    if not os.path.isfile(path):
        return defines
    with open(path, encoding="utf-8", errors="replace") as f:
        text = f.read()
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    for line in text.splitlines():
        m = re.match(r'\s*#define\s+(\w+)\s+("[^"]*"|[^\s/]+)', line)
        if m:
            value = m.group(2)
            if strings and value.startswith('"'):
                value = value[1:-1]
            defines[m.group(1)] = value
    return defines


def _int(defines, name, default=0):
    """Value of a numeric #define. Names of other #defines and | + are allowed (e.g. EEPROM_LOAD)."""
    text = defines.get(name)
    if text is None:
        return default
    for _ in range(4):  # names that refer to other names
        text = re.sub(r"\b[A-Za-z_]\w*\b", lambda m: defines.get(m.group(0), "0"), text)
    if not re.fullmatch(r"[\s0-9xXa-fA-F|+()]+", text):
        return default
    try:
        return int(eval(text, {"__builtins__": {}}, {}))  # only numbers and | + ( ) are left
    except Exception:
        return default


def check_keys(config_path, keys_path):
    """Settings in keys.h that the firmware needs for the connection chosen in config.h.
    Returns (errors, warnings): lists of messages."""
    errors, warnings = [], []
    if not os.path.isfile(keys_path):
        return [f"{KEYS_NAME} not found: {keys_path} (copy {EXAMPLE_NAME} to {KEYS_NAME})"], warnings
    cfg = read_defines(config_path)
    keys = read_defines(keys_path, strings=True)
    names = ("WIFI_AP_SSID", "WIFI_AP_PASS", "WIFI_SEND_IP", "UDP_SEND_PORT", "UDP_RECV_PORT",
             "FIXED_IP_ADDR", "FIXED_IP_GATEWAY", "FIXED_IP_SUBNET",
             "ETHER_LOCAL_IP", "ETHER_GATEWAY", "ETHER_SUBNET", "ETHER_DNS", "ETHER_MAC")
    missing = [n for n in names if n not in keys]
    if missing:
        errors.append(f"#define missing in {KEYS_NAME}: {', '.join(missing)} (see {EXAMPLE_NAME})")
        return errors, warnings

    # P0 (network) from EEPROM: only a firmware whose config.h defines EEPROM_P_NET reads it; then the values of
    # keys.h are used only when the page is empty or broken. LITE 1.4.0 has no EEPROM_P_NET: keys.h is always used.
    from_eeprom = "EEPROM_P_NET" in cfg and bool(_int(cfg, "EEPROM_LOAD") & _int(cfg, "EEPROM_P_NET"))

    def need(name, check, what):
        value = keys.get(name, "")
        if value and check(value):
            return
        message = f"{name} in {KEYS_NAME} is {'empty' if not value else 'not ' + what + ': ' + repr(value)}"
        (warnings if from_eeprom else errors).append(message)

    ipv4 = IPV4_RE.match
    if _int(cfg, "MODE_ETHER") == 0:  # WiFi
        need("WIFI_AP_SSID", lambda v: len(v.encode("utf-8")) <= 32, "32 bytes or less")
        need("WIFI_SEND_IP", lambda v: ipv4(v) or (HOST_RE.match(v) and not re.fullmatch(r"[\d.]+", v)),
             "an IPv4 address (a.b.c.d) or a host name")
        if len(keys["WIFI_AP_PASS"].encode("utf-8")) > 64:
            errors.append(f"WIFI_AP_PASS in {KEYS_NAME} is longer than 64 bytes")
        elif not keys["WIFI_AP_PASS"] and not from_eeprom:
            warnings.append(f"WIFI_AP_PASS in {KEYS_NAME} is empty (only for an access point without a password)")
        if _int(cfg, "MODE_FIXED_IP") == 1:
            for name in ("FIXED_IP_ADDR", "FIXED_IP_GATEWAY", "FIXED_IP_SUBNET"):
                need(name, parsed_ipv4_ok, "an IPv4 address (a.b.c.d)")
    else:  # wired LAN
        need("ETHER_MAC", MAC_RE.match, "a MAC address (XX:XX:XX:XX:XX:XX)")
        need("ETHER_GATEWAY", parsed_ipv4_ok, "an IPv4 address (a.b.c.d)")
    if from_eeprom and (errors or warnings):
        warnings.append("EEPROM_LOAD uses P0 (network) from EEPROM: keys.h is used only if that page is empty or broken")
    return errors, warnings


def git_tracked(path):
    """True if Git tracks the file (keys.h must not be). False if not, or if Git is not available."""
    try:
        r = subprocess.run(["git", "ls-files", "--error-unmatch", os.path.basename(path)], cwd=os.path.dirname(path),
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=10)
    except (OSError, subprocess.SubprocessError):
        return False
    return r.returncode == 0
