# PlatformIO extra script for Meridian_LITE
#  - Custom task "Open Config Editor": opens ../meridian_config_editor.html in Chrome
#    and starts tools/editor_helper.py, which runs "pio run" for the editor's Build button
#  - Custom task "Open Console": opens ../Meridian_console_lite.html in Chrome
#    and starts tools/editor_helper.py, which relays the console's UDP
#  - Pre-build check: prints the main config.h settings and warns about risky ones
#  - keys.h: made from src/keys.h.example if it does not exist (never overwritten). Before a build, the build stops
#    if the WiFi / LAN settings the firmware needs are empty, or if keys.h is tracked by Git (tools/mrd_keys.py).
#    MERIDIAN_KEYS_CHECK=0 in the environment skips the keys.h check (CI builds without WiFi settings)
#  - meridian-helper:// (starts the helper from the editor): registered again for this folder when the registered
#    helper no longer exists or belongs to another copy (editor_helper.ensure_registered).
#    Skipped when CI is set or MERIDIAN_NO_REGISTER=1

import os
import pathlib
import re
import subprocess
import sys
import time
import webbrowser

Import("env")  # noqa: F821  (provided by PlatformIO/SCons)

PROJECT_DIR = env.subst("$PROJECT_DIR")  # noqa: F821
CONFIG_PATH = os.path.join(PROJECT_DIR, "src", "config.h")
EDITOR_PATH = os.path.normpath(os.path.join(PROJECT_DIR, "..", "meridian_config_editor.html"))
CONSOLE_PATH = os.path.normpath(os.path.join(PROJECT_DIR, "..", "Meridian_console_lite.html"))
HELPER_PATH = os.path.join(PROJECT_DIR, "tools", "editor_helper.py")
SRC_DIR = os.path.join(PROJECT_DIR, "src")
KEYS_PATH = os.path.join(SRC_DIR, "keys.h")

sys.path.insert(0, os.path.join(PROJECT_DIR, "tools"))
import editor_helper  # noqa: E402  (tools/editor_helper.py: meridian-helper:// registration)
import mrd_keys  # noqa: E402  (tools/mrd_keys.py)

RED = "\033[1;31m"
CYAN = "\033[36m"
RESET = "\033[0m"

# Settings shown in the pre-build summary
SUMMARY_KEYS = [
    "MRD_BOARD_SERVO_IF",
    "MODE_ESP32_STANDALONE",
    "MOUNT_SERVO_TYPE_L",
    "MOUNT_SERVO_TYPE_R",
    "SERVO_BAUDRATE_L",
    "SERVO_BAUDRATE_R",
    "MOUNT_IMUAHRS",
    "MOUNT_PAD",
    "MODE_ETHER",
    "MODE_FIXED_IP",
    "EEPROM_SET",
    "EEPROM_LOAD",
]

# Settings that silently change robot behavior: (name, risky value, message)
WARNINGS = [
    ("MODE_ESP32_STANDALONE", "1", "Standalone mode: servo communication is DISABLED."),
    ("MOUNT_SERVO_TYPE_L", "0", "L system servo type is NOSERVO."),
    ("MOUNT_SERVO_TYPE_R", "0", "R system servo type is NOSERVO."),
    ("MODE_UDP_RECEIVE", "0", "Not receiving from the PC: the board drives the servos by itself."),
]

# Settings worth knowing but not risky by themselves: (name, value, message)
INFOS = [
    ("UDP_FAILSAFE_MS", "0", "Failsafe disabled: the servos keep their torque when the PC stops sending "
                             "(set UDP_FAILSAFE_MS > 0 to turn the torque off after that many ms)."),
]


def start_editor_helper():
    # Detached so that it keeps running after this task ends; it exits by itself when the editor is closed
    python = env.subst("$PYTHONEXE")  # noqa: F821  (Python of PlatformIO, so "python -m platformio" works)
    cmd = [python, HELPER_PATH, "--project", PROJECT_DIR, "--python", python]
    options = {"stdin": subprocess.DEVNULL, "stdout": subprocess.DEVNULL, "stderr": subprocess.DEVNULL}
    if os.name == "nt":
        options["creationflags"] = subprocess.CREATE_NO_WINDOW | subprocess.CREATE_NEW_PROCESS_GROUP
    else:
        options["start_new_session"] = True
    try:
        subprocess.Popen(cmd, **options)
        print("Build helper started (the editor's Build button runs pio run)")
    except OSError as e:
        print(f"{RED}Cannot start the build helper: {e}{RESET}")


def open_page(path, name):
    if not os.path.exists(path):
        print(f"{RED}{name} not found: {path}{RESET}")
        return 1
    start_editor_helper()
    print(f"Opening {path}")
    if sys.platform == "darwin":
        # File System Access API (save dialog) requires Chrome / Edge
        if subprocess.call(["open", "-a", "Google Chrome", path]) == 0:
            return 0
    webbrowser.open(pathlib.Path(path).as_uri())  # file:///C:/... on Windows
    return 0


def open_config_editor(*args, **kwargs):
    return open_page(EDITOR_PATH, "Config editor")


def open_console(*args, **kwargs):
    return open_page(CONSOLE_PATH, "Console")


def read_defines(path):
    defines = {}
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            m = re.match(r"\s*#define\s+(\w+)\s+([^\s/]+)", line)
            if m:
                defines[m.group(1)] = m.group(2)
    return defines


def print_config_summary():
    if not os.path.exists(CONFIG_PATH):
        print(f"{RED}config.h not found: {CONFIG_PATH}{RESET}")
        return
    defines = read_defines(CONFIG_PATH)
    saved = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(os.path.getmtime(CONFIG_PATH)))

    print(f"{CYAN}===== Meridian config.h (saved {saved}) ====={RESET}")
    for key in SUMMARY_KEYS:
        print(f"  {key:<24} {defines.get(key, '(not defined)')}")
    for items, label, color in ((WARNINGS, "WARNING", RED), (INFOS, "INFO", CYAN)):
        for key, value, message in items:
            current = defines.get(key, "")  # a macro that is not defined is never reported
            if current.isdigit():
                current = str(int(current))  # "00" -> "0"
            if current == value:
                print(f"{color}  {label}: {key} = {value} -> {message}{RESET}")
    # The serial monitor of PlatformIO reads monitor_speed, the firmware uses SERIAL_PC_BPS
    serial_bps = defines.get("SERIAL_PC_BPS", "")
    monitor_speed = str(env.GetProjectOption("monitor_speed", ""))  # noqa: F821
    if serial_bps and monitor_speed and serial_bps != monitor_speed:
        print(f"{RED}  WARNING: SERIAL_PC_BPS = {serial_bps} but monitor_speed = {monitor_speed} in platformio.ini "
              f"-> the serial monitor shows garbage. Set them to the same value.{RESET}")
    print(f"{CYAN}============================================={RESET}")


env.AddCustomTarget(  # noqa: F821
    name="config_editor",
    dependencies=None,
    actions=[open_config_editor],
    title="Open Config Editor",
    description="Open meridian_config_editor.html in Chrome",
    always_build=True,
)

env.AddCustomTarget(  # noqa: F821
    name="console",
    dependencies=None,
    actions=[open_console],
    title="Open Console",
    description="Open Meridian_console_lite.html in Chrome",
    always_build=True,
)

# compile_commands.json for clangd ("pio run -t compiledb"): also list the system headers of the toolchain
# (newlib / libstdc++), which clangd cannot get from xtensa-esp32-elf-g++ (see .clangd)
env.Replace(COMPILATIONDB_INCLUDE_TOOLCHAIN=True)  # noqa: F821

def check_keys():
    """Stops the build if keys.h lacks settings the firmware needs, or if Git tracks keys.h."""
    if os.environ.get("MERIDIAN_KEYS_CHECK", "1") == "0":
        print("keys.h check skipped (MERIDIAN_KEYS_CHECK=0)")
        return
    errors, warnings = mrd_keys.check_keys(CONFIG_PATH, KEYS_PATH)
    if mrd_keys.git_tracked(KEYS_PATH):
        errors.append("keys.h is tracked by Git. It holds the WiFi password: run "
                      "\"git rm --cached Meridian_LITE_for_ESP32/src/keys.h\" (the file itself is kept)")
    for message in warnings:
        print(f"{RED}  WARNING: {message}{RESET}")
    if errors:
        for message in errors:
            print(f"{RED}  ERROR: {message}{RESET}")
        print(f"{RED}Set them in src/keys.h, or with keys.h Settings of meridian_config_editor.html, then build again.{RESET}")
        env.Exit(1)  # noqa: F821


# The editor's Build button starts the helper through meridian-helper://. If the registered helper was moved or
# deleted (the folder was moved / renamed), register this folder's helper again
editor_helper.ensure_registered()

# keys.h is made from the example for any task (the editor needs it before the first build)
created = mrd_keys.ensure_keys(SRC_DIR)
if created:
    print(f"{CYAN}Created src/keys.h from src/keys.h.example. Set your WiFi settings in it.{RESET}")

# Show the summary and check keys.h only for build / upload (not for IntelliSense indexing or custom tasks)
targets = set(COMMAND_LINE_TARGETS)  # noqa: F821
if not targets or targets & {"upload", "buildprog", "checkprogsize"}:
    print_config_summary()
    check_keys()
