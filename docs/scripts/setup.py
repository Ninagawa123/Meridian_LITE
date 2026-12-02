
# Setup after cloning: src/keys.h.
# keys.h holds the WiFi password and is not tracked by Git (.gitignore); it is made from the tracked
# src/keys.h.example (placeholders) and never overwritten (tools/mrd_keys.py).

import os
import subprocess
import sys

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
PROJECT = os.path.join(ROOT, "Meridian_LITE_for_ESP32")
KEYS = os.path.join(PROJECT, "src", "keys.h")

# Older versions of this script tracked keys.h with --skip-worktree. Clear that flag, and tell how to untrack it
tracked = subprocess.run(["git", "ls-files", "--error-unmatch", KEYS], cwd=ROOT,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0
if tracked:
    subprocess.run(["git", "update-index", "--no-skip-worktree", KEYS], cwd=ROOT, capture_output=True, text=True)
    print("keys.h is tracked by Git. Untrack it (the file itself is kept):\n"
          "  git rm --cached Meridian_LITE_for_ESP32/src/keys.h")

sys.path.insert(0, os.path.join(PROJECT, "tools"))
import mrd_keys  # noqa: E402

created = mrd_keys.ensure_keys(os.path.join(PROJECT, "src"))
print(f"Created {created} from keys.h.example. Set your WiFi settings in it." if created
      else "keys.h: already there (kept as it is)")
