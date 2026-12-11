#!/usr/bin/env python3
"""Rename the module from simjam-template to your team's module name.

Run it once, from the repo's root, before you register the module:

    python3 scripts/rename.py <your-module>

It writes hackathons:<your-module> into meta.json, the code, both machine
configs and the README, and points meta.json's url at your fork.
"""

import json
import re
import subprocess
import sys
from pathlib import Path
from typing import Optional

OLD = "simjam-template"
ROOT = Path(__file__).resolve().parent.parent
FILES = [
    "meta.json",
    "src/models/simjam_test.py",
    "machine-configs/mujoco.json",
    "machine-configs/isaac.json",
    "README.md",
]
NAME = re.compile(r"^[a-z0-9]+(-[a-z0-9]+)*$")


def fork_url() -> Optional[str]:
    """The GitHub URL of this checkout's origin remote, or None."""
    try:
        remote = subprocess.run(
            ["git", "-C", str(ROOT), "remote", "get-url", "origin"],
            capture_output=True, text=True, check=True,
        ).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None
    m = re.match(r"^(?:https://github\.com/|git@github\.com:)([^/]+/[^/]+?)(?:\.git)?/?$", remote)
    return f"https://github.com/{m.group(1)}" if m else None


def main() -> int:
    if len(sys.argv) != 2:
        print("Usage: python3 scripts/rename.py <your-module>", file=sys.stderr)
        return 2
    new = sys.argv[1]
    if not NAME.match(new):
        print(f"{new!r} isn't a valid name: use lowercase letters, digits and single hyphens, "
              "starting and ending with a letter or digit.", file=sys.stderr)
        return 2
    if new == OLD:
        print(f"Pick a name other than {OLD}.", file=sys.stderr)
        return 2

    meta = ROOT / "meta.json"
    if OLD not in meta.read_text():
        print(f"meta.json no longer mentions {OLD}: this repo has already been renamed.", file=sys.stderr)
        return 1

    for rel in FILES:
        path = ROOT / rel
        text = path.read_text()
        count = text.count(OLD)
        path.write_text(text.replace(OLD, new))
        print(f"{rel}: {count} replaced")

    url = fork_url()
    data = json.loads(meta.read_text())
    if url:
        data["url"] = url
        meta.write_text(json.dumps(data, indent=2) + "\n")
        print(f"meta.json: url set to {url}")
    else:
        print("meta.json: set \"url\" to your repo's GitHub URL by hand (no GitHub origin remote found).")

    print(f"\nYour module is hackathons:{new}. Next, register it:")
    print(f"  viam module create --name {new} --public-namespace hackathons")
    print("  viam module update")
    return 0


if __name__ == "__main__":
    sys.exit(main())
