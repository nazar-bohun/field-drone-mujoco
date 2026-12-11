#!/bin/bash
# Both Viam modules use the environment and requirements at the repository root.
set -e
cd "$(dirname "$0")/.."
for candidate in venv/bin/python "$PYTHON" \
    /opt/homebrew/bin/python3.1[0-3] /opt/homebrew/bin/python3 \
    "$HOME"/.homebrew/bin/python3.1[0-3] "$HOME"/.homebrew/bin/python3 \
    "$HOME"/.homebrew/opt/python@3.1*/bin/python3.1* /opt/homebrew/opt/python@3.1*/bin/python3.1* \
    /usr/local/bin/python3.1[0-3] /usr/local/bin/python3 \
    /Library/Frameworks/Python.framework/Versions/3.1*/bin/python3 \
    "$HOME"/.pyenv/shims/python3 "$HOME"/.local/bin/python3* python3.13 python3.12 python3.11 python3.10 python3; do
  if [ -n "$candidate" ] && "$candidate" -c 'import sys; sys.exit(sys.version_info < (3, 10))' >/dev/null 2>&1; then
    bootstrap=("$candidate")
    break
  fi
done
if [ "${#bootstrap[@]}" -eq 0 ]; then
  for uv in "$HOME"/.local/bin/uv "$HOME"/.cargo/bin/uv /opt/homebrew/bin/uv "$HOME"/.homebrew/bin/uv uv; do
    if command -v "$uv" >/dev/null 2>&1; then
      bootstrap=("$uv" run --no-project --python 3.12 python)
      break
    fi
  done
fi
if [ "${#bootstrap[@]}" -eq 0 ]; then
  echo "h2-drone: no Python >= 3.10 or uv found" >&2
  exit 1
fi

# Viam can start both executables together. Release the setup lock before
# starting either long-running module. A failed install is retried next start.
"${bootstrap[@]}" - <<'PY' >&2
import fcntl
from pathlib import Path
import subprocess
import venv

python = Path("venv/bin/python")
stamp = Path("venv/.module-requirements")
with Path("requirements.txt").open("rb") as requirements:
    fcntl.flock(requirements, fcntl.LOCK_EX)
    contents = requirements.read()
    version_check = "import sys; sys.exit(sys.version_info < (3, 10))"
    try:
        usable = subprocess.run([python, "-c", version_check]).returncode == 0
    except OSError:
        usable = False
    if not usable:
        venv.EnvBuilder(with_pip=True, symlinks=True, clear=True).create("venv")
    if not stamp.exists() or stamp.read_bytes() != contents:
        if subprocess.run([python, "-m", "pip", "--version"], stdout=subprocess.DEVNULL).returncode:
            subprocess.run([python, "-m", "ensurepip"], check=True)
        subprocess.run([python, "-m", "pip", "install", "-q", "-r", requirements.name], check=True)
        stamp.write_bytes(contents)
PY
exec venv/bin/python "$@"
