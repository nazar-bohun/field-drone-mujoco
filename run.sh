#!/bin/bash
# Local-module entrypoint: builds a venv (Python >= 3.10) on first start, then runs the module.
cd "$(dirname "$0")"
ok() { "$1" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 10) else 1)' >/dev/null 2>&1; }
if [ ! -x venv/bin/python ] || ! ok venv/bin/python; then
  rm -rf venv
  PY=""
  for c in "$PYTHON" \
      /opt/homebrew/bin/python3.1[0-3] /opt/homebrew/bin/python3 \
      "$HOME"/.homebrew/bin/python3.1[0-3] "$HOME"/.homebrew/bin/python3 \
      "$HOME"/.homebrew/opt/python@3.1*/bin/python3.1* /opt/homebrew/opt/python@3.1*/bin/python3.1* \
      /usr/local/bin/python3.1[0-3] /usr/local/bin/python3 \
      /Library/Frameworks/Python.framework/Versions/3.1*/bin/python3 \
      "$HOME"/.pyenv/shims/python3 "$HOME"/.local/bin/python3* python3.13 python3.12 python3.11 python3.10 python3; do
    [ -n "$c" ] && [ -x "$(command -v "$c" 2>/dev/null)" ] && ok "$c" && { PY="$c"; break; }
  done
  if [ -n "$PY" ]; then
    echo "h2-drone: creating venv with $PY" >&2
    "$PY" -m venv venv >&2 || exit 1
  else
    UV=""
    for u in "$HOME"/.local/bin/uv "$HOME"/.cargo/bin/uv /opt/homebrew/bin/uv "$HOME"/.homebrew/bin/uv uv; do
      [ -x "$(command -v "$u" 2>/dev/null)" ] && { UV="$u"; break; }
    done
    [ -n "$UV" ] || { echo "h2-drone: no Python >= 3.10 and no uv found" >&2; exit 1; }
    echo "h2-drone: creating venv with $UV (Python 3.12)" >&2
    "$UV" venv --python 3.12 --seed venv >&2 || exit 1
  fi
  venv/bin/python -m pip install -q -r requirements.txt >&2 || { rm -rf venv; exit 1; }
fi
exec venv/bin/python src/main.py "$@"
