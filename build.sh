#!/bin/sh
set -eu
cd "$(dirname "$0")"
venv/bin/python -m PyInstaller --noconfirm --onefile --paths . --collect-all viam src/main.py
tar -czf dist/archive.tar.gz meta.json dist/main
