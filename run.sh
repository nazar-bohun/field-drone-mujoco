#!/bin/bash
exec bash "$(dirname "$0")/tools/run-module.sh" src/main.py "$@"
