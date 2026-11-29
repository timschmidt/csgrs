#!/usr/bin/env bash
# Preserve the shell entry point for the root example smoke check.
exec python3 "$(dirname "$0")/run-examples.py"
