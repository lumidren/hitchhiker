#!/usr/bin/env bash
# Runs one heavy job at a time on this machine (cargo builds, benchmarks, routing, rendering).
#
#   scripts/heavy.sh <command> [args...]
#
# Waits until no other heavy job of this repository holds the lock, runs the command, releases the lock.
# A lock older than 90 minutes is treated as left over from a killed job and is taken.
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
LOCK="$ROOT/.heavy.lock"
while ! mkdir "$LOCK" 2>/dev/null; do
  if [ -d "$LOCK" ] && [ -n "$(find "$LOCK" -maxdepth 0 -mmin +90 2>/dev/null)" ]; then
    rmdir "$LOCK" 2>/dev/null
    continue
  fi
  sleep 3
done
trap 'rmdir "$LOCK" 2>/dev/null' EXIT
"$@"
