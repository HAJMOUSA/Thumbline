#!/usr/bin/env bash
# Program Debug/ThumpLine.out over the LaunchPad XDS110 with DSLite: erase, flash, verify.
# Prints "FLASH OK" and exits 0 only when DSLite reports successful verification.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
DSLITE="${DSLITE:-C:/ti/ccs2110/ccs/ccs_base/DebugServer/bin/DSLite.exe}"
CCXML="$ROOT/targetConfigs/MSPM0G3105.ccxml"
IMAGE="$ROOT/Debug/ThumpLine.out"

[ -f "$IMAGE" ] || { echo "No image at $IMAGE - build first."; echo "FLASH FAILED"; exit 1; }
[ -f "$DSLITE" ] || { echo "DSLite not found at $DSLITE (set DSLITE=...)."; echo "FLASH FAILED"; exit 1; }

log="$(mktemp)"
trap 'rm -f "$log"' EXIT

if "$DSLITE" flash -c "$CCXML" -e -f -v "$IMAGE" >"$log" 2>&1 \
   && grep -q "verification successful" "$log"; then
    grep -E "Loading Program|PT_LOAD|verification successful" "$log" | sort -u
    echo "FLASH OK"
else
    tail -n 25 "$log"
    echo "FLASH FAILED"
    exit 1
fi
