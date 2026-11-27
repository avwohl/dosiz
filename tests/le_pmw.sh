#!/bin/sh
# A PMODE/W-stubbed LE .exe must run on dosiz's native LE loader:
#   stdout "pm32-ah09" (INT 21h AH=09 takes EDX in 32-bit PM),
#   guest stderr "pm32-stderr" in the DOSIZ_STDERR_FILE file,
#   exit code 7.
# Usage: tests/le_pmw.sh [path-to-dosiz]      (default build/dosiz)
here=$(cd "$(dirname "$0")" && pwd)
dosiz=${1:-$here/../build/dosiz}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cd "$tmp" || exit 2
cp "$here/LE_PMW.EXE" .
DOSIZ_STDERR_FILE="$tmp/guest.err" timeout 20 "$dosiz" LE_PMW.EXE >out.txt 2>dosiz.log
rc=$?
fail=0
[ "$rc" = 7 ] || { echo "FAIL exit code $rc, want 7"; fail=1; }
[ "$(tr -d '\r' < out.txt)" = "pm32-ah09" ] || { echo "FAIL stdout: $(od -c out.txt | head -3)"; fail=1; }
[ "$(cat guest.err 2>/dev/null)" = "pm32-stderr" ] || { echo "FAIL guest stderr: $(cat guest.err 2>&1)"; fail=1; }
grep -q "pm32-stderr" dosiz.log && { echo "FAIL guest stderr leaked to dosiz stderr"; fail=1; }
[ $fail = 0 ] && echo "le_pmw: OK"
exit $fail
