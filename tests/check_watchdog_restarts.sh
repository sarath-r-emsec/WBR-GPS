#!/bin/bash
# The watchdog must RESTART a daemon that dies while a holder still needs it,
# and must still release the device once the last holder is gone.
#
# Runtime test, not a source check: the behaviour lives in a bash loop inside a
# setsid'd subshell, which nothing else exercises. It was previously absent
# altogether -- the watchdog exited when the daemon died, so a crash mid-survey
# lost position for the rest of the drive.
#
# Uses a private socket directory under /tmp. That path has to stay SHORT: a
# unix socket path is capped at 108 bytes and the daemon refuses longer ones.
set -uo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BIN="${1:-$REPO/build/wbr-gpsd}"
T="$(mktemp -d /tmp/wbrwd.XXXXXX)" || exit 1
trap 'rm -rf "$T"' EXIT

fail() { echo "FAIL: $*" >&2; exit 1; }

[[ -x "$BIN" ]] || fail "no daemon binary at $BIN"

export WBR_GPSD_SOCK="$T/gpsd.sock"
# _wbr_gpsd_binary() prefers /usr/local/bin; point it at the build under test.
mkdir -p "$T/bin" && ln -sf "$BIN" "$T/bin/wbr-gpsd"
export PATH="$T/bin:$PATH"

# shellcheck source=/dev/null
source "$REPO/tools/gpsd-session.sh"

# The sourced helper prefers /usr/local/bin/wbr-gpsd; override so the test
# supervises the binary it was handed rather than whatever is installed.
_wbr_gpsd_binary() { echo "$BIN"; }

wbr_gpsd_session_start
_wbr_gpsd_answering || fail "daemon did not come up"

first=$(pgrep -f -- "--socket $WBR_GPSD_SOCK" | head -1)
[[ -n "$first" ]] || fail "could not find the daemon pid"
echo "  daemon up, pid $first"

# --- kill it the way a crash would, with the holder still in place ---------
kill -9 "$first" 2>/dev/null
echo "  SIGKILLed the daemon; holder $$ is still alive"

restarted=""
for _ in $(seq 1 40); do
    sleep 0.5
    cur=$(pgrep -f -- "--socket $WBR_GPSD_SOCK" | head -1)
    if [[ -n "$cur" && "$cur" != "$first" ]]; then restarted="$cur"; break; fi
done
[[ -n "$restarted" ]] || fail "watchdog did not restart the daemon (this is the defect)"
echo "  restarted as pid $restarted"
_wbr_gpsd_answering || fail "restarted daemon is not answering"

# --- and the release path must still work ---------------------------------
wbr_gpsd_session_stop
gone=""
for _ in $(seq 1 20); do
    sleep 0.5
    kill -0 "$restarted" 2>/dev/null || { gone=1; break; }
done
[[ -n "$gone" ]] || fail "daemon outlived its last holder"
echo "  released after the last holder went away"

echo "PASS"
