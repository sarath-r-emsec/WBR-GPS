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
# No PATH games: _wbr_gpsd_binary() never consults PATH (it tests an absolute
# path, then paths relative to the repo), so a symlink in a private bin dir did
# nothing. The override below is what actually selects the binary.

# shellcheck source=/dev/null
source "$REPO/tools/gpsd-session.sh"
# shellcheck source=/dev/null
source "$REPO/tests/no_real_device.sh"

# The sourced helper prefers /usr/local/bin/wbr-gpsd; override so the test
# supervises the binary it was handed rather than whatever is installed.
#
# Routed through the isolation wrapper, because gpsd-session.sh starts the
# daemon with NO device arguments: without this the daemon claims whatever
# receiver is plugged into the machine, exclusively, for the whole test.
ISO=$(wbr_gpsd_isolated_daemon "$BIN" "$T") || fail "no isolated daemon wrapper"
_wbr_gpsd_binary() { echo "$ISO"; }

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

# --- a forged, unlocked holder must not pin the daemon --------------------
#
# The old scheme pruned by `kill -0 <filename>`, so `touch holders/1` held the
# daemon open forever: pid 1 is always alive. Same for any live pid, and a
# recycled pid did it by accident. A holder is now proven by a LOCK, so an
# unlocked file is evicted whatever it is called.
HOLDERS="$(dirname "$WBR_GPSD_SOCK")/holders"

# The forged name must be a pid that is ALIVE AND OURS. Neither "1" nor a
# made-up number discriminates: kill -0 on pid 1 fails with EPERM for an
# unprivileged watchdog, and a nonexistent pid fails outright -- so both get
# pruned even by the old, broken pid-based rule, and a test using them passes
# against the defect it is meant to catch. Measured: it did.
sleep 600 &
DECOY=$!
: >"$HOLDERS/$DECOY"
kill -0 "$DECOY" 2>/dev/null || fail "decoy process is not alive"
echo "  planted an unlocked holder named for live pid $DECOY"

pruned=""
for _ in $(seq 1 20); do
    sleep 0.5
    [[ -e "$HOLDERS/$DECOY" ]] || { pruned=1; break; }
done
kill -9 "$DECOY" 2>/dev/null
wait "$DECOY" 2>/dev/null
[[ -n "$pruned" ]] || fail "an unlocked holder naming a live pid pinned the daemon -- pid-based pruning is back"
echo "  pruned: a holder is proven by its lock, not by its name"
# ...and OUR holder, which does hold a lock, survived all of that.
kill -0 "$restarted" 2>/dev/null || fail "daemon died while a real holder was alive"
echo "  the real, locked holder was left alone"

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
