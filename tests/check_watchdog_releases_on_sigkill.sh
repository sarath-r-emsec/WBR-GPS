#!/bin/bash
# A LAUNCHER KILLED WITH -9 MUST RELEASE THE DAEMON.
#
# gpsd-session.sh states this twice: "whether that holder exited cleanly, was
# Ctrl-C'd, or was killed with -9", and "the failure direction is always
# 'device released', never 'device held by nothing'". Nothing tested it.
#
# check_watchdog_restarts.sh looks adjacent but is not this: it SIGKILLs the
# DAEMON while the launcher stays alive, then releases through a clean
# wbr_gpsd_session_stop. Both paths remove the holder file, so both pass even
# when the lock is wrong.
#
# They were wrong. The holder flock is taken on a descriptor without
# FD_CLOEXEC -- deliberately, so the holder survives drive-survey.sh replacing
# itself with the survey -- and the watchdog is forked afterwards, so it
# inherited the lock it uses to decide whether anyone is still alive. A -9'd
# launcher pinned the daemon indefinitely, holding the GPSDO with TIOCEXCL:
# the precise "device held by nothing" outcome the design says cannot happen.
#
# Keep the socket path SHORT: over 107 bytes and the daemon refuses to bind.
set -uo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BIN="${1:-$REPO/build/wbr-gpsd}"
T="$(mktemp -d /tmp/wbrk.XXXXXX)" || exit 1
LAUNCHER=""
cleanup() {
    [[ -n "$LAUNCHER" ]] && kill -9 "$LAUNCHER" 2>/dev/null
    pkill -f -- "--socket $T/gpsd.sock" 2>/dev/null
    rm -rf "$T"
}
trap cleanup EXIT

fail() { echo "FAIL: $*" >&2; exit 1; }
[[ -x "$BIN" ]] || fail "no daemon binary at $BIN"

# A launcher: registers a holder through the real session script, then sits
# there. setsid so it is not in this script's process group -- killing it must
# be the ONLY thing that ends it.
# shellcheck source=/dev/null
source "$REPO/tests/no_real_device.sh"
# gpsd-session.sh starts the daemon with no device arguments, so without this
# wrapper the test would seize the rig's real receiver with TIOCEXCL.
ISO=$(wbr_gpsd_isolated_daemon "$BIN" "$T") || fail "no isolated daemon wrapper"

cat > "$T/launcher.sh" <<EOF
#!/bin/bash
export WBR_GPSD_SOCK="$T/gpsd.sock"
source "$REPO/tools/gpsd-session.sh"
_wbr_gpsd_binary() { echo "$ISO"; }
wbr_gpsd_session_start
echo \$\$ > "$T/launcher.pid"
sleep 600
EOF
chmod +x "$T/launcher.sh"

setsid nohup bash "$T/launcher.sh" > "$T/launcher.log" 2>&1 < /dev/null &
for _ in $(seq 1 40); do [[ -s "$T/launcher.pid" ]] && break; sleep 0.25; done
LAUNCHER="$(cat "$T/launcher.pid" 2>/dev/null)"
[[ -n "$LAUNCHER" ]] || fail "launcher never started: $(cat "$T/launcher.log" 2>/dev/null)"

DPID="$(pgrep -f -- "--socket $T/gpsd.sock" | head -1)"
[[ -n "$DPID" ]] || fail "daemon never started: $(cat "$T/launcher.log" 2>/dev/null)"
[[ -e "$T/holders/$LAUNCHER" ]] || fail "launcher registered no holder file"
echo "  launcher $LAUNCHER holding, daemon $DPID up"

# -9: no trap can run, no holder file is removed, nothing in the launcher
# participates in the release. Only the watchdog can notice.
# Keep the pid for the assertions; LAUNCHER is only the cleanup handle, and
# blanking it before using it made the final check test the DIRECTORY instead
# of the holder file -- which always exists, so it always "failed".
LPID="$LAUNCHER"
kill -9 "$LAUNCHER"
LAUNCHER=""
echo "  SIGKILLed the launcher"

released=""
for _ in $(seq 1 30); do
    sleep 0.5
    kill -0 "$DPID" 2>/dev/null || { released=1; break; }
done
if [[ -z "$released" ]]; then
    echo "  still held after 15s. Who owns the holder lock:" >&2
    for p in $(pgrep -f "$T" 2>/dev/null) "$DPID" $(pgrep -P "$LPID" 2>/dev/null); do
        ls -l "/proc/$p/fd" 2>/dev/null | grep -q "holders" && \
            echo "    pid=$p $(tr -d '\0' < /proc/$p/comm 2>/dev/null) holds the holder fd" >&2
    done
    fail "a SIGKILLed launcher pinned the daemon -- the watchdog inherited the holder lock"
fi
echo "  daemon released"

[[ -e "$T/holders/$LPID" ]] && fail "holder file survived the prune"
echo "PASS"
