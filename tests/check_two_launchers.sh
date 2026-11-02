#!/usr/bin/env bash
#
# TWO CONCURRENT LAUNCHERS, which nothing tested.
#
# Both watchdog tests use exactly one launcher, and the whole point of
# reference counting is more than one: the GUI holds the daemon, drive-survey
# joins it, and the daemon must outlive whichever leaves first. Review found a
# race in precisely that path -- a joining launcher's holder file was created
# UNLOCKED for the few milliseconds before flock(1) took the lock, which is
# exactly the state the prune classifies as dead, so the watchdog deleted it.
# The launcher then locked an orphaned inode and reported "joined as holder
# <pid>" having registered nothing, and the daemon died when the first
# launcher left -- mid-survey, with the second still running.
#
# Three things are asserted:
#   1. a joining launcher is actually registered
#   2. every PUBLISHED holder is locked the moment it appears
#   3. the daemon survives the first launcher leaving and dies with the last
#
# (2) is the one that matters. The race is only ~0.1-0.4% per join against a
# 1 Hz poll, so counting joins would miss a regression most of the time;
# checking that a visible holder is never unlocked fails deterministically if
# the create/lock/publish ordering regresses.
set -uo pipefail

BIN="${1:?usage: check_two_launchers.sh /path/to/wbr-gpsd}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"

T="$(mktemp -d)"
FAILED=0
L1=""; L2=""
cleanup() {
    [[ -n "$L1" ]] && { kill -9 "$L1" 2>/dev/null; pkill -9 -P "$L1" 2>/dev/null; }
    [[ -n "$L2" ]] && { kill -9 "$L2" 2>/dev/null; pkill -9 -P "$L2" 2>/dev/null; }
    pkill -9 -f -- "--socket $T/gpsd.sock" 2>/dev/null
    rm -rf "$T"
    return 0
}
trap cleanup EXIT

fail() { echo "FAIL: $*" >&2; FAILED=1; }
ok()   { echo "  $*"; }

holders_n() { find "$T/holders" -mindepth 1 -maxdepth 1 2>/dev/null | wc -l; }
daemon_pid() { pgrep -f -- "--socket $T/gpsd.sock" 2>/dev/null | head -1; }

# A launcher: registers, then sits. Uses the real session functions against a
# private directory, so the live /run/wbr-gps is untouched.
cat > "$T/launcher.sh" <<EOF
#!/usr/bin/env bash
export WBR_GPSD_DIR="$T"
export WBR_GPSD_SOCK="$T/gpsd.sock"
export WBR_GPSD_HOLDERS="$T/holders"
export WBR_GPSD_BIN="$BIN"
WBR_GPSD_CONSUMERS=()
source "$REPO/tools/gpsd-session.sh"
wbr_gpsd_session_start
trap wbr_gpsd_session_stop EXIT
sleep 600
EOF
chmod +x "$T/launcher.sh"

echo "==> launcher 1 starts the daemon"
setsid nohup bash "$T/launcher.sh" >"$T/l1.log" 2>&1 </dev/null &
L1=$!
for _ in $(seq 1 60); do [[ -n "$(daemon_pid)" ]] && break; sleep 0.25; done
if [[ -z "$(daemon_pid)" ]]; then
    fail "daemon never came up"
    sed -n '1,8p' "$T/l1.log" >&2
    echo FAILED >&2
    exit 1
fi
ok "daemon $(daemon_pid) up, holders: $(holders_n)"

echo "==> a joining launcher must register, and its holder must never be unlocked"
JOINS="${JOINS:-20}"
missing=0
unlocked=0
for _ in $(seq 1 "$JOINS"); do
    setsid nohup bash "$T/launcher.sh" >"$T/l2.log" 2>&1 </dev/null &
    L2=$!
    found=""
    for _ in $(seq 1 40); do
        if [[ "$(holders_n)" -ge 2 ]]; then found=1; break; fi
        sleep 0.1
    done
    if [[ -z "$found" ]]; then
        missing=$((missing + 1))
    else
        # Every published holder must be locked. An unlocked one IS the race:
        # prunable while its launcher is alive and still needs the daemon.
        for f in "$T"/holders/*; do
            [[ -e "$f" ]] || continue
            if flock -x -n "$f" true 2>/dev/null; then
                unlocked=$((unlocked + 1))
                ok "holder ${f##*/} was UNLOCKED while published"
            fi
        done
    fi
    kill -9 "$L2" 2>/dev/null; pkill -9 -P "$L2" 2>/dev/null
    L2=""
    for _ in $(seq 1 30); do
        [[ "$(holders_n)" -le 1 ]] && break
        sleep 0.1
    done
done

if [[ "$missing" -ne 0 ]]; then
    fail "$missing/$JOINS joining launchers never registered a holder"
else
    ok "$JOINS/$JOINS joins registered"
fi
if [[ "$unlocked" -ne 0 ]]; then
    fail "$unlocked published holder(s) were unlocked -- prunable while live"
else
    ok "every published holder was locked when it appeared"
fi

echo "==> the daemon must survive launcher 1 leaving while launcher 2 holds"
setsid nohup bash "$T/launcher.sh" >"$T/l2.log" 2>&1 </dev/null &
L2=$!
for _ in $(seq 1 40); do [[ "$(holders_n)" -ge 2 ]] && break; sleep 0.1; done
[[ "$(holders_n)" -ge 2 ]] || fail "second holder not registered for the survival check"

kill -9 "$L1" 2>/dev/null; pkill -9 -P "$L1" 2>/dev/null
L1=""
sleep 3
if [[ -z "$(daemon_pid)" ]]; then
    fail "daemon DIED when the first launcher left, with the second still alive"
else
    ok "daemon still up after launcher 1 was -9'd"
fi

echo "==> and it must die with the LAST launcher"
kill -9 "$L2" 2>/dev/null; pkill -9 -P "$L2" 2>/dev/null
L2=""
gone=""
for _ in $(seq 1 80); do
    [[ -z "$(daemon_pid)" ]] && { gone=1; break; }
    sleep 0.25
done
if [[ -z "$gone" ]]; then
    fail "daemon still holding the device with no launchers left"
else
    ok "daemon released after the last launcher went away"
fi

if [[ "$FAILED" -ne 0 ]]; then echo "FAILED" >&2; exit 1; fi
echo "PASS"
