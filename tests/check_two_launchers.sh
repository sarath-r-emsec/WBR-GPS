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
# (2) is the one that matters, and the first version of it DID NOT WORK.
#
# It polled the holder count every 0.1 s and, once a second holder appeared,
# flock'd each published file. Review measured why that can never catch the
# race: a joining launcher takes ~70-100 ms to reach publish, so the publish
# always lands inside a sleep and the check always arrives ~98 ms afterwards --
# long after the ~0.5-3 ms unlocked window has closed. Reintroducing
# publish-before-lock with a window widened to 50 ms STILL passed, printing
# "every published holder was locked when it appeared", while an external
# sampler watching the same run recorded 22 unlocked published holders over
# 5520 observations.
#
# So the lock state is now sampled CONTINUOUSLY and fork-free for the whole
# join loop, rather than once per join after a sleep. Any published holder that
# can be flocked is, at that instant, indistinguishable from a dead one, which
# is exactly what the watchdog's prune decides on.
set -uo pipefail

BIN="${1:?usage: check_two_launchers.sh /path/to/wbr-gpsd}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"

T="$(mktemp -d)"
FAILED=0
L1=""; L2=""
cleanup() {
    [[ -n "${SAMPLER:-}" ]] && kill "$SAMPLER" 2>/dev/null
    [[ -n "$L1" ]] && { kill -9 "$L1" 2>/dev/null; pkill -9 -P "$L1" 2>/dev/null; }
    [[ -n "$L2" ]] && { kill -9 "$L2" 2>/dev/null; pkill -9 -P "$L2" 2>/dev/null; }
    pkill -9 -f -- "--socket $T/gpsd.sock" 2>/dev/null
    rm -rf "$T"
    return 0
}
trap cleanup EXIT

fail() { echo "FAIL: $*" >&2; FAILED=1; }
ok()   { echo "  $*"; }

# PUBLISHED holders only -- a glob, deliberately, not `find`.
#
# `find -mindepth 1` counts DOTFILES, and registration creates .reg.<pid>
# before renaming it into place. Review measured the consequence: a launcher
# mutated to create that temp file and never publish still satisfied
# "20/20 joins registered". The watchdog's prune and the lock check both use a
# glob, so this counter must too, or the test and the code it tests disagree
# about what a holder is.
holders_n() { local n=0 f; for f in "$T"/holders/*; do [[ -e "$f" ]] && n=$((n + 1)); done; printf '%s\n' "$n"; }
daemon_pid() { pgrep -f -- "--socket $T/gpsd.sock" 2>/dev/null | head -1; }

# A launcher: registers, then sits. Uses the real session functions against a
# private directory, so the live /run/wbr-gps is untouched.
# WBR_GPSD_BIN USED TO BE EXPORTED HERE AND NOTHING READ IT.
#
# gpsd-session.sh has no WBR_GPSD_BIN: _wbr_gpsd_binary() returns
# /usr/local/bin/wbr-gpsd whenever that is executable, so this test silently
# supervised the INSTALLED daemon and ignored the one passed as $1. It passed
# only because the install happened to match the build. On a machine where the
# two differ -- i.e. exactly when testing an uninstalled change -- it would
# have reported PASS for code that was never run. Both sibling watchdog tests
# override the function instead; this one now does too.
#
# The override also routes through the isolation wrapper: gpsd-session.sh
# starts the daemon with no device arguments, so without it the test claims
# the rig's real receiver exclusively for its whole 25-second run.
# shellcheck source=/dev/null
source "$REPO/tests/no_real_device.sh"
ISO=$(wbr_gpsd_isolated_daemon "$BIN" "$T") || { echo "FAILED: no isolated daemon wrapper" >&2; exit 1; }

cat > "$T/launcher.sh" <<EOF
#!/usr/bin/env bash
export WBR_GPSD_DIR="$T"
export WBR_GPSD_SOCK="$T/gpsd.sock"
export WBR_GPSD_HOLDERS="$T/holders"
WBR_GPSD_CONSUMERS=()
source "$REPO/tools/gpsd-session.sh"
_wbr_gpsd_binary() { echo "$ISO"; }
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

# The continuous lock sampler. Fork-free on purpose: one flock(1) per file per
# pass costs more than the window being hunted.
cat > "$T/locksampler.py" <<'PY'
import fcntl, glob, os, sys, time
holders, out, secs = sys.argv[1], sys.argv[2], float(sys.argv[3])
deadline = time.time() + secs

# The result file is created IMMEDIATELY and written line-buffered as hits are
# found, not assembled at the end. The caller kills this process as soon as the
# join loop is done, so anything deferred to after the loop is never written --
# which is exactly how the first version of this sampler came to report
# "no result file" on every run, clean code and mutated code alike.
with open(out, "w", buffering=1) as f:
    seen = set()
    while time.time() < deadline:
        for path in glob.glob(os.path.join(holders, "*")):   # a glob skips dotfiles
            try:
                fd = os.open(path, os.O_RDONLY)
            except OSError:
                continue
            try:
                # The same question the watchdog's prune asks: can this be
                # locked? If it can, it reads as dead -- and a PUBLISHED holder
                # must never read as dead.
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                name = os.path.basename(path)
                if name not in seen:
                    seen.add(name)
                    f.write("%s was unlocked while published\n" % name)
                fcntl.flock(fd, fcntl.LOCK_UN)
            except OSError:
                pass
            finally:
                os.close(fd)
PY

SAMPLER=""
if command -v python3 >/dev/null 2>&1; then
    python3 -I "$T/locksampler.py" "$T/holders" "$T/unlocked.txt" \
            "$((JOINS * 3 + 30))" >"$T/sampler.log" 2>&1 &
    SAMPLER=$!
fi

for _ in $(seq 1 "$JOINS"); do
    setsid nohup bash "$T/launcher.sh" >"$T/l2.log" 2>&1 </dev/null &
    L2=$!
    found=""
    for _ in $(seq 1 40); do
        if [[ "$(holders_n)" -ge 2 ]]; then found=1; break; fi
        sleep 0.1
    done
    [[ -z "$found" ]] && missing=$((missing + 1))
    kill -9 "$L2" 2>/dev/null; pkill -9 -P "$L2" 2>/dev/null
    L2=""
    for _ in $(seq 1 30); do
        [[ "$(holders_n)" -le 1 ]] && break
        sleep 0.1
    done
done

if [[ -n "$SAMPLER" ]]; then
    kill "$SAMPLER" 2>/dev/null
    wait "$SAMPLER" 2>/dev/null
    SAMPLER=""
fi

if [[ "$missing" -ne 0 ]]; then
    fail "$missing/$JOINS joining launchers never registered a PUBLISHED holder"
else
    ok "$JOINS/$JOINS joins registered"
fi
# A skipped check is how the previous version of this assertion came to prove
# nothing, so refuse rather than pass when the sampler could not run.
if ! command -v python3 >/dev/null 2>&1; then
    fail "python3 not found -- the lock sampler could not run, and it is not optional"
elif [[ ! -f "$T/unlocked.txt" ]]; then
    fail "the lock sampler produced no result file -- check $T/sampler.log"
elif [[ -s "$T/unlocked.txt" ]]; then
    fail "published holder(s) observed UNLOCKED -- prunable while their launcher lives:"
    sed -n '1,5p' "$T/unlocked.txt" >&2
else
    ok "no published holder was ever sampled unlocked, across $JOINS joins"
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
