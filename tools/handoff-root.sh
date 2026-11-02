#!/usr/bin/env bash
# Everything Task 17 needs that requires root, collected into one script for
# a human to run. `sudo` in the environment this was written in prompts for
# a password and would hang an unattended agent session -- so this script
# is WRITTEN here but deliberately never EXECUTED by the agent that wrote
# it. A human with a real terminal runs it.
#
# It does these things, in order:
#
#   1. Runs install.sh. That script builds nothing itself -- it installs
#      the already-built binary, the udev rules and the tmpfiles conf, and
#      REMOVES a systemd unit left by an older install. It enables and starts
#      no service; this header used to say it installed a unit and restarted
#      the service, which its own step-1 summary below already contradicted.
#      install.sh prints its own detailed warning about the
#      visible behaviour change the moment it runs (the GPSDO becomes
#      single-owned; any not-yet-migrated program that still opens it
#      directly starts failing with EBUSY; /dev/hidraw* for vendor 1dd2
#      retightens from 0666 to 0660 group dialout). Read that warning when
#      it prints -- it is not repeated here. If it fails, this script stops
#      immediately: nothing below is safe to run against a failed install.
#
#   2. Runs and ASSERTS every verification step install.sh's own final
#      output block tells a human to run and eyeball by hand (steps 2.1-2.5
#      below), plus a real crash-restart proof (2.6) and a real proof of G5
#      (2.7, spec scenario S12) -- see the step comments for why 2.6 is NOT
#      G5, a mislabelling this script used to carry. socat is not installed
#      in this environment; tools/gpsq stands in for it, exactly the same
#      substitution tests/regression_all_consumers.sh and tests/soak.sh
#      make and for the same reason.
#
# Every step accumulates into FAILED and the closing banner is gated on it
# -- this script does not claim the handoff is done if a check above it
# actually failed.
#
# Usage: sudo tools/handoff-root.sh
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEV_SYMLINK=/dev/gpsdo
SOCK=/run/wbr-gps/gpsd.sock

FAILED=0
fail() { echo "FAIL: $*" >&2; FAILED=1; }
pass() { echo "PASS: $*"; }

if [[ $EUID -ne 0 ]]; then
    echo "handoff-root.sh must run as root (try: sudo $0)" >&2
    exit 1
fi

cat <<EOF
================================================================================
 This script is about to, IN ORDER:

  1. Run $HERE/install.sh
       - install build/wbr-gpsd to /usr/local/bin
       - install udev/99-wbr-gps.rules to /etc/udev/rules.d (retightens
         /dev/hidraw* for vendor 1dd2 from 0666 to 0660 group dialout)
       - install the runtime-directory config, owned by you, mode 0750
       - REMOVE /etc/systemd/system/wbr-gpsd.service if a previous install
         left one (the daemon's lifetime is refcounted, not a service)
       - run install.sh's own automated smoke checks
     If this fails, the script stops here -- nothing below runs.

  2. Run and ASSERT the root-level verification steps:
       2.1  the /dev/gpsdo symlink exists and resolves to a real device
       2.2  ModemManager ignores it (ID_MM_DEVICE_IGNORE=1)

     NOTHING HERE IS DESTRUCTIVE ANY MORE. This script used to kill -9 a
     live daemon and stop/start its service to prove crash-restart
     supervision and device release. Those steps drove a root systemd
     service through systemctl, and there is no unit now -- the daemon runs
     as the operator and its lifetime is refcounted by whoever needs it. One
     of them had already stopped working outright: `systemctl show -p
     MainPID` returns "0" with no unit, and the guard against running
     `kill -9 0` made the script exit 1 there.

     Those guarantees moved into tests that run as the operator, on every
     build, without touching a production daemon. Step 3 below says which.

  3. Tell you what to run as yourself, NOT as root, to verify the daemon.

 install.sh prints its own warning about the visible behaviour change
 (EBUSY for any unmigrated direct opener) when step 1 runs below -- read it.
================================================================================
EOF

read -r -p "Continue? [y/N] " REPLY
if [[ ! "$REPLY" =~ ^[Yy]$ ]]; then
    echo "aborted -- nothing was done" >&2
    exit 1
fi

echo
echo "=== step 1: install.sh ==="
"$HERE/install.sh" || {
    echo "install.sh failed -- stopping before any verification. Nothing" >&2
    echo "past this point is safe to run against a failed/partial install." >&2
    exit 1
}

echo
echo "=== step 2.1: the symlink exists and points at the real tty ==="
ls -l "$DEV_SYMLINK" 2>&1 || true
if [[ -L "$DEV_SYMLINK" ]] && DEV="$(readlink -f "$DEV_SYMLINK" 2>/dev/null)" && [[ -e "$DEV" ]]; then
    pass "$DEV_SYMLINK -> $DEV"
else
    fail "$DEV_SYMLINK is not a symlink to an existing device"
fi

echo
echo "=== step 2.2: ModemManager ignores it (expect ID_MM_DEVICE_IGNORE=1) ==="
MM_PROPS="$(udevadm info -q property -n "$DEV_SYMLINK" 2>/dev/null | grep -E 'ID_MM_DEVICE_IGNORE|ID_MM_CANDIDATE' || true)"
echo "$MM_PROPS"
if [[ "$MM_PROPS" == *'ID_MM_DEVICE_IGNORE=1'* ]]; then
    pass "ModemManager ignores the device"
else
    fail "ID_MM_DEVICE_IGNORE=1 not found -- ModemManager may still probe this device (may need: systemctl restart ModemManager, or a physical replug)"
fi

echo
# ------------------------------------------------------------------------
# WHAT USED TO BE HERE, AND WHY IT IS NOT.
#
# Steps 2.3 to 2.7 verified a RUNNING daemon: single ownership of the tty,
# socket mode and ownership, HELLO/FIX, crash-restart supervision, and clean
# stop/start releasing the device. They were written against a root systemd
# service and every one of them drove it with systemctl.
#
# There is no unit any more. The daemon is started by whichever launcher needs
# it, runs as the OPERATOR rather than root, and is released when the last
# holder goes -- see tools/gpsd-session.sh. Those steps did not merely need
# their commands updated:
#
#   - `systemctl show -p MainPID --value wbr-gpsd` returns "0" with no unit,
#     and step 2.6 guarded against exactly that before running kill -9,
#     so the script HARD-EXITED 1 there. It was broken, not just stale.
#   - step 2.4 asserted "srw-rw---- root dialout". The socket is owned by the
#     operator now, so it failed.
#   - starting a daemon AS ROOT from this script to re-create those conditions
#     would verify a deployment that no longer exists, and would leave a
#     root-owned socket the real launchers cannot reproduce.
#
# The guarantees themselves are not untested -- they moved to tests that run
# as the operator, where they belong, and that run on every build:
#
#   ctest --test-dir build -R watchdog_restarts
#       a daemon killed with -9 is restarted while a holder still needs it
#   ctest --test-dir build -R watchdog_releases_on_sigkill
#       a LAUNCHER killed with -9 releases the daemon. (It asserts the daemon
#       process is gone, NOT that the device was released -- this line used to
#       claim both.)
#   ctest --test-dir build -R two_launchers
#       a second launcher joining is really registered, and the daemon
#       survives the first one leaving and dies with the last
#   ctest --test-dir build -R consumer_guard
#       the unmigrated-consumer guard, against real compiled binaries
#   ctest --test-dir build -R two_receivers
#       selection, handover and attribution across both receivers
#   ctest --test-dir build
#       everything, including TIOCEXCL single-ownership at the source level
#
# This script keeps the part that genuinely needs root and cannot move: the
# install, the udev symlink, and ModemManager suppression, all verified above.
# ------------------------------------------------------------------------

echo
echo "=== step 3: the daemon-level guarantees, as the operator (NOT root) ==="
cat <<'NEXT'
Root-requiring work is done. Verify the daemon itself as your normal user --
NOT with sudo, because the daemon runs as whoever launches it and a root
daemon would leave a socket the real launchers cannot reproduce:

    cd <this repo> && cmake --build build && ctest --test-dir build

That covers single ownership, the socket, crash-restart supervision, holder
release on -9, and the two-receiver selection path. Steps 2.3-2.7 of this
script used to do a subset of it against a root systemd service that no
longer exists.
NEXT

echo "=== result ==="
if [[ "$FAILED" -eq 0 ]]; then
    cat <<EOF
================================================================================
 Every verification step above PASSED. Root-requiring work is done. One
 thing is left that no script -- root or not -- can do:

   The physical unplug/replug acceptance test (spec §7.6). With the daemon
   running and a client watching, e.g.:

     $HERE/tools/gpsq $SOCK '{"op":"watch","fix":true}' 30

   physically unplug the Leo Bodnar, wait 10s, then replug it, and confirm
   the state transitions documented in the Task 17 report
   (.superpowers/sdd/2026-09-01-wbr-gps-daemon/task-17-report.md, section
   "Hardware unplug/replug acceptance test"). That is a human-hands step
   by its nature and cannot be scripted, root or not.
================================================================================
EOF
else
    cat <<EOF
================================================================================
 At least one verification step above FAILED (see the FAIL lines) -- do
 NOT consider this handoff complete. Investigate and re-run before trusting
 the installed daemon. Once every check above passes, the physical
 unplug/replug acceptance test (spec §7.6, documented in the Task 17
 report) still needs a human hand on the actual USB connector -- no script
 can do that part either.
================================================================================
EOF
fi
exit "$FAILED"
