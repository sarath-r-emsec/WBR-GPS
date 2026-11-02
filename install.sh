#!/usr/bin/env bash
# Install wbr-gpsd, its udev rules and its runtime directory. Requires root.
#
# Re-running this script will not corrupt or duplicate anything on disk --
# install(1) overwrites, udevadm reload/trigger are stateless, and the
# 99-leobodnar.rules supersession is guarded so it only fires once.
#
# IT DOES NOT TOUCH A RUNNING DAEMON, and that is the thing to watch for.
# This script used to end in an unconditional `systemctl restart`, which was
# how a rebuilt binary actually reached memory. There is no unit any more, so
# nothing here replaces a daemon that is already running: install a new
# binary while one is up and the OLD code keeps serving every client until
# the last holder goes away and the next launcher starts a fresh one.
#
# Measured, the hard way: a daemon left running across an install went on
# publishing positions from a binary three commits behind, with the fixed one
# sitting in /usr/local/bin unused. If you need the new build live now, stop
# the daemon after installing and let the next launcher start it -- or check
# `cmp /usr/local/bin/wbr-gpsd <(cat /proc/$(pgrep -x wbr-gpsd)/exe)`.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BINARY="$HERE/build/wbr-gpsd"

if [[ $EUID -ne 0 ]]; then
  echo "install.sh must run as root (try: sudo $0)" >&2
  exit 1
fi

cat <<'EOF' >&2
================================================================================
 This installs files only and enables NO service: the daemon is launched by
 whichever program needs it (bash SIGINT, ./run_rtsa.sh) and dies with it, so
 the GPSDO stays free the rest of the time.

 It is not literally inert, and this banner used to say it was ("It does NOT
 start or enable anything"). It reloads udev rules and tmpfiles, removes a
 systemd unit left by an older install, and runs a throwaway daemon for a few
 seconds to prove the binary works. That daemon is confined to an empty
 by-id directory so it claims no receiver -- it used to scan the real one as
 ROOT and take both, handing EBUSY to anything reading the device just then.

 WHILE the daemon runs it is the SOLE owner of the GPSDO, and any program
 still opening /dev/ttyACM0 or /dev/gpsdo directly would get EBUSY. The
 launchers check for that and refuse to start the daemon while any consumer
 they run is still unmigrated, so a half-migrated machine keeps working --
 but if you start the daemon by hand, that protection is not there.

 SEPARATELY: this script also retightens /dev/hidraw* for vendor 1dd2 from
 mode 0666 (the current, permissive 99-leobodnar.rules) to 0660 group
 dialout. That change lands the moment `udevadm trigger` runs below --
 BEFORE the daemon or its unit are even installed, and regardless of
 whether the daemon ever starts successfully. Unlike the tty, nothing here
 replaces the old access model on hidraw: the daemon reads it but does not
 become its sole owner, so if wbr-gpsd never starts, you are left with a
 tighter permission and no compensating owner. Any non-dialout-group
 program reading hidraw loses access as soon as this script runs, whether
 or not the rest of the install succeeds.
================================================================================
EOF

echo "==> checking build/wbr-gpsd"
if [[ ! -x "$BINARY" ]]; then
  echo "build/wbr-gpsd not found. Run: cmake -S '$HERE' -B '$HERE/build' && cmake --build '$HERE/build'" >&2
  exit 1
fi

# A binary that predates its own sources is a silent-wrong-answer risk: the
# installer would happily deploy code that does not match what is on disk.
# `find -newer` is a coarse mtime check, not a hash, but it is enough to
# catch "I edited a .cpp and forgot to rebuild." -newer/-print/-quit (not a
# pipe to `head`) so a closed downstream pipe can never raise SIGPIPE under
# `set -o pipefail`; and no `2>/dev/null` -- if find itself cannot run, that
# is a reason to stop and say so, not silently report "nothing stale".
stale_src="$(find "$HERE/src" "$HERE/include" "$HERE/CMakeLists.txt" -type f \
  \( -name '*.cpp' -o -name '*.hpp' -o -name '*.h' -o -name 'CMakeLists.txt' \) \
  -newer "$BINARY" -print -quit)"
if [[ -n "$stale_src" ]]; then
  echo "build/wbr-gpsd is OLDER than $stale_src -- rebuild before installing:" >&2
  echo "  cmake --build '$HERE/build'" >&2
  exit 1
fi

echo "==> pre-flight: validating the udev rules file"
udevadm verify "$HERE/udev/99-wbr-gps.rules" || {
  echo "udevadm verify failed -- not touching /etc at all." >&2
  exit 1
}

echo "==> installing binary"
install -m 0755 "$BINARY" /usr/local/bin/wbr-gpsd

echo "==> installing udev rules"
install -m 0644 "$HERE/udev/99-wbr-gps.rules" /etc/udev/rules.d/99-wbr-gps.rules
# The old rule is superseded by ours; keep a backup rather than deleting.
# Guarded so a second run of this script is a no-op here, not a failure.
if [[ -f /etc/udev/rules.d/99-leobodnar.rules ]]; then
  mv /etc/udev/rules.d/99-leobodnar.rules /etc/udev/rules.d/99-leobodnar.rules.superseded
  echo "    moved 99-leobodnar.rules aside (superseded by 99-wbr-gps.rules)"
fi
udevadm control --reload-rules
udevadm trigger --subsystem-match=tty --subsystem-match=hidraw

echo "==> installing runtime directory config"
# The daemon runs as an ordinary user and cannot create a directory in /run,
# so systemd-tmpfiles makes it at boot. It must be OWNED by that user and NOT
# group-writable -- see tmpfiles/wbr-gps.conf for what group write allowed.
OPERATOR="${SUDO_USER:-${WBR_GPS_OPERATOR:-}}"
if [[ -z "$OPERATOR" || "$OPERATOR" == "root" ]]; then
  echo "Cannot tell which user will run the daemon." >&2
  echo "Run this with sudo from that user's shell, or set WBR_GPS_OPERATOR=<user>." >&2
  exit 1
fi
if ! id -u "$OPERATOR" >/dev/null 2>&1; then
  echo "No such user: $OPERATOR" >&2
  exit 1
fi
# AND THEY MUST BE IN dialout, which only id -u was checking for.
#
# udev gives both receivers to group dialout and tmpfiles chowns the runtime
# directory OPERATOR:dialout, so a non-dialout operator gets a daemon that
# answers while opening nothing at all. That surfaced only as drive-survey's
# "answering but has no receiver open after 5s" warning, minutes into a drive,
# when it is knowable here in one command.
if ! id -nG "$OPERATOR" 2>/dev/null | tr ' ' '\n' | grep -qx dialout; then
  echo "$OPERATOR is not in group 'dialout', so wbr-gpsd would start and" >&2
  echo "never open a receiver. Fix it first:" >&2
  echo "  sudo usermod -aG dialout $OPERATOR     # then log out and back in" >&2
  exit 1
fi
sed "s|@OPERATOR@|$OPERATOR|" "$HERE/tmpfiles/wbr-gps.conf" > /etc/tmpfiles.d/wbr-gps.conf
chmod 0644 /etc/tmpfiles.d/wbr-gps.conf
# --create is what corrects a directory left from a previous install at the old,
# permissive mode -- on an EXISTING directory it adjusts mode and ownership.
# This comment used to credit --remove with that, which is wrong: --remove acts
# on D/R/r lines and this conf has a d line, so it is a no-op here. The
# attribution matters because it invites a dangerous "fix": change d to D and
# every install would then DELETE the directory contents, which means wiping
# live holder files and releasing the device mid-drive. Verified that --remove
# on a d line leaves contents alone.
systemd-tmpfiles --remove --create /etc/tmpfiles.d/wbr-gps.conf
echo "    /run/wbr-gps: $(stat -c '%A %U:%G' /run/wbr-gps 2>/dev/null || echo MISSING) (operator: $OPERATOR)"

echo "==> removing the systemd unit, if a previous install left one"
# THE UNIT IS GONE, DELIBERATELY.
#
# Two lifetime mechanisms coexisted with nothing saying which won: this unit,
# and the holder/watchdog refcount in tools/gpsd-session.sh. They disagree.
# The unit holds the GPSDO whether or not anything needs it, which breaks
# every consumer that still opens the device directly, and it ran as root --
# turning a symlink in the runtime directory into root-level file clobbering.
#
# The supported model is the refcount: the daemon lives exactly as long as
# some program needs it, is restarted if it dies while one still does, and
# releases the device when the last one goes. An always-on deployment is a
# different decision and should be made deliberately, not by enabling a unit
# that happened to be lying on disk.
if [[ -f /etc/systemd/system/wbr-gpsd.service ]]; then
  systemctl disable wbr-gpsd.service >/dev/null 2>&1 || true
  systemctl stop    wbr-gpsd.service >/dev/null 2>&1 || true
  rm -f /etc/systemd/system/wbr-gpsd.service
  systemctl daemon-reload
  echo "    removed /etc/systemd/system/wbr-gpsd.service"
else
  echo "    none present"
fi

echo "==> automated smoke checks"
# Poll rather than a flat sleep: a fixed `sleep 2` reports a false failure
# for a daemon that is merely slow to come up (e.g. it hit the startup race
# documented in the unit's After=systemd-udev-settle.service comment and is
# retrying with backoff). Bounded at 10s -- comfortably past a couple of
# RestartSec=2 cycles -- so a genuinely dead unit still fails promptly.
# Start a throwaway daemon, prove it ANSWERS, and stop it. Three things here
# were wrong and all three were found by review:
#
#   1. It ran as ROOT, because this script requires EUID 0. With no --serial and
#      no --by-id-dir it scanned /dev/serial/by-id, opened whichever receiver
#      was attached, took TIOCEXCL on it and parsed NMEA off it as root for up
#      to 11 s on every install -- reproduced: "another program opening
#      /dev/gpsdo: [Errno 16] Device or resource busy". On a half-migrated
#      machine that is exactly the EBUSY this whole design exists to avoid, and
#      the banner promised nothing would start. It also re-created, briefly,
#      the root-owned daemon this branch deliberately deleted. It now drops to
#      $OPERATOR and points at an EMPTY by-id directory, which also makes the
#      check faithful: the socket ownership it produces is the one the real
#      launchers produce.
#
#   2. It claimed "starts and answers" while only testing [[ -S ]] and kill -0.
#      gpsd-session.sh documents why that is not enough -- "a stale socket file
#      left by a hard kill is not a running daemon, so connect rather than
#      trusting -S" -- and listen_on runs BEFORE any device open, so the old
#      check passed identically whether a receiver was present, absent or held
#      by someone else. It now connects and reads a line.
#
#   3. No wait after the TERM/KILL pair, so install.sh could return while the
#      smoke daemon was still shutting down.
SMOKE_DIR="$(mktemp -d)"
mkdir -p "$SMOKE_DIR/byid"
chown -R "$OPERATOR" "$SMOKE_DIR"
runuser -u "$OPERATOR" -- "$BINARY" \
    --socket "$SMOKE_DIR/s.sock" --lock "$SMOKE_DIR/pid" --group "" \
    --by-id-dir "$SMOKE_DIR/byid" >/dev/null 2>&1 &
SMOKE_PID=$!
active=0
for _ in $(seq 1 10); do
  if kill -0 "$SMOKE_PID" 2>/dev/null && [[ -S "$SMOKE_DIR/s.sock" ]] && \
     runuser -u "$OPERATOR" -- python3 -I -c '
import socket, sys
s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
s.settimeout(2)
try:
    s.connect(sys.argv[1])
    sys.exit(0 if s.recv(64) else 1)
except OSError:
    sys.exit(1)
' "$SMOKE_DIR/s.sock" 2>/dev/null; then
    active=1
    break
  fi
  sleep 1
done
kill -TERM "$SMOKE_PID" 2>/dev/null || true
wait "$SMOKE_PID" 2>/dev/null || true
kill -9 "$SMOKE_PID" 2>/dev/null || true
rm -rf "$SMOKE_DIR"
if [[ "$active" -ne 1 ]]; then
  echo "the daemon did not come up within 10s -- installation left the system" >&2
  echo "CONFIGURED (files installed, udev rules active) but wbr-gpsd would not" >&2
  echo "start. Run it by hand to see why:" >&2
  echo "  /usr/local/bin/wbr-gpsd --socket /tmp/t.sock --lock /tmp/t.pid --group ''" >&2
  echo "Note: /dev/hidraw* for vendor 1dd2 is ALREADY retightened to 0660" >&2
  echo "group dialout (was 0666 under the old 99-leobodnar.rules) -- that took" >&2
  echo "effect regardless of this failure, and nothing has taken over hidraw" >&2
  echo "access to compensate." >&2
  exit 1
fi
echo "    daemon starts and answers (test instance started and stopped)"

if [[ -L /dev/gpsdo ]]; then
  echo "    /dev/gpsdo symlink present -> $(readlink -f /dev/gpsdo 2>/dev/null || echo '?')"
else
  echo "    WARNING: /dev/gpsdo symlink not present yet (device unplugged, or" >&2
  echo "    udev hasn't settled). This is not necessarily fatal -- the daemon" >&2
  echo "    retries with backoff -- but check it before trusting the fix." >&2
fi

cat <<'EOF'

==> install.sh cannot verify everything for you -- it ran only the smoke
    checks above. Run these yourself and read the output; do not assume
    success from this script's exit code alone:

  # 1. The symlink exists and points at the real tty.
  ls -l /dev/gpsdo

  # 2. ModemManager now ignores it (expect ID_MM_DEVICE_IGNORE=1). If
  #    ID_MM_CANDIDATE is still 1 after this script's udevadm trigger, the
  #    running ModemManager instance may need `systemctl restart ModemManager`
  #    or a physical replug to pick up the new rule.
  udevadm info -q property -n /dev/gpsdo | grep -E 'ID_MM_DEVICE_IGNORE|ID_MM_CANDIDATE'

  # 3. NOTHING should hold the device right now. Nothing is running.
  #    Do not use lsof for this: the daemon runs as another user when
  #    started by systemd, and lsof then reports zero openers whether the
  #    device is held or not. Ask the kernel instead -- expect it to SUCCEED
  #    here, because nothing should own the port yet.
  python3 -c "import os; os.close(os.open('/dev/gpsdo', os.O_RDWR|os.O_NOCTTY)); print('free')"

  # 4. Start something that needs GPS, and watch the daemon appear.
  cd /path/to/SIGINT_GUI && bash SIGINT
  #    expect: "[gps] wbr-gpsd started, holder <pid>"

  # 5. While it runs, the daemon answers (expect HELLO then FIX):
  tools/gpsq

  # 6. And the device is now held -- the same probe must now FAIL with EBUSY:
  python3 -c "import os; os.open('/dev/gpsdo', os.O_RDWR|os.O_NOCTTY)"

  # 7. Stop the launcher. Within ~2s the daemon exits and step 3 succeeds
  #    again -- proving the GPSDO is released for anything else to use.

Reminder: the daemon is NOT a service, and there is no unit to enable. This
script DELETES /etc/systemd/system/wbr-gpsd.service if a previous install left
one. An earlier version of this very reminder told you to run
`systemctl enable --now wbr-gpsd` -- ninety lines after deleting the file that
would have made it work.

The daemon is started by whichever launcher needs it and released when the last
one goes. An always-on deployment is a different decision: it starves anything
that still opens the device directly, and it should be made deliberately rather
than by enabling a unit left lying on disk.
EOF
