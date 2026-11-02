#!/usr/bin/env bash
#
# Run a WBR-GSM drive survey with wbr-gpsd supplying position.
#
# WHY THIS LIVES HERE AND NOT IN WBR-GSM
#
# WBR-GSM is a separate project, maintained by someone else. Its
# run_gsm_monitor knows nothing about wbr-gpsd, so nothing starts the daemon
# before a survey -- while gsm_monitor's own default is --gps-backend wbrgpsd,
# which needs a daemon answering or it records no position at all. Rather than
# patch another team's launcher, this wrapper owns the daemon's lifetime and
# then hands off to theirs, unchanged and unpatched.
#
# WHAT IT GUARANTEES
#
# The daemon is up before gsm_monitor starts and gone once it exits. This
# process registers itself as a holder and then exec's gsm_monitor, so the pid
# in /run/wbr-gps/holders is the SAME pid, now running the survey: the watchdog
# keeps the daemon alive for exactly as long as the survey lives, and no
# longer.
#
# WHY exec, AND WHY THE EXIT TRAP BELOW DOES NOT CONTRADICT IT
#
# exec replaces this shell and discards its traps, which is the point rather
# than a limitation. A trap cannot catch SIGKILL, so a -9'd survey would leave
# its holder file behind and no trap could help; the watchdog's pid-liveness
# prune is what covers that, and every other way the survey can die. The
# survey's own holder is therefore deliberately NOT cleaned up by us.
#
# The trap exists only for the paths that never reach exec: the no-GPS refusal,
# and a failed exec. Those exit this shell with its holder file already
# registered, because session_start registers before it checks anything (to
# narrow a handover race). A watchdog prunes such a file within a second -- but
# when the daemon was started by hand, or joined from another launcher, NO
# watchdog exists and the stale file just accumulates. Measured: four dead
# holder files left behind by refused test runs. Since exec discards the trap,
# adding it changes nothing about the survey path.
#
# USAGE
#
#   tools/drive-survey.sh [--csv] [any other gsm_monitor argument]
#
# Arguments are passed through verbatim. WBR_GSM_DIR overrides where the
# WBR-GSM checkout is looked for.

set -eo pipefail

WBR_GSM_DIR="${WBR_GSM_DIR:-$HOME/prefix/src/WBR-GSM}"

if [[ ! -f "$WBR_GSM_DIR/run_gsm_monitor" ]]; then
    echo "drive-survey: no run_gsm_monitor in $WBR_GSM_DIR" >&2
    echo "drive-survey: set WBR_GSM_DIR to your WBR-GSM checkout" >&2
    exit 1
fi

# DELIBERATELY EMPTY -- do not add gsm_monitor here.
#
# WBR_GPSD_CONSUMERS makes gpsd-session.sh refuse to start the daemon when a
# listed binary still opens the GPS tty itself, so that claiming the port
# cannot starve a consumer that has not migrated. gsm_monitor must NOT be
# listed. gps_source.h is compiled into every gsm_monitor build, daemon or not
# (see gps_service.h), so the binary always carries /dev/ttyACM and
# serial/by-id strings and the scan cannot tell the two builds apart. Measured
# on the real binary: 2 device strings present in the daemon build. We invoke
# it in its default --gps-backend wbrgpsd mode, where it opens no device at
# all. Listing it would make the guard fire on every single run and hand the
# survey a silent no-GPS daemon-less session.
WBR_GPSD_CONSUMERS=()
export WBR_GPSD_CONSUMERS

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/gpsd-session.sh"

# WHICH BACKEND WILL gsm_monitor ACTUALLY USE? ASK IT, DO NOT ASSUME.
#
# WBR-GSM's CMake sets HAVE_WBR_GPS iff ../WBR-GPS is checked out beside it,
# and that flag alone decides whether gsm_monitor defaults to --gps-backend
# wbrgpsd or standalone. The default therefore depends on a DIRECTORY LAYOUT
# AT CONFIGURE TIME, which nothing in this script can see.
#
# Getting it wrong is expensive in both directions. Against a standalone
# build, refusing to run because our daemon is not answering blocks a survey
# that would have worked -- and STARTING the daemon is worse: it takes the
# port with TIOCEXCL, gsm_monitor retries forever on EBUSY, every row logs
# lat=-1, and the _wbr_gpsd_answering check below cannot catch it, because
# the daemon IS answering. It is answering to nobody.
#
# The two builds print different help, so the binary can be asked directly.
_gsm_monitor_uses_daemon() {
    local help
    help="$("$1" --help 2>&1)" || return 1
    [[ "$help" == *"default: wbrgpsd"* ]]
}

# run_gsm_monitor invokes a bare `gsm_monitor`, so PATH is what decides.
GSM_BIN="$(command -v gsm_monitor 2>/dev/null || true)"
if [[ -z "$GSM_BIN" ]]; then
    echo "drive-survey: gsm_monitor is not on PATH." >&2
    echo "drive-survey: run_gsm_monitor invokes it by bare name, so it must be." >&2
    exit 1
fi

if ! _gsm_monitor_uses_daemon "$GSM_BIN"; then
    echo "drive-survey: $GSM_BIN is a STANDALONE build -- it opens the GPS tty" >&2
    echo "drive-survey: itself and has no wbr-gpsd client. NOT starting the" >&2
    echo "drive-survey: daemon: it would take the port and leave this survey" >&2
    echo "drive-survey: retrying on EBUSY with no position at all." >&2
    echo "drive-survey: Rebuild WBR-GSM with WBR-GPS beside it to use the daemon." >&2
    cd "$WBR_GSM_DIR"
    exec bash run_gsm_monitor "$@"
fi

# gsm_monitor calls wbr_gps::Client::start() with NO argument, so it connects
# to the compiled-in default path and offers no option to override it.
# Honouring WBR_GPSD_SOCK here would start a daemon on one socket while the
# survey talked to another and found nothing -- a silent no-GPS survey, the
# exact outcome this script exists to prevent.
if [[ "$WBR_GPSD_SOCK" != "/run/wbr-gps/gpsd.sock" ]]; then
    echo "drive-survey: WBR_GPSD_SOCK is set to $WBR_GPSD_SOCK, but gsm_monitor" >&2
    echo "drive-survey: connects to the compiled-in /run/wbr-gps/gpsd.sock and has" >&2
    echo "drive-survey: no way to be told otherwise. Refusing rather than starting" >&2
    echo "drive-survey: a daemon this survey will never talk to." >&2
    exit 1
fi

wbr_gpsd_session_start
trap wbr_gpsd_session_stop EXIT

# session_start never fails a launcher over GPS -- it warns and returns 0, on
# the principle that GPS should not block an unrelated program. A drive survey
# is not that case: without position every row lands with lat=-1 and the drive
# is wasted. So check, and refuse rather than waste the drive.
#
# The diagnosis is printed either way; only the verdict differs. An earlier
# version printed "Refusing to start" unconditionally and then started anyway
# when the override was set, which made the log contradict itself.
if ! _wbr_gpsd_answering; then
    echo "drive-survey: wbr-gpsd is not answering on ${WBR_GPSD_SOCK}." >&2
    echo "drive-survey: gsm_monitor defaults to --gps-backend wbrgpsd, so this" >&2
    echo "drive-survey: survey would record no position at all." >&2
    if [[ "${WBR_SURVEY_ALLOW_NO_GPS:-0}" == "1" ]]; then
        echo "drive-survey: WBR_SURVEY_ALLOW_NO_GPS=1 -- starting anyway." >&2
        echo "drive-survey: expect lat=-1 on every row of this survey." >&2
    else
        echo "drive-survey: refusing to start -- see the [gps] lines above for" >&2
        echo "drive-survey: the reason. Set WBR_SURVEY_ALLOW_NO_GPS=1 to run" >&2
        echo "drive-survey: anyway." >&2
        exit 1
    fi
fi

# WAIT FOR THE DAEMON TO HAVE ACTUALLY LOOKED FOR A RECEIVER.
#
# It binds its socket BEFORE opening anything, so for a short window after
# start it answers with device_present=false and serial_ok=false. That window
# is not harmless: gsm_monitor reads device_present ONCE, at startup, to
# decide whether to point the SDR at the GPSDO's 10 MHz reference, and that
# decision stands for the whole run. Handing it the window costs the
# disciplined clock for the entire survey -- silently, and in the direction
# that looks fine.
#
# Bounded, and non-fatal: a daemon with no receiver attached is still worth
# surveying with, it just will not have a reference.
_wbr_gpsd_scanned() {
    # -I: isolated mode. CPython prepends the CWD to sys.path for -c, so a
    # socket.py in the directory drive-survey.sh was started from would be
    # imported and run as the operator -- up to 21 times per survey, since
    # the cd to $WBR_GSM_DIR happens after this probe loop.
    WBR_SOCK="$WBR_GPSD_SOCK" timeout 3 python3 -I -c '
import os, socket, sys
s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
s.settimeout(1.5)
try:
    s.connect(os.environ["WBR_SOCK"])
    s.sendall(b"{\"op\":\"get\"}\n")
    # The daemon greets with a HELLO line before the FIX, so ONE recv() can
    # return only the greeting -- which is how the first version of this check
    # reported "no receiver open" against a daemon that had both open and a
    # live fix. Keep reading until the FIX arrives or the socket goes quiet.
    data = ""
    while "\"class\":\"FIX\"" not in data:
        chunk = s.recv(4096)
        if not chunk:
            break
        data += chunk.decode("utf-8", "replace")
except OSError:
    sys.exit(1)
sys.exit(0 if ("\"device_present\":true" in data or "\"serial_ok\":true" in data) else 1)
' 2>/dev/null
}

for _ in $(seq 1 20); do
    _wbr_gpsd_scanned && break
    sleep 0.25
done
if ! _wbr_gpsd_scanned; then
    echo "drive-survey: the daemon is answering but has no receiver open after 5s." >&2
    echo "drive-survey: continuing, but this survey will have no external 10 MHz" >&2
    echo "drive-survey: reference and may have no position." >&2
fi

cd "$WBR_GSM_DIR"
exec bash run_gsm_monitor "$@"
