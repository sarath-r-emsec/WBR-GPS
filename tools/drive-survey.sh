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

cd "$WBR_GSM_DIR"
exec bash run_gsm_monitor "$@"
