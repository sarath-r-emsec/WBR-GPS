# shellcheck shell=bash
#
# gpsd-session.sh -- wbr-gpsd lives exactly as long as something needs it.
#
# Source this from a launcher (SIGINT, run_rtsa.sh, run_gsm_monitor), call
# wbr_gpsd_session_start early, and wbr_gpsd_session_stop from the exit trap.
#
# WHY NOT ALWAYS-ON
#
# The systemd unit holds the GPSDO whether anything needs it or not. That is
# wrong while the fleet is half-migrated: an unmigrated gsm_monitor still opens
# /dev/ttyACM0 directly, and a daemon idling with no consumers would refuse it
# with EBUSY for no reason. The device must be free whenever nothing is using
# it.
#
# WHY REFERENCE COUNTING RATHER THAN AN OWNER
#
# "First launcher to start it owns it, and kills it on exit" is simpler, and it
# is wrong. Start run_rtsa.sh, then start the GUI: the GUI reuses the daemon
# without owning it, and killing RTSA yanks the device out from under a GUI
# that is still running. Any rule based on who started it breaks as soon as two
# consumers overlap.
#
# So every launcher registers a holder and the daemon outlives all of them:
#
#     /run/wbr-gps/holders/<pid>     one file per live launcher
#
# The daemon shuts down when the last holder is gone -- whether that holder
# exited cleanly, was Ctrl-C'd, or was killed with -9.
#
# HOW kill -9 IS SURVIVED
#
# A trap cannot catch SIGKILL, so holder files cannot be relied on to be
# removed. Instead a watchdog owns the daemon:
#
#     launcher --> (setsid) watchdog --> wbr-gpsd     [setpriv --pdeathsig TERM]
#
# The watchdog polls the holders directory once a second and PRUNES entries
# whose pid is no longer alive. When none remain it exits, and pdeathsig makes
# the kernel kill the daemon -- so a launcher dying by any means eventually
# releases the device without anything having to run in that launcher.
#
# IT ALSO SUPERVISES. While any holder is still alive the watchdog restarts a
# daemon that has died, giving up only after ten consecutive failures. Without
# this the watchdog exited the moment the daemon went away, so a crash
# mid-survey cost the position for the whole rest of the drive -- nothing was
# left watching, and drive-survey.sh had already exec`d into the survey. The
# systemd unit has Restart=always, but the path a survey actually takes used
# the watchdog, so in practice the supervised path was the one nobody ran.
#
# The watchdog is setsid'd so it is not in any launcher's process group and
# does not die with the first one. If the watchdog itself is killed, the daemon
# dies with it via pdeathsig: the failure direction is always "device
# released", never "device held by nothing".

WBR_GPSD_SOCK="${WBR_GPSD_SOCK:-/run/wbr-gps/gpsd.sock}"
WBR_GPSD_DIR="$(dirname "$WBR_GPSD_SOCK")"
WBR_GPSD_HOLDERS="$WBR_GPSD_DIR/holders"
# Binaries this launcher is about to run that might want GPS. Set by the
# launcher before calling wbr_gpsd_session_start; missing entries are ignored.
WBR_GPSD_CONSUMERS=("${WBR_GPSD_CONSUMERS[@]}")
WBR_GPSD_HELD=0

_wbr_gpsd_binary() {
    if [[ -x /usr/local/bin/wbr-gpsd ]]; then
        echo /usr/local/bin/wbr-gpsd
        return 0
    fi
    local here c
    here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
    for c in "$here/build/wbr-gpsd" "$here/../WBR-GPS/build/wbr-gpsd"; do
        [[ -x "$c" ]] && { echo "$c"; return 0; }
    done
    return 1
}

# Is a daemon ANSWERING? A stale socket file left by a hard kill is not a
# running daemon, so connect rather than trusting -S.
_wbr_gpsd_answering() {
    [[ -S "$WBR_GPSD_SOCK" ]] || return 1
    timeout 3 python3 - "$WBR_GPSD_SOCK" <<'PY' 2>/dev/null
import socket, sys
s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
s.settimeout(1.5)
try:
    s.connect(sys.argv[1])
    s.sendall(b'{"op":"get"}\n')
    sys.exit(0 if s.recv(64) else 1)
except OSError:
    sys.exit(1)
PY
}

# Would starting the daemon BREAK one of the programs about to run?
#
# The daemon takes the GPSDO exclusively, so a consumer that still opens
# /dev/ttyACM0 itself gets EBUSY and reports no GPS -- worse than not running
# the daemon at all. And this cannot be settled per-repo: `bash SIGINT` launches
# gsm_monitor and bwi_server from OTHER repos, which may not have migrated, so
# the GUI merging first would silently break them.
#
# Rather than demanding the repos merge in lockstep, look at the binaries.
# The ONLY question that matters is whether a binary can open the device, so
# that is the only thing tested:
#
#   references /dev/ttyACM or serial/by-id .. CAN open it -> UNMIGRATED
#   references neither ..................... cannot -> safe
#   not installed .......................... cannot be broken -> safe
#
# An earlier version checked for the string "wbr-gpsd" FIRST and treated a hit
# as proof of migration. That was wrong, and it took a build to notice: since
# WBR-GPS became an optional dependency, a consumer built WITHOUT it still
# carries "wbr-gpsd" in its help text ("--gps-socket is ignored: this build has
# no wbr-gpsd client") while opening /dev/ttyACM0 directly. Measured on a
# standalone phase2_server: 2 wbr-gpsd strings AND 2 device strings. The old
# order classified it as migrated and would have started the daemon on top of
# it -- precisely the breakage this guard exists to prevent.
#
# Testing only for device paths cannot make that mistake. A migrated binary has
# NONE: the client library contains no device code by construction, and
# tests/check_no_device_access.sh fails the build if that ever changes. Verified
# on the real binaries -- daemon-build gsm_monitor and phase2_server both have
# zero device strings; the standalone builds of each have two.
#
# The failure direction is also right. A false "unmigrated" (some unrelated
# binary happens to embed a tty path) only declines to start the daemon, and
# every program keeps working exactly as it did before wbr-gpsd existed.
#
# Self-correcting: as each program migrates, this starts passing on its own,
# with no coordination between repos.
_wbr_gpsd_unmigrated_consumers() {
    local b out=""

    # WITHOUT `strings` THIS GUARD FAILS OPEN, so refuse rather than guess.
    #
    # The comment below reasons about false POSITIVES -- an unrelated binary
    # that happens to embed a tty path only declines to start the daemon, and
    # everything keeps working as it did. But the guard failing the other way
    # is not symmetric: a missing `strings` makes every scan come back empty,
    # which reads as "everything is migrated", so the daemon claims the port
    # and starves a consumer that still opens the device directly. That is the
    # exact breakage this function exists to prevent. binutils is absent from
    # plenty of minimal images.
    #
    # Reporting every caller as unmigrated keeps the failure in the safe
    # direction: no daemon, and every program behaves as it did before
    # wbr-gpsd existed.
    if ! command -v strings >/dev/null 2>&1; then
        for b in "$@"; do
            [[ -n "$b" && -x "$b" ]] || continue
            out+="${out:+, }$(basename "$b")"
        done
        if [[ -n "$out" ]]; then
            echo "$out (cannot verify: 'strings' is not installed -- install binutils)"
        fi
        return 0
    fi

    for b in "$@"; do
        [[ -n "$b" && -x "$b" ]] || continue
        if strings "$b" 2>/dev/null | grep -qE "/dev/ttyACM|serial/by-id"; then
            out+="${out:+, }$(basename "$b")"
        fi
    done
    [[ -n "$out" ]] && echo "$out"
    return 0
}

wbr_gpsd_session_start() {
    local bin
    if ! bin="$(_wbr_gpsd_binary)"; then
        echo "[gps] wbr-gpsd not found -- GPS will be unavailable" >&2
        return 0                      # never block a launcher over GPS
    fi
    if [[ ! -d "$WBR_GPSD_DIR" ]]; then
        echo "[gps] $WBR_GPSD_DIR missing -- install tmpfiles/wbr-gps.conf into" >&2
        echo "[gps] /etc/tmpfiles.d and run 'sudo systemd-tmpfiles --create'." >&2
        return 0
    fi
    if [[ ! -w "$WBR_GPSD_DIR" ]]; then
        echo "[gps] $WBR_GPSD_DIR not writable by $(id -un) -- GPS unavailable" >&2
        return 0
    fi

    # Register BEFORE starting anything, so a watchdog that is already running
    # is unlikely to observe an empty holders directory and shut down during a
    # handover. This NARROWS that race, it does not close it: the watchdog's
    # prune is a point-in-time glob, so a departing one can still decide the
    # directory is empty in the instant before this file appears and take the
    # daemon with it. Closing it properly needs an atomic handshake (a lock the
    # watchdog holds while deciding, or a rendezvous fd), which is more
    # machinery than the failure deserves -- the loser is a launcher that finds
    # no daemon and starts its own, so the outcome is a brief GPS gap, never a
    # held-by-nothing device. Raised by an independent audit after an earlier
    # version of this comment claimed the race was eliminated.
    mkdir -p "$WBR_GPSD_HOLDERS" 2>/dev/null || true
    local _hf="$WBR_GPSD_HOLDERS/$$"
    if : >"$_hf" 2>/dev/null; then
        # AND HOLD A SHARED LOCK ON IT for as long as this process lives.
        #
        # A pid is not a handle. Pruning by `kill -0 <name>` is wrong in two
        # opposite directions: a recycled pid keeps a dead holder's file
        # looking alive, which is the "device held by nothing" outcome the
        # comment above claims cannot happen; and kill -0 on another user's
        # live process fails with EPERM, which reads as dead and evicts a
        # holder that is still running.
        #
        # A flock has neither problem. The kernel drops it when the holder
        # dies by ANY means, including -9, with nothing to poll and nothing to
        # misread. Verified that the descriptor survives the exec in
        # drive-survey.sh, which is what makes this usable here at all.
        #
        # Append, not truncate: the file already exists from the line above,
        # so this open cannot fail and take the launcher down with it.
        exec {WBR_GPSD_HOLDER_FD}>>"$_hf"
        flock -s "$WBR_GPSD_HOLDER_FD" 2>/dev/null || true
    fi
    WBR_GPSD_HELD=1

    # Refuse to claim the device if it would starve a consumer that still opens
    # it directly. Checked BEFORE the already-running test: if another launcher
    # started a daemon the damage is already done, and stealing it back helps
    # nobody.
    local stale
    stale="$(_wbr_gpsd_unmigrated_consumers "${WBR_GPSD_CONSUMERS[@]}")"
    if [[ -n "$stale" ]]; then
        echo "[gps] NOT starting wbr-gpsd: $stale still open the GPS device" >&2
        echo "[gps] directly. Running the daemon would take the port and leave" >&2
        echo "[gps] them with no GPS. They keep working as before; migrate them" >&2
        echo "[gps] to wbr_gps::Client and this starts automatically." >&2
        return 0
    fi

    if _wbr_gpsd_answering; then
        echo "[gps] wbr-gpsd already running -- joined as holder $$" >&2
        return 0
    fi

    # Not running: start watchdog + daemon, detached from this launcher's
    # process group so it survives us and is governed only by the holder count.
    setsid bash -c '
        SOCK="$1"; HOLDERS="$2"; BIN="$3"; DIR="$4"; HFD="$5"

        # DROP THE HOLDER LOCK THIS WATCHDOG JUST INHERITED.
        #
        # This line is the whole reason the -9 case works. A flock lives on
        # the open file DESCRIPTION, not on the descriptor, so every process
        # inheriting that descriptor shares the lock. The holder fd is opened
        # WITHOUT FD_CLOEXEC on purpose, because drive-survey.sh replaces
        # itself with the survey and the holder must survive that, and this
        # watchdog is forked afterwards. Without the close below, the
        # watchdog, the daemon it spawns and even its sleep all hold the
        # launcher lock, so the prune test can never acquire it and a
        # launcher killed with -9 pins the daemon FOREVER, holding the GPSDO
        # with TIOCEXCL.
        #
        # That is the exact case the header above claims to survive, and it
        # was a regression that arrived with the flock holders: the pid
        # scheme they replaced handled -9 correctly. Found by adversarial
        # testing, not by the suite, because check_watchdog_restarts.sh
        # killed the DAEMON and never the launcher.
        if [ -n "$HFD" ]; then eval "exec ${HFD}>&-" 2>/dev/null || true; fi

        start_daemon() {
            setpriv --pdeathsig TERM "$BIN" \
                --socket "$SOCK" --lock "$DIR/wbr-gpsd.pid" --group "" \
                >/dev/null 2>&1 &
            DPID=$!
        }

        # Dead means dead. A child that has exited but not been reaped still
        # answers kill -0, and supervision must not rest on bash happening to
        # reap background children on SIGCHLD: a zombie read as "alive" is a
        # daemon that never comes back.
        daemon_dead() {
            kill -0 "$DPID" 2>/dev/null || return 0
            case "$(ps -o stat= -p "$DPID" 2>/dev/null | tr -d " ")" in
                ""|Z*) return 0 ;;
                *)     return 1 ;;
            esac
        }

        start_daemon
        fails=0
        while :; do
            sleep 1

            # HOLDERS FIRST, and that ordering is the fix.
            #
            # This loop used to ask "is the daemon alive?" first and exit if it
            # was not. So a daemon that died mid-survey was simply gone for the
            # rest of the drive: the watchdog left, nothing restarted it, and
            # drive-survey.sh had already exec`d into gsm_monitor so nothing
            # re-checked. Every remaining row logged lat=-1 with only
            # service_ok=false to show for it. The systemd unit has
            # Restart=always -- but the path a survey actually takes had no
            # supervision at all, which is the worse half of having written
            # both. Who still NEEDS the daemon decides everything here, so it
            # is the question asked first.
            alive=0
            for f in "$HOLDERS"/*; do
                [ -e "$f" ] || continue
                # ALIVE REQUIRES BOTH: the file is LOCKED, and the pid in its
                # name is still running. Neither alone is sufficient, and each
                # covers the other failure.
                #
                # Lock alone is not enough. A flock lives on the open file
                # description, so every child the launcher forks inherits it,
                # and the holder fd is deliberately NOT close-on-exec --
                # drive-survey.sh replaces itself with the survey and the lock
                # has to survive that. A launcher killed with -9 therefore
                # leaves any surviving child holding the lock, and the daemon
                # stays pinned. Measured: a -9d launcher whose sleep outlived
                # it kept the GPSDO held with TIOCEXCL indefinitely.
                #
                # Pid alone is not enough either, which is why the lock is
                # here at all: a recycled pid keeps a dead holder looking
                # alive, and a file named for ANY live pid -- touch
                # holders/1 -- pinned the daemon under the old rule.
                #
                # Together they are tight. A forged file is unlocked. An
                # orphaned child holds the lock but its parent pid is gone.
                # A live launcher satisfies both, through an exec and all.
                #
                # Known gap: kill -0 on another user process returns EPERM and
                # reads as dead. The runtime directory is owner-only, so only
                # one account creates holders here and that cannot arise; it
                # would need rethinking for a multi-user deployment.
                pid=${f##*/}
                case "$pid" in
                    ""|*[!0-9]*) rm -f "$f"; continue ;;
                esac
                if ! flock -x -n "$f" true 2>/dev/null && kill -0 "$pid" 2>/dev/null; then
                    alive=1
                    continue
                fi
                # Failed either test, so: dead. Evicting is the right
                # direction to be wrong in, and it is the principle the whole
                # scheme rests on -- the failure is always "device released",
                # never "device held by nothing".
                #
                # One consequence worth stating: a launcher still running from
                # BEFORE the lock was introduced holds none, so its holder is
                # pruned and it loses the daemon mid-run. A one-off upgrade
                # cost, not a steady-state behaviour.
                rm -f "$f"
            done
            if [ "$alive" -eq 0 ]; then
                kill -TERM "$DPID" 2>/dev/null
                exit 0                                 # pdeathsig backstops this
            fi

            # Someone still needs it. If it died, bring it back.
            if daemon_dead; then
                wait "$DPID" 2>/dev/null                # reap, ignore status
                fails=$((fails + 1))
                if [ "$fails" -gt 10 ]; then
                    # Ten failures in ten seconds is not a crash to ride out,
                    # it is a daemon that cannot run here -- a missing device
                    # node, a bad argument, a port taken by something else.
                    # Spinning forever would hide that. Giving up keeps the
                    # failure direction "device released", same as every other
                    # exit from this loop.
                    exit 1
                fi
                start_daemon
            else
                fails=0
            fi
        done
    ' _ "$WBR_GPSD_SOCK" "$WBR_GPSD_HOLDERS" "$bin" "$WBR_GPSD_DIR" \
      "${WBR_GPSD_HOLDER_FD:-}" \
      >/dev/null 2>&1 &
    disown 2>/dev/null || true

    local i
    for i in $(seq 1 20); do
        _wbr_gpsd_answering && { echo "[gps] wbr-gpsd started, holder $$" >&2; return 0; }
        sleep 0.25
    done
    echo "[gps] wbr-gpsd did not come up -- GPS will be unavailable" >&2
    return 0
}

# Deregister. The daemon goes away when the LAST holder does, so this is not
# "stop the daemon" -- it is "I no longer need it". The watchdog decides.
wbr_gpsd_session_stop() {
    [[ "$WBR_GPSD_HELD" == "1" ]] || return 0
    if [[ -n "${WBR_GPSD_HOLDER_FD:-}" ]]; then
        exec {WBR_GPSD_HOLDER_FD}>&- 2>/dev/null || true
        WBR_GPSD_HOLDER_FD=
    fi
    rm -f "$WBR_GPSD_HOLDERS/$$" 2>/dev/null || true
    WBR_GPSD_HELD=0
}
