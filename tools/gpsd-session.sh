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
# The watchdog polls the holders directory once a second and prunes entries
# that are no longer live. A holder counts as live only if BOTH its file is
# locked AND the pid in its name is running -- see the prune loop for why
# either test alone is wrong. (An earlier version of this sentence described
# the pid-only rule, which the lock was added to replace.) When none remain the
# watchdog exits, and pdeathsig makes the kernel kill the daemon -- so a
# launcher dying by any means eventually releases the device without anything
# having to run in that launcher.
#
# IT ALSO SUPERVISES. While any holder is still alive the watchdog restarts a
# daemon that has died, giving up after the eleventh consecutive failure. Without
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

# Socket: WBR_GPSD_SOCK (this launcher's own override) > $WBR_GPS_SOCKET_DIR/gpsd.sock
# (the variable the daemon and every consumer read) > the system default.
WBR_GPSD_SOCK="${WBR_GPSD_SOCK:-${WBR_GPS_SOCKET_DIR:-/run/wbr-gps}/gpsd.sock}"
WBR_GPSD_DIR="$(dirname "$WBR_GPSD_SOCK")"
WBR_GPSD_HOLDERS="$WBR_GPSD_DIR/holders"
# Binaries this launcher is about to run that might want GPS. Set by the
# launcher before calling wbr_gpsd_session_start; missing entries are ignored.
WBR_GPSD_CONSUMERS=("${WBR_GPSD_CONSUMERS[@]}")
WBR_GPSD_HELD=0

_wbr_gpsd_binary() {
    local here c
    here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
    # An install under $WBR_PREFIX wins over the system one; then PATH; then a
    # build tree next to this script.
    for c in ${WBR_PREFIX:+"$WBR_PREFIX/bin/wbr-gpsd"} /usr/local/bin/wbr-gpsd \
             "$(command -v wbr-gpsd 2>/dev/null)" \
             "$here/build/wbr-gpsd" "$here/../WBR-GPS/build/wbr-gpsd"; do
        [[ -x "$c" ]] && { echo "$c"; return 0; }
    done
    return 1
}

# Is a daemon ANSWERING? A stale socket file left by a hard kill is not a
# running daemon, so connect rather than trusting -S.
_wbr_gpsd_answering() {
    [[ -S "$WBR_GPSD_SOCK" ]] || return 1
    # -I: isolated mode. Without it CPython prepends the CWD to sys.path for
    # both `-` and `-c`, so a socket.py planted in whatever directory the
    # launcher was started from is imported and executed as the operator --
    # demonstrated. It also drops PYTHON* environment influence, which is
    # strictly better for a probe inheriting an unknown environment.
    timeout 3 python3 -I - "$WBR_GPSD_SOCK" <<'PY' 2>/dev/null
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
#   references a device path ................ CAN open it -> UNMIGRATED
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
# Two corrections to the above, both measured. The device list now also covers
# /dev/gpsdo (this project's own kDefaultSerialPath) and serial/by-path, which
# a standalone consumer could name to escape the test entirely. And the test is
# no longer a `strings | grep -q` pipeline, because that failed OPEN under
# `set -o pipefail` on any binary large enough for strings to still be writing
# when grep exited -- see the function body.

#
# TWO EARLIER VERSIONS OF THIS TEST WERE WRONG IN OPPOSITE DIRECTIONS, and the
# shape of both mistakes is worth keeping.
#
# The first checked for the string "wbr-gpsd" and treated a hit as proof of
# migration. A consumer built WITHOUT the client still carries that string in
# its help text ("--gps-socket is ignored: this build has no wbr-gpsd client")
# while opening /dev/ttyACM0 directly, so it failed OPEN: it started the daemon
# on top of an unmigrated consumer.
#
# The second -- device paths only -- failed CLOSED on every real consumer, and
# the comment here asserted that it could not: "a migrated binary has NONE: the
# client library contains no device code by construction". The library's half of
# that is true and the conclusion does not follow, because the CONSUMER's own
# code may mention a device path without opening one. Measured on the real
# daemon builds rather than assumed:
#
#   phase2_server  1 hit -- its own diagnostic, "GPS is served by wbr-gpsd,
#                  which discovers the receiver itself via /dev/serial/by-id",
#                  i.e. the message that says it does NOT open the device
#   gsm_monitor    2 hits -- /dev/serial/by-id and /dev/ttyACM0, unavoidable
#                  because gps_service.h compiles its standalone backend in
#                  unconditionally, whichever backend is chosen at runtime
#
# So this guard refused to start the daemon for BOTH consumers: GPS silently
# unavailable on the supported launcher path. Review found it; the suite did
# not, because no test ran the guard against a real binary. One now does.
#
# The marker is decidable where the old test was not. "Mentions a path" and
# "opens it" are different facts and the second is not visible statically, but
# "has a client" is: a build with no client has no way to reach the daemon, so
# claiming the port genuinely starves it. A build that has one can reach it, and
# which backend it picks at runtime is the operator's choice -- not something a
# launcher should override by refusing to start.
#
# The failure direction is still right. A false "unmigrated" only declines to
# start the daemon, and every program keeps working as it did before wbr-gpsd
# existed. Self-correcting too: as each program links the client, this starts
# passing on its own, with no coordination between repos.
#
# The marker is defined in src/client.cpp as a .rodata string, deliberately not
# a symbol name -- `strings` reads symbol tables, so a symbol would work until
# the first consumer shipped stripped.
# Must match kClientMarker in src/client.cpp exactly.
# The client nonce. src/client.cpp emits this and nothing else does; it is
# kept referenced through a volatile so it survives -O2 and stripping.
readonly _WBR_GPSD_CLIENT_MARKER="wbr-gpsd-client-present-v1"

_wbr_gpsd_unmigrated_consumers() {
    local b out="" _s

    # THERE IS NO PIPELINE IN HERE, AND THAT IS THE WHOLE POINT.
    #
    # Both tests below used to be `strings "$b" | grep -q ...`, and that was a
    # FAIL-OPEN on every real launcher. grep -q exits the instant it matches
    # and closes the pipe; strings is then killed by SIGPIPE; and under
    # `set -o pipefail` the pipeline reports 141, so the branch never fires and
    # the consumer is silently treated as migrated. The daemon then starts on
    # top of a binary that opens the tty itself and starves it -- exactly what
    # this function exists to prevent. drive-survey.sh, handoff-root.sh,
    # run_rtsa.sh and SIGINT all set pipefail, so it was live, not theoretical.
    #
    # Measured on the installed 942 KB gsm_monitor: pipefail off -> reported,
    # pipefail on -> clear.
    #
    # It hid from this suite for a structural reason worth remembering. SIGPIPE
    # needs the producer to still be writing when the consumer leaves, and
    # every fixture in check_consumer_guard.sh is ~16 KB, so strings finishes
    # before grep exits and the bug cannot reproduce. Only a binary large
    # enough to still be streaming shows it. There is now a padded fixture for
    # exactly that.
    #
    # Matching in the shell removes the pipeline, the signal, and the grep
    # dependency in one go. strings(1) is the only external tool left.
    if ! command -v strings >/dev/null 2>&1; then
        # FAIL CLOSED: without strings nothing can be verified, so report
        # every candidate rather than coming back empty -- an empty answer
        # reads as "everything is migrated" and starts the daemon.
        for b in "$@"; do
            [[ -n "$b" && -x "$b" ]] || continue
            out+="${out:+, }${b##*/}"
        done
        if [[ -n "$out" ]]; then
            echo "$out (cannot verify: strings not installed)"
        fi
        return 0
    fi

    for b in "$@"; do
        [[ -n "$b" && -x "$b" ]] || continue
        # NO PIPELINE HERE, AND THAT IS DELIBERATE.
        #
        # This was `strings "$b" | grep -qE ...`, and that was a FAIL-OPEN on
        # every real launcher. grep -q exits the instant it matches and closes
        # the pipe; strings is then killed by SIGPIPE; and under
        # `set -o pipefail` the pipeline reports 141, so the branch never fires
        # and the consumer is silently treated as migrated. The daemon then
        # starts on top of a binary that opens the tty itself and starves it --
        # exactly what this function exists to prevent. drive-survey.sh,
        # handoff-root.sh, run_rtsa.sh and wbr-docker's run-sigint.sh all set
        # pipefail, so it was live, not theoretical.
        #
        # Measured on an installed 942 KB gsm_monitor with device strings and
        # no client: pipefail off -> reported, pipefail on -> clear.
        #
        # It hid from the suite structurally: SIGPIPE needs the producer still
        # writing when the consumer leaves, and every fixture in
        # check_consumer_guard.sh is ~16 KB, so strings finishes first and the
        # bug cannot reproduce at that size. A padded 2.7 MB fixture reproduces
        # it every time, and now does.
        _s="$(strings "$b" 2>/dev/null)"
        if [[ -z "$_s" ]]; then
            # An executable that yields no strings cannot be checked, so
            # assume the worst rather than starting a daemon over it.
            out+="${out:+, }${b##*/}"
            continue
        fi

        # MARKER FIRST, and upstream's objection does not apply to it.
        #
        # 24426ad replaced a "contains the string wbr-gpsd" test with a
        # device-path test, because a consumer built WITHOUT the client still
        # carries "wbr-gpsd" in its help text while opening the tty itself.
        # That objection is correct, and it does not touch this check: the
        # marker is a deliberate NONCE emitted only by src/client.cpp, not a
        # phrase that can appear in prose.
        #
        # Device-paths-alone was adopted here and then MEASURED to fail closed
        # on every real consumer on this rig, because gsm_monitor compiles the
        # standalone GPS reader unconditionally, so a daemon build names
        # devices too:
        #
        #   gsm_monitor   (daemon build) .. 2 device strings, marker present
        #   phase2_server (daemon build) .. 1 device string,  marker present
        #
        # With no marker test every launcher refused to start the daemon, so
        # nothing had GPS at all -- a worse failure than the one 24426ad fixed.
        # A binary carrying the client can reach the daemon whatever else it
        # also contains, so that is tested first and settles it.
        [[ "$_s" == *"$_WBR_GPSD_CLIENT_MARKER"* ]] && continue

        # /dev/gpsdo was missing and belongs here: it is THIS project's own
        # kDefaultSerialPath (gps_types.hpp) and the symlink install.sh's udev
        # rule creates, so it is the likeliest path a consumer names. Measured:
        # a standalone consumer whose only device reference was /dev/gpsdo
        # escaped this test entirely. serial/by-path is the same omission one
        # level down. ${b##*/} rather than basename(1), because basename is an
        # external command and so is missing in exactly the stripped-PATH case
        # the preflight above exists for.
        if [[ "$_s" == *"/dev/ttyACM"*  || "$_s" == *"/dev/gpsdo"*     || \
              "$_s" == *"serial/by-id"* || "$_s" == *"serial/by-path"* ]]; then
            out+="${out:+, }${b##*/}"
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
        # NOT WRITABLE IS NOT AUTOMATICALLY A FAILURE.
        #
        # With systemd/wbr-gpsd.service active, RuntimeDirectory=wbr-gps,
        # RuntimeDirectoryMode=0755 and User=root leave /run/wbr-gps
        # root-owned, so an operator launcher cannot create a holder file --
        # and does not need to. The service owns the daemon for the life of the
        # MACHINE, not the life of this launcher, so there is no reference to
        # count and nothing for us to start or stop.
        #
        # Printing "GPS unavailable" here would be a false alarm that reads
        # exactly like the bug this whole file exists to remove: the consumer
        # would get a perfectly good fix while the launcher said it could not.
        # So ask the socket before complaining.
        if _wbr_gpsd_answering; then
            echo "[gps] wbr-gpsd already running and owned elsewhere (systemd unit?)" >&2
            echo "[gps] -- using it; no holder needed." >&2
            return 0
        fi
        echo "[gps] $WBR_GPSD_DIR not writable by $(id -un) -- GPS unavailable" >&2
        return 0
    fi

    # flock(1) IS THE ONE MISSING TOOL THAT FAILS UNSAFE, so refuse up front.
    #
    # The watchdog's liveness test is `! flock -x -n "$f" true && kill -0`.
    # With no flock the command exits 127, `!` reads that as "locked", and the
    # rule silently degrades to pid-only -- the exact scheme the lock was added
    # to replace, in which a forged or recycled-pid holder pins the GPSDO with
    # TIOCEXCL and nothing frees it. Review reproduced that: an UNLOCKED holder
    # naming an unrelated live process kept the daemon alive after the real
    # launcher was -9'd.
    #
    # Every other tool this file needs fails safe when absent -- no setsid
    # means no watchdog and no daemon, no setpriv or ps means the watchdog
    # gives up after its restart budget. flock is the exception, so it is the
    # one worth a preflight check. util-linux is not always in a minimal image.
    if ! command -v flock >/dev/null 2>&1; then
        echo "[gps] flock(1) not found (install util-linux) -- GPS unavailable." >&2
        echo "[gps] Refusing rather than running with a holder test that cannot" >&2
        echo "[gps] tell a dead holder from a live one." >&2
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
    # 0700, NOT the umask default. tmpfiles/wbr-gps.conf governs only the
    # parent, so `mkdir -p` here left holders at 0775 under the usual 0002
    # umask -- group-writable. Neither holder open below can use O_NOFOLLOW
    # (the shell has no such redirection), so a symlink planted at
    # holders/<pid> gets truncated and appended to instead: review demonstrated
    # it emptying a file. The parent being 0750 is what made that
    # operator-only, which is a different statement from it being safe.
    mkdir -m 0700 -p "$WBR_GPSD_HOLDERS" 2>/dev/null || true
    local _hf="$WBR_GPSD_HOLDERS/$$"

    # REGISTER UNDER A HIDDEN NAME, THEN RENAME INTO PLACE.
    #
    # The obvious order -- create holders/<pid>, open it, lock it -- has a race
    # that review reproduced. Between the open and the `flock` the file exists,
    # is UNLOCKED, and names a live pid, which is exactly the state the
    # watchdog's prune classifies as dead:
    #
    #     if ! flock -x -n "$f" true && kill -0 "$pid"
    #
    # `flock -x -n` succeeds on an unlocked file, so `!` is false and the file
    # is deleted. The launcher then locks an inode with no name and reports
    # "joined as holder <pid>" having registered nothing. When the other
    # launcher leaves, the watchdog sees no holders and kills the daemon while
    # this one is still running and still needs it.
    #
    # Measured window 0.5-3 ms against a 1 Hz poll, so ~0.1-0.4% per launcher
    # that joins an existing daemon. The concrete case is drive-survey.sh
    # joining a session the GUI started: close the GUI and the survey loses
    # position for the rest of the drive. Worse than the handover race admitted
    # below, which costs a brief gap, because this one looks like success.
    #
    # `.reg.<pid>` is invisible to the watchdog: its prune globs "$HOLDERS"/*,
    # which does not match a leading dot. So the file is created, opened and
    # LOCKED while unprunable, and rename(2) then publishes it atomically with
    # the lock already on the inode. There is no window in which a visible
    # holder file is unlocked.
    #
    # `touch` rather than `: >`: a redirection failure is reported by the shell
    # before the 2>/dev/null on the same line takes effect (redirections apply
    # left to right), so the old form leaked a raw "line 198: Permission
    # denied" past the handler and the operator saw a bash line number instead
    # of a [gps] message.
    local _reg="$WBR_GPSD_HOLDERS/.reg.$$"
    if touch "$_reg" 2>/dev/null; then
        # AND HOLD A SHARED LOCK ON IT for as long as this process lives.
        #
        # A pid is not a handle. Pruning by `kill -0 <name>` is wrong in two
        # opposite directions: a recycled pid keeps a dead holder's file
        # looking alive, which is the "device held by nothing" outcome the
        # comment above claims cannot happen; and kill -0 on another user's
        # live process fails with EPERM, which reads as dead and evicts a
        # holder that is still running.
        #
        # A LOCK ALONE DOES NOT FIX THAT, and an earlier version of this
        # comment said it did -- "the kernel drops it when the holder dies by
        # ANY means, including -9, with nothing to poll and nothing to
        # misread". That is false, and the watchdog comment forty lines below
        # spends a paragraph explaining why: a flock lives on the open file
        # DESCRIPTION, so a -9'd launcher's surviving children keep it held.
        # The two assertions sat in the same file, contradicting each other,
        # until review pointed it out. The prune therefore needs BOTH halves,
        # and the pid half is the one that handles -9.
        #
        # What the lock does buy is the other direction: a forged or stale
        # file naming a live pid is not mistaken for a live holder, because
        # whoever planted it did not lock it.
        #
        # Append, not truncate: the file already exists from the line above,
        # so this open cannot fail and take the launcher down with it.
        exec {WBR_GPSD_HOLDER_FD}>>"$_reg"
        flock -s "$WBR_GPSD_HOLDER_FD" 2>/dev/null || true

        # Publish it, lock and all. Only now is this process a holder.
        if mv -f "$_reg" "$_hf" 2>/dev/null; then
            WBR_GPSD_HELD=1
        else
            # Could not publish: drop the fd and the temp file rather than
            # leaving a locked orphan and a HELD flag that would make
            # session_stop rm a holder this process never registered.
            exec {WBR_GPSD_HOLDER_FD}>&- 2>/dev/null || true
            WBR_GPSD_HOLDER_FD=
            rm -f "$_reg" 2>/dev/null || true
            echo "[gps] could not register a GPS holder in $WBR_GPSD_HOLDERS" >&2
        fi
    else
        # WBR_GPSD_HELD stays unset. It used to be set here unconditionally,
        # which was harmless for the device (the watchdog saw no holders and
        # exited) but made session_stop rm a file this process never created,
        # and left the operator reading "did not come up" with no cause.
        echo "[gps] cannot write $WBR_GPSD_HOLDERS -- GPS will be unavailable" >&2
    fi

    # No holder, no daemon. The watchdog's first poll would find an empty
    # holders directory, exit, and pdeathsig would kill the daemon it had just
    # started -- so starting one here only takes the GPSDO for a second and
    # hands an unmigrated consumer an EBUSY on the way past.
    if [[ "$WBR_GPSD_HELD" != "1" ]]; then
        return 0
    fi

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
        # A flock lives on the open file DESCRIPTION, not on the descriptor, so
        # every process inheriting that descriptor shares the lock. The holder
        # fd is opened WITHOUT FD_CLOEXEC on purpose, because drive-survey.sh
        # replaces itself with the survey and the holder must survive that, and
        # this watchdog is forked afterwards. So without this close the
        # watchdog, the daemon it spawns and even its sleep all hold the
        # launcher lock, and the prune lock test can never acquire it.
        #
        # THIS LINE IS NOT WHAT MAKES THE -9 CASE WORK, and an earlier version
        # of this comment said it was ("the whole reason"). Mutation testing
        # disproved it both ways: delete this line and both watchdog tests
        # still pass, because the `kill -0 "$pid"` half of the prune rule
        # notices the launcher is gone regardless of who holds the lock. Keep
        # this line but reduce the rule to lock-only and
        # check_watchdog_releases_on_sigkill FAILS. The pid half is the
        # mechanism; this close is defence in depth that keeps the lock half
        # meaningful for the file of a launcher that was killed with -9.
        #
        # The distinction matters because the wrong attribution invites a real
        # regression: someone reads "we close the fd, so the kill -0 is
        # redundant", removes the pid half, and the suite stays green while a
        # a -9 launcher surviving child pins the GPSDO with TIOCEXCL forever.
        # That regression has already shipped here once -- it arrived with the
        # flock holders, and the pid scheme they replaced handled -9 correctly.
        # Found by adversarial testing, not by the suite, because
        # check_watchdog_restarts.sh killed the DAEMON and never the launcher.
        # Validated before the eval. HFD comes from WBR_GPSD_HOLDER_FD, which
        # bash sets to an integer -- but only inside the `if touch` branch, so
        # a launcher whose holder creation failed passes through whatever it
        # inherited from the environment, and that string was evaluated. Review
        # built a working payload: `0>&- ; <command> ; ` runs the command,
        # because an `exec` carrying only redirections does not replace the
        # shell, and the 2>/dev/null makes it silent. The preconditions are
        # operator-side, so it was never a privilege boundary -- but this is
        # the one code path whose whole job is the kill -9 safety property, and
        # the guard costs nothing.
        if [[ "$HFD" =~ ^[0-9]+$ ]]; then eval "exec ${HFD}>&-" 2>/dev/null || true; fi

        start_daemon() {
            # KEEP THE DAEMON LOG. This was >/dev/null 2>&1, so every one of
            # the daemons own diagnostics was discarded on the supported path:
            # "another daemon holds <lock>", "TIOCEXCL failed on ...", "no such
            # group", "at the 64 client cap, refusing further connections",
            # "refusing to broadcast a FIX containing a newline", "pausing
            # accept for 1000 ms". A tampering attempt or a permission
            # misconfiguration left no trace at all, and install.sh conceded
            # this by telling the operator to re-run the daemon by hand to see
            # why it failed. 0640, in the runtime directory that is already
            # 0750, and it goes away with /run on reboot.
            local log="$DIR/wbr-gpsd.log"
            : >>"$log" 2>/dev/null || true
            chmod 0640 "$log" 2>/dev/null || true
            setpriv --pdeathsig TERM "$BIN" \
                --socket "$SOCK" --lock "$DIR/wbr-gpsd.pid" --group "" \
                >>"$log" 2>&1 &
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
                # Together they cover the failure of the other, which is not
                # same as being airtight, and an earlier version of this
                # comment overclaimed ("Together they are tight. A forged file
                # is unlocked."). A forged file is unlocked only if whoever
                # planted it declines to lock it. Review planted a holder named
                # for an unrelated live `sleep 900` and held a lock on it with
                # a second `setsid flock`: both halves read live and the daemon
                # stayed up indefinitely after the last real holder died. The
                # non-adversarial version is pid recycling inside the 1 s poll
                # window, which self-corrects when the reusing process exits.
                #
                # What bounds this is the directory, not the rule: holders is
                # created 0700 inside a 0750 parent, so only the operator can
                # plant anything here, and the operator can stop the daemon by
                # hand anyway. It is written down because the previous wording
                # claimed a property the rule does not have.
                #
                # An orphaned child holds the lock but its parent pid is gone.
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
                    # Eleven failures in eleven seconds is not a crash to ride
                    # out (the test is -gt 10, so the tenth still restarts),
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
