#!/usr/bin/env bash
#
# THE CONSUMER GUARD, RUN AGAINST REAL BINARIES.
#
# Nothing tested this, and it shipped broken twice in opposite directions:
# once failing OPEN (starting the daemon on top of an unmigrated consumer) and
# once failing CLOSED on every real consumer, which meant wbr-gpsd never
# started at all on the supported launcher path -- a silent GPS outage. Both
# were found by review, not by the suite, because the only way to catch either
# is to run the guard against a binary and look at the answer.
#
# This builds the four binary shapes that matter from real compiled objects, so
# the marker and the device strings sit in .rodata exactly as they do in a
# consumer, rather than being faked with printf into a shell script.
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"
# shellcheck source=/dev/null
source "$REPO/tools/gpsd-session.sh"

T="$(mktemp -d)"
trap 'rm -rf "$T"' EXIT
FAILED=0

fail() { echo "FAIL: $*" >&2; FAILED=1; }
ok()   { echo "  $*"; }

CXX="${CXX:-c++}"
LIB="${1:-$REPO/build/libwbr_gps_core.a}"

# A binary that links the real client: carries the marker.
cat > "$T/migrated.cpp" <<'EOF'
#include "wbr_gps/client.hpp"
#include <cstdio>
int main() { std::printf("%s\n", wbr_gps::client_marker()); return 0; }
EOF

# Marker AND a device path in its own text -- the shape that broke the guard.
# phase2_server is exactly this: its --gps diagnostic names /dev/serial/by-id
# while saying it does NOT open the device. gsm_monitor is this too, because
# its standalone backend is compiled in unconditionally.
cat > "$T/migrated_mentions_device.cpp" <<'EOF'
#include "wbr_gps/client.hpp"
#include <cstdio>
int main() {
    std::printf("%s\n", wbr_gps::client_marker());
    std::printf("GPS is served by wbr-gpsd, which discovers the receiver "
                "itself via /dev/serial/by-id\n");
    std::printf("legacy path was /dev/ttyACM0\n");
    return 0;
}
EOF

# THE FAIL-OPEN THIS GUARD MUST NOT HAVE.
#
# A standalone consumer that merely DOCUMENTS the daemon's socket path. The
# line below is copied verbatim from WBR-SA's phase2_server --help text, so it
# is not a contrived string. A guard that accepted the socket path as evidence
# of a client called this migrated, started the daemon, and let it take the
# port this binary opens itself. Pinned here so that widening cannot come back
# unnoticed.
cat > "$T/socket_in_help.cpp" <<'EOF'
#include <cstdio>
int main() {
    std::printf("  --gps-socket PATH  wbr-gpsd socket path "
                "(default /run/wbr-gps/gpsd.sock)\n");
    std::printf("opening /dev/ttyACM0 directly\n");
    return 0;
}
EOF

# Standalone, and the only device it names is /dev/gpsdo -- this project's own
# kDefaultSerialPath and the udev symlink install.sh creates. The device test
# used to match only /dev/ttyACM and serial/by-id, so this shape escaped
# entirely and the daemon would have starved it.
cat > "$T/gpsdo_only.cpp" <<'EOF'
#include <cstdio>
int main() { std::printf("opening /dev/gpsdo\n"); return 0; }
EOF

# No client at all, and it opens the device: genuinely unmigrated.
cat > "$T/unmigrated.cpp" <<'EOF'
#include <cstdio>
int main() { std::printf("opening /dev/ttyACM0 directly\n"); return 0; }
EOF

# No client, no device: unrelated.
cat > "$T/unrelated.cpp" <<'EOF'
#include <cstdio>
int main() { std::printf("nothing to do with GPS\n"); return 0; }
EOF

for n in migrated migrated_mentions_device socket_in_help gpsdo_only unmigrated unrelated; do
    if ! "$CXX" -std=c++17 -I"$REPO/include" "$T/$n.cpp" \
            "$LIB" -lpthread -o "$T/$n" 2>"$T/$n.err"; then
        echo "SKIP: could not build $n (no compiler, or library not built)" >&2
        sed -n '1,3p' "$T/$n.err" >&2
        exit 0
    fi
done

echo "==> a migrated consumer must NOT be reported, even when it names a device"
for n in migrated migrated_mentions_device; do
    out="$(_wbr_gpsd_unmigrated_consumers "$T/$n")"
    if [[ -n "$out" ]]; then
        fail "$n reported as unmigrated: [$out] -- the daemon would refuse to start"
    else
        dev=$(strings "$T/$n" | grep -cE '/dev/ttyACM|serial/by-id')
        ok "$n: clear (and it does contain $dev device string(s))"
    fi
done

echo "==> a consumer with no client that opens the device MUST be reported"
out="$(_wbr_gpsd_unmigrated_consumers "$T/unmigrated")"
if [[ "$out" != *unmigrated* ]]; then
    fail "an unmigrated consumer was not reported: [$out]"
else
    ok "unmigrated: reported, as it must be"
fi

echo "==> a standalone consumer that only DOCUMENTS the socket path MUST be reported"
out="$(_wbr_gpsd_unmigrated_consumers "$T/socket_in_help")"
if [[ "$out" != *socket_in_help* ]]; then
    fail "a help-text mention of the socket path was accepted as a client: [$out] -- the guard fails OPEN"
else
    ok "socket_in_help: reported, as it must be"
fi

echo "==> a standalone consumer naming only /dev/gpsdo MUST be reported"
out="$(_wbr_gpsd_unmigrated_consumers "$T/gpsdo_only")"
if [[ "$out" != *gpsdo_only* ]]; then
    fail "/dev/gpsdo is not matched by the device test: [$out] -- the guard fails OPEN"
else
    ok "gpsdo_only: reported, as it must be"
fi

echo "==> an unrelated binary is not reported"
out="$(_wbr_gpsd_unmigrated_consumers "$T/unrelated")"
if [[ -n "$out" ]]; then fail "unrelated binary reported: [$out]"; else ok "unrelated: clear"; fi

# THE SIZE-DEPENDENT FAIL-OPEN. Every other fixture here is ~16 KB, which is
# precisely why the suite could not see it: SIGPIPE needs the producer to still
# be writing when the consumer leaves, and strings(1) finishes a small binary
# before a matching grep -q can exit. A real consumer does not. Padding an
# unmigrated binary past that threshold is the only fixture that reproduces it.
cp "$T/unmigrated" "$T/unmigrated_big"
head -c 2000000 /dev/urandom | base64 >> "$T/unmigrated_big"
chmod +x "$T/unmigrated_big"
cp "$T/migrated" "$T/migrated_big"
head -c 2000000 /dev/urandom | base64 >> "$T/migrated_big"
chmod +x "$T/migrated_big"

echo "==> a LARGE unmigrated consumer must be reported even under set -o pipefail"
out="$(set -o pipefail; _wbr_gpsd_unmigrated_consumers "$T/unmigrated_big")"
if [[ "$out" != *unmigrated_big* ]]; then
    fail "a $(stat -c%s "$T/unmigrated_big")-byte unmigrated consumer was NOT reported under pipefail: [$out] -- the guard fails OPEN on real binaries"
else
    ok "unmigrated_big ($(stat -c%s "$T/unmigrated_big") bytes), pipefail on: reported"
fi

echo "==> and a LARGE migrated consumer is still clear under set -o pipefail"
out="$(set -o pipefail; _wbr_gpsd_unmigrated_consumers "$T/migrated_big")"
if [[ -n "$out" ]]; then
    fail "migrated_big reported under pipefail: [$out]"
else
    ok "migrated_big: clear"
fi

echo "==> missing tools must fail CLOSED, not open"
# A PATH with neither strings nor grep. The guard must report every candidate
# rather than coming back empty, which would read as "everything is migrated".
mkdir -p "$T/emptybin"
out="$(PATH="$T/emptybin" _wbr_gpsd_unmigrated_consumers "$T/migrated")"
if [[ -z "$out" ]]; then
    fail "with no strings the guard came back EMPTY -- fails open"
else
    ok "no strings: [$out]"
fi
# grep is no longer used at all -- the guard matches in the shell, because the
# pipeline it replaced was a fail-open under pipefail. Assert the independence
# rather than deleting the case: with ONLY strings on PATH the guard must still
# give both answers correctly, not fall back to reporting everything.
mkdir -p "$T/stringsonly"
if command -v strings >/dev/null 2>&1; then
    ln -sf "$(command -v strings)" "$T/stringsonly/strings"
    out="$(PATH="$T/stringsonly" _wbr_gpsd_unmigrated_consumers "$T/unmigrated")"
    if [[ "$out" != *unmigrated* || "$out" == *"cannot verify"* ]]; then
        fail "without grep the guard could not scan: [$out]"
    else
        ok "no grep needed, unmigrated still reported: [$out]"
    fi
    out="$(PATH="$T/stringsonly" _wbr_gpsd_unmigrated_consumers "$T/migrated")"
    if [[ -n "$out" ]]; then
        fail "without grep a migrated binary was reported: [$out]"
    else
        ok "no grep needed, migrated still clear"
    fi
fi

echo "==> the real consumers, if they are built here"
for b in "$REPO/../WBR-SA/build/phase2_server" "$REPO/../WBR-GSM/build/gsm_monitor"; do
    [[ -x "$b" ]] || continue
    out="$(_wbr_gpsd_unmigrated_consumers "$b")"
    if [[ -n "$out" ]]; then
        fail "$(basename "$b") reported as unmigrated -- GPS would be unavailable"
    else
        ok "$(basename "$b"): clear"
    fi
done

if [[ "$FAILED" -ne 0 ]]; then
    echo "FAILED" >&2
    exit 1
fi
echo "PASS"
