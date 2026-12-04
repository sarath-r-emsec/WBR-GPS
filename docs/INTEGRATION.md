# wbr-gpsd integration contract

Everything needed to take GPS position from `wbr-gpsd` in an arbitrary program or
script. Self-contained: no WBR repo needs to be linked, imported or vendored, and
nothing here depends on any particular launcher.

---

## 1. The one rule

**Never open the GNSS serial device yourself.** `wbr-gpsd` holds it with
`TIOCEXCL`, which is kernel-enforced: a second `open()` of the same tty returns
`EBUSY`. One tty with two readers tears NMEA sentences in half, and ModemManager
adds an uninvited third by writing AT strings at any new serial device.

So there is no fallback path. If the daemon is unreachable, report "no position"
honestly — do not try the device. A program that falls back to the tty will work
on the developer's bench and corrupt every other consumer in the field.

---

## 2. Prerequisites on the machine

```bash
# in the WBR-GPS checkout
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
sudo ./install.sh
```

`install.sh` puts `wbr-gpsd` on `PATH` and installs a `tmpfiles.d` entry that
recreates `/run/wbr-gps` on every boot. The socket cannot bind without that
directory.

```bash
id -nG | tr ' ' '\n' | grep -x dialout      # required; else:
sudo usermod -aG dialout "$USER"            # then log out and back in
```

**Do not run `systemctl enable --now wbr-gpsd`** unless every consumer on the box
reads from the daemon. An always-on daemon owns the receiver full time and picks
it by its own rules, which prevents a caller from choosing a different receiver
(see §4).

**Build from `main`.** It is the only ref a consumer should use. It holds both
receivers open, chooses between them itself, and emits every field in section 5.

| ref | status |
|---|---|
| `main` | **use this.** Both receivers, `position_source`, `fix`, `last_known`, `ext_ref_present`, `fix_mono_ms` |
| `feat/sparkfun-gnss` | history. `git cherry -v main feat/sparkfun-gnss` marks all six of its commits `-`, i.e. already present in `main` — they were re-applied under new SHAs, so they are patch-equivalent rather than ancestors. Checking out the branch would *remove* this document, `receiver_paths`, `test_two_receivers` and the watchdog checks. Re-check with `git cherry -v main feat/sparkfun-gnss` and `git diff --shortstat main feat/sparkfun-gnss` rather than trusting a count pasted here, which goes stale every time `main` moves |
| `feat/gps-proxy-daemon`, `feat/portable-paths`, `feat/prefix-install` | history. Strictly behind `main`: zero commits not in it |

Nothing is built from those refs. Exactly two files on `feat/sparkfun-gnss` are
genuinely absent from `main` — `python/wbr_gps_client.py` and its
`python/test_wbr_gps_client.py` — and that is deliberate: `eb6001b`, which is an
ancestor of `main`, deleted both when the client moved to
`scanner/wbr_gps_client.py` in SIGINT_GUI, its only user.
Section 6 carries an equivalent client in full for anyone outside the WBR tree.

### Do not pick the receiver yourself

Earlier revisions of this document told you to pass `--serial`, because `main`
autodetected the Leo Bodnar GPSDO and nothing else. **That is no longer true, and
following it now costs you the fallback receiver.**

`main` opens *both* ports and keeps both open — the SparkFun u-blox survey board
in the primary slot, the Leo Bodnar GPSDO in the fallback slot — and parses each
into its own store. Every tick `select_position()` decides which store feeds the
published snapshot: the survey board while it has a usable fix, the GPSDO when it
does not, with a dwell on the way back so the label cannot flap. `position_source`
tells you which one you actually got.

So the normal invocation names no device at all:

```bash
wbr-gpsd &        # socket path comes from the environment -- see section 3
```

`--serial PATH` still works, and still sticks with a GPSDO attached, but on
current `main` it **pins one receiver and leaves the second port unopened**:
`resolve_receiver_paths()` returns an empty fallback path, so there is nothing to
hand over to, and `position_source` must be classified from the device path
rather than being known from `by-id`. Use it only to force one specific board —
a bench with two attached and a test that must read just one.

---

## 3. Connect to a daemon somebody else started

The common case. Socket path, in precedence order:

1. `$WBR_GPS_SOCKET` if set
2. `$WBR_GPS_SOCKET_DIR/gpsd.sock` if set
3. `/run/wbr-gps/gpsd.sock` — the default

**Resolve all three. Do not hardcode (3).** This is the single most common
integration bug, and it is silent: a client that only ever looks at
`/run/wbr-gps/gpsd.sock` reports "GPS service down" on every prefix or
container install, with a healthy daemon serving two directories away and
nothing in the error to say so. The `wbr` container root is exactly such an
install — it puts the socket under `$XDG_RUNTIME_DIR/wbr-gps` and exports
`WBR_GPS_SOCKET_DIR` into every process — so this is not a theoretical case.

Eleven lines, no dependency on this repo, for a client that does not link
`wbr_gps_core` (see §8 for the one that does):

```cpp
#include <cstdlib>
#include <string>

// Keep this in step with wbr_gps::default_socket_path(). An env var that is
// exported but empty counts as unset.
inline std::string wbr_gps_socket_path()
{
    if (const char* s = std::getenv("WBR_GPS_SOCKET");     s && *s) return s;
    if (const char* d = std::getenv("WBR_GPS_SOCKET_DIR"); d && *d)
        return std::string(d) + "/gpsd.sock";
    return "/run/wbr-gps/gpsd.sock";
}
```

```bash
# the same rule in shell
SOCK="${WBR_GPS_SOCKET:-${WBR_GPS_SOCKET_DIR:+$WBR_GPS_SOCKET_DIR/gpsd.sock}}"
SOCK="${SOCK:-/run/wbr-gps/gpsd.sock}"
test -S "$SOCK" && echo "a daemon is serving on $SOCK"
```

If a socket is already there, **use it, do not start a second daemon.** The
first one already owns the receiver and serves any number of clients.

**Do not lean on the singleton lock to enforce that for you.** The lock is
`wbr-gpsd.pid` *beside the resolved socket* — it moves with `$WBR_GPS_SOCKET` and
`$WBR_GPS_SOCKET_DIR` exactly as the socket does (`default_lock_path()`,
`src/gps_types.cpp`). So it only serialises two daemons that resolved the **same**
socket path. Two launchers that resolve *different* paths — the normal failure in
a prefix or container install, which is the case this section exists for — take
no lock against each other at all, and the collision surfaces one layer down as
`TIOCEXCL` refusing the device: still safe, but the diagnostic degrades from
"already running" to "device busy".

---

## 4. Start one yourself, for the lifetime of your run

Only when nothing is serving. Two decisions: which receiver, and who cleans up.

```bash
# All three levels, exactly as in section 3. Resolving only two is the bug
# section 3 warns about, and it is just as silent here.
SOCK="${WBR_GPS_SOCKET:-${WBR_GPS_SOCKET_DIR:+$WBR_GPS_SOCKET_DIR/gpsd.sock}}"
SOCK="${SOCK:-/run/wbr-gps/gpsd.sock}"

if [ ! -S "$SOCK" ]; then
    # Let the daemon pick the receiver. This is the right call on `main`: it
    # opens both and hands over between them by itself.
    wbr-gpsd --socket "$SOCK" >> /tmp/wbr-gpsd.log 2>&1 &
    WBR_PID=$!

    # Pinning one board is possible, but it costs you the fallback (see §2):
    #   wbr-gpsd --serial /dev/serial/by-id/usb-u-blox_AG_... --socket "$SOCK" &

    sleep 0.5
    kill -0 "$WBR_PID" 2>/dev/null || {
        echo "wbr-gpsd failed to start -- see /tmp/wbr-gpsd.log" >&2
        echo "check: 'id -nG' includes dialout, and /run/wbr-gps exists" >&2
        WBR_PID=""
    }
fi

trap '[ -n "${WBR_PID:-}" ] && kill "$WBR_PID" 2>/dev/null' EXIT
```

**Never report ownership you do not have.** A daemon that dies at startup — wrong
port, no `dialout`, `/run/wbr-gps` missing — otherwise looks like a working one
while every row comes back blank. Check `kill -0` and say so.

### If you do pin a board: identifying it

The SparkFun board carries u-blox silicon and its USB descriptor is u-blox's own,
so `by-id` reads:

```
/dev/serial/by-id/usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if00
```

The string "SparkFun" never appears — do not match on it. The daemon matches the
same way, case-insensitively on `u-blox` (`src/device_presence.cpp`). A GPSDO's
receiver is built for timing and is the weaker one while moving, which is why
`select_position()` prefers the survey board; a caller that must pin one can scan
for it the same way:

```bash
pick_receiver() {
    local d=/dev/serial/by-id n
    [ -d "$d" ] || return 1
    for n in "$d"/*u-blox* "$d"/*u_blox*; do [ -e "$n" ] && { echo "$n"; return 0; }; done
    for n in "$d"/*Leo_Bodnar*;              do [ -e "$n" ] && { echo "$n"; return 0; }; done
    for n in "$d"/*GPS*;                     do [ -e "$n" ] && { echo "$n"; return 0; }; done
    return 1    # nothing attached -- say so, do not guess /dev/ttyACM0
}
```

Returning a guess like `/dev/ttyACM0` when the scan matched nothing is worse than
returning nothing: a stray ACM device (a modem, an Arduino, a radio's CDC
interface) would be opened exclusively and then parsed for NMEA that never
arrives.

### Useful flags

| flag | meaning |
|---|---|
| `--socket PATH` | where to serve. The default is the §3 precedence, resolved at startup: `$WBR_GPS_SOCKET`, else `$WBR_GPS_SOCKET_DIR/gpsd.sock`, else `/run/wbr-gps/gpsd.sock` |
| `--serial PATH` | pin this one receiver and open no second port (see §2) |
| `--lock PATH` | singleton lock. The default is placed *beside* the resolved socket as `wbr-gpsd.pid`, so lock and socket can never end up in different directories |
| `--group NAME` | group for the socket. **Default: empty, which leaves ownership untouched** — pass a name to chown it |
| `--hid PATH` | GPSDO lock source. Default: autodiscover; `--hid /dev/null` disables it |
| `--baud N` | serial baud (irrelevant for USB CDC devices) |
| `--stale-ms N` | how long a position stays trustworthy, in ms (default `10000`) |
| `--by-id-dir PATH` | override `/dev/serial/by-id` for the receiver scan; for tests |
| `--foreground` | accepted and ignored — the daemon never daemonises |
| `--help`, `-h` | print usage to stdout and exit 0 |

---

## 5. Wire protocol

One JSON object per line over a Unix stream socket. Requests:

```
{"op":"get"}                      one FIX, then the daemon closes
{"op":"watch","nmea":true}        a FIX stream, plus raw NMEA lines
```

On connect the daemon sends:

```json
{"class":"HELLO","proto":1,"daemon":"wbr-gpsd/1.0"}
```

Then `FIX` objects:

```json
{"class":"FIX","seq":548,"device_present":true,"ext_ref_present":true,
 "serial_ok":true,"hid_ok":true,"gpsdo_locked":true,
 "has_fix":true,"fix_quality":1,"satellites":5,"hdop":1.39,
 "lat":13.0028535,"lon":77.6798595,"alt_m":914.90,"speed_kph":0.000,
 "time_utc":"090859.50","fix_age_ms":772,"fix_mono_ms":41234567,
 "position_source":"u-blox",
 "fix":{"lat":13.0028535,"lon":77.6798595,"alt_m":914.90,"speed_kph":0.000,
        "hdop":1.39,"satellites":5,"quality":1,"age_ms":772,"source":"u-blox"},
 "last_known":{"lat":13.0028535,"lon":77.6798595,"alt_m":914.90,
               "speed_kph":0.000,"age_ms":772,"source":"u-blox"}}
```

That is the whole line as `src/json_io.cpp` emits it, in order. The flat fields
come first by design — see the parser warning below.

| field | type | meaning |
|---|---|---|
| `seq` | int | monotonic counter; increments every publish |
| `device_present` | bool | a receiver was found on the system |
| `serial_ok` | bool | **the daemon currently holds the serial port** |
| `hid_ok` | bool | it holds the GPSDO's hidraw device |
| `gpsdo_locked` | bool | the GPSDO reports its 10 MHz locked |
| `has_fix` | bool | **there is a real position** |
| `fix_quality` | int | NMEA GGA quality; 0 = no fix |
| `satellites` | int | satellites used in the fix |
| `hdop` | float | horizontal dilution of precision |
| `lat` `lon` | float | degrees; **meaningless unless `has_fix`** |
| `alt_m` | float | metres |
| `speed_kph` | float | from RMC |
| `time_utc` | string | NMEA `hhmmss.ss`, not a date |
| `fix_age_ms` | int | age of the position in ms, or **`-1` when no fix has ever been seen**. Do not test `== 0` for "never" — a position that arrived this millisecond also reads `0`, so that test misreads the freshest possible fix as the absence of one. Never infer "fresh" from a small value either: decide on `has_fix` first, and only then use the age |
| `position_source` | string | which receiver the position came from. Exactly `"u-blox"` or `"lbe-1421"` (`gps_types.hpp`'s `kPositionSourceUBlox` / `kPositionSourceLeoBodnar`), or `""` before the first fix and when the device could not be identified. **Match those spellings, not `"ublox"`.** This is the only field that separates "the survey board has a fix" from "the survey board is blind and this is the GPSDO's timing position": `serial_ok` cannot, because it is true when *either* port is held |

With `watch`, raw sentences arrive too:

```json
{"class":"NMEA","raw":"$GNRMC,...*6A","t_unix_ms":1788340141598,"dropped":0,
 "source":"u-blox"}
```

| field | type | meaning |
|---|---|---|
| `raw` | string | the sentence as received, checksum included |
| `t_unix_ms` | int | wall-clock arrival time |
| `dropped` | int | sentences this client missed by falling behind |
| `source` | string | **which receiver this sentence came from** — same spellings as `position_source`, or `""` if unknown |

`source` is the per-sentence counterpart of `position_source`, and a `watch`
consumer that writes one capture file needs it: with two receivers attached the
raw stream can change which one it carries on a replug, and without the tag that
switch is unannounced and the capture cannot be split apart afterwards. Only the
receiver currently feeding the published position is broadcast, so the stream
does not interleave two devices — it hands over between them.

**Treat the object as open: ignore keys you do not know.** Current `main` emits
all of these, including the four that older revisions of this document described
as belonging only to "later builds":

| field | type | meaning |
|---|---|---|
| `ext_ref_present` | bool | same value as `device_present`, under a name that says what it means: a Leo Bodnar is on USB, so an SDR can be pointed at an external 10 MHz |
| `fix_mono_ms` | int | monotonic timestamp of the position, the raw input to `fix_age_ms`. `0` means no fix has ever been seen, which is what makes `fix_age_ms` `-1` |
| `fix` | object or `null` | the position **and its trust metadata together**; non-null only while the position is trustworthy |
| `last_known` | object or `null` | non-null whenever a position has ever been measured, fix or not, carrying its real age |

A client that rejects unexpected keys breaks on the next daemon update for no
reason, so ignore what you do not recognise.

**`fix` and `last_known` contain their own `lat`/`lon`, and that is a trap for a
substring parser.** The daemon emits the flat fields FIRST and the nested objects
LAST, deliberately, so that a scanner looking for the first `"lat":` in the line
finds the flat one. Reverse the order and every such client silently starts
reading the nested copy. **Parse with a real JSON parser** -- the client in
section 6 uses `json.loads` and is safe -- and never grep the line for `lat=`.

`dropped` is how a client learns it fell behind — the daemon tells it rather than
hiding it. Every double is guarded against NaN/Inf before encoding, so the output
is always parseable JSON.

### Reading the status correctly

Check in this order; each one makes the next meaningful:

1. **connected at all** — `connect()` succeeded and a `FIX` line arrived. If not,
   the service is down. Nothing else can be trusted; a cached position from a
   daemon that died ten minutes ago is the failure this design removes.
2. **`serial_ok`** — false means the daemon is up but holds no receiver:
   unplugged, wrong port, or no permission.
3. **`has_fix`** — false means the receiver is held but has no position yet.
   Look at `satellites`: 0 = antenna seeing nothing, 1-3 = obstructed sky,
   4+ = give it a minute for ephemeris. A 3D fix needs 4.
4. **`fix_age_ms`** — only then. Treat anything older than ~8 s as stale and
   record no position rather than a drifting one.

An unpositioned row should be *blank*, never the last known position with a fresh
timestamp. That makes an unplugged receiver look like a working one, and stamps a
survey with wherever the receiver last was.

---

## 6. Minimal Python client

Standard library only. Nothing to install, nothing to vendor.

```python
import json, os, socket

def socket_path():
    p = os.environ.get("WBR_GPS_SOCKET")
    if p:
        return p
    d = os.environ.get("WBR_GPS_SOCKET_DIR")
    return os.path.join(d, "gpsd.sock") if d else "/run/wbr-gps/gpsd.sock"

def get_once(path=None, timeout=1.0):
    """One FIX dict, or None if the service is unreachable. Never raises."""
    path = path or socket_path()
    s = None
    try:
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(timeout)
        s.connect(path)
        s.sendall(b'{"op":"get"}\n')
        buf = b""
        while len(buf) < 65536:
            chunk = s.recv(4096)
            if not chunk:
                break
            buf += chunk
            lines = buf.split(b"\n")
            buf = lines.pop()                 # keep the partial line
            for line in lines:
                try:
                    msg = json.loads(line)
                except Exception:
                    continue                  # HELLO or a partial read
                if isinstance(msg, dict) and msg.get("class") == "FIX":
                    return msg
        return None
    except Exception:
        return None                           # down, absent, or no permission
    finally:
        if s is not None:
            try:
                s.close()
            except Exception:
                pass

def position(snap):
    """(lat, lon) when it is real, else None."""
    if not snap or not snap.get("serial_ok") or not snap.get("has_fix"):
        return None
    if snap.get("fix_age_ms", 0) > 8000:
        return None
    return (snap["lat"], snap["lon"])
```

Use:

```python
snap = get_once()
if snap is None:
    log("GPS: service down -- rows will carry no position")
else:
    pos = position(snap)
    if pos:
        lat, lon = pos
    elif not snap["serial_ok"]:
        log("GPS: daemon up but holds no receiver")
    else:
        log("GPS: no fix yet (%s satellites)" % snap.get("satellites", -1))
```

### Continuous use

For anything hot-looping, do not call `get_once()` per sample — open one `watch`
and keep the latest object in a variable:

```python
def watch(on_fix, path=None):
    """Blocking. Calls on_fix(dict) for every FIX until the socket closes."""
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.connect(path or socket_path())
    s.sendall(b'{"op":"watch"}\n')
    buf = b""
    with s.makefile("rb") as f:
        for line in f:
            try:
                msg = json.loads(line)
            except Exception:
                continue
            if isinstance(msg, dict) and msg.get("class") == "FIX":
                on_fix(msg)
```

Run it on a thread and have the main loop read the last value. Reconnect on
`OSError` with a short backoff; the daemon reopens the receiver by itself within
a few seconds of a replug.

---

## 7. Shell check, no code

The repo ships a tool for this, and it is the reliable option (`socat` is often
not installed):

```bash
./tools/gpsq                 # prints HELLO then a FIX line
```

`gpsq` resolves the same three levels as §3, so it finds a prefix or container
daemon with no argument. Pass `--socket PATH` only to reach one deliberately
placed somewhere else.

With `socat`, if it happens to be present:

```bash
# Resolve the path first -- the same two lines as section 3. Hardcoding
# /run/wbr-gps/gpsd.sock here is the bug section 3 opens with.
SOCK="${WBR_GPS_SOCKET:-${WBR_GPS_SOCKET_DIR:+$WBR_GPS_SOCKET_DIR/gpsd.sock}}"
SOCK="${SOCK:-/run/wbr-gps/gpsd.sock}"

printf '{"op":"get"}\n' | socat - UNIX-CONNECT:"$SOCK"
```

---

## 8. C++, if linking is acceptable

Decide at **configure** time and bake it in; never fall back at run time.

```cmake
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/../WBR-GPS/CMakeLists.txt)
    add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../WBR-GPS
                     ${CMAKE_CURRENT_BINARY_DIR}/wbr-gps EXCLUDE_FROM_ALL)
    target_link_libraries(your_prog PRIVATE wbr_gps_core)
    target_include_directories(your_prog PRIVATE
                               ${CMAKE_CURRENT_SOURCE_DIR}/../WBR-GPS/include)
    target_compile_definitions(your_prog PRIVATE HAVE_WBR_GPS)
endif()
```

```cpp
#include "wbr_gps/client.hpp"

wbr_gps::Client gps;
gps.start();                  // background thread keeps a cache fresh
auto s = gps.snapshot();      // lock-guarded copy, no syscall -- hot-loop safe
if (s.service_ok && s.has_fix) use(s.lat, s.lon);
```

`service_ok` is the library's "I am connected right now" flag — the equivalent of
step 1 in §5. It does not exist on the wire; a raw client infers it from having
received a `FIX`.

If the project builds with `-ffast-math`, scope it off the GPS library:

```cmake
target_compile_options(wbr_gps_core PRIVATE -fno-fast-math -fno-finite-math-only)
```

`-ffast-math` implies `-ffinite-math-only`, under which the compiler folds away
the `isfinite()` guards that keep `nan` off the wire, where `json.loads` rejects
it outright.

---

## 9. Failure modes

| symptom | meaning |
|---|---|
| `connect()` → `ENOENT` | no daemon; the socket does not exist |
| `connect()` → `ECONNREFUSED` | stale socket file, daemon gone |
| `connect()` → `EACCES` | not in the socket's group — check `dialout` |
| connected, `serial_ok=false` | daemon holds no receiver: unplugged, wrong `--serial`, or no permission |
| `serial_ok=true`, `has_fix=false`, `satellites=0` | antenna not connected (an active antenna is required) |
| `serial_ok=true`, `has_fix=false`, `satellites=1-3` | obstructed sky — window, or outside |
| `has_fix=true` but `fix_age_ms` climbing | receiver went silent; position is stale, stop using it |
| daemon exits immediately at startup | `/run/wbr-gps` missing, or not in `dialout` — read its log |
| your `open()` of the tty → `EBUSY` | working as designed. Use the socket |

---

## 10. Invariants this daemon guarantees

| | |
|---|---|
| G1 | Exactly one process owns the device (`TIOCEXCL`, kernel-enforced) |
| G2 | No client can block another — each has its own bounded queue |
| G3 | No client can block the daemon — it never blocks on a write |
| G4 | Unavailability is reported explicitly, never guessed |
| G5 | No client has any fallback that opens the device |

G5 is enforced at build time in this repo by `tests/check_no_device_access.sh`.
An external consumer should hold itself to it by hand.

---

## 11. Acceptance checklist

- [ ] `test -S "$SOCK"` passes while your program runs, with `$SOCK` resolved by
      the §3 rule — **not** hardcoded to `/run/wbr-gps/gpsd.sock`
- [ ] `get_once()` returns a dict, not `None`
- [ ] `serial_ok` is `true`
- [ ] with the antenna outside, `has_fix` becomes `true` and `lat`/`lon` are plausible
- [ ] your program records **no** position when the daemon is stopped mid-run,
      rather than the last one it saw
- [ ] your program never opens `/dev/ttyACM*`, `/dev/gpsdo` or
      `/dev/serial/by-id/*` — `grep` the source to be sure
- [ ] killing your program leaves no `wbr-gpsd` behind, if it started one

---

## 12. Provenance of this document

The field table is taken from `src/json_io.cpp`'s encoder on `main` — the
`snprintf` format string *is* the wire format, so the table is in the order the
daemon emits.

Revised on 4 Dec 2026 against `main` at `af23b27`. The previous revision
described a single-receiver `main` without `position_source` and a never-fixed
`fix_age_ms` of `0`, and pointed consumers at `feat/sparkfun-gnss` for dual
receiver support. All of that had been merged into `main` and the document had
not followed; every such claim above is now checked against the source named
beside it.

The Python in §6 was extracted from this file and run against a live `wbr-gpsd`
holding a receiver, on 4 Nov 2026. All of it passed:

```
1. no socket at all        -> None (correct)
2. stale non-socket file   -> None (correct)
3. socket_path() default   -> .../s.sock
4. get_once() keys         -> alt_m,class,device_present,...,serial_ok,speed_kph,time_utc
5. serial_ok/has_fix       -> True True sats=9 age=8ms
6. position(snap)          -> (13.0029367, 77.6798117)
7. position() rejects stale-> None
8. position() rejects nofix-> None
9. watch() streamed        -> 7 FIX objects, seq 7..13
```

The `--serial` hand-over was measured with the GPSDO physically attached and a
u-blox pinned: the daemon reported the u-blox's position
(`lat=13.0029367 lon=77.6798117`), not the GPSDO's, for the whole run. The
dual-receiver path gave a real fix from the attached board
(`lat=13.0030248 lon=77.6797032 fix=1 sats=3`).

The §3 socket precedence was exercised end to end on `main`: with
`WBR_GPS_SOCKET` set to a relative path the daemon bound there, put its lock
beside it, created nothing under `/run/wbr-gps`, a second daemon refused on that
lock, and `gpsq` reached the first through the same variable.

`sudo ./install.sh` was not exercised — everything above ran from a build
directory.
