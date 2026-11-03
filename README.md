# WBR-GPS

`wbr-gpsd` — a proxy daemon that owns the Leo Bodnar GPSDO and serves GPS to
every program in the SIGINT project at once.

## The problem it solves

One GPSDO, four programs that need it: the SIGINT GUI's status badge, RTSA
(`phase2_server`), `gsm_monitor`, and `gps_capture`.

A serial port is not a file. When two programs read a *file*, each gets its own
copy. `/dev/ttyACM0` has **one shared byte queue** — several readers race for
the same bytes and each ends up with a fragment. Measured on the real hardware
with three concurrent readers:

```
A: SerialException: ... multiple access on port?   crashed
C: SerialException: ... multiple access on port?   crashed
B: survived, but its first sentence was two GPS lines shredded together:
   ,,3,,5$G32,,,9151,,2,96*G3,,1,,,8,,6379$M055A3.5N7.500,*
```

There was a fifth reader nobody had accounted for: ModemManager, which probes
new serial devices by *writing* AT commands at them.

This cannot be fixed with a lock inside any one program. It needs a single
owner — which is what this daemon is.

## Install

WBR-GPS is an **optional** dependency of WBR-GSM and a **required** one of
WBR-SA. They are not the same, and an earlier version of this section said
they were.

WBR-GSM builds and runs with or without it: its CMake looks for a sibling
checkout and, finding none, compiles its own GPS reader instead and behaves as
it did before this daemon existed.

WBR-SA has no such fallback. `CMakeLists.txt` stops with an explicit
`FATAL_ERROR` when there is no sibling checkout, and `include/web_server.hpp`
includes `wbr_gps/client.hpp` and holds a `wbr_gps::Client` member
unconditionally -- there is no `#ifdef HAVE_WBR_GPS` anywhere in WBR-SA.

To get the daemon, check this repo out beside them:

```
~/prefix/src/WBR-GPS      <- this repo
~/prefix/src/WBR-GSM         (its CMake looks for ../WBR-GPS)
~/prefix/src/WBR-SA
```

SIGINT_GUI needs no checkout at all: it carries its own copy of the Python
client and talks to the daemon over the socket when one is running.

### 1. Build and test

```bash
cmake -S . -B build && cmake --build build -j$(nproc)
ctest --test-dir build            # expect 23/23
```

### 2. Try it without installing anything

Fully reversible — nothing system-wide is touched.

```bash
D=$(mktemp -d)
./build/wbr-gpsd --socket $D/s.sock --lock $D/pid --group "" &
./tools/gpsq --socket $D/s.sock    # expect HELLO then a FIX line
kill %1
```

Do **not** pass `--serial`. With no path given the daemon scans
`/dev/serial/by-id` for **both** receivers -- the u-blox into the primary slot,
the Leo Bodnar GPSDO into the fallback -- so port numbers do not matter.
`--serial` pins the primary **and disables the fallback entirely**, which is
rarely what you want: on this bench it leaves the daemon serving the GPSDO,
which usually has no sky, while the survey receiver that does is never opened.

### 3. Install

```bash
sudo ./install.sh
```

That is the whole install. It puts three files in place:

| path | purpose |
|------|---------|
| `/usr/local/bin/wbr-gpsd` | the daemon |
| `/etc/udev/rules.d/99-wbr-gps.rules` | creates `/dev/gpsdo`, sets `ID_MM_DEVICE_IGNORE=1` so ModemManager stops probing the port |
| `/etc/tmpfiles.d/wbr-gps.conf` | recreates `/run/wbr-gps` at every boot, owned by the operator and mode `0750`, so a launcher can create the socket without root and nobody else can plant files beside it |

**The daemon does not run as a service.** It is started by whichever launcher
needs it (`bash SIGINT`, `./run_rtsa.sh`) and dies with it, including on
`kill -9`. So the GPSDO is free whenever nothing is using it — which matters
while some programs still open the device directly and would get `EBUSY` from
an idle daemon holding the port.

Why this exists rather than `gpsd`: see [docs/adr/0001-own-daemon-rather-than-gpsd.md](docs/adr/0001-own-daemon-rather-than-gpsd.md).

**There is no systemd unit.** There used to be one, disabled, alongside the
holder/watchdog refcount — two lifetime mechanisms with nothing saying which
won. They disagree: the unit holds the GPSDO whether or not anything needs it,
which breaks every consumer that still opens the device directly, and it ran as
`root`, which turned a symlink in the runtime directory into root-level file
clobbering. It is gone, and `install.sh` removes one left by a previous
install. An always-on deployment is a different decision and should be made
deliberately rather than by enabling a unit that happened to be lying on disk.

There is nothing to enable. `install.sh` removes a unit left by an older
install, and an earlier version of this very section printed a
`sudo systemctl enable --now wbr-gpsd` block here, directly below the sentence
saying the unit was gone -- a command that now fails. If you genuinely want an
always-on daemon, that is a deliberate decision and needs a unit written for
it, with the consequence understood: it holds the GPSDO whether or not anything
needs it, so anything still opening `/dev/ttyACM0` directly gets `EBUSY`.

**Whoever runs the programs must be in the `dialout` group** (`id -nG`). The
udev rule sets the device `0660 root:dialout`; an account outside that group
cannot open GPS at all.

> **From this moment the daemon owns the serial port exclusively.** Any program
> still opening `/dev/ttyACM0` directly gets `EBUSY`. That is the guarantee
> working, not a fault — but it means the daemon and every migrated consumer
> must go live together. Merging a consumer change *early* is harmless; it just
> starts using the daemon once one exists.

`sudo ./tools/handoff-root.sh` runs the same install plus the root-only
checks around it. It prints a banner and waits — answer `y`; pressing Enter
defaults to No and does nothing. It is **not** destructive any more: the steps
that stopped and restarted a live service went with the systemd unit, and the
script says so itself.

### 4. Verify

```bash
tools/gpsq                              # HELLO, then a FIX with real lat/lon
ls -l /dev/gpsdo                        # -> ttyACM0
udevadm info -q property -n /dev/gpsdo | grep ID_MM_DEVICE_IGNORE
```

To confirm the daemon is the sole owner, **do not rely on `lsof`** — it
reports only processes you can see, and a daemon started by another launcher
session may not be among them, which looks identical to "nobody has it". (An
earlier version of this paragraph said the reason was that the daemon runs as
root. It does not: there is no privilege-changing code in it, and it runs as
the operator.) Ask the kernel instead:

```bash
python3 -c "import os; os.open('/dev/gpsdo', os.O_RDWR|os.O_NOCTTY)"
# expect: OSError [Errno 16] Device or resource busy
```

`EBUSY` proves something holds it exclusively.

### 5. The full end-to-end check

```bash
./tests/regression_all_consumers.sh     # expect ALL CHECKS PASSED
```

Runs four consumers concurrently for 60 s and asserts one device owner,
zero torn NMEA sentences, zero `SerialException`, a stable badge, and a
consistent position across consumers.

Read its scope before trusting it: two of the four are stand-ins (a `get_once`
probe for `gsm_monitor`, and `phase2_server --mock`), it covers four of the six
consumer builds, it never exercises the WBR-GPS-absent build, and its
single-owner sampling watches one device even though the daemon holds two. It
is also not a ctest entry, so nothing runs it automatically.

## Using it from your program

**C++**

Make it optional, so your program still builds where WBR-GPS is not checked
out. Decide at CONFIGURE time and bake it in -- never fall back at run time,
which would have your program open the device on a machine where the daemon is
merely slow to start, the exact contention this removes.

```cmake
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/../WBR-GPS/CMakeLists.txt)
    add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../WBR-GPS
                     ${CMAKE_CURRENT_BINARY_DIR}/wbr-gps EXCLUDE_FROM_ALL)
    target_link_libraries(your_prog PRIVATE wbr_gps_core)
    target_include_directories(your_prog PRIVATE
                               ${CMAKE_CURRENT_SOURCE_DIR}/../WBR-GPS/include)
    target_compile_definitions(your_prog PRIVATE HAVE_WBR_GPS)
else()
    message(STATUS "WBR-GPS not found -- building without daemon GPS support")
endif()
```

Then guard the call sites with `#ifdef HAVE_WBR_GPS`. WBR-GSM does exactly
this; copy from there. WBR-SA does **not** -- it requires WBR-GPS
unconditionally and has no `#ifdef` to copy.

```cpp
#include "wbr_gps/client.hpp"

wbr_gps::Client gps;
gps.start();                       // background thread keeps a cache fresh
auto s = gps.snapshot();           // lock-guarded copy, no syscall — hot-loop safe

if (s.service_ok && s.has_fix) {
    use(s.lat, s.lon);
}

wbr_gps::get_once();               // one-shot, for a startup check
```

**Python** — standard library only, nothing to install.

```python
import wbr_gps_client as gc

snap = gc.get_once()               # never raises, on any path
if snap["service_ok"] and snap["has_fix"]:
    use(snap["lat"], snap["lon"])

gc.badge_status(snap)              # 'Locked' | 'Clock locked, no fix'
                                   # 'Not Locked' | 'Not Connected' | 'GPS Service Down'
```

**One rule: check `service_ok` before trusting anything else.** It means "I am
actually connected to the daemon right now". Without it a program will happily
report a position from a daemon that died ten minutes ago.

**And never add a fallback that opens the device.** That is the bug this
removes. `tests/check_no_device_access.sh` fails **the test suite** if anyone
does -- it is a ctest entry, not a build step, and it inspects three WBR-GPS
files only. It cannot see consumer code, which is who that sentence is
addressed to; the launcher's consumer guard is what covers them at runtime.

### If your project builds with `-ffast-math`

Scope it off the GPS library:

```cmake
target_compile_options(wbr_gps_core PRIVATE -fno-fast-math -fno-finite-math-only)
```

`-ffast-math` implies `-ffinite-math-only`, under which the compiler folds away
the `std::isfinite()` guards that keep `nan` off the wire — where Python's
`json.loads` rejects it outright. Reproduced under real flags. Scoping it this
way leaves your own targets' optimisation untouched.

## The five guarantees

| | |
|---|---|
| **G1** | Exactly one process owns the device (`TIOCEXCL`, kernel-enforced) |
| **G2** | No client can block another — each has its own bounded queue |
| **G3** | No client can block the daemon — it never blocks on a write |
| **G4** | Unavailability is reported explicitly, never guessed |
| **G5** | No client has any fallback that opens the device; checked by `ctest` for this repo's own files, and by the launcher's consumer guard for consumers |

## Wire protocol

One JSON object per line over a Unix socket at `/run/wbr-gps/gpsd.sock`.
Readable with any tool.

```
{"class":"HELLO","proto":1,"daemon":"wbr-gpsd/1.0"}
{"class":"FIX","seq":548,"device_present":true,"ext_ref_present":true,
 "serial_ok":true,"hid_ok":true,"gpsdo_locked":true,"has_fix":true,
 "fix_quality":1,"satellites":5,"hdop":1.39,"lat":13.0028535,"lon":77.6798595,
 "alt_m":914.90,"speed_kph":0.000,"time_utc":"090859.50","fix_age_ms":772,
 "fix_mono_ms":174778163,"position_source":"u-blox",
 "fix":{"lat":13.0028535,"lon":77.6798595,"alt_m":914.90,"speed_kph":0.000,
        "hdop":1.39,"satellites":5,"quality":1,"age_ms":772,"source":"u-blox"},
 "last_known":{"lat":13.0028535,"lon":77.6798595,"alt_m":914.90,
               "speed_kph":0.000,"age_ms":772,"source":"u-blox"}}
{"class":"NMEA","raw":"$GNRMC,...*6A","t_unix_ms":1788340141598,"dropped":0,
 "source":"u-blox"}
```

Requests are `{"op":"get"}` or `{"op":"watch","nmea":true}`. The `dropped`
counter is how a client learns it fell behind — the daemon tells it rather than
hiding it.

## Layout

| file | responsibility |
|------|----------------|
| `src/serial_source.cpp` | **The only file in the whole tree that opens the GPS device.** |
| `src/hid_source.cpp` | GPSDO lock state over HID |
| `src/nmea_parser.cpp` | GGA/RMC, XOR checksum — a torn sentence is rejected here |
| `src/state_store.cpp` | the current snapshot, four independent health flags |
| `src/server.cpp` | accept, per-client queues, backpressure |
| `src/json_io.cpp` | wire format, NaN/Inf guards |
| `src/main.cpp` | epoll loop, single-instance lock, signals |
| `src/client.cpp` | the client library — contains no device code by construction |

## Known issues

**`gpsdo_locked` is decoded without a vendor spec.** Byte 0 of the HID status
report reads `0x7f` when the front-panel LED is solid, and `0x6e`/`0x76` when
it is blinking — confirmed by a human watching the LED across several sessions
including a 20-hour continuous run. The decode compares the whole byte rather
than testing a bit: both fit the data, and only whole-byte equality fails
toward "not locked". If a unit ever reports a different locked value it will
read as unlocked — safe, but wrong. Prefer `has_fix`. The comment in
`src/hid_source.cpp` carries the full evidence and the two earlier decodes that
were wrong.

**The udev rule tightens device permissions.** It replaces a prior `MODE=0666`
with the default `0660 root:dialout`. Any account that needs GPS -- including
whatever user a demo or service runs as -- must be in the `dialout` group or it
cannot open the port at all. Check with `id -nG` before deploying to a machine
where programs run as someone other than the installing user.

**No CI.** The test suite is real, but nothing runs it automatically.

**No sandboxing.** There is no unit, so there is no
`CapabilityBoundingSet`, `SystemCallFilter` or `PrivateUsers` either, and this
paragraph used to quote a `systemd-analyze security` score and justify "running
as root" by pointing at the unit file's comments -- a file that no longer
exists, for a thing the daemon never does. It runs as the operator. Hardening
would have to come from the launcher side, and carefully, since the daemon
needs `ioctl(TIOCEXCL)` and raw HID reads.

## Reference

- Design spec: `docs/superpowers/specs/2026-09-01-gps-proxy-daemon-design.md`
- Every ruling, deferred item and reversal made during the build:
  `.superpowers/sdd/2026-09-01-wbr-gps-daemon/progress.md`
