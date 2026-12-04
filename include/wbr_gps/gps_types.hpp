#pragma once

#include <cstdint>
#include <string>

namespace wbr_gps {

inline constexpr int         kProtoVersion      = 1;
inline constexpr const char* kDefaultSocketPath = "/run/wbr-gps/gpsd.sock";
inline constexpr const char* kDefaultSerialPath = "/dev/gpsdo";
inline constexpr int         kDefaultBaud       = 115200;

// Milliseconds on CLOCK_MONOTONIC. Never wall time: the GPSDO can step the
// system clock, and a negative fix age is a classic bug in GPS daemons.
int64_t now_mono_ms();

// Resolves the socket path to use when the caller does not pass one
// explicitly. THIS ORDER IS THE PUBLISHED CONTRACT -- docs/INTEGRATION.md
// section 3 tells every consumer, in any language, to resolve it this way:
//
//   1. $WBR_GPS_SOCKET      -- a complete path; overrides everything
//   2. $WBR_GPS_SOCKET_DIR  -- a directory; the socket is gpsd.sock inside it
//   3. kDefaultSocketPath   -- /run/wbr-gps/gpsd.sock
//
// Do not hardcode (3). The env vars are how an unprivileged/prefix install
// with no /etc/tmpfiles.d entry (e.g. a $XDG_RUNTIME_DIR/wbr-gps directory,
// no root needed) moves the daemon AND every client to the same non-default
// location by setting one variable once, instead of a --socket flag that has
// to be repeated identically on every consumer. A client that hardcodes (3)
// reports "service down" on exactly those installs, with a healthy daemon
// two directories away -- which is what the wbr container root does, so
// hardcoding it is not a theoretical mistake. See CMakeLists.txt's
// WBR_GPS_SYSTEM_SERVICE option and Server::listen_on()'s
// ensure_parent_dir() (server.cpp), which creates that directory on first
// bind so this path needs no separate install step at all.
std::string default_socket_path();

// The same resolution as default_socket_path(), for the daemon's own pid
// lockfile (main.cpp's Options::lock_path default): the lock always lands
// beside the socket, so two daemons that resolved the same socket contend for
// the same lock. With $WBR_GPS_SOCKET naming a file, that is its directory.
std::string default_lock_path();

// One complete view of GPS state. Every health field is independent on
// purpose: "I could not read the device" must never be confusable with "the
// device is not locked". That conflation is the original bug.
// Values for Snapshot::position_source. Stable wire strings -- consumers
// compare against these, so they are not free to change.
inline constexpr const char* kPositionSourceUBlox     = "u-blox";
inline constexpr const char* kPositionSourceLeoBodnar = "lbe-1421";

struct Snapshot {
    uint64_t seq = 0;

    // --- health, four independent signals ---
    //
    // device_present is specifically about the LEO BODNAR, and must stay that
    // way: gsm_monitor reads it to decide whether a 10 MHz external reference
    // is wired into the SDR. Widening it to "some GPS receiver is attached"
    // would make a SparkFun-only setup claim a reference that is not there,
    // and the SDR would be configured to run off a clock it does not have.
    // Which receiver supplies POSITION is a separate question -- see
    // position_source below.
    //
    // The WIRE also carries this as "ext_ref_present", same value, under a
    // name that says what it means. This member keeps the old name because
    // WBR-GSM reads Snapshot::device_present directly and that repo is not
    // ours to change; new JSON consumers should prefer ext_ref_present.
    bool device_present = false;  // a Leo Bodnar is attached to USB at all
    // At least ONE receiver's port is held -- not necessarily the one
    // supplying position, and not a promise that it has a fix. With two
    // receivers attached this cannot distinguish "both healthy" from "the
    // survey receiver is gone and I am running on the bench GPSDO"; read
    // position_source for that. Widened from "the serial port" when the
    // daemon began holding both receivers at once.
    bool serial_ok      = false;
    bool hid_ok         = false;  // the daemon currently holds the hidraw device
    bool service_ok     = false;  // client-side only: a live daemon connection

    // --- GPSDO lock, distinct from NMEA fix ---
    bool gpsdo_locked = false;

    // --- NMEA fix ---
    bool        has_fix     = false;
    int         fix_quality = 0;     // GGA field 6: 0 none, 1 GPS, 2 DGPS
    int         satellites  = 0;
    double      hdop        = 0.0;
    double      lat         = 0.0;   // signed degrees, north positive
    double      lon         = 0.0;   // signed degrees, east positive
    double      alt_m       = 0.0;
    double      speed_kph   = 0.0;
    std::string time_utc;            // "HHMMSS.SS" as sent

    // CLOCK_MONOTONIC ms when lat/lon were last set. 0 means never.
    int64_t fix_mono_ms = 0;

    // Age of the fix in ms, computed when the snapshot is serialized.
    // Milliseconds since the fix was measured, or -1 if there has never been
    // one. NOT 0 for "never": 0 is also what a fix that landed this
    // millisecond reports, so the two were indistinguishable. Computed at
    // serialisation from fix_mono_ms, which is now also on the wire.
    int64_t fix_age_ms = 0;

    // Which receiver lat/lon came from: kPositionSourceUBlox (the SparkFun
    // survey board) or kPositionSourceLeoBodnar (the LBE-1421 GPSDO, used as
    // a fallback). Empty means unknown -- no receiver, or a peer too old to
    // send the field. Treat empty as "do not trust this as a survey fix".
    //
    // A consumer that logs position for a MOVING test should record this, or
    // at least refuse rows that are not kPositionSourceUBlox.
    //
    // THE REASON IS NOT THAT THE GPSDO CANNOT MOVE. This comment used to say
    // "the GPSDO does not move; its position is the building's", which is
    // true on a bench and false on the drive the field exists for: the
    // LBE-1421 is the SDR's 10 MHz reference, so during a survey it is in the
    // vehicle, a metre from the survey receiver, moving with it. A fallback
    // row is then a perfectly good position.
    //
    // The reason to record the source is that the two receivers are not the
    // same instrument. The survey board is chosen and sited for position; the
    // GPSDO's receiver is there to discipline an oscillator, may be on a
    // different antenna, and is not what the survey was calibrated against.
    // Knowing which one produced a row is what lets an analysis decide --
    // after the fact, when it matters -- whether to keep it.
    //
    // One hazard was checked and ruled out rather than assumed. Timing
    // receivers commonly run position-hold or self-survey: they average a
    // position for hours, then FREEZE it, because a known fixed position
    // improves holdover. Such a receiver reports a frozen position with
    // fix_quality > 0 and a continuously advancing timestamp -- confidently
    // wrong, fresh-looking, and invisible to has_fix, fix_age_ms and this
    // field alike. Measured on the attached LBE-1421 over 40 consecutive
    // samples: 40 distinct positions, drifting smoothly the way a stationary
    // receiver under weak geometry does, and only fix_quality 0 and 1 ever
    // seen. It is reporting live fixes, not a frozen survey. Worth
    // re-checking on a unit that has been stationary for a long time.
    std::string position_source;
};

} // namespace wbr_gps
