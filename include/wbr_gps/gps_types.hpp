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
    // survey board) or kPositionSourceLeoBodnar (the bench GPSDO, used as a
    // fallback). Empty means unknown -- no receiver, or a peer too old to send
    // the field. Treat empty as "do not trust this as a survey fix".
    //
    // A consumer that logs position for a MOVING test should record this, or
    // at least refuse rows that are not kPositionSourceUBlox. The GPSDO does
    // not move; its position is the building's.
    std::string position_source;
};

} // namespace wbr_gps
