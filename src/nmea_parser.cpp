#include "wbr_gps/nmea_parser.hpp"

#include <cctype>
#include <cmath>
#include <cstdlib>

namespace wbr_gps {

namespace {
// The longest legal NMEA sentence is 82 bytes. Anything materially longer is
// a torn or concatenated read, not a sentence.
constexpr size_t kMaxLine = 128;
} // namespace

bool nmea_checksum_ok(const std::string& line)
{
    if (line.size() < 7 || line.size() > kMaxLine) return false;
    if (line[0] != '$') return false;

    const size_t star = line.find('*');
    if (star == std::string::npos || star + 3 > line.size()) return false;

    unsigned cs = 0;
    for (size_t i = 1; i < star; ++i) {
        const unsigned char c = (unsigned char)line[i];
        // A NUL or any control/high byte inside a sentence means a torn read.
        if (c < 0x20 || c > 0x7E) return false;
        cs ^= c;
    }

    const std::string hex = line.substr(star + 1, 2);
    for (char c : hex) {
        if (!std::isxdigit((unsigned char)c)) return false;
    }
    return cs == (unsigned)std::strtoul(hex.c_str(), nullptr, 16);
}

// An NMEA coordinate field is UNSIGNED DDDMM.mmmm text; the hemisphere letter
// carries the sign. strtod is far more permissive than that: it accepts a
// leading '-' or '+', hex floats ("0x1p4") and exponents ("1e3"). The minus is
// the dangerous one. For a negative raw value floor(raw/100) rounds AWAY from
// zero, so "-3000.0" gives deg=-30, min=0, v=-30 -- and because v is already
// negative the hemisphere letter never gets to set the sign. A field of
// "-3000.0" with hemisphere 'N' published 30 degrees SOUTH for a northern fix.
// Validate the shape before trusting strtod with it.
static bool nmea_unsigned_decimal(const std::string& s)
{
    bool seen_dot = false, seen_digit = false;
    for (const char c : s) {
        if (c == '.') {
            if (seen_dot) return false;
            seen_dot = true;
        } else if (c >= '0' && c <= '9') {
            seen_digit = true;
        } else {
            return false;
        }
    }
    return seen_digit;
}

// atoi is undefined behaviour on overflow and silently accepts a leading sign
// and trailing junk. These fields are small unsigned counts; parse them as
// such and treat anything else as absent.
static bool nmea_small_uint(const std::string& s, int& out)
{
    if (s.empty() || s.size() > 4) return false;
    int v = 0;
    for (const char c : s) {
        if (c < '0' || c > '9') return false;
        v = v * 10 + (c - '0');
    }
    out = v;
    return true;
}

// isfinite IS NOT IN RANGE, and that gap was a denial of service.
//
// hdop, alt_m and speed_kph were taken straight from strtod with only an
// isfinite guard, so 1e300 sailed through. json_io renders them with %.2f,
// which is 304 characters for that value -- past the nested position object's
// buffer. snapshot_to_json then returns {"class":"ERROR"} INSTEAD OF EVERY
// SNAPSHOT, and it does not heal: alt_m is written only on a fix, so a
// receiver that loses sky never overwrites the poison. One sentence with a
// valid checksum silenced the daemon indefinitely, and the checksum is an
// 8-bit XOR, so roughly 1 corruption in 256 arrives looking valid.
//
// Out of range is treated as NOT REPORTED, which is what the isfinite case
// already did, rather than rejecting the whole sentence: a wild altitude says
// nothing about whether the coordinates are good, and those are validated
// separately and strictly.
// on_invalid IS A PARAMETER BECAUSE THE SAFE ANSWER DIFFERS PER FIELD.
//
// This used to return 0.0 for everything, and for hdop that was the bug the
// comment below set out to prevent rather than a fix for it. position_select
// reads `hdop <= 0.0` as "the receiver reported no HDOP" and skips the
// usability threshold entirely, so collapsing -1, 1234.5 and 1e300 to 0.0
// handed every one of them a free pass. Review measured the result: a GGA with
// one satellite and HDOP 1234.5 beat an 11-satellite fix with HDOP 0.8, won the
// handover, and was published as `hdop: 0.00` -- which reads as perfect
// geometry. The behaviour was also non-monotonic: 999.0 was correctly rejected
// while 1234.5 was accepted, so the worse the reported geometry the likelier it
// was to win.
//
// Garbage must therefore read as TERRIBLE, never as UNREPORTED. Callers pass
// kMaxHdop for hdop. An empty or zero field still means "not reported", which
// is a genuinely different fact and stays 0.0: HDOP 0 is physically impossible,
// so there is nothing to confuse it with.
//
// alt_m and speed_kph keep 0.0 because they have no gate to bypass -- but note
// what that costs, since the old comment here claimed out-of-range "is treated
// as NOT REPORTED" and for these two fields 0 is a perfectly valid value. A
// corrupt altitude publishes 0.00 m (sea level) and a corrupt speed 0.000 kph
// (stopped), both beside has_fix:true, with nothing marking them absent.
// Fixing that properly needs a per-field "reported" flag in Snapshot, which is
// a wire change; it is recorded here rather than claimed to be handled.
static double nmea_bounded(double v, double lo, double hi, double on_invalid)
{
    if (!std::isfinite(v)) return on_invalid;
    if (v < lo || v > hi)  return on_invalid;
    return v;
}

// Ceilings chosen to be generous but finite. Altitude: GNSS receivers stop
// well below 100 km (the COCOM limit is 18 km; balloons reach 40). Speed:
// 10000 kph is far above the 1000-knot COCOM limit. HDOP: NMEA convention
// caps the field at 99.99, and a NEGATIVE hdop is not merely odd -- it is
// read as "receiver reported none" by position_select, which would bypass the
// usability threshold entirely. The floor of 0 here does NOT prevent that on
// its own, and an earlier version of this comment implied it did: a negative
// value is out of range, and out-of-range used to become 0.0, which IS
// "reported none". What prevents it is nmea_bounded's on_invalid argument,
// kMaxHdop at the call site below.
// Satellites: GGA reserves two digits and real constellations top out near 60
// visible across all systems. nmea_small_uint only bounds the DIGIT COUNT (4),
// so before this a sentence claiming 9999 satellites was published verbatim
// beside has_fix:true -- the one numeric field left outside the bounding
// discipline the rest of this file applies. Out of range reads as 0, i.e. "not
// reported", which is safe here because nothing gates on satellite count.

bool nmea_quality_is_a_fix(int quality)
{
    return quality >= 1 && quality <= 5;
}

bool nmea_coord(const std::string& field, char hemi, CoordAxis axis, double& out)
{
    // DDMM.MMMM needs at least 4 characters. Reject short fields instead of
    // letting strtod return 0 and pass as a valid fix on the equator.
    if (field.size() < 4) return false;
    if (!nmea_unsigned_decimal(field)) return false;

    // The hemisphere letter must match the axis. Checking only that it is one
    // of NSEW accepted a sentence whose latitude and longitude fields had been
    // transposed, silently, with both values in range.
    const bool is_lat = axis == CoordAxis::Latitude;
    if (is_lat) {
        if (hemi != 'N' && hemi != 'S') return false;
    } else {
        if (hemi != 'E' && hemi != 'W') return false;
    }

    char* end = nullptr;
    const double raw = std::strtod(field.c_str(), &end);
    if (end == field.c_str()) return false;
    if (!std::isfinite(raw)) return false;

    const double deg = std::floor(raw / 100.0);
    const double min = raw - deg * 100.0;
    if (min >= 60.0) return false;

    double v = deg + min / 60.0;
    if (hemi == 'S' || hemi == 'W') v = -v;
    // Latitude is bounded at 90, longitude at 180. One shared 180 check let
    // "9959.9999,N" publish as latitude 99.99 with has_fix true. The NMEA
    // checksum is an 8-bit XOR, so roughly 1 corruption in 256 reaches here
    // with a valid checksum.
    if (std::fabs(v) > (is_lat ? 90.0 : 180.0)) return false;

    out = v;
    return true;
}

std::vector<std::string> nmea_split(const std::string& line)
{
    std::vector<std::string> out;
    std::string cur;
    const size_t star = line.find('*');
    const size_t end  = (star == std::string::npos) ? line.size() : star;
    for (size_t i = 0; i < end; ++i) {
        if (line[i] == ',') {
            out.push_back(cur);
            cur.clear();
        } else {
            cur += line[i];
        }
    }
    out.push_back(cur);
    return out;
}

ParseResult nmea_apply(const std::string& line, Snapshot& snap, int64_t now_mono_ms)
{
    if (!nmea_checksum_ok(line)) return ParseResult::Rejected;

    // line[0]=='$', [1..2]=talker ("GP"/"GN"), [3..5]=sentence type.
    const std::string tag = line.substr(3, 3);
    const std::vector<std::string> f = nmea_split(line);

    if (tag == "GGA") {
        // 1=time 2=lat 3=N/S 4=lon 5=E/W 6=quality 7=sats 8=hdop 9=alt
        if (f.size() < 10) return ParseResult::Rejected;

        int quality = 0, sats = 0;
        if (!nmea_small_uint(f[6], quality)) quality = 0;
        if (!nmea_small_uint(f[7], sats))    sats    = 0;
        if (sats < 0 || sats > kMaxSatellites) sats = 0;
        snap.fix_quality = quality;
        snap.satellites  = sats;
        // on_invalid = kMaxHdop: unusable, never "unreported". See nmea_bounded.
        snap.hdop = nmea_bounded(std::strtod(f[8].c_str(), nullptr), 0.0, kMaxHdop,
                                 kMaxHdop);

        double lat = 0.0, lon = 0.0;
        // has_fix means "we hold a trustworthy position": set true only when
        // fix_quality claims a fix AND both coordinates decode successfully.
        // A quality field claiming a fix while coordinates are garbage is
        // contradictory data; trusting the claim over the data is the bug.
        // Exactly 0,0 is Null Island, in the Gulf of Guinea. Several receiver
        // firmwares emit "0000.0000,N,00000.0000,E" with quality 1 during a
        // cold start or after a reset, and every field of it is well formed,
        // so nmea_coord cannot object. A survey row there is wrong by about
        // half the planet. nmea_coord already rejects short fields for the
        // sibling reason -- "a valid fix on the equator" -- but a properly
        // zero-padded zero passes every check it makes.
        if (nmea_quality_is_a_fix(snap.fix_quality) && !f[3].empty() && !f[5].empty() &&
            nmea_coord(f[2], f[3][0], CoordAxis::Latitude,  lat) &&
            nmea_coord(f[4], f[5][0], CoordAxis::Longitude, lon) &&
            !(lat == 0.0 && lon == 0.0)) {
            snap.has_fix     = true;
            snap.lat         = lat;
            snap.lon         = lon;
            // TIME TRAVELS WITH THE POSITION, and it used to be assigned
            // before any of this was validated. So a no-fix GGA advanced
            // time_utc while lat/lon stayed retained, and a consumer logging
            // (time_utc, lat, lon) -- the obvious survey row -- recorded the
            // vehicle at its old position minutes later. This is the same
            // freshness mismatch that was removed from the nested last_known
            // object, which reports age_ms instead; the flat field had kept
            // it. The time of a measurement that FAILED is not the time of the
            // position still being published.
            snap.time_utc    = f[1];
            snap.alt_m       = nmea_bounded(std::strtod(f[9].c_str(), nullptr),
                                            -kMaxAltM, kMaxAltM, 0.0);
            snap.fix_mono_ms = now_mono_ms;
        } else {
            snap.has_fix = false;
            // AND DROP THE QUALITY THE SENTENCE DID NOT EARN.
            //
            // fix_quality and satellites are read before the coordinates are
            // validated, so a GGA claiming quality 1 with 12 satellites and
            // unparseable coordinates used to publish exactly that beside
            // has_fix:false -- an internally contradictory snapshot, and one
            // a consumer applying the conventional NMEA test (fix_quality > 0)
            // reads as a live fix. WBR-GSM's adapter does precisely that, so
            // such a sentence put "GPS: FIX" on its display over a retained
            // position.
            //
            // The raw NMEA stream still carries the sentence verbatim for
            // anyone who wants what the receiver actually said.
            snap.fix_quality = 0;
            snap.satellites  = 0;
        }
        // With no fix we keep the last known position but do NOT advance
        // fix_mono_ms, so age reporting correctly shows the data as stale.
        return ParseResult::UpdatedFix;
    }

    if (tag == "RMC") {
        // 1=time 2=status 3=lat 4=N/S 5=lon 6=E/W 7=speed(knots) 8=track 9=date
        if (f.size() < 8) return ParseResult::Rejected;
        if (f[2] == "A") {
            const double speed_knots = std::strtod(f[7].c_str(), nullptr);
            const double speed = speed_knots * 1.852;
            snap.speed_kph = nmea_bounded(speed, 0.0, kMaxSpeedKph, 0.0);
        } else {
            snap.speed_kph = 0.0;
        }
        return ParseResult::UpdatedSpeed;
    }

    return ParseResult::Ignored;
}

} // namespace wbr_gps
