#include "wbr_gps/json_io.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace wbr_gps {

namespace {

std::string escape(const std::string& s)
{
    std::string o;
    o.reserve(s.size() + 8);
    for (char c : s) {
        unsigned char uc = (unsigned char)c;
        if (c == '"' || c == '\\')  { o += '\\'; o += c; }
        else if (uc < 0x20 || uc >= 0x7F)  { /* drop control and high bytes */ }
        else                                { o += c; }
    }
    return o;
}

// Find the value position for "key": at the top level.
size_t find_value(const std::string& js, const char* key)
{
    const std::string pat = std::string("\"") + key + "\":";
    const size_t at = js.find(pat);
    if (at == std::string::npos) return std::string::npos;
    return at + pat.size();
}

} // namespace

// Format the position payload as a JSON object, or the literal null.
//
// THE NULL IS THE POINT. A consumer cannot reach .fix.lat without going
// through a nullable object, so the safe read is the easy read -- the only
// kind that survives consumers nobody reviewed. The flat "lat"/"lon" below
// are always present and always plausible, which makes trustworthiness
// opt-in metadata and the dangerous read the convenient one. They stay for
// compatibility; this is what new consumers should use.
// `with_quality` decides whether the object carries hdop, satellites and
// quality beside the coordinates.
//
// "fix" gets them: has_fix is only ever set by a GGA that supplied the
// coordinates AND the metadata in the same sentence, so they describe each
// other.
//
// "last_known" does NOT, and that is the correction. The coordinates there are
// retained from an earlier sentence while hdop, satellites and quality keep
// being overwritten by every GGA since -- including the no-fix ones that
// caused the retention. So a position lost a minute ago was reported beside
// "satellites":0, "hdop":99.99, "quality":0, read naturally as the quality OF
// THAT POSITION. It is the quality of the measurement that failed. Staleness
// clearing has_fix without any new sentence produces the opposite mismatch:
// coordinates from a minute ago beside a quality that was current when they
// were taken but is no longer asserted at all.
//
// Carrying them correctly would mean snapshotting them with lat/lon, which is
// a Snapshot change the C++ consumers compile against. Omitting them says
// less and nothing false: last_known is where we were and how long ago.
static int format_position(char* out, size_t cap, bool present, bool with_quality,
                           const Snapshot& s, int64_t age_ms,
                           double lat, double lon, double alt_m,
                           double speed_kph, double hdop)
{
    if (!present) return std::snprintf(out, cap, "null");
    if (!with_quality) {
        return std::snprintf(out, cap,
            "{\"lat\":%.7f,\"lon\":%.7f,\"alt_m\":%.2f,\"speed_kph\":%.3f,"
            "\"age_ms\":%lld,\"source\":\"%s\"}",
            lat, lon, alt_m, speed_kph,
            (long long)age_ms, escape(s.position_source).c_str());
    }
    return std::snprintf(out, cap,
        "{\"lat\":%.7f,\"lon\":%.7f,\"alt_m\":%.2f,\"speed_kph\":%.3f,"
        "\"hdop\":%.2f,\"satellites\":%d,\"quality\":%d,"
        "\"age_ms\":%lld,\"source\":\"%s\"}",
        lat, lon, alt_m, speed_kph, hdop, s.satellites, s.fix_quality,
        (long long)age_ms, escape(s.position_source).c_str());
}

std::string snapshot_to_json(const Snapshot& s, int64_t now_mono_ms)
{
    // -1, not 0, when we have never had a fix.
    //
    // The old comment said clients distinguish "never" via has_fix or
    // fix_mono_ms -- but fix_mono_ms was never on the wire, so that
    // discriminator did not exist for any socket client, and an age of 0 is
    // also what a fix that arrived this millisecond reports. Both are now
    // fixed: the sentinel is unambiguous and fix_mono_ms is emitted.
    const bool    ever_fixed = s.fix_mono_ms != 0;
    const int64_t age = ever_fixed ? (now_mono_ms - s.fix_mono_ms) : -1;

    // Guard doubles against NaN/Inf which produce invalid JSON.
    const double hdop = std::isfinite(s.hdop) ? s.hdop : 0.0;
    const double lat = std::isfinite(s.lat) ? s.lat : 0.0;
    const double lon = std::isfinite(s.lon) ? s.lon : 0.0;
    const double alt_m = std::isfinite(s.alt_m) ? s.alt_m : 0.0;
    const double speed_kph = std::isfinite(s.speed_kph) ? s.speed_kph : 0.0;

    // "fix" is non-null only while the position is TRUSTWORTHY. "last_known"
    // is non-null whenever we have ever measured one, fix or no fix, carrying
    // its real age -- the retention contract, in a field you have to ask for
    // by name rather than one you trip over.
    char fix_obj[384], last_obj[384];
    const int fn = format_position(fix_obj, sizeof fix_obj, s.has_fix, true,
                                   s, age, lat, lon, alt_m, speed_kph, hdop);
    const int ln = format_position(last_obj, sizeof last_obj, ever_fixed, false,
                                   s, age, lat, lon, alt_m, speed_kph, hdop);
    if (fn < 0 || fn >= (int)sizeof fix_obj || ln < 0 || ln >= (int)sizeof last_obj) {
        return "{\"class\":\"ERROR\",\"msg\":\"encode failed\"}";
    }

    // 2048: the nested objects roughly doubled the line. snprintf is checked
    // below either way, so an undersized buffer fails safe -- but it fails by
    // replacing every snapshot with an error, so the headroom is deliberate.
    //
    // ORDERING IS LOAD-BEARING: the flat fields come FIRST. json_get_* finds
    // a key by plain substring search, so the first "lat": in the line wins.
    // Move the nested objects above the flat fields and every client silently
    // starts reading the nested copy. They stay last.
    char buf[2048];
    const int n = snprintf(buf, sizeof buf,
        "{\"class\":\"FIX\",\"seq\":%llu,"
        "\"device_present\":%s,\"ext_ref_present\":%s,"
        "\"serial_ok\":%s,\"hid_ok\":%s,"
        "\"gpsdo_locked\":%s,"
        "\"has_fix\":%s,\"fix_quality\":%d,\"satellites\":%d,\"hdop\":%.2f,"
        "\"lat\":%.7f,\"lon\":%.7f,\"alt_m\":%.2f,\"speed_kph\":%.3f,"
        "\"time_utc\":\"%s\",\"fix_age_ms\":%lld,\"fix_mono_ms\":%lld,"
        "\"position_source\":\"%s\","
        "\"fix\":%s,\"last_known\":%s}",
        (unsigned long long)s.seq,
        s.device_present ? "true" : "false",
        // Same value, clearer name. device_present says nothing about WHICH
        // device, and it is specifically "a Leo Bodnar is on USB" -- the
        // signal a consumer uses to point an SDR at an external 10 MHz
        // reference. A new reader seeing "device_present" in a struct full of
        // GPS fields reads it as "a GPS is attached", which on a
        // SparkFun-only rig would claim a reference that is not there. The
        // old name stays on the wire and in the C++ Snapshot because WBR-GSM
        // reads it and is not ours to change.
        s.device_present ? "true" : "false",
        s.serial_ok      ? "true" : "false",
        s.hid_ok         ? "true" : "false",
        s.gpsdo_locked   ? "true" : "false",
        s.has_fix        ? "true" : "false",
        s.fix_quality, s.satellites, hdop,
        lat, lon, alt_m, speed_kph,
        escape(s.time_utc).c_str(),
        (long long)age,
        (long long)s.fix_mono_ms,
        escape(s.position_source).c_str(),
        fix_obj, last_obj);
    if (n < 0 || n >= (int)sizeof buf) return "{\"class\":\"ERROR\",\"msg\":\"encode failed\"}";
    return std::string(buf, (size_t)n);
}

std::string nmea_to_json(const std::string& raw, int64_t t_unix_ms, uint64_t dropped,
                         const std::string& source)
{
    return "{\"class\":\"NMEA\",\"raw\":\"" + escape(raw) +
           "\",\"t_unix_ms\":" + std::to_string(t_unix_ms) +
           ",\"dropped\":" + std::to_string(dropped) +
           ",\"source\":\"" + escape(source) + "\"}";
}

bool json_get_string(const std::string& js, const char* key, std::string& out)
{
    size_t p = find_value(js, key);
    if (p == std::string::npos) return false;
    while (p < js.size() && (js[p] == ' ')) ++p;
    if (p >= js.size() || js[p] != '"') return false;
    ++p;
    std::string v;
    while (p < js.size() && js[p] != '"') {
        if (js[p] == '\\' && p + 1 < js.size()) ++p;
        v += js[p++];
    }
    if (p >= js.size()) return false;   // unterminated string
    out = v;
    return true;
}

bool json_get_bool(const std::string& js, const char* key, bool& out)
{
    size_t p = find_value(js, key);
    if (p == std::string::npos) return false;
    while (p < js.size() && js[p] == ' ') ++p;
    if (js.compare(p, 4, "true") == 0)  { out = true;  return true; }
    if (js.compare(p, 5, "false") == 0) { out = false; return true; }
    return false;
}

bool json_get_double(const std::string& js, const char* key, double& out)
{
    const size_t p = find_value(js, key);
    if (p == std::string::npos) return false;
    char* end = nullptr;
    const double v = std::strtod(js.c_str() + p, &end);
    if (end == js.c_str() + p) return false;
    out = v;
    return true;
}

bool json_get_int64(const std::string& js, const char* key, int64_t& out)
{
    const size_t p = find_value(js, key);
    if (p == std::string::npos) return false;
    char* end = nullptr;
    const long long v = std::strtoll(js.c_str() + p, &end, 10);
    if (end == js.c_str() + p) return false;
    out = (int64_t)v;
    return true;
}

bool snapshot_from_json(const std::string& line, Snapshot& out)
{
    std::string cls;
    if (!json_get_string(line, "class", cls) || cls != "FIX") return false;

    Snapshot s;
    int64_t i = 0;
    double  d = 0.0;

    if (json_get_int64(line, "seq", i)) s.seq = (uint64_t)i;
    json_get_bool(line, "device_present", s.device_present);
    json_get_bool(line, "serial_ok",      s.serial_ok);
    json_get_bool(line, "hid_ok",         s.hid_ok);
    json_get_bool(line, "gpsdo_locked",   s.gpsdo_locked);
    json_get_bool(line, "has_fix",        s.has_fix);
    if (json_get_int64(line, "fix_quality", i)) s.fix_quality = (int)i;
    if (json_get_int64(line, "satellites",  i)) s.satellites  = (int)i;
    if (json_get_double(line, "hdop",      d)) s.hdop      = d;
    if (json_get_double(line, "lat",       d)) s.lat       = d;
    if (json_get_double(line, "lon",       d)) s.lon       = d;
    if (json_get_double(line, "alt_m",     d)) s.alt_m     = d;
    if (json_get_double(line, "speed_kph", d)) s.speed_kph = d;
    json_get_string(line, "time_utc", s.time_utc);
    // Absent from a peer older than the two-receiver change. Left empty, which
    // Snapshot::position_source documents as "do not trust as a survey fix" --
    // the safe reading, not a guess that it was the survey receiver.
    json_get_string(line, "position_source", s.position_source);
    if (json_get_int64(line, "fix_age_ms", i)) s.fix_age_ms = i;
    if (json_get_int64(line, "fix_mono_ms", i)) s.fix_mono_ms = i;

    out = s;
    return true;
}

} // namespace wbr_gps
