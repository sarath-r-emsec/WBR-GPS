#include "wbr_gps/state_store.hpp"

namespace wbr_gps {

ParseResult StateStore::apply_nmea(const std::string& line, int64_t now_mono_ms)
{
    const ParseResult r = nmea_apply(line, snap_, now_mono_ms);
    if (r == ParseResult::Rejected) {
        ++rejected_;
    } else if (r != ParseResult::Ignored) {
        bump();
    }
    return r;
}

// Each setter is a no-op when the value is unchanged, so clients are never
// woken by non-events.
void StateStore::set_serial_ok(bool v)
{
    if (snap_.serial_ok == v) return;
    snap_.serial_ok = v;
    bump();
}

void StateStore::set_hid_ok(bool v)
{
    if (snap_.hid_ok == v) return;
    snap_.hid_ok = v;
    bump();
}

void StateStore::set_device_present(bool v)
{
    if (snap_.device_present == v) return;
    snap_.device_present = v;
    bump();
}

void StateStore::set_position_source(const std::string& v)
{
    if (snap_.position_source == v) return;
    snap_.position_source = v;
    bump();
}

void StateStore::adopt_position(const Snapshot& from, const std::string& source)
{
    // No-op when nothing actually changed, like every other setter here.
    //
    // The double comparisons are exact on purpose, NOT sloppy: both sides
    // originate from the same parsed NMEA text, so "unchanged" means
    // bit-identical. An epsilon compare here would suppress real movement.
    // Without this guard seq advanced on every periodic tick -- adopt is now
    // called unconditionally, twice a second -- so `changed = seq != last_seq`
    // in main() was always true and every client got a FIX line at the tick
    // rate whether or not anything had moved. seq is a change counter, and
    // clients use it as one; it must not become a clock.
    if (snap_.position_source == source &&
        snap_.has_fix     == from.has_fix     &&
        snap_.fix_quality == from.fix_quality &&
        snap_.satellites  == from.satellites  &&
        snap_.hdop        == from.hdop        &&
        snap_.lat         == from.lat         &&
        snap_.lon         == from.lon         &&
        snap_.alt_m       == from.alt_m       &&
        snap_.speed_kph   == from.speed_kph   &&
        snap_.time_utc    == from.time_utc    &&
        snap_.fix_mono_ms == from.fix_mono_ms) {
        return;
    }
    snap_.has_fix     = from.has_fix;
    snap_.fix_quality = from.fix_quality;
    snap_.satellites  = from.satellites;
    snap_.hdop        = from.hdop;
    snap_.lat         = from.lat;
    snap_.lon         = from.lon;
    snap_.alt_m       = from.alt_m;
    snap_.speed_kph   = from.speed_kph;
    snap_.time_utc    = from.time_utc;
    snap_.fix_mono_ms = from.fix_mono_ms;
    snap_.position_source = source;
    bump();
}

void StateStore::invalidate_position(const std::string& source)
{
    // Same no-op guard, same reason: this is called every tick while nothing
    // is attached, and an already-cleared snapshot must not keep bumping seq.
    // Every field the clear path below touches must appear here, or a
    // snapshot that matches a partial guard returns early still carrying the
    // fields the guard forgot. Review caught hdop/alt_m/speed_kph missing.
    if (snap_.position_source == source && !snap_.has_fix &&
        snap_.fix_quality == 0 && snap_.satellites == 0 &&
        snap_.hdop == 0.0 && snap_.lat == 0.0 && snap_.lon == 0.0 &&
        snap_.alt_m == 0.0 && snap_.speed_kph == 0.0 &&
        snap_.time_utc.empty() && snap_.fix_mono_ms == 0) {
        return;
    }
    // Zeroed, not retained. A "last known position" is only meaningful while
    // attributed to the receiver that measured it; once the label changes it
    // is worse than nothing.
    snap_.has_fix     = false;
    snap_.fix_quality = 0;
    snap_.satellites  = 0;
    snap_.hdop        = 0.0;
    snap_.lat         = 0.0;
    snap_.lon         = 0.0;
    snap_.alt_m       = 0.0;
    snap_.speed_kph   = 0.0;
    snap_.time_utc.clear();
    snap_.fix_mono_ms = 0;
    snap_.position_source = source;
    bump();
}

void StateStore::set_gpsdo_locked(bool v)
{
    if (snap_.gpsdo_locked == v) return;
    snap_.gpsdo_locked = v;
    bump();
}

void StateStore::mark_fix_stale_if_older_than(int64_t now_mono_ms, int64_t max_age_ms)
{
    if (!snap_.has_fix) return;                 // already stale: idempotent
    if (now_mono_ms - snap_.fix_mono_ms <= max_age_ms) return;
    snap_.has_fix = false;
    bump();
}

} // namespace wbr_gps
