#include "wbr_gps/state_store.hpp"

namespace wbr_gps {

namespace {

// THE ONE LIST.
//
// The two no-change guards and the two copies used to be hand-enumerated
// field lists -- four lists for one concept -- and they had already failed
// twice. Once as the adopt-every-tick bug below. Once with hdop, alt_m and
// speed_kph missing from invalidate_position's guard, so a clear returned
// early still carrying the fields the guard had forgotten. Review caught
// both; the test suite caught neither, because nothing called either function
// twice or checked a field the guard omitted.
//
// Everything belonging to the position payload now appears here exactly once,
// and both the comparison and the copy are generated from it, so the two can
// no longer DRIFT APART -- which is what kept happening.
//
// It does not enforce completeness, and an earlier wording claimed it did:
// "a new Snapshot field cannot reach one and miss the other". A field added to
// Snapshot and not to this list is missed by BOTH -- never adopted, and a
// change in it never bumps seq. One list to forget instead of four is the
// improvement; it is not a guarantee. test_state_store.cpp walks every member
// of this list and names the one that failed, so the list is checked against
// itself. Nothing checks it against Snapshot.
//
// position_source is deliberately NOT in this list. It is the label, not the
// payload, and both callers handle it beside the copy -- "the same
// coordinates from a different receiver" is a change, not a no-op.
//
// Snapshot stays FLAT rather than nesting these in a sub-struct, which would
// be the tidier shape: WBR-GSM compiles against this header and reads s.lat,
// s.has_fix, s.fix_quality and the rest directly, and that repo is not ours
// to change.
// A TRIPWIRE, because nothing else couples this list to Snapshot.
//
// The list below is the single source of truth for "which fields are position
// payload", used by both position_equal and copy_position. That was the point
// of replacing four hand-written field lists with it -- but adding a member to
// Snapshot and forgetting to add it here is still silent: the compare ignores
// it and the copy drops it. test_state_store walks the list against itself, so
// it cannot notice either. Review confirmed the omission is real: fix_age_ms
// looks like position payload and is not in the list (harmless today only
// because the daemon never writes it -- json_io recomputes age locally -- but
// snapshot_from_json does populate it).
//
// So fail the build when Snapshot changes size, and make whoever changed it
// come and look at this list. A deliberate change is one line to update.
static_assert(sizeof(Snapshot) == 144,
              "Snapshot changed size: check whether the new member belongs in "
              "each_position_member() below, then update this number. "
              "position_equal and copy_position both walk that list, so a "
              "member missing from it is silently neither compared nor copied.");

template <class Fn>
void each_position_member(Fn&& fn)
{
    fn(&Snapshot::has_fix);
    fn(&Snapshot::fix_quality);
    fn(&Snapshot::satellites);
    fn(&Snapshot::hdop);
    fn(&Snapshot::lat);
    fn(&Snapshot::lon);
    fn(&Snapshot::alt_m);
    fn(&Snapshot::speed_kph);
    fn(&Snapshot::time_utc);
    fn(&Snapshot::fix_mono_ms);
}

// The double comparisons are exact ON PURPOSE, not sloppily: both sides
// originate from the same parsed NMEA text with no arithmetic on the path, so
// "unchanged" means bit-identical, and an epsilon compare here would suppress
// real slow movement.
//
// That rests on an invariant worth stating plainly, because nothing enforces
// it: the moment anyone puts smoothing, unit conversion or dead reckoning
// between the parser and this function, exact compare silently becomes
// "always different" and seq becomes a clock again.
bool position_equal(const Snapshot& a, const Snapshot& b)
{
    bool same = true;
    each_position_member([&](auto member) {
        if (!(a.*member == b.*member)) same = false;
    });
    return same;
}

void copy_position(const Snapshot& from, Snapshot& to)
{
    each_position_member([&](auto member) { to.*member = from.*member; });
}

} // namespace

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
    // Without this guard seq advanced on every periodic tick -- adopt is
    // called unconditionally, twice a second -- so `changed = seq != last_seq`
    // in main() was always true and every client got a FIX line at the tick
    // rate whether or not anything had moved. seq is a change counter and
    // clients use it as one; it must not become a clock.
    if (snap_.position_source == source && position_equal(snap_, from)) return;

    copy_position(from, snap_);
    snap_.position_source = source;
    bump();
}

void StateStore::invalidate_position(const std::string& source)
{
    // A clear is just adopting the payload's ZERO VALUE, which is the whole
    // point of writing it this way: this function no longer carries a field
    // list of its own, so the defect it shipped with -- a guard missing hdop,
    // alt_m and speed_kph, letting a clear return early still holding them --
    // is not expressible any more.
    //
    // Same no-op guard, same reason: this is called every tick while nothing
    // is attached, and an already-cleared snapshot must not keep bumping seq.
    //
    // Zeroed, not retained. A "last known position" is only meaningful while
    // attributed to the receiver that measured it; once the label changes it
    // is worse than nothing.
    static const Snapshot cleared{};
    if (snap_.position_source == source && position_equal(snap_, cleared)) return;

    copy_position(cleared, snap_);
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

    // AND DROP THE QUALITY THE SILENCE DID NOT EARN.
    //
    // This cleared has_fix and nothing else, so fix_quality, satellites and
    // hdop went on asserting a live fix beside has_fix:false. nmea_apply's
    // no-fix branch was taught this rule for exactly one reason -- a consumer
    // applying the conventional NMEA test (fix_quality > 0) reads it as a live
    // fix, and WBR-GSM's adapter does precisely that -- and the staleness path
    // never learned it.
    //
    // It is worse here than in the sentence case, because nothing heals it.
    // Recovering needs another GGA, and the whole premise is that none is
    // arriving. Review measured a published snapshot an hour after a receiver
    // fell silent: has_fix:false with fix_quality:1, satellites:12, hdop:0.90
    // -- i.e. "GPS: FIX" on the monitor over an hour-old position, for a
    // receiver whose USB had stalled or whose antenna had been unscrewed.
    //
    // lat/lon/fix_mono_ms deliberately survive: that is the retention
    // contract, and age_ms is what tells a consumer how old they are. What
    // cannot survive is metadata claiming the fix is current.
    snap_.fix_quality = 0;
    snap_.satellites  = 0;
    snap_.hdop        = 0.0;

    bump();
}

} // namespace wbr_gps
