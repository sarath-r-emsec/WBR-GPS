#include "wbr_gps/state_store.hpp"
#include "test_util.h"

#include <cstdio>
#include <string>

static const char* kGGA =
    "$GNGGA,045519.50,1300.16956,N,07740.79521,E,1,04,1.33,921.8,M,-86.3,M,,*6F";
static const char* kTorn =
    ",,3,,5$G32,,,9151,,2,96*G3,,1,,,8,,6379$M055A3.5N7.500,*";

static void test_seq_advances_only_on_change()
{
    wbr_gps::StateStore st;
    ASSERT_EQ(st.seq(), (uint64_t)0);

    st.apply_nmea(kGGA, 1000);
    const uint64_t after_fix = st.seq();
    ASSERT_TRUE(after_fix > 0);

    // A rejected line must not advance seq and must be counted.
    st.apply_nmea(kTorn, 1100);
    ASSERT_EQ(st.seq(), after_fix);
    ASSERT_EQ(st.rejected_count(), (uint64_t)1);

    // An ignored sentence must not advance seq either.
    st.apply_nmea("$GNGSA,A,3,32,31,25,18,,,,,,,,,2.39,1.33,1.99*19", 1200);
    ASSERT_EQ(st.seq(), after_fix);
}

static void test_health_flags_independent()
{
    wbr_gps::StateStore st;
    st.apply_nmea(kGGA, 1000);
    ASSERT_TRUE(st.current().has_fix);

    // Losing the serial port must NOT clear has_fix or the position. The two
    // are different facts; conflating them is the original bug.
    st.set_serial_ok(false);
    ASSERT_FALSE(st.current().serial_ok);
    ASSERT_TRUE(st.current().has_fix);
    ASSERT_NEAR(st.current().lat, 13.0028260, 1e-6);

    // Losing hidraw must not affect the NMEA side at all.
    st.set_hid_ok(false);
    st.set_gpsdo_locked(false);
    ASSERT_FALSE(st.current().hid_ok);
    ASSERT_TRUE(st.current().has_fix);

    // Device presence is independent of both.
    st.set_device_present(true);
    ASSERT_TRUE(st.current().device_present);
    ASSERT_FALSE(st.current().serial_ok);
}

static void test_health_change_advances_seq()
{
    wbr_gps::StateStore st;
    const uint64_t s0 = st.seq();

    // Test set_serial_ok: change advances seq, repeat is no-op
    st.set_serial_ok(true);
    ASSERT_TRUE(st.seq() > s0);
    const uint64_t s1 = st.seq();
    st.set_serial_ok(true);
    ASSERT_EQ(st.seq(), s1);

    // Test set_hid_ok: change advances seq, repeat is no-op
    st.set_hid_ok(true);
    ASSERT_TRUE(st.seq() > s1);
    const uint64_t s2 = st.seq();
    st.set_hid_ok(true);
    ASSERT_EQ(st.seq(), s2);

    // Test set_device_present: change advances seq, repeat is no-op
    st.set_device_present(true);
    ASSERT_TRUE(st.seq() > s2);
    const uint64_t s3 = st.seq();
    st.set_device_present(true);
    ASSERT_EQ(st.seq(), s3);

    // Test set_gpsdo_locked: change advances seq, repeat is no-op
    st.set_gpsdo_locked(true);
    ASSERT_TRUE(st.seq() > s3);
    const uint64_t s4 = st.seq();
    st.set_gpsdo_locked(true);
    ASSERT_EQ(st.seq(), s4);
}

static void test_staleness()
{
    wbr_gps::StateStore st;
    st.apply_nmea(kGGA, 1000);
    ASSERT_TRUE(st.current().has_fix);

    // Not yet stale at 5 s with a 10 s limit.
    st.mark_fix_stale_if_older_than(6000, 10000);
    ASSERT_TRUE(st.current().has_fix);

    // Stale at 12 s. has_fix drops, but the last position is retained so a
    // consumer can still report "last known".
    st.mark_fix_stale_if_older_than(13000, 10000);
    ASSERT_FALSE(st.current().has_fix);
    ASSERT_NEAR(st.current().lat, 13.0028260, 1e-6);

    // AND THE METADATA MUST NOT GO ON CLAIMING A LIVE FIX.
    //
    // This cleared has_fix and nothing else, so fix_quality, satellites and
    // hdop kept asserting a current fix beside has_fix:false -- and nothing
    // ever healed it, because healing needs another GGA and the premise is
    // that none is arriving. Review read a published snapshot an hour after a
    // receiver fell silent: has_fix:false with fix_quality:1, satellites:12,
    // hdop:0.90. WBR-GSM's adapter tests fix_quality > 0, so that is
    // "GPS: FIX" on its display over an hour-old position.
    ASSERT_EQ(st.current().fix_quality, 0);
    ASSERT_EQ(st.current().satellites, 0);
    ASSERT_NEAR(st.current().hdop, 0.0, 1e-9);

    // The retained position itself is untouched: that is the contract, and
    // age_ms is what tells a consumer how old it is.
    ASSERT_TRUE(st.current().fix_mono_ms != 0);

    // Idempotent: repeating must not advance seq again.
    const uint64_t s = st.seq();
    st.mark_fix_stale_if_older_than(14000, 10000);
    ASSERT_EQ(st.seq(), s);
}

static void test_bad_coords_rejected_at_parser()
{
    // Regression for T4-A: GGA claiming fix_quality=1 but with undecodable
    // coordinates (e.g., minutes >= 60) must not set has_fix. Layer 1 fix:
    // nmea_parser ensures has_fix = true only when both coords decode.
    wbr_gps::StateStore st;

    // Build a checksum-valid GGA with fix_quality=1 but bad latitude (60+ minutes)
    unsigned cs = 0;
    const std::string body = "$GNGGA,045519.50,1360.00000,N,07740.79521,E,1,04,1.33,921.8,M,-86.3,M,,";
    for (size_t i = 1; i < body.size(); ++i) cs ^= (unsigned char)body[i];
    char buf[8];
    snprintf(buf, sizeof buf, "*%02X", cs);
    const std::string bad_gga = body + buf;

    st.apply_nmea(bad_gga, 1000);
    // has_fix must be false: we do not hold a trustworthy position.
    ASSERT_FALSE(st.current().has_fix);
    // And the quality claim is dropped with it -- see the matching note in
    // test_nmea_parser.cpp. A snapshot saying "quality 1, no fix" is read as
    // a live fix by any consumer using fix_quality > 0.
    ASSERT_EQ(st.current().fix_quality, 0);
}

// --- position and its label move together ----------------------------------
// Regression tests for a shipped defect: position_source was relabelled on a
// source change while lat/lon were retained from the PREVIOUS receiver, so a
// snapshot read "has_fix=true, lat=<bench>, position_source=u-blox" -- a row
// that passes the very filter position_source exists to provide.

// A fully-populated payload, so a clear has something to fail to clear.
static wbr_gps::Snapshot populated_position()
{
    wbr_gps::Snapshot s;
    s.has_fix     = true;
    s.fix_quality = 1;
    s.satellites  = 7;
    s.hdop        = 1.33;
    s.lat         = 13.0028333;
    s.lon         = 77.6798333;
    s.alt_m       = 921.8;
    s.speed_kph   = 4.5;
    s.time_utc    = "045519.50";
    s.fix_mono_ms = 1000;
    return s;
}

static void test_invalidate_position_clears_the_fix_with_the_label()
{
    // THIS TEST USED TO PROVE NOTHING. It fed a sentence ending "*XX", which
    // is not a valid hex checksum, so the parser rejected the line outright
    // and the store was still at its zero-initialised default when
    // invalidate_position() was called. Every assertion below then passed
    // against a store nothing had ever written to -- including against an
    // invalidate_position() that cleared no fields at all and only changed
    // the label. Its own comment ("Whatever the parser made of that") conceded
    // it never established the precondition.
    //
    // So: use the valid sentence this file already has, ASSERT the precondition
    // first, and check every field the clear path touches -- not the four it
    // used to. The guard in state_store.cpp shipped with hdop, alt_m and
    // speed_kph missing and review caught it, not this suite; those three are
    // now asserted by name.
    wbr_gps::StateStore st;
    st.apply_nmea(kGGA, 1000);

    const wbr_gps::Snapshot& before = st.current();
    ASSERT_TRUE(before.has_fix);              // precondition, not decoration
    ASSERT_TRUE(before.lat != 0.0);
    ASSERT_TRUE(before.lon != 0.0);
    ASSERT_TRUE(before.hdop != 0.0);
    ASSERT_TRUE(before.alt_m != 0.0);
    ASSERT_TRUE(before.satellites != 0);
    ASSERT_TRUE(before.fix_quality != 0);
    ASSERT_TRUE(!before.time_utc.empty());

    // Now relabel to a source that has told us nothing. The position must not
    // survive the relabel.
    st.invalidate_position(wbr_gps::kPositionSourceUBlox);

    const wbr_gps::Snapshot& a = st.current();
    ASSERT_TRUE(a.position_source == wbr_gps::kPositionSourceUBlox);
    ASSERT_TRUE(!a.has_fix);
    ASSERT_TRUE(a.fix_quality == 0);
    ASSERT_TRUE(a.satellites  == 0);
    ASSERT_TRUE(a.hdop        == 0.0);
    ASSERT_TRUE(a.lat         == 0.0);
    ASSERT_TRUE(a.lon         == 0.0);
    ASSERT_TRUE(a.alt_m       == 0.0);
    ASSERT_TRUE(a.speed_kph   == 0.0);
    ASSERT_TRUE(a.time_utc.empty());
    ASSERT_TRUE(a.fix_mono_ms == 0);
}

// The same clear, reached from a payload where EVERY field is non-zero.
// apply_nmea cannot set speed_kph from a GGA, so the sentence-driven test
// above cannot exercise it; adopt_position can.
static void test_invalidate_clears_every_field_including_speed()
{
    wbr_gps::StateStore st;
    st.adopt_position(populated_position(), wbr_gps::kPositionSourceLeoBodnar);
    ASSERT_TRUE(st.current().speed_kph != 0.0);

    st.invalidate_position("");
    const wbr_gps::Snapshot& a = st.current();
    ASSERT_TRUE(a.position_source.empty());
    ASSERT_TRUE(!a.has_fix);
    ASSERT_TRUE(a.speed_kph   == 0.0);
    ASSERT_TRUE(a.hdop        == 0.0);
    ASSERT_TRUE(a.alt_m       == 0.0);
    ASSERT_TRUE(a.fix_mono_ms == 0);
    ASSERT_TRUE(a.time_utc.empty());
}

// seq IS A CHANGE COUNTER, NOT A CLOCK.
//
// adopt_position is called unconditionally on every periodic tick, twice a
// second. Without its no-change guard seq advanced every time, so
// `changed = seq != last_seq` in main() was always true and every client got a
// FIX line at tick rate whether or not anything had moved. That shipped. No
// test called adopt_position twice with the same data, so removing the guard
// entirely still passed the suite -- which is what this pins.
static void test_adopt_position_is_a_no_op_when_nothing_changed()
{
    const wbr_gps::Snapshot base = populated_position();
    wbr_gps::StateStore st;
    st.adopt_position(base, wbr_gps::kPositionSourceUBlox);
    const uint64_t after_first = st.seq();
    ASSERT_TRUE(after_first > 0);

    for (int i = 0; i < 8; ++i) {
        st.adopt_position(base, wbr_gps::kPositionSourceUBlox);
    }
    ASSERT_EQ(st.seq(), after_first);
}

// ...and the converse, field by field. A field MISSING from the guard fails
// its own row here, by name. This is the regression shape that got hdop,
// alt_m and speed_kph: the guard and the copy are two hand-written lists, and
// a new Snapshot field has to be added to both.
static void test_adopt_position_wakes_clients_for_every_guarded_field()
{
    struct Row { const char* name; void (*mutate)(wbr_gps::Snapshot&); };
    static const Row rows[] = {
        {"has_fix",     [](wbr_gps::Snapshot& s) { s.has_fix     = !s.has_fix; }},
        {"fix_quality", [](wbr_gps::Snapshot& s) { s.fix_quality += 1; }},
        {"satellites",  [](wbr_gps::Snapshot& s) { s.satellites  += 1; }},
        {"hdop",        [](wbr_gps::Snapshot& s) { s.hdop        += 0.5; }},
        {"lat",         [](wbr_gps::Snapshot& s) { s.lat         += 0.001; }},
        {"lon",         [](wbr_gps::Snapshot& s) { s.lon         += 0.001; }},
        // SUB-METRE ROWS, because position_equal's exact compare was only
        // weakly pinned: the smallest delta in this table was 0.001 deg
        // (~111 m), so ANY epsilon below that survived. An epsilon of 1e-4
        // (~11 m) left the suite green while freezing seq for a pedestrian
        // survey -- at walking pace on a 2 Hz tick a survey moves ~6e-6 deg
        // per tick, which is exactly the "real slow movement" the comment on
        // position_equal says the exact compare exists to preserve.
        {"lat sub-metre", [](wbr_gps::Snapshot& s) { s.lat       += 1e-6; }},
        {"lon sub-metre", [](wbr_gps::Snapshot& s) { s.lon       += 1e-6; }},
        {"alt_m",       [](wbr_gps::Snapshot& s) { s.alt_m       += 1.0; }},
        {"speed_kph",   [](wbr_gps::Snapshot& s) { s.speed_kph   += 1.0; }},
        {"time_utc",    [](wbr_gps::Snapshot& s) { s.time_utc    = "045520.50"; }},
        {"fix_mono_ms", [](wbr_gps::Snapshot& s) { s.fix_mono_ms += 1; }},
    };

    const wbr_gps::Snapshot base = populated_position();
    for (const Row& r : rows) {
        wbr_gps::StateStore st;
        st.adopt_position(base, wbr_gps::kPositionSourceUBlox);
        const uint64_t before = st.seq();

        wbr_gps::Snapshot changed = base;
        r.mutate(changed);
        st.adopt_position(changed, wbr_gps::kPositionSourceUBlox);

        if (st.seq() == before) {
            std::fprintf(stderr,
                         "FAIL: adopt_position ignored a change to %s -- the field is "
                         "missing from the no-change guard\n", r.name);
        }
        ASSERT_TRUE(st.seq() != before);
    }

    // The label alone changing is a change too: same coordinates from a
    // different receiver is a different claim.
    wbr_gps::StateStore st;
    st.adopt_position(base, wbr_gps::kPositionSourceUBlox);
    const uint64_t before = st.seq();
    st.adopt_position(base, wbr_gps::kPositionSourceLeoBodnar);
    ASSERT_TRUE(st.seq() != before);
}

// invalidate_position is called on every tick while nothing is attached, and
// carries the same guard for the same reason. Its guard fails in the WORSE
// direction -- a field left out means a stale value survives a clear -- so a
// no-op test matters here at least as much.
static void test_invalidate_position_is_a_no_op_once_cleared()
{
    wbr_gps::StateStore st;
    st.invalidate_position("");
    const uint64_t after = st.seq();

    for (int i = 0; i < 8; ++i) st.invalidate_position("");
    ASSERT_EQ(st.seq(), after);

    // A different label is still a change, even from an already-cleared state:
    // "no receiver" and "this receiver, no fix" are different facts.
    st.invalidate_position(wbr_gps::kPositionSourceUBlox);
    ASSERT_TRUE(st.seq() != after);
}

static void test_adopt_position_takes_data_and_label_as_one()
{
    wbr_gps::Snapshot from;
    from.has_fix     = true;
    from.lat         = 13.5;
    from.lon         = 77.5;
    from.satellites  = 9;
    from.fix_quality = 1;
    from.fix_mono_ms = 4242;

    wbr_gps::StateStore st;
    st.adopt_position(from, wbr_gps::kPositionSourceUBlox);
    const wbr_gps::Snapshot& a = st.current();
    // The point of adopting rather than relabelling: the new source arrives
    // WITH its own verified position, so the handover has no window.
    ASSERT_TRUE(a.position_source == wbr_gps::kPositionSourceUBlox);
    ASSERT_TRUE(a.has_fix);
    ASSERT_TRUE(a.lat == 13.5);
    ASSERT_TRUE(a.lon == 77.5);
    ASSERT_TRUE(a.satellites == 9);
}

static void test_position_source_change_advances_seq()
{
    wbr_gps::StateStore st;
    const uint64_t s0 = st.seq();
    st.set_position_source(wbr_gps::kPositionSourceLeoBodnar);
    ASSERT_TRUE(st.seq() > s0);
    const uint64_t s1 = st.seq();
    st.set_position_source(wbr_gps::kPositionSourceLeoBodnar);   // same value
    ASSERT_TRUE(st.seq() == s1);                                 // no-op
}

static void run_tests()
{
    test_invalidate_position_clears_the_fix_with_the_label();
    test_invalidate_clears_every_field_including_speed();
    test_adopt_position_is_a_no_op_when_nothing_changed();
    test_adopt_position_wakes_clients_for_every_guarded_field();
    test_invalidate_position_is_a_no_op_once_cleared();
    test_adopt_position_takes_data_and_label_as_one();
    test_position_source_change_advances_seq();
    test_seq_advances_only_on_change();
    test_health_flags_independent();
    test_health_change_advances_seq();
    test_staleness();
    test_bad_coords_rejected_at_parser();
}

TEST_MAIN
