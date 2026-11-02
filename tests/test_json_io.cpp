#include "wbr_gps/json_io.hpp"
#include "wbr_gps/gps_types.hpp"
#include "test_util.h"

#include <limits>

static void test_round_trip()
{
    wbr_gps::Snapshot a;
    a.seq            = 42;
    a.device_present = true;
    a.serial_ok      = true;
    a.hid_ok         = true;
    a.gpsdo_locked   = true;
    a.has_fix        = true;
    a.fix_quality    = 1;
    a.satellites     = 4;
    a.hdop           = 1.336;  // non-round value to catch precision regressions
    a.lat            = 13.0028260;
    a.lon            = 77.6799202;
    a.alt_m          = 921.856;  // non-round value to catch precision regressions
    a.speed_kph      = 18.527;   // non-round value to catch precision regressions
    a.time_utc       = "045519.50";
    a.fix_mono_ms    = 1000;

    const std::string js = wbr_gps::snapshot_to_json(a, 1480);

    wbr_gps::Snapshot b;
    ASSERT_TRUE(wbr_gps::snapshot_from_json(js, b));
    ASSERT_EQ(b.seq, (uint64_t)42);
    ASSERT_TRUE(b.device_present);
    ASSERT_TRUE(b.serial_ok);
    ASSERT_TRUE(b.hid_ok);
    ASSERT_TRUE(b.gpsdo_locked);
    ASSERT_TRUE(b.has_fix);
    ASSERT_EQ(b.fix_quality, 1);
    ASSERT_EQ(b.satellites, 4);
    // hdop: %.2f format allows ~±0.005 round-trip tolerance
    ASSERT_NEAR(b.hdop, 1.336, 5e-3);
    // Position must survive to at least 1e-7 degrees (~1 cm).
    ASSERT_NEAR(b.lat, 13.0028260, 1e-7);
    ASSERT_NEAR(b.lon, 77.6799202, 1e-7);
    // alt_m: %.2f format allows ~±0.005 round-trip tolerance
    ASSERT_NEAR(b.alt_m, 921.856, 5e-3);
    // speed_kph: %.3f format allows ~±0.0005 round-trip tolerance
    ASSERT_NEAR(b.speed_kph, 18.527, 5e-4);
    ASSERT_STREQ(b.time_utc, "045519.50");
    // fix_age_ms is computed at serialization: 1480 - 1000 = 480.
    ASSERT_EQ(b.fix_age_ms, (int64_t)480);
}

static void test_all_false_round_trip()
{
    // The default "nothing known" snapshot must survive intact. If booleans
    // silently default to true on parse, a dead daemon looks healthy.
    wbr_gps::Snapshot a;
    const std::string js = wbr_gps::snapshot_to_json(a, 0);
    wbr_gps::Snapshot b;
    b.has_fix = true;   // poison, to prove the parser overwrites it
    b.serial_ok = true;
    ASSERT_TRUE(wbr_gps::snapshot_from_json(js, b));
    ASSERT_FALSE(b.has_fix);
    ASSERT_FALSE(b.serial_ok);
    ASSERT_FALSE(b.device_present);
    // Never fixed is reported as -1, not 0. 0 is also what a fix that landed
    // this millisecond reports, so it could not tell "no position ever" from
    // "a position just arrived" -- and the discriminator the old comment
    // pointed at, fix_mono_ms, was not on the wire at all.
    ASSERT_EQ(b.fix_age_ms, (int64_t)-1);
}

static void test_class_field()
{
    wbr_gps::Snapshot a;
    const std::string js = wbr_gps::snapshot_to_json(a, 0);
    std::string cls;
    ASSERT_TRUE(wbr_gps::json_get_string(js, "class", cls));
    ASSERT_STREQ(cls, "FIX");
    // Output must be exactly one line: the framing is newline-delimited.
    ASSERT_TRUE(js.find('\n') == std::string::npos);
}

static void test_nmea_message()
{
    const std::string js = wbr_gps::nmea_to_json("$GNGGA,1,2*6F", 1756701234567LL, 3, "");
    std::string cls, raw;
    ASSERT_TRUE(wbr_gps::json_get_string(js, "class", cls));
    ASSERT_STREQ(cls, "NMEA");
    ASSERT_TRUE(wbr_gps::json_get_string(js, "raw", raw));
    ASSERT_STREQ(raw, "$GNGGA,1,2*6F");
    ASSERT_TRUE(js.find("\"dropped\":3") != std::string::npos);
    ASSERT_TRUE(js.find('\n') == std::string::npos);
}

static void test_string_escaping()
{
    // A raw sentence containing a quote or backslash must not break framing.
    const std::string js = wbr_gps::nmea_to_json("$GN\"A\\B", 0, 0, "");
    std::string raw;
    ASSERT_TRUE(wbr_gps::json_get_string(js, "raw", raw));
    ASSERT_STREQ(raw, "$GN\"A\\B");
}

static void test_high_byte_filtering()
{
    // High bytes (>= 0x7F) must be dropped to ensure valid UTF-8.
    // NMEA 0183 is ASCII-only; any byte >= 0x7F is corruption.
    // Concatenate byte values as chars to create test string.
    std::string input = "$GNGGA";
    input += (char)0x81;  // high byte
    input += "data";
    input += (char)0xFF;  // high byte

    const std::string js = wbr_gps::nmea_to_json(input, 0, 0, "");
    std::string raw;
    ASSERT_TRUE(wbr_gps::json_get_string(js, "raw", raw));

    // Verify all bytes in output are < 0x80 (valid ASCII/UTF-8).
    for (char c : raw) {
        unsigned char uc = (unsigned char)c;
        ASSERT_TRUE(uc < 0x80);
    }

    // Verify the ASCII parts survived intact.
    ASSERT_TRUE(raw.find("$GNGGA") == 0);
    ASSERT_TRUE(raw.find("data") != std::string::npos);
}

static void test_rejects_malformed()
{
    wbr_gps::Snapshot b;
    ASSERT_FALSE(wbr_gps::snapshot_from_json("", b));
    ASSERT_FALSE(wbr_gps::snapshot_from_json("not json", b));
    ASSERT_FALSE(wbr_gps::snapshot_from_json("{\"class\":\"ERROR\"}", b));
}

static void test_scanner_helpers()
{
    const std::string js = "{\"a\":\"x\",\"b\":true,\"c\":false}";
    std::string s;
    bool v = false;
    ASSERT_TRUE(wbr_gps::json_get_string(js, "a", s));
    ASSERT_STREQ(s, "x");
    ASSERT_TRUE(wbr_gps::json_get_bool(js, "b", v));
    ASSERT_TRUE(v);
    ASSERT_TRUE(wbr_gps::json_get_bool(js, "c", v));
    ASSERT_FALSE(v);
    ASSERT_FALSE(wbr_gps::json_get_string(js, "missing", s));
}

static void test_non_finite_values()
{
    // Non-finite doubles should be converted to 0.0 in JSON output.
    wbr_gps::Snapshot a;
    a.has_fix = true;
    a.hdop = std::numeric_limits<double>::quiet_NaN();
    a.alt_m = std::numeric_limits<double>::infinity();
    a.speed_kph = -std::numeric_limits<double>::infinity();

    const std::string js = wbr_gps::snapshot_to_json(a, 0);

    // JSON must be parseable (no bare nan/inf which would fail json.loads).
    wbr_gps::Snapshot b;
    ASSERT_TRUE(wbr_gps::snapshot_from_json(js, b));
    // Non-finite values replaced with 0.0
    ASSERT_NEAR(b.hdop, 0.0, 1e-9);
    ASSERT_NEAR(b.alt_m, 0.0, 1e-9);
    ASSERT_NEAR(b.speed_kph, 0.0, 1e-9);
}

static void test_oversized_truncation()
{
    // Buffer overflow on very long time_utc field should produce ERROR class.
    wbr_gps::Snapshot a;
    a.has_fix = true;
    // Long enough to overflow the buffer, which grew to 2048 when the nested
    // fix/last_known objects were added. Not reachable in practice -- the NMEA
    // reader caps a line at 128 bytes -- but the encoder must fail loudly
    // rather than emit a truncated line that is not valid JSON.
    a.time_utc = std::string(2200, 'x');

    const std::string js = wbr_gps::snapshot_to_json(a, 0);
    std::string cls;
    ASSERT_TRUE(wbr_gps::json_get_string(js, "class", cls));
    ASSERT_STREQ(cls, "ERROR");
    // Parser must reject the ERROR class
    wbr_gps::Snapshot b;
    ASSERT_FALSE(wbr_gps::snapshot_from_json(js, b));
}

static void test_precision_non_round_values()
{
    // Use non-round values to catch precision regressions.
    // hdop: %.2f should preserve to ~±0.005
    // alt_m: %.2f should preserve to ~±0.005
    // speed_kph: %.3f should preserve to ~±0.0005
    wbr_gps::Snapshot a;
    a.has_fix = true;
    a.hdop = 1.234;
    a.alt_m = 567.891;
    a.speed_kph = 12.345;

    const std::string js = wbr_gps::snapshot_to_json(a, 0);
    wbr_gps::Snapshot b;
    ASSERT_TRUE(wbr_gps::snapshot_from_json(js, b));

    // Verify precision within expected tolerances.
    ASSERT_NEAR(b.hdop, 1.234, 5e-3);
    ASSERT_NEAR(b.alt_m, 567.891, 5e-3);
    ASSERT_NEAR(b.speed_kph, 12.345, 5e-4);
}


static void test_non_finite_position()
{
    // lat and lon are not guarded by the parser (which rejects non-finite),
    // but snapshot_to_json must guard them as a public boundary function.
    // Construct Snapshot directly with non-finite position to bypass parser.
    wbr_gps::Snapshot a;
    a.has_fix = true;
    a.lat = std::numeric_limits<double>::quiet_NaN();
    a.lon = std::numeric_limits<double>::infinity();

    const std::string js = wbr_gps::snapshot_to_json(a, 0);

    // Must emit valid JSON (no bare nan/inf).
    ASSERT_TRUE(js.find("nan") == std::string::npos);
    ASSERT_TRUE(js.find("inf") == std::string::npos);

    // Must still parse successfully.
    wbr_gps::Snapshot b;
    ASSERT_TRUE(wbr_gps::snapshot_from_json(js, b));

    // Non-finite values replaced with 0.0.
    ASSERT_NEAR(b.lat, 0.0, 1e-9);
    ASSERT_NEAR(b.lon, 0.0, 1e-9);
}
static void test_position_source_round_trips()
{
    wbr_gps::Snapshot a;
    a.position_source = wbr_gps::kPositionSourceUBlox;
    wbr_gps::Snapshot b;
    ASSERT_TRUE(wbr_gps::snapshot_from_json(wbr_gps::snapshot_to_json(a, 0), b));
    ASSERT_TRUE(b.position_source == wbr_gps::kPositionSourceUBlox);
}

static void test_missing_position_source_reads_as_unknown()
{
    // A peer older than the two-receiver change omits the key. That must read
    // as "" -- which Snapshot::position_source documents as "do not trust as
    // a survey fix" -- and must not corrupt its neighbours.
    const std::string line =
        "{\"class\":\"FIX\",\"seq\":7,\"device_present\":true,\"serial_ok\":true,"
        "\"hid_ok\":true,\"gpsdo_locked\":true,\"has_fix\":true,\"fix_quality\":1,"
        "\"satellites\":6,\"hdop\":1.20,\"lat\":13.0000000,\"lon\":77.0000000,"
        "\"alt_m\":900.00,\"speed_kph\":0.000,\"time_utc\":\"123519.00\","
        "\"fix_age_ms\":10}";
    wbr_gps::Snapshot b;
    b.position_source = "stale";
    ASSERT_TRUE(wbr_gps::snapshot_from_json(line, b));
    ASSERT_TRUE(b.position_source.empty());
    ASSERT_TRUE(b.has_fix);
    ASSERT_TRUE(b.satellites == 6);
    ASSERT_TRUE(b.time_utc == "123519.00");
}


// --- the nested shape -------------------------------------------------------

// A position must be unreachable without its trust metadata. The flat lat/lon
// are always present and always plausible, which makes the dangerous read the
// convenient one; "fix" is null unless the position can be trusted, so the
// safe read is the easy read.
static void test_fix_object_is_null_without_a_trustworthy_position()
{
    wbr_gps::Snapshot a;                       // never fixed
    std::string js = wbr_gps::snapshot_to_json(a, 5000);
    ASSERT_TRUE(js.find("\"fix\":null") != std::string::npos);
    ASSERT_TRUE(js.find("\"last_known\":null") != std::string::npos);

    // A fix: both become objects.
    a.has_fix     = true;
    a.fix_quality = 1;
    a.satellites  = 7;
    a.lat         = 13.0028333;
    a.lon         = 77.6798333;
    a.fix_mono_ms = 4000;
    a.position_source = wbr_gps::kPositionSourceUBlox;
    js = wbr_gps::snapshot_to_json(a, 5000);
    ASSERT_TRUE(js.find("\"fix\":{") != std::string::npos);
    ASSERT_TRUE(js.find("\"last_known\":{") != std::string::npos);
    ASSERT_TRUE(js.find("\"source\":\"u-blox\"") != std::string::npos);
    ASSERT_TRUE(js.find("\"age_ms\":1000") != std::string::npos);
}

// THE RETENTION CONTRACT, in the shape that makes it safe. A receiver that has
// gone blind keeps its last position -- but "fix" goes null while
// "last_known" stays, carrying an honest age. A consumer reading .fix cannot
// see the stale point at all; one that wants it has to ask for it by name.
static void test_retained_position_moves_from_fix_to_last_known()
{
    wbr_gps::Snapshot a;
    a.has_fix     = false;                 // went blind...
    a.lat         = 13.0028333;            // ...but the position is retained
    a.lon         = 77.6798333;
    a.fix_mono_ms = 1000;
    a.position_source = wbr_gps::kPositionSourceUBlox;

    const std::string js = wbr_gps::snapshot_to_json(a, 61000);
    ASSERT_TRUE(js.find("\"fix\":null") != std::string::npos);
    ASSERT_TRUE(js.find("\"last_known\":{") != std::string::npos);
    ASSERT_TRUE(js.find("\"age_ms\":60000") != std::string::npos);
    // The flat fields still carry it, which is exactly the trap: a consumer
    // reading .lat here gets a minute-old position with nothing to say so.
    ASSERT_TRUE(js.find("\"lat\":13.0028333") != std::string::npos);
}

// FLAT FIELDS MUST COME FIRST, and this is load-bearing rather than cosmetic.
// json_get_* finds a key by plain substring search, so the first "lat": in the
// line wins. Move the nested objects above the flat ones and every existing
// client silently starts reading the nested copy instead.
static void test_flat_fields_precede_the_nested_objects()
{
    wbr_gps::Snapshot a;
    a.has_fix = true;
    a.lat = 1.0; a.lon = 2.0; a.fix_mono_ms = 1;
    const std::string js = wbr_gps::snapshot_to_json(a, 2);

    const size_t flat_lat = js.find("\"lat\":");
    const size_t nested   = js.find("\"fix\":{");
    ASSERT_TRUE(flat_lat != std::string::npos);
    ASSERT_TRUE(nested   != std::string::npos);
    ASSERT_TRUE(flat_lat < nested);

    // And the round trip still reads the flat value, not the nested one.
    wbr_gps::Snapshot b;
    ASSERT_TRUE(wbr_gps::snapshot_from_json(js, b));
    ASSERT_NEAR(b.lat, 1.0, 1e-9);
}

// device_present says nothing about WHICH device, and it means specifically
// "a Leo Bodnar is on USB" -- the signal a consumer uses to point an SDR at an
// external 10 MHz reference. ext_ref_present is the same value under a name
// that says so. Both are emitted: WBR-GSM reads the old one and is not ours
// to change.
static void test_ext_ref_present_mirrors_device_present()
{
    wbr_gps::Snapshot a;
    std::string js = wbr_gps::snapshot_to_json(a, 0);
    ASSERT_TRUE(js.find("\"device_present\":false") != std::string::npos);
    ASSERT_TRUE(js.find("\"ext_ref_present\":false") != std::string::npos);

    a.device_present = true;
    js = wbr_gps::snapshot_to_json(a, 0);
    ASSERT_TRUE(js.find("\"device_present\":true") != std::string::npos);
    ASSERT_TRUE(js.find("\"ext_ref_present\":true") != std::string::npos);
}

// fix_mono_ms is now on the wire. The old "distinguish never via fix_mono_ms"
// comment promised a discriminator no socket client could actually see.
static void test_fix_mono_ms_round_trips()
{
    wbr_gps::Snapshot a;
    a.has_fix = true;
    a.fix_mono_ms = 123456;
    const std::string js = wbr_gps::snapshot_to_json(a, 123456);
    wbr_gps::Snapshot b;
    ASSERT_TRUE(wbr_gps::snapshot_from_json(js, b));
    ASSERT_EQ(b.fix_mono_ms, (int64_t)123456);
    ASSERT_EQ(b.fix_age_ms, (int64_t)0);    // a fix that landed just now
}

// An oversized position_source overflows the NESTED buffers before the outer
// one, so that guard needs its own case.
static void test_oversized_source_fails_in_the_nested_encoder()
{
    wbr_gps::Snapshot a;
    a.has_fix = true;
    a.fix_mono_ms = 1;
    a.position_source = std::string(500, 'z');
    const std::string js = wbr_gps::snapshot_to_json(a, 2);
    std::string cls;
    ASSERT_TRUE(wbr_gps::json_get_string(js, "class", cls));
    ASSERT_STREQ(cls, "ERROR");
}


// last_known MUST NOT CARRY METADATA IT CANNOT VOUCH FOR.
//
// The coordinates there are retained from an earlier sentence, while hdop,
// satellites and quality keep being overwritten by every GGA since --
// including the no-fix ones that caused the retention. So a position lost a
// minute ago was reported beside "satellites":0, "hdop":99.99, "quality":0,
// which reads naturally as the quality OF THAT POSITION and is in fact the
// quality of the measurement that failed.
static void test_last_known_omits_metadata_it_cannot_vouch_for()
{
    wbr_gps::Snapshot a;
    a.has_fix     = false;              // went blind...
    a.lat         = 13.0028333;         // ...position retained from before
    a.lon         = 77.6798333;
    a.fix_mono_ms = 1000;
    a.fix_quality = 0;                  // these describe the FAILED sentence
    a.satellites  = 0;
    a.hdop        = 99.99;
    a.position_source = wbr_gps::kPositionSourceUBlox;

    const std::string js = wbr_gps::snapshot_to_json(a, 61000);
    const size_t lk = js.find("\"last_known\":{");
    ASSERT_TRUE(lk != std::string::npos);
    const std::string obj = js.substr(lk);
    ASSERT_TRUE(obj.find("\"lat\":13.0028333") != std::string::npos);
    ASSERT_TRUE(obj.find("\"age_ms\":60000")   != std::string::npos);
    ASSERT_TRUE(obj.find("\"source\":\"u-blox\"") != std::string::npos);
    // The three that would be lies about this position.
    ASSERT_TRUE(obj.find("\"hdop\"")       == std::string::npos);
    ASSERT_TRUE(obj.find("\"satellites\"") == std::string::npos);
    ASSERT_TRUE(obj.find("\"quality\"")    == std::string::npos);
}

// ...but "fix" keeps them, because has_fix is only ever set by a GGA that
// supplied the coordinates AND the metadata in the same sentence.
static void test_fix_keeps_the_metadata_that_describes_it()
{
    wbr_gps::Snapshot a;
    a.has_fix     = true;
    a.lat         = 13.0; a.lon = 77.0;
    a.fix_mono_ms = 1000;
    a.fix_quality = 1;
    a.satellites  = 9;
    a.hdop        = 0.8;
    a.position_source = wbr_gps::kPositionSourceUBlox;

    const std::string js = wbr_gps::snapshot_to_json(a, 1000);
    const std::string obj = js.substr(js.find("\"fix\":{"));
    ASSERT_TRUE(obj.find("\"hdop\":0.80")    != std::string::npos);
    ASSERT_TRUE(obj.find("\"satellites\":9") != std::string::npos);
    ASSERT_TRUE(obj.find("\"quality\":1")    != std::string::npos);
}

// EVERY NMEA LINE CARRIES ITS SOURCE, and nothing asserted it.
//
// main.cpp states the purpose -- "every line now carries its source as well,
// so even the rare switch on a replug is recoverable rather than silent" --
// but every nmea_to_json and broadcast_nmea call in the entire suite passed
// "", so mutating the function to always emit "source":"" left all tests
// green. A consumer stitching raw NMEA to a receiver has nothing else to go on.
static void test_nmea_line_carries_its_source()
{
    const std::string js = wbr_gps::nmea_to_json("$GPGGA,123519.00,,,,,0,00,,,M,,M,,*55",
                                                 1788340141598, 0, "u-blox");
    ASSERT_TRUE(js.find("\"source\":\"u-blox\"") != std::string::npos);

    // The other receiver, so the test cannot pass on a hardcoded label.
    const std::string js2 = wbr_gps::nmea_to_json("$GPGGA,123519.00,,,,,0,00,,,M,,M,,*55",
                                                  1788340141598, 0, "lbe-1421");
    ASSERT_TRUE(js2.find("\"source\":\"lbe-1421\"") != std::string::npos);

    // And an unknown source is still well-formed JSON, not a dangling field.
    const std::string js3 = wbr_gps::nmea_to_json("$GPGGA,1,,,,,0,00,,,M,,M,,*55",
                                                  1788340141598, 0, "");
    ASSERT_TRUE(js3.find("\"class\":\"NMEA\"") != std::string::npos);
}

static void run_tests()
{
    test_position_source_round_trips();
    test_missing_position_source_reads_as_unknown();
    test_round_trip();
    test_all_false_round_trip();
    test_class_field();
    test_nmea_message();
    test_string_escaping();
    test_high_byte_filtering();
    test_rejects_malformed();
    test_scanner_helpers();
    test_non_finite_values();
    test_oversized_truncation();
    test_fix_object_is_null_without_a_trustworthy_position();
    test_retained_position_moves_from_fix_to_last_known();
    test_flat_fields_precede_the_nested_objects();
    test_ext_ref_present_mirrors_device_present();
    test_fix_mono_ms_round_trips();
    test_oversized_source_fails_in_the_nested_encoder();
    test_last_known_omits_metadata_it_cannot_vouch_for();
    test_fix_keeps_the_metadata_that_describes_it();
    test_precision_non_round_values();
    test_non_finite_position();
    test_nmea_line_carries_its_source();
}

TEST_MAIN
