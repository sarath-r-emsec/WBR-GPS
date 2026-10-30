#include "wbr_gps/nmea_parser.hpp"
#include "wbr_gps/json_io.hpp"
#include "test_util.h"

#include <cstdio>
#include <string>

using wbr_gps::ParseResult;
using wbr_gps::Snapshot;

static const char* kGGA =
    "$GNGGA,045519.50,1300.16956,N,07740.79521,E,1,04,1.33,921.8,M,-86.3,M,,*6F";
static const char* kRMC =
    "$GNRMC,045519.50,A,1300.16956,N,07740.79521,E,0.000,,010926,,,A*68";
// Verbatim from the three-reader contention reproduction.
static const char* kTorn =
    ",,3,,5$G32,,,9151,,2,96*G3,,1,,,8,,6379$M055A3.5N7.500,*";

// Append a correct checksum, so synthetic test lines cannot rot.
static std::string with_checksum(const std::string& body)
{
    unsigned cs = 0;
    for (size_t i = 1; i < body.size(); ++i) cs ^= (unsigned char)body[i];
    char buf[8];
    snprintf(buf, sizeof buf, "*%02X", cs);
    return body + buf;
}

static void test_checksum()
{
    ASSERT_TRUE(wbr_gps::nmea_checksum_ok(kGGA));
    ASSERT_TRUE(wbr_gps::nmea_checksum_ok(kRMC));
    // The torn line must be rejected. This is the regression test for the bug.
    ASSERT_FALSE(wbr_gps::nmea_checksum_ok(kTorn));
    ASSERT_FALSE(wbr_gps::nmea_checksum_ok(
        "$GNGGA,045519.50,1300.16956,N,07740.79521,E,1,04,1.33,921.8,M,-86.3,M,,*00"));
    ASSERT_FALSE(wbr_gps::nmea_checksum_ok(
        "$GNGGA,045519.50,1300.16956,N,07740.79521,E,1,04,1.33,921.8,M,-86.3,M,,"));
    ASSERT_FALSE(wbr_gps::nmea_checksum_ok("$GN"));
    ASSERT_FALSE(wbr_gps::nmea_checksum_ok("$"));
    ASSERT_FALSE(wbr_gps::nmea_checksum_ok(""));
    // Non-hex checksum digits.
    ASSERT_FALSE(wbr_gps::nmea_checksum_ok("$GNGGA,1,2,3*ZZ"));
}

static void test_coord()
{
    double v = 0.0;
    ASSERT_TRUE(wbr_gps::nmea_coord("1300.16956", 'N', wbr_gps::CoordAxis::Latitude, v));
    ASSERT_NEAR(v, 13.0028260, 1e-6);
    ASSERT_TRUE(wbr_gps::nmea_coord("07740.79521", 'E', wbr_gps::CoordAxis::Longitude, v));
    ASSERT_NEAR(v, 77.6799202, 1e-6);
    // Southern and western hemispheres must come back negative.
    ASSERT_TRUE(wbr_gps::nmea_coord("1300.16956", 'S', wbr_gps::CoordAxis::Latitude, v));
    ASSERT_NEAR(v, -13.0028260, 1e-6);
    ASSERT_TRUE(wbr_gps::nmea_coord("07740.79521", 'W', wbr_gps::CoordAxis::Longitude, v));
    ASSERT_NEAR(v, -77.6799202, 1e-6);
    // Empty, short and bad-hemisphere fields must fail, not return 0.
    ASSERT_FALSE(wbr_gps::nmea_coord("", 'N', wbr_gps::CoordAxis::Latitude, v));
    ASSERT_FALSE(wbr_gps::nmea_coord("12", 'N', wbr_gps::CoordAxis::Latitude, v));
    ASSERT_FALSE(wbr_gps::nmea_coord("1300.16956", 'X', wbr_gps::CoordAxis::Latitude, v));
    // Minutes >= 60 are impossible.
    ASSERT_FALSE(wbr_gps::nmea_coord("1360.00000", 'N', wbr_gps::CoordAxis::Latitude, v));
}

static void test_gga()
{
    Snapshot s;
    ASSERT_TRUE(wbr_gps::nmea_apply(kGGA, s, 1000) == ParseResult::UpdatedFix);
    ASSERT_TRUE(s.has_fix);
    ASSERT_EQ(s.fix_quality, 1);
    ASSERT_EQ(s.satellites, 4);
    ASSERT_NEAR(s.hdop, 1.33, 1e-9);
    ASSERT_NEAR(s.lat, 13.0028260, 1e-6);
    ASSERT_NEAR(s.lon, 77.6799202, 1e-6);
    ASSERT_NEAR(s.alt_m, 921.8, 1e-9);
    ASSERT_STREQ(s.time_utc, "045519.50");
    ASSERT_EQ(s.fix_mono_ms, (int64_t)1000);
}

static void test_gga_no_fix_keeps_position_but_not_time()
{
    Snapshot s;
    wbr_gps::nmea_apply(kGGA, s, 1000);
    const double last_lat = s.lat;

    const std::string line = with_checksum(
        "$GNGGA,045530.50,1300.16956,N,07740.79521,E,0,00,99.99,921.8,M,-86.3,M,,");

    ASSERT_TRUE(wbr_gps::nmea_apply(line, s, 5000) == ParseResult::UpdatedFix);
    ASSERT_FALSE(s.has_fix);
    ASSERT_EQ(s.fix_quality, 0);
    ASSERT_NEAR(s.lat, last_lat, 1e-9);      // position retained
    ASSERT_EQ(s.fix_mono_ms, (int64_t)1000); // NOT advanced: the fix is stale
}

static void test_rmc_speed()
{
    Snapshot s;
    ASSERT_TRUE(wbr_gps::nmea_apply(kRMC, s, 1000) == ParseResult::UpdatedSpeed);
    ASSERT_NEAR(s.speed_kph, 0.0, 1e-9);

    // 10 knots is 18.52 km/h.
    const std::string moving = with_checksum(
        "$GNRMC,045519.50,A,1300.16956,N,07740.79521,E,10.000,,010926,,,A");
    ASSERT_TRUE(wbr_gps::nmea_apply(moving, s, 1000) == ParseResult::UpdatedSpeed);
    ASSERT_NEAR(s.speed_kph, 18.52, 1e-6);

    // Status 'V' (void) must zero the speed rather than keep a stale value.
    const std::string void_fix = with_checksum(
        "$GNRMC,045519.50,V,1300.16956,N,07740.79521,E,10.000,,010926,,,N");
    ASSERT_TRUE(wbr_gps::nmea_apply(void_fix, s, 1000) == ParseResult::UpdatedSpeed);
    ASSERT_NEAR(s.speed_kph, 0.0, 1e-9);
}

static void test_rejects_garbage()
{
    Snapshot s;
    const Snapshot before = s;
    ASSERT_TRUE(wbr_gps::nmea_apply(kTorn, s, 1000) == ParseResult::Rejected);
    // A rejected line must leave the snapshot completely untouched.
    ASSERT_EQ(s.has_fix, before.has_fix);
    ASSERT_NEAR(s.lat, before.lat, 1e-12);
    ASSERT_EQ(s.fix_mono_ms, before.fix_mono_ms);

    ASSERT_TRUE(wbr_gps::nmea_apply("", s, 1000) == ParseResult::Rejected);
    ASSERT_TRUE(wbr_gps::nmea_apply("$", s, 1000) == ParseResult::Rejected);
    ASSERT_TRUE(wbr_gps::nmea_apply("$GN", s, 1000) == ParseResult::Rejected);
    ASSERT_TRUE(wbr_gps::nmea_apply(std::string(4096, 'A'), s, 1000) == ParseResult::Rejected);

    // Embedded NUL must not be parsed into acceptance.
    std::string with_nul = kGGA;
    with_nul[10] = '\0';
    ASSERT_TRUE(wbr_gps::nmea_apply(with_nul, s, 1000) == ParseResult::Rejected);

    // Correct checksum but too few fields: still rejected.
    ASSERT_TRUE(wbr_gps::nmea_apply(with_checksum("$GNGGA,045519.50,1300.1"), s, 1000)
                == ParseResult::Rejected);
}

static void test_ignores_unused_sentences()
{
    Snapshot s;
    ASSERT_TRUE(wbr_gps::nmea_apply(
        "$GNGSA,A,3,32,31,25,18,,,,,,,,,2.39,1.33,1.99*19", s, 1000)
        == ParseResult::Ignored);
    ASSERT_TRUE(wbr_gps::nmea_apply(
        "$GPGSV,3,1,11,08,09,296,,10,36,007,,18,42,135,25,23,33,048,*76", s, 1000)
        == ParseResult::Ignored);
}

static void test_gp_and_gn_talkers()
{
    // Both $GP (GPS only) and $GN (multi-constellation) must be accepted.
    Snapshot s;
    const std::string gp = with_checksum(
        "$GPGGA,045519.50,1300.16956,N,07740.79521,E,1,04,1.33,921.8,M,-86.3,M,,");
    ASSERT_TRUE(wbr_gps::nmea_apply(gp, s, 1000) == ParseResult::UpdatedFix);
    ASSERT_TRUE(s.has_fix);
}

static void test_non_finite_hdop_and_altitude()
{
    // Parser must guard non-finite values that strtod can produce.
    // Feed hdop and altitude fields with 1e400 (parses as infinity).
    Snapshot s;
    const std::string gga_inf_hdop = with_checksum(
        "$GNGGA,045519.50,1300.16956,N,07740.79521,E,1,04,1e400,921.8,M,-86.3,M,,");
    ASSERT_TRUE(wbr_gps::nmea_apply(gga_inf_hdop, s, 1000) == ParseResult::UpdatedFix);
    // Parser must have replaced non-finite hdop with 0.0
    ASSERT_NEAR(s.hdop, 0.0, 1e-9);

    const std::string gga_inf_alt = with_checksum(
        "$GNGGA,045519.50,1300.16956,N,07740.79521,E,1,04,1.33,1e400,M,-86.3,M,,");
    ASSERT_TRUE(wbr_gps::nmea_apply(gga_inf_alt, s, 1000) == ParseResult::UpdatedFix);
    // Parser must have replaced non-finite alt_m with 0.0
    ASSERT_NEAR(s.alt_m, 0.0, 1e-9);
}

static void test_gga_claims_fix_but_bad_coordinates()
{
    // Regression test for T4-A: fix_quality=1 claims a fix, but minutes >= 60
    // is impossible. has_fix must be false because coordinates are malformed,
    // not trusted based on a quality field alone.
    Snapshot s;
    const std::string bad_coord_gga = with_checksum(
        "$GNGGA,045519.50,1360.00000,N,07740.79521,E,1,04,1.33,921.8,M,-86.3,M,,");
    ASSERT_TRUE(wbr_gps::nmea_apply(bad_coord_gga, s, 1000) == ParseResult::UpdatedFix);
    // has_fix must be false: we do not hold a trustworthy position.
    ASSERT_FALSE(s.has_fix);
    // ...AND THE QUALITY GOES WITH IT. This assertion used to require
    // fix_quality to stay 1 here, pinning a snapshot that said "quality 1,
    // 4 satellites, no fix" -- internally contradictory, and read as a live
    // fix by anything applying the conventional NMEA test of fix_quality > 0.
    // WBR-GSM's adapter does exactly that, so this sentence put "GPS: FIX" on
    // its display over a retained position. The sentence is still forwarded
    // verbatim on the raw NMEA stream for anyone who wants what the receiver
    // actually said.
    ASSERT_EQ(s.fix_quality, 0);
    ASSERT_EQ(s.satellites, 0);
}


// --- the three defects an independent review found, pinned ------------------

// One shared 180-degree bound served BOTH axes, so a corrupted latitude passed
// at up to twice its legal range: "9959.9999,N" published latitude 99.99 with
// has_fix true. The NMEA checksum is an 8-bit XOR, so roughly 1 corruption in
// 256 arrives here carrying a valid one -- this is reachable, not theoretical.
static void test_latitude_is_bounded_at_ninety()
{
    double v = 0.0;
    ASSERT_FALSE(wbr_gps::nmea_coord("9959.9999", 'N', wbr_gps::CoordAxis::Latitude, v));
    ASSERT_FALSE(wbr_gps::nmea_coord("9000.0001", 'N', wbr_gps::CoordAxis::Latitude, v));
    // The pole itself is legal.
    ASSERT_TRUE(wbr_gps::nmea_coord("9000.0000", 'N', wbr_gps::CoordAxis::Latitude, v));
    // The same magnitude is perfectly legal for LONGITUDE, which is the whole
    // reason one shared bound could not express this.
    ASSERT_TRUE(wbr_gps::nmea_coord("09959.9999", 'E', wbr_gps::CoordAxis::Longitude, v));
}

// strtod accepts a leading sign, hex floats and exponents. The minus is the
// dangerous one: for a negative value floor(raw/100) rounds AWAY from zero, so
// "-3000.0" gives deg=-30, min=0, v=-30 -- already negative before the
// hemisphere letter is consulted, which then cannot set the sign. The result
// was a SOUTHERN latitude published for a sentence that said 'N'.
static void test_signed_and_exotic_coordinate_text_is_rejected()
{
    double v = 0.0;
    ASSERT_FALSE(wbr_gps::nmea_coord("-3000.0",   'N', wbr_gps::CoordAxis::Latitude, v));
    ASSERT_FALSE(wbr_gps::nmea_coord("+3000.0",   'N', wbr_gps::CoordAxis::Latitude, v));
    ASSERT_FALSE(wbr_gps::nmea_coord("0x1p4",     'N', wbr_gps::CoordAxis::Latitude, v));
    ASSERT_FALSE(wbr_gps::nmea_coord("1e3.0",     'N', wbr_gps::CoordAxis::Latitude, v));
    ASSERT_FALSE(wbr_gps::nmea_coord("13 0.1695", 'N', wbr_gps::CoordAxis::Latitude, v));
    ASSERT_FALSE(wbr_gps::nmea_coord("1300.16.9", 'N', wbr_gps::CoordAxis::Latitude, v));
    // A plain unsigned reading still works.
    ASSERT_TRUE(wbr_gps::nmea_coord("1300.16956", 'N', wbr_gps::CoordAxis::Latitude, v));
}

// Checking only that the hemisphere is one of NSEW accepted a sentence whose
// latitude and longitude fields had been transposed, silently, with both
// values in range.
static void test_hemisphere_must_match_the_axis()
{
    double v = 0.0;
    ASSERT_FALSE(wbr_gps::nmea_coord("1300.16956",  'E', wbr_gps::CoordAxis::Latitude,  v));
    ASSERT_FALSE(wbr_gps::nmea_coord("07740.79521", 'N', wbr_gps::CoordAxis::Longitude, v));
}

// `fix_quality > 0` counted dead reckoning (6), manual input (7) and
// simulation (8) as surveyed fixes.
static void test_only_measured_qualities_count_as_a_fix()
{
    for (int q = 1; q <= 5; ++q) {
        ASSERT_TRUE(wbr_gps::nmea_quality_is_a_fix(q));   // GPS, DGPS, PPS, RTK fixed/float
    }
    ASSERT_FALSE(wbr_gps::nmea_quality_is_a_fix(0));      // invalid
    ASSERT_FALSE(wbr_gps::nmea_quality_is_a_fix(6));      // dead reckoning
    ASSERT_FALSE(wbr_gps::nmea_quality_is_a_fix(7));      // manual input
    ASSERT_FALSE(wbr_gps::nmea_quality_is_a_fix(8));      // simulation
    ASSERT_FALSE(wbr_gps::nmea_quality_is_a_fix(-1));
}

// End to end: the coordinates below are perfectly well-formed and would be
// accepted on their own. Only the quality field says they were EXTRAPOLATED
// rather than measured, and that alone must keep has_fix false -- otherwise a
// receiver coasting in dead reckoning writes invented positions into a survey
// file with nothing to mark them.
static void test_dead_reckoning_gga_is_not_published_as_a_fix()
{
    wbr_gps::Snapshot s;
    const std::string dr =
        with_checksum("$GPGGA,123519.00,1300.1700,N,07740.7900,E,6,06,1.2,900.0,M,,M,,");
    wbr_gps::nmea_apply(dr, s, 1000);
    ASSERT_TRUE(!s.has_fix);
    ASSERT_TRUE(s.lat == 0.0);
    ASSERT_TRUE(s.lon == 0.0);

    // The identical sentence at quality 1 IS a fix, so the test cannot pass by
    // the sentence simply being malformed.
    wbr_gps::Snapshot ok;
    const std::string good =
        with_checksum("$GPGGA,123519.00,1300.1700,N,07740.7900,E,1,06,1.2,900.0,M,,M,,");
    wbr_gps::nmea_apply(good, ok, 1000);
    ASSERT_TRUE(ok.has_fix);
    ASSERT_TRUE(ok.lat > 12.9 && ok.lat < 13.1);
}


// --- what adversarial testing found -----------------------------------------

// ONE SENTENCE USED TO SILENCE THE DAEMON INDEFINITELY.
//
// hdop, alt_m and speed_kph came straight from strtod with only an isfinite
// guard, and 1e300 is perfectly finite. json_io renders them with %.2f, which
// is 304 characters for that value -- past the nested position object buffer
// -- so snapshot_to_json returned {"class":"ERROR"} for EVERY SUBSEQUENT
// SNAPSHOT. It did not heal either: alt_m is written only on a fix, so a
// receiver that lost sky never overwrote the poison.
//
// Worse, the client library reported the resulting outage as a fresh fix: it
// stamps last_msg_ms before discarding the unparseable line, so the silence
// timeout never fired and consumers saw a frozen position with
// service_ok:true and fix_age_ms:0.
//
// The checksum is an 8-bit XOR, so about 1 corruption in 256 reaches here
// looking valid. Out of range is now treated as not reported.
static void test_absurd_magnitudes_do_not_poison_the_snapshot()
{
    wbr_gps::Snapshot s;
    const std::string huge = with_checksum(
        "$GPGGA,123519.00,1300.1700,N,07740.7900,E,1,06,1.2,1e300,M,,M,,");
    wbr_gps::nmea_apply(huge, s, 1000);
    ASSERT_TRUE(s.alt_m == 0.0);                 // not reported, not 1e300
    ASSERT_TRUE(s.has_fix);                      // the COORDINATES were fine

    // The snapshot must still encode. This is the assertion that matters:
    // the whole defect was that it stopped.
    const std::string js = wbr_gps::snapshot_to_json(s, 1100);
    ASSERT_TRUE(js.find("\"class\":\"FIX\"") != std::string::npos);
    ASSERT_TRUE(js.find("ERROR") == std::string::npos);

    // Same for an absurd HDOP, which arrives in a different field.
    wbr_gps::Snapshot h;
    wbr_gps::nmea_apply(with_checksum(
        "$GPGGA,123519.00,1300.1700,N,07740.7900,E,1,06,1e300,900.0,M,,M,,"), h, 1000);
    ASSERT_TRUE(h.hdop == 0.0);
    ASSERT_TRUE(wbr_gps::snapshot_to_json(h, 1100).find("ERROR") == std::string::npos);
}

// A NEGATIVE HDOP IS NOT MERELY ODD -- it bypasses the usability threshold.
// position_select reads hdop <= 0 as "the receiver reported none", which is
// treated as usable, so -99 made a fix with unknown geometry beat a clean one
// from the other receiver.
static void test_negative_hdop_is_not_reported_rather_than_negative()
{
    wbr_gps::Snapshot s;
    wbr_gps::nmea_apply(with_checksum(
        "$GPGGA,123519.00,1300.1700,N,07740.7900,E,1,06,-99,900.0,M,,M,,"), s, 1000);
    ASSERT_TRUE(s.hdop == 0.0);
}

// NULL ISLAND IS NOT A FIX.
//
// Several receiver firmwares emit 0000.0000,N,00000.0000,E with quality 1
// during a cold start or after a reset. Every field is well formed, so
// nmea_coord cannot object -- it rejects SHORT fields for the sibling reason
// ("a valid fix on the equator"), but a properly zero-padded zero passes every
// check it makes. A survey row there is wrong by about half the planet.
static void test_null_island_is_not_a_fix()
{
    wbr_gps::Snapshot s;
    wbr_gps::nmea_apply(with_checksum(
        "$GPGGA,123519.00,0000.0000,N,00000.0000,E,1,08,0.9,545.4,M,,M,,"), s, 1000);
    ASSERT_FALSE(s.has_fix);
    ASSERT_TRUE(s.lat == 0.0 && s.lon == 0.0);

    // A real position that merely has a zero in ONE axis is still fine --
    // the Greenwich meridian and the equator are real places.
    wbr_gps::Snapshot g;
    wbr_gps::nmea_apply(with_checksum(
        "$GPGGA,123519.00,5130.0000,N,00000.0000,E,1,08,0.9,45.4,M,,M,,"), g, 1000);
    ASSERT_TRUE(g.has_fix);
}

static void run_tests()
{
    test_checksum();
    test_coord();
    test_gga();
    test_gga_no_fix_keeps_position_but_not_time();
    test_rmc_speed();
    test_rejects_garbage();
    test_ignores_unused_sentences();
    test_gp_and_gn_talkers();
    test_non_finite_hdop_and_altitude();
    test_gga_claims_fix_but_bad_coordinates();
    test_latitude_is_bounded_at_ninety();
    test_signed_and_exotic_coordinate_text_is_rejected();
    test_hemisphere_must_match_the_axis();
    test_only_measured_qualities_count_as_a_fix();
    test_dead_reckoning_gga_is_not_published_as_a_fix();
    test_absurd_magnitudes_do_not_poison_the_snapshot();
    test_negative_hdop_is_not_reported_rather_than_negative();
    test_null_island_is_not_a_fix();
}

TEST_MAIN
