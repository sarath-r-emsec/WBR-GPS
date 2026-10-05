#include "wbr_gps/device_presence.hpp"
#include "wbr_gps/gps_types.hpp"
#include "test_util.h"

#include <cstdio>
#include <cstdlib>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

static std::string make_tmpdir()
{
    char tmpl[] = "/tmp/wbrgps_test_XXXXXX";
    const char* d = mkdtemp(tmpl);
    return d ? std::string(d) : std::string();
}

static void touch(const std::string& path)
{
    FILE* f = fopen(path.c_str(), "w");
    if (f) fclose(f);
}

static void test_scan_finds_leo_bodnar()
{
    const std::string dir = make_tmpdir();
    ASSERT_TRUE(!dir.empty());

    touch(dir + "/usb-Some_Other_Vendor_Widget-if00");
    touch(dir + "/usb-Leo_Bodnar_Electronics_LBE-1421_GPSDO_Locked_Clock_Source_0C7BB81010E5-if00");

    const std::string found = wbr_gps::scan_by_id_for(dir.c_str(), "Leo_Bodnar");
    ASSERT_TRUE(found.find("Leo_Bodnar") != std::string::npos);
    // The result must be a full path, not a bare filename.
    ASSERT_TRUE(found.rfind(dir, 0) == 0);

    // A needle that is not present must yield an empty string, not a guess.
    ASSERT_STREQ(wbr_gps::scan_by_id_for(dir.c_str(), "u-blox"), "");

    // A directory that does not exist must be handled, not crash.
    ASSERT_STREQ(wbr_gps::scan_by_id_for("/nonexistent-dir-xyz", "Leo_Bodnar"), "");

    unlink((dir + "/usb-Some_Other_Vendor_Widget-if00").c_str());
    unlink((dir + "/usb-Leo_Bodnar_Electronics_LBE-1421_GPSDO_Locked_Clock_Source_0C7BB81010E5-if00").c_str());
    rmdir(dir.c_str());
}

static void test_scan_is_case_insensitive()
{
    const std::string dir = make_tmpdir();
    ASSERT_TRUE(!dir.empty());
    touch(dir + "/usb-leo_bodnar_lowercase-if00");
    const std::string found = wbr_gps::scan_by_id_for(dir.c_str(), "Leo_Bodnar");
    ASSERT_TRUE(!found.empty());
    unlink((dir + "/usb-leo_bodnar_lowercase-if00").c_str());
    rmdir(dir.c_str());
}

// --- position-source preference -------------------------------------------
// The SparkFun (u-blox) is the survey receiver and wins whenever attached;
// the Leo Bodnar is the bench GPSDO and is only a fallback. These assert the
// ORDER, which is the whole behaviour -- getting it backwards would record
// the building's coordinates for a moving vehicle and look perfectly valid.

static void test_position_prefers_ublox_over_leo_bodnar()
{
    const std::string dir = make_tmpdir();
    ASSERT_TRUE(!dir.empty());
    touch(dir + "/usb-Leo_Bodnar_Electronics_LBE-1421_GPSDO_Locked_Clock_Source_0C7BB81010E5-if00");
    touch(dir + "/usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if00");

    std::string src;
    const std::string got = wbr_gps::find_position_serial_in(dir.c_str(), &src);
    ASSERT_TRUE(got.find("u-blox") != std::string::npos);
    ASSERT_TRUE(src == wbr_gps::kPositionSourceUBlox);
}

static void test_position_falls_back_to_leo_bodnar()
{
    const std::string dir = make_tmpdir();
    ASSERT_TRUE(!dir.empty());
    touch(dir + "/usb-Leo_Bodnar_Electronics_LBE-1421_GPSDO_Locked_Clock_Source_0C7BB81010E5-if00");

    std::string src;
    const std::string got = wbr_gps::find_position_serial_in(dir.c_str(), &src);
    ASSERT_TRUE(got.find("Leo_Bodnar") != std::string::npos);
    // The fallback must SAY it is the fallback. A consumer logging a moving
    // survey relies on this to reject the row.
    ASSERT_TRUE(src == wbr_gps::kPositionSourceLeoBodnar);
}

static void test_position_ublox_alone_is_used()
{
    const std::string dir = make_tmpdir();
    ASSERT_TRUE(!dir.empty());
    touch(dir + "/usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if00");

    std::string src;
    const std::string got = wbr_gps::find_position_serial_in(dir.c_str(), &src);
    ASSERT_TRUE(got.find("u-blox") != std::string::npos);
    ASSERT_TRUE(src == wbr_gps::kPositionSourceUBlox);
}

static void test_position_none_reports_unknown_not_a_guess()
{
    const std::string dir = make_tmpdir();
    ASSERT_TRUE(!dir.empty());
    touch(dir + "/usb-Some_Other_Vendor_Widget-if00");

    std::string src = "stale";
    const std::string got = wbr_gps::find_position_serial_in(dir.c_str(), &src);
    ASSERT_TRUE(got.empty());
    // Cleared, not left holding a previous value -- an empty source is the
    // documented "do not trust this as a survey fix".
    ASSERT_TRUE(src.empty());
}

static void run_tests()
{
    test_position_prefers_ublox_over_leo_bodnar();
    test_position_falls_back_to_leo_bodnar();
    test_position_ublox_alone_is_used();
    test_position_none_reports_unknown_not_a_guess();
    test_scan_finds_leo_bodnar();
    test_scan_is_case_insensitive();
}

TEST_MAIN
