#include "wbr_gps/device_presence.hpp"
#include "wbr_gps/gps_types.hpp"
#include "test_util.h"

#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include <sys/stat.h>
#include <dirent.h>
#include <unistd.h>

// Every make_tmpdir() needs a matching removal. Six of the eight call sites
// had none, so each run of this test left six directories in /tmp -- measured
// at 394 of them on a development machine. Harmless individually, and exactly
// the kind of thing that makes /tmp unusable over months.
static void remove_tmpdir(const std::string& d)
{
    if (d.empty()) return;
    DIR* dir = ::opendir(d.c_str());
    if (dir != nullptr) {
        struct dirent* e;
        while ((e = ::readdir(dir)) != nullptr) {
            const std::string n = e->d_name;
            if (n == "." || n == "..") continue;
            ::unlink((d + "/" + n).c_str());
        }
        ::closedir(dir);
    }
    ::rmdir(d.c_str());
}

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
    remove_tmpdir(dir);
}

static void test_scan_is_case_insensitive()
{
    const std::string dir = make_tmpdir();
    ASSERT_TRUE(!dir.empty());
    touch(dir + "/usb-leo_bodnar_lowercase-if00");
    const std::string found = wbr_gps::scan_by_id_for(dir.c_str(), "Leo_Bodnar");
    ASSERT_TRUE(!found.empty());
    unlink((dir + "/usb-leo_bodnar_lowercase-if00").c_str());
    remove_tmpdir(dir);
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
    remove_tmpdir(dir);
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
    remove_tmpdir(dir);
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
    remove_tmpdir(dir);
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
    remove_tmpdir(dir);
}

// --- scan failure must be distinguishable from an empty directory ----------
// Both used to return "" and the caller could not tell them apart, so a
// transient opendir() failure looked exactly like "the device was unplugged"
// and tore down healthy attached receivers. The opposite mistake is just as
// bad: treating a permanent absence as transient means the daemon never
// opens anything. main() needs both answers to tell them apart.

static void test_unreadable_directory_reports_failure_not_emptiness()
{
    std::vector<std::string> out;
    const bool ok = wbr_gps::list_by_id_in("/nonexistent/wbrgps/by-id", out);
    ASSERT_FALSE(ok);                 // "I could not look"
    ASSERT_TRUE(out.empty());
}

static void test_empty_directory_reports_success_and_nothing_attached()
{
    const std::string dir = make_tmpdir();
    ASSERT_TRUE(!dir.empty());
    std::vector<std::string> out;
    const bool ok = wbr_gps::list_by_id_in(dir.c_str(), out);
    ASSERT_TRUE(ok);                  // "I looked, and nothing is there"
    ASSERT_TRUE(out.empty());
    remove_tmpdir(dir);
}

static void test_listing_then_matching_finds_each_receiver()
{
    const std::string dir = make_tmpdir();
    ASSERT_TRUE(!dir.empty());
    touch(dir + "/usb-Leo_Bodnar_Electronics_LBE-1421_GPSDO-if00");
    touch(dir + "/usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if00");
    touch(dir + "/usb-Some_Other_Vendor_Widget-if00");

    std::vector<std::string> out;
    ASSERT_TRUE(wbr_gps::list_by_id_in(dir.c_str(), out));
    ASSERT_TRUE(out.size() == 3);
    // One listing, both receivers derived from it -- three separate scans
    // could disagree within a single tick.
    ASSERT_TRUE(wbr_gps::match_in_listing(out, "u-blox").find("u-blox") != std::string::npos);
    ASSERT_TRUE(wbr_gps::match_in_listing(out, "Leo_Bodnar").find("Leo_Bodnar") != std::string::npos);
    ASSERT_TRUE(wbr_gps::match_in_listing(out, "Garmin").empty());
    remove_tmpdir(dir);
}

static void test_match_is_deterministic_not_readdir_order()
{
    // Two entries for one composite device: a first-encountered rule makes the
    // chosen path depend on filesystem order, which the caller reads as "the
    // device changed" and churns a port every tick.
    std::vector<std::string> a = {"/d/usb-u-blox_X-if02", "/d/usb-u-blox_X-if00"};
    std::vector<std::string> b = {"/d/usb-u-blox_X-if00", "/d/usb-u-blox_X-if02"};
    ASSERT_STREQ(wbr_gps::match_in_listing(a, "u-blox"),
                 wbr_gps::match_in_listing(b, "u-blox"));
}

// THE TIE-BREAK DIRECTION, which determinism alone does not pin.
//
// match_in_listing documents "lexicographically smallest", and
// test_match_is_deterministic_not_readdir_order compares the function against
// itself on two orderings -- which a REVERSED total order satisfies perfectly.
// Mutating `e < result` to `e > result` left device_presence, receiver_paths
// and two_receivers all passing, because every other test has exactly one
// candidate per needle so min == max. A composite u-blox presenting -if00 and
// -if02 is two candidates, and picking -if02 deterministically opens the wrong
// interface every time.
static void test_match_picks_the_lexicographically_smallest_candidate()
{
    const std::vector<std::string> entries = {
        "usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if02",
        "usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if00",
        "usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if01",
    };
    const std::string got = wbr_gps::match_in_listing(entries, "u-blox");
    ASSERT_TRUE(got == "usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if00");

    // Same set, reversed input order: the answer must not move.
    const std::vector<std::string> reversed(entries.rbegin(), entries.rend());
    ASSERT_TRUE(wbr_gps::match_in_listing(reversed, "u-blox") == got);
}

static void run_tests()
{
    test_unreadable_directory_reports_failure_not_emptiness();
    test_empty_directory_reports_success_and_nothing_attached();
    test_listing_then_matching_finds_each_receiver();
    test_match_is_deterministic_not_readdir_order();
    test_position_prefers_ublox_over_leo_bodnar();
    test_position_falls_back_to_leo_bodnar();
    test_position_ublox_alone_is_used();
    test_position_none_reports_unknown_not_a_guess();
    test_scan_finds_leo_bodnar();
    test_scan_is_case_insensitive();
    test_match_picks_the_lexicographically_smallest_candidate();
}

TEST_MAIN
