// Which path each receiver slot opens, and what it gets called.
//
// This logic lived inline in main()'s periodic block until it was extracted.
// Every rule in it was put there by a defect -- several found by review
// rather than by a test, because nothing could reach them without running the
// daemon against real /dev entries. That is what these cases are for.

#include "wbr_gps/receiver_paths.hpp"
#include "wbr_gps/gps_types.hpp"
#include "test_util.h"

#include <string>
#include <vector>

using wbr_gps::ReceiverPaths;
using wbr_gps::resolve_receiver_paths;

static const char* kUblox =
    "/dev/serial/by-id/usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if00";
static const char* kLbe =
    "/dev/serial/by-id/"
    "usb-Leo_Bodnar_Electronics_LBE-1421_GPSDO_Locked_Clock_Source_0C7BB81010E5-if00";

static bool hint_is(const char* h, const char* want)
{
    return h != nullptr && std::string(h) == want;
}

static void test_both_receivers_resolve_to_their_own_slots()
{
    const std::vector<std::string> by_id = { kUblox, kLbe };
    const ReceiverPaths p = resolve_receiver_paths(by_id, true, "", true);
    ASSERT_TRUE(p.paths_known);
    ASSERT_TRUE(p.primary_path  == kUblox);
    ASSERT_TRUE(p.fallback_path == kLbe);
    ASSERT_TRUE(hint_is(p.primary_src_hint,  wbr_gps::kPositionSourceUBlox));
    ASSERT_TRUE(hint_is(p.fallback_src_hint, wbr_gps::kPositionSourceLeoBodnar));
}

static void test_one_receiver_leaves_the_other_slot_empty()
{
    {
        const ReceiverPaths p = resolve_receiver_paths({ kUblox }, true, "", true);
        ASSERT_TRUE(p.primary_path == kUblox);
        ASSERT_TRUE(p.fallback_path.empty());
    }
    {
        const ReceiverPaths p = resolve_receiver_paths({ kLbe }, true, "", true);
        ASSERT_TRUE(p.primary_path.empty());
        ASSERT_TRUE(p.fallback_path == kLbe);
    }
}

// AN EMPTY by-id DIRECTORY IS NOT "NO RECEIVER".
//
// A device without ID_SERIAL, a container, or an image without the by-id udev
// rules gives an empty listing while /dev/gpsdo works perfectly. The
// single-receiver daemon fell back to the compiled-in path here; losing that
// in the rewrite meant the daemon opened nothing and published nothing on
// such a machine, forever.
static void test_empty_listing_still_tries_the_compiled_in_path()
{
    const ReceiverPaths p = resolve_receiver_paths({}, true, "", false);
    ASSERT_TRUE(p.paths_known);
    ASSERT_TRUE(p.fallback_path == wbr_gps::kDefaultSerialPath);
}

// ...AND IT BELONGS IN THE FALLBACK SLOT.
//
// kDefaultSerialPath is /dev/gpsdo, the LEO BODNAR's udev symlink. An earlier
// version put it in the primary slot, which would have published the GPSDO's
// position labelled as the survey receiver's -- exactly the row
// position_source exists to let a consumer reject. The identity cannot be
// confirmed without by-id either, so the hint must stay empty rather than
// claim lbe-1421.
static void test_the_compiled_in_path_is_never_the_survey_slot()
{
    const ReceiverPaths p = resolve_receiver_paths({}, true, "", false);
    ASSERT_TRUE(p.primary_path.empty());
    ASSERT_TRUE(p.fallback_path == wbr_gps::kDefaultSerialPath);
    ASSERT_TRUE(p.fallback_src_hint != nullptr);
    ASSERT_TRUE(std::string(p.fallback_src_hint).empty());   // unknown, not guessed
}

// A FAILED SCAN IS AMBIGUOUS, and the two readings need opposite responses.
// Holding a receiver, treat it as a transient blip and change nothing --
// tearing down an attached receiver because a directory would not open is the
// bug review found.
static void test_a_failed_scan_while_holding_changes_nothing()
{
    const ReceiverPaths p = resolve_receiver_paths({}, false, "", true);
    ASSERT_TRUE(!p.paths_known);          // caller must not act on these
    ASSERT_TRUE(p.primary_path.empty());
    ASSERT_TRUE(p.fallback_path.empty());
}

// Holding nothing, there is no healthy state to protect, so the compiled-in
// path is worth trying. Gating that behind a successful scan reintroduced the
// "opens nothing forever" bug in a new form.
static void test_a_failed_scan_while_holding_nothing_tries_the_default()
{
    const ReceiverPaths p = resolve_receiver_paths({}, false, "", false);
    ASSERT_TRUE(p.paths_known);
    ASSERT_TRUE(p.fallback_path == wbr_gps::kDefaultSerialPath);
}

// --serial pins ONE device and says nothing about which it is, so it goes in
// the primary slot with the hint that means "classify this at open" -- not a
// guessed name, and not a second port.
static void test_pinned_serial_is_one_unclassified_receiver()
{
    const ReceiverPaths p =
        resolve_receiver_paths({ kUblox, kLbe }, true, "/dev/ttyACM3", true);
    ASSERT_TRUE(p.paths_known);
    ASSERT_TRUE(p.primary_path == "/dev/ttyACM3");
    ASSERT_TRUE(p.primary_src_hint == nullptr);   // classify, do not assume
    ASSERT_TRUE(p.fallback_path.empty());         // exactly one receiver
}

// A pin wins over whatever by-id says, including an empty listing: an
// explicit path is an instruction, not a preference.
static void test_pinned_serial_ignores_the_listing_entirely()
{
    const ReceiverPaths p = resolve_receiver_paths({}, false, "/dev/ttyACM3", false);
    ASSERT_TRUE(p.primary_path == "/dev/ttyACM3");
    ASSERT_TRUE(p.fallback_path.empty());
    ASSERT_TRUE(p.paths_known);
}

static void run_tests()
{
    test_both_receivers_resolve_to_their_own_slots();
    test_one_receiver_leaves_the_other_slot_empty();
    test_empty_listing_still_tries_the_compiled_in_path();
    test_the_compiled_in_path_is_never_the_survey_slot();
    test_a_failed_scan_while_holding_changes_nothing();
    test_a_failed_scan_while_holding_nothing_tries_the_default();
    test_pinned_serial_is_one_unclassified_receiver();
    test_pinned_serial_ignores_the_listing_entirely();
}

TEST_MAIN
