#include "wbr_gps/handover.hpp"
#include "wbr_gps/gps_types.hpp"
#include "test_util.h"

#include <string>

using wbr_gps::decide_handover;
using wbr_gps::HandoverAction;
using wbr_gps::HandoverDecision;
using wbr_gps::HandoverInputs;

static const char* kUblox = "/dev/serial/by-id/usb-u-blox_GNSS_receiver-if00";
static const char* kLbe   = "/dev/serial/by-id/usb-Leo_Bodnar_LBE-1421-if00";
static const char* kOther = "/dev/serial/by-id/usb-some_other_receiver-if00";

// The common case: serving the bench GPSDO, with the survey receiver attached
// and preferred, nothing probed yet.
static HandoverInputs serving_lbe_with_ublox_attached()
{
    HandoverInputs in;
    in.serial_open = true;
    in.serial_path = kLbe;
    in.want_path   = kUblox;
    in.want_src    = wbr_gps::kPositionSourceUBlox;
    return in;
}

static void test_candidate_appearing_opens_a_probe_not_a_switch()
{
    const HandoverDecision d = decide_handover(serving_lbe_with_ublox_attached());
    // NOT a switch. Switching on presence alone is the 63-second blackout
    // measured on real hardware.
    ASSERT_TRUE(d.action == HandoverAction::OpenProbe);
    ASSERT_STREQ(d.target_path, kUblox);
    ASSERT_STREQ(d.target_src, wbr_gps::kPositionSourceUBlox);
}

static void test_probe_without_a_fix_does_not_promote()
{
    HandoverInputs in = serving_lbe_with_ublox_attached();
    in.probe_open    = true;
    in.probe_path    = kUblox;
    in.probe_has_fix = false;

    // The whole point: the incumbent keeps serving until the candidate proves
    // it can produce a position of its own.
    ASSERT_TRUE(decide_handover(in).action == HandoverAction::None);
}

static void test_probe_with_a_fix_promotes()
{
    HandoverInputs in = serving_lbe_with_ublox_attached();
    in.probe_open    = true;
    in.probe_path    = kUblox;
    in.probe_has_fix = true;

    const HandoverDecision d = decide_handover(in);
    ASSERT_TRUE(d.action == HandoverAction::PromoteProbe);
    ASSERT_STREQ(d.target_path, kUblox);
    ASSERT_STREQ(d.target_src, wbr_gps::kPositionSourceUBlox);
}

// Reviewer-traced regression. Gating promotion on holding an incumbent meant a
// warm, already-fixed candidate was discarded the moment the incumbent hung up
// -- and the same receiver then reopened cold, to wait for a fix it already had.
static void test_fixed_probe_promotes_even_with_no_incumbent()
{
    HandoverInputs in;
    in.serial_open   = false;          // incumbent just hung up
    in.probe_open    = true;
    in.probe_path    = kUblox;
    in.probe_has_fix = true;
    in.want_path     = kUblox;
    in.want_src      = wbr_gps::kPositionSourceUBlox;

    const HandoverDecision d = decide_handover(in);
    ASSERT_TRUE(d.action == HandoverAction::PromoteProbe);
    ASSERT_STREQ(d.target_src, wbr_gps::kPositionSourceUBlox);
}

static void test_no_incumbent_and_unfixed_probe_releases_the_port()
{
    HandoverInputs in;
    in.serial_open   = false;
    in.probe_open    = true;
    in.probe_path    = kUblox;
    in.probe_has_fix = false;
    in.want_path     = kUblox;
    in.want_src      = wbr_gps::kPositionSourceUBlox;

    // Nothing is being served, so probing buys nothing, and holding the port
    // only denies it to the reopen path that would take it directly.
    ASSERT_TRUE(decide_handover(in).action == HandoverAction::CloseProbe);
}

static void test_already_serving_the_preferred_receiver_closes_any_probe()
{
    HandoverInputs in;
    in.serial_open = true;
    in.serial_path = kUblox;
    in.want_path   = kUblox;
    in.want_src    = wbr_gps::kPositionSourceUBlox;
    in.probe_open  = true;
    in.probe_path  = kLbe;

    ASSERT_TRUE(decide_handover(in).action == HandoverAction::CloseProbe);
}

static void test_already_serving_preferred_with_no_probe_is_a_no_op()
{
    HandoverInputs in;
    in.serial_open = true;
    in.serial_path = kUblox;
    in.want_path   = kUblox;
    in.want_src    = wbr_gps::kPositionSourceUBlox;

    ASSERT_TRUE(decide_handover(in).action == HandoverAction::None);
}

static void test_candidate_changing_reopens_on_the_new_one()
{
    HandoverInputs in = serving_lbe_with_ublox_attached();
    in.probe_open = true;
    in.probe_path = kOther;

    const HandoverDecision d = decide_handover(in);
    ASSERT_TRUE(d.action == HandoverAction::OpenProbe);
    ASSERT_STREQ(d.target_path, kUblox);
}

// A candidate holding a fix but no longer the preferred device must be
// released, never promoted: otherwise a receiver that was swapped out could be
// promoted on the strength of a fix from different hardware.
static void test_fixed_probe_that_is_no_longer_preferred_is_not_promoted()
{
    HandoverInputs in;
    in.serial_open   = true;
    in.serial_path   = kLbe;
    in.probe_open    = true;
    in.probe_path    = kOther;
    in.probe_has_fix = true;
    in.want_path     = kUblox;         // preference moved elsewhere
    in.want_src      = wbr_gps::kPositionSourceUBlox;

    const HandoverDecision d = decide_handover(in);
    ASSERT_TRUE(d.action != HandoverAction::PromoteProbe);
    ASSERT_TRUE(d.action == HandoverAction::OpenProbe);
    ASSERT_STREQ(d.target_path, kUblox);
}

static void test_nothing_attached_closes_any_probe()
{
    HandoverInputs in;
    in.serial_open = true;
    in.serial_path = kLbe;
    in.probe_open  = true;
    in.probe_path  = kUblox;
    // want_path left empty: the by-id scan found nothing.

    ASSERT_TRUE(decide_handover(in).action == HandoverAction::CloseProbe);
}

static void test_pinned_serial_never_probes()
{
    HandoverInputs in = serving_lbe_with_ublox_attached();
    in.serial_pinned = true;

    // --serial is an instruction, not a preference. Even with a better
    // receiver attached, the daemon must not go looking for one.
    ASSERT_TRUE(decide_handover(in).action == HandoverAction::None);
}

static void test_pinned_serial_releases_a_leftover_probe()
{
    HandoverInputs in = serving_lbe_with_ublox_attached();
    in.serial_pinned = true;
    in.probe_open    = true;
    in.probe_path    = kUblox;
    in.probe_has_fix = true;           // even with a fix: pinned means pinned

    ASSERT_TRUE(decide_handover(in).action == HandoverAction::CloseProbe);
}

static void test_decision_is_pure()
{
    const HandoverInputs   in = serving_lbe_with_ublox_attached();
    const HandoverDecision a  = decide_handover(in);
    const HandoverDecision b  = decide_handover(in);
    ASSERT_TRUE(a.action == b.action);
    ASSERT_STREQ(a.target_path, b.target_path);
}

static void test_reason_is_never_null()
{
    // main() hands reason straight to fprintf("%s"); a null there would be
    // undefined behaviour in a logging path, which is a poor place for it.
    HandoverInputs in;
    ASSERT_TRUE(decide_handover(in).reason != nullptr);              // all-default
    ASSERT_TRUE(decide_handover(serving_lbe_with_ublox_attached()).reason != nullptr);
}

static void run_tests()
{
    test_candidate_appearing_opens_a_probe_not_a_switch();
    test_probe_without_a_fix_does_not_promote();
    test_probe_with_a_fix_promotes();
    test_fixed_probe_promotes_even_with_no_incumbent();
    test_no_incumbent_and_unfixed_probe_releases_the_port();
    test_already_serving_the_preferred_receiver_closes_any_probe();
    test_already_serving_preferred_with_no_probe_is_a_no_op();
    test_candidate_changing_reopens_on_the_new_one();
    test_fixed_probe_that_is_no_longer_preferred_is_not_promoted();
    test_nothing_attached_closes_any_probe();
    test_pinned_serial_never_probes();
    test_pinned_serial_releases_a_leftover_probe();
    test_decision_is_pure();
    test_reason_is_never_null();
}

TEST_MAIN
