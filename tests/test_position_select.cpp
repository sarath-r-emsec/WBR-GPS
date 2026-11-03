#include "wbr_gps/position_select.hpp"
#include "test_util.h"

using wbr_gps::PositionPick;
using wbr_gps::select_position;
using wbr_gps::SelectInputs;
using wbr_gps::kHandoverDwellMs;
using wbr_gps::kMaxUsableHdop;
using wbr_gps::kRecoverUsableHdop;

// These cases are the seven real-world situations the previous design handled
// as separate code paths, written out as the four booleans they actually are.
// The row that matters most is "attached but blind": the defect this replaced
// served a fixless survey receiver and reported no position while the GPSDO
// held a good fix, for as long as the weather lasted.

static void test_primary_with_a_fix_wins()
{
    SelectInputs in;
    in.primary_open  = true; in.primary_has_fix  = true;
    in.fallback_open = true; in.fallback_has_fix = true;
    // Both have a fix: the survey receiver is the one whose position is worth
    // recording. The GPSDO does not move.
    ASSERT_TRUE(select_position(in) == PositionPick::Primary);
}

static void test_blind_primary_falls_back_to_a_fixed_fallback()
{
    SelectInputs in;
    in.primary_open  = true; in.primary_has_fix  = false;  // attached, no fix
    in.fallback_open = true; in.fallback_has_fix = true;
    // THE REGRESSION THIS DESIGN EXISTS FOR. Observed on the bench: fifteen
    // minutes of no position with a good fix available on the other receiver.
    ASSERT_TRUE(select_position(in) == PositionPick::Fallback);
}

static void test_primary_absent_uses_the_fallback()
{
    SelectInputs in;
    in.fallback_open = true; in.fallback_has_fix = true;
    ASSERT_TRUE(select_position(in) == PositionPick::Fallback);
}

static void test_fallback_absent_uses_the_primary()
{
    SelectInputs in;
    in.primary_open = true; in.primary_has_fix = true;
    ASSERT_TRUE(select_position(in) == PositionPick::Primary);
}

static void test_primary_regaining_its_fix_takes_over_again()
{
    // Serving the fallback because the primary was blind...
    SelectInputs in;
    in.primary_open  = true; in.primary_has_fix  = false;
    in.fallback_open = true; in.fallback_has_fix = true;
    ASSERT_TRUE(select_position(in) == PositionPick::Fallback);
    // ...and once it has held sky for the dwell it is preferred once more.
    in.previous            = PositionPick::Fallback;
    in.primary_has_fix     = true;
    in.primary_usable_held_ms = kHandoverDwellMs;
    ASSERT_TRUE(select_position(in) == PositionPick::Primary);
}

static void test_neither_has_a_fix_still_names_the_primary()
{
    SelectInputs in;
    in.primary_open  = true; in.primary_has_fix  = false;
    in.fallback_open = true; in.fallback_has_fix = false;
    // has_fix will be false, so nothing is claimed about position -- but
    // naming the receiver lets a consumer tell "the survey receiver is here
    // and blind" from "there is no survey receiver".
    ASSERT_TRUE(select_position(in) == PositionPick::Primary);
}

static void test_only_a_blind_fallback_names_the_fallback()
{
    SelectInputs in;
    in.fallback_open = true; in.fallback_has_fix = false;
    ASSERT_TRUE(select_position(in) == PositionPick::Fallback);
}

static void test_nothing_attached_is_none()
{
    SelectInputs in;
    ASSERT_TRUE(select_position(in) == PositionPick::None);
}

// Selection trusts has_fix, so main() must clear a receiver's store when its
// port closes -- otherwise a dead receiver's last position could be published
// as current. Asserted here so the contract is written down, not assumed.
static void test_selection_trusts_has_fix_so_main_must_clear_closed_stores()
{
    SelectInputs in;
    in.primary_open  = false; in.primary_has_fix  = true;   // closed, stale fix
    in.fallback_open = true;  in.fallback_has_fix = true;
    ASSERT_TRUE(select_position(in) == PositionPick::Primary);
}

// select_position must not CARRY state between calls.
//
// This used to assert select_position(in) == select_position(in), which is
// satisfied by any deterministic function of its argument -- including one
// with hidden statics, as long as they happened to agree twice running. Zero
// signal. The property worth pinning is that an identical input produces an
// identical answer even after the function has been driven through other
// states in between, which a hidden latch would break.
static void test_selection_carries_no_state_between_calls()
{
    SelectInputs probe;
    probe.primary_open = true; probe.fallback_open = true;
    probe.fallback_has_fix = true;
    const PositionPick first = select_position(probe);

    // Drive it hard through every other outcome.
    SelectInputs other;
    other.primary_open = true; other.primary_has_fix = true; other.primary_hdop = 1.0;
    select_position(other);
    other.primary_hdop = 99.0; select_position(other);
    other.previous = PositionPick::Fallback; select_position(other);
    select_position(SelectInputs{});                       // the None case

    ASSERT_TRUE(select_position(probe) == first);
}

// --- the alternation a reviewer traced ------------------------------------
// With retention restored, two receivers whose fix states alternate make the
// published position swap between the vehicle's last point and the bench.
// Every row is correctly labelled and carries has_fix=false where
// appropriate, so this is the designed behaviour -- but it is deliberate, and
// pinning it here stops it being "fixed" later by someone who reads the
// symptom as a bug. NOTE: this exercises the raw table with `previous` left
// at None. In the daemon `previous` is threaded through, and the dwell damps
// exactly this alternation -- see
// test_hysteresis_applies_only_to_the_switch_back. The protection for a consumer is has_fix plus
// position_source, never lat/lon alone.
static void test_alternating_fix_states_alternate_the_source()
{
    SelectInputs in;
    in.primary_open = true; in.fallback_open = true;

    // Primary sees sky: it wins.
    in.primary_has_fix = true;  in.fallback_has_fix = true;
    ASSERT_TRUE(select_position(in) == PositionPick::Primary);

    // Primary goes blind on a single GGA -- no staleness delay -- so the
    // fallback's live fix takes over immediately.
    in.primary_has_fix = false;
    ASSERT_TRUE(select_position(in) == PositionPick::Fallback);

    // Both blind: the primary is still named, and publishes ITS retained
    // point. That is the backward-in-time jump the reviewer described; it is
    // safe only because has_fix is false and the label is the primary's.
    in.fallback_has_fix = false;
    ASSERT_TRUE(select_position(in) == PositionPick::Primary);

    // Fallback alone regains: back to the bench point, correctly labelled.
    in.fallback_has_fix = true;
    ASSERT_TRUE(select_position(in) == PositionPick::Fallback);
}

// HYSTERESIS APPLIES TO THE SWITCH BACK ONLY.
//
// This test used to assert the opposite -- "no hysteresis by design" -- and
// that was a real defect rather than a property worth keeping: has_fix flips
// at the GGA rate, so under canopy position_source oscillated once a second.
// Both receivers ride in the same vehicle, so the coordinates barely move
// across a handover; what the flapping destroys is the LABEL, and
// gps_types.hpp tells consumers to refuse rows that are not the survey
// receiver's. Half a survey, discarded at random, with nothing in the data to
// explain it.
static void test_hysteresis_applies_only_to_the_switch_back()
{
    SelectInputs a;
    a.primary_open = true; a.fallback_open = true; a.fallback_has_fix = true;

    // Losing the primary hands over AT ONCE: something must supply a position.
    a.previous = PositionPick::Primary;
    a.primary_has_fix = false;
    ASSERT_TRUE(select_position(a) == PositionPick::Fallback);

    // Getting it back does NOT, until it has held the fix for the dwell.
    a.previous = PositionPick::Fallback;
    a.primary_has_fix = true;
    a.primary_usable_held_ms = kHandoverDwellMs / 2;
    ASSERT_TRUE(select_position(a) == PositionPick::Fallback);

    a.primary_usable_held_ms = kHandoverDwellMs;
    ASSERT_TRUE(select_position(a) == PositionPick::Primary);
}

// The dwell must never leave us without a position. If the fallback has no
// fix of its own there is nothing to wait on, so the primary is taken the
// instant it has one however briefly it has held it.
static void test_dwell_never_costs_a_position()
{
    SelectInputs a;
    a.primary_open  = true; a.primary_has_fix  = true;
    a.fallback_open = true; a.fallback_has_fix = false;
    a.previous      = PositionPick::Fallback;
    a.primary_usable_held_ms = 0;
    ASSERT_TRUE(select_position(a) == PositionPick::Primary);
}

// A fix with absurd geometry must not beat a clean one from the other
// receiver purely because it came from the preferred receiver -- which was
// the wrong call exactly under the marginal sky this design exists for.
static void test_poor_geometry_does_not_win_over_a_clean_fallback()
{
    SelectInputs a;
    a.primary_open  = true; a.primary_has_fix  = true;
    a.fallback_open = true; a.fallback_has_fix = true;
    a.primary_hdop  = kMaxUsableHdop + 10.0;
    ASSERT_TRUE(select_position(a) == PositionPick::Fallback);

    // At the threshold it is still preferred: the bar rejects useless fixes,
    // not merely mediocre ones.
    a.primary_hdop = kMaxUsableHdop;
    ASSERT_TRUE(select_position(a) == PositionPick::Primary);
}

// ...but a poor fix still beats NO fix. We only declined to prefer it.
static void test_poor_geometry_still_beats_no_fallback_fix()
{
    SelectInputs a;
    a.primary_open  = true; a.primary_has_fix  = true;
    a.fallback_open = true; a.fallback_has_fix = false;
    a.primary_hdop  = kMaxUsableHdop + 100.0;
    ASSERT_TRUE(select_position(a) == PositionPick::Primary);
}

// An HDOP of 0 means the receiver reported none. That is not evidence of a
// bad fix and must not be read as one -- every GGA without an HDOP field
// would otherwise lose the primary.
static void test_unreported_hdop_is_not_treated_as_poor()
{
    SelectInputs a;
    a.primary_open  = true; a.primary_has_fix  = true;
    a.fallback_open = true; a.fallback_has_fix = true;
    a.primary_hdop  = 0.0;
    ASSERT_TRUE(select_position(a) == PositionPick::Primary);
}


// PIN THE CALIBRATION ITSELF.
//
// Every threshold assertion in this file used to be written RELATIVE to the
// constant under test -- kMaxUsableHdop + 10.0, kHandoverDwellMs / 2 -- so the
// test scaled with the constant and the value was a free variable.
// Independent mutation testing demonstrated it: kMaxUsableHdop = 1e9 and
// kHandoverDwellMs = 2 each passed the whole suite green, with the protection
// they exist for silently disabled.
//
// These are calibration decisions, not arbitrary numbers. Changing one should
// require changing this line too, deliberately, in the same commit.
static void test_thresholds_are_calibrated_as_documented()
{
    ASSERT_TRUE(kMaxUsableHdop     == 20.0);
    ASSERT_TRUE(kRecoverUsableHdop == 15.0);
    ASSERT_TRUE(kHandoverDwellMs   == 5000);
    // Recovery must be STRICTER than the drop, or there is no hysteresis.
    ASSERT_TRUE(kRecoverUsableHdop < kMaxUsableHdop);
}

// The flapping itself, at absolute values either side of the boundary.
static void test_hdop_wandering_the_boundary_does_not_flap()
{
    SelectInputs a;
    a.primary_open = true;  a.primary_has_fix  = true;
    a.fallback_open = true; a.fallback_has_fix = true;
    a.primary_usable_held_ms = 60000;        // held a fix throughout
    a.previous = PositionPick::Primary;

    a.primary_hdop = 19.9; ASSERT_TRUE(select_position(a) == PositionPick::Primary);
    a.previous = PositionPick::Primary;
    a.primary_hdop = 20.3; ASSERT_TRUE(select_position(a) == PositionPick::Fallback);
    // Back under the DROP threshold, but not under the RECOVER one: it stays.
    a.previous = PositionPick::Fallback;
    a.primary_hdop = 19.8; ASSERT_TRUE(select_position(a) == PositionPick::Fallback);
    a.previous = PositionPick::Fallback;
    a.primary_hdop = 16.0; ASSERT_TRUE(select_position(a) == PositionPick::Fallback);
    // Genuinely good again: taken back.
    a.previous = PositionPick::Fallback;
    a.primary_hdop = 14.0; ASSERT_TRUE(select_position(a) == PositionPick::Primary);
}

// Absolute values, so the test cannot scale with the constant.
static void test_poor_geometry_rejected_at_absolute_values()
{
    SelectInputs a;
    a.primary_open = true;  a.primary_has_fix  = true;
    a.fallback_open = true; a.fallback_has_fix = true;
    a.previous = PositionPick::Primary;

    a.primary_hdop = 50.0;  ASSERT_TRUE(select_position(a) == PositionPick::Fallback);
    a.primary_hdop = 21.0;  ASSERT_TRUE(select_position(a) == PositionPick::Fallback);
    a.primary_hdop = 20.0;  ASSERT_TRUE(select_position(a) == PositionPick::Primary);
    a.primary_hdop = 2.5;   ASSERT_TRUE(select_position(a) == PositionPick::Primary);
}

// Likewise the dwell, in absolute milliseconds.
static void test_dwell_measured_in_absolute_milliseconds()
{
    SelectInputs a;
    a.primary_open = true;  a.primary_has_fix  = true;
    a.fallback_open = true; a.fallback_has_fix = true;
    a.previous = PositionPick::Fallback;
    a.primary_hdop = 1.0;

    a.primary_usable_held_ms = 0;    ASSERT_TRUE(select_position(a) == PositionPick::Fallback);
    a.primary_usable_held_ms = 100;  ASSERT_TRUE(select_position(a) == PositionPick::Fallback);
    a.primary_usable_held_ms = 4999; ASSERT_TRUE(select_position(a) == PositionPick::Fallback);
    a.primary_usable_held_ms = 5000; ASSERT_TRUE(select_position(a) == PositionPick::Primary);
}

// THE RETAINED-POSITION PREFERENCE, WHICH NOTHING COVERED.
//
// Every other no-fix test in THIS file leaves both has_retained_position flags
// false, so deleting the two lines in position_select.cpp that read them left
// this file green. Not the whole suite: review measured that two_receivers
// catches it too, at the integration level (position_source and the retained
// latitude). These tests are worth having because they localise the failure to
// select_position instead of to a daemon test, not because nothing covered it.
//
// It matters because publish() moves the position WITH the label: naming a
// receiver that has never fixed publishes its all-zero store and destroys the
// other one's retained position -- 0,0 in the flat compatibility fields
// WBR-GSM reads, fix_age_ms -1 claiming no fix was ever held, last_known null.
static void test_no_fix_prefers_the_receiver_holding_a_position()
{
    SelectInputs in;
    in.primary_open  = true; in.primary_has_fix  = false;
    in.fallback_open = true; in.fallback_has_fix = false;
    in.fallback_has_retained_position = true;   // only the fallback has one
    // Bare primary-first would publish the primary's empty store over it.
    ASSERT_TRUE(select_position(in) == PositionPick::Fallback);
}

// ...but the preference must not INVERT the primary-first rule: between two
// receivers that both hold a position, the primary still wins.
static void test_no_fix_keeps_primary_first_when_both_hold_a_position()
{
    SelectInputs in;
    in.primary_open  = true; in.primary_has_fix  = false;
    in.fallback_open = true; in.fallback_has_fix = false;
    in.primary_has_retained_position  = true;
    in.fallback_has_retained_position = true;
    ASSERT_TRUE(select_position(in) == PositionPick::Primary);
}

static void run_tests()
{
    test_no_fix_prefers_the_receiver_holding_a_position();
    test_no_fix_keeps_primary_first_when_both_hold_a_position();
    test_alternating_fix_states_alternate_the_source();
    test_hysteresis_applies_only_to_the_switch_back();
    test_dwell_never_costs_a_position();
    test_poor_geometry_does_not_win_over_a_clean_fallback();
    test_poor_geometry_still_beats_no_fallback_fix();
    test_unreported_hdop_is_not_treated_as_poor();
    test_thresholds_are_calibrated_as_documented();
    test_hdop_wandering_the_boundary_does_not_flap();
    test_poor_geometry_rejected_at_absolute_values();
    test_dwell_measured_in_absolute_milliseconds();
    test_primary_with_a_fix_wins();
    test_blind_primary_falls_back_to_a_fixed_fallback();
    test_primary_absent_uses_the_fallback();
    test_fallback_absent_uses_the_primary();
    test_primary_regaining_its_fix_takes_over_again();
    test_neither_has_a_fix_still_names_the_primary();
    test_only_a_blind_fallback_names_the_fallback();
    test_nothing_attached_is_none();
    test_selection_trusts_has_fix_so_main_must_clear_closed_stores();
    test_selection_carries_no_state_between_calls();
}

TEST_MAIN
