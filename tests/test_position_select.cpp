#include "wbr_gps/position_select.hpp"
#include "test_util.h"

using wbr_gps::PositionPick;
using wbr_gps::select_position;
using wbr_gps::SelectInputs;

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
    // ...and the instant it sees sky again it is preferred once more. No
    // event, no handover, no warm-up: the rule simply re-evaluates.
    in.primary_has_fix = true;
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

static void test_selection_is_pure()
{
    SelectInputs in;
    in.primary_open = true; in.fallback_open = true; in.fallback_has_fix = true;
    ASSERT_TRUE(select_position(in) == select_position(in));
}

// --- the alternation a reviewer traced ------------------------------------
// With retention restored, two receivers whose fix states alternate make the
// published position swap between the vehicle's last point and the bench.
// Every row is correctly labelled and carries has_fix=false where
// appropriate, so this is the designed behaviour -- but it is deliberate, and
// pinning it here stops it being "fixed" later by someone who reads the
// symptom as a bug. The protection for a consumer is has_fix plus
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

// No hysteresis by design: there is no "prefer the one I was already using"
// input, so selection is a pure function of the current fix states. Recorded
// so the absence is a known property rather than an oversight.
static void test_selection_has_no_hysteresis()
{
    SelectInputs a;
    a.primary_open = true; a.fallback_open = true; a.fallback_has_fix = true;
    const PositionPick first = select_position(a);
    a.primary_has_fix = true;
    const PositionPick second = select_position(a);
    a.primary_has_fix = false;
    const PositionPick third = select_position(a);
    ASSERT_TRUE(first == PositionPick::Fallback);
    ASSERT_TRUE(second == PositionPick::Primary);
    ASSERT_TRUE(third == first);          // returns, no stickiness
}

static void run_tests()
{
    test_alternating_fix_states_alternate_the_source();
    test_selection_has_no_hysteresis();
    test_primary_with_a_fix_wins();
    test_blind_primary_falls_back_to_a_fixed_fallback();
    test_primary_absent_uses_the_fallback();
    test_fallback_absent_uses_the_primary();
    test_primary_regaining_its_fix_takes_over_again();
    test_neither_has_a_fix_still_names_the_primary();
    test_only_a_blind_fallback_names_the_fallback();
    test_nothing_attached_is_none();
    test_selection_trusts_has_fix_so_main_must_clear_closed_stores();
    test_selection_is_pure();
}

TEST_MAIN
