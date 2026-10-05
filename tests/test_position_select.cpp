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

static void run_tests()
{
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
