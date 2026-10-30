#include "wbr_gps/position_select.hpp"

namespace wbr_gps {

PositionPick select_position(const SelectInputs& in)
{
    // A fix beats no fix, whichever receiver holds it. This is the line the
    // previous design could not express, and the reason a blind survey
    // receiver used to silence a perfectly good GPSDO.
    //
    // "Usable" rather than merely present: an HDOP of 0 means the receiver
    // reported none, which is not evidence of a bad fix and must not reject
    // it.
    // Hysteresis on the threshold itself: lenient to KEEP the primary, strict
    // to take it BACK. One threshold flapped on every sentence when the HDOP
    // wandered across it.
    const double limit = (in.previous == PositionPick::Fallback)
                       ? kRecoverUsableHdop
                       : kMaxUsableHdop;
    const bool primary_usable =
        in.primary_has_fix &&
        (in.primary_hdop <= 0.0 || in.primary_hdop <= limit);

    if (primary_usable) {
        // Hold off switching back until the primary has settled -- but only
        // while the fallback is actually supplying a fix. If it is not, there
        // is nothing to wait on and nothing to lose by taking the primary now.
        const bool settling = in.previous == PositionPick::Fallback &&
                              in.fallback_has_fix &&
                              in.primary_fix_held_ms < kHandoverDwellMs;
        return settling ? PositionPick::Fallback : PositionPick::Primary;
    }

    if (in.fallback_has_fix) return PositionPick::Fallback;

    // A poor fix still beats no fix at all: we only declined to PREFER it.
    if (in.primary_has_fix) return PositionPick::Primary;

    // No fix anywhere. Still name an attached receiver rather than reporting
    // nothing: "the survey receiver is here and has no fix" and "there is no
    // survey receiver" are different facts, and a consumer deciding whether to
    // wait or to give up needs to tell them apart. has_fix is false either
    // way, so nothing is being claimed about position.
    if (in.primary_open)  return PositionPick::Primary;
    if (in.fallback_open) return PositionPick::Fallback;

    return PositionPick::None;
}

} // namespace wbr_gps
