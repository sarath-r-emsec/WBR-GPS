#include "wbr_gps/position_select.hpp"

namespace wbr_gps {

PositionPick select_position(const SelectInputs& in)
{
    // A fix beats no fix, whichever receiver holds it. This is the line the
    // previous design could not express, and the reason a blind survey
    // receiver used to silence a perfectly good GPSDO.
    if (in.primary_has_fix)  return PositionPick::Primary;
    if (in.fallback_has_fix) return PositionPick::Fallback;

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
