#include "wbr_gps/handover.hpp"

namespace wbr_gps {

HandoverDecision decide_handover(const HandoverInputs& in)
{
    HandoverDecision d;

    // --serial pins the device. That is an instruction, not a preference, and
    // must not be second-guessed -- so there is nothing to hand over to, and
    // any probe left from an earlier auto-discovery run is released.
    if (in.serial_pinned) {
        if (in.probe_open) {
            d.action = HandoverAction::CloseProbe;
            d.reason = "--serial pins the device";
        }
        return d;
    }

    const bool probing_the_right_device =
        in.probe_open && !in.want_path.empty() && in.probe_path == in.want_path;

    // PROMOTION COMES FIRST, and deliberately does NOT require an incumbent.
    //
    // An earlier version gated the whole block on holding one. A reviewer
    // traced the consequence: if the incumbent hung up while a candidate was
    // open and already fixed, the candidate was discarded as "no incumbent to
    // hand over from" and the same receiver was then reopened cold -- throwing
    // away a verified fix in order to go and wait for another one. The
    // candidate's value never depended on an incumbent existing.
    if (probing_the_right_device && in.probe_has_fix) {
        d.action      = HandoverAction::PromoteProbe;
        d.target_path = in.probe_path;
        d.target_src  = in.want_src;
        d.reason      = "candidate has a fix of its own";
        return d;
    }

    // Nothing preferred is attached, or we already serve the preferred one.
    if (in.want_path.empty() ||
        (in.serial_open && in.want_path == in.serial_path)) {
        if (in.probe_open) {
            d.action = HandoverAction::CloseProbe;
            d.reason = in.want_path.empty()
                           ? "no candidate attached"
                           : "already serving the preferred receiver";
        }
        return d;
    }

    // No incumbent and no fixed candidate: the reopen path rediscovers and
    // takes the preferred receiver directly, so probing adds nothing. Holding
    // the port open here would only deny it to that reopen.
    if (!in.serial_open) {
        if (in.probe_open) {
            d.action = HandoverAction::CloseProbe;
            d.reason = "no incumbent: reopen takes the preferred receiver directly";
        }
        return d;
    }

    // A candidate worth evaluating, and either nothing open or the wrong one.
    if (!probing_the_right_device) {
        d.action      = HandoverAction::OpenProbe;
        d.target_path = in.want_path;
        d.target_src  = in.want_src;
        d.reason      = in.probe_open ? "candidate changed" : "candidate appeared";
        return d;
    }

    // Probing the right device; it has not fixed yet. The incumbent keeps
    // serving, which is the entire point.
    return d;
}

} // namespace wbr_gps
