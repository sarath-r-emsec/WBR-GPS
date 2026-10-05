#pragma once

#include <string>

namespace wbr_gps {

// WHICH RECEIVER SHOULD SERVE POSITION, DECIDED WITHOUT TOUCHING ANYTHING.
//
// The daemon may hold two serial ports at once: the one it currently serves
// ("the incumbent") and a candidate it is evaluating ("the probe"). A better
// receiver appearing is NOT a reason to start serving from it -- measured on
// real hardware, switching the instant a SparkFun was replugged produced 63+
// seconds of has_fix=false while it reacquired, with the Leo Bodnar holding a
// good 7-satellite fix the whole time, unused. So a candidate is opened
// alongside the incumbent and only promoted once it reports a fix of its own.
//
// That rule is several branches of state, and it lived inline in main()'s
// epoll loop where it could not be tested: the candidate comes from a scan of
// /dev/serial/by-id, whose path is a compile-time constant, and every existing
// integration test pins --serial precisely because a pty never appears there --
// which is also the setting that disables this logic entirely. So the decision
// is separated from the doing. This header decides; main() owns every fd,
// epoll registration and retry schedule, as it did before.
//
// Raised by a reviewer after the inline version shipped with no coverage of
// any branch.

// What main() should do about the probe this tick.
enum class HandoverAction {
    None,          // nothing to change
    CloseProbe,    // release the candidate; no longer worth evaluating
    OpenProbe,     // close any existing probe, then open target_path
    PromoteProbe,  // candidate has its own fix: adopt it, drop the incumbent
};

// Everything the decision depends on, and nothing else. No fds, no I/O.
struct HandoverInputs {
    bool        serial_pinned = false;  // --serial given: an instruction, not a preference
    bool        serial_open   = false;  // we currently hold the incumbent
    std::string serial_path;            // ...and this is it
    bool        probe_open    = false;  // we currently hold a candidate
    std::string probe_path;             // ...and this is it
    bool        probe_has_fix = false;  // the candidate's OWN fix, post-staleness
    std::string want_path;              // preferred receiver now, "" if none
    std::string want_src;               // its kPositionSource* name
};

struct HandoverDecision {
    HandoverAction action = HandoverAction::None;
    std::string    target_path;   // OpenProbe: what to open
    std::string    target_src;    // OpenProbe/PromoteProbe: its source name
    const char*    reason = "";   // for the log line; never null
};

// Pure. Same inputs always give the same decision.
HandoverDecision decide_handover(const HandoverInputs& in);

} // namespace wbr_gps
