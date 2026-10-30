#pragma once

#include <string>
#include <vector>

namespace wbr_gps {

// WHICH DEVICE PATH EACH RECEIVER SLOT SHOULD OPEN, AND WHAT TO CALL IT.
//
// Extracted from main()'s periodic block, where it was the densest logic in
// the file and reachable only by running the daemon against real /dev
// entries. Every rule below was put there by a defect, several of them found
// by review rather than by a test, because nothing could reach them. It is a
// pure function of four inputs now, so the tests can.
struct ReceiverPaths {
    std::string primary_path;    // empty: nothing to open in this slot
    std::string fallback_path;

    // What to label the receiver's position with once the port opens. Three
    // distinct meanings, and they are not interchangeable:
    //
    //   a kPositionSource* name -> we know what this device is, from by-id
    //   nullptr                 -> classify the path at open (--serial pins
    //                              a device but does not say which it is)
    //   ""                      -> opened, identity genuinely unknown; do not
    //                              guess. Consumers read empty as "do not
    //                              trust this as a survey fix".
    const char* primary_src_hint  = nullptr;
    const char* fallback_src_hint = nullptr;

    // False means "do not act on these paths" -- a scan failed while we were
    // holding a receiver, so the failure is treated as transient and nothing
    // is torn down. See the ambiguity discussion in the implementation.
    bool paths_known = true;
};

// `by_id`          the /dev/serial/by-id listing, as list_by_id* returned it
// `scan_ok`        whether that listing succeeded at all -- NOT whether it
//                  was empty. The two are different facts and the difference
//                  is the whole subtlety here.
// `pinned_serial`  the --serial argument, empty when not given
// `holding_any`    whether either slot currently holds an open port
ReceiverPaths resolve_receiver_paths(const std::vector<std::string>& by_id,
                                     bool scan_ok,
                                     const std::string& pinned_serial,
                                     bool holding_any);

} // namespace wbr_gps
