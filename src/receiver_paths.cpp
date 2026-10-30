#include "wbr_gps/receiver_paths.hpp"

#include "wbr_gps/device_presence.hpp"
#include "wbr_gps/gps_types.hpp"

namespace wbr_gps {

ReceiverPaths resolve_receiver_paths(const std::vector<std::string>& by_id,
                                     bool scan_ok,
                                     const std::string& pinned_serial,
                                     bool holding_any)
{
    ReceiverPaths out;
    out.primary_src_hint  = kPositionSourceUBlox;
    out.fallback_src_hint = kPositionSourceLeoBodnar;
    out.paths_known       = true;

    if (!pinned_serial.empty()) {
        // --serial pins one device: exactly one receiver, no second port.
        // Which device it is cannot be assumed, so it is classified at open.
        out.primary_path     = pinned_serial;
        out.primary_src_hint = nullptr;      // means "classify the path"
        return out;
    }

    // A FAILED listing is ambiguous, and the two readings need opposite
    // responses:
    //
    //   transient failure (EMFILE, a brief permissions blip)
    //     -> change nothing. Tearing down an attached receiver because a
    //        directory could not be opened is the bug review found.
    //   permanent absence (no by-id udev rules, a container, an image
    //   without them)
    //     -> the compiled-in path must still be tried, or the daemon opens
    //        nothing forever. That was the OTHER bug review found, and gating
    //        the fallback behind a successful scan reintroduced it in a new
    //        form.
    //
    // One scan cannot distinguish them, so the tie-breaker is whether we
    // currently hold a receiver. Holding one, a failed scan is treated as
    // transient and nothing is touched. Holding nothing, there is no healthy
    // state to protect and the default path is worth trying.
    out.paths_known   = scan_ok || !holding_any;
    out.primary_path  = scan_ok ? match_in_listing(by_id, "u-blox")     : std::string();
    out.fallback_path = scan_ok ? match_in_listing(by_id, "Leo_Bodnar") : std::string();

    if (out.primary_path.empty() && out.fallback_path.empty() && out.paths_known) {
        // NO by-id ENTRIES AT ALL. Not the same as "no receiver": a device
        // without ID_SERIAL, a container, or an image without the by-id udev
        // rules gives an empty directory while /dev/gpsdo works perfectly.
        // The single-receiver version fell back to the compiled-in path here;
        // losing that in the rewrite meant the daemon opened nothing and
        // published nothing on such a machine, forever. Found by review.
        //
        // kDefaultSerialPath is /dev/gpsdo -- the LEO BODNAR's udev symlink --
        // so it belongs in the FALLBACK slot, not the survey slot. An earlier
        // version put it in primary, which would have published the GPSDO's
        // position as the survey receiver's. Its identity still cannot be
        // confirmed without by-id, so the source stays unknown rather than
        // guessed.
        //
        // NOTE: on such a machine every by-id-derived signal is blind.
        // device_present is left as last known (false at startup), so
        // gsm_monitor will not switch the SDR to a 10 MHz reference that is in
        // fact present and being read. Raised by review; fixing that needs a
        // presence check that does not depend on by-id, which is a separate
        // change.
        out.fallback_path     = kDefaultSerialPath;
        out.fallback_src_hint = "";
    }
    return out;
}

} // namespace wbr_gps
