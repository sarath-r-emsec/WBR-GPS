#pragma once

#include "wbr_gps/gps_types.hpp"
#include "wbr_gps/nmea_parser.hpp"

#include <cstdint>
#include <string>

namespace wbr_gps {

// The one authoritative snapshot. No locking: the daemon is single-threaded
// on an epoll loop, which is precisely why it needs none.
class StateStore {
public:
    ParseResult apply_nmea(const std::string& line, int64_t now_mono_ms);

    void set_serial_ok(bool v);
    void set_hid_ok(bool v);
    void set_device_present(bool v);
    // Which receiver position is coming from; one of the kPositionSource*
    // names, or "" when none is open. See Snapshot::position_source.
    void set_position_source(const std::string& v);
    void set_gpsdo_locked(bool v);

    // POSITION AND ITS LABEL MOVE AS ONE UNIT.
    //
    // set_position_source() alone is not safe on a source change. lat/lon are
    // RETAINED when a fix goes stale (see mark_fix_stale_if_older_than), so
    // relabelling without touching them publishes the old receiver's
    // coordinates under the new receiver's name -- the GPSDO's bench position
    // tagged "u-blox", has_fix still true -- which is precisely the row
    // Snapshot::position_source exists to let a consumer reject. Found by
    // review after exactly that was shipped.
    //
    // adopt_position()     : take a verified fix from another store (the
    //                        probe's) with its source, so a handover
    //                        publishes real data from the new receiver.
    // invalidate_position(): we switched to a source that has told us nothing
    //                        yet. Clear the fix rather than leave the previous
    //                        receiver's position wearing the new label.
    void adopt_position(const Snapshot& from, const std::string& source);
    void invalidate_position(const std::string& source);

    // Drop has_fix when the last fix is older than max_age_ms. The position
    // is retained so consumers can still report a last-known location.
    void mark_fix_stale_if_older_than(int64_t now_mono_ms, int64_t max_age_ms);

    const Snapshot& current() const { return snap_; }
    uint64_t        seq() const { return snap_.seq; }
    uint64_t        rejected_count() const { return rejected_; }

private:
    void bump() { ++snap_.seq; }

    Snapshot snap_;
    uint64_t rejected_ = 0;
};

} // namespace wbr_gps
