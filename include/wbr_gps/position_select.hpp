#pragma once

namespace wbr_gps {

// WHICH RECEIVER'S POSITION GETS PUBLISHED.
//
// Both receivers are held open continuously -- the SparkFun u-blox survey
// board (primary) and the Leo Bodnar GPSDO (fallback) -- each parsed into its
// own store. Every tick this picks which store feeds the published snapshot.
//
// WHY BOTH AT ONCE, rather than switching between them.
//
// The previous design opened one receiver and switched devices on events. It
// handled "a better receiver appeared" and "the one I was using was
// unplugged", and it could not handle the case that actually matters on a
// drive test: the survey receiver is attached and simply has no fix. Under a
// bridge, under canopy, or on an overcast afternoon, the daemon served a blind
// SparkFun and reported no position while the GPSDO held a good fix the whole
// time -- observed on the bench for fifteen minutes straight. The old decision
// could not even express a fallback, because its inputs never included whether
// the receiver being served had a fix.
//
// Holding both open collapses seven special cases into one rule. "Not
// attached", "attached but never fixed", "lost its fix", "got it back",
// "unplugged", "replugged" and "warming up" stop being distinct code paths:
// they are just different values of the four booleans below.
//
// The cost is two serial ports held at once. That is consistent with G1 -- the
// daemon remains the single owner of both -- and it is what makes a handover
// free, since the receiver taking over has been tracking all along.
enum class PositionPick {
    None,      // nothing attached; there is no position to publish
    Primary,   // the survey receiver
    Fallback,  // the bench GPSDO
};

struct SelectInputs {
    bool primary_open     = false;
    bool primary_has_fix  = false;   // post-staleness
    bool fallback_open    = false;
    bool fallback_has_fix = false;   // post-staleness
};

// Pure. A fix beats no fix; between two fixes the primary wins; with no fix
// anywhere an attached receiver is still named, so a consumer can tell "the
// survey receiver has no fix" from "there is no survey receiver".
PositionPick select_position(const SelectInputs& in);

} // namespace wbr_gps
