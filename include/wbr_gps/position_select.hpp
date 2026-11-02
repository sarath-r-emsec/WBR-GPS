#pragma once

#include <cstdint>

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
    Fallback,  // the LBE-1421 GPSDO -- on a drive it rides in the vehicle
               // too, supplying the SDR's 10 MHz reference, so its position
               // is a real one and not "the building's". See the note on
               // Snapshot::position_source.
};

// Above this, a fix is not worth preferring over a clean one from the other
// receiver. HDOP over 20 is "poor" by convention -- a 1-satellite geometry
// whose position may be hundreds of metres out. The threshold is deliberately
// permissive: it rejects useless fixes, not merely mediocre ones, because
// between two co-located receivers the primary is still the one we want.
inline constexpr double kMaxUsableHdop = 20.0;

// ...and this much better before it is preferred AGAIN. Two thresholds, not
// one, because a single one flaps: with the primary holding a fix throughout,
// an HDOP wandering across the boundary -- 19.9, 20.3, 19.8, 20.5 -- flipped
// the pick on every sentence. Measured, five for five. The handover dwell does
// not damp it, because the dwell clock is keyed on has_fix and the primary
// never lost its fix; only its USABILITY flipped. Which makes this the same
// position_source oscillation the dwell was added to prevent, arriving by a
// different door.
inline constexpr double kRecoverUsableHdop = 15.0;

// How long the primary must hold a fix before we switch BACK to it from the
// fallback. See the asymmetry note on select_position().
inline constexpr int64_t kHandoverDwellMs = 5000;

struct SelectInputs {
    bool primary_open     = false;
    bool primary_has_fix  = false;   // post-staleness
    bool fallback_open    = false;
    bool fallback_has_fix = false;   // post-staleness

    // The primary's HDOP, or 0 when the receiver did not report one. A fix
    // with absurd geometry should not beat a clean fix from the other
    // receiver purely because it came from the preferred one -- which is the
    // wrong call exactly under the marginal-sky conditions this design exists
    // for.
    double primary_hdop = 0.0;

    // How long the primary has CONTINUOUSLY been USABLE -- holding a fix whose
    // HDOP passes the threshold -- 0 when it is not usable now.
    //
    // This was keyed on has_fix alone, and the comment below diagnosed exactly
    // why that is wrong ("the dwell clock is keyed on has_fix and the primary
    // never lost its fix; only its USABILITY flipped") and then fixed
    // something else instead. Two thresholds only damp oscillations narrower
    // than kMaxUsableHdop - kRecoverUsableHdop = 5.0. Review measured an HDOP
    // swing of 9 to 31 -- normal behaviour as satellites drop in and out under
    // canopy, i.e. the conditions this design exists for -- producing SEVEN
    // source changes in eight samples, because the fix never dropped and the
    // dwell therefore never engaged. Keyed on usability, the dwell engages on
    // exactly the transition that flaps.
    int64_t primary_usable_held_ms = 0;

    // Whether each receiver currently holds a position worth publishing: it
    // measured one at some point and has not been reset since. Equivalent to
    // fix_mono_ms != 0 in that receiver's own store.
    //
    // Needed because "no fix anywhere" is not one state but two, and the rule
    // used to conflate them. A receiver that is merely ATTACHED has an
    // all-zero store, so naming it discarded the other receiver's retained
    // position: published lat/lon became 0,0, fix_age_ms became -1 and
    // last_known became null, two seconds after a real fix. Review reproduced
    // that end to end against the daemon with the ordinary bench setup -- the
    // survey receiver indoors and blind, the GPSDO holding lock and then
    // falling silent.
    bool primary_has_retained_position  = false;
    bool fallback_has_retained_position = false;

    // What was picked last time. The one piece of history the rule gets.
    PositionPick previous = PositionPick::None;
};

// Pure. A usable fix beats no fix; between two fixes the primary wins; with no
// fix anywhere an attached receiver is still named, so a consumer can tell
// "the survey receiver has no fix" from "there is no survey receiver".
//
// HANDOVER IS ASYMMETRIC, AND THAT IS THE POINT.
//
// Switching TO the fallback is immediate: the primary just lost its fix and
// something must supply a position now. Switching BACK waits until the primary
// has held a fix for kHandoverDwellMs, and only while the fallback still has
// one -- so the dwell never costs us a position, it only decides which of two
// live fixes is published.
//
// Without it, has_fix flips at the GGA rate and so does position_source. On a
// real drive both receivers are in the same vehicle, so the COORDINATES barely
// move across a handover -- the damage is to the LABEL. gps_types.hpp tells a
// consumer to record position_source "or at least refuse rows that are not
// kPositionSourceUBlox", so a label oscillating once a second under canopy
// throws away roughly half a survey at random, with nothing in the data to
// show why. The same flapping was already fixed on the raw-NMEA capture path
// by gating it on attachment (see main.cpp); the published position kept it.
PositionPick select_position(const SelectInputs& in);

} // namespace wbr_gps
