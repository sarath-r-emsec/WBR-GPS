#pragma once

#include <string>
#include <vector>

namespace wbr_gps {

// Case-insensitive scan of `dir` for an entry containing `needle`. Returns a
// full path, or "" if nothing matched or the directory is unreadable.
std::string scan_by_id_for(const char* dir, const char* needle);

// ONE listing of /dev/serial/by-id, with failure distinguishable from empty.
//
// scan_by_id_for() returns "" both for "scanned fine, nothing matched" and
// for "could not scan at all", and the caller cannot tell them apart. That
// conflation is dangerous now that the scan result drives open/close
// decisions: a transient opendir() failure -- EMFILE is a condition this
// daemon explicitly models elsewhere -- looked exactly like "the device was
// unplugged", so a healthy attached receiver was torn down and the journal
// said it was gone. Found by review.
//
// Returns false if the directory could not be listed; `out` is then
// meaningless. Returns true with an empty `out` for a readable but empty
// directory, which genuinely does mean nothing is attached.
bool list_by_id(std::vector<std::string>& out);
bool list_by_id_in(const char* dir, std::vector<std::string>& out);

// Pick the entry matching `needle` from an already-obtained listing. Pure;
// the same total order as scan_by_id_for (lexicographically smallest match,
// not first-encountered, so repeated scans of an unchanged directory agree).
std::string match_in_listing(const std::vector<std::string>& entries, const char* needle);

// Full path to the Leo Bodnar serial device via /dev/serial/by-id, or "".
std::string find_leo_bodnar_serial();

// Full path to the u-blox GNSS receiver (the SparkFun survey board) via
// /dev/serial/by-id, or "". SparkFun GNSS boards carry u-blox silicon and
// enumerate as "u-blox AG - www.u-blox.com - u-blox GNSS receiver"
// (1546:01a9), so the by-id name is matched rather than the vendor string
// "SparkFun", which never appears.
std::string find_ublox_serial();

// WHICH RECEIVER SUPPLIES POSITION
//
// Two receivers, different jobs. The Leo Bodnar is a GPSDO: it is bolted to
// the bench, always connected, and its reason for existing is the 10 MHz
// reference and the clock-lock signal. The SparkFun is a survey receiver,
// plugged in for a moving test, and it is the one whose position is worth
// recording.
//
// So position prefers the u-blox and falls back to the Leo Bodnar. The
// fallback is deliberate -- a drive test that loses its survey receiver
// should keep reporting SOMETHING -- but it is never silent: the snapshot
// carries kPositionSourceUBlox or kPositionSourceLeoBodnar so a consumer can
// tell a real track point from a bench reading. Recording a fallback position
// as though it were a survey fix would put the office coordinates into a CSV
// of a moving vehicle, which is the confidently-wrong failure this project
// exists to remove.
//
// Returns "" when neither is attached. `source_out`, if given, receives the
// matching kPositionSource* name, or "" alongside an empty path.
std::string find_position_serial(std::string* source_out);

// As above but against an arbitrary directory, so the preference ordering is
// testable without real hardware attached. find_position_serial() is this
// with dir = /dev/serial/by-id.
std::string find_position_serial_in(const char* dir, std::string* source_out);

// Classify an EXPLICIT device path (from --serial) against the known
// receivers, returning a kPositionSource* name or "" if it is neither.
//
// Without this, pinning --serial cost the caller position_source entirely:
// path_src was only ever assigned on the auto-discovery branch, so a daemon
// pinned to the u-blox's own by-id path served real survey fixes labelled
// "" -- and Snapshot::position_source tells consumers to treat "" as "do not
// trust this as a survey fix", so a compliant one would discard every row.
// Found by review and reproduced before fixing.
//
// Resolves symlinks on both sides, because --serial is equally likely to be
// given as /dev/ttyACM1 or as the /dev/serial/by-id symlink to it.
std::string classify_position_path(const std::string& path);

// Is a Leo Bodnar attached to USB at all? This is the ref-present signal that
// replaces leo_bodnar_usb_present() in WBR-GSM/gps_source.h, used by
// gsm_monitor.cpp:772 to auto-select the SDR's 10 MHz external reference.
bool leo_bodnar_present();

} // namespace wbr_gps
