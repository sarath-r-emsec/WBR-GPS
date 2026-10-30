#include "wbr_gps/device_presence.hpp"

#include "wbr_gps/gps_types.hpp"   // kPositionSource*

#include <algorithm>
#include <cctype>
#include <dirent.h>
#include <cerrno>
#include <climits>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>

namespace wbr_gps {

namespace {
constexpr const char* kByIdDir = "/dev/serial/by-id";

std::string upper(std::string s)
{
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return (char)std::toupper(c); });
    return s;
}
} // namespace

// Open a by-id directory, reporting a failure at most once per outage.
//
// The latch is passed IN, one per call site. It used to be a single mutable
// global shared by both scans, so a failure logged by one suppressed the
// other's first report and a success in one cleared the other's latch --
// whichever ran second could have its outage silently swallowed. The two
// scans are independent and their reporting state has to be too.
//
// "The scan failed" and "nothing is attached" both returned "" with no trace,
// so an operator asking why position_source is empty while both receivers are
// plugged in had nothing to go on. Logged once per outage rather than once
// per call: this runs on every periodic tick, and logging every failure would
// flood the journal. Raised by review.
//
// Reset on success, so the NEXT failure is reported too. The flag was once a
// function-local static that was never cleared, which made "once per outage"
// mean once per PROCESS: a by-id directory that failed at startup, recovered,
// then failed again hours into a drive test reported the second failure
// nowhere at all. A function-local static is fine -- it was the missing reset
// that was wrong, not the storage.
DIR* open_by_id_dir(const char* dir, bool& fail_logged)
{
    DIR* d = ::opendir(dir);
    if (!d) {
        if (!fail_logged) {
            std::fprintf(stderr, "[wbr-gps] cannot scan %s: %s\n",
                         dir, std::strerror(errno));
            fail_logged = true;
        }
        return nullptr;
    }
    fail_logged = false;
    return d;
}

std::string scan_by_id_for(const char* dir, const char* needle)
{
    static bool fail_logged = false;
    DIR* d = open_by_id_dir(dir, fail_logged);
    if (!d) return "";

    const std::string want = upper(needle);
    std::string result;

    struct dirent* ent;
    while ((ent = ::readdir(d)) != nullptr) {
        const std::string name = ent->d_name;
        if (name == "." || name == "..") continue;
        if (upper(name).find(want) != std::string::npos) {
            // Lexicographically smallest match, NOT the first readdir() hit.
            // readdir order is filesystem-dependent and unstable, and some
            // u-blox modules present two matching by-id entries (-if00 and
            // -if02 of one composite device). With first-match, the chosen
            // path could differ between two scans of an unchanged directory,
            // which the handover logic reads as "the candidate changed" --
            // closing and reopening a port every tick, forever. Raised by
            // review. Picking a total order makes repeated scans agree.
            const std::string cand = std::string(dir) + "/" + name;
            if (result.empty() || cand < result) result = cand;
        }
    }
    ::closedir(d);
    return result;
}

bool list_by_id_in(const char* dir, std::vector<std::string>& out)
{
    out.clear();
    static bool fail_logged = false;
    DIR* d = open_by_id_dir(dir, fail_logged);
    if (!d) return false;             // NOT the same as "nothing attached"
    struct dirent* ent;
    while ((ent = ::readdir(d)) != nullptr) {
        const std::string name = ent->d_name;
        if (name == "." || name == "..") continue;
        out.push_back(std::string(dir) + "/" + name);
    }
    ::closedir(d);
    return true;
}

bool list_by_id(std::vector<std::string>& out)
{
    return list_by_id_in(kByIdDir, out);
}

std::string match_in_listing(const std::vector<std::string>& entries, const char* needle)
{
    const std::string want = upper(needle);
    std::string result;
    for (const std::string& e : entries) {
        if (upper(e).find(want) == std::string::npos) continue;
        // Lexicographically smallest match, matching scan_by_id_for's order:
        // readdir order is unstable and some u-blox modules present two
        // entries for one composite device, which a first-match rule reads as
        // "the device changed" and churns a port every tick.
        if (result.empty() || e < result) result = e;
    }
    return result;
}

std::string find_leo_bodnar_serial()
{
    return scan_by_id_for(kByIdDir, "Leo_Bodnar");
}

bool leo_bodnar_present()
{
    return !find_leo_bodnar_serial().empty();
}

std::string find_ublox_serial()
{
    // "u-blox" as it appears in the by-id name. scan_by_id_for() upcases both
    // sides, so hyphen/underscore is the only spelling risk; udev renders the
    // USB manufacturer string's spaces as underscores but leaves the hyphen in
    // "u-blox" alone. Verified against the attached board:
    //   usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if00
    return scan_by_id_for(kByIdDir, "u-blox");
}

std::string find_position_serial_in(const char* dir, std::string* source_out)
{
    std::string path = scan_by_id_for(dir, "u-blox");
    if (!path.empty()) {
        if (source_out) *source_out = kPositionSourceUBlox;
        return path;
    }
    path = scan_by_id_for(dir, "Leo_Bodnar");
    if (!path.empty()) {
        if (source_out) *source_out = kPositionSourceLeoBodnar;
        return path;
    }
    if (source_out) source_out->clear();
    return "";
}

std::string find_position_serial(std::string* source_out)
{
    return find_position_serial_in(kByIdDir, source_out);
}

namespace {
// realpath() or "" -- a path that cannot be resolved cannot match anything.
std::string resolve(const std::string& p)
{
    if (p.empty()) return "";
    char buf[PATH_MAX];
    if (!::realpath(p.c_str(), buf)) return "";
    return std::string(buf);
}
} // namespace

std::string classify_position_path(const std::string& path)
{
    const std::string want = resolve(path);
    if (want.empty()) return "";
    if (!want.empty() && want == resolve(find_ublox_serial()))      return kPositionSourceUBlox;
    if (!want.empty() && want == resolve(find_leo_bodnar_serial())) return kPositionSourceLeoBodnar;
    return "";
}

} // namespace wbr_gps
