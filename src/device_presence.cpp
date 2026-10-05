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

std::string scan_by_id_for(const char* dir, const char* needle)
{
    DIR* d = ::opendir(dir);
    if (!d) {
        // "The scan failed" and "nothing is attached" both returned "" with no
        // trace, so an operator asking why position_source is empty while both
        // receivers are plugged in had nothing to go on. Logged once per
        // outage -- this runs on every periodic tick, so logging every failure
        // would flood the journal. Raised by review.
        static bool logged = false;
        if (!logged) {
            std::fprintf(stderr, "[wbr-gps] cannot scan %s: %s\n",
                         dir, std::strerror(errno));
            logged = true;
        }
        return "";
    }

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
