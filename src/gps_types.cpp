#include "wbr_gps/gps_types.hpp"

#include <cstdlib>
#include <ctime>
#include <string>

namespace wbr_gps {

namespace {

// Read an env var, treating empty as unset. An exported-but-empty variable is
// what a shell leaves behind after `export WBR_GPS_SOCKET=` or an unset
// substitution, and honouring it would resolve the socket to "" -- a connect()
// failure reported as "the daemon is down".
const char* env_or_null(const char* name)
{
    const char* v = std::getenv(name);
    return (v && *v) ? v : nullptr;
}

} // namespace

int64_t now_mono_ms()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

std::string default_socket_path()
{
    // THE PRECEDENCE IS A PUBLISHED CONTRACT, not an implementation detail.
    // docs/INTEGRATION.md section 3 tells every consumer to resolve the socket
    // in exactly this order:
    //
    //   1. $WBR_GPS_SOCKET      -- a complete path; overrides everything
    //   2. $WBR_GPS_SOCKET_DIR  -- a directory; the socket is gpsd.sock inside
    //   3. kDefaultSocketPath   -- /run/wbr-gps/gpsd.sock
    //
    // Step 1 was documented from the start and implemented NOWHERE. A consumer
    // that did what the documentation said was silently ignored: it got the
    // compiled-in default, which on a prefix install is a path no daemon is
    // serving, and the only symptom is "GPS service down" with a healthy
    // daemon two directories away. The doc's own Python example honoured it,
    // so the C++ library and tools/gpsq were the odd ones out -- and nothing
    // tested either of these two functions, which is why the drift survived.
    // Found by review 2026-12-04, by which time lte-survey had already given
    // up and hardcoded /run/wbr-gps/gpsd.sock.
    if (const char* sock = env_or_null("WBR_GPS_SOCKET")) return sock;
    if (const char* dir  = env_or_null("WBR_GPS_SOCKET_DIR")) {
        return std::string(dir) + "/gpsd.sock";
    }
    return kDefaultSocketPath;
}

std::string default_lock_path()
{
    // The lock belongs BESIDE the socket, however the socket was chosen, so
    // that two daemons which resolved the same socket also contend for the
    // same lock. With $WBR_GPS_SOCKET naming a file, that means its directory:
    // leaving the lock at the compiled-in default would put it where the
    // socket is not, and the second daemon would take the lock, find it free
    // and conclude it was alone. TIOCEXCL still stops it reaching the
    // receiver, so the failure degrades to EBUSY rather than two readers --
    // but the diagnostic becomes "device busy" instead of "already running".
    if (const char* sock = env_or_null("WBR_GPS_SOCKET")) {
        const std::string p(sock);
        const size_t slash = p.rfind('/');
        // "/run/x/s.sock" -> "/run/x/wbr-gpsd.pid"; "/s.sock" -> "/wbr-gpsd.pid";
        // a bare "s.sock" has no directory, so the lock sits beside it.
        if (slash == std::string::npos) return "wbr-gpsd.pid";
        return p.substr(0, slash) + "/wbr-gpsd.pid";
    }
    if (const char* dir = env_or_null("WBR_GPS_SOCKET_DIR")) {
        return std::string(dir) + "/wbr-gpsd.pid";
    }
    return "/run/wbr-gps/wbr-gpsd.pid";
}

} // namespace wbr_gps
