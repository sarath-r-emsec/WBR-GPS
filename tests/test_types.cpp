#include "wbr_gps/gps_types.hpp"
#include "test_util.h"

#include <cstdlib>
#include <unistd.h>

namespace {

void clear_env()
{
    unsetenv("WBR_GPS_SOCKET");
    unsetenv("WBR_GPS_SOCKET_DIR");
}

// The socket/lock resolution had NO test at all, which is why the published
// precedence in docs/INTEGRATION.md section 3 and the code could disagree
// about $WBR_GPS_SOCKET for as long as they did: the docs promised it was
// honoured first, the library ignored it entirely, and nothing noticed. These
// cases pin the contract, not the implementation -- a consumer in any language
// is told to resolve the path this way, so this is the thing that must not
// drift again.
void test_path_precedence()
{
    clear_env();
    ASSERT_STREQ(wbr_gps::default_socket_path(), wbr_gps::kDefaultSocketPath);
    ASSERT_STREQ(wbr_gps::default_lock_path(), "/run/wbr-gps/wbr-gpsd.pid");

    // A directory moves both files together.
    setenv("WBR_GPS_SOCKET_DIR", "/run/user/1000/wbr-gps", 1);
    ASSERT_STREQ(wbr_gps::default_socket_path(), "/run/user/1000/wbr-gps/gpsd.sock");
    ASSERT_STREQ(wbr_gps::default_lock_path(),   "/run/user/1000/wbr-gps/wbr-gpsd.pid");

    // A complete path wins over the directory, and the lock follows it.
    setenv("WBR_GPS_SOCKET", "/tmp/alt/gps.sock", 1);
    ASSERT_STREQ(wbr_gps::default_socket_path(), "/tmp/alt/gps.sock");
    ASSERT_STREQ(wbr_gps::default_lock_path(),   "/tmp/alt/wbr-gpsd.pid");

    // ...including when it does not end in gpsd.sock at all: the override is a
    // path, not a directory to append a fixed name to.
    setenv("WBR_GPS_SOCKET", "/tmp/alt/weird-name", 1);
    ASSERT_STREQ(wbr_gps::default_socket_path(), "/tmp/alt/weird-name");

    // Root-level path: substr(0, 0) must not swallow the leading slash.
    setenv("WBR_GPS_SOCKET", "/gps.sock", 1);
    ASSERT_STREQ(wbr_gps::default_lock_path(), "/wbr-gpsd.pid");

    // A bare name has no directory; the lock sits beside it.
    setenv("WBR_GPS_SOCKET", "gps.sock", 1);
    ASSERT_STREQ(wbr_gps::default_lock_path(), "wbr-gpsd.pid");

    // EXPORTED BUT EMPTY IS UNSET. `export WBR_GPS_SOCKET=` and an unset shell
    // substitution both leave an empty value behind; honouring it would
    // resolve the socket to "" and report a connect() failure as "the daemon
    // is down" on a machine where the daemon is fine.
    setenv("WBR_GPS_SOCKET", "", 1);
    ASSERT_STREQ(wbr_gps::default_socket_path(), "/run/user/1000/wbr-gps/gpsd.sock");
    setenv("WBR_GPS_SOCKET_DIR", "", 1);
    ASSERT_STREQ(wbr_gps::default_socket_path(), wbr_gps::kDefaultSocketPath);
    ASSERT_STREQ(wbr_gps::default_lock_path(),   "/run/wbr-gps/wbr-gpsd.pid");

    clear_env();
}

} // namespace

static void run_tests()
{
    // A default Snapshot must mean "nothing known", not "everything fine".
    wbr_gps::Snapshot s;
    ASSERT_FALSE(s.device_present);
    ASSERT_FALSE(s.serial_ok);
    ASSERT_FALSE(s.hid_ok);
    ASSERT_FALSE(s.service_ok);
    ASSERT_FALSE(s.gpsdo_locked);
    ASSERT_FALSE(s.has_fix);
    ASSERT_EQ(s.seq, (uint64_t)0);
    ASSERT_EQ(s.fix_mono_ms, (int64_t)0);

    // now_mono_ms must advance and must never be zero or negative.
    const int64_t t0 = wbr_gps::now_mono_ms();
    ASSERT_TRUE(t0 > 0);
    usleep(20000);
    const int64_t t1 = wbr_gps::now_mono_ms();
    ASSERT_TRUE(t1 > t0);
    ASSERT_TRUE(t1 - t0 >= 15);

    test_path_precedence();
}

TEST_MAIN
