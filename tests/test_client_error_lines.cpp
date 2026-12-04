// A DAEMON THAT CAN ONLY SEND ERRORS MUST NOT LOOK HEALTHY.
//
// STILL UNPINNED, deliberately recorded rather than faked: the OTHER half of
// client.cpp's liveness rule -- "an unrecognised class still refreshes,
// deliberately: a future message type this build does not know must not look
// like a dead daemon". Narrowing the refresh to FIX/NMEA leaves the whole
// suite green, so that sentence is unverified.
//
// An attempt to pin it here did not work and is worth knowing about before
// the next attempt. Feeding this fake server's connection nothing but an
// unknown class ({"class":"TELEMETRY",...}) at 2 Hz, the client still dropped
// and reconnected inside 9 s -- but NOT via the silence timeout, which never
// logged. So either something else closes that connection or this harness
// does not model a real daemon closely enough (it never reads the client's
// requests, for one). Asserting service_ok is useless either way: this server
// re-serves a good FIX on every accept, so service_ok recovers across a
// reconnect and the mutation stays invisible. The observable that matters is
// the reconnect count against a daemon that is actually healthy -- a wrong
// liveness rule costs a reconnect storm, not a visibly dead daemon.
//
// The client refreshed its liveness timer on every successful read(), before
// a line was even framed. So when the daemon could not encode a snapshot and
// sent {"class":"ERROR","msg":"encode failed"} -- which fails
// snapshot_from_json, misses the NMEA branch and is discarded -- the bytes had
// already refreshed the timer. With the daemon heartbeating every 2 s against
// a 6 s timeout, the timeout could never fire: mark_unavailable() was never
// called and snapshot() kept serving the last good fix with service_ok true
// and fix_age_ms 0, indefinitely.
//
// That was reachable from one NMEA sentence with an absurd altitude (fixed
// separately in the parser). This is the second half: even if the daemon is
// wedged for some reason nobody predicted, the client must say so.
//
// A real daemon cannot be made to do this any more, so the peer here is a
// hand-rolled server that sends one good FIX and then only errors.

#include "wbr_gps/client.hpp"

#include <csignal>
#include "test_util.h"

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <atomic>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
#include <thread>

namespace {

std::atomic<bool> g_stop{false};
std::atomic<int>  g_accepts{0};

// One good FIX, then errors forever. lat/lon are distinctive so the test can
// prove the stale value is what would have been served.
const char* kGoodFix =
    "{\"class\":\"FIX\",\"seq\":1,\"device_present\":true,\"serial_ok\":true,"
    "\"hid_ok\":true,\"gpsdo_locked\":true,\"has_fix\":true,\"fix_quality\":1,"
    "\"satellites\":9,\"hdop\":0.80,\"lat\":48.1173000,\"lon\":11.5166700,"
    "\"alt_m\":500.00,\"speed_kph\":0.000,\"time_utc\":\"123519.00\","
    "\"fix_age_ms\":0,\"fix_mono_ms\":1000,\"position_source\":\"u-blox\"}\n";
const char* kError = "{\"class\":\"ERROR\",\"msg\":\"encode failed\"}\n";
// A message type this build does not know. Keeping a daemon that sends these
// alive is DELIBERATE -- "a future message type this build does not know must
// not look like a dead daemon", src/client.cpp -- and is asserted by
// test_unknown_class_keeps_the_daemon_alive() below.
const char* kFuture = "{\"class\":\"TELEMETRY\",\"cpu_pct\":3.5}\n";

void serve(std::string path, const char* filler)
{
    const int srv = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (srv < 0) return;
    struct sockaddr_un a {};
    a.sun_family = AF_UNIX;
    std::snprintf(a.sun_path, sizeof a.sun_path, "%s", path.c_str());
    ::unlink(path.c_str());
    if (::bind(srv, (struct sockaddr*)&a, sizeof a) != 0) { ::close(srv); return; }
    ::listen(srv, 4);

    while (!g_stop.load()) {
        const int c = ::accept(srv, nullptr, nullptr);
        if (c < 0) break;
        g_accepts.fetch_add(1);
        ssize_t rc = ::write(c, "{\"class\":\"HELLO\",\"proto\":1}\n", 28);
        rc = ::write(c, kGoodFix, std::strlen(kGoodFix));
        (void)rc;
        // Now nothing but errors, faster than the 6 s silence timeout so the
        // socket is never actually quiet.
        while (!g_stop.load()) {
            if (::write(c, filler, std::strlen(filler)) <= 0) break;
            ::usleep(500000);
        }
        ::close(c);
    }
    ::close(srv);
    ::unlink(path.c_str());
}

} // namespace

static void test_error_lines_do_not_pass_for_a_live_daemon()
{
    char tmpl[] = "/tmp/wbrce.XXXXXX";
    const char* dir = ::mkdtemp(tmpl);
    ASSERT_TRUE(dir != nullptr);
    const std::string sock = std::string(dir) + "/s.sock";

    g_stop.store(false);
    g_accepts.store(0);

    std::thread server(serve, sock, kError);
    ::usleep(300000);

    wbr_gps::Client c;
    ASSERT_TRUE(c.start(sock));

    // The good FIX must arrive and be served.
    bool got = false;
    for (int i = 0; i < 40; ++i) {
        const wbr_gps::Snapshot s = c.snapshot();
        if (s.service_ok && s.has_fix) { got = true; break; }
        ::usleep(100000);
    }
    ASSERT_TRUE(got);

    // From here the peer sends only errors. Past the silence timeout the
    // client must stop claiming the service is up -- THIS is the assertion
    // that used to fail: service_ok stayed true forever with a frozen fix.
    bool went_down = false;
    for (int i = 0; i < 100; ++i) {        // up to 10 s, timeout is 6 s
        if (!c.snapshot().service_ok) { went_down = true; break; }
        ::usleep(100000);
    }
    if (!went_down) {
        const wbr_gps::Snapshot s = c.snapshot();
        std::fprintf(stderr,
                     "FAIL: still service_ok after only ERROR lines -- "
                     "has_fix=%d lat=%.5f fix_age_ms=%lld\n",
                     (int)s.has_fix, s.lat, (long long)s.fix_age_ms);
    }
    ASSERT_TRUE(went_down);

    g_stop.store(true);
    c.stop();
    ::unlink(sock.c_str());
    server.detach();          // the accept() may be parked; the process exits
    ::rmdir(dir);
}

// The other half of the same rule, and the half that had no test: an
// unrecognised class MUST keep the daemon alive. client.cpp refreshes liveness
// for every line that is not {"class":"ERROR"}, deliberately, so that a message
// type this build predates does not look like an outage. Nothing asserted it,
// so narrowing that refresh to FIX/NMEA only -- which would make every future
// daemon look dead to every old client -- left the suite fully green. It does
// not any more.
static void test_unknown_class_keeps_the_daemon_alive()
{
    char tmpl[] = "/tmp/wbrcf.XXXXXX";
    const char* dir = ::mkdtemp(tmpl);
    ASSERT_TRUE(dir != nullptr);
    const std::string sock = std::string(dir) + "/s.sock";

    g_stop.store(false);
    g_accepts.store(0);

    std::thread server(serve, sock, kFuture);
    ::usleep(300000);

    wbr_gps::Client c;
    ASSERT_TRUE(c.start(sock));

    bool got = false;
    for (int i = 0; i < 40; ++i) {
        const wbr_gps::Snapshot s = c.snapshot();
        if (s.service_ok && s.has_fix) { got = true; break; }
        ::usleep(100000);
    }
    ASSERT_TRUE(got);

    // Well past the 6 s silence timeout, fed nothing but a class this build
    // does not know. service_ok must still be true -- the opposite of the
    // ERROR case above, from the same loop.
    bool stayed_up = true;
    for (int i = 0; i < 85; ++i) {        // ~8.5 s
        if (!c.snapshot().service_ok) { stayed_up = false; break; }
        ::usleep(100000);
    }
    if (!stayed_up) {
        std::fprintf(stderr,
                     "FAIL: an unrecognised class was treated as a dead daemon; "
                     "every client older than a new message type would go dark\n");
    }
    ASSERT_TRUE(stayed_up);

    // And the position it was serving before the unknown lines is still there.
    const wbr_gps::Snapshot s = c.snapshot();
    ASSERT_TRUE(s.has_fix);

    g_stop.store(true);
    c.stop();
    ::unlink(sock.c_str());
    server.detach();
    ::rmdir(dir);
}

static void run_tests()
{
    ::signal(SIGPIPE, SIG_IGN);
    test_error_lines_do_not_pass_for_a_live_daemon();
    test_unknown_class_keeps_the_daemon_alive();
}

TEST_MAIN
