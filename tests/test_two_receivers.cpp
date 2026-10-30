// THE TWO-RECEIVER PATH, DRIVEN END TO END.
//
// Why this file exists. Every other daemon-level test passes --serial, and
// main.cpp services the fallback slot only when serial_path is empty:
//
//     if (opt.serial_path.empty()) service(fallback, ...)
//
// So the entire reason this daemon was rewritten -- holding both receivers and
// choosing between them -- had no automated coverage whatsoever. Selection,
// handover, attribution and the retention contract were verified by hand on
// hardware and by unit tests on a pure function, with nothing in between. A
// reviewer put it exactly right: delete `r.store = StateStore{}` from
// close_receiver() and not one test fails, while a yanked survey receiver goes
// on publishing its last coordinates as a live fix.
//
// It could not be written before --by-id-dir existed, because the scan
// directory was a compiled-in constant and two ptys cannot be made to look
// like a u-blox and a Leo Bodnar without it.
//
// The pty caveat from pty_harness.h applies: TIOCEXCL and real unplug
// semantics still need hardware. What IS covered here is every decision the
// daemon makes ABOUT two receivers.

#include "wbr_gps/client.hpp"
#include "wbr_gps/gps_types.hpp"
#include "pty_harness.h"
#include "test_util.h"

#include <sys/stat.h>
#include <sys/wait.h>
#include <signal.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>

// Polling rather than a fixed sleep. The existing daemon tests spend most of
// their 26-32 s asleep in usleep() calls sized against the daemon's 500 ms
// tick, which is both slow and load-sensitive.
static bool wait_until(const std::function<bool()>& done, int timeout_ms, int step_ms = 25)
{
    for (int waited = 0; waited < timeout_ms; waited += step_ms) {
        if (done()) return true;
        ::usleep((useconds_t)step_ms * 1000);
    }
    return done();
}

static std::string with_checksum(const std::string& body)
{
    unsigned char ck = 0;
    for (size_t i = 1; i < body.size(); ++i) ck ^= (unsigned char)body[i];
    char tail[8];
    std::snprintf(tail, sizeof tail, "*%02X", ck);
    return body + tail;
}

static std::string gga(const char* lat_field, const char* lon_field)
{
    return with_checksum(std::string("$GPGGA,123519.00,") + lat_field + ",N," +
                         lon_field + ",E,1,07,1.1,900.0,M,,M,,");
}

// Deliberately far apart. If the two sat a few metres from each other a
// cross-attribution bug would read as noise; 50-odd kilometres cannot be
// mistaken for anything else.
static const char* kUbloxLat = "1300.1700";    // 13.0028333 N
static const char* kUbloxLon = "07740.7900";
static const char* kLbeLat   = "1230.0000";    // 12.5000000 N
static const char* kLbeLon   = "07730.0000";
static const double kUbloxLatDeg = 13.0 + 0.1700 / 60.0;
static const double kLbeLatDeg   = 12.5;

static bool near_deg(double a, double b) { return std::fabs(a - b) < 1e-4; }

// The invariant that must hold in EVERY published state: coordinates belong to
// the receiver the snapshot names. This is the defect class a two-receiver
// daemon exists to avoid, and the one no unit test can reach -- select_position()
// can be perfectly correct while publish() feeds it the wrong receiver's store.
static void assert_label_matches_coordinates(const wbr_gps::Snapshot& s)
{
    if (!s.has_fix) return;
    if (s.position_source == wbr_gps::kPositionSourceUBlox) {
        ASSERT_TRUE(near_deg(s.lat, kUbloxLatDeg));
    } else if (s.position_source == wbr_gps::kPositionSourceLeoBodnar) {
        ASSERT_TRUE(near_deg(s.lat, kLbeLatDeg));
    } else {
        ASSERT_TRUE(false);   // a fix must always name the receiver that made it
    }
}

namespace {

struct Daemon {
    pid_t       pid = -1;
    std::string dir, sock, lock;

    bool start(const std::string& by_id_dir, const char* stale_ms = "1500")
    {
        char tmpl[] = "/tmp/wbrgps_two_XXXXXX";
        const char* made = ::mkdtemp(tmpl);
        if (made == nullptr) return false;
        dir  = made;
        sock = dir + "/gpsd.sock";
        lock = dir + "/pid";

        pid = ::fork();
        if (pid == 0) {
            // No --serial: that is the whole point. --stale-ms is short so the
            // blind-primary case does not cost ten seconds of wall clock.
            ::execl(WBR_GPSD_PATH, "wbr-gpsd",
                    "--socket",     sock.c_str(),
                    "--lock",       lock.c_str(),
                    "--group",      "",
                    "--by-id-dir",  by_id_dir.c_str(),
                    "--stale-ms",   stale_ms,
                    (char*)nullptr);
            _exit(127);
        }
        const std::string s = sock;
        return wait_until([s] { struct stat st {}; return ::stat(s.c_str(), &st) == 0; },
                          5000, 20);
    }

    void stop()
    {
        if (pid > 0) {
            ::kill(pid, SIGTERM);
            int st = 0;
            ::waitpid(pid, &st, 0);
            pid = -1;
        }
    }

    ~Daemon() { stop(); }
};

// Builds the by-id directory of symlinks. The names are load-bearing, not
// decoration: device_presence matches on the "u-blox" and "Leo_Bodnar" needles
// inside them, exactly as it does against the real udev names.
struct ByIdDir {
    std::string dir, ublox_link, lbe_link;

    bool make(const PtyPair& ublox, const PtyPair& lbe)
    {
        char tmpl[] = "/tmp/wbrgps_byid_XXXXXX";
        const char* made = ::mkdtemp(tmpl);
        if (made == nullptr) return false;
        dir = made;
        ublox_link = dir + "/usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if00";
        lbe_link   = dir +
            "/usb-Leo_Bodnar_Electronics_LBE-1421_GPSDO_Locked_Clock_Source_0C7BB81010E5-if00";
        return ::symlink(ublox.slave_path.c_str(), ublox_link.c_str()) == 0 &&
               ::symlink(lbe.slave_path.c_str(),   lbe_link.c_str())   == 0;
    }

    ~ByIdDir()
    {
        if (!ublox_link.empty()) ::unlink(ublox_link.c_str());
        if (!lbe_link.empty())   ::unlink(lbe_link.c_str());
        if (!dir.empty())        ::rmdir(dir.c_str());
    }
};

} // namespace

static void test_two_receivers_select_attribute_and_fall_back()
{
    PtyPair ublox, lbe;
    ASSERT_TRUE(ublox.open_pair());
    ASSERT_TRUE(lbe.open_pair());

    ByIdDir by_id;
    ASSERT_TRUE(by_id.make(ublox, lbe));

    Daemon d;
    ASSERT_TRUE(d.start(by_id.dir));

    wbr_gps::Client c;
    ASSERT_TRUE(c.start(d.sock));

    // --- 1. Only the GPSDO has a fix. It is served, and labelled as itself --
    //
    // The regression the whole design exists for: a survey receiver that is
    // attached but blind must not silence a GPSDO holding a good fix.
    const bool lbe_served = wait_until([&] {
        lbe.emit(gga(kLbeLat, kLbeLon));
        const wbr_gps::Snapshot s = c.snapshot();
        return s.has_fix && s.position_source == wbr_gps::kPositionSourceLeoBodnar;
    }, 8000, 100);
    ASSERT_TRUE(lbe_served);
    {
        const wbr_gps::Snapshot s = c.snapshot();
        assert_label_matches_coordinates(s);
        ASSERT_TRUE(near_deg(s.lat, kLbeLatDeg));
        // device_present is about the Leo Bodnar specifically, and it is here.
        ASSERT_TRUE(s.device_present);
        ASSERT_TRUE(s.serial_ok);
    }

    // --- 2. The survey receiver gets a fix. It takes over immediately ------
    //
    // A fix on the primary beats a fix on the fallback: the u-blox is the one
    // that moves with the vehicle, so its position is the one worth recording.
    const bool ublox_took_over = wait_until([&] {
        ublox.emit(gga(kUbloxLat, kUbloxLon));
        lbe.emit(gga(kLbeLat, kLbeLon));
        const wbr_gps::Snapshot s = c.snapshot();
        return s.has_fix && s.position_source == wbr_gps::kPositionSourceUBlox;
    }, 8000, 100);
    ASSERT_TRUE(ublox_took_over);
    {
        const wbr_gps::Snapshot s = c.snapshot();
        assert_label_matches_coordinates(s);
        // The COORDINATES moved to the u-blox's, not merely the label.
        ASSERT_TRUE(near_deg(s.lat, kUbloxLatDeg));
        ASSERT_TRUE(!near_deg(s.lat, kLbeLatDeg));
    }

    // --- 3. The survey receiver goes blind. Fall back, correctly labelled --
    //
    // The u-blox stops emitting while the GPSDO keeps going. Past --stale-ms
    // the primary's fix must expire and the fallback must take over carrying
    // ITS OWN coordinates under ITS OWN name. A daemon that went on serving
    // the u-blox's last position here, or served the GPSDO's position still
    // labelled u-blox, would put a wrong and confident row in a survey file.
    const bool fell_back = wait_until([&] {
        lbe.emit(gga(kLbeLat, kLbeLon));          // only the GPSDO now
        const wbr_gps::Snapshot s = c.snapshot();
        return s.has_fix && s.position_source == wbr_gps::kPositionSourceLeoBodnar;
    }, 8000, 100);
    ASSERT_TRUE(fell_back);
    {
        const wbr_gps::Snapshot s = c.snapshot();
        assert_label_matches_coordinates(s);
        ASSERT_TRUE(near_deg(s.lat, kLbeLatDeg));
    }

    // --- 4. The survey receiver comes back. It is preferred again ----------
    const bool ublox_regained = wait_until([&] {
        ublox.emit(gga(kUbloxLat, kUbloxLon));
        lbe.emit(gga(kLbeLat, kLbeLon));
        const wbr_gps::Snapshot s = c.snapshot();
        return s.has_fix && s.position_source == wbr_gps::kPositionSourceUBlox;
    }, 8000, 100);
    ASSERT_TRUE(ublox_regained);
    assert_label_matches_coordinates(c.snapshot());

    d.stop();
}

// A yanked receiver must not keep publishing its last position as a LIVE fix.
//
// close_receiver() resets the receiver's store for exactly this reason, and
// nothing tested it. test_position_select.cpp pins the hazard in a comment and
// asserts the dangerous output of the pure function, which is the opposite of
// checking that main.cpp prevents it.
static void test_hangup_does_not_leave_a_live_fix_behind()
{
    PtyPair ublox, lbe;
    ASSERT_TRUE(ublox.open_pair());
    ASSERT_TRUE(lbe.open_pair());

    ByIdDir by_id;
    ASSERT_TRUE(by_id.make(ublox, lbe));

    Daemon d;
    ASSERT_TRUE(d.start(by_id.dir, "5000"));   // see the deadline note below
    wbr_gps::Client c;
    ASSERT_TRUE(c.start(d.sock));

    // Get the u-blox serving a fix, with the GPSDO silent so there is nothing
    // to fall back to and the only way to keep has_fix true is to keep serving
    // a receiver that has gone away.
    const bool serving = wait_until([&] {
        ublox.emit(gga(kUbloxLat, kUbloxLon));
        const wbr_gps::Snapshot s = c.snapshot();
        return s.has_fix && s.position_source == wbr_gps::kPositionSourceUBlox;
    }, 8000, 100);
    ASSERT_TRUE(serving);

    // Yank it. Not "stop emitting" -- the port itself goes away, as on unplug.
    ublox.hangup();

    // The fix must not survive the hangup. Retaining the coordinates as a
    // last-known position is legitimate, so has_fix is what is asserted, not
    // lat/lon.
    //
    // THE DEADLINE IS THE WHOLE TEST. An earlier version of this waited eight
    // seconds against --stale-ms 1500 and passed with close_receiver()'s
    // `r.store = StateStore{}` commented out -- because mark_fix_stale_if_older_than
    // clears has_fix on its own once the fix ages past stale_ms, whether or not
    // anything noticed the port had closed. It asserted a thing that was true
    // for a reason it was not testing. Mutation testing is what caught it.
    //
    // So: --stale-ms is 5000 for this test and the deadline is 1200 ms. Only
    // the close path can clear the fix that fast; staleness cannot possibly
    // have fired yet. The 4x margin is for load, not for correctness.
    const bool fix_dropped = wait_until([&] {
        return !c.snapshot().has_fix;
    }, 1200, 25);
    ASSERT_TRUE(fix_dropped);

    // NOT assert_label_matches_coordinates here: it returns early when
    // has_fix is false, which the assertion above just established, so the
    // call did nothing at all. Check the thing that is actually claimable
    // after a hangup -- whatever position survives is still attributed to the
    // receiver that measured it, never relabelled onto the other one.
    {
        const wbr_gps::Snapshot s = c.snapshot();
        if (!s.position_source.empty() && s.fix_mono_ms != 0) {
            ASSERT_TRUE(s.position_source == wbr_gps::kPositionSourceUBlox);
            ASSERT_TRUE(near_deg(s.lat, kUbloxLatDeg));
        }
    }

    d.stop();
}

static void run_tests()
{
    test_two_receivers_select_attribute_and_fall_back();
    test_hangup_does_not_leave_a_live_fix_behind();
}

TEST_MAIN
