// wbr-gpsd: the single owner of the Leo Bodnar GPSDO.
//
// One process, one thread, one epoll loop. Everything this file does is
// assembly: the parser, the state store, the exclusive serial source, the
// hidraw lock source and the socket server were each built and tested on
// their own. What lives here is the wiring, and the wiring has its own ways
// of being wrong -- a daemon that burns a core, or one that never notices the
// device was unplugged. Both are called out at the point where they are
// prevented.

// ClientTable and the epoll helpers used to live in this file. They were
// lifted into client_table.hpp so the EPOLLOUT arm/disarm invariant can be
// asserted directly by tests/test_client_table.cpp -- see that header for
// why that particular piece, and only that piece, was worth extracting.
#include "client_table.hpp"

#include "wbr_gps/device_presence.hpp"
#include "wbr_gps/position_select.hpp"
#include "wbr_gps/gps_types.hpp"
#include "wbr_gps/hid_source.hpp"
#include "wbr_gps/serial_source.hpp"
#include "wbr_gps/server.hpp"
#include "wbr_gps/state_store.hpp"

#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>
#include <sys/epoll.h>
#include <unistd.h>

using namespace wbr_gps;

namespace {

// --- tunables, all in one place ---------------------------------------------

constexpr int     kMaxEvents     = 64;
// Idle wakeup. Also the upper bound on how long shutdown can take after a
// signal that arrives while we are parked in epoll_wait().
constexpr int     kPollTimeoutMs = 500;
// Presence, reconnect and staleness are all "at most twice a second" work.
constexpr int64_t kPeriodicMs    = 500;
// A push at least this often lets a client detect a dead daemon by silence
// rather than waiting forever for a change that will never come.
constexpr int64_t kHeartbeatMs   = 2000;
constexpr int64_t kDefaultStaleMs = 10000;
constexpr mode_t  kSocketMode    = 0660;

// How long the listener stays deregistered after an accept() failure that
// retrying cannot clear.
constexpr int64_t kAcceptBackoffMs = 1000;

// The timerfd is gone, so the epoll timeout is the only thing that wakes an
// idle loop, and it is what bounds how late the periodic block can run. A
// poll timeout longer than the period would silently slow presence
// detection, fix staleness and reconnect.
static_assert(kPollTimeoutMs <= kPeriodicMs,
              "the epoll timeout is the idle tick; it must not outrun the periodic period");

volatile sig_atomic_t g_stop = 0;
void on_signal(int) { g_stop = 1; }

// Wall clock, for the NMEA passthrough timestamp only. Never for ages: the
// GPSDO can step this clock, and a negative fix age is a classic GPS daemon
// bug. Ages come from now_mono_ms().
int64_t now_unix_ms()
{
    struct timespec ts {};
    ::clock_gettime(CLOCK_REALTIME, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

// --- command line -----------------------------------------------------------

struct Options {
    std::string socket_path = kDefaultSocketPath;
    std::string serial_path;                     // empty: auto-discover
    std::string hid_path;                        // empty: auto-discover
    std::string lock_path   = "/run/wbr-gps/wbr-gpsd.pid";
    std::string group       = "dialout";         // empty: leave ownership alone
    // Empty: scan the compiled-in /dev/serial/by-id. An override exists so the
    // TWO-RECEIVER path can be driven by a test: with --serial the daemon
    // services only the primary slot, so every test that pinned a path pinned
    // the single-receiver one, and selection, handover, attribution and the
    // capture-source choice had no automated coverage at all. A directory of
    // symlinks named like real by-id entries makes two ptys look like a u-blox
    // and a Leo Bodnar. Not intended for production use.
    std::string by_id_dir;
    int         baud        = kDefaultBaud;
    int64_t     stale_ms    = kDefaultStaleMs;
};

// --help is a request, so its answer goes to stdout; a usage message
// provoked by a bad argument is a diagnostic and goes to stderr.
void usage(std::FILE* out, const char* argv0)
{
    std::fprintf(out,
        "Usage: %s [--socket PATH] [--serial PATH] [--baud N] [--hid PATH]\n"
        "          [--lock PATH] [--group NAME] [--stale-ms N] [--foreground]\n"
        "          [--by-id-dir PATH]\n"
        "\n"
        "The daemon always runs in the foreground; --foreground is accepted\n"
        "for clarity in a systemd Type=simple unit and does nothing.\n"
        "An empty --group leaves socket ownership untouched.\n", argv0);
}

bool parse_i64(const char* s, int64_t& out)
{
    errno = 0;
    char* end = nullptr;
    const long long v = std::strtoll(s, &end, 10);
    if (errno != 0 || end == s || end == nullptr || *end != '\0') return false;
    out = (int64_t)v;
    return true;
}

enum class ParseOutcome { Run, Help, Error };

ParseOutcome parse_args(int argc, char** argv, Options& o)
{
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];

        if (a == "--help" || a == "-h") return ParseOutcome::Help;
        if (a == "--foreground") continue;      // accepted, and already true

        const bool takes_value =
            a == "--socket" || a == "--serial" || a == "--hid" ||
            a == "--lock"   || a == "--group"  || a == "--baud" ||
            a == "--stale-ms" || a == "--by-id-dir";
        if (!takes_value) {
            std::fprintf(stderr, "[wbr-gpsd] unknown argument: %s\n", a.c_str());
            return ParseOutcome::Error;
        }
        if (i + 1 >= argc) {
            std::fprintf(stderr, "[wbr-gpsd] missing value for %s\n", a.c_str());
            return ParseOutcome::Error;
        }
        const char* v = argv[++i];

        if      (a == "--socket") o.socket_path = v;
        else if (a == "--serial") o.serial_path = v;
        else if (a == "--hid")    o.hid_path    = v;
        else if (a == "--lock")   o.lock_path   = v;
        else if (a == "--group")  o.group       = v;
        else if (a == "--baud") {
            int64_t n = 0;
            // Rejected rather than coerced: atoi() would turn a typo into
            // baud 0, and the daemon would then open the port at whatever
            // speed the driver defaults to and quietly decode nothing.
            if (!parse_i64(v, n) || n <= 0 || n > 4000000) {
                std::fprintf(stderr, "[wbr-gpsd] bad --baud: %s\n", v);
                return ParseOutcome::Error;
            }
            o.baud = (int)n;
        }
        else if (a == "--by-id-dir") {
            o.by_id_dir = v;
        }
        else if (a == "--stale-ms") {
            int64_t n = 0;
            if (!parse_i64(v, n) || n <= 0) {
                std::fprintf(stderr, "[wbr-gpsd] bad --stale-ms: %s\n", v);
                return ParseOutcome::Error;
            }
            o.stale_ms = n;
        }
    }
    return ParseOutcome::Run;
}

} // namespace

int main(int argc, char** argv)
{
    Options opt;
    switch (parse_args(argc, argv, opt)) {
        case ParseOutcome::Help:  usage(stdout, argv[0]); return 0;
        case ParseOutcome::Error: usage(stderr, argv[0]); return 2;
        case ParseOutcome::Run:   break;
    }

    // A client that disconnects mid-write must never kill the daemon. The
    // server also passes MSG_NOSIGNAL; this is the belt to that pair of braces.
    std::signal(SIGPIPE, SIG_IGN);
    std::signal(SIGINT,  on_signal);
    std::signal(SIGTERM, on_signal);

    Server server;

    // Order matters, and it is this file's job to get right. server.hpp
    // documents that acquire_singleton() must come first and must have
    // succeeded, but Server cannot enforce it internally without breaking the
    // standalone tests that construct it without a lock. The flock is the
    // only real defence against two daemons: the stale-socket probe inside
    // listen_on() is a convenience and is inherently racy between two
    // processes starting at the same instant. Failure here is fatal --
    // continuing would mean a second daemon fighting the first for the tty,
    // which is the entire problem this program exists to end.
    if (!server.acquire_singleton(opt.lock_path)) {
        std::fprintf(stderr,
                     "[wbr-gpsd] could not take the singleton lock at %s, refusing to start\n",
                     opt.lock_path.c_str());
        return 1;
    }

    // An empty --group means "leave ownership alone". Passing "" through
    // would send getgrnam("") off to fail and log a spurious "no such group".
    const char* group = opt.group.empty() ? nullptr : opt.group.c_str();
    if (!server.listen_on(opt.socket_path, group, kSocketMode)) return 1;
    std::fprintf(stderr, "[wbr-gpsd] listening on %s (pid %d)\n",
                 opt.socket_path.c_str(), (int)::getpid());

    const int ep = ::epoll_create1(EPOLL_CLOEXEC);
    if (ep < 0) {
        // Left unchecked this is a spin, not a stumble: every epoll_wait on
        // fd -1 returns EBADF immediately and the loop never sleeps.
        std::fprintf(stderr, "[wbr-gpsd] epoll_create1: %s\n", std::strerror(errno));
        return 1;
    }
    if (!epoll_add(ep, server.listen_fd(), EPOLLIN)) { ::close(ep); return 1; }

    StateStore store;          // published to clients
    HidSource  hid;

    // BOTH RECEIVERS, HELD OPEN AT ONCE.
    //
    // Each parses into its own store; neither is published directly.
    // select_position() picks which one feeds `store` every tick. See
    // position_select.hpp for why both are open rather than one at a time --
    // in short, because "attached but blind" is the case that matters on a
    // drive test and a one-port design cannot express a fallback for it.
    //
    // Raw NMEA is forwarded to subscribers from the SELECTED receiver only.
    // gps_capture writes one file; interleaving two receivers' sentences would
    // produce a capture that looks valid and describes nothing.
    struct Receiver {
        SerialSource src;
        StateStore   store;
        const char*  role = "";          // for logs; what this slot is FOR
        // The kPositionSource* name of the device actually open, decided ONCE
        // when it is opened. Never re-derived while the fd is live: review
        // found the pinned path recomputing it from the filesystem every tick
        // while the data came from an fd opened minutes earlier, so a udev
        // symlink re-point published one receiver's coordinates under the
        // other's name -- the exact confident-wrong row position_source
        // exists to let a consumer reject.
        std::string  open_source;
        bool         fail_logged = false;
    };
    Receiver primary;    // SparkFun u-blox survey board
    Receiver fallback;   // Leo Bodnar GPSDO
    primary.src.set_baud(opt.baud);
    fallback.src.set_baud(opt.baud);
    primary.role  = "primary";
    fallback.role = "fallback";

    // Which receiver was selected last tick; decides NMEA forwarding.
    PositionPick selected = PositionPick::None;
    // Monotonic time at which the primary's current run of fixes began, 0
    // while it has none. Feeds SelectInputs::primary_fix_held_ms.
    int64_t      primary_fix_since_ms = 0;
    // close_receiver() is defined before publish(), so it flags rather than
    // calls; the dispatch loop drains the flag once the batch is processed.
    bool republish_after_close = false;
    bool scan_blind_logged      = false;

    if (!opt.hid_path.empty()) hid.set_path(opt.hid_path);

    ClientTable clients(ep, server);

    // Logged once per outage rather than once per retry: with a 5 s backoff
    // ceiling an absent device would otherwise write a line to the journal
    // every five seconds forever.
    bool hid_fail_logged = false;

    // Closing a receiver RESETS ITS STORE. select_position() trusts has_fix,
    // so a store left holding a fix from before its device was unplugged
    // would let a dead receiver's last position be published as current --
    // the contract is written down in test_position_select.cpp.
    auto close_receiver = [&](Receiver& r, const char* why) {
        if (r.src.fd() >= 0) {
            // Only when we still hold it. SerialSource::on_readable() closes
            // the fd itself on a hard error, and closing an fd already
            // removes it from the epoll set.
            epoll_drop(ep, r.src.fd());
            r.src.close_device();
        }
        // Logged unconditionally. Inside the fd>=0 guard it was dead on the
        // read-error path -- on_readable() self-closes before returning
        // false, so a hard device failure lost its "closed" line entirely.
        std::fprintf(stderr, "[wbr-gpsd] %s (%s) closed: %s\n",
                     r.role, r.open_source.empty() ? "unidentified" : r.open_source.c_str(), why);
        r.store = StateStore{};
        r.open_source.clear();
        // A second, different open failure after a replug must be reported.
        // Leaving this set made "logged once per outage" mean once per
        // process lifetime.
        r.fail_logged = false;
        r.src.note_retry(now_mono_ms());
        // Re-select immediately. Leaving this to the next periodic tick left
        // up to 500 ms in which the published snapshot asserted this dead
        // receiver's fix, answering `get` requests and heartbeat broadcasts
        // with it. The old single-receiver close did this inline; the rewrite
        // dropped it.
        republish_after_close = true;
    };

    // SELECT AND PUBLISH. Called after every receiver read, after every
    // close, and on each periodic tick.
    //
    // Event-driven, not tick-driven. Routing position through the 500 ms tick
    // added up to half a second of latency (~14 m at 100 km/h) and left a
    // window in which a receiver could hang up while the published snapshot
    // went on asserting its fix with serial_ok true -- a dead receiver's last
    // position served as current. Both found by review.
    //
    // A successful read publishes INLINE, so position latency is ~0. A close
    // publishes via republish_after_close, drained at the foot of the same
    // loop iteration -- not literally zero, but bounded by one iteration
    // rather than by the 500 ms tick. An earlier wording of this comment
    // claimed "zero" for both; a reviewer was right to object.
    auto publish = [&](int64_t t) {
        // A fix that stopped arriving stops being a fix. Each receiver's
        // position is RETAINED so a consumer can still show a last-known
        // location, but has_fix goes false. Per receiver, before selection
        // reads has_fix.
        primary.store.mark_fix_stale_if_older_than(t, opt.stale_ms);
        fallback.store.mark_fix_stale_if_older_than(t, opt.stale_ms);

        // How long the primary has CONTINUOUSLY held a fix. Reset the instant
        // it loses one, so a receiver that flickers never accumulates dwell
        // and never wins the switch-back early.
        if (primary.store.current().has_fix) {
            if (primary_fix_since_ms == 0) primary_fix_since_ms = t;
        } else {
            primary_fix_since_ms = 0;
        }

        SelectInputs si;
        si.primary_open     = primary.src.fd() >= 0;
        si.primary_has_fix  = primary.store.current().has_fix;
        si.fallback_open    = fallback.src.fd() >= 0;
        si.fallback_has_fix = fallback.store.current().has_fix;
        si.primary_hdop     = primary.store.current().hdop;
        si.primary_fix_held_ms =
            primary_fix_since_ms == 0 ? 0 : (t - primary_fix_since_ms);
        si.previous         = selected;

        const PositionPick pick = select_position(si);
        if (pick != selected) {
            std::fprintf(stderr, "[wbr-gpsd] position now from %s\n",
                         pick == PositionPick::Primary  ? (primary.open_source.empty()
                                                           ? "unidentified receiver"
                                                           : primary.open_source.c_str())
                         : pick == PositionPick::Fallback ? (fallback.open_source.empty()
                                                           ? "unidentified receiver"
                                                           : fallback.open_source.c_str())
                         : "(nothing)");
            selected = pick;
        }

        const Receiver* r = pick == PositionPick::Primary  ? &primary
                          : pick == PositionPick::Fallback ? &fallback
                          : nullptr;
        if (!r) {
            store.invalidate_position("");
        } else {
            // Position, label and fix age move as ONE unit, fix or no fix.
            //
            // adopt_position copies has_fix, lat/lon and fix_mono_ms from the
            // receiver's own store, so a receiver that has gone blind keeps
            // publishing the position IT measured, attributed to ITSELF, with
            // has_fix false and a real age. That is the retention contract
            // state_store.hpp and nmea_parser.cpp both promise, and an
            // earlier version of this branch broke it: it called
            // invalidate_position(), which zeroes lat/lon and fix_mono_ms, so
            // a consumer could no longer tell "had a fix 3 s ago at L" from
            // "never had a fix". Review caught it; the mistake was using a
            // function meaning "we switched source" for "the same source went
            // blind".
            //
            // The jump-backwards worry that motivated zeroing does not need
            // zeroing to be safe: coordinates are always attributed to the
            // receiver that measured them, and has_fix is false, which is the
            // field consumers are told to check.
            store.adopt_position(r->store.current(), r->open_source);
        }
        store.set_serial_ok(si.primary_open || si.fallback_open);
    };

    auto close_hid = [&](const char* why) {
        if (hid.fd() >= 0) {
            epoll_drop(ep, hid.fd());
            hid.close_device();
        }
        store.set_hid_ok(false);
        // We no longer know the lock state, so we must stop asserting the
        // last one we saw. A consumer switching an SDR to the GPSDO's 10 MHz
        // reference on a stale gpsdo_locked=true would be steering off a
        // clock that is no longer plugged in.
        store.set_gpsdo_locked(false);
        hid.note_retry(now_mono_ms());
        std::fprintf(stderr, "[wbr-gpsd] hid closed: %s\n", why);
    };

    int64_t  last_periodic_ms  = 0;
    int64_t  last_heartbeat_ms = 0;
    // Non-zero while the listener is deregistered after a hard accept
    // failure: the monotonic time at which to try registering it again.
    int64_t  listener_resume_ms = 0;
    // T8-B. Exiting 0 after a fatal loop error would report success to
    // systemd, which is wrong on its own terms even though the Task 11 unit
    // uses Restart=always and would bring us back regardless. It also
    // silently breaks any later switch to Restart=on-failure, and misleads
    // whoever reads `systemctl status`.
    int      exit_status       = 0;
    // A plain local. As a function-static it would outlive main's own state
    // and quietly survive into any second call or test harness that reran
    // this loop, comparing a fresh store's seq against the previous run's.
    uint64_t last_seq          = 0;

    while (!g_stop) {
        struct epoll_event evs[kMaxEvents];
        const int n = ::epoll_wait(ep, evs, kMaxEvents, kPollTimeoutMs);
        if (n < 0) {
            if (errno == EINTR) continue;        // a signal; g_stop decides
            std::fprintf(stderr, "[wbr-gpsd] epoll_wait: %s\n", std::strerror(errno));
            exit_status = 1;
            break;                               // never spin on a broken epoll
        }
        const int64_t now = now_mono_ms();

        for (int i = 0; i < n; ++i) {
            // Drain a pending close correction BEFORE dispatching this
            // event. on_client_readable() answers a `get` straight from the
            // published store, and epoll can hand us a receiver hangup and a
            // client request in the SAME batch, in kernel ready-order. With
            // the drain only at the foot of the loop, a request dispatched
            // after the close was answered from a store still asserting the
            // dead receiver's fix. Review traced it.
            if (republish_after_close) {
                republish_after_close = false;
                publish(now);
            }

            const int      fd = evs[i].data.fd;
            const uint32_t ev = evs[i].events;

            if (fd == server.listen_fd()) {
                for (;;) {
                    const int c = server.accept_client();
                    if (c >= 0) { clients.add(c); continue; }
                    if (c == Server::kAcceptDrained) break;

                    // A hard accept failure -- EMFILE, ENFILE, ENOMEM.
                    // Breaking out is not enough on its own: the pending
                    // connection stays in the accept queue and the listening
                    // socket is level triggered, so it would report ready on
                    // every pass and the loop would spin at 100% of a core
                    // without ever making progress. Deregister the listener
                    // and try again shortly; existing clients keep being
                    // served throughout, and closing one is what frees the
                    // descriptor that lets accept succeed again.
                    epoll_drop(ep, server.listen_fd());
                    listener_resume_ms = now + kAcceptBackoffMs;
                    std::fprintf(stderr,
                                 "[wbr-gpsd] pausing accept for %lld ms (%zu clients connected)\n",
                                 (long long)kAcceptBackoffMs, server.client_count());
                    break;
                }
                continue;
            }

            // Either receiver. The hangup check belongs here, on the
            // serial fd, and not only on client fds.
            //
            // On a tty, read() returning 0 does NOT mean EOF. Measured on a
            // live pty and again on one whose master had been closed:
            //     idle pty    read()=0 errno=0
            //     master gone read()=0 errno=0  revents=0x19
            // Identical. SerialSource::on_readable() is right to treat 0 as
            // "drained", which leaves EPOLLHUP/EPOLLERR as the only thing
            // separating a device that was unplugged from one that simply has
            // nothing to say. Without this the daemon would report a receiver
            // as healthy forever after an unplug -- a confident wrong answer.
            //
            // Tested before EPOLLIN because a hangup raises both at once:
            // 0x19 above is POLLHUP|POLLERR|POLLIN.
            {
                Receiver* r = nullptr;
                if (primary.src.fd() >= 0 && fd == primary.src.fd()) {
                    r = &primary;
                } else if (fallback.src.fd() >= 0 && fd == fallback.src.fd()) {
                    r = &fallback;
                }
                if (r) {
                    if (ev & (EPOLLHUP | EPOLLERR)) {
                        close_receiver(*r, "hangup");
                        // Publish HERE, not only via republish_after_close.
                        // A real unplug raises HUP|ERR|IN together and is
                        // routed to this branch, so this is the normal path
                        // for every unplug -- not a corner case. Leaving the
                        // correction to the drain meant a client `get`
                        // processed later in this same epoll batch was
                        // answered from a store still asserting the dead
                        // receiver's fix, correctly labelled and entirely
                        // wrong. Found by review after an earlier reviewer
                        // had passed this code.
                        publish(now);
                    } else if (ev & EPOLLIN) {
                        // WHICH RECEIVER FEEDS THE RAW STREAM.
                        //
                        // The primary whenever it is OPEN -- attachment, not
                        // fix state. Gating on the selected receiver instead
                        // spliced two receivers into gps_capture's single
                        // file roughly once a second under marginal sky,
                        // because has_fix flips at the GGA rate while
                        // attachment changes only on a replug. A capture that
                        // teleports between a vehicle and a desk looks valid
                        // and describes nothing. Found by review.
                        //
                        // Every line now carries its source as well, so even
                        // the rare switch on a replug is recoverable rather
                        // than silent.
                        const bool is_capture_source =
                            (primary.src.fd() >= 0) ? (r == &primary) : (r == &fallback);
                        const std::string src = r->open_source;
                        const bool alive = r->src.on_readable(
                            r->store, now,
                            [&](const std::string& line) {
                                if (is_capture_source)
                                    server.broadcast_nmea(line, now_unix_ms(), src);
                            });
                        if (!alive) {
                            // close_receiver() sets republish_after_close, so
                            // the drain at the foot of this loop publishes.
                            // Publishing inline here as well would simply redo
                            // the same work -- harmless, since the equality
                            // guards make it a no-op, but pointless.
                            close_receiver(*r, "read error");
                        } else {
                            // Event-driven publish: no tick-rate latency.
                            publish(now);
                        }
                    }
                    continue;
                }
            }

            if (hid.fd() >= 0 && fd == hid.fd()) {
                // Same reasoning as the serial fd: a detached hidraw node
                // must be noticed, not waited on.
                if (ev & (EPOLLHUP | EPOLLERR)) {
                    close_hid("hangup");
                } else if (ev & EPOLLIN) {
                    if (!hid.on_readable(store)) close_hid("read error");
                }
                continue;
            }

            if (!clients.has(fd)) {
                // Not the listener, not a source, and not a client we own.
                // Deregister it rather than act on an fd whose identity we
                // cannot account for.
                std::fprintf(stderr, "[wbr-gpsd] event on unowned fd %d, deregistering\n", fd);
                epoll_drop(ep, fd);
                continue;
            }

            if (ev & (EPOLLHUP | EPOLLERR)) { clients.remove(fd); continue; }
            if ((ev & EPOLLIN) && !server.on_client_readable(fd, store, now)) {
                clients.remove(fd);
                continue;
            }
            // EPOLLOUT needs no branch of its own: the sync_all() at the foot
            // of this loop writes every non-empty queue and re-registers.
        }

        // --- periodic work, rate limited ------------------------------------
        //
        // Gated on elapsed monotonic time rather than run once per pass.
        // leo_bodnar_present() opens and scans /dev/serial/by-id, so a
        // per-pass version would put a directory walk behind every client
        // request and every NMEA sentence. The gate also survives a busy
        // loop, which a bare epoll timeout would not: when events keep
        // arriving, epoll_wait never times out.
        if (now - last_periodic_ms >= kPeriodicMs) {
            last_periodic_ms = now;


            // Presence is its own signal, deliberately independent of whether
            // we managed to open the port. "It is plugged in but I cannot
            // read it" and "it is not plugged in" are different faults and
            // must stay separately reportable.
            // ONE listing per tick, feeding device_present, both receiver
            // paths, and nothing else. Three independent scans could
            // disagree inside a single tick, and because a failed scan was
            // indistinguishable from an empty directory, a transient
            // opendir() failure tore down healthy attached receivers while
            // the journal said they were gone. Review traced both.
            //
            // A FAILED listing changes nothing at all: presence is left as
            // last known and no receiver is touched. "I could not look" is
            // not evidence of absence.
            std::vector<std::string> by_id;
            const bool scan_ok = opt.by_id_dir.empty()
                               ? list_by_id(by_id)
                               : list_by_id_in(opt.by_id_dir.c_str(), by_id);

            // PRESENCE DOES NOT DEPEND ON by-id.
            //
            // Gating this on scan_ok alone was a confident wrong answer on
            // exactly the machine the default-path fallback exists for: with
            // no /dev/serial/by-id the scan fails every tick forever, so
            // set_device_present() was never called and the field stayed
            // latched at its default false -- while a Leo Bodnar sat
            // attached, open via /dev/gpsdo, locked, and feeding good fixes.
            //
            // I had documented that as costing gsm_monitor its 10 MHz
            // reference decision. A reviewer found it also costs the human:
            // badge_status() tests device_present BEFORE has_fix
            // (python/wbr_gps_client.py), so the GUI badge read a permanent
            // "Not Connected" against a perfectly healthy GPS feed.
            //
            // The hidraw node is the fix. HidSource::discover() scans
            // /sys/class/hidraw for vendor segment :00001DD2:, which is the
            // Leo Bodnar and nothing else, and has no by-id dependency at
            // all. So presence is "by-id says so OR we hold its HID node" --
            // the same meaning the field always had, now derived from two
            // independent paths instead of one fragile one.
            const bool lbe_by_id = scan_ok && !match_in_listing(by_id, "Leo_Bodnar").empty();
            store.set_device_present(lbe_by_id || hid.fd() >= 0);

            // HOT-SWITCH TO A BETTER RECEIVER
            //
            // The reopen path below only runs when the port is closed, so
            // without this a SparkFun plugged in mid-session would be ignored
            // for as long as the Leo Bodnar kept working -- which is forever.
            // That is the normal way of working: start the GUI at the bench,
            // plug the survey receiver in on the way out.
            //
            // So when auto-discovering, compare what we hold against what we
            // would choose now and close ours if they differ. Closing is the
            // whole action: the reopen path re-discovers, and routing the
            // switch through it means open failure, epoll registration and
            // retry backoff are handled in exactly one place.
            //
            // Only when the path was not pinned with --serial. An explicit
            // path is an instruction, not a preference, and must not be
            // second-guessed.
            // --- receivers: keep both open, then choose -----------------
            //
            // One scan PER RECEIVER per tick (two opendir walks), and those
            // results feed both the open decision and the published label, so
            // nothing is scanned twice for different purposes. An earlier
            // comment here claimed "one scan"; a reviewer counted.
            std::string primary_path, fallback_path;
            const char* primary_src_hint   = kPositionSourceUBlox;
            const char* fallback_src_hint  = kPositionSourceLeoBodnar;
            bool        paths_known        = true;
            if (opt.serial_path.empty()) {
                if (!scan_ok && !scan_blind_logged) {
                // The cause is already logged by list_by_id. This is the
                // CONSEQUENCE, which previously lived only in a source
                // comment no operator reads.
                //
                // Logged once per OUTAGE, not once per process: the latch is
                // cleared just below the moment a scan succeeds again.
                //
                // An earlier version called this condition "permanent on the
                // machines where it occurs" and worded the message to match,
                // promising that a u-blox plugged in later would NOT be
                // auto-discovered. That was wrong twice over.
                // /dev/serial/by-id does not exist at all while no serial
                // device is attached, so the ordinary cause is "nothing
                // plugged in yet" -- transient, and the normal state of a
                // daemon started before its hardware. And the scan is retried
                // every tick, so discovery resumes by itself: verified on the
                // bench by unplugging both receivers and replugging one, which
                // opened by name on the very next scan. Sending an operator to
                // --serial to fix something that fixes itself is the expensive
                // direction to be wrong in, so the message now states only
                // what is true and says how to tell the two causes apart.
                std::fprintf(stderr,
                             "[wbr-gpsd] by-id unreadable: nothing can be found by name, so only "
                             "%s is tried until a scan succeeds. With no receiver attached yet this "
                             "is expected and discovery resumes on its own; if one IS attached, this "
                             "machine has no by-id udev rules and --serial is needed. Leo Bodnar "
                             "presence still comes from hidraw.\n",
                             kDefaultSerialPath);
                scan_blind_logged = true;
            } else if (scan_ok) {
                scan_blind_logged = false;
            }

            // A FAILED listing is ambiguous, and the two readings need
                // opposite responses:
                //
                //   transient failure (EMFILE, a brief permissions blip)
                //     -> change nothing. Tearing down an attached receiver
                //        because a directory could not be opened is the bug
                //        review found.
                //   permanent absence (no by-id udev rules, a container, an
                //   image without them)
                //     -> the compiled-in path must still be tried, or the
                //        daemon opens nothing forever. That was the OTHER bug
                //        review found, and gating the fallback behind a
                //        successful scan reintroduced it in a new form.
                //
                // One scan cannot distinguish them, so the tie-breaker is
                // whether we currently hold a receiver. Holding one, a failed
                // scan is treated as transient and nothing is touched.
                // Holding nothing, there is no healthy state to protect and
                // the default path is worth trying.
                const bool holding_any = primary.src.fd() >= 0 || fallback.src.fd() >= 0;
                paths_known   = scan_ok || !holding_any;
                primary_path  = scan_ok ? match_in_listing(by_id, "u-blox")     : std::string();
                fallback_path = scan_ok ? match_in_listing(by_id, "Leo_Bodnar") : std::string();
                if (primary_path.empty() && fallback_path.empty() && paths_known) {
                    // NO by-id ENTRIES AT ALL. Not the same as "no receiver":
                    // a device without ID_SERIAL, a container, or an image
                    // without the by-id udev rules gives an empty directory
                    // while /dev/gpsdo works perfectly. The single-receiver
                    // version fell back to the compiled-in path here; losing
                    // that in the rewrite meant the daemon opened nothing and
                    // published nothing on such a machine, forever. Found by
                    // review. The device cannot be identified this way, so
                    // its source stays unknown rather than guessed.
                    // kDefaultSerialPath is /dev/gpsdo -- the LEO BODNAR's
                    // udev symlink -- so it belongs in the FALLBACK slot, not
                    // the survey slot. An earlier version put it in primary,
                    // which would have published the bench GPSDO's position
                    // as the survey receiver's. Its identity still cannot be
                    // confirmed without by-id, so the source stays unknown.
                    //
                    // NOTE: on this machine every by-id-derived signal is
                    // blind. device_present is left as last known (false at
                    // startup), so gsm_monitor will not switch the SDR to a
                    // 10 MHz reference that is in fact present and being
                    // read. Raised by review; fixing that needs a presence
                    // check that does not depend on by-id, which is a
                    // separate change.
                    fallback_path     = kDefaultSerialPath;
                    fallback_src_hint = "";
                }
            } else {
                // --serial pins one device: exactly one receiver, no second
                // port. Classified ONCE, below, at open.
                primary_path     = opt.serial_path;
                primary_src_hint = nullptr;      // means "classify the path"
            }

            auto service = [&](Receiver& r, const std::string& path, const char* src_hint) {
                if (path.empty()) {
                    if (r.src.fd() >= 0) close_receiver(r, "device no longer present");
                    return;
                }
                if (r.src.fd() >= 0 && r.src.path() != path) {
                    close_receiver(r, "device path changed");
                }
                if (r.src.fd() >= 0 || !r.src.should_retry(now)) return;

                r.src.set_path(path);
                if (!r.src.open_device()) {
                    const int err = errno;      // before anything can clobber it
                    r.src.note_retry(now);
                    if (!r.fail_logged) {
                        std::fprintf(stderr, "[wbr-gpsd] %s unavailable at %s: %s\n",
                                     r.role, path.c_str(), std::strerror(err));
                        r.fail_logged = true;
                    }
                } else if (!epoll_add(ep, r.src.fd(), EPOLLIN)) {
                    // Mandatory: an un-polled open port is held exclusively
                    // with nothing ever reading from it.
                    //
                    // Routed through close_receiver rather than closed here:
                    // that is the only place a receiver's store is reset, and
                    // select_position() trusts has_fix, so a port closed
                    // outside it is the one gap through which a closed
                    // receiver's retained fix could be published. It was also
                    // entirely silent -- an epoll watch limit or EPERM closed
                    // the port and retried forever with nothing in the
                    // journal. Both found by review.
                    std::fprintf(stderr,
                                 "[wbr-gpsd] %s at %s: cannot watch the port, releasing it\n",
                                 r.role, path.c_str());
                    close_receiver(r, "epoll registration failed");
                } else {
                    r.fail_logged = false;
                    // Decided once, here, and then left alone for as long as
                    // this fd lives. src_hint == nullptr means the path was
                    // pinned and must be classified; the directory scan that
                    // costs happens on open, not on every tick.
                    r.open_source = src_hint ? std::string(src_hint)
                                             : classify_position_path(path);
                    std::fprintf(stderr, "[wbr-gpsd] %s open: %s (%s) @ %d\n",
                                 r.role, path.c_str(),
                                 r.open_source.empty() ? "unidentified" : r.open_source.c_str(),
                                 opt.baud);
                }
            };
            // A failed listing means we know nothing new; leave both
            // receivers exactly as they are rather than closing them.
            if (paths_known) {
                service(primary, primary_path, primary_src_hint);
                if (opt.serial_path.empty()) service(fallback, fallback_path, fallback_src_hint);
            }

            publish(now);

            // Bring the listener back after a hard accept failure. If the
            // condition has not cleared, the next accept fails again and
            // pauses it again -- bounded at one attempt per backoff rather
            // than one per loop pass.
            if (listener_resume_ms != 0 && now >= listener_resume_ms) {
                if (epoll_add(ep, server.listen_fd(), EPOLLIN)) {
                    listener_resume_ms = 0;
                    std::fprintf(stderr, "[wbr-gpsd] accepting connections again\n");
                } else {
                    listener_resume_ms = now + kAcceptBackoffMs;
                }
            }

            if (hid.fd() < 0 && hid.should_retry(now)) {
                // Re-run discovery unless the operator pinned a path.
                // HidSource caches the node it found in path_ and skips
                // discover() while that is set, so a device that comes back
                // as a different hidrawN would never be found again.
                if (opt.hid_path.empty()) hid.set_path("");
                if (!hid.open_device()) {
                    const int err = errno;      // captured before anything else runs
                    store.set_hid_ok(false);
                    store.set_gpsdo_locked(false);
                    hid.note_retry(now);
                    if (!hid_fail_logged) {
                        std::fprintf(stderr, "[wbr-gpsd] hid unavailable: %s\n",
                                     std::strerror(err));
                        hid_fail_logged = true;
                    }
                } else if (!epoll_add(ep, hid.fd(), EPOLLIN)) {
                    hid.close_device();
                    store.set_hid_ok(false);
                    store.set_gpsdo_locked(false);
                    hid.note_retry(now);
                } else {
                    store.set_hid_ok(true);
                    hid_fail_logged = false;
                    std::fprintf(stderr, "[wbr-gpsd] hid open: %s\n", hid.path().c_str());
                }
            }

        }

        // --- push -----------------------------------------------------------

        // Drain any deferred correction BEFORE deciding what to broadcast.
        // Draining after the push meant the broadcast carried the pre-close
        // snapshot and watchers waited a whole further poll cycle for the
        // truth. Still kept as a backstop even though both close paths now
        // publish inline: close_receiver() is also reachable from the
        // periodic block, and a flag that is set must always be drained.
        if (republish_after_close) {
            republish_after_close = false;
            publish(now_mono_ms());
        }

        const bool changed   = store.seq() != last_seq;
        const bool heartbeat = now - last_heartbeat_ms >= kHeartbeatMs;
        if (changed || heartbeat) {
            server.broadcast_fix(store, now);
            last_seq          = store.seq();
            last_heartbeat_ms = now;
        }

        // Everything queued this pass -- HELLOs, request replies, NMEA
        // passthrough, the FIX above -- is written here, and EPOLLOUT is
        // armed only for whoever could not take it all.
        clients.sync_all();
    }

    std::fprintf(stderr, "[wbr-gpsd] shutting down\n");
    primary.src.close_device();
    fallback.src.close_device();
    hid.close_device();
    server.shutdown();          // closes clients and the listener, unlinks the
                                // socket, releases the singleton lock
    ::close(ep);
    return exit_status;
}
