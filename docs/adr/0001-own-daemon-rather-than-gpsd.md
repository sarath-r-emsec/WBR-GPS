# ADR 0001 — A daemon of our own, rather than gpsd

Status: accepted. Written after the fact, in October 2026, because the
decision had been made and never recorded, and "why did you reimplement gpsd?"
is a question that gets asked again every year until someone writes the answer
down.

## Context

Several programs across four repositories need position at the same time:
`gsm_monitor` (WBR-GSM), `run_rtsa.sh` (WBR-SA), the Django app in SIGINT_GUI,
and the container entrypoints in wbr-docker. Two USB receivers are attached: a
SparkFun u-blox survey board, and a Leo Bodnar LBE-1421 GPSDO that is also the
SDR's 10 MHz reference.

Before this daemon, each program opened `/dev/ttyACM0` for itself. A tty has
one input queue, so concurrent readers do not each get a copy of the stream —
they race for bytes, and every reader gets a corrupted fraction of the
sentences. That is the bug this project exists to remove.

## Options considered

**Each consumer opens its own receiver.** The status quo, and the defect.
Settled.

**A shared memory segment.** Rejected for a reason beyond the obvious
lifecycle awkwardness: the whole design depends on being able to answer "is
anyone still using this device?", and a socket answers that for free through
connection liveness, while shared memory cannot. It also cannot express
"unavailable" — a reader of stale shared memory has no way to distinguish a
daemon that died from one that is merely quiet, whereas a dropped connection
is unambiguous.

**gpsd.** The real alternative, and the one that deserves this document.

**Our own single-owner daemon.** Chosen.

## Decision

Write `wbr-gpsd`: one process that holds both receivers exclusively
(`TIOCEXCL`) and serves position over a Unix socket.

## Why not gpsd

1. **gpsd reconfigures receivers it adopts.** It probes, and it sends
   configuration to bring a device to a known mode. On a survey board that is
   merely impolite. On a GPSDO's timing receiver it is not acceptable: that
   receiver's job is to discipline an oscillator, and we are using its 10 MHz
   output as the SDR's reference. We are not willing to have a third party
   send it configuration mid-survey.

2. **The GPSDO's lock state is not NMEA.** `gpsdo_locked` comes from the
   LBE-1421's USB HID interface, read as hidraw — a different interface on the
   same device, carrying a byte that has nothing to do with the serial GPS
   stream. gpsd has no concept of it, and it is the signal that tells us
   whether the 10 MHz reference is disciplined or free-running.

3. **`device_present` is a clock decision, not a position one.** Consumers use
   "is a Leo Bodnar attached?" to decide whether to point the SDR at an
   external reference. That question is about a *specific model of device*,
   and it has to stay specific — widening it to "some GPS is attached" would
   make a SparkFun-only rig claim a reference that is not there. gpsd exposes
   no equivalent.

4. **The lifetime requirement is the opposite of gpsd's model.** The daemon
   must hold the device only while some program needs it, and release it
   otherwise, because programs that have not yet migrated still open the tty
   directly and would get `EBUSY` from an idle daemon. gpsd is a long-running
   service that owns its devices. See `tools/gpsd-session.sh` for the
   refcounted alternative.

5. **The selection rule is ours and is not generic.** "Prefer the survey
   receiver, fall back to the GPSDO, and label every position with the
   receiver that measured it" encodes which instrument we trust for what. It
   is not a policy a general-purpose daemon would have, or should.

## Consequences

We own this. The fair accounting of what that costs:

- Every protocol, parsing and lifecycle bug is ours. Several have been found
  by review rather than by tests, which is recorded in the comments at the
  sites concerned rather than hidden.
- We must resist reimplementing gpsd's breadth. This daemon serves NMEA from
  two known receivers. It is not a GPS abstraction layer, and the moment
  someone wants RTCM, AIS, PPS or a third vendor, that is the point to
  re-open this decision rather than grow into it.
- Consumers depend on a hand-rolled JSON line protocol. It is versioned
  (`kProtoVersion`) and additive changes are preferred, because one consumer
  — WBR-GSM — is maintained by another team and cannot be changed in lockstep.

## What would reverse this

Any of: the GPSDO stops being the clock reference, so its receiver can be
handed to a prober without consequence; a requirement for a receiver class
gpsd already handles well and we do not; or a second maintainer, at which
point the cost of owning a bespoke daemon stops being obviously worth it.
