// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// An NXDN Type-C trunking follower, receive only (docs/spec/nxdn-trunking.md 4): it hunts for a site's control
// channel, holds it while its CAC decodes, and follows voice call assignments (VCALL_ASSGN) for the groups it is
// given to the traffic channel, where the conventional call layer (nxdn_engine.h) plays the call; it comes back when
// the call ends. Build switch CONFIG_NXDN_TRUNK.
//
// Type-C names traffic channels by a 10-bit channel number whose frequency the system's programming knows and the
// air does not say. The follower takes a table of numbers and frequencies, and learns the ones it lacks: a control
// channel's number from the site information, a traffic channel's by trying the site's other frequencies for the
// assigned call (a probe) while it is on the air.
//
// Pure: no RTOS call, no blocking. Time comes in as a millisecond tick on every call; tuning goes out through the
// caller's hook. All calls come from one task (or under one lock). The state is one structure the caller places.
#ifndef RFOUNDRY_NXDN_FOLLOW_H
#define RFOUNDRY_NXDN_FOLLOW_H

#include <stdbool.h>
#include <stdint.h>

#include "nxdn.h"
#include "nxdn_rcch.h"

#if CONFIG_NXDN_TRUNK

#define NXDN_FOLLOW_CHANS	32	// channel numbers with a frequency, programmed and learned
#define NXDN_FOLLOW_SYSTEM_ANY	0	// cfg.system: any system code

// Timers, ms
#define NXDN_FOLLOW_DWELL_MS	600	// a control channel candidate with no CAC decoded: the next
#define NXDN_FOLLOW_CC_LOST_MS	1500	// no CAC decoded on the control channel held: hunt again
#define NXDN_FOLLOW_BACKOFF_MS	2000	// after a pass with no control channel, the wait on the first, doubled each pass
#define NXDN_FOLLOW_BACKOFF_MAX	30000
#define NXDN_FOLLOW_VOICE_WAIT_MS 1200	// on a traffic channel with no call heard yet: back
#define NXDN_FOLLOW_HANG_MS	500	// after a call ends on its traffic channel, the wait for the next transmission. Short:
					// the reply is usually assigned anew on the control channel, unseen from here
#define NXDN_FOLLOW_REJOIN_MS	2000	// a call left: its repeated assignments (same channel, group and caller) are not
					// followed again for this long. Another caller's reply is a new call
#define NXDN_FOLLOW_CALL_MAX_MS	120000
#define NXDN_FOLLOW_PROBE_MS	500	// a probe's wait on one frequency for the call at 9600 bit/s ...
#define NXDN_FOLLOW_PROBE_4800_MS 900	// ... and at 4800 (a late entry needs a superframe: 4 frames)

// cfg.flags
#define NXDN_FOLLOW_ALL_GROUPS	0x01	// every group's calls
#define NXDN_FOLLOW_NO_UNIT	0x02	// individual calls to or from unit_id are not followed
#define NXDN_FOLLOW_NO_LEARN	0x04	// only the programmed channel table: nothing is learned or probed

typedef struct {
	uint16_t chan;		// 1..1023
	uint32_t hz;
} nxdn_follow_chan_t;

typedef struct {
	bool rate9600;		// the system's rate (the probe's timing)
	uint32_t system;	// the location ID's system code; NXDN_FOLLOW_SYSTEM_ANY: any
	uint8_t flags;		// NXDN_FOLLOW_*
	uint16_t unit_id;	// ours, for individual calls; 0 none
	uint8_t ngroups;	// groups followed (unless ALL_GROUPS)
	const uint16_t *groups;
	uint8_t ncc;		// control channel frequencies in hunt order, the first the primary
	const uint32_t *cc_hz;
	uint8_t nsite;		// every frequency of the site (control and traffic): where a probe looks
	const uint32_t *site_hz;
	uint8_t nchan;		// the programmed channel table
	const nxdn_follow_chan_t *chan;
	uint32_t hang_ms;	// 0: the defaults above
	uint32_t call_max_ms;
} nxdn_follow_cfg_t;

// Tune: a control channel (id 0), a group call (id = group), an individual call (id = the called unit), or a probe
// for an assigned group or individual call (id as for the call: the caller sets the same squelch, so only that
// call plays while the probe looks for it)
enum { NXDN_FOLLOW_TUNE_CONTROL, NXDN_FOLLOW_TUNE_GROUP, NXDN_FOLLOW_TUNE_UNIT, NXDN_FOLLOW_TUNE_PROBE_GROUP,
       NXDN_FOLLOW_TUNE_PROBE_UNIT };

typedef struct {
	// Retune the receiver to hz. Frames still in the pipe are of the old channel: call nxdn_follow_retuned once the
	// receiver is on the new one (from inside the hook too)
	void (*tune)(uint32_t hz, uint8_t what, uint16_t id, void *ctx);
} nxdn_follow_hooks_t;

enum { NXDN_FOLLOW_OFF, NXDN_FOLLOW_HUNT, NXDN_FOLLOW_CONTROL, NXDN_FOLLOW_VOICE, NXDN_FOLLOW_PROBE };
// Why the last assignment wanted was not followed
enum {
	NXDN_REFUSE_NONE,
	NXDN_REFUSE_NO_CHAN,	// its channel number has no frequency (and none was found by probing)
	NXDN_REFUSE_EFR,	// 9600 bit/s full-rate voice: not playable here
};

typedef struct {
	uint8_t state;		// NXDN_FOLLOW_*
	uint8_t cc;		// the control channel tried or held (index into cfg.cc_hz), 0xFF none
	uint8_t refused;	// NXDN_REFUSE_* of the last assignment not followed
	uint16_t refused_chan;
	uint8_t ran;		// of the control channel held
	uint32_t loc;		// the site's location ID, 0 until heard
	uint16_t cc1, cc2;	// its control channel numbers
	uint32_t cc_hz, voice_hz;
	// The call followed (now, or last)
	bool unit_call;
	uint16_t src, dst, chan;
	uint8_t nchan;		// entries in the channel table
	uint8_t nlearned;	// of them learned off air
	uint32_t cac_ok, cac_fail, assgns, follows, probes, probe_found, probe_fail, no_chan, efr, wrong_sys, hunts,
		 cc_lost, wrong_call;
} nxdn_follow_view_t;

typedef struct {
	const nxdn_follow_cfg_t *cfg;	// the caller's, kept until nxdn_follow_end
	const nxdn_follow_hooks_t *hooks;
	void *ctx;
	uint32_t t_state;	// the step in hand began (a dwell, a backoff, a tune to a traffic channel, a probe)
	uint32_t t_good;	// the last CAC decoded on the control channel held
	uint32_t t_call;	// on the traffic channel since
	uint32_t t_end;		// the call there ended (hang)
	uint32_t t_left;
	uint32_t backoff;
	uint16_t left_chan, left_dst, left_src;
	uint8_t good;		// the last control channel that answered, 0xFF none
	uint8_t tried;		// candidates tried in this pass
	bool waiting;		// in a hunt: the backoff wait
	bool tuning;		// a tune was asked: what arrives is of the old channel until nxdn_follow_retuned
	bool heard;		// on the traffic channel: a call was heard
	bool ended;		// ... and it ended (hang)
	uint8_t probe_i;	// the site frequency being probed
	nxdn_assgn_t assgn;	// the assignment followed or probed for
	nxdn_follow_chan_t map[NXDN_FOLLOW_CHANS];
	uint32_t learned;	// bit n: map[n] was learned
	uint8_t nmap;
	volatile uint8_t seq;	// odd while view is written
	nxdn_follow_view_t view;
} nxdn_follow_t;

// Begin hunting (the first tune is asked from here). cfg and hooks stay the caller's until end
void nxdn_follow_begin(nxdn_follow_t *f, const nxdn_follow_cfg_t *cfg, const nxdn_follow_hooks_t *hooks, void *ctx,
		       uint32_t now);
void nxdn_follow_end(nxdn_follow_t *f);
// The receiver is on the frequency of the last tune
void nxdn_follow_retuned(nxdn_follow_t *f, uint32_t now);
// A control channel frame's CAC (nxdn_engine_hooks_t.rx_cac; errs -1: its CRC failed)
void nxdn_follow_cac(nxdn_follow_t *f, const uint8_t cac[NXDN_CAC_BYTES], int errs, uint32_t now);
// A call's fields on a traffic channel as they fill in, NULL when it ends (nxdn_engine_hooks_t.rx_call)
void nxdn_follow_call(nxdn_follow_t *f, const nxdn_call_t *c, uint32_t now);
// Timers: call at least every 100 ms
void nxdn_follow_tick(nxdn_follow_t *f, uint32_t now);
// A channel number's frequency from the table, 0 none
uint32_t nxdn_follow_chan_hz(const nxdn_follow_t *f, uint16_t chan);
// The table as it stands (programmed and learned) for the caller to show or keep: up to max entries, the count
uint8_t nxdn_follow_chans(const nxdn_follow_t *f, nxdn_follow_chan_t *out, uint8_t max, uint32_t *learned);
// A copy of the view for another task
void nxdn_follow_view(const nxdn_follow_t *f, nxdn_follow_view_t *out);

#endif
#endif
