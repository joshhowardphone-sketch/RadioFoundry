// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// The NXDN Type-C trunking follower (nxdn_follow.h, docs/spec/nxdn-trunking.md 4).
#include "nxdn_follow.h"

#if CONFIG_NXDN_TRUNK

#include <string.h>

static void view_begin(nxdn_follow_t *f) { f->seq++; }
static void view_end(nxdn_follow_t *f) { f->seq++; }

static uint32_t hang_ms(const nxdn_follow_t *f)
{
	return f->cfg->hang_ms ? f->cfg->hang_ms : NXDN_FOLLOW_HANG_MS;
}

static uint32_t call_max_ms(const nxdn_follow_t *f)
{
	return f->cfg->call_max_ms ? f->cfg->call_max_ms : NXDN_FOLLOW_CALL_MAX_MS;
}

static uint32_t probe_ms(const nxdn_follow_t *f)
{
	return f->cfg->rate9600 ? NXDN_FOLLOW_PROBE_MS : NXDN_FOLLOW_PROBE_4800_MS;
}

static void set_state(nxdn_follow_t *f, uint8_t state, uint32_t now)
{
	f->t_state = now;
	view_begin(f);
	f->view.state = state;
	view_end(f);
}

static void tune(nxdn_follow_t *f, uint32_t hz, uint8_t what, uint16_t id)
{
	f->tuning = true;
	f->hooks->tune(hz, what, id, f->ctx);
}

// ── The channel table ──
static int map_find(const nxdn_follow_t *f, uint16_t chan)
{
	for (uint8_t i = 0; i < f->nmap; i++)
		if (f->map[i].chan == chan)
			return i;
	return -1;
}

uint32_t nxdn_follow_chan_hz(const nxdn_follow_t *f, uint16_t chan)
{
	int i = chan ? map_find(f, chan) : -1;

	return i < 0 ? 0 : f->map[i].hz;
}

static bool hz_known(const nxdn_follow_t *f, uint32_t hz)
{
	for (uint8_t i = 0; i < f->nmap; i++)
		if (f->map[i].hz == hz)
			return true;
	return false;
}

static void map_view(nxdn_follow_t *f)
{
	uint8_t n = 0;

	for (uint8_t i = 0; i < f->nmap; i++)
		n += (uint8_t)((f->learned >> i) & 1u);
	view_begin(f);
	f->view.nchan = f->nmap;
	f->view.nlearned = n;
	view_end(f);
}

// A channel number heard on hz. A programmed entry is never replaced; a learned one that disagrees is (the newest
// observation wins), and a frequency names one channel: another learned number on it goes
static void learn(nxdn_follow_t *f, uint16_t chan, uint32_t hz)
{
	int i;

	if (!chan || chan > NXDN_CHAN_MAX || !hz || (f->cfg->flags & NXDN_FOLLOW_NO_LEARN))
		return;
	i = map_find(f, chan);
	if (i >= 0) {
		if ((f->learned >> i) & 1u)
			f->map[i].hz = hz;
		map_view(f);
		return;
	}
	for (uint8_t k = 0; k < f->nmap; k++) {
		if (f->map[k].hz == hz && ((f->learned >> k) & 1u)) {
			f->map[k].chan = chan;
			map_view(f);
			return;
		}
	}
	if (f->nmap >= NXDN_FOLLOW_CHANS)
		return;
	f->map[f->nmap].chan = chan;
	f->map[f->nmap].hz = hz;
	f->learned |= 1u << f->nmap;
	f->nmap++;
	map_view(f);
}

uint8_t nxdn_follow_chans(const nxdn_follow_t *f, nxdn_follow_chan_t *out, uint8_t max, uint32_t *learned)
{
	uint8_t n = f->nmap < max ? f->nmap : max;

	memcpy(out, f->map, n * sizeof *out);
	if (learned)
		*learned = f->learned;
	return n;
}

// ── Hunting ──
static void hunt_try(nxdn_follow_t *f, uint8_t i, uint32_t now)
{
	f->waiting = false;
	view_begin(f);
	f->view.cc = i;
	f->view.cc_hz = f->cfg->cc_hz[i];
	f->view.loc = 0;
	view_end(f);
	set_state(f, NXDN_FOLLOW_HUNT, now);
	tune(f, f->cfg->cc_hz[i], NXDN_FOLLOW_TUNE_CONTROL, 0);
}

static void hunt(nxdn_follow_t *f, uint32_t now)
{
	if (!f->cfg->ncc) {
		set_state(f, NXDN_FOLLOW_HUNT, now);
		return;
	}
	view_begin(f);
	f->view.hunts++;
	view_end(f);
	f->tried = 0;
	hunt_try(f, f->good != 0xFF ? f->good : 0, now);
}

// The candidate in hand gave nothing (or named another system): the next one. After a whole pass, the first one is
// listened to for the backoff time, doubled each pass, before the next pass
static void hunt_next(nxdn_follow_t *f, uint32_t now)
{
	uint8_t n = f->cfg->ncc, first = f->good != 0xFF ? f->good : 0;

	if (f->waiting) {
		f->backoff = (f->backoff ? f->backoff : NXDN_FOLLOW_BACKOFF_MS) * 2;
		if (f->backoff > NXDN_FOLLOW_BACKOFF_MAX)
			f->backoff = NXDN_FOLLOW_BACKOFF_MAX;
		hunt(f, now);
		return;
	}
	if (++f->tried < n) {
		hunt_try(f, (uint8_t)((f->view.cc + 1) % n), now);
		return;
	}
	hunt_try(f, first, now);
	f->waiting = true;
}

static void to_control(nxdn_follow_t *f, uint32_t now)
{
	uint8_t i = f->view.cc < f->cfg->ncc ? f->view.cc : 0;

	if (!f->cfg->ncc)
		return;
	f->t_good = now;
	set_state(f, NXDN_FOLLOW_CONTROL, now);
	tune(f, f->cfg->cc_hz[i], NXDN_FOLLOW_TUNE_CONTROL, 0);
}

// ── Assignments ──
static bool group_wanted(const nxdn_follow_t *f, uint16_t dst)
{
	if (f->cfg->flags & NXDN_FOLLOW_ALL_GROUPS)
		return true;
	for (uint8_t i = 0; i < f->cfg->ngroups; i++)
		if (f->cfg->groups[i] == dst)
			return true;
	return false;
}

static bool wanted(const nxdn_follow_t *f, const nxdn_assgn_t *a)
{
	if (a->call_type == NXDN_CALL_INDIVIDUAL)
		return !(f->cfg->flags & NXDN_FOLLOW_NO_UNIT) && f->cfg->unit_id &&
		       (a->dst == f->cfg->unit_id || a->src == f->cfg->unit_id);
	if (a->call_type == NXDN_CALL_BROADCAST || a->call_type == NXDN_CALL_GROUP)
		return a->dst == NXDN_ID_ALL || group_wanted(f, a->dst);
	return false;
}

static void refuse(nxdn_follow_t *f, uint8_t why, uint16_t chan)
{
	view_begin(f);
	f->view.refused = why;
	f->view.refused_chan = chan;
	if (why == NXDN_REFUSE_NO_CHAN)
		f->view.no_chan++;
	else if (why == NXDN_REFUSE_EFR)
		f->view.efr++;
	view_end(f);
}

static void set_call(nxdn_follow_t *f, const nxdn_assgn_t *a, uint32_t hz)
{
	f->assgn = *a;
	view_begin(f);
	f->view.unit_call = a->call_type == NXDN_CALL_INDIVIDUAL;
	f->view.src = a->src;
	f->view.dst = a->dst;
	f->view.chan = a->chan;
	f->view.voice_hz = hz;
	view_end(f);
}

static uint16_t call_id(const nxdn_assgn_t *a)
{
	return a->dst;
}

// The next site frequency a probe can try (not a control channel's, not one whose channel is known), from i
static int probe_from(const nxdn_follow_t *f, uint8_t i)
{
	for (; i < f->cfg->nsite; i++) {
		uint32_t hz = f->cfg->site_hz[i];
		bool cc = false;

		for (uint8_t k = 0; k < f->cfg->ncc; k++)
			cc |= f->cfg->cc_hz[k] == hz;
		if (hz && !cc && !hz_known(f, hz))
			return i;
	}
	return -1;
}

static void probe_try(nxdn_follow_t *f, uint8_t i, uint32_t now)
{
	bool unit = f->assgn.call_type == NXDN_CALL_INDIVIDUAL;

	f->probe_i = i;
	f->heard = false;
	set_state(f, NXDN_FOLLOW_PROBE, now);
	view_begin(f);
	f->view.voice_hz = f->cfg->site_hz[i];
	view_end(f);
	tune(f, f->cfg->site_hz[i], unit ? NXDN_FOLLOW_TUNE_PROBE_UNIT : NXDN_FOLLOW_TUNE_PROBE_GROUP, call_id(&f->assgn));
}

static void probe_next(nxdn_follow_t *f, uint32_t now)
{
	int i = probe_from(f, (uint8_t)(f->probe_i + 1));

	if (i >= 0) {
		probe_try(f, (uint8_t)i, now);
		return;
	}
	view_begin(f);
	f->view.probe_fail++;
	view_end(f);
	refuse(f, NXDN_REFUSE_NO_CHAN, f->assgn.chan);
	// Its repeats are not probed again until the rejoin time has passed
	f->left_chan = f->assgn.chan;
	f->left_dst = f->assgn.dst;
	f->left_src = f->assgn.src;
	f->t_left = now;
	to_control(f, now);
}

static void follow(nxdn_follow_t *f, const nxdn_assgn_t *a, uint32_t now)
{
	uint32_t hz;
	int i;

	view_begin(f);
	f->view.assgns++;
	view_end(f);
	if (!wanted(f, a) || !a->chan)
		return;
	if (a->chan == f->left_chan && a->dst == f->left_dst && a->src == f->left_src &&
	    now - f->t_left < NXDN_FOLLOW_REJOIN_MS)
		return;
	if ((a->voice_opt & 7) == NXDN_VOICE_9600_EFR) {
		refuse(f, NXDN_REFUSE_EFR, a->chan);
		return;
	}
	hz = nxdn_follow_chan_hz(f, a->chan);
	if (!hz) {
		if ((f->cfg->flags & NXDN_FOLLOW_NO_LEARN) || (i = probe_from(f, 0)) < 0) {
			refuse(f, NXDN_REFUSE_NO_CHAN, a->chan);
			return;
		}
		set_call(f, a, 0);
		view_begin(f);
		f->view.probes++;
		view_end(f);
		probe_try(f, (uint8_t)i, now);
		return;
	}
	set_call(f, a, hz);
	view_begin(f);
	f->view.follows++;
	view_end(f);
	f->heard = false;
	f->ended = false;
	f->t_call = now;
	set_state(f, NXDN_FOLLOW_VOICE, now);
	tune(f, hz, a->call_type == NXDN_CALL_INDIVIDUAL ? NXDN_FOLLOW_TUNE_UNIT : NXDN_FOLLOW_TUNE_GROUP, call_id(a));
}

// ── The control channel's messages ──
static bool system_ok(const nxdn_follow_t *f, uint32_t loc)
{
	return f->cfg->system == NXDN_FOLLOW_SYSTEM_ANY || nxdn_loc_system(loc) == f->cfg->system;
}

static void on_msg(nxdn_follow_t *f, const uint8_t *msg, uint8_t len, uint32_t now)
{
	nxdn_assgn_t a;
	nxdn_site_info_t s;
	nxdn_cch_info_t c;

	switch (nxdn_msg_type(msg)) {
	case NXDN_MSG_VCALL_ASSGN:
		if (f->view.state == NXDN_FOLLOW_CONTROL && nxdn_assgn_parse(msg, len, &a))
			follow(f, &a, now);
		break;
	case NXDN_MSG_SITE_INFO:
		if (!nxdn_site_info_parse(msg, len, &s))
			break;
		if (!system_ok(f, s.loc)) {
			view_begin(f);
			f->view.wrong_sys++;
			view_end(f);
			hunt_next(f, now);
			break;
		}
		view_begin(f);
		f->view.loc = s.loc;
		f->view.cc1 = s.cc1;
		f->view.cc2 = s.cc2;
		view_end(f);
		// A site with one control channel: it is the one held
		if (s.cc1 && !s.cc2)
			learn(f, s.cc1, f->view.cc_hz);
		break;
	case NXDN_MSG_CCH_INFO:
		if (nxdn_cch_info_parse(msg, len, &c) && (c.flags & NXDN_CCH_CURR) && c.cc1 && !c.cc2 &&
		    c.loc == f->view.loc)
			learn(f, c.cc1, f->view.cc_hz);
		break;
	default:
		break;
	}
}

void nxdn_follow_cac(nxdn_follow_t *f, const uint8_t cac[NXDN_CAC_BYTES], int errs, uint32_t now)
{
	const uint8_t *msg[2];
	uint8_t len[2], n;

	if (f->tuning || f->view.state == NXDN_FOLLOW_OFF)
		return;
	view_begin(f);
	if (errs < 0)
		f->view.cac_fail++;
	else
		f->view.cac_ok++;
	view_end(f);
	if (errs < 0)
		return;
	if (f->view.state == NXDN_FOLLOW_HUNT) {
		// The first CAC decoded holds the candidate; a site information naming another system sends it on
		f->good = f->view.cc;
		f->backoff = 0;
		f->waiting = false;
		f->t_good = now;
		view_begin(f);
		f->view.ran = NXDN_SR_RAN(cac[0]);
		view_end(f);
		set_state(f, NXDN_FOLLOW_CONTROL, now);
	}
	if (f->view.state != NXDN_FOLLOW_CONTROL)
		return;
	f->t_good = now;
	n = nxdn_cac_msgs(cac, msg, len);
	for (uint8_t i = 0; i < n && f->view.state == NXDN_FOLLOW_CONTROL; i++)
		on_msg(f, msg[i], len[i], now);
}

// ── The traffic channel ──
static bool same_call(const nxdn_follow_t *f, const nxdn_call_t *c)
{
	const nxdn_assgn_t *a = &f->assgn;

	if (a->call_type == NXDN_CALL_INDIVIDUAL)
		return c->vcall.call_type == NXDN_CALL_INDIVIDUAL && c->vcall.dst == a->dst;
	return c->vcall.call_type != NXDN_CALL_INDIVIDUAL && c->vcall.dst == a->dst;
}

static void leave(nxdn_follow_t *f, uint32_t now)
{
	f->left_chan = f->assgn.chan;
	f->left_dst = f->assgn.dst;
	f->left_src = f->assgn.src;
	f->t_left = now;
	to_control(f, now);
}

void nxdn_follow_call(nxdn_follow_t *f, const nxdn_call_t *c, uint32_t now)
{
	if (f->tuning)
		return;
	if (f->view.state == NXDN_FOLLOW_PROBE) {
		if (!c || !c->have_vcall)
			return;
		if (same_call(f, c)) {
			// Found: the channel number is this frequency's, and the call plays on
			learn(f, f->assgn.chan, f->cfg->site_hz[f->probe_i]);
			view_begin(f);
			f->view.probe_found++;
			f->view.follows++;
			view_end(f);
			f->heard = true;
			f->ended = false;
			f->t_call = now;
			set_state(f, NXDN_FOLLOW_VOICE, now);
		} else {
			probe_next(f, now);
		}
		return;
	}
	if (f->view.state != NXDN_FOLLOW_VOICE)
		return;
	if (!c) {
		if (f->heard) {
			f->ended = true;
			f->t_end = now;
		}
		return;
	}
	if (!c->have_vcall)
		return;
	if (!same_call(f, c)) {
		// The channel carries another call now: the one followed is over
		view_begin(f);
		f->view.wrong_call++;
		view_end(f);
		leave(f, now);
		return;
	}
	f->heard = true;
	f->ended = false;
}

void nxdn_follow_tick(nxdn_follow_t *f, uint32_t now)
{
	if (f->tuning)
		return;
	switch (f->view.state) {
	case NXDN_FOLLOW_HUNT:
		if (!f->cfg->ncc)
			break;
		if (f->waiting ? now - f->t_state >= (f->backoff ? f->backoff : NXDN_FOLLOW_BACKOFF_MS) :
				 now - f->t_state >= NXDN_FOLLOW_DWELL_MS)
			hunt_next(f, now);
		break;
	case NXDN_FOLLOW_CONTROL:
		if (now - f->t_good >= NXDN_FOLLOW_CC_LOST_MS) {
			view_begin(f);
			f->view.cc_lost++;
			view_end(f);
			hunt(f, now);
		}
		break;
	case NXDN_FOLLOW_PROBE:
		if (now - f->t_state >= probe_ms(f))
			probe_next(f, now);
		break;
	case NXDN_FOLLOW_VOICE:
		if ((!f->heard && now - f->t_state >= NXDN_FOLLOW_VOICE_WAIT_MS) ||
		    (f->ended && now - f->t_end >= hang_ms(f)) || now - f->t_call >= call_max_ms(f))
			leave(f, now);
		break;
	default:
		break;
	}
}

void nxdn_follow_retuned(nxdn_follow_t *f, uint32_t now)
{
	f->tuning = false;
	// The step's timer runs from when the receiver got there
	f->t_state = now;
	if (f->view.state == NXDN_FOLLOW_CONTROL)
		f->t_good = now;
}

void nxdn_follow_begin(nxdn_follow_t *f, const nxdn_follow_cfg_t *cfg, const nxdn_follow_hooks_t *hooks, void *ctx,
		       uint32_t now)
{
	memset(f, 0, sizeof *f);
	f->cfg = cfg;
	f->hooks = hooks;
	f->ctx = ctx;
	f->good = 0xFF;
	f->view.cc = 0xFF;
	for (uint8_t i = 0; i < cfg->nchan && f->nmap < NXDN_FOLLOW_CHANS; i++) {
		if (!cfg->chan[i].chan || cfg->chan[i].chan > NXDN_CHAN_MAX || !cfg->chan[i].hz ||
		    map_find(f, cfg->chan[i].chan) >= 0)
			continue;
		f->map[f->nmap++] = cfg->chan[i];
	}
	map_view(f);
	hunt(f, now);
}

void nxdn_follow_end(nxdn_follow_t *f)
{
	set_state(f, NXDN_FOLLOW_OFF, 0);
}

void nxdn_follow_view(const nxdn_follow_t *f, nxdn_follow_view_t *out)
{
	uint8_t s;

	do {
		s = f->seq;
		*out = f->view;
	} while ((s & 1) || s != f->seq);
}

#endif
