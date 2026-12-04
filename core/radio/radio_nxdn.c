// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// NXDN conventional on a channel, the radio core's side (radio_nxdn.h)
#include "config.h"
#if CONFIG_NXDN	// the whole file
#include <stddef.h>
#include <string.h>
#include "board.h"
#include "radio/radio_nxdn.h"
#include "radio/radio_bands.h"
#include "nxdn/nxdn_engine.h"
#include "nxdn/nxdn_codeplug.h"
#include "codeplug/codeplug_modes.h"
#include "codeplug/codeplug_tag.h"
#include "dmr/ambe/ambeVoice.h"
#include "dmr/call/dmr_call.h"
#if CONFIG_P25 && !defined(HAL_VOCODER_LEND_BYTES)
#include "radio/radio_p25.h"
#endif
#if CONFIG_NXDN_TRUNK
#include "hal_time.h"
#include "nxdn/nxdn_follow.h"
#endif

// The 72-bit voice frame NXDN carries is the one the DMR side's voice path takes and gives (nxdn.md 5): the
// standard's second FEC test frame (7.2.1) is the DMR side's AMBE+2 silence frame
_Static_assert(NXDN_EHR_BYTES == DMR_AMBE_FRAME_BYTES, "one voice frame size");

#if CONFIG_P25 && !defined(HAL_VOCODER_LEND_BYTES)
// P25's memory is idle while NXDN runs (one air mode at a time): no copy of our own
#define NXDN_MEM_SHARED	1
#else
#define NXDN_MEM_SHARED	0
static nxdn_engine_t own_mem;
#endif

static const radio_nxdn_settings_t defaults = {
	.rate9600 = true, .rx_ran = NXDN_RAN_ANY, .tx_ran = 1, .rx_gid = 0, .unit_id = 1, .unit_call = false,
	.tx_dst = 1, .emergency = false,
};
static radio_nxdn_settings_t set;
static nxdn_engine_t *eng;		// while running
static radio_nxdn_stats_t stats;
static nxdn_call_stats_t call_base;	// the call layer's counters already counted (they restart with the engine)
static air_session_stats_t air_base;
static uint32_t rx_calls_base, tx_calls_base, filler_base, rejects_base;
#if CONFIG_NXDN_TRUNK
// A trunked channel's state (nxdn-trunking.md 6): the follower beside the engine
typedef struct {
	nxdn_follow_t f;
	nxdn_follow_cfg_t cfg;
	nxdn_trunk_cfg_t l;		// the system as read from the codeplug
	nxdn_follow_chan_t chan[NXDN_CP_TCHAN_MAX];
	volatile uint8_t in_prov, in_radio;	// one task at a time inside the follower (enter, leave)
	volatile uint8_t want, done;	// retunes asked and carried out
	uint32_t hz;
	uint8_t what;
	uint16_t id;
	bool owed;			// a retune carried out, the follower not told yet
	uint8_t system;			// the codeplug system it runs
	uint32_t saved;			// learned channel table entries kept in the codeplug (or that couldn't be)
} nxdn_trunk_t;

static nxdn_trunk_t tr;
static bool trunk;			// the engine runs a trunked channel
#endif

void radio_nxdn_init(void)
{
	set = defaults;
	eng = NULL;
}

void radio_nxdn_settings(radio_nxdn_settings_t *out)
{
	*out = set;
}

void radio_nxdn_set_settings(const radio_nxdn_settings_t *s)
{
	set = *s;
	if (set.rx_ran > RADIO_NXDN_RAN_MAX)
		set.rx_ran = NXDN_RAN_ANY;
	if (set.tx_ran > RADIO_NXDN_RAN_MAX)
		set.tx_ran = 1;
	if (set.unit_id == 0 || set.unit_id > RADIO_NXDN_UNIT_MAX)
		set.unit_id = defaults.unit_id;
}

uint32_t radio_nxdn_fit(bool rate9600)
{
	return board.air != NULL ? nxdn_engine_fit(board.air, rate9600) : 0;
}

bool radio_nxdn_fits(void)
{
	return ((radio_nxdn_fit(false) | radio_nxdn_fit(true)) & (AIR_FIT_RX | AIR_FIT_TX)) != 0;
}

bool radio_nxdn_take(channel_t *ch)
{
	bool kind = ch->kind == CODEPLUG_KIND_NXDN;
#if CONFIG_NXDN_TRUNK
	kind = kind || ch->kind == CODEPLUG_KIND_NXDN_TRUNK;
#endif
	if (!kind || !radio_nxdn_fits() || radio_listen_band(ch->rx_hz))
		return false;
	ch->mode = RADIO_MODE_NXDN;
	ch->bw = RADIO_BW_12K5;
	return true;
}

bool radio_nxdn_receives(const channel_t *ch, uint16_t number)
{
	uint32_t slow = radio_nxdn_fit(false) & AIR_FIT_RX, fast = radio_nxdn_fit(true) & AIR_FIT_RX;
	nxdn_conv_cfg_t cc;

	if (slow == fast)
		return slow != 0;	// the rate doesn't matter: no channel record to read
#if CONFIG_NXDN_TRUNK
	if (ch->kind == CODEPLUG_KIND_NXDN_TRUNK)
		return (slow | fast) != 0;	// the system's rate: read when the channel begins
#endif
	return (number != 0 && nxdn_conv_load(number, ch, &cc) ? cc.conv.rate9600 : set.rate9600) ? fast != 0 : slow != 0;
}

// The engine's configuration for channel ch at number (0: the VFO): the one place NXDN parameters come from. A live
// stored NXDN channel's tag and record give them (docs/spec/nxdn-codeplug.md 2), else the settings
static void params(const channel_t *ch, uint16_t number, nxdn_engine_cfg_t *c)
{
	nxdn_conv_cfg_t cc;

	memset(c, 0, sizeof(*c));
	c->silence = dmr_ambe_silence;
#if CONFIG_NXDN_SCRAMBLER
	c->system = CODEPLUG_SYSTEM_NONE;
#endif
#if CONFIG_NXDN_TRUNK
	// A trunked channel (nxdn-trunking.md 6): the system's rate and RAN; receive only; the follower sets the squelch
	if (number != 0 && ch->kind == CODEPLUG_KIND_NXDN_TRUNK && nxdn_trunk_load(number, ch, &tr.l)) {
		c->rate9600 = (tr.l.sys.options & NXDN_TSYS_4800) == 0;
		c->rx_ran = c->tx_ran = tr.l.sys.ran;
		c->unit_id = tr.l.unit_id ? tr.l.unit_id : 1u;
		c->tx_call_type = NXDN_CALL_GROUP;
		c->tx_dst = tr.l.ngroups ? tr.l.groups[0] : 1u;
		c->tx_inhibit = true;
		c->trunk = true;
		return;
	}
#endif
	if (number != 0 && nxdn_conv_load(number, ch, &cc)) {
		// Selective: the channel's group, all and unit calls to us; a channel that calls a unit or all keeps the
		// last two
		c->rate9600 = cc.conv.rate9600;
		c->rx_ran = cc.conv.rx_ran;
		c->tx_ran = cc.conv.tx_ran;
		if (cc.conv.squelch == NXDN_SQUELCH_SELECTIVE)
			c->rx_gid = cc.target_unit ? (uint16_t)NXDN_ID_ALL : cc.target;
		c->unit_id = cc.unit_id;
		c->tx_call_type = cc.target_unit ? NXDN_CALL_INDIVIDUAL : NXDN_CALL_GROUP;
		c->tx_dst = cc.target;
		c->tx_cipher = cc.tx_cipher;
		c->tx_key_id = cc.tx_key_id;
		if (ch->system != CODEPLUG_SYSTEM_NONE || c->tx_cipher != NXDN_CIPHER_NONE) {
			uint16_t own_id;
#if CONFIG_NXDN_SCRAMBLER
			c->system = ch->system;
#endif
			c->tx_inhibit = !nxdn_system_load(ch->system, &own_id);
			if (own_id && (ch->dmr_id == 0 || ch->dmr_id > NXDN_CP_UNIT_MAX))
				c->unit_id = own_id;
		}
		return;
	}
	c->rate9600 = set.rate9600;
	c->rx_ran = set.rx_ran;
	c->tx_ran = set.tx_ran;
	c->rx_gid = set.rx_gid;
	c->unit_id = set.unit_id;
	c->tx_call_type = set.unit_call ? NXDN_CALL_INDIVIDUAL : NXDN_CALL_GROUP;
	c->tx_dst = set.tx_dst;
	c->emergency = set.emergency;
}

// ── Voice: the DMR side's voice path (ambeVoice.h), its sink on receive and its source on transmit. The hooks run in
// the provider's task, which is the only one feeding that path while NXDN runs (the DMR stack is stopped); the
// audio stream is started and stopped by the radio task (begin, end) ──
static void v_start(const nxdn_call_t *c, void *ctx)
{
	const dmr_voice_sink_t *s = ambeVoiceSink();

	(void)c;
	(void)ctx;
	s->begin(NULL, s->ctx);
}

static void v_voice(const uint8_t ehr[NXDN_EHR_BYTES], void *ctx)
{
	const dmr_voice_sink_t *s = ambeVoiceSink();

	(void)ctx;
	s->frame(ehr, s->ctx);
}

static void v_end(void *ctx)
{
	const dmr_voice_sink_t *s = ambeVoiceSink();

	(void)ctx;
	s->end(s->ctx);
}

static bool v_tx(uint8_t ehr[NXDN_EHR_BYTES], void *ctx)
{
	const dmr_voice_source_t *s = ambeVoiceSource();

	(void)ctx;
	return s->next(ehr, s->ctx);
}

#if CONFIG_NXDN_SCRAMBLER
static uint16_t v_key(uint8_t system, uint8_t cipher, uint8_t id, void *ctx)
{
	(void)ctx;
	return nxdn_system_key(system, cipher, id);
}
#endif

static const nxdn_engine_hooks_t voice_hooks = {
	v_start, NULL, v_voice, v_end, v_tx,
#if CONFIG_NXDN_SCRAMBLER
	v_key,
#endif
#if CONFIG_NXDN_TRUNK
	NULL, NULL,	// rx_cac, rx_call: the radio core does not run trunked NXDN yet (docs/spec/nxdn-trunking.md 6)
#endif
};

#if CONFIG_NXDN_TRUNK
// ── A trunked channel (docs/spec/nxdn-trunking.md 6): the follower beside the engine. Its CAC and calls come in the
// provider's task, its ticks and the retunes it asks for are the radio task's ──
static volatile uint8_t tview_seq;
static nxdn_follow_view_t tview;	// the radio task's copy, for any task

// One task at a time inside the follower, without a lock (as radio_p25.c's): each says it is in, then looks for the
// other; the one that finds the other in leaves again. The provider's drops that CAC or call (the control channel
// repeats itself), the radio task's tick waits for its next
static bool enter(volatile uint8_t *mine, const volatile uint8_t *other)
{
	*mine = 1;
	__atomic_signal_fence(__ATOMIC_SEQ_CST);
	if (*other) {
		*mine = 0;
		return false;
	}
	return true;
}

static void leave(volatile uint8_t *mine)
{
	__atomic_signal_fence(__ATOMIC_SEQ_CST);
	*mine = 0;
}

static void t_cac(const uint8_t cac[NXDN_CAC_BYTES], int errs, void *ctx)
{
	(void)ctx;
	if (!trunk || !enter(&tr.in_prov, &tr.in_radio)) {
		stats.trunk_skips++;
		return;
	}
	nxdn_follow_cac(&tr.f, cac, errs, hal_millis());
	leave(&tr.in_prov);
}

static void t_call(const nxdn_call_t *c, void *ctx)
{
	(void)ctx;
	if (!trunk || !enter(&tr.in_prov, &tr.in_radio)) {
		stats.trunk_skips++;
		return;
	}
	nxdn_follow_call(&tr.f, c, hal_millis());
	leave(&tr.in_prov);
}

static const nxdn_engine_hooks_t trunk_hooks = {
	v_start, NULL, v_voice, v_end, v_tx,
#if CONFIG_NXDN_SCRAMBLER
	v_key,
#endif
	t_cac, t_call,
};

// The follower's tune hook (inside it, from either task): the request for the radio task, the frequency first
static void t_tune(uint32_t hz, uint8_t what, uint16_t id, void *ctx)
{
	(void)ctx;
	tr.hz = hz;
	tr.what = what;
	tr.id = id;
	__atomic_signal_fence(__ATOMIC_SEQ_CST);
	tr.want++;
}

static const nxdn_follow_hooks_t follow_hooks = { t_tune };

// The follower's configuration from the system read (nxdn-trunking.md 6)
static void trunk_cfg(void)
{
	nxdn_follow_cfg_t *c = &tr.cfg;
	const nxdn_trunk_cfg_t *l = &tr.l;

	memset(c, 0, sizeof(*c));
	c->rate9600 = (l->sys.options & NXDN_TSYS_4800) == 0;
	c->system = l->sys.system == NXDN_CP_SYSTEM_ANY ? NXDN_FOLLOW_SYSTEM_ANY : l->sys.system;
	if (l->follow_all || l->ngroups == 0)
		c->flags |= NXDN_FOLLOW_ALL_GROUPS;
	if (l->sys.options & NXDN_TSYS_NO_LEARN)
		c->flags |= NXDN_FOLLOW_NO_LEARN;
	c->unit_id = l->unit_id;
	c->ngroups = l->ngroups;
	c->groups = l->groups;
	c->ncc = l->ncc;
	c->cc_hz = l->cc_hz;
	c->nsite = l->nsite;
	c->site_hz = l->site_hz;
	for (uint8_t i = 0; i < l->nchan; i++)
		tr.chan[i] = (nxdn_follow_chan_t){ .chan = l->chan_no[i], .hz = l->chan_hz[i] };
	c->nchan = l->nchan;
	c->chan = tr.chan;
	c->hang_ms = (uint32_t)l->sys.hang_s * 1000u;
}

// Radio task: a channel number the follower learned goes into the codeplug's frequency entry, so the next start has
// it (nxdn-trunking.md 6). One per poll, only while on the control channel: a flash write may take a while, and no
// call plays then
static void trunk_keep(void)
{
	nxdn_follow_chan_t t[NXDN_FOLLOW_CHANS];
	uint32_t learned;
	uint8_t n;

	if (tview.state != NXDN_FOLLOW_CONTROL)
		return;
	n = nxdn_follow_chans(&tr.f, t, NXDN_FOLLOW_CHANS, &learned);
	for (uint8_t i = 0; i < n; i++) {
		uint32_t bit = 1u << i;

		if (!(learned & bit) || (tr.saved & bit))
			continue;
		tr.saved |= bit;
		if (!nxdn_trunk_save_chan(tr.system, t[i].hz, t[i].chan))
			stats.trunk_keep_fails++;
		return;
	}
}

// Radio task: a retune the follower asked is carried out (the receiver, the engine's squelch for the call), then the
// follower is told and ticked, and the copy of its view made. Every poll
static void trunk_service(void)
{
	static const subtone_t no_tone = { TONE_NONE, 0 };
	uint32_t now = hal_millis();

	if (tr.done != tr.want) {
		uint8_t want = tr.want;

		__atomic_signal_fence(__ATOMIC_SEQ_CST);
		uint32_t hz = tr.hz;
		nxdn_engine_cfg_t c = eng->cfg;

		// A group call (and the probe for one) plays only that group; an individual call, calls to us
		c.rx_gid = tr.what == NXDN_FOLLOW_TUNE_GROUP || tr.what == NXDN_FOLLOW_TUNE_PROBE_GROUP ? tr.id :
			   tr.what == NXDN_FOLLOW_TUNE_CONTROL ? 0u : (uint16_t)NXDN_ID_ALL;
		tr.done = want;
		// A frequency the radio can't receive stays untuned: the follower hears nothing there and moves on
		if (hz != 0 && board_in_band(hz, false) && !radio_listen_band(hz))
			board.radio->rx(hz, RADIO_BW_12K5, &no_tone);
		else
			stats.trunk_untuned++;
		stats.trunk_retunes++;
		nxdn_engine_set(eng, &c);
		nxdn_engine_retuned(eng);
		tr.owed = true;
	}
	if (!enter(&tr.in_radio, &tr.in_prov))
		return;
	if (tr.owed) {
		tr.owed = false;
		nxdn_follow_retuned(&tr.f, now);
	}
	nxdn_follow_tick(&tr.f, now);
	leave(&tr.in_radio);
	trunk_keep();
	tview_seq++;
	__atomic_signal_fence(__ATOMIC_SEQ_CST);
	nxdn_follow_view(&tr.f, &tview);
	__atomic_signal_fence(__ATOMIC_SEQ_CST);
	tview_seq++;
}

void radio_nxdn_trunk_view(nxdn_follow_view_t *out)
{
	uint8_t seq;

	do {
		seq = tview_seq;
		__atomic_signal_fence(__ATOMIC_SEQ_CST);
		*out = tview;
		__atomic_signal_fence(__ATOMIC_SEQ_CST);
	} while ((seq & 1u) || seq != tview_seq);
}

uint8_t radio_nxdn_trunk_chans(nxdn_follow_chan_t *out, uint8_t max, uint32_t *learned)
{
	return trunk ? nxdn_follow_chans(&tr.f, out, max, learned) : 0;
}
#endif

// The encoder runs from the header on, so the first voice frames are ready when the engine asks
static void voice_tx(bool on)
{
	const dmr_voice_source_t *s = ambeVoiceSource();

	if (on)
		s->begin(s->ctx);
	else
		s->end(s->ctx);
}

static nxdn_engine_t *mem_get(void)
{
#if NXDN_MEM_SHARED
	size_t len = 0;
	void *m = radio_p25_idle_mem(&len);

	if (m == NULL || len < sizeof(nxdn_engine_t) || ((uintptr_t)m & 7u) != 0)
		return NULL;
	return m;
#else
	return &own_mem;
#endif
}

bool radio_nxdn_begin(const channel_t *ch, uint16_t number)
{
	nxdn_engine_cfg_t cfg;

	radio_nxdn_end();
	stats.begins++;
	params(ch, number, &cfg);
	eng = mem_get();
	if (eng == NULL || board.air == NULL || nxdn_engine_fit(board.air, cfg.rate9600) == 0) {
		eng = NULL;
		stats.begin_fails++;
		return false;
	}
	ambeVoiceStart();	// before the engine: its first call may come at once
#if CONFIG_NXDN_TRUNK
	if (cfg.trunk) {
		// The follower first (its first tune is asked from here, carried out at the first poll), then the engine
		trunk_cfg();
		tr.in_prov = tr.in_radio = 0;
		tr.want = tr.done = 0;
		tr.owed = false;
		tr.system = ch->system;
		tr.saved = 0;
		nxdn_follow_begin(&tr.f, &tr.cfg, &follow_hooks, NULL, hal_millis());
		trunk = true;
	}
	if (!nxdn_engine_begin(eng, board.air, &cfg, cfg.trunk ? &trunk_hooks : &voice_hooks, NULL)) {
		trunk = false;
#else
	if (!nxdn_engine_begin(eng, board.air, &cfg, &voice_hooks, NULL)) {
#endif
		ambeVoiceStop();
		eng = NULL;
		stats.begin_fails++;
		return false;
	}
	memset(&call_base, 0, sizeof(call_base));
	memset(&air_base, 0, sizeof(air_base));
	rx_calls_base = tx_calls_base = filler_base = rejects_base = 0;
	return true;
}

void radio_nxdn_end(void)
{
	if (eng == NULL)
		return;
	nxdn_engine_end(eng);	// the provider closed: no hook runs after this
	ambeVoiceStop();
	eng = NULL;
#if CONFIG_NXDN_TRUNK
	if (trunk) {
		trunk = false;
		nxdn_follow_end(&tr.f);
		tview_seq++;
		__atomic_signal_fence(__ATOMIC_SEQ_CST);
		memset(&tview, 0, sizeof(tview));
		__atomic_signal_fence(__ATOMIC_SEQ_CST);
		tview_seq++;
	}
#endif
}

bool radio_nxdn_running(void)
{
	return eng != NULL;
}

void radio_nxdn_retuned(void)
{
	if (eng != NULL)
		nxdn_engine_retuned(eng);
}

void radio_nxdn_apply(const channel_t *ch, uint16_t number)
{
	nxdn_engine_cfg_t cfg;

	if (eng == NULL || nxdn_engine_tx_state(eng) != AIR_TX_IDLE)
		return;
#if CONFIG_NXDN_TRUNK
	if (trunk)
		return;		// the follower owns the squelch and the frequency
#endif
	params(ch, number, &cfg);
	if (cfg.rate9600 != eng->cfg.rate9600) {
		radio_nxdn_begin(ch, number);	// the mode is the session's: a new rate is a new session
		return;
	}
	nxdn_engine_set(eng, &cfg);
}

// The engine's counters into ours; they restart with each engine, so ours add what moved since the last look
static void count(const nxdn_engine_view_t *ev)
{
	const nxdn_call_stats_t *c = &eng->rx.stats;
	const air_session_stats_t *a = &eng->session.stats;

	stats.rx_calls += ev->rx_calls - rx_calls_base;
	stats.tx_calls += ev->tx_calls - tx_calls_base;
	stats.tx_filler += ev->tx_filler - filler_base;
	rx_calls_base = ev->rx_calls;
	tx_calls_base = ev->tx_calls;
	filler_base = ev->tx_filler;
	stats.frames += c->frames - call_base.frames;
	stats.lich_fail += c->lich_fail - call_base.lich_fail;
	stats.sacch_fail += c->sacch_fail - call_base.sacch_fail;
	stats.facch_fail += c->facch_fail - call_base.facch_fail;
	stats.voice += c->voice - call_base.voice;
	stats.voice_held += c->voice_held - call_base.voice_held;
	stats.fec_bits += c->fec_bits - call_base.fec_bits;
	call_base = *c;
	stats.ran_rejects += eng->rx.rx.ran_rejects - rejects_base;
	rejects_base = eng->rx.rx.ran_rejects;
	stats.rx_chunks += a->rx_chunks - air_base.rx_chunks;
	stats.tx_underruns += a->tx_underruns - air_base.tx_underruns;
	stats.tx_syms += a->tx_syms - air_base.tx_syms;
	air_base = *a;
}

// The engine's configuration as settings: what the screen, the view and the debug link show
static void cfg_settings(const nxdn_engine_cfg_t *c, radio_nxdn_settings_t *out)
{
	out->rate9600 = c->rate9600;
	out->rx_ran = c->rx_ran;
	out->tx_ran = c->tx_ran;
	out->rx_gid = c->rx_gid;
	out->unit_id = c->unit_id;
	out->unit_call = c->tx_call_type == NXDN_CALL_INDIVIDUAL;
	out->tx_dst = c->tx_dst;
	out->emergency = c->emergency;
}

bool radio_nxdn_in_force(radio_nxdn_settings_t *out)
{
	nxdn_engine_t *e = eng;

	if (e == NULL)
		return false;
	cfg_settings(&e->cfg, out);
	return true;
}

// What the screen shows of the parameters: the RANs, the rate and what PTT calls. Those in force while the engine runs
// (a stored channel's own), else the settings
static void settings_view(radio_nxdn_view_t *n)
{
	radio_nxdn_settings_t s = set;

	if (eng != NULL)
		cfg_settings(&eng->cfg, &s);
	n->rx_ran = s.rx_ran;
	n->tx_ran = s.tx_ran;
	n->talk = s.tx_dst;
	n->fit = (uint16_t)radio_nxdn_fit(s.rate9600);
	if (s.unit_call)
		n->flags |= RADIO_NXDN_TALK_UNIT;
	if (s.rate9600)
		n->flags |= RADIO_NXDN_9600;
}

bool radio_nxdn_poll(radio_nxdn_view_t *v)
{
	nxdn_engine_view_t ev;
	radio_nxdn_view_t n;

	if (eng == NULL) {
		n = *v;		// the last call heard stays
		n.flags = 0;
		n.tx = AIR_TX_IDLE;
	} else {
#if CONFIG_NXDN_TRUNK
		if (trunk)
			trunk_service();
#endif
		nxdn_engine_view(eng, &ev);
		count(&ev);
		memset(&n, 0, sizeof(n));
		n.flags = RADIO_NXDN_ON;
		if (ev.rx_active) {
			n.flags |= RADIO_NXDN_RX;
			if (ev.rx_played)
				n.flags |= RADIO_NXDN_PLAYED;
		}
		if (ev.rx.iv || (ev.rx.have_vcall && ev.rx.vcall.cipher != NXDN_CIPHER_NONE))
			n.flags |= RADIO_NXDN_ENC;
		if (ev.rx.late)
			n.flags |= RADIO_NXDN_LATE;
		if (ev.rx.have_vcall && ev.rx.vcall.call_type == NXDN_CALL_INDIVIDUAL)
			n.flags |= RADIO_NXDN_UNIT;
		n.tx = ev.tx;
		n.ran = ev.rx.ran;
		n.src = ev.rx.have_vcall ? ev.rx.vcall.src : 0;
		n.dst = ev.rx.have_vcall ? ev.rx.vcall.dst : 0;
		n.emergency = ev.rx_active && ev.rx.have_vcall && (ev.rx.vcall.cc_opt & NXDN_CC_EMERGENCY) != 0;
#if CONFIG_NXDN_TRUNK
		if (trunk) {
			uint8_t st = tview.state;

			n.trunk = st == NXDN_FOLLOW_HUNT ? RADIO_NXDN_TRUNK_HUNT :
				  st == NXDN_FOLLOW_CONTROL ? RADIO_NXDN_TRUNK_CONTROL :
				  st == NXDN_FOLLOW_VOICE || st == NXDN_FOLLOW_PROBE ? RADIO_NXDN_TRUNK_VOICE :
				  RADIO_NXDN_TRUNK_OFF;
			// On the traffic channel before the call's fields are in: the assignment's
			if (n.trunk == RADIO_NXDN_TRUNK_VOICE && !ev.rx_active) {
				n.dst = tview.dst;
				if (tview.unit_call)
					n.flags |= RADIO_NXDN_UNIT;
			}
		}
#endif
	}
	settings_view(&n);
	bool changed = memcmp(&n, v, sizeof(n)) != 0;
	*v = n;
	return changed;
}

static bool nxdn_no_tx(void)
{
	return eng != NULL && (eng->session.fit & AIR_FIT_TX) == 0;
}

static bool nxdn_tx_prepare(void)
{
	if (eng == NULL || !nxdn_engine_tx_prepare(eng))
		return false;
	voice_tx(true);
	return true;
}

static bool nxdn_tx_go(void)
{
	return eng != NULL && nxdn_engine_tx_go(eng);
}

static void nxdn_tx_stop(void)
{
	if (eng != NULL) {
		voice_tx(false);	// the engine fills the frame on air with silence
		nxdn_engine_tx_stop(eng);
	}
}

static void nxdn_tx_abort(void)
{
	if (eng != NULL) {
		voice_tx(false);
		nxdn_engine_tx_abort(eng);
	}
}

static uint8_t nxdn_tx_state(void)
{
	return eng != NULL ? (uint8_t)nxdn_engine_tx_state(eng) : (uint8_t)AIR_TX_IDLE;
}

static void nxdn_tx_clear(void)
{
	if (eng != NULL) {
		voice_tx(false);
		nxdn_engine_tx_clear(eng);
	}
}

const radio_air_ops_t radio_nxdn_air = {
	radio_nxdn_running, nxdn_no_tx, nxdn_tx_prepare, nxdn_tx_go, nxdn_tx_stop, nxdn_tx_abort, nxdn_tx_state,
	nxdn_tx_clear,
};

void radio_nxdn_stats(radio_nxdn_stats_t *out)
{
	*out = stats;
}

void radio_nxdn_reset_stats(void)
{
	memset(&stats, 0, sizeof(stats));
}

#endif	// CONFIG_NXDN
