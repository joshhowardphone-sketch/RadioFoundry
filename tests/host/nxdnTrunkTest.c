// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// NXDN Type-C trunked receive (core/nxdn, docs/spec/nxdn-trunking.md): the outbound CAC codec (round trips, the
// symbols it takes, corrected errors, CRC), the control channel messages, control channel frames and trunked traffic
// channel (RTCH) calls through the framer, and the follower against a scripted site: hunting, holding, following,
// learning channel numbers, probing, coming back.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nxdn/nxdn.h"
#include "nxdn/nxdn_rcch.h"
#include "nxdn/nxdn_follow.h"
#include "air/air_syms.h"

static int failures, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint32_t rng_state = 0xC0FFEE;
static uint32_t rng(void)
{
	rng_state ^= rng_state << 13;
	rng_state ^= rng_state >> 17;
	rng_state ^= rng_state << 5;
	return rng_state;
}

static void fill(uint8_t *p, size_t n)
{
	while (n--)
		*p++ = (uint8_t)rng();
}

static void flip_sign(uint8_t *frame, uint16_t k)
{
	air_sym_put(frame, k, (uint8_t)(air_sym_get(frame, k) ^ 2));
}

// ── The CAC ──
static void testCac(void)
{
	nxdn_fec_work_t w;
	uint8_t in[NXDN_CAC_BYTES], out[NXDN_CAC_BYTES], frame[NXDN_FRAME_BYTES], before[NXDN_FRAME_BYTES];
	uint16_t touched = 0, lo = 0xFFFF, hi = 0;
	int errs, fixed = 0, caught = 0;

	// Which symbols the CAC writes: 150, from 18
	memset(frame, 0, sizeof frame);
	fill(in, sizeof in);
	memcpy(before, frame, sizeof frame);
	nxdn_cac_put(frame, in);
	for (uint16_t k = 0; k < NXDN_FRAME_SYMS; k++) {
		uint8_t a = air_sym_get(frame, k), b = air_sym_get(before, k);

		if (a != b) {
			touched++;
			lo = k < lo ? k : lo;
			hi = k > hi ? k : hi;
		}
	}
	CHECK(lo >= NXDN_CAC_SYM && hi < NXDN_CAC_SYM + 150, "CAC symbols %u..%u", lo, hi);
	CHECK(touched > 100, "CAC wrote %u symbols", touched);

	for (int t = 0; t < 200; t++) {
		fill(in, sizeof in);
		nxdn_frame_begin(frame, NXDN_LICH(NXDN_RF_RCCH, 0, 0, NXDN_DIR_OUTBOUND));
		nxdn_cac_put(frame, in);
		errs = nxdn_cac_get(frame, NULL, &w, out);
		CHECK(errs == 0 && !memcmp(in, out, sizeof in), "clean CAC round trip %d (errs %d)", t, errs);
		// A few symbol errors inside the CAC are corrected
		for (int e = 0; e < 4; e++)
			flip_sign(frame, (uint16_t)(NXDN_CAC_SYM + rng() % 150));
		errs = nxdn_cac_get(frame, NULL, &w, out);
		fixed += errs > 0 && !memcmp(in, out, sizeof in);
		// A burst of errors is caught by the CRC (or, rarely, still corrected)
		for (int e = 0; e < 60; e++)
			flip_sign(frame, (uint16_t)(NXDN_CAC_SYM + rng() % 150));
		errs = nxdn_cac_get(frame, NULL, &w, out);
		caught += errs < 0 || !memcmp(in, out, sizeof in);
	}
	CHECK(fixed >= 190, "CAC with 4 symbol errors corrected %d/200", fixed);
	CHECK(caught == 200, "CAC bursts caught %d/200", caught);
	printf("  CAC: 300 bits in symbols %u..%u; 4 errors corrected %d/200\n", lo, hi, fixed);
}

// ── Messages ──
static void testMessages(void)
{
	nxdn_assgn_t a = { 0, NXDN_CALL_GROUP, NXDN_VOICE_9600_EHR, 4321, 5599, 12, 0x2A7 }, b;
	nxdn_site_info_t s = { 0, 0x1234, 0xBEEF, 3, 5, 0x151, 0x3FF }, s2;
	nxdn_cch_info_t c = { 0, NXDN_CCH_CURR, 0x155, 0x2AA }, c2;
	uint8_t cac[NXDN_CAC_BYTES], m[NXDN_SITE_INFO_BYTES];
	const uint8_t *msg[2];
	uint8_t len[2];

	nxdn_assgn_build(&a, m);
	CHECK(nxdn_msg_type(m) == NXDN_MSG_VCALL_ASSGN, "assgn type");
	// Octet 7 holds the 6-bit timer and the channel's top two bits; octet 8 its low eight
	CHECK(m[7] == (uint8_t)(12 << 2 | 0x2A7 >> 8) && m[8] == 0xA7, "assgn octets 7-8 %02X %02X", m[7], m[8]);
	CHECK(nxdn_assgn_parse(m, NXDN_ASSGN_BYTES, &b) && b.cc_opt == a.cc_opt && b.call_type == a.call_type &&
	      b.voice_opt == a.voice_opt && b.src == a.src && b.dst == a.dst && b.timer == a.timer && b.chan == a.chan,
	      "assgn round trip");
	CHECK(!nxdn_assgn_parse(m, 8, &b), "assgn too short");

	s.loc = (1u << 22) | (337u << 5) | 10;		// local: system 337 (the S and P site's ID), site 10
	nxdn_site_info_build(&s, m);
	CHECK(nxdn_site_info_parse(m, NXDN_SITE_INFO_BYTES, &s2) && s2.loc == s.loc && s2.chan_struct == s.chan_struct &&
	      s2.service == s.service && s2.version == s.version && s2.adj_alloc == s.adj_alloc && s2.cc1 == s.cc1 &&
	      s2.cc2 == s.cc2, "site info round trip");
	CHECK(nxdn_loc_system(s.loc) == 337 && nxdn_loc_site(s.loc) == 10, "local location ID");
	CHECK(nxdn_loc_system(0x00ABCDEFu & 0x3FFFFF) == ((0x00ABCDEFu >> 12) & 0x3FF), "global location ID");
	CHECK(nxdn_loc_site((2u << 22) | 0x1234AB) == 0xAB, "regional site");

	c.loc = s.loc;
	nxdn_cch_info_build(&c, m);
	CHECK(nxdn_cch_info_parse(m, NXDN_CCH_INFO_BYTES, &c2) && c2.loc == c.loc && c2.flags == c.flags &&
	      c2.cc1 == c.cc1 && c2.cc2 == c.cc2, "CCH info round trip");

	// Single and dual formats
	memset(cac, 0, sizeof cac);
	cac[0] = NXDN_CAC_SR_HEAD | 5;
	CHECK(nxdn_cac_msgs(cac, msg, len) == 1 && len[0] == 18 && msg[0] == cac + 1, "single format");
	cac[0] = NXDN_CAC_SR_DUAL | 5;
	CHECK(nxdn_cac_msgs(cac, msg, len) == 2 && len[0] == 9 && msg[1] == cac + 10, "dual format");
	// An assignment fits a dual-format half
	nxdn_assgn_build(&a, cac + 10);
	CHECK(nxdn_assgn_parse(msg[1], len[1], &b) && b.chan == a.chan, "assgn in a half");
}

// ── Frames through the framer ──
static uint8_t tx_air[40000];
static uint32_t tx_n;

static void put_frame(const uint8_t *frame)
{
	for (uint16_t i = 0; i < NXDN_FRAME_SYMS; i++)
		tx_air[tx_n++] = air_sym_get(frame, i);
}

static void cc_frame(const uint8_t cac[NXDN_CAC_BYTES])
{
	uint8_t frame[NXDN_FRAME_BYTES];

	memset(frame, 0, sizeof frame);
	nxdn_frame_begin(frame, NXDN_LICH(NXDN_RF_RCCH, 0, 0, NXDN_DIR_OUTBOUND));
	nxdn_cac_put(frame, cac);
	put_frame(frame);
}

static void noise_syms(uint16_t n)
{
	while (n--)
		tx_air[tx_n++] = (uint8_t)(rng() & 3);
}

static struct {
	int cacs, cac_bad, starts, ends, voice;
	uint8_t last_cac[NXDN_CAC_BYTES];
	nxdn_vcall_t vcall;
} got;

static void s_start(const nxdn_call_t *c, void *ctx) { got.starts++; }
static void s_update(const nxdn_call_t *c, void *ctx) { if (c->have_vcall) got.vcall = c->vcall; }
static void s_voice(const uint8_t ehr[NXDN_EHR_BYTES], void *ctx) { got.voice++; }
static void s_end(void *ctx) { got.ends++; }
static void s_cac(const uint8_t cac[NXDN_CAC_BYTES], int errs, void *ctx)
{
	if (errs < 0) {
		got.cac_bad++;
		return;
	}
	got.cacs++;
	memcpy(got.last_cac, cac, NXDN_CAC_BYTES);
}
static const nxdn_call_sink_t sink = { s_start, s_update, s_voice, s_end, s_cac };

static void receive(const air_mode_t *mode, uint8_t ran, bool trunk)
{
	static uint8_t fbuf[NXDN_FRAME_BYTES];
	static int8_t fsoft[NXDN_FRAME_SYMS];
	static nxdn_call_rx_t c;
	air_framer_t fr;

	memset(&got, 0, sizeof got);
	nxdn_call_rx_init(&c, ran, &sink, NULL);
	c.rx.trunk = trunk;
	air_framer_init(&fr, mode, &c.rx, fbuf, fsoft, NXDN_FRAME_SYMS);
	for (uint32_t at = 0; at < tx_n; at += 48) {
		uint8_t hard[12] = { 0 };
		int8_t sv[48];
		uint16_t n = (uint16_t)(tx_n - at < 48 ? tx_n - at : 48);
		air_chunk_t ch = { .t_us = at * 208u, .nsyms = n, .sync_at = -1, .hard = hard, .soft = sv };

		for (uint16_t i = 0; i < n; i++) {
			air_sym_put(hard, i, tx_air[at + i]);
			sv[i] = (int8_t)(air_sym_level(tx_air[at + i]) * 32);
		}
		air_framer_rx(&fr, &ch);
	}
}

// A conventional call's frames, then each frame's LICH made a trunked traffic channel's (RTCH, outbound)
static void rtch_call(const nxdn_vcall_t *v, uint8_t ran, uint16_t nvoice)
{
	static const uint8_t silence[NXDN_EHR_BYTES] = { 0 };
	uint8_t ehr[NXDN_EHR_BYTES];
	nxdn_call_tx_t t;
	uint32_t from;
	uint16_t sent = 0;
	bool ended = false;

	nxdn_call_tx_begin(&t, v, ran, NXDN_DIR_OUTBOUND, true);
	from = tx_n + NXDN_PREAMBLE_SYMS;
	while (!nxdn_call_tx_done(&t)) {
		uint16_t first, n = nxdn_call_tx_ready(&t, &first);

		if (sent == nvoice && !ended) {
			ended = true;
			nxdn_call_tx_end(&t, silence);
			continue;
		}
		if (!n) {
			fill(ehr, sizeof ehr);
			nxdn_call_tx_voice(&t, ehr);
			sent++;
			continue;
		}
		for (uint16_t i = 0; i < n; i++)
			tx_air[tx_n++] = air_sym_get(nxdn_call_tx_syms(&t), (uint16_t)(first + i));
		nxdn_call_tx_sent(&t, n);
	}
	for (uint32_t at = from; at + NXDN_FRAME_SYMS <= tx_n; at += NXDN_FRAME_SYMS) {
		uint8_t frame[NXDN_FRAME_BYTES];
		int lich;

		for (uint16_t i = 0; i < NXDN_FRAME_SYMS; i++)
			air_sym_put(frame, i, tx_air[at + i]);
		lich = nxdn_lich_get(frame, NULL);
		if (lich < 0)
			continue;
		nxdn_frame_begin(frame, NXDN_LICH(NXDN_RF_RTCH, NXDN_LICH_USC(lich), NXDN_LICH_OPT(lich), NXDN_DIR_OUTBOUND));
		for (uint16_t i = 0; i < NXDN_FRAME_SYMS; i++)
			tx_air[at + i] = air_sym_get(frame, i);
	}
}

static void testFrames(void)
{
	nxdn_assgn_t a = { 0, NXDN_CALL_GROUP, NXDN_VOICE_9600_EHR, 4321, 5599, 0, 77 };
	nxdn_vcall_t v = { NXDN_MSG_VCALL, 0, NXDN_CALL_GROUP, NXDN_VOICE_9600_EHR, 4321, 5599, NXDN_CIPHER_NONE, 0 };
	uint8_t cac[NXDN_CAC_BYTES];
	nxdn_assgn_t b;

	// A continuous control channel: 40 frames back to back, each an assignment, between noise
	memset(cac, 0, sizeof cac);
	cac[0] = NXDN_CAC_SR_DUAL | 9;
	nxdn_assgn_build(&a, cac + 1);
	tx_n = 0;
	noise_syms(300);
	for (int i = 0; i < 40; i++)
		cc_frame(cac);
	noise_syms(300);
	receive(&nxdn_air_mode_9600, 9, true);
	// (a frame the noise around them happens to open may fail its CRC: counted, not taken)
	CHECK(got.cacs >= 39 && got.cac_bad <= 2, "control channel: %d CAC (%d bad)", got.cacs, got.cac_bad);
	CHECK(nxdn_assgn_parse(got.last_cac + 1, 9, &b) && b.chan == 77 && b.dst == 5599, "the assignment");
	CHECK(got.starts == 0 && got.voice == 0, "no call from a control channel");
	// Another RAN, and a conventional (not trunked) receiver
	receive(&nxdn_air_mode_9600, 10, true);
	CHECK(got.cacs == 0, "another RAN's CAC taken: %d", got.cacs);
	receive(&nxdn_air_mode_9600, 0, false);
	CHECK(got.cacs == 0, "a conventional receiver took CAC: %d", got.cacs);
	receive(&nxdn_air_mode_9600, 0, true);
	CHECK(got.cacs >= 38, "RAN 0 takes every system's CAC: %d", got.cacs);

	// A traffic channel call (RTCH): heard on a trunked receiver, not on a conventional one
	tx_n = 0;
	noise_syms(400);
	rtch_call(&v, 9, 40);
	noise_syms(1000);
	receive(&nxdn_air_mode_9600, 9, true);
	CHECK(got.starts == 1 && got.ends == 1 && got.vcall.dst == 5599 && got.voice >= 36,
	      "RTCH call: starts %d ends %d dst %u voice %d", got.starts, got.ends, got.vcall.dst, got.voice);
	receive(&nxdn_air_mode_9600, 9, false);
	CHECK(got.starts == 0, "a conventional receiver took an RTCH call");
}

// ── The follower against a scripted site ──
#define CC_A	152300000u
#define CC_B	152442500u
#define T1	151835000u
#define T2	152427500u
#define T3	153035000u
#define SYS	337u
#define LOC	((1u << 22) | (SYS << 5) | 10)

static nxdn_follow_t fo;
static struct { uint32_t hz; uint8_t what; uint16_t id; int n; } tuned;
static uint32_t now;
static bool cc_on_air;		// the site's control channel (CC_B) sends while the receiver is on it

static void h_tune(uint32_t hz, uint8_t what, uint16_t id, void *ctx)
{
	tuned.hz = hz;
	tuned.what = what;
	tuned.id = id;
	tuned.n++;
	nxdn_follow_retuned(&fo, now);
}
static const nxdn_follow_hooks_t hooks = { h_tune };

static void advance(uint32_t ms)
{
	for (uint32_t i = 0; i < ms; i += 20) {
		now += 20;
		if (cc_on_air && tuned.hz == CC_B && !(now % 40)) {
			uint8_t cac[NXDN_CAC_BYTES] = { 9, NXDN_MSG_IDLE };

			nxdn_follow_cac(&fo, cac, 0, now);
		}
		nxdn_follow_tick(&fo, now);
	}
}

static void send_msg(const uint8_t *m, uint8_t len)
{
	uint8_t cac[NXDN_CAC_BYTES] = { 9 };

	memcpy(cac + 1, m, len);
	nxdn_follow_cac(&fo, cac, 0, now);
}

static void send_site(uint16_t cc1, uint16_t cc2, uint32_t loc)
{
	nxdn_site_info_t s = { loc, 0, 0, 1, 0, cc1, cc2 };
	uint8_t m[NXDN_SITE_INFO_BYTES];

	nxdn_site_info_build(&s, m);
	send_msg(m, sizeof m);
}

static void send_assgn(uint16_t dst, uint16_t chan, uint8_t type, uint8_t voice)
{
	nxdn_assgn_t a = { 0, type, voice, 4321, dst, 0, chan };
	uint8_t m[NXDN_ASSGN_BYTES];

	nxdn_assgn_build(&a, m);
	send_msg(m, sizeof m);
}

static void send_assgn_src(uint16_t dst, uint16_t chan, uint16_t src)
{
	nxdn_assgn_t a = { 0, NXDN_CALL_GROUP, NXDN_VOICE_9600_EHR, src, dst, 0, chan };
	uint8_t m[NXDN_ASSGN_BYTES];

	nxdn_assgn_build(&a, m);
	send_msg(m, sizeof m);
}

static void send_call(uint16_t dst, uint8_t type)
{
	nxdn_call_t c;

	memset(&c, 0, sizeof c);
	c.have_vcall = true;
	c.vcall.msg = NXDN_MSG_VCALL;
	c.vcall.call_type = type;
	c.vcall.dst = dst;
	c.vcall.src = 4321;
	nxdn_follow_call(&fo, &c, now);
}

static void testFollower(void)
{
	static const uint32_t cc[] = { CC_A, CC_B };
	static const uint32_t site[] = { CC_A, T1, T2, T3, CC_B };
	static const nxdn_follow_chan_t chans[] = { { 21, T1 } };
	static const uint16_t groups[] = { 5599, 5594 };
	nxdn_follow_cfg_t cfg = { true, SYS, 0, 0, 2, groups, 2, cc, 5, site, 1, chans, 0, 0 };
	nxdn_follow_chan_t tab[NXDN_FOLLOW_CHANS];
	uint32_t learned;
	uint8_t n;

	now = 1000;
	memset(&tuned, 0, sizeof tuned);
	nxdn_follow_begin(&fo, &cfg, &hooks, NULL, now);
	CHECK(fo.view.state == NXDN_FOLLOW_HUNT && tuned.hz == CC_A && tuned.what == NXDN_FOLLOW_TUNE_CONTROL,
	      "hunt starts on the primary");
	// Nothing on the primary: the next, then a pass done, a wait on the first
	advance(700);
	CHECK(tuned.hz == CC_B, "dwell: the second control channel (%u)", tuned.hz);
	advance(700);
	CHECK(tuned.hz == CC_A && fo.waiting, "a pass done: the backoff on the first");
	advance(2100);
	CHECK(fo.view.hunts == 2 && fo.backoff == 4000, "a new pass, backoff doubled (%u)", fo.backoff);
	// The second answers
	advance(700);
	CHECK(tuned.hz == CC_B, "on the second again");
	send_site(0x101, 0, LOC);
	cc_on_air = true;
	CHECK(fo.view.state == NXDN_FOLLOW_CONTROL && fo.view.loc == LOC && fo.view.cc == 1, "held: site %06X",
	      fo.view.loc);
	CHECK(nxdn_follow_chan_hz(&fo, 0x101) == CC_B, "the control channel's number learned");

	// A group not followed; then one with a programmed channel
	send_assgn(1234, 21, NXDN_CALL_GROUP, NXDN_VOICE_9600_EHR);
	CHECK(fo.view.state == NXDN_FOLLOW_CONTROL, "another group not followed");
	send_assgn(5599, 21, NXDN_CALL_GROUP, NXDN_VOICE_9600_EHR);
	CHECK(fo.view.state == NXDN_FOLLOW_VOICE && tuned.hz == T1 && tuned.what == NXDN_FOLLOW_TUNE_GROUP &&
	      tuned.id == 5599, "followed to T1 for 5599");
	send_call(5599, NXDN_CALL_GROUP);
	advance(3000);
	CHECK(fo.view.state == NXDN_FOLLOW_VOICE, "held while the call goes on");
	nxdn_follow_call(&fo, NULL, now);
	advance(300);
	CHECK(fo.view.state == NXDN_FOLLOW_VOICE, "hang after the call's end");
	send_call(5599, NXDN_CALL_GROUP);	// the next transmission on the same channel
	nxdn_follow_call(&fo, NULL, now);
	advance(600);
	CHECK(fo.view.state == NXDN_FOLLOW_CONTROL && tuned.hz == CC_B, "back on the control channel");
	// Its repeated assignment is not followed again at once
	send_assgn(5599, 21, NXDN_CALL_GROUP, NXDN_VOICE_9600_EHR);
	CHECK(fo.view.state == NXDN_FOLLOW_CONTROL, "rejoin guard");
	// Another caller's reply on the same group and channel is a new call: followed at once
	send_assgn_src(5599, 21, 777);
	CHECK(fo.view.state == NXDN_FOLLOW_VOICE && fo.view.src == 777, "a reply from another unit followed");
	send_call(5599, NXDN_CALL_GROUP);
	nxdn_follow_call(&fo, NULL, now);
	advance(600);
	CHECK(fo.view.state == NXDN_FOLLOW_CONTROL, "back after the reply");
	advance(2100);

	// An unknown channel: probed over the site's other frequencies (T2, T3), found on T3
	send_assgn(5594, 40, NXDN_CALL_GROUP, NXDN_VOICE_9600_EHR);
	CHECK(fo.view.state == NXDN_FOLLOW_PROBE && tuned.hz == T2 && tuned.what == NXDN_FOLLOW_TUNE_PROBE_GROUP,
	      "probe starts on T2 (%u)", tuned.hz);
	send_call(777, NXDN_CALL_GROUP);	// another call there
	CHECK(tuned.hz == T3, "another call on T2: T3 next");
	advance(100);
	send_call(5594, NXDN_CALL_GROUP);
	CHECK(fo.view.state == NXDN_FOLLOW_VOICE && nxdn_follow_chan_hz(&fo, 40) == T3 && fo.view.probe_found == 1,
	      "found on T3: channel 40 learned");
	nxdn_follow_call(&fo, NULL, now);
	advance(1600);
	CHECK(fo.view.state == NXDN_FOLLOW_CONTROL, "back after the probed call");
	advance(2100);
	send_assgn(5594, 40, NXDN_CALL_GROUP, NXDN_VOICE_9600_EHR);
	CHECK(fo.view.state == NXDN_FOLLOW_VOICE && tuned.hz == T3, "a learned channel is followed directly");
	// The channel turns to another call: back
	send_call(5594, NXDN_CALL_GROUP);
	send_call(9, NXDN_CALL_GROUP);
	CHECK(fo.view.state == NXDN_FOLLOW_CONTROL && fo.view.wrong_call == 1, "another call on the channel: back");
	advance(2100);

	// A probe that finds nothing: refused, back
	send_assgn(5599, 55, NXDN_CALL_GROUP, NXDN_VOICE_9600_EHR);
	CHECK(fo.view.state == NXDN_FOLLOW_PROBE && tuned.hz == T2, "probe for channel 55 (only T2 left)");
	advance(600);
	CHECK(fo.view.state == NXDN_FOLLOW_CONTROL && fo.view.refused == NXDN_REFUSE_NO_CHAN && fo.view.probe_fail == 1,
	      "nothing found: refused");
	send_assgn(5599, 55, NXDN_CALL_GROUP, NXDN_VOICE_9600_EHR);
	CHECK(fo.view.state == NXDN_FOLLOW_CONTROL, "its repeats not probed again at once");
	advance(2100);
	// Full-rate voice refused; an assignment with no call heard on the channel: back
	send_assgn(5599, 21, NXDN_CALL_GROUP, NXDN_VOICE_9600_EFR);
	CHECK(fo.view.state == NXDN_FOLLOW_CONTROL && fo.view.refused == NXDN_REFUSE_EFR, "EFR refused");
	send_assgn(5599, 21, NXDN_CALL_GROUP, NXDN_VOICE_9600_EHR);
	advance(1300);
	CHECK(fo.view.state == NXDN_FOLLOW_CONTROL, "no call on the traffic channel: back");

	n = nxdn_follow_chans(&fo, tab, NXDN_FOLLOW_CHANS, &learned);
	CHECK(n == 3 && learned == 0x6, "channel table: %u entries, learned %X", n, learned);

	// Another system's site information: hunt on
	advance(2100);
	send_site(0x101, 0, (1u << 22) | (99u << 5) | 1);
	CHECK(fo.view.state == NXDN_FOLLOW_HUNT && fo.view.wrong_sys == 1, "another system: hunting");
	CHECK(fo.view.cc_lost == 0, "no control channel loss while it sent (%u)", fo.view.cc_lost);
	// Lost control channel
	advance(1500);
	CHECK(fo.view.state == NXDN_FOLLOW_CONTROL, "held again (%u)", fo.view.state);
	cc_on_air = false;
	advance(1600);
	CHECK(fo.view.state == NXDN_FOLLOW_HUNT && fo.view.cc_lost == 1, "control channel lost: hunt");
	nxdn_follow_end(&fo);
	CHECK(fo.view.state == NXDN_FOLLOW_OFF, "off");
	printf("  follower: %u follows, %u probes (%u found), %u CAC\n", fo.view.follows, fo.view.probes,
	       fo.view.probe_found, fo.view.cac_ok);
}

int main(void)
{
	printf("nxdnTrunkTest\n");
	testCac();
	testMessages();
	testFrames();
	testFollower();
	printf("nxdnTrunkTest: %d checks, %d failed\n", checks, failures);
	return failures ? 1 : 0;
}
