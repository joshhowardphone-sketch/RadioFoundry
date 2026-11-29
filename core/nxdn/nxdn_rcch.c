// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// NXDN Type-C control channel messages (nxdn_rcch.h). Fields are MSB first from octet 0 bit 7. The message figures
// of TS 1-A (6.4) label a field on the octet where it ends; a 10-bit channel ends an octet and takes the low two bits
// of the one before (docs/spec/nxdn-trunking.md 2, 9).
#include "nxdn_rcch.h"

#if CONFIG_NXDN_TRUNK

#include <string.h>

static uint32_t field(const uint8_t *p, uint16_t at, uint8_t width)
{
	uint32_t v = 0;

	for (uint8_t i = 0; i < width; i++) {
		uint16_t b = (uint16_t)(at + i);

		v = v << 1 | ((p[b >> 3] >> (7 - (b & 7))) & 1u);
	}
	return v;
}

static void put(uint8_t *p, uint16_t at, uint8_t width, uint32_t v)
{
	for (uint8_t i = 0; i < width; i++) {
		uint16_t b = (uint16_t)(at + i);
		uint8_t m = (uint8_t)(0x80u >> (b & 7));

		if ((v >> (width - 1 - i)) & 1u)
			p[b >> 3] |= m;
		else
			p[b >> 3] &= (uint8_t)~m;
	}
}

uint8_t nxdn_cac_msgs(const uint8_t cac[NXDN_CAC_BYTES], const uint8_t *msg[2], uint8_t len[2])
{
	msg[0] = cac + 1;
	if (cac[0] & NXDN_CAC_SR_DUAL) {
		len[0] = len[1] = NXDN_CAC_HALF_BYTES;
		msg[1] = cac + 1 + NXDN_CAC_HALF_BYTES;
		return 2;
	}
	len[0] = NXDN_CAC_MSG_BYTES;
	return 1;
}

uint32_t nxdn_loc_system(uint32_t loc)
{
	switch (NXDN_LOC_CAT(loc)) {
	case NXDN_LOC_GLOBAL:	return (loc >> 12) & 0x3FF;
	case NXDN_LOC_LOCAL:	return (loc >> 5) & 0x1FFFF;
	case NXDN_LOC_REGIONAL:	return (loc >> 8) & 0x3FFF;
	default:		return 0;
	}
}

uint16_t nxdn_loc_site(uint32_t loc)
{
	switch (NXDN_LOC_CAT(loc)) {
	case NXDN_LOC_GLOBAL:	return (uint16_t)(loc & 0xFFF);
	case NXDN_LOC_LOCAL:	return (uint16_t)(loc & 0x1F);
	case NXDN_LOC_REGIONAL:	return (uint16_t)(loc & 0xFF);
	default:		return 0;
	}
}

// ── VCALL_ASSGN: type, CC option, call type and voice call option, source, destination, call timer (6 bits) and the
// channel (10) in octets 7-8 ──
bool nxdn_assgn_parse(const uint8_t *msg, uint8_t len, nxdn_assgn_t *a)
{
	if (len < NXDN_ASSGN_BYTES || nxdn_msg_type(msg) != NXDN_MSG_VCALL_ASSGN)
		return false;
	a->cc_opt = msg[1];
	a->call_type = msg[2] >> 5;
	a->voice_opt = msg[2] & 0x1F;
	a->src = (uint16_t)(msg[3] << 8 | msg[4]);
	a->dst = (uint16_t)(msg[5] << 8 | msg[6]);
	a->timer = (uint8_t)field(msg, 56, 6);
	a->chan = (uint16_t)field(msg, 62, 10);
	return true;
}

void nxdn_assgn_build(const nxdn_assgn_t *a, uint8_t out[NXDN_ASSGN_BYTES])
{
	memset(out, 0, NXDN_ASSGN_BYTES);
	out[0] = NXDN_MSG_VCALL_ASSGN;
	out[1] = a->cc_opt;
	out[2] = (uint8_t)((a->call_type & 7) << 5 | (a->voice_opt & 0x1F));
	out[3] = (uint8_t)(a->src >> 8);
	out[4] = (uint8_t)a->src;
	out[5] = (uint8_t)(a->dst >> 8);
	out[6] = (uint8_t)a->dst;
	put(out, 56, 6, a->timer);
	put(out, 62, 10, a->chan);
}

// ── SITE_INFO: location ID (octets 1-3), channel structure (4-5), service (6-7), restriction (8-10), channel access
// (11-13), version (14), adjacent site allocation (4 bits), the first and second control channels (10 each) ──
bool nxdn_site_info_parse(const uint8_t *msg, uint8_t len, nxdn_site_info_t *s)
{
	if (len < NXDN_SITE_INFO_BYTES || nxdn_msg_type(msg) != NXDN_MSG_SITE_INFO)
		return false;
	s->loc = field(msg, 8, 24);
	s->chan_struct = (uint16_t)field(msg, 32, 16);
	s->service = (uint16_t)field(msg, 48, 16);
	s->version = msg[14];
	s->adj_alloc = (uint8_t)field(msg, 120, 4);
	s->cc1 = (uint16_t)field(msg, 124, 10);
	s->cc2 = (uint16_t)field(msg, 134, 10);
	return true;
}

void nxdn_site_info_build(const nxdn_site_info_t *s, uint8_t out[NXDN_SITE_INFO_BYTES])
{
	memset(out, 0, NXDN_SITE_INFO_BYTES);
	out[0] = NXDN_MSG_SITE_INFO;
	put(out, 8, 24, s->loc);
	put(out, 32, 16, s->chan_struct);
	put(out, 48, 16, s->service);
	out[14] = s->version;
	put(out, 120, 4, s->adj_alloc);
	put(out, 124, 10, s->cc1);
	put(out, 134, 10, s->cc2);
}

// ── CCH_INFO: location ID (octets 1-3), the flags (6 bits) and control channel 1, six spare bits and control
// channel 2 ──
bool nxdn_cch_info_parse(const uint8_t *msg, uint8_t len, nxdn_cch_info_t *c)
{
	if (len < NXDN_CCH_INFO_BYTES || nxdn_msg_type(msg) != NXDN_MSG_CCH_INFO)
		return false;
	c->loc = field(msg, 8, 24);
	c->flags = (uint8_t)field(msg, 32, 6);
	c->cc1 = (uint16_t)field(msg, 38, 10);
	c->cc2 = (uint16_t)field(msg, 54, 10);
	return true;
}

void nxdn_cch_info_build(const nxdn_cch_info_t *c, uint8_t out[NXDN_CCH_INFO_BYTES])
{
	memset(out, 0, NXDN_CCH_INFO_BYTES);
	out[0] = NXDN_MSG_CCH_INFO;
	put(out, 8, 24, c->loc);
	put(out, 32, 6, c->flags);
	put(out, 38, 10, c->cc1);
	put(out, 54, 10, c->cc2);
}

#endif
