// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// NXDN conventional channels in the codeplug (nxdn_codeplug.h, docs/spec/nxdn-codeplug.md)
#include <string.h>
#include "config.h"
#include "nxdn/nxdn_codeplug.h"
#include "nxdn/nxdn.h"
#include "codeplug/codeplug_kv.h"
#include "codeplug/codeplug_tag.h"
#include "codeplug/codeplug_records.h"
#include "codeplug/codeplug_keys.h"

#if CONFIG_NXDN

void nxdn_conv_decode(const uint8_t *b, int len, nxdn_conv_t *out)
{
	uint8_t f = len >= 1 ? b[0] : 0u;
	uint8_t rx = len >= 2 ? b[1] : 0u;
	uint8_t tx = len >= 3 ? b[2] : 0u;

	out->squelch = (f & 0x03u) == NXDN_SQUELCH_SELECTIVE ? NXDN_SQUELCH_SELECTIVE : NXDN_SQUELCH_RAN;
	out->rate9600 = (f & NXDN_CP_4800) == 0;
	if (rx > NXDN_CP_RAN_MAX)
		rx = 0;			// every RAN
	out->rx_ran = rx;
	// A TX RAN field: its value when set, else the RX RAN (RAN 1 when that is every RAN); bit 6 set is no value
	if ((tx & 0xC0u) == NXDN_CP_TX_RAN_SET)
		out->tx_ran = (uint8_t)(tx & NXDN_CP_RAN_MAX);
	else
		out->tx_ran = rx != 0 ? rx : (uint8_t)NXDN_CP_TX_RAN_DEFAULT;
}

void nxdn_conv_encode(const nxdn_conv_t *c, uint8_t out[NXDN_CP_CONV_LEN])
{
	uint8_t rx = c->rx_ran <= NXDN_CP_RAN_MAX ? c->rx_ran : 0u;
	uint8_t tx_dflt = rx != 0 ? rx : (uint8_t)NXDN_CP_TX_RAN_DEFAULT;

	out[0] = (uint8_t)((c->squelch == NXDN_SQUELCH_SELECTIVE ? NXDN_SQUELCH_SELECTIVE : NXDN_SQUELCH_RAN) |
			   (c->rate9600 ? 0u : NXDN_CP_4800));
	out[1] = rx;
	out[2] = c->tx_ran == tx_dflt ? 0u : (uint8_t)(NXDN_CP_TX_RAN_SET | (c->tx_ran & NXDN_CP_RAN_MAX));
}

static bool unit_ok(uint32_t id)
{
	return id >= 1u && id <= NXDN_CP_UNIT_MAX;
}

uint16_t nxdn_unit_id_decode(const uint8_t *b, int len, uint32_t dmr_id)
{
	uint32_t id = len >= 2 ? (uint32_t)(b[0] | (b[1] << 8)) : 0u;

	if (unit_ok(id))
		return (uint16_t)id;
	return unit_ok(dmr_id) ? (uint16_t)dmr_id : 1u;
}

// Our unit ID: the channel's (the record's own ID), else the radio-wide NXDN one, else the DMR ID, else 1
static uint16_t unit_id(const channel_t *ch)
{
	uint8_t b[8];

	if (unit_ok(ch->dmr_id))
		return (uint16_t)ch->dmr_id;
	return nxdn_unit_id_decode(b, codeplug_mode_settings(CODEPLUG_KIND_NXDN, b, sizeof b), codeplug_dmr_id());
}

// The talk target from the record's contact (2): a group, a unit, all call; none or an ID out of range = group 1
static void talk_target(const channel_t *ch, uint16_t *target, bool *unit)
{
	contact_t c;
#if CONFIG_DMR
	uint16_t idx = codeplug_channel_talk_contact(ch);	// the contact, else the RX group list's first group
#else
	uint16_t idx = ch->contact;
#endif

	*target = NXDN_CP_GROUP_DEFAULT;
	*unit = false;
	if (idx == 0u || !codeplug_contact(idx, &c))
		return;
	if (c.type == CONTACT_ALL_CALL) {
		*target = NXDN_CP_ID_ALL;
	} else if (c.type == CONTACT_PRIVATE) {
		if (unit_ok(c.id)) {
			*target = (uint16_t)c.id;
			*unit = true;
		}
	} else if (c.id >= 1u && c.id <= 0xFFFFu) {
		*target = (uint16_t)c.id;
	}
}

bool nxdn_conv_load(uint16_t number, const channel_t *ch, nxdn_conv_cfg_t *out)
{
	uint8_t b[NXDN_CP_CONV_LEN + 8u + CODEPLUG_TAG_HEAD_MAX];
	const int cap = (int)(sizeof b - CODEPLUG_TAG_HEAD_MAX);
	int len;

	if (ch->kind != CODEPLUG_KIND_NXDN)
		return false;
	len = codeplug_tag_params(number, ch, b, (uint16_t)cap);
	if (len < 0)
		return false;
	nxdn_conv_decode(b, len < cap ? len : cap, &out->conv);
	out->tx_cipher = len >= 4 ? b[3] : NXDN_CIPHER_NONE;
	out->tx_key_id = len >= 5 ? b[4] : NXDN_KEY_IDS;
	out->unit_id = unit_id(ch);
	talk_target(ch, &out->target, &out->target_unit);
	return true;
}

#if CONFIG_NXDN_TRUNK
static uint32_t rd32(const uint8_t *b, int len, int at)
{
	return len >= at + 4 ? (uint32_t)b[at] | (uint32_t)b[at + 1] << 8 | (uint32_t)b[at + 2] << 16 |
			       (uint32_t)b[at + 3] << 24 : 0u;
}

void nxdn_tsys_decode(const uint8_t *b, int len, nxdn_tsys_t *out)
{
	uint32_t sys = len >= 3 ? (uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 : NXDN_CP_SYSTEM_ANY;

	out->system = sys;
	out->ran = len >= 4 && b[3] <= NXDN_CP_RAN_MAX ? b[3] : 0u;
	out->options = len >= 5 ? (uint8_t)(b[4] & (NXDN_TSYS_4800 | NXDN_TSYS_NO_LEARN)) : 0u;
	out->hang_s = len >= 6 ? b[5] : 0u;
}

void nxdn_tsys_encode(const nxdn_tsys_t *s, uint8_t out[NXDN_CP_TSYS_LEN])
{
	out[0] = (uint8_t)s->system;
	out[1] = (uint8_t)(s->system >> 8);
	out[2] = (uint8_t)(s->system >> 16);
	out[3] = s->ran <= NXDN_CP_RAN_MAX ? s->ran : 0u;
	out[4] = s->options;
	out[5] = s->hang_s;
}

static void add_group(nxdn_trunk_cfg_t *out, const contact_t *c)
{
	uint16_t id;

	if (c->type == CONTACT_PRIVATE || c->id < 1u || c->id > 0xFFFFu)
		return;
	id = c->type == CONTACT_ALL_CALL ? (uint16_t)NXDN_CP_ID_ALL : (uint16_t)c->id;
	for (uint8_t i = 0; i < out->ngroups; i++)
		if (out->groups[i] == id)
			return;
	if (out->ngroups < NXDN_CP_TGROUPS_MAX)
		out->groups[out->ngroups++] = id;
}

bool nxdn_trunk_load(uint16_t number, const channel_t *ch, nxdn_trunk_cfg_t *out)
{
	uint8_t b[24 + CODEPLUG_SYS_HDR];
	codeplug_system_t sy;
	codeplug_sys_entry_t e;
	listen_list_t ll;
	contact_t c;
	int len, at = -1;

	if (ch->kind != CODEPLUG_KIND_NXDN_TRUNK)
		return false;
	len = codeplug_system(ch->system, &sy, b, 24);
	if (len < 0 || sy.type != CODEPLUG_SYSTYPE_NXDN_TRUNK)
		return false;
	memset(out, 0, sizeof *out);
	nxdn_tsys_decode(b, len < 24 ? len : 24, &out->sys);
	out->unit_id = unit_ok(sy.own_id) ? (uint16_t)sy.own_id : unit_id(ch);
	// The system's channels: the control channels in entry order (the hunt order), every frequency (where a probe
	// looks), and the ones with a channel number (nxdn-codeplug.md 5.1)
	while (codeplug_sys_entry_next(&at, ch->system, CODEPLUG_ENTRY_CHANNEL, &e, b, 24) >= 0) {
		uint16_t no = e.len >= 2 ? (uint16_t)(b[0] | (b[1] << 8)) : 0u;
		uint32_t hz = rd32(b, e.len, 2);

		if (hz == 0u)
			continue;
		if ((e.flags & CODEPLUG_ENTRY_CONTROL) != 0 && out->ncc < NXDN_CP_TCC_MAX)
			out->cc_hz[out->ncc++] = hz;
		if (out->nsite < NXDN_CP_TSITE_MAX)
			out->site_hz[out->nsite++] = hz;
		if (no >= 1u && no <= 1023u && out->nchan < NXDN_CP_TCHAN_MAX) {
			out->chan_no[out->nchan] = no;
			out->chan_hz[out->nchan++] = hz;
		}
	}
	// The groups followed: the talk group, then the RX group list's (6)
	if (ch->contact != 0u && codeplug_contact(ch->contact, &c))
		add_group(out, &c);
	if (ch->listen_list != 0u && codeplug_listen_list(ch->listen_list, &ll)) {
		for (uint8_t i = 0; i < ll.count && i < CODEPLUG_LIST_LEN; i++)
			if (codeplug_contact(ll.contacts[i], &c))
				add_group(out, &c);
	}
	len = codeplug_tag_params(number, ch, b, 1);
	if (len < 0)
		return false;
	out->follow_all = len >= 1 && (b[0] & NXDN_TCH_FOLLOW_ALL) != 0;
	return true;
}
#endif

#if CONFIG_NXDN_TRUNK
bool nxdn_trunk_save_chan(uint8_t system, uint32_t hz, uint16_t chan)
{
	uint8_t b[24], raw[CODEPLUG_SYS_ENTRY_HDR + 24], now[sizeof raw];
	codeplug_sys_entry_t e;
	int at = -1, n;

	if (chan < 1u || chan > 1023u || hz == 0u)
		return true;
	while ((n = codeplug_sys_entry_next(&at, system, CODEPLUG_ENTRY_CHANNEL, &e, b, sizeof b)) >= 0) {
		uint16_t key = (uint16_t)(CODEPLUG_KEY_SYS_CHAN + n);
		int len;

		if (e.len < 6u || rd32(b, e.len, 2) != hz)
			continue;
		if ((b[0] | (b[1] << 8)) != 0)
			return true;		// a number there already: entered, or learned before
		len = codeplug_kv_get(key, raw, sizeof raw);
		if (len < (int)CODEPLUG_SYS_ENTRY_HDR + 6 || len > (int)sizeof raw)
			return true;
		memcpy(now, raw, (size_t)len);
		now[CODEPLUG_SYS_ENTRY_HDR] = (uint8_t)chan;
		now[CODEPLUG_SYS_ENTRY_HDR + 1] = (uint8_t)(chan >> 8);
		return codeplug_keys_write_record(key, raw, now, (uint16_t)len);
	}
	return true;
}
#endif

bool nxdn_system_load(uint8_t system, uint16_t *own_id)
{
	codeplug_system_t s;
	uint8_t header[CODEPLUG_SYS_HDR];

	*own_id = 0;
	if (codeplug_system(system, &s, header, 0) < 0 || s.type != CODEPLUG_SYSTYPE_NXDN)
		return false;
	if (unit_ok(s.own_id))
		*own_id = (uint16_t)s.own_id;
	return (s.flags & CODEPLUG_SYS_TX) != 0;
}

#if CONFIG_NXDN_SCRAMBLER
uint16_t nxdn_system_key(uint8_t system, uint8_t cipher, uint8_t id)
{
	codeplug_system_t s;
	uint8_t header[CODEPLUG_SYS_HDR], key[2];

	if (cipher != NXDN_CIPHER_SCRAMBLE || id >= NXDN_KEY_IDS ||
	    codeplug_system(system, &s, header, 0) < 0 || s.type != CODEPLUG_SYSTYPE_NXDN ||
	    codeplug_traffic_key(system, cipher, id, key, sizeof key) != sizeof key)
		return 0;
	uint16_t seed = (uint16_t)(key[0] | (key[1] << 8));
	return seed <= NXDN_SCRAMBLE_KEY_MAX ? seed : 0;
}
#endif

bool nxdn_conv_save(uint16_t number, const channel_t *ch, const nxdn_conv_t *conv)
{
	channel_t c = *ch;
	uint8_t blk[NXDN_CP_CONV_LEN];
	// A channel of the kind already keeps the system it names
	uint8_t system = ch->kind == CODEPLUG_KIND_NXDN ? ch->system : CODEPLUG_SYSTEM_NONE;
	codeplug_tag_t t = { .kind = CODEPLUG_KIND_NXDN, .system = system, .flags = ch->rx_only ? 0u : CODEPLUG_TAG_TX };

	// The safe stand-in: DMR, receive only (the tag carries transmit allowed). Under a tag that says the base record
	// is a channel of its own, codeplug_set_channel keeps that channel's mode instead
	c.kind = CODEPLUG_KIND_NXDN;
	c.system = system;
	c.mode = RADIO_MODE_DMR;
	c.rx_only = true;
	nxdn_conv_encode(conv, blk);
	// A tag of the kind that followed the record keeps its fallback, its other flags and what it stores after this
	// block (an editor's or a later firmware's); else a new one
	return codeplug_set_channel(number, &c) && (codeplug_tag_rewrite(number, c.name, &t, blk, sizeof blk) ||
						     codeplug_tag_write(number, c.name, &t, blk, sizeof blk));
}

#endif	// CONFIG_NXDN
