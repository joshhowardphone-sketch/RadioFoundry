// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// NXDN conventional channels in the codeplug (docs/spec/nxdn-codeplug.md): the codec from the stored bytes to a plain
// struct the radio core sets the NXDN engine up from. Bytes in, values out: no engine here. Built with CONFIG_NXDN
#ifndef RFOUNDRY_NXDN_CODEPLUG_H
#define RFOUNDRY_NXDN_CODEPLUG_H

#include <stdint.h>
#include <stdbool.h>
#include "codeplug/codeplug.h"

#define NXDN_CP_RAN_MAX		63u
#define NXDN_CP_TX_RAN_SET	0x80u	// a stored TX RAN holds a value (clear: the default)
#define NXDN_CP_TX_RAN_DEFAULT	1u	// the TX RAN where the RX RAN is "every RAN"
#define NXDN_CP_GROUP_DEFAULT	1u	// the group of a channel with no contact
#define NXDN_CP_ID_ALL		0xFFFFu	// the all-call contact's group (every group, every unit)
#define NXDN_CP_UNIT_MAX	65519u	// the IDs above are special (TS 1-B)

// A conventional channel's parameter block (2)
#define NXDN_CP_CONV_LEN	3u
#define NXDN_CP_4800		0x04u	// byte 0: 4800 bit/s, else 9600
enum { NXDN_SQUELCH_RAN, NXDN_SQUELCH_SELECTIVE };
typedef struct {
	bool rate9600;
	uint8_t rx_ran;		// 0: every RAN
	uint8_t tx_ran;
	uint8_t squelch;	// NXDN_SQUELCH_*
} nxdn_conv_t;

// Decode len bytes of a block (a short one, or none, takes the defaults); never fails: a value out of range is read as
// its default
void nxdn_conv_decode(const uint8_t *b, int len, nxdn_conv_t *out);
// The block for c (NXDN_CP_CONV_LEN bytes): a TX RAN equal to its default is stored as "default"
void nxdn_conv_encode(const nxdn_conv_t *c, uint8_t out[NXDN_CP_CONV_LEN]);
// The radio-wide unit ID from the kind's record (len bytes, -1 = none): when unset or out of range the DMR ID where it
// fits, else 1
uint16_t nxdn_unit_id_decode(const uint8_t *b, int len, uint32_t dmr_id);

// What a conventional call is set up from: the channel's block, our unit ID and the talk target
typedef struct {
	nxdn_conv_t conv;
	uint16_t unit_id;
	uint16_t target;	// group or unit
	bool target_unit;	// target is a unit (a private contact)
	uint8_t tx_cipher;	// absent: clear on a system channel
	uint8_t tx_key_id;	// NXDN_KEY_IDS: absent
} nxdn_conv_cfg_t;
// Channel number's set-up from its tag, the radio-wide record and its record ch (read by codeplug_channel); false when
// it isn't a live NXDN channel
bool nxdn_conv_load(uint16_t number, const channel_t *ch, nxdn_conv_cfg_t *out);
// Sets *own_id to the valid system unit ID or zero. Returns whether the system permits transmit.
bool nxdn_system_load(uint8_t system, uint16_t *own_id);
#if CONFIG_NXDN_SCRAMBLER
// Read the matching system key. Zero means missing or invalid.
uint16_t nxdn_system_key(uint8_t system, uint8_t cipher, uint8_t id);
#endif
// Write ch at number as an NXDN channel (channel-modes.md 2.4): the base record in its safe stand-in shape,
// then the tag with conv's block, transmit allowed unless ch->rx_only. A channel that is NXDN already keeps its tag's
// system, fallback, other flags and what its block holds after conv's (codeplug_tag_rewrite), and under a base-own
// tag its record's own mode; else the tag is new.
// Where an NXDN channel is made from the radio's own settings (the VFO, a mode changed for now) or its block edited
bool nxdn_conv_save(uint16_t number, const channel_t *ch, const nxdn_conv_t *conv);

#if CONFIG_NXDN_TRUNK
// A Type-C trunked system's block (5) and channel (6)
#define NXDN_CP_TSYS_LEN	6u
#define NXDN_CP_SYSTEM_ANY	0xFFFFFFu	// system code: any
#define NXDN_TSYS_4800		0x01u		// options: 4800 bit/s, else 9600
#define NXDN_TSYS_NO_LEARN	0x02u		// options: only the programmed channel numbers
#define NXDN_TCH_FOLLOW_ALL	0x01u		// channel block byte 0: every group of the system
#define NXDN_CP_TCC_MAX		8u		// control channels read
#define NXDN_CP_TSITE_MAX	32u		// frequencies of the system read
#define NXDN_CP_TCHAN_MAX	32u		// of them with a channel number
#define NXDN_CP_TGROUPS_MAX	16u		// groups followed (the talk group and the RX group list's)

typedef struct {
	uint32_t system;	// the location ID's system code; NXDN_CP_SYSTEM_ANY: any
	uint8_t ran;		// of the control channel; 0: any
	uint8_t options;	// NXDN_TSYS_*
	uint8_t hang_s;		// on a traffic channel after a call; 0: the follower's default
} nxdn_tsys_t;

void nxdn_tsys_decode(const uint8_t *b, int len, nxdn_tsys_t *out);
void nxdn_tsys_encode(const nxdn_tsys_t *s, uint8_t out[NXDN_CP_TSYS_LEN]);

typedef struct {
	nxdn_tsys_t sys;
	uint16_t unit_id;	// ours: individual calls to or from it are followed
	bool follow_all;
	uint8_t ncc, nsite, nchan, ngroups;
	uint32_t cc_hz[NXDN_CP_TCC_MAX];	// control channels in hunt order
	uint32_t site_hz[NXDN_CP_TSITE_MAX];	// every frequency of the system (control and traffic)
	uint16_t chan_no[NXDN_CP_TCHAN_MAX];	// channel numbers and their frequencies
	uint32_t chan_hz[NXDN_CP_TCHAN_MAX];
	uint16_t groups[NXDN_CP_TGROUPS_MAX];
} nxdn_trunk_cfg_t;

// Channel number's trunked set-up from its tag, its system and its record ch; false when it isn't a live NXDN trunked
// channel on a system of that type
bool nxdn_trunk_load(uint16_t number, const channel_t *ch, nxdn_trunk_cfg_t *out);
// A channel number learned off air (nxdn-trunking.md 5) kept in the system's frequency entry for hz, when that entry
// has no number yet (one entered is never replaced). False when the codeplug couldn't be written (another firmware's
// codeplug, no settings area); true when written or nothing to write. A flash write: the radio task, between calls
bool nxdn_trunk_save_chan(uint8_t system, uint32_t hz, uint16_t chan);
#endif

#endif
