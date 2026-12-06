// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// NXDN Type-C control channel messages (docs/spec/nxdn-trunking.md 2): the outbound CAC's layer 3 split into its
// messages, and the messages a listener needs: the voice call assignment, the site's and the control channels'
// information. Section numbers are NXDN TS 1-A's. No RTOS or board call. Build switch CONFIG_NXDN_TRUNK.
#ifndef RFOUNDRY_NXDN_RCCH_H
#define RFOUNDRY_NXDN_RCCH_H

#include <stdbool.h>
#include <stdint.h>

#include "nxdn.h"

#if CONFIG_NXDN_TRUNK

// SR on the outbound RCCH (6.3.1, table 6.3-1): structure in bits 7-6 (bit 7 the head of a superframe, bit 6 two
// messages), the RAN in 5-0
#define NXDN_CAC_SR_HEAD	0x80
#define NXDN_CAC_SR_DUAL	0x40
// A message in the dual format is half the CAC: 72 bits
#define NXDN_CAC_HALF_BYTES	9

// The messages of one CAC (single format: one of 18 octets; dual: two of 9). Returns their count
uint8_t nxdn_cac_msgs(const uint8_t cac[NXDN_CAC_BYTES], const uint8_t *msg[2], uint8_t len[2]);

// Channel (6.5.31): 10 bits, 0 none
#define NXDN_CHAN_NONE		0
#define NXDN_CHAN_MAX		0x3FF

// Location ID (6.5.2, table 6.5-1): category in bits 23-22, then the system code and the site code
#define NXDN_LOC_CAT(l)		(((l) >> 22) & 3)
#define NXDN_LOC_GLOBAL		0	// system 10 bits, site 12
#define NXDN_LOC_LOCAL		1	// system 17 bits, site 5
#define NXDN_LOC_REGIONAL	2	// system 14 bits, site 8
uint32_t nxdn_loc_system(uint32_t loc);
uint16_t nxdn_loc_site(uint32_t loc);

// VCALL_ASSGN (6.4.1, figure 6.4-31): the mandatory part, octets 0-8. The optional location and temporary unit ID
// (individual calls across sites) are not read
typedef struct {
	uint8_t cc_opt;		// NXDN_CC_xxx
	uint8_t call_type;	// NXDN_CALL_xxx
	uint8_t voice_opt;	// NXDN_VOICE_xxx in 2-0, duplex in 4
	uint16_t src, dst;
	uint8_t timer;		// call timer (6.5.32), 6 bits
	uint16_t chan;		// the traffic channel
} nxdn_assgn_t;

#define NXDN_ASSGN_BYTES	9
bool nxdn_assgn_parse(const uint8_t *msg, uint8_t len, nxdn_assgn_t *a);
void nxdn_assgn_build(const nxdn_assgn_t *a, uint8_t out[NXDN_ASSGN_BYTES]);

// SITE_INFO (figure 6.4-53): what the follower uses of it
typedef struct {
	uint32_t loc;		// location ID, 24 bits
	uint16_t chan_struct;	// channel structure information
	uint16_t service;	// service information
	uint8_t version;
	uint8_t adj_alloc;	// adjacent site allocation, 4 bits
	uint16_t cc1, cc2;	// this site's control channels, 0 none
} nxdn_site_info_t;

#define NXDN_SITE_INFO_BYTES	18
bool nxdn_site_info_parse(const uint8_t *msg, uint8_t len, nxdn_site_info_t *s);
void nxdn_site_info_build(const nxdn_site_info_t *s, uint8_t out[NXDN_SITE_INFO_BYTES]);

// CCH_INFO (figure 6.4-55): a site's control channels. Flags: exactly one of them
#define NXDN_CCH_CURR		0x20	// both channels are the site's now
#define NXDN_CCH_NEW		0x10	// cc1 replaces them
#define NXDN_CCH_ADD		0x08	// cc1 is added
#define NXDN_CCH_DEL		0x04	// cc1 is taken away
typedef struct {
	uint32_t loc;
	uint8_t flags;		// NXDN_CCH_xxx, bits 5-2 as on air
	uint16_t cc1, cc2;
} nxdn_cch_info_t;

#define NXDN_CCH_INFO_BYTES	8
bool nxdn_cch_info_parse(const uint8_t *msg, uint8_t len, nxdn_cch_info_t *c);
void nxdn_cch_info_build(const nxdn_cch_info_t *c, uint8_t out[NXDN_CCH_INFO_BYTES]);

#endif
#endif
