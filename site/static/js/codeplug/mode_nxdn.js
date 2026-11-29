// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// The NXDN mode module of the Codeplug Editor (docs/spec/nxdn-codeplug.md): kind 4 (conventional), kind 6 (Type-C
// trunked, receive only) and system type 6 on the channel-mode layer (channelmodes.js). Bytes to fields and back, and the fields the pages show, as data. Talk targets are the
// contact list's: a group contact is a group, a private one a unit.

import { u8, u16, u24, put16, put24, grow } from "./modebytes.js";

export const RAN_MAX = 63, TX_RAN_SET = 0x80, TX_RAN_DEFAULT = 1, RATE_4800 = 0x04;
const SCRAMBLER = 1, SEED_MAX = 32767;
export const UNIT_MAX = 65519, ID_ALL = 0xFFFF;

// The TX RAN a block that leaves it unset sends: the RX RAN, RAN 1 when that is every RAN (0)
const txDefault = (rx) => (rx !== 0 ? rx : TX_RAN_DEFAULT);

// A group is 1 to 65535 and a unit 1 to 65519: a contact out of range calls group 1 (2)
function targetRange(c, problem) {
	const t = c.contact && typeof c.contact === "object" ? c.contact : null;
	if (t && t.type === "group" && t.id > 0xFFFF) problem.warn("contact", "nxdn_group_range");
	if (t && t.type === "private" && t.id > UNIT_MAX) problem.warn("contact", "nxdn_unit_range", { max: UNIT_MAX });
}

// --- Conventional channel (2) ---

export function decodeConv(b) {
	const f = u8(b, 0);
	let rx = u8(b, 1);
	if (rx > RAN_MAX) rx = 0;
	const t = u8(b, 2);
	return {
		rate9600: (f & RATE_4800) === 0,
		squelch: (f & 3) === 1 ? 1 : 0,
		rxRan: rx,
		...(b?.length >= 5 && u8(b, 3) === SCRAMBLER ? { txKeyId: u8(b, 4) } : {}),
		txRan: (t & 0xC0) === TX_RAN_SET ? t & RAN_MAX : txDefault(rx),
	};
}

export function encodeConv(p, prev = null) {
	const v = grow(prev, p.txKeyId != null ? 5 : 3);
	const rx = p.rxRan >= 0 && p.rxRan <= RAN_MAX ? p.rxRan : 0;
	v[0] = (v[0] & ~7) | (p.squelch === 1 ? 1 : 0) | (p.rate9600 ? 0 : RATE_4800);
	v[1] = rx;
	v[2] = p.txRan === txDefault(rx) ? 0 : TX_RAN_SET | (p.txRan & RAN_MAX);
	if (p.txKeyId != null) {
		v[3] = SCRAMBLER;
		v[4] = p.txKeyId;
	} else if (v.length >= 5 && v[3] === SCRAMBLER) {
		v.fill(0, 3, 5);
	}
	return v;
}

// The radio-wide record (1): {unitId: 0 = the radio's DMR ID where it fits, else 1}
export function decodeUnit(b) {
	const id = b && b.length >= 2 ? u16(b, 0) : 0;
	return { unitId: id >= 1 && id <= UNIT_MAX ? id : 0 };
}

// The unit ID a radio with this DMR ID uses when the record leaves it unset (1)
export const unitFallback = (dmrId) => (dmrId >= 1 && dmrId <= UNIT_MAX ? dmrId : 1);

const ranField = (key, label, extra) => ({ key, label, type: "int", min: 0, max: RAN_MAX, ...extra });

export const nxdnKind = {
	id: 4,
	feature: "NXDN",
	systemType: 4,
	optionalSystem: true,
	txKeyOptions(c) {
		return (c.system?.trafficKeys ?? []).map(({ id }) => id).sort((a, b) => a - b);
	},
	contacts: true,
	ownFreqs: true,
	defaultTx: true,
	recordFields: ["contact", "dmrId"],
	flags: {},
	// in the params only when set: the traffic key the channel transmits with
	optionalParams: ["txKeyId"],
	newParams: () => ({ rate9600: true, squelch: 0, rxRan: 0, txRan: TX_RAN_DEFAULT }),
	decode: decodeConv,
	encode: encodeConv,
	fields: () => [
		{ key: "rate9600", label: "editor.nxdn.rate", type: "select", options: () => [[true, "editor.nxdn.rate9600"], [false, "editor.nxdn.rate4800"]] },
		{ key: "squelch", label: "editor.nxdn.squelch", type: "select", options: () => [[0, "editor.nxdn.squelch0"], [1, "editor.nxdn.squelch1"]] },
		ranField("rxRan", "editor.nxdn.rx_ran", { help: "editor.nxdn.ran_any" }),
		// blank: the RX RAN, RAN 1 when that is every RAN
		ranField("txRan", "editor.nxdn.tx_ran", { blank: (p) => txDefault(p.rxRan) }),
	],
	// a transmit key picked: the channel transmits scrambled (Clear: not)
	encryptsTx: (c, p) => p?.txKeyId != null,
	validate(c, p, problem) {
		targetRange(c, problem);
		if (p?.txKeyId != null && !this.txKeyOptions(c).includes(p.txKeyId))
			problem.err("txKeyId", "nxdn_missing_tx_key");
		if (c.dmrId > UNIT_MAX) problem.warn("dmrId", "nxdn_unit_range", { max: UNIT_MAX });
	},
	settings: {
		key: "nxdn",
		decode: decodeUnit,
		encode: (s, prev) => {
			if (!s.unitId) return null;
			const v = grow(prev, 2);
			put16(v, 0, s.unitId);
			return v;
		},
		fields: [{ key: "unitId", label: "editor.nxdn.unit_id", type: "int", min: 0, max: UNIT_MAX, blank: 0, help: "editor.nxdn.unit_id_help" }],
		validate() {},
	},
};

export const nxdnSystem = {
	id: 4,
	label: "editor.nxdn.system_type",
	idLen: 0,
	conventional: true,
	ownIdMax: UNIT_MAX,
	defaultTx: true,
	classes: [],
	newFields: () => ({}),
	decode: () => ({}),
	encode: (_, prev) => grow(prev, 0),
	fields: () => [],
	identity: () => "",
	ownedKeys: () => [],
	validate() {},
	traffic: {
		max: 64,
		columns: [
			{ key: "id", label: "editor.nxdn.key_id", type: "int", min: 0, max: RAN_MAX },
			{ key: "seed", label: "editor.nxdn.seed", type: "int", min: 1, max: SEED_MAX, secret: true },
		],
		decode(v) {
			if (v.length !== 7 || v[1] !== SCRAMBLER) return null;
			const id = u16(v, 2), seed = u16(v, 5);
			return id <= RAN_MAX && seed >= 1 && seed <= SEED_MAX ? { id, seed, flags: v[4] } : null;
		},
		encode(system, { id, seed, flags = 0 }) {
			const v = Uint8Array.of(system, SCRAMBLER, 0, 0, flags, 0, 0);
			put16(v, 2, id);
			put16(v, 5, seed);
			return v;
		},
	},
};

// --- Type-C trunked system (5) and channel (6) ---

export const SYSTEM_ANY = 0xFFFFFF, CHAN_MAX = 1023;
const TSYS_4800 = 0x01, TSYS_NO_LEARN = 0x02, FOLLOW_ALL = 0x01;

export function decodeTsys(b) {
	const sys = b && b.length >= 3 ? u24(b, 0) : SYSTEM_ANY;
	const ran = u8(b, 3);
	return {
		system: sys === SYSTEM_ANY ? null : sys,
		ran: ran <= RAN_MAX ? ran : 0,
		rate9600: (u8(b, 4) & TSYS_4800) === 0,
		noLearn: (u8(b, 4) & TSYS_NO_LEARN) !== 0,
		hangS: u8(b, 5),
	};
}

export function encodeTsys(f, prev = null) {
	const v = grow(prev, 6);
	put24(v, 0, f.system == null ? SYSTEM_ANY : f.system & 0x1FFFF);
	v[3] = f.ran >= 0 && f.ran <= RAN_MAX ? f.ran : 0;
	v[4] = (v[4] & ~3) | (f.rate9600 ? 0 : TSYS_4800) | (f.noLearn ? TSYS_NO_LEARN : 0);
	v[5] = f.hangS & 0xFF;
	return v;
}

export const nxdnTrunkSystem = {
	id: 6,
	feature: "NXDN_TRUNK",
	idLen: 3,
	defaultTx: false,	// receive only: the radio never transmits on it
	newFields: () => ({ system: null, ran: 0, rate9600: true, noLearn: false, hangS: 0 }),
	decode: decodeTsys,
	encode: encodeTsys,
	identity: (f) => `SYS ${f.system == null ? "*" : f.system} · RAN ${f.ran || "*"}`,
	fields: () => [
		{ key: "system", label: "editor.nxdnt.system", type: "int", min: 0, max: 0x1FFFF, any: true, help: "editor.nxdnt.system_help" },
		ranField("ran", "editor.nxdn.rx_ran", { help: "editor.nxdn.ran_any" }),
		{ key: "rate9600", label: "editor.nxdn.rate", type: "select", options: () => [[true, "editor.nxdn.rate9600"], [false, "editor.nxdn.rate4800"]] },
		{ key: "hangS", label: "editor.p25.hold", type: "int", min: 0, max: 255, help: "editor.p25.hold_help" },
		{ key: "noLearn", label: "editor.nxdnt.no_learn", type: "bool", help: "editor.nxdnt.no_learn_help" },
	],
	classes: [
		{
			// Every frequency of the system: the control channels (ticked, tried top to bottom) and the traffic
			// channels, each with its channel number where known (0: the radio finds it)
			cls: 0, name: "nxdn_channels", group: false, control: true,
			newEntry: () => ({ control: false, chan: 0, rxHz: 0, txHz: 0 }),
			decode: () => ({}),
			encode: (e, body) => grow(body, 10),
			fields: [
				{ key: "control", label: "editor.modes.control", type: "bool" },
				{ key: "rxHz", label: "editor.col.rx", type: "freq" },
				{ key: "chan", label: "editor.t3.lcn", type: "int", min: 0, max: CHAN_MAX },
			],
		},
	],
	secret: null,
	ownedKeys: () => [],
	validate(s, f, entries, problem) {
		const nums = entries.filter((e) => e.cls === 0 && e.chan).map((e) => e.chan);
		if (new Set(nums).size !== nums.length) problem.err("entries", "nxdnt_chan_twice");
	},
};

export const nxdnTrunkKind = {
	id: 6,
	feature: "NXDN_TRUNK",
	systemType: 6,
	contacts: true,
	ownFreqs: false,
	defaultTx: false,
	recordFields: ["contact", "rxList"],
	flags: {},
	newParams: () => ({ followAll: false }),
	decode: (b) => ({ followAll: (u8(b, 0) & FOLLOW_ALL) !== 0 }),
	encode: (p, prev) => {
		const v = grow(prev, 1);
		v[0] = (v[0] & ~FOLLOW_ALL) | (p.followAll ? FOLLOW_ALL : 0);
		return v;
	},
	fields: () => [{ key: "followAll", label: "editor.p25.follow_all", type: "bool" }],
	validate: (c, p, problem) => targetRange(c, problem),
};
