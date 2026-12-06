<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) 2026 The RadioFoundry Authors -->

# NXDN trunking (Type-C)

A receive-only subscriber for an NXDN Type-C trunked system (a site with a dedicated control channel). It decodes the
control channel's outbound CAC, holds the control channel, and follows voice call assignments for chosen groups to
the traffic channel, where the conventional call layer ([nxdn.md](nxdn.md)) plays the call; it comes back when the
call ends. Nothing is transmitted. Switch: `CONFIG_NXDN_TRUNK`, which needs `CONFIG_NXDN`
([build-config.md](../build-config.md)). Code:
`core/nxdn/nxdn_frame.c` (the CAC), `core/nxdn/nxdn_rcch.c` (messages), `core/nxdn/nxdn_follow.c` (the follower), the
trunked hooks of `nxdn_rx.c`, `nxdn_call.c` and `nxdn_engine.c`.

Sources: the published NXDN Technical Specifications, TS 1-A version 1.3 (Common Air Interface) and TS 1-C (Type-C
trunking procedures). Clause numbers are TS 1-A's. Facts the extracted figures left open are in 9.

State:

| Part | Written | Host tested | Run on a radio |
|---|---|---|---|
| Outbound CAC: FEC, puncturing, interleave, CRC (1) | yes | yes | no |
| RCCH and RTCH frames through the framer (3) | yes | yes | no |
| Messages: VCALL_ASSGN, SITE_INFO, CCH_INFO, the dual format (2) | yes | yes | no |
| The follower: hunt, hold, follow, probe, return (4) | yes | yes, a scripted site | no |
| The radio core: a trunked NXDN channel (kind 6), its retunes, the UI (6) | yes | no | no |
| The Codeplug Editor: the system type and the channel kind ([nxdn-codeplug.md](nxdn-codeplug.md) 5, 6) | yes | the registry and site tests | |
| Inbound (registration, requests), composite control channels, Type-D | no | | |

## 1. The outbound CAC

An outbound RCCH frame (figure 4.6-2): FSW 20 bits, LICH 16, CAC 300, then the post and collision control fields
(48). The LICH says RF channel type RCCH (`00`), functional channel CAC (`00`) and outbound. Everything but the FSW and
post field is scrambled as on a traffic frame (4.6).

| Step | Value |
|---|---|
| Information | SR (8 bits), layer 3 (144), 3 null bits: 155 |
| CRC | 16 bits, x¹⁶ + x¹² + x⁵ + 1, register all ones, over the 155 (4.5.5) |
| Coder input | 155 + 16 + 4 tail = 175 |
| Code | rate 1/2, K = 5, G1 = 1 + D³ + D⁴, G2 = 1 + D + D² + D⁴ (the SACCH's) |
| Puncturing | period 7: G1 1111111, G2 1011101 (X4 and X12 of every 14 erased): 350 to 300 |
| Interleave | written in rows of 12, read by columns (25 x 12) |

`nxdn_cac_get` gives the SR and the 18 octets of layer 3, or -1 when the CRC fails. The decoder's memory
(`nxdn_fec_work_t`) grows to 175 decisions and 350 soft values with the switch on.

## 2. Messages

The SR (6.3.1): bit 7 the head of a superframe, bit 6 the dual format, bits 5-0 the RAN. In the single format the
layer 3 is one message of 18 octets; in the dual format two of 9. Octet 0 is F1, F2 and the 6-bit message type.

| Message | Type | Fields read |
|---|---|---|
| VCALL_ASSGN | `04` | CC option, call type, voice call option, source, destination, call timer (6 bits), channel (10 bits, octets 7-8) |
| SITE_INFO | `18` | location ID (octets 1-3), channel structure, service, version, adjacent site allocation, first and second control channel |
| CCH_INFO | `1A` | location ID, the flags (current, new, add, delete), control channel 1 and 2 |
| IDLE | `10` | |
| DISC | `11` | on a traffic channel: the call ends, as TX_REL |

The location ID (6.5.2): category in bits 23-22; global 10 bits of system and 12 of site, regional 14 and 8, local
17 and 5. `nxdn_loc_system` and `nxdn_loc_site` split it.

## 3. Receive

With `nxdn_rx_t.trunk` (the engine's `cfg.trunk`) the head hook also takes:

| Frame | Result |
|---|---|
| RCCH, outbound, all outer LICH symbols | its CAC decoded; a CAC of another RAN (CRC held) refused as a SACCH would be; the frame goes to the call layer, which hands the CAC to its sink (`cac`) and ends any call |
| RTCH (a trunked traffic channel) | as an RDCH frame: the call layer plays it |

A conventional receiver takes neither. The engine hands the CAC on (`rx_cac`) and reports every call's fields on a
trunked channel, played or not, and its end (`rx_call`): what the follower watches.

## 4. The follower

`nxdn_follow_t`, placed by the caller. Pure: time comes in as a millisecond tick on every call, retunes go out through
`nxdn_follow_hooks_t.tune`. About 2.9 KB of code on Cortex-M4 (`-Os`), 0.7 KB more for the messages.

| State | What it does | Leaves |
|---|---|---|
| HUNT | tunes the control channel candidates (`cfg.cc_hz`) in turn, from the last that answered | a CAC decodes: CONTROL |
| CONTROL | reads every CAC; learns channel numbers; follows assignments it wants | an assignment followed: VOICE or PROBE. No CAC for 1.5 s, or a site information naming another system: HUNT |
| VOICE | the call layer plays the call | the call ended and nothing more for 0.5 s (hang: a reply is usually assigned anew on the control channel, which the follower can't see from the traffic channel), no call within 1.2 s of the tune, another call on the channel, 120 s: CONTROL |
| PROBE | looks for the assigned call on the site's other frequencies (5) | found: VOICE; none: CONTROL, refused NO_CHAN |

Hunting: 600 ms on a candidate with nothing decoded; after a whole pass, a wait on the first, 2 s doubled each pass up
to 30 s.

Following an assignment: group calls (broadcast, conference) to a group in `cfg.groups` (or every group with
`NXDN_FOLLOW_ALL_GROUPS`, or to all, `FFFF`); individual calls to or from `cfg.unit_id` unless `NXDN_FOLLOW_NO_UNIT`.

| Assignment | Result |
|---|---|
| 9600 bit/s full-rate voice (EFR) | refused EFR: the vocoder plays half rate |
| Its channel has a frequency | `tune(hz, GROUP or UNIT, destination)`: VOICE |
| No frequency, learning on | PROBE |
| No frequency, and nothing to probe or `NXDN_FOLLOW_NO_LEARN` | refused NO_CHAN |
| A call left (or a probe that failed) | its repeated assignments (same channel, group and caller) are not followed for 2 s; another caller's reply is |

## 5. Channel numbers

Type-C names a channel by a 10-bit number (6.5.31); its frequency is in the system's programming, not on the air. The
follower keeps a table of 32 numbers and frequencies: the programmed ones (`cfg.chan`, never replaced) and the ones
it learns:

| Learned from | How |
|---|---|
| SITE_INFO with one control channel, or CCH_INFO "current" with one | that number is the control channel held |
| A probe | an assignment to a number with no frequency: each frequency of the site (`cfg.site_hz`) that is not a control channel's and not already in the table is tuned in turn, with the call's squelch, for 500 ms (900 ms at 4800 bit/s: a late entry needs a superframe). The one whose call has the assignment's destination and type is that number's |

A learned entry that disagrees with a newer observation is replaced; a frequency carries one learned number. The
first call on a channel not yet learned is joined late (by up to a probe per frequency); later ones are followed at
once. `nxdn_follow_chans` gives the table so the caller can show or keep it.

## 6. The radio core

`core/radio/radio_nxdn.c` runs a trunked NXDN channel (kind 6, [nxdn-codeplug.md](nxdn-codeplug.md) 6) the way
`radio_p25.c` runs a P25 one ([p25-trunking.md](p25-trunking.md) 7), receive only:

| Step | What happens |
|---|---|
| Read | `radio_nxdn_take` makes the channel NXDN, as a conventional one |
| Begin | `nxdn_trunk_load` reads the system; the engine runs with `cfg.trunk`, the system's rate and RAN, transmit inhibited. The follower starts (its first tune asked) |
| CAC, calls | the engine's `rx_cac` and `rx_call` hooks hand them to the follower in the provider's task |
| Retune | the `tune` hook records the request; at its next poll the radio task tunes the receiver (12.5 kHz, no tone), sets the engine's group squelch (`rx_gid`: the group for a group call or its probe, 65535 for an individual call, 0 on the control channel), tells the engine, then the follower. A frequency outside the board's receive bands or in a listen-only band is not tuned (`trunk_untuned`) |
| Timers | the radio task ticks the follower at every poll |
| PTT | refused, "RX only" (`TXDENY_RX_ONLY`) |
| Scan | a stop (`scan_listens`): its control channel decoded counts as the carrier, kept for 2.5 s (`RADIO_SCAN_NXDNT_DWELL_MS`) in case a call it follows is assigned; following one, or probing for its frequency, holds the stop. A stop with no control channel goes on after the dwell. A channel per site scans several sites |
| Dual watch | never one of its two channels: the watch alternates faster than a control channel can be read |
| Learned channel numbers | kept: each one learned goes into the codeplug's frequency entry for its frequency (`nxdn_trunk_save_chan`) when that entry has none, one per poll while on the control channel. A number entered is never replaced. `trunk_keep_fails` counts the ones the codeplug couldn't take (another firmware's codeplug) |

One task at a time runs the follower without a lock, as P25's (each sets its own flag, then looks at the other's);
the provider's task drops a CAC or call it can't hand over (`trunk_skips`). Memory: the follower, its configuration
and the system read, about 1.6 KB of RAM beside the engine.

What the user sees (`radio_nxdn_view_t.trunk`): Home's talk line says "Finding system" while hunting, "Control channel" on
the control channel ("RX only" means the follower isn't running), then once a call was followed the last call's
group dimmed ("TG 2500") until the next one. A group or unit with a contact of the same ID shows the contact's
name instead, and "Following TG 5599" (or "ID") on a traffic channel, the assignment's group until the call's own
fields are in. The channel numbers learned are RAM only (`radio_nxdn_trunk_chans`).

## 7. Tests

| Test | Covers |
|---|---|
| `tests/host/nxdnTrunkTest.c` | the CAC: where it sits, round trips, 4 symbol errors corrected, bursts caught by the CRC; the messages and the dual format; a continuous control channel through the framer: CAC taken, another RAN refused, a conventional receiver taking none; an RTCH call heard on a trunked receiver only; the follower against a scripted site: hunting and backoff, holding, the control channel's number learned, groups followed and not, hang, rejoin, a probe that finds the channel and one that finds none, a learned channel followed at once, another call on the channel, EFR, another system, the control channel lost |

## 8. Not written

Inbound signaling (registration, group registration, voice requests) and transmit; composite control channels
(RTCH_C); Type-D (IDAS); adjacent sites and roaming; data calls; a debug link view of the follower; a host test of
the trunked scan stop; a radio core host test (`radioCoreTest`) of the trunked channel.

## 9. Not confirmed

| Item | Assumed | Where |
|---|---|---|
| The order of the CAC's information bits | SR, layer 3, then the 3 null bits, all under the CRC | 4.5.4 |
| The field figures' octet labels | a field is labeled on the octet where it ends: a 10-bit channel takes the low 2 bits of the octet before | figures 6.4-31, 6.4-53, 6.4-55 |
| SITE_INFO's location ID | octets 1-3 | figure 6.4-53 |
| The SR's structure bits | bit 7 the head of a superframe, bit 6 the dual format | table 6.3-1 |
| A dual-format message | each half is 9 octets | 6.3 |
| Calls on a traffic channel | the call layer's conventional rules (VCALL, TX_REL), with DISC also ending a call | TS 1-C |
