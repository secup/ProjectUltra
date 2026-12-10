# StreamingDecoder ownership: requested and applied state (2026-12-08)

Status: DESIGN (reviewed before code). Fixes BUG-MODEM-RESET-RACES-DECODE (CTest `ResetFeedRace`: Windows
Release 0/8 crashes synchronous, 4/8 decode-thread arm, 7/8 own-thread arm; TSan 5-6 reports per run on the
decode arm, Mac).

## Problem

`StreamingDecoder::setMode()` and `reset()` run on whatever thread changes the session (the protocol tick on the
main loop, the GUI render thread, the TNC reactor, the decode threads' own callbacks, the idle receiver) and write,
under the ring mutex M (`sync_controller_.ring_.buffer_mutex_`), members the decode thread reads AND writes with no
lock for a whole pass (~250 uses of `waveform_`, ~90 of `connected_`, ~75 of `mode_`, ~55 of `state_` across
`streaming_{decoder,sync_acquisition,ofdm_decode,mcdpsk_decode,burst_interleave}.cpp`). A snapshot cannot fix the
decode thread's own writes; a lock held for a pass recreates the protocol-mutex inversion (INV-LOCK-ORDER-FEED-001)
and stalls the feed. Making the 11 same-chain readers asynchronous breaks them (inventory: setConnected(true) ->
expectFullOFDMAnchorOnce; DISCONNECTED -> setOFDMConfig / endCallBandwidth; the close-grace PONG; transmitPong's
noteConnectMayFollow vs setMode's clear; seedExpectedFrameArrivalAfterSamples' total_fed_ capture).

## Rule

Every member written off the decode thread by `setMode`/`reset` has two copies:
- REQUESTED: written synchronously under M by the caller, as today. Read by the caller's same-chain readers, by the
  other setters (`setOFDMConfig`, `endCallBandwidth`, `expectFullOFDMAnchorOnce`, `seedExpectedFrameArrival...`), and
  by cross-thread getters that report intent.
- APPLIED: the decode thread's member, as today. Read and written only by the decode thread (its owner), no lock.

The owner copies requested -> applied at a boundary, under M, before any decode work: the existing locked block at
the top of `processBuffer` (where `applyPending*` already run). A pending record carries every value computed at
call time; nothing is re-derived at apply.

## Field table

| Members | Requested (caller, under M) | Applied (owner) | Writers today | Readers |
|---|---|---|---|---|
| `mode_`, `connected_` | `req_mode_`, `req_connected_` | `mode_`, `connected_` | setMode (P threads); owner none | owner everywhere; setters/getters -> requested |
| `waveform_` | `pending_waveform_` (built by the caller; latest wins, a superseded one goes to `retired_waveforms_`) | `waveform_` | setMode / setOFDMConfig (SWAP) | owner everywhere; `setCarrierLdpcInterleaver` -> becomes a pending flag applied by the owner |
| decode state: `state_`, `pending_total_cw_`, sync position/correlation/CFO hypotheses, `mc_*` stage state, truncation/ping-window positions, burst/group state (`burst_soft_buffer_`, `burst_predecoded_`, `descriptor_group_size_locked_`, metric templates, group EVM/carrier/CV vectors, provenance, members, unproven start, logical index), anchored-backstop state, `delivered_group_*`, `last_decoded_sync_pos_`, constellation cache, `deferred_future_sync_`, `pending_handshake_mcdpsk_connect_`, `half_open_measurement_snapshot_`, `rung_prior_`, `rung_adopted_pending_`, `sco_tracker_`, `cfo_walk_frame_abs_` | none: the caller posts `pending_decode_reset_` (a flag) | the members | setMode, reset (P); owner | owner only |
| ring/feed-shared: `write_pos_`, `correlation_pos_`, `total_fed_`, `search_floor_abs_*`, `shed_protect_*`, `feed_iter_`, `overflow_events_`, `new_data_available_`, `expect_full_ofdm_anchor_`, `announced_chirp_anchor_` | stay under M (read under M by owner and feeder; the two anchor flags move to the owner's snapshot of the boundary) | — | reset, feed, owner | owner/feeder under M |
| feed-side: `cfo_tracker_` (own mutex), `tone_ack_offset_hz_` | `req_tone_ack_offset_reset_` (flag) | applied at `feedAudio` entry under M, released before the monitor | reset (P); feeder | feeder |
| already atomic (`reset_generation_`, burst-air atomics, SNR/fading/EVM atomics, `connect_frame_plausible_`, `own_ping_keyed_`, handshake flags) | unchanged | — | — | — |

`reset()` keeps, synchronously: `reset_generation_` bump (before M, as now), the ring/feed-shared fields under M,
the SNR/fading/EVM atomics and stats (so the close-grace PONG's `getStats` reads the cleared values),
`idle_noise_snr_estimator_` (verify its sync), and it computes `preserve_anchor_wait` from the REQUESTED
`connected_`/`mode_` at call time and stores the result in the pending record. `setMode()` keeps its atomics
(`connect_frame_plausible_`, `own_ping_keyed_`, handshake flags) synchronous, so `transmitPong`'s later
`noteConnectMayFollow` is never undone by a later apply.

## Cross-thread getters

Getters that report the session's intent read REQUESTED (`isConnected`-like, `getMode`). Getters that report what the
receiver did read PUBLISHED: the owner writes a small struct under M at the boundary and after a decode
(`current_modulation_`, `code_rate_`, `state_ == SYNCED/DECODING` for `isSynced`, constellation). `getStats` and the SNR
getters already read atomics or `stats_mutex_`: unchanged. Each getter's choice is commented at its definition.

Done for `current_modulation_` / `code_rate_` (2026-12-09, BUG-DECODER-MOD-GETTER-UNLOCKED): one atomic word
(`published_data_mode_`) instead of a struct under M - the pair fits in 16 bits, so no reader takes the ring mutex.
Stored after the boundary's applies and at the end of each pass.

## Synchronous mode

The owner is the feeding thread; `processRxBuffer` runs the same boundary apply first (`processBuffer` has it at its
top in both modes, so the apply is the same code). Monitor, replay, `ultra ptx/prx` call setters and decode on one
thread: requested == applied at every boundary; their behaviour is unchanged (CTests `CliLoopback`, the monitor and
replay suites must pass unchanged).

## Re-entrant calls on the decode thread

A callback fired inside a pass (`frame_callback_` at sd:825, ofdm 1005/1796/3227, mcdpsk 781/973, burst 1357;
`ping_callback_` ofdm 1011; `data_sync_accepted_callback_` sync 1059; `chirp_lock_callback_` sync 1293;
`anchored_burst_no_group_callback_` sync 583; `descriptor_mode_change_callback_` ofdm 1565/4193;
`burst_window_anchor_callback_` ofdm 1561; `burst_group_callback_` ofdm 1901, burst 469/1658;
`burst_outcome_unknown_callback_` burst 223; `mc_dpsk_margin_callback_` ofdm 2118/2145;
`mc_dpsk_geometry_callback_` mcdpsk 582) may reach setMode/reset. Those only write requested state, post, and bump the
generation; applied state does not change mid-pass. Rule to verify per site in the code commit: after each callback
the pass either returns, or re-checks `reset_generation_` before touching applied state again (the existing
`resetDuringDecode` / `gen_at_start` checks). A site that does neither is fixed in the same commit and listed.

## Amendments (review 2026-12-08)

1. Composition of several requests before one boundary: mode, connected and waveform - the latest wins (a
   superseded pending waveform is retired under M). setMode writes no decode-state VALUES, only clears and constants
   (SEARCHING, empty buffers, zeroed positions, reset rung prior / SCO tracker / half-open snapshot), accumulated as
   flags (`pending_mode_connected_changed_`, `_ending_session_`, `_disconnected_`) and replayed once at the boundary.
   Decode reset (commit 2): one flag; `preserve_anchor_wait` = the AND over every reset since the last boundary (a
   non-preserving reset clears the wait, a later preserving one cannot bring it back).
2. Call-to-boundary window: setMode moves the ring's search position (`correlation_pos_ = write_pos_`, the search
   floor) at call time, under M, as before; reset() rewinds the ring (commit 2). The owner's absolute positions
   (sync position, pending frame/group positions) are stale until the boundary. Commit 2 audits every owner read of
   the ring under M for a bounds check against the ring's current window (a stale position reads nothing or abandons,
   never out of range) and fixes any that does not.
3. Published getters lag by up to one pass. Their cross-thread consumers that gate TX or the protocol (carrier sense,
   "decoder busy", isSynced users) are listed in commit 2 with the reason a one-pass lag (at most one 50 ms wait or
   one decode pass) is harmless for each.
4. Dual-listen: each StreamingDecoder (primary, listener, idle receiver) has its own boundary on its own decode loop;
   a ModemEngine setter that reaches both decoders posts to each, and each applies at its own boundary.
5. `retired_waveforms_`: the caller's push of a superseded pending waveform and the owner's free are both under M.
6. Test: `ResetFeedRace` arm `waveform` - a connected OFDM receiver decoding real OFDM DATA frames while another
   thread cycles the waveform (MC-DPSK / OFDM_CHIRP / OFDM_NARROW) and the session.

Owner context: a setter applies at once (no posting) when the caller is the owner outside a pass, or no pass has
run yet (`decode_thread_id_` unset): synchronous mode, construction, and tests that set and inspect on one thread
behave exactly as before; a setter called by the owner from a callback inside a pass posts (`in_pass_`).

## Commit 2: what the audits found and changed

- reset() split: the ring, the atomics, the stats, the CFO tracker (own mutex) and the anchor-wait flag reset at the
  call; the decode-owned half (`resetDecodeOwnedLocked`) is posted (`pending_decode_reset_`, the Doppler pool flag
  OR-composed) and applied at the boundary; the tone-ACK offset (feeder-owned) is cleared by the feeder at
  `feedAudio` entry (`tone_ack_offset_reset_requested_`). `configureListener`'s reset of the listener goes through the
  same split. `preserve_anchor_wait` reads the requested session; successive resets AND (a non-preserving one clears
  the flag the next one reads).
- Anchor flags (`expect_full_ofdm_anchor_`, `announced_chirp_anchor_`) are `std::atomic<bool>`, not a boundary
  snapshot: besides the setters, the owner itself writes them mid-pass (ofdm_decode 1718/1729/1827/3331/3356,
  sync_controller 41/339), so a snapshot would leave writer-writer races. Each read is one decision.
- Amendment 2 (ring window): no ring access can go out of range (every index is wrapped, or clamped to
  [oldest, total_fed_]). A position held across a reset reads zeros or wrong-epoch audio. Fixed: the generation the
  pass checks against is taken at the boundary (`pass_generation_`; the mid-pass snapshots at sync_acquisition 487 and
  ofdm_decode 416 missed a reset between the boundary and the snapshot); the burst-member copy and the MC-DPSK
  continuation copy (no check before) abandon on a reset since the boundary; the search cursor and floor computed at the
  call are re-applied at the boundary (`pending_cursor_abs_`: setMode live audio, reset the epoch start, an overflow
  moves it forward), so cursor writes the pass made from stale positions do not survive; the boundary also clears the
  atomics a pass can re-store from stale state (air end, turn end, provisional anchor, last anchor) and the
  frame-arrival prediction (`clearEpochPositionsLocked`) - a stale air end held ACKs through
  `burstAirSamplesRemaining`. The feed's overflow path no longer clears decode-owned buffers on the feeding thread: it
  bumps the generation and posts `pending_overflow_decode_reset_`.
- Amendment 3 (getter lag): no consumer that gates TX or the protocol reads the applied mode/connected/state:
  carrier sense reads only the spectral detector; `isSynced` and `getDecoderModulation/CodeRate` feed displays, the
  monitor and the replay tool. `burstAirSamplesRemaining` / `msSinceLastGroupAnchor` (ACK defer/drop, control retries)
  were exposed to stale re-stores, fixed above.

## Commit 8: the tone-ACK monitor belongs to the feeder (BUG-TONE-MONITOR-ARM-CROSS-THREAD)

The same rule one level down. `ToneBurstAckMonitor` buffers and detects inside `feedAudio`, so the feeding thread
owns it. Arms, re-arms and its three hooks (detection callback, acceptance predicate, in-flight span provider) are
posted under `tone_arm_mutex_` by any thread and applied at `feedAudio` entry, before the append: an arm keeps the
later deadline, a re-arm replaces it, and the deadline is counted from the samples fed when it was called
(`tone_monitor_fed_`), so posting does not shorten or lengthen the window. Other threads read the armed state
(posted or applied) and the detection count from atomics the feeder publishes after each feed. Nothing is called
under the mutex. Found by TSan on the `toneack` arm (Mac, 2026-12-09); the monitor's own sources are unchanged.

## Proof plan

Commit 1: `mode_`/`connected_`/`waveform_` requested/applied (and `setCarrierLdpcInterleaver` as pending). Commit 2:
`reset()` split (decode state as `pending_decode_reset_`, feed-side flag). Each commit: `ResetFeedRace` (0/8 crashes per
arm, Windows Release), full CTest. Then TSan on 3 arms (Mac; bar: 0 reports) and a GUI A/A/B (base, base copy, fix):
connect/disconnect-heavy (repeated short sessions), the close-grace PING, waveform-follow crossings (`--snr-profile`
dip), 500 Hz (`--rx-filter 1250-1750` / narrowband), several seeds each, judged against the A/A spread.
