#pragma once

#include <cmath>

#include "gui/modem/modem_engine.hpp"
#include "protocol/protocol_engine.hpp"

#include <functional>
#include <variant>
#include <vector>

namespace ultra {
namespace gui {

// wireModemToProtocol — the SINGLE place the modem (ModemEngine) is bound to the protocol
// (ProtocolEngine). BOTH frontends (the GUI app and headless ultra_tnc) call this, so the
// modem->protocol forwarding lives in exactly ONE spot: RX-data, burst-group delivery,
// data-sync acceptance and tone-burst GROUP_ACK.
//
// Why this exists: the GUI and ultra_tnc both own a ModemEngine; a frontend that re-wires
// a *subset* of the callbacks by hand (e.g. missing setBurstGroupCallback +
// setToneBurstAckCallback) decodes burst frames it never assembles/delivers/ACKs, so file
// transfer times out. Centralizing the binding makes that whole divergence class
// structurally impossible: add a forwarding here once, both frontends get it.
//
// Frontend-specific REACTIONS are deliberately NOT in this binding — status callbacks
// stay frontend-owned (GUI: UI log lines; TNC: operator log), and the optional
// `after_rx_data` hook lets a frontend observe each decoded frame AFTER the core protocol
// forwarding (GUI: monitor-mode log + adaptive advisory) without re-implementing the core;
// `before_rx_data` observes it before (StationCore's ACK staircase, which the reply reads).
struct ModemProtocolFrontendHooks {
    // channel_db: the frame's channel SNR (dB on the dial, INV-SNR-SCALE-001) when it is a frame of
    // this link and measured one, else NaN; a burst group's: its members' linear power mean.
    using RxObserver = std::function<void(const Bytes& data, float snr_db, float fading,
                                          SNRSource snr_source, bool used_for_quality,
                                          float channel_db)>;
    // Fires BEFORE the protocol handles a decoded frame (onRxData, onBurstGroupReceived): an
    // observer whose state the reply to THIS frame reads - StationCore's tone-ACK staircase, which
    // the CONNECT_ACK keyed inside onRxData and a group's ACK keyed inside onBurstGroupReceived
    // take their symbol length from (BUG-CONNECT-ACK-TONE-STALE-STAIRCASE: fed after onRxData, a
    // station's first tone CONNECT_ACK went out on the staircase's 25 ms start value).
    RxObserver before_rx_data;
    // Fires after the core RX-data -> protocol forwarding (SNR measurement + onRxData).
    // GUI uses it for monitor-mode logging + adaptive advisory; the TNC for frame telemetry.
    RxObserver after_rx_data;
};

// An event's capture time (StationClock::ms, never negative) on the protocol's modem clock.
inline uint64_t rxEventMs(int64_t rx_ms) { return rx_ms > 0 ? static_cast<uint64_t>(rx_ms) : 0; }

// Which per-frame consumers a frame's evidence reaches, by how it arrived. ONE table, so the choice is
// explicit, not an accident of the delivery path (docs/ARCHITECTURE_PLAN.md, the per-frame pipeline).
// Today's sets, unchanged from the three paths this replaced (2026-12-12):
// - a decoded lone frame: its channel SNR and its fading evidence (its Doppler coherence and channel
//   quality ride the front end's scalar reading, on_frame's use_quality, not this evidence);
// - a lone frame that failed: its fading evidence only;
// - a burst group's members: channel SNR, fading, and the EVM selector's per-frame EVM / carriers /
//   temporal CV.
enum class FrameEvidenceKind { LoneDecoded, LoneFailed, GroupMember };
struct FrameEvidenceConsumers {
    bool channel_snr;
    bool fading;
    bool evm_selector;
};
constexpr FrameEvidenceConsumers frameEvidenceConsumers(FrameEvidenceKind kind) {
    switch (kind) {
        case FrameEvidenceKind::LoneDecoded: return {true, true, false};
        case FrameEvidenceKind::LoneFailed: return {false, true, false};
        case FrameEvidenceKind::GroupMember: return {true, true, true};
    }
    return {false, false, false};
}

// One delivery's frames (a lone frame, or a group's members) into the protocol's per-frame consumers.
// proven: the evidence is this link's (a lone frame: its addresses or session CRC; a group: a member's
// CRC or the descriptor's; a failed frame: its MC-DPSK position) - nothing enters a pool unproven, the
// EVM selector excepted (it reads its own per-group provenance, finalizeGroupEvmSnr). channel_level:
// the scale the frames' channel SNRs read on. Phase order is the replaced paths': every frame's channel
// SNR, then every frame's fading, then the EVM vectors (the pools are independent; the order keeps the
// engine trace's record order).
inline void feedFrameEvidence(protocol::ProtocolEngine& protocol, const rx_event::FrameEvidence* frames,
                              size_t n, FrameEvidenceKind kind, bool proven, ReadingLevel channel_level) {
    const FrameEvidenceConsumers use = frameEvidenceConsumers(kind);
    if (use.channel_snr && proven) {
        for (size_t i = 0; i < n; ++i) {
            if (frames[i].channel.estimated()) protocol.addChannelSnr(frames[i].channel, channel_level);
        }
    }
    // Every present frame of the link reports, decoded or not, so no frame is a survivor the class
    // must discount: each is vouched above its knee (fading_cfar::Evidence::above_knee). A group's
    // members share its capture time: their span reads short, never long (FadingVerdictPool).
    if (use.fading && proven) {
        for (size_t i = 0; i < n; ++i) {
            protocol.noteFrameFadingEvidence(frames[i].fading, rxEventMs(frames[i].rx_ms), frames[i].decoded,
                                             frames[i].above_knee);
        }
    }
    if (use.evm_selector) {
        std::vector<float> evms;
        std::vector<FrameCarrierReadings> carriers;
        std::vector<float> temporal_cvs;
        for (size_t i = 0; i < n; ++i) {
            evms.push_back(frames[i].evm_snr_db);
            carriers.push_back(frames[i].carriers);
            temporal_cvs.push_back(frames[i].temporal_cv);
        }
        protocol.setBurstFrameEvms(evms, carriers);
        protocol.setBurstFrameTemporalCvs(temporal_cvs);
    }
}

inline void wireModemToProtocol(ModemEngine& modem,
                                protocol::ProtocolEngine& protocol,
                                ModemProtocolFrontendHooks hooks = {}) {
    // Core RX-data path: every decoded frame -> SNR/channel-quality measurement + onRxData.
    // The frontend hook observes afterwards (no duplication of the core forwarding).
    // (hooks captured by copy here AND in the burst-group binding below — both delivery
    // paths must feed the frontend's SNR observation.)
    // INV-RX-EVENT-001: the receiver's output is ONE event stream (rx_event.hpp); each handler below
    // reads its event's evidence, never the engine's last-group accessors (valid only during the
    // emit). Same thread and order as the per-kind callbacks this replaced (slice 5a).
    auto on_frame = [&modem, &protocol, hooks](const rx_event::Frame& frame) {
            // A control reply goes out on the waveform its request arrived on
            // (BUG-REPLY-ON-WRONG-WAVEFORM): before the frame (the reply is built inside onRxData).
            protocol.noteRxFrameMcDpsk(frame.evidence.mcdpsk, frame.evidence.mcdpsk_mod);
            const Bytes& data = frame.data;
            const bool physical_turn_complete = frame.physical_turn_complete;
            const SnrReading& reading = frame.reading;
            // The frame's own reading (INV-SNR-READING-001), not getStats(): its live overlay
            // is the primary decoder's last OFDM reading, which it put on frames the other
            // dual-listen decoder delivered (BUG-SNR-READING-OVERLAY).
            const float snr_db = reading.db;
            const SNRSource snr_source = reading.source;
            // The fading reading of the decoder that decoded the frame (SnrReading::fading_index), NaN
            // when it measured none: a decoder that never measured one (dual-listen's MC-DPSK decoder
            // in a fallback spell) would otherwise tell the connection the channel was AWGN
            // (BUG-FOLLOW-SPELL-FADING-AWGN), and the primary's reading on another decoder's frame was
            // the wrong decoder's (BUG-IDLE-RECEIVER-CONNECT-NO-FADING).
            const float measured_fading = reading.fading_index;
            // A reading of a stranger's frame (another QSO, a third station in ours) is not a reading
            // of this link: it sets no SNR and enters no pool (A4).
            const bool our_link = protocol.rxFrameMeasuresOurLink(data);
            const bool use_quality = our_link && protocol.shouldUseRxFrameForChannelQuality(data);
            const bool snr_data_aided = reading.data_aided;
            // One SNR feed per frame: setChannelQuality sets the same scalar and adds the frame's
            // pool reading with its fading; calling both entered a quality frame twice
            // (BUG-CONNECT-POOL-DOUBLE-INSERT).
            if (our_link && !use_quality) {
                protocol.setMeasuredSNR(snr_db, snr_source, snr_data_aided);
            }
            // The frame's channel SNR (one scale, INV-SNR-SCALE-001) and its fading evidence
            // (INV-FADING-VERDICT-001), every frame of this link whatever carried it, before onRxData
            // (the reply to it reads the pools).
            feedFrameEvidence(protocol, &frame.evidence, 1, FrameEvidenceKind::LoneDecoded, our_link,
                              reading.level);
            {
                // Whose path each SNR reading measured (the transmitter, by the frame's src_hash;
                // a frame without a v2 header - compact data - is the session pair's by its CRC).
                const auto h = protocol::v2::parseHeader(data);
                LOG_MODEM(DEBUG, "SNR feed: %s src=%06X dst=%06X %.1f dB %s %s%s fading=%.2f physical=%.1f%s",
                          h.valid ? protocol::v2::frameTypeToString(h.type) : "compact",
                          h.valid ? static_cast<unsigned>(h.src_hash) : 0u,
                          h.valid ? static_cast<unsigned>(h.dst_hash) : 0u, snr_db,
                          snrSourceToString(snr_source), readingLevelToString(reading.level),
                          snr_data_aided ? " data-aided" : "", measured_fading, reading.physical_db,
                          use_quality ? " (quality)" : "");
            }
            if (use_quality) {
                protocol.setChannelQuality(snr_db, measured_fading, snr_source, snr_data_aided);
                // Doppler coherence (Good/Moderate discriminator) — refines the channel
                // classification once enough OFDM data has pooled (see design doc). The
                // approximate dopplerHz readout rides the same feed (retx trough-pacing
                // deferral only — docs/RETX_PACING_DESIGN_2026_07_03.md).
                protocol.setChannelCoherence(frame.evidence.doppler_score, frame.evidence.doppler_hz,
                                             frame.evidence.doppler_valid);
            }
            // MC-DPSK rate change: the receiver's controller needs the constellation of the
            // frame BEFORE onRxData, which may emit the end-of-turn ACK carrying its command.
            // The rung is the frame's own (its decoder's latch when it decoded; the dispatcher
            // delivers it after later frames may have moved the latch, INV-RX-THREAD-001).
            if (modem.getWaveformMode() == protocol::WaveformMode::MC_DPSK) {
                protocol.noteRxMcDpskModulation(frame.evidence.mcdpsk ? frame.evidence.mcdpsk_mod
                                                                      : modem.lastMcDpskRxModulation());
            }
            // A CONNECT to this station opens the call on its chirp's bandwidth (the modem took it
            // from the decoder that heard it, before this delivery): the CONNECT_ACK and the
            // negotiation follow it (BUG-STICKY-NARROWBAND-DETECTION; the PING's chirp did this
            // until 2026-12-10).
            protocol.noteInboundCallBandwidth(data, modem.narrowbandCall());
            const float channel_db =
                (our_link && frame.evidence.channel.estimated()) ? frame.evidence.channel.db : NAN;
            if (hooks.before_rx_data) {
                hooks.before_rx_data(data, snr_db, measured_fading, snr_source, use_quality, channel_db);
            }
            protocol.onRxData(data, physical_turn_complete);
            if (hooks.after_rx_data) {
                hooks.after_rx_data(data, snr_db, measured_fading, snr_source, use_quality, channel_db);
            }
        };

    // §14.27: a decoded interleaved burst delivered as a unit -> protocol burst transport
    // (deliver-once + one tone ACK per group), for every front end.
    auto on_group = [&protocol, hooks](const rx_event::Group& group) {
            const uint16_t group_seq = group.group_seq;
            const std::vector<Bytes>& frames = group.frames;
            const bool all_ok = group.all_ok;
            const float quality = group.quality;
            const uint16_t frame_mask = group.frame_mask;
            const uint8_t group_size = group.group_size;
            const bool geometry_proven = group.geometry_proven;
            // The group's channel SNRs speak for this link only where a CRC proves the group: a
            // member decoded (its session-seeded CRC places the group and names the link) or the
            // descriptor did (geometry_proven) - the provenance the group EVM already requires
            // (finalizeGroupEvmSnr). A group found by frame structure alone, nothing decoded, may be
            // another station's, or frames the receiver located wrongly: a 500 Hz group on ITU Good
            // read -7 dB on a 5 dB channel (SnrTruthOfdm, BUG-GROUP-CHANNEL-SNR-UNPROVEN).
            const bool group_proven = frame_mask != 0 || geometry_proven;
            // BUG-ACK-STAIRCASE-FADE-BIN: burst-as-unit delivery bypasses
            // setRawDataCallback, so without this the frontend's SNR observation starves
            // during file transfers — the GUI's ACK-duration cache would hold the stale
            // handshake reading and the fast ACK would never engage. Feed the hook from the
            // modem's per-frame decode stats — the group's logical frames updated them
            // (frame_callback_ fires per frame, streaming_burst_interleave.cpp)
            // BEFORE this group callback. Must run BEFORE onBurstGroupReceived: that
            // call emits THIS group's tone-burst ACK, whose duration reads the
            // cache. Data payload is not re-forwarded (the protocol gets the frames
            // below); used_for_quality=false — protocol channel-quality/coherence stay
            // on their existing paths, this is frontend observation only.
            if (hooks.before_rx_data || hooks.after_rx_data) {
                // NaN when the decoder measured none: the ACK staircase skips it
                // (BUG-ACK-STAIRCASE-UNMEASURED-FADING), as setChannelQuality does above.
                const float measured_fading = group.fading_index;
                // stats.snr_db/snr_source are stats-queue-drained and stay stale on
                // this path (measured: frozen at the handshake mcdpsk reading while
                // fading updated live) — the decoder's lock-free last-broadband
                // atomics are the honest per-logical-frame feed.
                const float group_snr_db = group.snr_db;
                const SNRSource group_snr_source = group.snr_source;
                // The group's channel SNR: its members' linear power mean (a dB mean reads a
                // faded group low), the members that measured one (each its own LTS reading).
                double group_lin = 0.0;
                int group_n = 0;
                for (const rx_event::FrameEvidence& m : group.members) {
                    const snr_scale::ChannelSnr& c = m.channel;
                    if (!group_proven || !c.estimated()) continue;
                    group_lin += std::pow(10.0, static_cast<double>(c.db) / 10.0);
                    ++group_n;
                }
                const float group_channel_db =
                    group_n > 0 ? static_cast<float>(10.0 * std::log10(group_lin / group_n)) : NAN;
                if (hooks.before_rx_data) {
                    hooks.before_rx_data(Bytes{}, group_snr_db, measured_fading, group_snr_source,
                                         /*used_for_quality=*/false, group_channel_db);
                }
                if (hooks.after_rx_data) {
                    hooks.after_rx_data(Bytes{}, group_snr_db, measured_fading, group_snr_source,
                                        /*used_for_quality=*/false, group_channel_db);
                }
            }
            // Software-ALC (BUG-QAM16-RIG-LEVEL-BUDGET): feed the decoder's per-burst
            // RX level verdict BEFORE onBurstGroupReceived — that call emits THIS
            // group's tone-burst ACK, which carries the drive advisory derived from
            // the verdict. The seq lets the Connection ignore stale re-feeds (e.g. a
            // timed-out group re-delivering the previous measurement).
            protocol.setRxLevelVerdict(group.level_verdict, group.level_verdict_seq);
            // RX-AUTHORITY: BEFORE onBurstGroupReceived (which computes the rung command this
            // group's ACK carries), tell the protocol whether the decoder has measured the OFDM
            // channel: no rung is commanded before it. Only the fact is consumed.
            if (group.ofdm_measured) {
                protocol.noteBurstChannelMeasured();
            }
            // The members' evidence (each its own LTS reading; decoded = bit i of frame_mask), before
            // onBurstGroupReceived: this group's ACK reads the pools and the EVM selector. A proven
            // group's only (above), the EVM vectors excepted.
            feedFrameEvidence(protocol, group.members.data(), group.members.size(),
                              FrameEvidenceKind::GroupMember, group_proven, ReadingLevel::Ofdm);
            protocol.onBurstGroupReceived(group_seq, frames, all_ok, quality, frame_mask,
                                          group_size, geometry_proven);
        };

    modem.setRxEventSink([&protocol, on_frame, on_group](const rx_event::RxEvent& event) {
        if (const auto* frame = std::get_if<rx_event::Frame>(&event)) {
            on_frame(*frame);
        } else if (const auto* group = std::get_if<rx_event::Group>(&event)) {
            on_group(*group);
        } else if (const auto* e = std::get_if<rx_event::AnchoredNoGroup>(&event)) {
            protocol.onAnchoredBurstNoGroup(e->payload_seen);
        } else if (std::holds_alternative<rx_event::BurstOutcomeUnknown>(event)) {
            protocol.onBurstOutcomeUnknown();
        } else if (const auto* e = std::get_if<rx_event::McDpskFrameLost>(&event)) {
            // MC-DPSK rate change: frames the decoder could not decode are the receiver
            // controller's loss evidence (-1 = the burst's first frame failed at every constellation).
            protocol.noteRxMcDpskFrameLost(e->modulation);
        } else if (const auto* e = std::get_if<rx_event::McDpskBurstTailLost>(&event)) {
            // An MC-DPSK burst whose end-of-turn frame was lost: the frames it delivered are
            // acknowledged at the burst's end, not after the sender's timeout
            // (BUG-MCDPSK-TAIL-LOST-NO-ACK).
            protocol.onMcDpskBurstTailLost(e->frames_delivered);
        } else if (const auto* e = std::get_if<rx_event::McDpskMargin>(&event)) {
            // MC-DPSK rate change: the up-step's evidence (a burst's first frame still decodes
            // with 4x the noise).
            protocol.noteRxMcDpskMargin(e->upper_rung_margin);
        } else if (const auto* e = std::get_if<rx_event::McDpskGeometry>(&event)) {
            // The peer's MC-DPSK frames arrived at another geometry than the session's (it fell back).
            protocol.noteRxMcDpskGeometry(e->cw_count);
        } else if (const auto* e = std::get_if<rx_event::WaveformObserved>(&event)) {
            // Dual-listen: a frame arrived on the other wideband waveform - the connection follows
            // the peer to it before the frame is processed (the engine emits this first, then the
            // frame).
            protocol.noteRxWaveform(e->mode);
        } else if (const auto* e = std::get_if<rx_event::DescriptorModeChange>(&event)) {
            // DESC-SWITCH: a mode-hop BURST_HEADER descriptor -> protocol follow-through (RX-side
            // applyDataMode: window/timers/chunk capacity track the sender's announced mode; NO
            // MODE_CHANGE ACK fires).
            protocol.onDescriptorModeChange(e->mod, e->rate, e->cw_per_frame);
        } else if (const auto* e = std::get_if<rx_event::BurstWindowAnchor>(&event)) {
            // The peer's window anchor from its burst descriptor (INV-DESC-WINDOW-001).
            protocol.noteBurstWindowAnchor(e->epoch, e->base_low);
        } else if (const auto* e = std::get_if<rx_event::DataSyncAccepted>(&event)) {
            // Accepted OFDM data-sync -> protocol (warm-sync / burst-cadence bookkeeping).
            protocol.onAcceptedOFDMDataSync(e->sync_correlation);
        } else if (const auto* e = std::get_if<rx_event::FrameFailed>(&event)) {
            // A present frame that failed (the session decoder's own presence proof): its fading
            // evidence joins the class's pool with the survivors (INV-FADING-VERDICT-001) where its
            // place proves it this link's - an MC-DPSK frame is a position in the burst the session
            // decoder demodulates at the session's rung. A lone OFDM frame that failed is not: the
            // session CRC (seeded from this pair's callsigns) fails another QSO's frames too, and
            // its LTS evidence would be that path's. This link's OFDM failures ride proven groups.
            const rx_event::FrameEvidence& ev = e->evidence;
            feedFrameEvidence(protocol, &ev, 1, FrameEvidenceKind::LoneFailed,
                              ev.mcdpsk && ev.fading.measured, ReadingLevel::Ofdm);
        }
    });
    // PHY_MASK_V1 (negotiated in CONNECT_ACK): the carrier-LDPC interleaver spreads each OFDM
    // codeword across the carriers, on the encoder AND every decoder. It changes the bit order on
    // the air, so both stations must switch it together: wired here, in the binding every front
    // end shares, so a GUI<->TNC session agrees on it (BUG-TNC-PHY-MASK-NOT-WIRED).
    protocol.setPhyMaskV1NegotiatedCallback(
        [&modem](bool enabled) { modem.setCarrierLdpcInterleaver(enabled); });
    // Compact MC-DPSK DATA frames: the session's addresses, set on every CONNECTED entry.
    protocol.setSessionAddressesCallback(
        [&modem](uint32_t local_hash, uint32_t remote_hash) {
            modem.setMcDpskSessionAddresses(local_hash, remote_hash);
        });
    // Waveform follow: the session crossed between MC-DPSK and wideband OFDM (GUI and TNC alike).
    protocol.setWaveformCrossingCallback(
        [&modem](protocol::WaveformMode mode, Modulation mod, CodeRate rate, int cw_count,
                 int mc_dpsk_num_carriers, int mc_dpsk_samples_per_symbol) {
            modem.crossConnectedWaveform(mode, mod, rate, cw_count, mc_dpsk_num_carriers,
                                         mc_dpsk_samples_per_symbol);
        });
    // The last DISCONNECT retry of an OFDM session rides MC-DPSK (BUG-DISCONNECT-LOST-IN-FADE).
    protocol.setRobustControlOnceCallback(
        [&modem](Modulation mod) { modem.transmitNextOnRobustWaveform(mod); });
    // A turn token to a warm peer goes behind the light preamble (wideband OFDM).
    protocol.setLightControlOnceCallback([&modem]() { modem.transmitNextLight(); });
    protocol.setPeerTxReleaseCallback([&modem](uint32_t ms) { modem.setPeerTxReleaseMs(ms); });
    // Handshake carrier sense: the decoder's chirp-lock evidence (lock-free atomic read).
    protocol.setRxActivityQuery(
        [&modem](uint32_t within_ms) { return modem.rxSignalActive(static_cast<int64_t>(within_ms)); });
    // The rung each tone ACK commands: the decoders' first hypothesis for a frame whose burst
    // descriptor is lost (INV-DESC-RUNG-PRIOR-001).
    protocol.setRxRungPriorCallback(
        [&modem](bool valid, Modulation mod, CodeRate rate, int cw_count) {
            if (valid) {
                modem.setRxRungPrior(StreamingDecoder::RungProfile{mod, rate, cw_count});
            } else {
                modem.setRxRungPrior(std::nullopt);
            }
        });

    // §15: tone-burst ACK detections from the monitor -> protocol. Connection
    // matches against the in-flight burst group and either advances (ACK) or triggers a
    // fast resend (NACK).
    // CRC-12 validates the wire bits, not whether those bits can describe the
    // sender's current ARQ window. Gate each CRC-valid timing candidate before the
    // monitor commits/disarms so a strong impossible collision cannot hide a weaker
    // valid ACK later in the same audio window.
    modem.setToneBurstAckAcceptancePredicate(
        [&protocol](
            const ultra::waveform::tone_burst_ack::ToneBurstAckPayload& payload) {
            return protocol.isToneBurstAckCandidatePlausible(payload);
        });
    // The candidate floor follows the predicate's selectivity at the span in flight.
    modem.setToneBurstAckInFlightSpanProvider(
        [&protocol]() { return protocol.toneBurstAckInFlightSpan(); });
    // A tone CONNECT_ACK carries no chirp (INV-HANDSHAKE-TONE-ACK-001): the engine takes the session's
    // CFO reference from the PONG before the protocol enters the session on the tone (the acceptance
    // predicate above passed only a valid word while the initiator listens for one).
    modem.setToneBurstAckCallback(
        [&protocol, &modem](const ultra::waveform::tone_burst_ack::ToneBurstAckDetection& d) {
            if (protocol.connectAckToneExpected()) {
                modem.noteConnectAckToneHeard(d.frequency_offset_hz, d.symbol_ms_used);
            }
            protocol.onToneBurstAck(d);
        });
}

}  // namespace gui
}  // namespace ultra
