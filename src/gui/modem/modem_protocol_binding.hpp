#pragma once

#include <cmath>

#include "gui/modem/modem_engine.hpp"
#include "protocol/protocol_engine.hpp"

#include <functional>
#include <utility>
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
// Frontend-specific REACTIONS are deliberately NOT in this binding — ping/status callbacks
// stay frontend-owned (GUI: UI log lines; TNC: operator log), and the optional
// `after_rx_data` hook lets a frontend observe each decoded frame AFTER the core protocol
// forwarding (GUI: monitor-mode log + adaptive advisory) without re-implementing the core.
struct ModemProtocolFrontendHooks {
    // Fires after the core RX-data -> protocol forwarding (SNR measurement + onRxData).
    // GUI uses it for monitor-mode logging + adaptive advisory; TNC leaves it empty.
    std::function<void(const Bytes& data, float snr_db, float fading,
                       SNRSource snr_source, bool used_for_quality)>
        after_rx_data;
};

inline void wireModemToProtocol(ModemEngine& modem,
                                protocol::ProtocolEngine& protocol,
                                ModemProtocolFrontendHooks hooks = {}) {
    // Core RX-data path: every decoded frame -> SNR/channel-quality measurement + onRxData.
    // The frontend hook observes afterwards (no duplication of the core forwarding).
    // (hooks captured by copy here AND in the burst-group binding below — both delivery
    // paths must feed the frontend's SNR observation.)
    modem.setRawDataCallback(
        [&modem, &protocol, hooks](const Bytes& data, bool physical_turn_complete) {
            const auto stats = modem.getStats();
            const float snr_db = stats.snr_db;
            const SNRSource snr_source = stats.snr_source;
            // A decoder that never measured a fading index (dual-listen's MC-DPSK decoder in a
            // fallback spell) reports 0.0 = unmeasured; passed on, it would tell the connection the
            // channel was AWGN and the up-crossing pick would drop its fading basis (on an ITU Good
            // dip a returned frame reading 5.7 dB, physical 17.6, would stay below the AWGN floor).
            const float fading = modem.getFadingIndex();
            const float measured_fading = modem.hasFadingIndex() ? fading : NAN;
            const bool use_quality = protocol.shouldUseRxFrameForChannelQuality(data);
            const bool snr_data_aided = stats.mcdpsk_snr_routed_data_aided;
            protocol.setMeasuredSNR(snr_db, snr_source, snr_data_aided);
            {
                // §6: fade-averaged physical channel stats (decoder ring) — the
                // physics ceiling for the entry pick.
                float pm = 0.0f, ps = 0.0f;
                const size_t pn = modem.physicalSnrStats(pm, ps);
                protocol.setPhysicalChannelStats(pm, ps, static_cast<uint32_t>(pn));
            }
            if (use_quality) {
                protocol.setChannelQuality(snr_db, measured_fading, snr_source, snr_data_aided,
                                           stats.has_frame_physical_snr_db
                                               ? stats.frame_physical_snr_db
                                               : NAN);
                // Doppler coherence (Good/Moderate discriminator) — refines the channel
                // classification once enough OFDM data has pooled (see design doc). The
                // approximate dopplerHz readout rides the same feed (retx trough-pacing
                // deferral only — docs/RETX_PACING_DESIGN_2026_07_03.md).
                protocol.setChannelCoherence(modem.getDopplerCoherenceScore(),
                                             modem.getDopplerCoherenceDopplerHz(),
                                             modem.getDopplerCoherenceValid());
            }
            // MC-DPSK rate change: the receiver's controller needs the constellation of the
            // frame BEFORE onRxData, which may emit the end-of-turn ACK carrying its command.
            if (modem.getWaveformMode() == protocol::WaveformMode::MC_DPSK) {
                protocol.noteRxMcDpskModulation(modem.lastMcDpskRxModulation());
            }
            protocol.onRxData(data, physical_turn_complete);
            if (hooks.after_rx_data) {
                hooks.after_rx_data(data, snr_db, measured_fading, snr_source, use_quality);
            }
        });

    // §14.27: a decoded interleaved burst delivered as a unit -> protocol burst transport
    // (deliver-once + single GROUP_ACK). THIS is the forwarding ultra_tnc was missing.
    modem.setBurstGroupCallback(
        [&modem, &protocol, hooks](uint16_t group_seq, const std::vector<Bytes>& frames,
                                   bool all_ok, float quality, uint16_t frame_mask,
                                   uint8_t group_size,
                                   bool geometry_proven) {
            // BUG-ACK-STAIRCASE-FADE-BIN: burst-as-unit delivery bypasses
            // setRawDataCallback, so without this the frontend's SNR observation starves
            // during file transfers — the GUI's ACK-duration cache would hold the stale
            // handshake reading (mcdpsk_in_band, an untrusted staircase source) and the
            // fast ACK would never engage. Feed the hook from the
            // modem's per-frame decode stats — the group's logical frames updated them
            // (frame_callback_ fires per frame, streaming_burst_interleave.cpp ~704)
            // BEFORE this group callback. Must run BEFORE onBurstGroupReceived: that
            // call emits THIS group's tone-burst ACK, whose duration reads the
            // cache. Data payload is not re-forwarded (the protocol gets the frames
            // below); used_for_quality=false — protocol channel-quality/coherence stay
            // on their existing paths, this is frontend observation only.
            if (hooks.after_rx_data) {
                // NaN when the decoder measured none: the ACK staircase skips it
                // (BUG-ACK-STAIRCASE-UNMEASURED-FADING), as setChannelQuality does above.
                const float measured_fading = modem.hasFadingIndex() ? modem.getFadingIndex() : NAN;
                // stats.snr_db/snr_source are stats-queue-drained and stay stale on
                // this path (measured: frozen at the handshake mcdpsk reading while
                // fading updated live) — the decoder's lock-free last-broadband
                // atomics are the honest per-logical-frame feed.
                if (modem.hasLastOFDMBroadbandSNR()) {
                    hooks.after_rx_data(Bytes{}, modem.getLastOFDMBroadbandSNR(),
                                        measured_fading,
                                        SNRSource::OFDM_BROADBAND,
                                        /*used_for_quality=*/false);
                } else {
                    const auto stats = modem.getStats();
                    hooks.after_rx_data(Bytes{}, stats.snr_db, measured_fading,
                                        stats.snr_source, /*used_for_quality=*/false);
                }
            }
            // Software-ALC (BUG-QAM16-RIG-LEVEL-BUDGET): feed the decoder's per-burst
            // RX level verdict BEFORE onBurstGroupReceived — that call emits THIS
            // group's tone-burst ACK, which carries the drive advisory derived from
            // the verdict. The seq lets the Connection ignore stale re-feeds (e.g. a
            // timed-out group re-delivering the previous measurement).
            protocol.setRxLevelVerdict(modem.getRxLevelVerdict(),
                                       modem.getRxLevelVerdictSeq());
            // RX-AUTHORITY: feed the receiver's FRESH per-group channel
            // measurements BEFORE onBurstGroupReceived — that call computes the rung
            // command this group's ACK will carry. The Connection's own copies
            // (measured_snr_db_/fading_index_/coherence) are fed only by the CLASSIC
            // frame path and are handshake-stale during burst transfers; the honest
            // live sources are the decoder's lock-free per-frame atomics.
            if (modem.hasLastOFDMBroadbandSNR()) {
                // kOfdmLegacyAnchorScaleOffsetDb: the rung anchors were measured
                // on the earlier OFDM estimator scale — compensate until the
                // anchor table is re-measured (see connection_policy.hpp).
                protocol.setBurstChannelObservation(
                    modem.getLastOFDMBroadbandSNR() +
                        protocol::connection_policy::kOfdmLegacyAnchorScaleOffsetDb,
                    modem.getFadingIndex(),
                    modem.getDopplerCoherenceScore(), modem.getDopplerCoherenceValid(),
                    modem.getDopplerCoherenceDopplerHz());
            }
            // RX-AUTHORITY PREDICTIVE: the group's per-carrier SNR snapshot —
            // delivered AND cratered groups alike (constellation-independent;
            // the survivor-bias kill). Must land BEFORE onBurstGroupReceived:
            // the verdict this group's ACK carries consumes it.
            protocol.setBurstCarrierGammas(modem.getLastGroupCarrierGammas());
            // ULTRA_RATE_EVM: the group's per-frame effective SNR for the rate selector.
            protocol.setBurstFrameEvms(modem.getLastGroupEvmSnrFrames());
            protocol.setBurstFrameTemporalCvs(modem.getLastGroupTemporalCvFrames());
            protocol.onBurstGroupReceived(group_seq, frames, all_ok, quality, frame_mask,
                                          group_size, geometry_proven);
        });

    // DESC-SWITCH Phase 1: a mode-hop BURST_HEADER
    // descriptor -> protocol follow-through (RX-side applyDataMode: window/timers/
    // chunk capacity track the sender's announced mode; NO MODE_CHANGE ACK fires).
    // Same decoder-thread -> engine-mutex class as the
    // burst-group forwarding above.
    modem.setAnchoredBurstNoGroupCallback(
        [&protocol](bool payload_seen) {
            protocol.onAnchoredBurstNoGroup(payload_seen);
        });
    modem.setBurstOutcomeUnknownCallback(
        [&protocol]() { protocol.onBurstOutcomeUnknown(); });
    // MC-DPSK rate change: frames the decoder could not decode are the receiver controller's
    // loss evidence (-1 = the burst's first frame failed at every constellation).
    modem.setMcDpskFrameLostCallback(
        [&protocol](int modulation) { protocol.noteRxMcDpskFrameLost(modulation); });
    // MC-DPSK rate change: the up-step's evidence (a burst's first frame still decodes with 4x
    // the noise).
    modem.setMcDpskMarginCallback(
        [&protocol](bool upper_rung_margin) { protocol.noteRxMcDpskMargin(upper_rung_margin); });
    // The peer's MC-DPSK frames arrived at another geometry than the session's (it fell back).
    modem.setMcDpskGeometryCallback(
        [&protocol](int cw_count) { protocol.noteRxMcDpskGeometry(cw_count); });
    // PHY_MASK_V1 (negotiated in CONNECT_ACK): the carrier-LDPC interleaver spreads each OFDM
    // codeword across the carriers, on the encoder AND every decoder. It changes the bit order on
    // the air, so both stations must switch it together. This lived in the GUI's app.cpp alone:
    // ultra_tnc never switched it on, so every OFDM data frame between a GUI and a TNC failed both
    // ways at any SNR (16 turbo iterations, no decode) while GUI<->GUI and TNC<->TNC sessions
    // worked; the session survived only by falling back to MC-DPSK (BUG-TNC-PHY-MASK-NOT-WIRED).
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
    // Dual-listen: a frame arrived on the other wideband waveform - the connection follows the peer
    // to it before the frame is processed (the engine calls this first, then delivers).
    modem.setRxWaveformObservedCallback(
        [&protocol](protocol::WaveformMode mode) { protocol.noteRxWaveform(mode); });
    // Handshake carrier sense: the decoder's chirp-lock evidence (lock-free atomic read).
    protocol.setRxActivityQuery(
        [&modem](uint32_t within_ms) { return modem.rxSignalActive(static_cast<int64_t>(within_ms)); });
    // A control reply goes out on the waveform its request arrived on (BUG-REPLY-ON-WRONG-WAVEFORM).
    modem.setRxFrameWaveformCallback(
        [&protocol](bool mcdpsk, Modulation mod) { protocol.noteRxFrameMcDpsk(mcdpsk, mod); });
    modem.setDescriptorModeChangeCallback(
        [&protocol](Modulation mod, CodeRate rate, int cw_per_frame) {
            protocol.onDescriptorModeChange(mod, rate, cw_per_frame);
        });
    // The peer's window anchor from its burst descriptor (INV-DESC-WINDOW-001).
    modem.setBurstWindowAnchorCallback([&protocol](uint8_t epoch, uint16_t base_low) {
        protocol.noteBurstWindowAnchor(epoch, base_low);
    });

    // Accepted OFDM data-sync -> protocol (warm-sync / burst-cadence bookkeeping).
    modem.setDataSyncAcceptedCallback(
        [&protocol](float sync_correlation) {
            protocol.onAcceptedOFDMDataSync(sync_correlation);
        });

    // §15: tone-burst ACK detections from the always-on monitor -> protocol. Connection
    // matches against the in-flight burst group and either advances (ACK) or triggers a
    // fast resend (NACK). THIS is the other half ultra_tnc was missing (the GROUP_ACK
    // reverse path), so its sender never learned a group landed and retransmitted to the
    // retry cap.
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
    modem.setToneBurstAckCallback(
        [&protocol](const ultra::waveform::tone_burst_ack::ToneBurstAckDetection& d) {
            protocol.onToneBurstAck(d);
        });
}

}  // namespace gui
}  // namespace ultra
