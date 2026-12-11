#pragma once

#include <cmath>

#include "gui/modem/modem_engine.hpp"
#include "protocol/protocol_engine.hpp"

#include <functional>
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

inline void wireModemToProtocol(ModemEngine& modem,
                                protocol::ProtocolEngine& protocol,
                                ModemProtocolFrontendHooks hooks = {}) {
    // Core RX-data path: every decoded frame -> SNR/channel-quality measurement + onRxData.
    // The frontend hook observes afterwards (no duplication of the core forwarding).
    // (hooks captured by copy here AND in the burst-group binding below — both delivery
    // paths must feed the frontend's SNR observation.)
    modem.setRawDataCallback(
        [&modem, &protocol, hooks](const Bytes& data, bool physical_turn_complete,
                                   const SnrReading& reading) {
            // The frame's own reading (INV-SNR-READING-001), not getStats(): its live overlay
            // is the primary decoder's last OFDM reading, which it put on frames the other
            // dual-listen decoder delivered (BUG-SNR-READING-OVERLAY).
            const float snr_db = reading.db;
            const SNRSource snr_source = reading.source;
            // A decoder that never measured a fading index (dual-listen's MC-DPSK decoder in a
            // fallback spell) reports 0.0 = unmeasured; passed on, it would tell the connection the
            // channel was AWGN and the up-crossing pick would drop its fading basis (on an ITU Good
            // dip a returned frame reading 5.7 dB, physical 17.6, would stay below the AWGN floor).
            const float fading = modem.getFadingIndex();
            const float measured_fading = modem.hasFadingIndex() ? fading : NAN;
            // A reading of a stranger's frame (another QSO, a third station in ours) is not a reading
            // of this link: it sets no SNR and enters no pool (A4).
            const bool our_link = protocol.rxFrameMeasuresOurLink(data);
            const bool use_quality = our_link && protocol.shouldUseRxFrameForChannelQuality(data);
            const bool snr_data_aided = reading.data_aided;
            // One SNR feed per frame: setChannelQuality sets the same scalar and adds the frame's
            // pool reading with its fading and physical SNR; calling both entered a quality frame
            // twice (BUG-CONNECT-POOL-DOUBLE-INSERT).
            if (our_link && !use_quality) {
                protocol.setMeasuredSNR(snr_db, snr_source, snr_data_aided);
            }
            // The frame's channel SNR (one scale, INV-SNR-SCALE-001): every frame of this link,
            // whatever carried it, before onRxData (the reply to it reads the pool).
            if (our_link && reading.channel.estimated()) {
                protocol.addChannelSnr(reading.channel, reading.level);
            }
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
            {
                // §6: fade-averaged physical channel stats (decoder ring) — the
                // physics ceiling for the entry pick.
                float pm = 0.0f, ps = 0.0f;
                const size_t pn = modem.physicalSnrStats(pm, ps);
                protocol.setPhysicalChannelStats(pm, ps, static_cast<uint32_t>(pn));
            }
            if (use_quality) {
                protocol.setChannelQuality(snr_db, measured_fading, snr_source, snr_data_aided,
                                           reading.physical_db);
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
            // A CONNECT to this station opens the call on its chirp's bandwidth (the modem took it
            // from the decoder that heard it, before this delivery): the CONNECT_ACK and the
            // negotiation follow it (BUG-STICKY-NARROWBAND-DETECTION; the PING's chirp did this
            // until 2026-12-10).
            protocol.noteInboundCallBandwidth(data, modem.narrowbandCall());
            const float channel_db = (our_link && reading.channel.estimated()) ? reading.channel.db : NAN;
            if (hooks.before_rx_data) {
                hooks.before_rx_data(data, snr_db, measured_fading, snr_source, use_quality, channel_db);
            }
            protocol.onRxData(data, physical_turn_complete);
            if (hooks.after_rx_data) {
                hooks.after_rx_data(data, snr_db, measured_fading, snr_source, use_quality, channel_db);
            }
        });

    // §14.27: a decoded interleaved burst delivered as a unit -> protocol burst transport
    // (deliver-once + one tone ACK per group), for every front end.
    modem.setBurstGroupCallback(
        [&modem, &protocol, hooks](uint16_t group_seq, const std::vector<Bytes>& frames,
                                   bool all_ok, float quality, uint16_t frame_mask,
                                   uint8_t group_size,
                                   bool geometry_proven) {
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
                const float measured_fading = modem.hasFadingIndex() ? modem.getFadingIndex() : NAN;
                // stats.snr_db/snr_source are stats-queue-drained and stay stale on
                // this path (measured: frozen at the handshake mcdpsk reading while
                // fading updated live) — the decoder's lock-free last-broadband
                // atomics are the honest per-logical-frame feed.
                float group_snr_db = 0.0f;
                SNRSource group_snr_source = SNRSource::NONE;
                if (modem.hasLastOFDMBroadbandSNR()) {
                    group_snr_db = modem.getLastOFDMBroadbandSNR();
                    group_snr_source = SNRSource::OFDM_BROADBAND;
                } else {
                    const auto stats = modem.getStats();
                    group_snr_db = stats.snr_db;
                    group_snr_source = stats.snr_source;
                }
                // The group's channel SNR: its members' linear power mean (a dB mean reads a
                // faded group low), the members that measured one (each its own LTS reading).
                double group_lin = 0.0;
                int group_n = 0;
                for (const snr_scale::ChannelSnr& c : modem.getLastGroupChannelSnrFrames()) {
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
            protocol.setRxLevelVerdict(modem.getRxLevelVerdict(),
                                       modem.getRxLevelVerdictSeq());
            // RX-AUTHORITY: BEFORE onBurstGroupReceived (which computes the rung command this
            // group's ACK carries), tell the protocol whether the decoder has measured the OFDM
            // channel: no rung is commanded before it. Only the fact is consumed.
            if (modem.hasLastOFDMBroadbandSNR()) {
                protocol.noteBurstChannelMeasured();
            }
            // The members' channel SNRs (each its own LTS reading, INV-SNR-SCALE-001), before
            // onBurstGroupReceived: this group's ACK reads the pool. Only a proven group's (above).
            for (const snr_scale::ChannelSnr& c : modem.getLastGroupChannelSnrFrames()) {
                if (group_proven && c.estimated()) protocol.addChannelSnr(c, ReadingLevel::Ofdm);
            }
            // The group's per-frame EVM and carriers for the EVM rate selector.
            protocol.setBurstFrameEvms(modem.getLastGroupEvmSnrFrames(),
                                       modem.getLastGroupFrameCarriers());
            protocol.setBurstFrameTemporalCvs(modem.getLastGroupTemporalCvFrames());
            protocol.onBurstGroupReceived(group_seq, frames, all_ok, quality, frame_mask,
                                          group_size, geometry_proven);
        });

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
    // An MC-DPSK burst whose end-of-turn frame was lost: the frames it delivered are acknowledged
    // at the burst's end, not after the sender's timeout (BUG-MCDPSK-TAIL-LOST-NO-ACK).
    modem.setMcDpskBurstTailLostCallback(
        [&protocol](int frames_delivered) { protocol.onMcDpskBurstTailLost(frames_delivered); });
    // MC-DPSK rate change: the up-step's evidence (a burst's first frame still decodes with 4x
    // the noise).
    modem.setMcDpskMarginCallback(
        [&protocol](bool upper_rung_margin) { protocol.noteRxMcDpskMargin(upper_rung_margin); });
    // The peer's MC-DPSK frames arrived at another geometry than the session's (it fell back).
    modem.setMcDpskGeometryCallback(
        [&protocol](int cw_count) { protocol.noteRxMcDpskGeometry(cw_count); });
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
    // DESC-SWITCH: a mode-hop BURST_HEADER descriptor -> protocol follow-through (RX-side
    // applyDataMode: window/timers/chunk capacity track the sender's announced mode; NO
    // MODE_CHANGE ACK fires). Same decoder-thread -> engine-mutex class as the burst-group
    // forwarding above.
    modem.setDescriptorModeChangeCallback(
        [&protocol](Modulation mod, CodeRate rate, int cw_per_frame) {
            protocol.onDescriptorModeChange(mod, rate, cw_per_frame);
        });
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
    // The peer's window anchor from its burst descriptor (INV-DESC-WINDOW-001).
    modem.setBurstWindowAnchorCallback([&protocol](uint8_t epoch, uint16_t base_low) {
        protocol.noteBurstWindowAnchor(epoch, base_low);
    });

    // Accepted OFDM data-sync -> protocol (warm-sync / burst-cadence bookkeeping).
    modem.setDataSyncAcceptedCallback(
        [&protocol](float sync_correlation) {
            protocol.onAcceptedOFDMDataSync(sync_correlation);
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
