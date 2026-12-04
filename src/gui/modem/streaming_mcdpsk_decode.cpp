// StreamingDecoder module - MC-DPSK burst continuation, compact frames, frame decode
// Split from streaming_ofdm_decode.cpp (code move only).

#include "ofdm/genie_tx_capture.hpp"
#include "ofdm/lts_cfo_update.hpp"
#include "streaming_decoder.hpp"
#include "handshake_mfsk.hpp"
#include "protocol/connection_policy.hpp"  // MC-DPSK data constellations
#include "protocol/descriptor_window_anchor.hpp"
#include "protocol/mcdpsk_frame.hpp"
#include "protocol/ofdm_data_frame.hpp"
#include "streaming_buffer_policy.hpp"
#include "streaming_control_profile.hpp"
#include "streaming_decode_policy.hpp"
#include "streaming_frame_policy.hpp"
#include "sync/signal_policy.hpp"
#include "waveform/mc_dpsk_waveform.hpp"
#include "waveform/ofdm_chirp_waveform.hpp"
#include "fec/frame_interleaver.hpp"
#include "ultra/fec.hpp"
#include "fec/ldpc_codec.hpp"
#include "ultra/logging.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/timing_profiler.hpp"
#include <algorithm>
#include <bitset>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cassert>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include "ultra/phy_diagnostics.hpp"
#include "streaming_decode_internal.hpp"

namespace ultra {
namespace gui {

namespace v2 = protocol::v2;
namespace decode_policy = streaming_decode_policy;
namespace frame_policy = streaming_frame_policy;
namespace signal_policy = ::ultra::sync::signal_policy;
namespace arrival_policy = ::ultra::sync::frame_arrival_policy;

void StreamingDecoder::startMCDPSKBurstContinuation(size_t next_pos, size_t next_abs,
                                                    float snr_db, float cfo_hz,
                                                    bool next_slot_proven) {
    mc_burst_next_slot_proven_ = next_slot_proven;
    mc_burst_next_pos_ = next_pos;
    mc_burst_next_abs_ = next_abs;
    mc_burst_snr_ = snr_db;
    mc_burst_cfo_ = cfo_hz;
    mc_burst_frames_decoded_ = 1;
    mc_burst_pending_frame_ = false;
    mc_burst_pending_soft_bits_.clear();
    mc_burst_compact_ = false;
    mc_burst_wait_start_time_ = std::chrono::steady_clock::now();
    mc_burst_wait_fed_ = sync_controller_.ring_.total_fed_;
    state_ = DecoderState::MCDPSK_BURST_CONTINUING;

    LOG_MODEM(INFO, "[%s] MC-DPSK continuous burst: waiting for data-only continuation at pos=%zu",
              log_prefix_.c_str(), mc_burst_next_pos_);
}

void StreamingDecoder::finishMCDPSKBurstContinuation(size_t search_pos, size_t search_abs) {
    mc_burst_next_slot_proven_ = false;
    mc_burst_pending_frame_ = false;
    mc_burst_pending_soft_bits_.clear();
    mc_burst_frames_decoded_ = 0;
    mc_burst_compact_ = false;
    mc_burst_compact_fail_pos_ = SIZE_MAX;

    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        sync_controller_.ring_.correlation_pos_ = search_pos;
        sync_controller_.ring_.setSearchFloorLocked(search_abs);
        last_decoded_sync_pos_ = sync_position_;
    }
    state_ = DecoderState::SEARCHING;
}

void StreamingDecoder::continueMCDPSKBurst() {
    if (mc_burst_compact_) {
        continueMCDPSKCompactBurst();
        return;
    }
    auto* mc_waveform = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    if (!mc_waveform) {
        finishMCDPSKBurstContinuation(mc_burst_next_pos_, mc_burst_next_abs_);
        return;
    }

    constexpr size_t LDPC_BLOCK = v2::LDPC_CODEWORD_BITS;
    constexpr int kSampleRateHz = 48000;

    const int one_cw_samples_i = mc_waveform->getDataOnlySamplesForCWCount(1);
    if (one_cw_samples_i <= 0) {
        finishMCDPSKBurstContinuation(mc_burst_next_pos_, mc_burst_next_abs_);
        return;
    }
    const size_t one_cw_samples = static_cast<size_t>(one_cw_samples_i);

    auto availableFrom = [&](size_t pos) -> size_t {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        if (sync_controller_.ring_.write_pos_ >= pos) {
            return sync_controller_.ring_.write_pos_ - pos;
        }
        return sync_controller_.ring_.buffer_capacity_samples_ - pos + sync_controller_.ring_.write_pos_;
    };

    auto copyFrom = [&](size_t pos, size_t len) -> std::vector<float> {
        std::vector<float> out(len);
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        for (size_t i = 0; i < len; ++i) {
            out[i] = sync_controller_.ring_.buffer_[sync_controller_.ring_.wrapRingIndexLocked(pos + i)];
        }
        return out;
    };

    auto timedOutWaitingFor = [&](size_t samples_needed) -> bool {
        return mcBurstAudioStalled(samples_needed);
    };

    auto deliverContinuationResult = [&](DecodeResult& result) {
        populateDecodeMetrics(result, false, mc_burst_cfo_);
        {
            std::lock_guard<std::mutex> slock(stats_mutex_);
            if (result.success) {
                stats_.frames_decoded++;
            } else {
                stats_.frames_failed++;
            }
        }

        const bool deliver_partial =
            !result.success && result.has_partial_codewords;
        if (result.success || result.codewords_ok > 0) {
            {
                std::lock_guard<std::mutex> qlock(queue_mutex_);
                frame_queue_.push(result);
            }
            captureConstellationSnapshot();  // the GUI's view of this MC-DPSK frame
            if ((result.success || deliver_partial) && frame_callback_) {
                frame_callback_(result);
            }
        }
    };

    const size_t frame_start_pos = mc_burst_pending_frame_
        ? mc_burst_pending_start_pos_
        : mc_burst_next_pos_;
    const size_t frame_start_abs = mc_burst_pending_frame_
        ? mc_burst_pending_start_abs_
        : mc_burst_next_abs_;

    if (!mc_burst_pending_frame_) {
        const size_t available = availableFrom(mc_burst_next_pos_);
        if (available < one_cw_samples) {
            if (timedOutWaitingFor(one_cw_samples)) {
                LOG_MODEM(INFO, "[%s] MC-DPSK continuous burst ended after %d frame(s)",
                          log_prefix_.c_str(), mc_burst_frames_decoded_);
                finishMCDPSKBurstContinuation(mc_burst_next_pos_, mc_burst_next_abs_);
            }
            return;
        }

        std::vector<float> cw0_samples = copyFrom(mc_burst_next_pos_, one_cw_samples);
        // BURST TAIL = the next frame's window reads as THIS burst's own noise, measured in the
        // inter-chirp gap through the same in-band filter (BUG-RX-ABSOLUTE-LEVEL). It was an
        // absolute 0.012 RMS: about 17 dB under the simulator's MC-DPSK level, so a station
        // hearing its peer 17 dB quieter ended every burst after its first frame. Without a gap
        // reference the decode attempt decides (a failure ends the burst). A slot the previous
        // frame proved holds a frame skips the test (mc_burst_next_slot_proven_).
        if (!mc_burst_next_slot_proven_ && sync_noise_ref_rms_ > 0.0f &&
            sync_noise_ref_samples_ > 0) {
            FIRFilter band = FIRFilter::bandpass(101, 50.0f, 2950.0f, 48000.0f);
            const size_t prime = std::min<size_t>(100, cw0_samples.size());
            for (size_t i = 0; i < prime; ++i) band.process(cw0_samples[i]);
            double sum_sq = 0.0;
            for (size_t i = prime; i < cw0_samples.size(); ++i) {
                const float y = band.process(cw0_samples[i]);
                sum_sq += static_cast<double>(y) * static_cast<double>(y);
            }
            const size_t measured = cw0_samples.size() - prime;
            const double window_power = measured > 0 ? sum_sq / static_cast<double>(measured) : 0.0;
            const double noise_power =
                static_cast<double>(sync_noise_ref_rms_) * static_cast<double>(sync_noise_ref_rms_);
            if (frame_policy::inBandPowerReadsAsNoise(window_power, measured, noise_power,
                                                      sync_noise_ref_samples_, inBandNoiseBandwidthHz(),
                                                      static_cast<double>(kSampleRateHz))) {
                LOG_MODEM(INFO, "[%s] MC-DPSK continuous burst tail: in-band RMS=%.4g vs gap "
                          "noise %.4g, frames=%d",
                          log_prefix_.c_str(), std::sqrt(window_power), sync_noise_ref_rms_,
                          mc_burst_frames_decoded_);
                finishMCDPSKBurstContinuation(mc_burst_next_pos_, mc_burst_next_abs_);
                return;
            }
        }

        if (!mc_waveform->processDataOnly(SampleSpan(cw0_samples.data(), cw0_samples.size()))) {
            LOG_MODEM(INFO, "[%s] MC-DPSK continuation demod failed at pos=%zu",
                      log_prefix_.c_str(), mc_burst_next_pos_);
            finishMCDPSKBurstContinuation(mc_burst_next_pos_, mc_burst_next_abs_);
            return;
        }

        auto soft = mc_waveform->getSoftBits();
        if (soft.size() < LDPC_BLOCK) {
            finishMCDPSKBurstContinuation(mc_burst_next_pos_, mc_burst_next_abs_);
            return;
        }

        frame_decoder_.codec_->setRate(code_rate_);
        std::vector<float> cw0_bits(soft.begin(), soft.begin() + LDPC_BLOCK);
        auto [peek_ok, peek_data] = frame_decoder_.codec_->decode(cw0_bits);
        const size_t bytes_per_cw = v2::getBytesPerCodeword(code_rate_);
        if (!peek_ok || peek_data.size() < bytes_per_cw ||
            peek_data[0] != 0x55 || peek_data[1] != 0x4C) {
            LOG_MODEM(INFO, "[%s] MC-DPSK continuous burst stop: no continuation header at pos=%zu",
                      log_prefix_.c_str(), mc_burst_next_pos_);
            // A frame was due (the previous one said more follow) and carried energy: lost.
            noteMcDpskFrameLost(static_cast<int>(mc_waveform->getModulation()));
            finishMCDPSKBurstContinuation(mc_burst_next_pos_, mc_burst_next_abs_);
            return;
        }
        if (peek_data.size() > bytes_per_cw) {
            peek_data.resize(bytes_per_cw);
        }

        auto hdr = v2::parseHeader(peek_data);
        if (!hdr.valid || !v2::isDataFrame(hdr.type) ||
            hdr.type == v2::FrameType::DATA_REPAIR ||
            hdr.total_cw == 0 || hdr.total_cw > 32) {
            LOG_MODEM(INFO, "[%s] MC-DPSK continuous burst stop: header type=%s valid=%d cw=%d",
                      log_prefix_.c_str(), v2::frameTypeToString(hdr.type),
                      hdr.valid ? 1 : 0, hdr.total_cw);
            finishMCDPSKBurstContinuation(mc_burst_next_pos_, mc_burst_next_abs_);
            return;
        }

        mc_burst_pending_frame_ = true;
        mc_burst_pending_type_ = hdr.type;
        mc_burst_pending_total_cw_ = hdr.total_cw;
        mc_burst_pending_start_pos_ = mc_burst_next_pos_;
        mc_burst_pending_start_abs_ = mc_burst_next_abs_;
        mc_burst_pending_total_samples_ = static_cast<size_t>(
            mc_waveform->getDataOnlySamplesForCWCount(hdr.total_cw));
        mc_burst_pending_consumed_samples_ = one_cw_samples;
        mc_burst_pending_soft_bits_ = std::move(soft);
        mc_burst_next_pos_ = sync_controller_.ring_.wrapRingIndexLocked(mc_burst_next_pos_ + one_cw_samples);
        mc_burst_next_abs_ += one_cw_samples;
        mc_burst_wait_start_time_ = std::chrono::steady_clock::now();
        mc_burst_wait_fed_ = sync_controller_.ring_.total_fed_;
    }

    const size_t remaining_samples =
        mc_burst_pending_total_samples_ > mc_burst_pending_consumed_samples_
            ? mc_burst_pending_total_samples_ - mc_burst_pending_consumed_samples_
            : 0;

    if (remaining_samples > 0) {
        const size_t available = availableFrom(mc_burst_next_pos_);
        if (available < remaining_samples) {
            if (timedOutWaitingFor(remaining_samples)) {
                DecodeResult partial = decodeMCDPSKFrame(
                    mc_burst_pending_soft_bits_, code_rate_,
                    v2::getBytesPerCodeword(code_rate_), mc_burst_snr_, mc_burst_cfo_);
                deliverContinuationResult(partial);
                if (!partial.success) {
                    noteMcDpskFrameLost(static_cast<int>(mc_waveform->getModulation()));
                }
                LOG_MODEM(WARN, "[%s] MC-DPSK continuous burst partial timeout: %s cw=%d",
                          log_prefix_.c_str(), v2::frameTypeToString(mc_burst_pending_type_),
                          mc_burst_pending_total_cw_);
                finishMCDPSKBurstContinuation(mc_burst_next_pos_, mc_burst_next_abs_);
            }
            return;
        }

        std::vector<float> rest = copyFrom(mc_burst_next_pos_, remaining_samples);
        if (!mc_waveform->processDataOnly(SampleSpan(rest.data(), rest.size()))) {
            finishMCDPSKBurstContinuation(frame_start_pos, frame_start_abs);
            return;
        }
        auto rest_soft = mc_waveform->getSoftBits();
        mc_burst_pending_soft_bits_.insert(mc_burst_pending_soft_bits_.end(),
                                          rest_soft.begin(), rest_soft.end());
        mc_burst_next_pos_ = sync_controller_.ring_.wrapRingIndexLocked(mc_burst_next_pos_ + remaining_samples);
        mc_burst_next_abs_ += remaining_samples;
    }

    DecodeResult result = decodeMCDPSKFrame(
        mc_burst_pending_soft_bits_, code_rate_, v2::getBytesPerCodeword(code_rate_),
        mc_burst_snr_, mc_burst_cfo_);
    // The sender marks its turn's last frame (BUG-MCDPSK-ACK-DROPPED): say so BEFORE the
    // callback, so the ACK it triggers carries completed-turn provenance.
    result.physical_turn_complete = frame_policy::hasMcDpskTurnEndMarker(
        result.success, connected_, /*is_mc_dpsk=*/true, result.frame_data);
    if (!result.success) {
        noteMcDpskFrameLost(static_cast<int>(mc_waveform->getModulation()));
    }
    deliverContinuationResult(result);

    const bool more_frag = decodedFrameHasMoreFrag(result);
    const int total_cw = mc_burst_pending_total_cw_;
    // Only a CRC-valid frame proves the next slot (a partial frame's end marker is unknown); the
    // burst ends below when the frame says no frame follows.
    mc_burst_next_slot_proven_ = result.success;
    mc_burst_pending_frame_ = false;
    mc_burst_pending_soft_bits_.clear();
    mc_burst_frames_decoded_++;
    mc_burst_wait_start_time_ = std::chrono::steady_clock::now();
    mc_burst_wait_fed_ = sync_controller_.ring_.total_fed_;

    LOG_MODEM(INFO, "[%s] MC-DPSK continuous burst frame %d decoded: %s %d/%d CW",
              log_prefix_.c_str(), mc_burst_frames_decoded_,
              result.success ? "OK" : "partial",
              result.codewords_ok, result.codewords_ok + result.codewords_failed);

    if (!result.success && result.codewords_ok == 0) {
        finishMCDPSKBurstContinuation(frame_start_pos, frame_start_abs);
        return;
    }

    if (!more_frag || result.physical_turn_complete ||
        mc_burst_frames_decoded_ >= MC_DPSK_MAX_BURST_FRAMES) {
        LOG_MODEM(INFO, "[%s] MC-DPSK continuous burst complete: frames=%d last_cw=%d",
                  log_prefix_.c_str(), mc_burst_frames_decoded_, total_cw);
        finishMCDPSKBurstContinuation(mc_burst_next_pos_, mc_burst_next_abs_);
    }
}
// ============================================================================
// MC-DPSK: Simple sequential codeword decode (no frame interleaving)
// ============================================================================
DecodeResult StreamingDecoder::decodeMCDPSKFrame(const std::vector<float>& soft_bits,
                                                   CodeRate rate, size_t bytes_per_cw,
                                                   float snr, float cfo) {
    DecodeResult result = decodeMCDPSKFrameImpl(soft_bits, rate, bytes_per_cw, snr, cfo);
    result.decoded_mcdpsk = true;
    if (result.success && waveform_) {
        result.decoded_mcdpsk_mod = waveform_->getModulation();
        last_mc_dpsk_rx_modulation_.store(static_cast<int>(waveform_->getModulation()),
                                          std::memory_order_relaxed);
    }
    return result;
}

bool StreamingDecoder::mcDpskCw0IsFrameHeader(const std::vector<float>& soft_bits,
                                              CodeRate rate) {
    constexpr size_t LDPC_BLOCK = v2::LDPC_CODEWORD_BITS;
    if (soft_bits.size() < LDPC_BLOCK) {
        return false;
    }
    std::vector<float> cw0(soft_bits.begin(), soft_bits.begin() + LDPC_BLOCK);
    frame_decoder_.codec_->setRate(rate);
    auto [ok, data] = frame_decoder_.codec_->decode(cw0);
    return ok && data.size() >= 2 &&
           ((data[0] == 0x55 && data[1] == 0x4C) ||
            (data[0] == v2::kWhitenedMagic0 && data[1] == v2::kWhitenedMagic1));
}

bool StreamingDecoder::retryMcDpskFirstFrameConstellation(const std::vector<float>& frame_buffer,
                                                          float decode_cfo,
                                                          std::vector<float>& soft_bits,
                                                          size_t frame_sync_abs) {
    auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    if (!mc || frame_buffer.empty() || mcDpskCw0IsFrameHeader(soft_bits, code_rate_)) {
        return false;
    }
    const Modulation configured = mc->getModulation();
    const SampleSpan frame(frame_buffer.data(), frame_buffer.size());
    for (const Modulation alt : protocol::connection_policy::kMcDpskRungModulations) {
        if (alt == configured) {
            continue;
        }
        mc->configure(alt, code_rate_);
        mc->setFrequencyOffset(decode_cfo);
        if (!processWaveformForCodewords(frame, 1)) {
            continue;
        }
        std::vector<float> alt_bits = mc->getSoftBits();
        if (mcDpskCw0IsFrameHeader(alt_bits, code_rate_)) {
            LOG_MODEM(INFO, "[%s] MC-DPSK first frame decodes at %s (configured %s): "
                      "the sender changed constellation",
                      log_prefix_.c_str(), modulationToString(alt),
                      modulationToString(configured));
            soft_bits = std::move(alt_bits);
            return false;
        }
    }
    // Nothing decodes: restore the configured constellation and its demodulation, so the
    // false-lock test, the PING decision and the metrics downstream see what they saw before.
    mc->configure(configured, code_rate_);
    mc->setFrequencyOffset(decode_cfo);
    processWaveformForCodewords(frame, 1);
    soft_bits = mc->getSoftBits();

    // Loss evidence for the rate controller, but only for a burst that carried data: the data
    // section must read above this burst's own inter-chirp noise (a bare PING chirp, or a sync on
    // noise, reads as noise there). Same test as the continuation's burst-tail check.
    const size_t data_start = static_cast<size_t>(
        std::max(0, mc->getMinSamplesForCWCount(1) - mc->getDataOnlySamplesForCWCount(1)));
    if (frame_buffer.size() <= data_start + 200) return false;
    FIRFilter band = FIRFilter::bandpass(101, 50.0f, 2950.0f, 48000.0f);
    const size_t prime = 100;
    for (size_t i = data_start; i < data_start + prime; ++i) band.process(frame_buffer[i]);
    double sum_sq = 0.0;
    size_t measured = 0;
    for (size_t i = data_start + prime; i < frame_buffer.size(); ++i, ++measured) {
        const float y = band.process(frame_buffer[i]);
        sum_sq += static_cast<double>(y) * static_cast<double>(y);
    }
    const double window_power = sum_sq / static_cast<double>(measured);
    // The first frame's OWN data span at the configured rung (the window may run on over the
    // burst's next frames): its in-band SNR says whether it failed for lack of signal.
    const size_t frame_data = std::min<size_t>(
        measured, static_cast<size_t>(std::max(0, mc->getDataOnlySamplesForCompactFrame(
                      mcDpskCompactCodewords()))));
    double frame_sum_sq = 0.0;
    {
        FIRFilter fband = FIRFilter::bandpass(101, 50.0f, 2950.0f, 48000.0f);
        for (size_t i = data_start; i < data_start + prime; ++i) fband.process(frame_buffer[i]);
        for (size_t i = data_start + prime; i < data_start + prime + frame_data; ++i) {
            const float y = fband.process(frame_buffer[i]);
            frame_sum_sq += static_cast<double>(y) * static_cast<double>(y);
        }
    }
    const double frame_power = frame_data ? frame_sum_sq / static_cast<double>(frame_data) : 0.0;
    bool carried = false;
    mc_lost_first_frame_strong_ = true;
    if (!(sync_noise_ref_rms_ > 0.0f) || sync_noise_ref_samples_ == 0) {
        // The inter-chirp gap read digital silence (no noise reference): any energy is signal (the
        // only absolute test, INV-RX-LEVEL-001; mcDpskMfskLookaheadWanted reads it the same way),
        // and a frame over silence did not fail for lack of signal.
        carried = window_power > 0.0;
    } else {
        const double noise_power =
            static_cast<double>(sync_noise_ref_rms_) * static_cast<double>(sync_noise_ref_rms_);
        carried = mcDpskBurstProvenByChirp() ||
                  !frame_policy::inBandPowerReadsAsNoise(window_power, measured, noise_power,
                                                         sync_noise_ref_samples_,
                                                         inBandNoiseBandwidthHz(), 48000.0);
        // In-band SNR of the frame's own span: (P - N) / N. Every MC-DPSK rung decodes from <= -3 dB
        // (DQPSK, the top one); a frame that failed at >= 0 dB was not a fade of our frame.
        mc_lost_first_frame_strong_ = frame_power - noise_power >= kLostFirstFrameStrongSnr * noise_power;
    }
    // One report per reception: a lost first frame is decoded again by the fixed-CONNECT pass.
    if (carried && frame_sync_abs != mc_first_frame_loss_reported_abs_) {
        mc_first_frame_loss_reported_abs_ = frame_sync_abs;
        noteMcDpskFrameLost(-1);
    }
    return carried;
}

bool StreamingDecoder::continueMcDpskCompactBurstAfterLostFirstFrame(size_t frame_sync_abs,
                                                                     float decode_cfo,
                                                                     size_t resume_pos,
                                                                     size_t resume_abs) {
    auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    // A listener (mfsk_lookahead_allowed_ false, ModemEngine::configureListener) locks every OFDM
    // frame's dual chirp and fails it: it never continues a burst it could not open
    // (BUG-LISTENER-MFSK-LOOKAHEAD-BLIND, the same reasoning as the 16-FSK look-ahead).
    if (!mc || !mcDpskCompactActive() || !mfsk_lookahead_allowed_.load(std::memory_order_relaxed)) {
        return false;
    }
    // A first frame that failed with its own span strong in-band (an OFDM frame's dual chirp on this
    // decoder, interference) is not a fade of a burst of ours: no continuation, no delayed search.
    if (mc_lost_first_frame_strong_) return false;
    // The frame was demodulated at the configured rung (the retry restored it): the burst's other
    // frames sit at that rung's fixed positions. A sender on another rung puts noise or another
    // frame there; the continuation's CRC and burst-tail test end it.
    const int codewords = mcDpskCompactCodewords();
    // The session's rung: the last pass over a lost first frame is the fixed-CONNECT attempt, which
    // holds the waveform at the handshake profile (DBPSK) until it returns.
    const Modulation rung = mc_handshake_profile_frame_ ? mc_handshake_saved_waveform_mod_
                                                        : mc->getModulation();
    const int window = static_cast<int>(protocol::connection_policy::mcDpskWindowSizeForTiming(
        protocol::connection_policy::mcDpskFrameTiming(rung, mc_dpsk_config_.num_carriers,
                                                      mc_dpsk_config_.samples_per_symbol, codewords)));
    if (window <= 1) return false;
    const size_t consumed = static_cast<size_t>(mc->getCompactFrameSamplesAt(rung, codewords));
    size_t next_pos = 0;
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        next_pos = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + consumed);
    }
    const size_t next_abs = frame_sync_abs + consumed;
    // Listen-before-ACK: the rest of the window may still be on the air.
    publishMcDpskCompactAirEnd(true, next_abs,
                               static_cast<size_t>(mc->getCompactDataSamplesAt(rung, codewords)),
                               window - 1);
    pending_total_cw_ = 0;
    // next_slot_proven=false: no flag says a frame follows, so the burst-tail test decides each slot.
    startMCDPSKBurstContinuation(next_pos, next_abs, sync_snr_, decode_cfo, /*next_slot_proven=*/false);
    mc_burst_compact_ = true;
    // Until a slot decodes (which proves the burst and clears this), the search would resume just
    // past the lost frame's training: a burst that was not one hides no chirp from the search.
    mc_burst_compact_fail_pos_ = resume_pos;
    mc_burst_compact_fail_abs_ = resume_abs;
    mc_burst_compact_window_ = window;
    LOG_MODEM(INFO, "[%s] MC-DPSK compact first frame lost at %s: continuing the burst at its fixed "
                    "positions (window %d)",
              log_prefix_.c_str(), modulationToString(rung), window);
    return true;
}

// ─────────────── Compact MC-DPSK DATA frames (protocol/mcdpsk_frame.hpp) ───────────────

bool StreamingDecoder::mcDpskCompactActive() const {
    return connected_ && mode_ == protocol::WaveformMode::MC_DPSK &&
           mc_compact_local_hash_.load() != 0 && mc_compact_peer_hash_.load() != 0;
}

int StreamingDecoder::mcDpskCompactCodewords() const {
    return v2::sanitizeFixedFrameCodewords(fixed_frame_codewords_);
}

std::vector<int> StreamingDecoder::mcDpskCompactCodewordHypotheses() const {
    // The session's geometry first, then every other MC-DPSK ladder geometry at this baud.
    std::vector<int> cws{mcDpskCompactCodewords()};
    for (const auto id : {protocol::LadderRungId::ROBUST_MID, protocol::LadderRungId::ROBUST}) {
        const int cw = v2::sanitizeFixedFrameCodewords(
            protocol::connection_policy::ladderRungForId(id).cw_count);
        if (std::find(cws.begin(), cws.end(), cw) == cws.end()) cws.push_back(cw);
    }
    return cws;
}

// Whether a burst's failed first frame may be a 16-FSK frame the DPSK-sized window cut short: the
// configured rung has 16-FSK below it, the window is shorter than a 16-FSK frame, and the data
// section reads above this burst's own inter-chirp noise (a bare chirp or a sync on noise does not).
bool StreamingDecoder::mcDpskMfskLookaheadWanted(const std::vector<float>& frame_buffer) const {
    const auto* mc = dynamic_cast<const MCDPSKWaveform*>(waveform_.get());
    if (!mfsk_lookahead_allowed_.load(std::memory_order_relaxed)) {
        return false;
    }
    if (!mc || !connected_ || mode_ != protocol::WaveformMode::MC_DPSK ||
        protocol::connection_policy::mcDpskRungBelow(mc->getModulation()) != Modulation::MFSK16 ||
        mc->getModulation() == Modulation::MFSK16) {
        return false;
    }
    const size_t mfsk_span = static_cast<size_t>(
        mc->getCompactFrameSamplesAt(Modulation::MFSK16, mcDpskCompactCodewords()));
    if (frame_buffer.size() >= mfsk_span) {
        return false;
    }
    // A sender drops into 16-FSK only on its second silent timeout in a row
    // (Connection::maybeFallBackMcDpskRungOnTimeout) or on this receiver's command, which configures
    // this waveform to 16-FSK first. Before two consecutive burst starts failed here no 16-FSK frame
    // can be on the air: a first frame lost in a fade must not wait ~5 s more for a 16-FSK span (GUI
    // ITU Good 3 dB: 18 such waits in a 4 KB transfer, 1078 s vs main's 877).
    if (mc_first_frame_failures_in_row_ < 2) {
        return false;
    }
    if (mcDpskBurstProvenByChirp()) {
        return true;
    }
    const size_t data_start = static_cast<size_t>(
        std::max(0, mc->getMinSamplesForCWCount(1) - mc->getDataOnlySamplesForCWCount(1)));
    if (frame_buffer.size() <= data_start + 200) {
        return false;
    }
    FIRFilter band = FIRFilter::bandpass(101, 50.0f, 2950.0f, 48000.0f);
    const size_t prime = 100;
    for (size_t i = data_start; i < data_start + prime; ++i) band.process(frame_buffer[i]);
    double sum_sq = 0.0;
    size_t measured = 0;
    for (size_t i = data_start + prime; i < frame_buffer.size(); ++i, ++measured) {
        const float y = band.process(frame_buffer[i]);
        sum_sq += static_cast<double>(y) * static_cast<double>(y);
    }
    const double window_power = sum_sq / static_cast<double>(measured);
    if (!(sync_noise_ref_rms_ > 0.0f) || sync_noise_ref_samples_ == 0) {
        // The inter-chirp gap read digital silence (no noise reference): any energy is signal.
        return window_power > 0.0;
    }
    const double noise_power =
        static_cast<double>(sync_noise_ref_rms_) * static_cast<double>(sync_noise_ref_rms_);
    return !frame_policy::inBandPowerReadsAsNoise(window_power, measured, noise_power,
                                                  sync_noise_ref_samples_, inBandNoiseBandwidthHz(), 48000.0);
}

std::vector<size_t> StreamingDecoder::mcDpskFirstFrameStages(size_t longest) const {
    std::vector<size_t> stages;
    const auto* mc = dynamic_cast<const MCDPSKWaveform*>(waveform_.get());
    if (!mc || !mcDpskCompactActive() || mc_mfsk_lookahead_pending_) {
        return stages;
    }
    for (const int len : {mc->getMinSamplesForCWCount(1),
                          mc->getMinSamplesForCompactFrame(mcDpskCompactCodewords())}) {
        const size_t n = static_cast<size_t>(std::max(0, len));
        if (n > 0 && n < longest && (stages.empty() || n > stages.back())) {
            stages.push_back(n);
        }
    }
    return stages;
}

size_t StreamingDecoder::mcDpskControlPeekSamples() const {
    const size_t full = mcDpskFullFirstFrameSamples();
    const auto stages = mcDpskFirstFrameStages(full);
    const size_t stage = mcDpskStageIndex();
    return stage < stages.size() ? stages[stage] : full;
}

size_t StreamingDecoder::mcDpskFullFirstFrameSamples() const {
    if (mcDpskCompactActive()) {
        if (const auto* mc = dynamic_cast<const MCDPSKWaveform*>(waveform_.get())) {
            // Long enough for the longest frame the peer may send at any rung above 16-FSK, at
            // every geometry hypothesis (16-FSK-F's half-length frame is a few symbols longer than
            // DBPSK's was; DQPSK's is shorter). A 16-FSK frame (the bottom rung) is about twice as
            // long; the decoder waits for it only after the frame failed at every other rung with
            // energy in its data section (mc_mfsk_lookahead_pending_), so no faster frame waits
            // longer.
            int longest = 0;
            for (const int cw : mcDpskCompactCodewordHypotheses()) {
                for (const Modulation m : protocol::connection_policy::kMcDpskRungModulations) {
                    if (m == Modulation::MFSK16) continue;
                    longest = std::max(longest, mc->getCompactFrameSamplesAt(m, cw));
                }
            }
            // A frame at the configured rung itself: 16-FSK's is the longest (a receiver commanded
            // to 16-FSK that peeked a 4-codeword DBPSK span, 324 symbols, at 486-symbol 16-FSK
            // frames would lose every one).
            longest = std::max(longest, mc->getMinSamplesForCompactFrame(mcDpskCompactCodewords()));
            if (mc_mfsk_lookahead_pending_) {
                longest = std::max(longest, mc->getCompactFrameSamplesAt(Modulation::MFSK16,
                                                                         mcDpskCompactCodewords()));
            }
            return static_cast<size_t>(longest);
        }
    }
    return waveform_ ? static_cast<size_t>(waveform_->getMinSamplesForControlFrame()) : 0;
}

McDpskDataCombiner::Geometry StreamingDecoder::mcDpskCombinerGeometry() const {
    McDpskDataCombiner::Geometry g;
    g.codewords = mcDpskCompactCodewords();
    g.rate = code_rate_;
    g.modulation = waveform_ ? waveform_->getModulation() : Modulation::DBPSK;
    // The direction the frame travelled: the peer sent it to us (mcdpsk_frame::decode's order).
    g.src_hash = mc_compact_peer_hash_.load();
    g.dst_hash = mc_compact_local_hash_.load();
    return g;
}

uint64_t StreamingDecoder::streamPosOfAbs(uint64_t frame_abs) {
    std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
    const uint64_t fed = sync_controller_.ring_.total_fed_;
    const uint64_t behind = fed >= frame_abs ? fed - frame_abs : 0;
    return lifetime_fed_ >= behind ? lifetime_fed_ - behind : 0;
}

std::optional<Bytes> StreamingDecoder::recoverMcDpskDataFrame(const std::vector<float>& soft,
                                                              uint64_t stream_pos) {
    if (mc_data_combiner_clear_requested_.exchange(false, std::memory_order_acq_rel)) {
        mc_data_combiner_.clear();
    }
    auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    // Not during the fixed-CONNECT pass: the waveform is at the handshake profile, so its reading of
    // a data frame is not at the session's rung (it would evict the reception's real copy).
    if (!mc || !connected_ || mc_handshake_profile_frame_) return std::nullopt;
    const auto g = mcDpskCombinerGeometry();
    if (g.src_hash == 0 || g.dst_hash == 0) return std::nullopt;
    const auto out = mc_data_combiner_.onFailed(g, soft, mc->lastDataMfskObservation(), stream_pos);
    if (!out.ok) {
        if (out.stored) {
            LOG_MODEM(INFO, "[%s] MC-DPSK DATA frame held for combining (%s, best match z=%.1f, %zu held)",
                      log_prefix_.c_str(), out.joined ? "with copies of it" : "alone", out.z,
                      mc_data_combiner_.heldCopies());
        }
        return std::nullopt;
    }
    LOG_MODEM(INFO, "[%s] MC-DPSK DATA frame decoded by combining %d copies (+%.1f dB, z=%.1f)",
              log_prefix_.c_str(), out.copies,
              10.0 * std::log10(static_cast<double>(std::max(1, out.copies))), out.z);
    return out.v2_frame;
}

DecodeResult StreamingDecoder::makeMcDpskCompactResult(Bytes v2_frame, float snr_db,
                                                       float cfo_hz) {
    if (mc_data_combiner_clear_requested_.exchange(false, std::memory_order_acq_rel)) {
        mc_data_combiner_.clear();
    }
    // Held copies of this frame are done.
    mc_data_combiner_.noteDecoded(mcDpskCombinerGeometry(), v2_frame, current_frame_stream_pos_);
    DecodeResult result;
    result.success = true;
    result.frame_data = std::move(v2_frame);
    result.frame_type = v2::FrameType::DATA;
    result.codewords_ok = mcDpskCompactCodewords();
    result.codewords_failed = 0;
    result.snr_db = snr_db;
    result.snr_source = SNRSource::SYNC_QUALITY;
    result.sync_quality_db = snr_db;
    result.cfo_hz = cfo_hz;
    // The callers route the frame's measured SNR (populateDecodeMetrics, MCDPSK_IN_BAND) before
    // delivering it. The rung is the waveform's at return: a first frame that decoded at another
    // rung leaves the waveform configured at it.
    result.decoded_mcdpsk = true;
    if (waveform_) {
        result.decoded_mcdpsk_mod = waveform_->getModulation();
        last_mc_dpsk_rx_modulation_.store(static_cast<int>(waveform_->getModulation()),
                                          std::memory_order_relaxed);
    }
    return result;
}

std::optional<DecodeResult> StreamingDecoder::decodeMcDpskCompactFirstFrame(
    const std::vector<float>& frame_buffer, float decode_cfo, std::vector<float>& soft_bits) {
    auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    if (!mc || frame_buffer.empty()) {
        return std::nullopt;
    }
    const int configured_cw = mcDpskCompactCodewords();
    const uint32_t peer = mc_compact_peer_hash_.load();
    const uint32_t local = mc_compact_local_hash_.load();
    // The frame sizes the peer may send (BUG-MCDPSK-FALLBACK-GEOMETRY-UNHEARD): the session's, and
    // the other MC-DPSK ladder geometries'. A sender whose OFDM burst went unacknowledged falls back
    // to the follow's down target (ROBUST_MID: 3 codewords) whatever its MC-DPSK geometry was
    // before; a receiver that never decoded that OFDM burst still listens at the session's
    // geometry (Robust: 4 codewords) and heard nothing again (GUI ITU Good 5 dB seed 49: 13 resends,
    // 22 s each, every one a chirp at 20 dB with no decode).
    const auto codeword_hypotheses = mcDpskCompactCodewordHypotheses();
    auto attempt = [&](const std::vector<float>& bits, int& decoded_cw) {
        for (const int cw : codeword_hypotheses) {
            auto d = protocol::mcdpsk_frame::decode(bits, cw, code_rate_, mc->getModulation(),
                                                    peer, local);
            if (d.ok) {
                decoded_cw = cw;
                return d;
            }
        }
        return protocol::mcdpsk_frame::DecodeResult{};
    };
    // A frame of another geometry: the burst continues at it, and the protocol follows the peer.
    auto adoptGeometry = [&](int cw) {
        if (cw == configured_cw) return;
        LOG_MODEM(INFO, "[%s] MC-DPSK compact first frame is %d codewords (session %d): the "
                  "sender changed geometry", log_prefix_.c_str(), cw, configured_cw);
        setFixedFrameCodewords(cw);
        if (mc_dpsk_geometry_callback_) mc_dpsk_geometry_callback_(cw);
    };
    int decoded_cw = configured_cw;
    auto decoded = attempt(soft_bits, decoded_cw);
    if (decoded.ok) {
        adoptGeometry(decoded_cw);
        return makeMcDpskCompactResult(std::move(decoded.v2_frame), sync_snr_, sync_cfo_);
    }
    const Modulation configured = mc->getModulation();
    const SampleSpan frame(frame_buffer.data(), frame_buffer.size());
    for (const Modulation alt : protocol::connection_policy::kMcDpskRungModulations) {
        if (alt == configured) {
            continue;
        }
        mc->configure(alt, code_rate_);
        mc->setFrequencyOffset(decode_cfo);
        if (!processWaveformForCodewords(frame, 1)) {
            continue;
        }
        std::vector<float> alt_bits = mc->getSoftBits();
        decoded = attempt(alt_bits, decoded_cw);
        if (decoded.ok) {
            LOG_MODEM(INFO, "[%s] MC-DPSK compact first frame decodes at %s (configured %s): "
                      "the sender changed constellation",
                      log_prefix_.c_str(), modulationToString(alt), modulationToString(configured));
            soft_bits = std::move(alt_bits);
            adoptGeometry(decoded_cw);
            return makeMcDpskCompactResult(std::move(decoded.v2_frame), sync_snr_, sync_cfo_);
        }
    }
    // INV-CFO-007: this frame's own chirp read a CFO beyond the multipath phantom bound of the one
    // the tracker held it at (a CFO step waiting for its second reading). The frame's timing came
    // from that reading, so a decode at it is the step's proof: the receiver follows a link whose
    // frequency moved (a receiver that corrected its clock, a retune) without losing this frame.
    const float chirp_cfo = sync_chirp_cfo_hz_;
    if (std::isfinite(chirp_cfo) && std::abs(chirp_cfo - decode_cfo) > chirpPhantomBoundHz()) {
        for (const Modulation alt : protocol::connection_policy::kMcDpskRungModulations) {
            mc->configure(alt, code_rate_);
            mc->setFrequencyOffset(chirp_cfo);
            if (!processWaveformForCodewords(frame, 1)) {
                continue;
            }
            std::vector<float> step_bits = mc->getSoftBits();
            decoded = attempt(step_bits, decoded_cw);
            if (decoded.ok) {
                LOG_MODEM(INFO, "[%s] MC-DPSK compact first frame decodes at its chirp's CFO %.1f Hz "
                          "(held at %.1f Hz, %s): CFO step proven by the frame",
                          log_prefix_.c_str(), chirp_cfo, decode_cfo, modulationToString(alt));
                cfo_tracker_.adoptDecodedStep(chirp_cfo);
                sync_cfo_ = chirp_cfo;
                soft_bits = std::move(step_bits);
                adoptGeometry(decoded_cw);
                return makeMcDpskCompactResult(std::move(decoded.v2_frame), sync_snr_, chirp_cfo);
            }
        }
    }
    mc->configure(configured, code_rate_);
    mc->setFrequencyOffset(decode_cfo);
    processWaveformForCodewords(frame, 1);
    soft_bits = mc->getSoftBits();
    // INV-MCDPSK-DATA-COMBINE-001: a copy of a frame that failed before (or a resend of one decoded).
    if (auto recovered = recoverMcDpskDataFrame(soft_bits, current_frame_stream_pos_)) {
        return makeMcDpskCompactResult(std::move(*recovered), sync_snr_, sync_cfo_);
    }
    return std::nullopt;
}

bool StreamingDecoder::mcDpskUpperRungMarginTest(const std::vector<float>& frame_buffer,
                                                  float decode_cfo) {
    // The frame that just decoded, with the measured in-band noise raised by the gap between this
    // rung's decode threshold and the next one's (connection_policy::mcDpskUpMarginDbFor: 3 dB
    // 16-FSK -> 16-FSK-F, 11 dB 16-FSK-F -> DQPSK, 6.02 dB for a DPSK constellation step, whose
    // phase decision distance halves). The noise rides the real, faded signal, so the test needs
    // no channel model.
    auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    if (!mc || frame_buffer.empty() ||
        (sync_noise_ref_rms_ <= 0.0f && !(mc->lastNoiseVariancePerSample() > 0.0))) {
        return false;
    }
    // In-band noise power P (through the reference FIR, noise bandwidth B = inBandNoiseBandwidthHz)
    // is a one-sided PSD of P/B; white noise of variance v at 48 kHz has PSD v/24000. Adding (f-1)x
    // the PSD: v = (f-1) P 24000/B. (Until 2026-12-01 B was a nominal 2900 Hz: the test added 0.46 dB
    // less noise than its margin.)
    double inband_power =
        static_cast<double>(sync_noise_ref_rms_) * static_cast<double>(sync_noise_ref_rms_);
    const double margin_db = static_cast<double>(
        protocol::connection_policy::mcDpskUpMarginDbFor(mc->getModulation()));
    const double total_factor = std::pow(10.0, margin_db / 10.0);  // noise power, all of it
    double sigma =
        std::sqrt((total_factor - 1.0) * inband_power * 24000.0 / inBandNoiseBandwidthHz());
    // The noise this frame itself carried, symbol by symbol (INV-MCDPSK-NOISE-BINS-001): every data
    // symbol gets (f-1) x ITS noise, so each loses exactly the margin - a crash's symbols and the
    // quiet ones alike. The gap's ~60 ms snapshot (the fallback) is the noise between crashes: under
    // atmospheric noise it added too little and stepped up on frames that had no margin.
    const std::vector<double>* levels = mc->lastNoiseLevels();
    const double frame_var = mc->lastNoiseVariancePerSample();
    const size_t data_start = mc->framePreambleSamples();
    const size_t sps = static_cast<size_t>(std::max(1, mc_dpsk_config_.samples_per_symbol));
    const bool shaped = levels && !levels->empty() && frame_var > 0.0;
    if (shaped) {
        inband_power = frame_var * inBandNoiseBandwidthHz() / 24000.0;
        sigma = std::sqrt((total_factor - 1.0) * frame_var);
    }
    auto sigma_at = [&](size_t i) {
        if (!shaped || i < data_start) return sigma;
        const size_t k = (i - data_start) / sps;
        return k < levels->size() ? sigma * std::sqrt((*levels)[k]) : sigma;
    };
    std::vector<float> noisy(frame_buffer);
    for (size_t i = 0; i + 1 < noisy.size(); i += 2) {
        // Box-Muller from SplitMix64 (deterministic, platform-independent).
        auto next_unit = [&]() {
            uint64_t z = (mc_margin_rng_state_ += 0x9E3779B97F4A7C15ull);
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
            z ^= z >> 31;
            return (static_cast<double>(z >> 11) + 0.5) / 9007199254740992.0;
        };
        const double u1 = next_unit();
        const double u2 = next_unit();
        const double r = std::sqrt(-2.0 * std::log(u1));
        noisy[i] += static_cast<float>(sigma_at(i) * r * std::cos(2.0 * M_PI * u2));
        noisy[i + 1] += static_cast<float>(sigma_at(i + 1) * r * std::sin(2.0 * M_PI * u2));
    }
    MCDPSKWaveform scratch(mc_dpsk_config_);
    scratch.configure(mc->getModulation(), code_rate_);
    scratch.setFrequencyOffset(decode_cfo);
    scratch.setNoiseReferenceRMS(static_cast<float>(std::sqrt(total_factor * inband_power)));
    if (!scratch.process(SampleSpan(noisy.data(), noisy.size()))) {
        return false;
    }
    const auto bits = scratch.getSoftBits();
    return protocol::mcdpsk_frame::decode(bits, mcDpskCompactCodewords(), code_rate_,
                                          mc->getModulation(), mc_compact_peer_hash_.load(),
                                          mc_compact_local_hash_.load()).ok;
}

void StreamingDecoder::deliverMcDpskCompactFirstFrame(DecodeResult result, size_t frame_sync_abs,
                                                      uint32_t gen_at_start) {
    auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    populateDecodeMetrics(result, false, sync_cfo_);
    {
        std::lock_guard<std::mutex> slock(stats_mutex_);
        stats_.frames_decoded++;
    }
    stampRxSubstantive();
    result.physical_turn_complete = frame_policy::hasMcDpskTurnEndMarker(
        true, connected_, /*is_mc_dpsk=*/true, result.frame_data);
    if (result.physical_turn_complete) {
        clearProvisionalBurstAirGate();
    }
    const int codewords = mcDpskCompactCodewords();
    const size_t consumed =
        mc ? static_cast<size_t>(mc->getMinSamplesForCompactFrame(codewords)) : 0;
    const int window = mc ? static_cast<int>(protocol::connection_policy::mcDpskWindowSizeForTiming(
                                protocol::connection_policy::mcDpskFrameTiming(
                                    mc->getModulation(), mc_dpsk_config_.num_carriers,
                                    mc_dpsk_config_.samples_per_symbol, codewords)))
                          : 0;
    // Before the frame reaches the protocol (whose ACK may follow at once): the burst's air end.
    publishMcDpskCompactAirEnd(
        mc != nullptr && !result.physical_turn_complete && decodedFrameHasMoreFrag(result),
        frame_sync_abs + consumed,
        mc ? static_cast<size_t>(mc->getDataOnlySamplesForCompactFrame(codewords)) : 0, window - 1);
    {
        std::lock_guard<std::mutex> qlock(queue_mutex_);
        frame_queue_.push(result);
    }
    captureConstellationSnapshot();  // the GUI's view of this MC-DPSK frame
    if (frame_callback_) {
        frame_callback_(result);
    }
    if (reset_generation_.load(std::memory_order_acquire) != gen_at_start || !mc) {
        return;
    }
    size_t next_pos = 0;
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        next_pos = sync_controller_.ring_.wrapRingIndexLocked(sync_position_ + consumed);
    }
    const size_t next_abs = frame_sync_abs + consumed;
    pending_total_cw_ = 0;
    LOG_MODEM(INFO, "[%s] MC-DPSK compact frame 1 decoded at %s (%d codewords)%s",
              log_prefix_.c_str(), modulationToString(mc->getModulation()), codewords,
              result.physical_turn_complete ? ", end of turn" : "");
    if (!result.physical_turn_complete && decodedFrameHasMoreFrag(result)) {
        startMCDPSKBurstContinuation(next_pos, next_abs, sync_snr_, sync_cfo_,
                                     /*next_slot_proven=*/true);
        mc_burst_compact_ = true;
        mc_burst_compact_fail_pos_ = SIZE_MAX;
        mc_burst_compact_window_ = window;
        return;
    }
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        sync_controller_.ring_.correlation_pos_ = next_pos;
        sync_controller_.ring_.setSearchFloorLocked(next_abs);
        last_decoded_sync_pos_ = sync_position_;
    }
    state_ = DecoderState::SEARCHING;
}

void StreamingDecoder::restoreMcDpskSessionProfile() {
    mc_handshake_profile_frame_ = false;
    if (auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get())) {
        mc->configure(current_modulation_ != mc_handshake_saved_session_mod_
                          ? current_modulation_
                          : mc_handshake_saved_waveform_mod_,
                      code_rate_);
    }
}

void StreamingDecoder::publishMcDpskCompactAirEnd(bool burst_continues, uint64_t frame_end_abs,
                                                  size_t frame_samples, int frames_left) {
    // Listen-before-ACK geometry for compact MC-DPSK bursts (the counterpart of an OFDM
    // descriptor's declared air end, app.cpp geometric gates): frames have a fixed length and a burst
    // holds at most the sender's window, so while a burst continues its latest possible end is
    // known (the receiver may already hold the next frame: the first frame's look-ahead covers a
    // whole frame at the slowest constellation). An ACK the protocol raises mid-burst (a
    // re-ACK for a duplicate, a hole) then waits instead of keying over the sender's remaining
    // frames - on a half-duplex rig it would be unheard and blank this receiver's own reception.
    // The end-of-turn frame's synchronous ACK replaces any held one.
    const uint64_t left = static_cast<uint64_t>(std::max(0, frames_left));
    burst_air_end_abs_.store(
        (burst_continues && left > 0) ? frame_end_abs + left * frame_samples : 0,
        std::memory_order_relaxed);
}

void StreamingDecoder::finishMCDPSKCompactBurst() {
    burst_air_end_abs_.store(0, std::memory_order_relaxed);
    if (mc_burst_compact_fail_pos_ != SIZE_MAX) {
        // Trailing frames failed: hand the search back their first position, where the next
        // burst's chirp may already sit (bursts are queued back to back).
        finishMCDPSKBurstContinuation(mc_burst_compact_fail_pos_, mc_burst_compact_fail_abs_);
    } else {
        finishMCDPSKBurstContinuation(mc_burst_next_pos_, mc_burst_next_abs_);
    }
}

void StreamingDecoder::continueMCDPSKCompactBurst() {
    static_assert(MC_DPSK_MAX_BURST_FRAMES >=
                      static_cast<int>(protocol::connection_policy::kMCDPSKMaxBurstFrames),
                  "a burst continuation must reach the largest MC-DPSK window");
    auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
    if (!mc) {
        finishMCDPSKCompactBurst();
        return;
    }
    constexpr int kSampleRateHz = 48000;
    const int codewords = mcDpskCompactCodewords();
    const size_t frame_samples =
        static_cast<size_t>(mc->getDataOnlySamplesForCompactFrame(codewords));

    size_t available = 0;
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        available = (sync_controller_.ring_.write_pos_ >= mc_burst_next_pos_)
            ? sync_controller_.ring_.write_pos_ - mc_burst_next_pos_
            : sync_controller_.ring_.buffer_capacity_samples_ - mc_burst_next_pos_ +
                  sync_controller_.ring_.write_pos_;
    }
    if (available < frame_samples) {
        if (mcBurstAudioStalled(frame_samples)) {
            LOG_MODEM(INFO, "[%s] MC-DPSK compact burst ended after %d frame(s) (no more audio)",
                      log_prefix_.c_str(), mc_burst_frames_decoded_);
            finishMCDPSKCompactBurst();
        }
        return;
    }
    std::vector<float> window(frame_samples);
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        for (size_t i = 0; i < frame_samples; ++i) {
            window[i] = sync_controller_.ring_.buffer_[
                sync_controller_.ring_.wrapRingIndexLocked(mc_burst_next_pos_ + i)];
        }
    }

    // The burst is over when the next frame's window reads as this burst's own noise (the same
    // in-band test as the v2 continuation, BUG-RX-ABSOLUTE-LEVEL) - unless the frame before it
    // proved this slot holds a frame (mc_burst_next_slot_proven_): the test then only loses it.
    if (!mc_burst_next_slot_proven_ && sync_noise_ref_rms_ > 0.0f &&
        sync_noise_ref_samples_ > 0 && window.size() > 200) {
        FIRFilter band = FIRFilter::bandpass(101, 50.0f, 2950.0f, 48000.0f);
        for (size_t i = 0; i < 100; ++i) band.process(window[i]);
        double sum_sq = 0.0;
        for (size_t i = 100; i < window.size(); ++i) {
            const float y = band.process(window[i]);
            sum_sq += static_cast<double>(y) * static_cast<double>(y);
        }
        const size_t measured = window.size() - 100;
        const double noise_power =
            static_cast<double>(sync_noise_ref_rms_) * static_cast<double>(sync_noise_ref_rms_);
        if (frame_policy::inBandPowerReadsAsNoise(sum_sq / static_cast<double>(measured), measured,
                                                  noise_power, sync_noise_ref_samples_, inBandNoiseBandwidthHz(),
                                                  static_cast<double>(kSampleRateHz))) {
            LOG_MODEM(INFO, "[%s] MC-DPSK compact burst tail after %d frame(s)",
                      log_prefix_.c_str(), mc_burst_frames_decoded_);
            finishMCDPSKCompactBurst();
            return;
        }
    }

    if (!mc->processDataOnly(SampleSpan(window.data(), window.size()))) {
        finishMCDPSKCompactBurst();
        return;
    }
    const auto soft = mc->getSoftBits();
    auto decoded = protocol::mcdpsk_frame::decode(soft, codewords, code_rate_, mc->getModulation(),
                                                  mc_compact_peer_hash_.load(),
                                                  mc_compact_local_hash_.load());
    const size_t frame_pos = mc_burst_next_pos_;
    const size_t frame_abs = mc_burst_next_abs_;
    if (!decoded.ok) {
        // INV-MCDPSK-DATA-COMBINE-001: a copy of a frame that failed before (or a decoded one's resend).
        if (auto recovered = recoverMcDpskDataFrame(soft, streamPosOfAbs(frame_abs))) {
            decoded.ok = true;
            decoded.v2_frame = std::move(*recovered);
        }
    }
    {
        std::lock_guard<std::mutex> lock(sync_controller_.ring_.buffer_mutex_);
        mc_burst_next_pos_ = sync_controller_.ring_.wrapRingIndexLocked(mc_burst_next_pos_ + frame_samples);
    }
    mc_burst_next_abs_ += frame_samples;
    mc_burst_frames_decoded_++;
    mc_burst_wait_start_time_ = std::chrono::steady_clock::now();
    mc_burst_wait_fed_ = sync_controller_.ring_.total_fed_;

    if (decoded.ok) {
        DecodeResult result = makeMcDpskCompactResult(std::move(decoded.v2_frame), mc_burst_snr_,
                                                      mc_burst_cfo_);
        result.physical_turn_complete = frame_policy::hasMcDpskTurnEndMarker(
            true, connected_, /*is_mc_dpsk=*/true, result.frame_data);
        populateDecodeMetrics(result, false, mc_burst_cfo_);
        {
            std::lock_guard<std::mutex> slock(stats_mutex_);
            stats_.frames_decoded++;
        }
        stampRxSubstantive();
        const bool burst_continues = !result.physical_turn_complete &&
                                     decodedFrameHasMoreFrag(result) &&
                                     mc_burst_frames_decoded_ < std::max(1, mc_burst_compact_window_);
        publishMcDpskCompactAirEnd(burst_continues, frame_abs + frame_samples, frame_samples,
                                   std::max(1, mc_burst_compact_window_) - mc_burst_frames_decoded_);
        {
            std::lock_guard<std::mutex> qlock(queue_mutex_);
            frame_queue_.push(result);
        }
        captureConstellationSnapshot();  // the GUI's view of this MC-DPSK frame
        if (frame_callback_) {
            frame_callback_(result);
        }
        mc_burst_compact_fail_pos_ = SIZE_MAX;
        mc_burst_next_slot_proven_ = true;  // it continues only if its flags say a frame follows
        LOG_MODEM(INFO, "[%s] MC-DPSK compact burst frame %d decoded%s",
                  log_prefix_.c_str(), mc_burst_frames_decoded_,
                  result.physical_turn_complete ? ", end of turn" : "");
        if (result.physical_turn_complete || !decodedFrameHasMoreFrag(result)) {
            finishMCDPSKCompactBurst();
            return;
        }
    } else {
        {
            std::lock_guard<std::mutex> slock(stats_mutex_);
            stats_.frames_failed++;
        }
        noteMcDpskFrameLost(static_cast<int>(mc->getModulation()));
        mc_burst_next_slot_proven_ = false;  // a lost frame may have been the turn's last
        publishMcDpskCompactAirEnd(
            mc_burst_frames_decoded_ < std::max(1, mc_burst_compact_window_),
            frame_abs + frame_samples, frame_samples,
            std::max(1, mc_burst_compact_window_) - mc_burst_frames_decoded_);
        if (mc_burst_compact_fail_pos_ == SIZE_MAX) {
            mc_burst_compact_fail_pos_ = frame_pos;
            mc_burst_compact_fail_abs_ = frame_abs;
        }
        LOG_MODEM(INFO, "[%s] MC-DPSK compact burst frame %d lost (agreement %.2f), continuing",
                  log_prefix_.c_str(), mc_burst_frames_decoded_, decoded.extrinsic_agreement);
    }
    if (mc_burst_frames_decoded_ >= std::max(1, mc_burst_compact_window_) ||
        mc_burst_frames_decoded_ >= MC_DPSK_MAX_BURST_FRAMES) {
        LOG_MODEM(INFO, "[%s] MC-DPSK compact burst complete: %d frame(s), window %d",
                  log_prefix_.c_str(), mc_burst_frames_decoded_, mc_burst_compact_window_);
        finishMCDPSKCompactBurst();
    }
}

// INV-HANDSHAKE-COMBINE-001. Every M-FSK CONNECT retry of an attempt is bit-identical (seq 0, no
// counter, a fixed-seed pad: frame_v2.cpp), and so is every replay of a CONNECT_ACK (the cached
// bytes), so the receiver demodulates the copies it failed on JOINTLY: N copies are N times the
// signal energy against N noise realizations, up to +10 log10(N) dB. Joint means the shared tone
// posterior (MultiCarrierDPSKDemodulator::jointMfskSoftBits), not a sum of per-copy bit LLRs.
//   - Only spans that carry the handshake signature are kept (handshake_mfsk::signatureZ; a PING's
//     or PONG's span reads ~0, a real copy 7-16 sigma at -16..-12 dB).
//   - The new copy is tried with all held copies, then with each leave-one-out. A combined decode
//     stands only if the NEW copy carries the decoded codeword (parityAgreementZ): held copies of an
//     older frame must not decode as that frame when a different frame arrives.
//   - A copy whose parity tones match an already-decoded frame's (kSameFrameZ) is that frame's
//     retry, decoded at once: a responder replays its CONNECT_ACK on every later CONNECT copy.
//   - Positions are on the decoder's monotonic sample clock: a re-decode of the same reception is
//     the same position; copies older than the window (four retry intervals of the slowest
//     handshake) are forgotten; a session end (disconnect) clears everything.
void StreamingDecoder::clearHandshakeMfskStateIfRequested() {
    if (!handshake_mfsk_clear_requested_.exchange(false, std::memory_order_acq_rel)) return;
    handshake_mfsk_copies_.clear();
    handshake_mfsk_reference_tones_.clear();
    handshake_mfsk_reference_soft_.clear();
    handshake_mfsk_reference_pos_ = 0;
}

void StreamingDecoder::noteHandshakeMfskDecoded(const Bytes& frame_bytes) {
    clearHandshakeMfskStateIfRequested();
    handshake_mfsk_copies_.clear();
    handshake_mfsk_reference_tones_ = handshake_mfsk::codewordTones(frame_bytes);
    const Bytes coded = v2::encodeFixedFrame(handshake_mfsk::wireBytes(frame_bytes),
                                             v2::kHandshakeMfskRate, v2::kHandshakeMfskCodewords);
    handshake_mfsk_reference_soft_.clear();
    for (uint8_t byte : coded) {
        for (int b = 7; b >= 0; --b) {
            handshake_mfsk_reference_soft_.push_back(((byte >> b) & 1) ? -20.0f : 20.0f);
        }
    }
    handshake_mfsk_reference_pos_ = current_frame_stream_pos_;
}

std::vector<float> StreamingDecoder::combineHandshakeMfskCopies(
    const std::vector<float>& current_soft,
    const MultiCarrierDPSKDemodulator::MfskObservation& current) {
    clearHandshakeMfskStateIfRequested();
    if (current.symbols == 0 || current.E.empty()) return {};
    // Eight copies (seven held + this one): the isolated floor goes -11 / -13 / -15 / -16 dB for
    // 1 / 2 / 4 / 8 copies (test MfskJointCombining); a handshake attempt sends up to nine.
    constexpr size_t kMaxStoredCopies = 7;
    constexpr uint64_t kWindowSamples = 150ULL * 48000ULL;
    constexpr uint64_t kSameReceptionSamples = 24000;  // retries are >= 20 s apart
    const uint64_t now = current_frame_stream_pos_;
    auto age = [now](uint64_t pos) { return now >= pos ? now - pos : UINT64_MAX; };

    handshake_mfsk_copies_.erase(
        std::remove_if(handshake_mfsk_copies_.begin(), handshake_mfsk_copies_.end(),
                       [&](const HandshakeMfskCopy& c) {
                           return age(c.stream_pos) > kWindowSamples ||
                                  c.observation.symbols != current.symbols ||
                                  c.observation.tones != current.tones;
                       }),
        handshake_mfsk_copies_.end());

    if (!handshake_mfsk_reference_tones_.empty() &&
        age(handshake_mfsk_reference_pos_) <= kWindowSamples &&
        handshake_mfsk_reference_soft_.size() >= current_soft.size()) {
        const double z = handshake_mfsk::parityAgreementZ(handshake_mfsk_reference_tones_, current);
        if (z >= handshake_mfsk::kSameFrameZ) {
            LOG_MODEM(INFO, "[%s] M-FSK handshake copy is the decoded frame again (parity agreement "
                            "z=%.1f)",
                      log_prefix_.c_str(), z);
            return std::vector<float>(handshake_mfsk_reference_soft_.begin(),
                                      handshake_mfsk_reference_soft_.begin() +
                                          static_cast<std::ptrdiff_t>(current_soft.size()));
        }
    }

    for (const auto& c : handshake_mfsk_copies_) {
        if (age(c.stream_pos) < kSameReceptionSamples) return {};  // this reception, already held
    }

    const size_t n = handshake_mfsk_copies_.size();
    std::vector<uint32_t> masks;
    if (n > 0) {
        const uint32_t all = (1u << n) - 1u;
        masks.push_back(all);
        for (size_t k = 0; n > 1 && k < n; ++k) masks.push_back(all & ~(1u << k));
    }
    const int bits_per_symbol = handshake_mfsk::bitsPerTone();
    for (uint32_t m : masks) {
        std::vector<const MultiCarrierDPSKDemodulator::MfskObservation*> group{&current};
        for (size_t k = 0; k < n; ++k) {
            if (m & (1u << k)) group.push_back(&handshake_mfsk_copies_[k].observation);
        }
        std::vector<float> sum =
            MultiCarrierDPSKDemodulator::jointMfskSoftBits(group, bits_per_symbol);
        if (sum.size() < current_soft.size()) continue;
        sum.resize(current_soft.size());
        auto status = v2::decodeFixedFrame(sum, v2::kHandshakeMfskRate,
                                           v2::kHandshakeMfskCodewords);
        if (!status.allSuccess()) continue;
        const Bytes decoded = status.reassemble();
        const auto hdr = v2::parseHeader(decoded);
        if (!hdr.valid || !v2::isConnectFrame(hdr.type)) continue;
        const double carries =
            handshake_mfsk::parityAgreementZ(handshake_mfsk::codewordTones(decoded), current);
        const size_t copies = std::bitset<32>(m).count() + 1;
        if (carries < handshake_mfsk::kCopyCarriesFrameZ) {
            LOG_MODEM(INFO, "[%s] M-FSK combined decode of %zu copies rejected: the new copy does "
                            "not carry it (parity agreement z=%.1f)",
                      log_prefix_.c_str(), copies, carries);
            continue;
        }
        LOG_MODEM(INFO, "[%s] M-FSK handshake decoded by combining %zu copies (+%.1f dB, the new "
                        "copy's parity agreement z=%.1f)",
                  log_prefix_.c_str(), copies, 10.0 * std::log10(static_cast<double>(copies)),
                  carries);
        return sum;
    }

    if (handshake_mfsk_copies_.size() >= kMaxStoredCopies) {
        handshake_mfsk_copies_.erase(handshake_mfsk_copies_.begin());
    }
    handshake_mfsk_copies_.push_back({current, now});
    LOG_MODEM(INFO, "[%s] M-FSK handshake copy stored for combining (%zu held)",
              log_prefix_.c_str(), handshake_mfsk_copies_.size());
    return {};
}

DecodeResult StreamingDecoder::decodeMCDPSKFrameImpl(const std::vector<float>& soft_bits,
                                                     CodeRate rate, size_t bytes_per_cw,
                                                     float snr, float cfo) {
    DecodeResult result;
    result.snr_db = snr;
    result.snr_source = SNRSource::SYNC_QUALITY;
    result.sync_quality_db = snr;
    result.cfo_hz = cfo;

    constexpr size_t LDPC_BLOCK = v2::LDPC_CODEWORD_BITS;

    if (soft_bits.size() < LDPC_BLOCK) return result;

    // The FAST handshake frame the first-codeword peek already decoded (one R1/2 codeword on DBPSK).
    if (!mc_handshake_fast_frame_.empty()) {
        Bytes frame = std::move(mc_handshake_fast_frame_);
        mc_handshake_fast_frame_.clear();
        const auto hdr = v2::parseHeader(frame);
        result.success = true;
        result.handshake_fast = true;
        result.codewords_ok = v2::kHandshakeMfskCodewords;
        result.frame_type = hdr.type;
        result.frame_data = std::move(frame);
        LOG_MODEM(INFO, "[%s] FAST handshake frame decode SUCCESS (DBPSK %s, 1 CW)",
                  log_prefix_.c_str(), codeRateToString(v2::kHandshakeMfskRate));
        return result;
    }

    frame_decoder_.codec_->setRate(rate);

    auto tryFixedConnectFrame = [&]() -> DecodeResult {
        DecodeResult fixed;
        fixed.snr_db = snr;
        fixed.snr_source = SNRSource::SYNC_QUALITY;
        fixed.sync_quality_db = snr;
        fixed.cfo_hz = cfo;

        const int cw_count = v2::kConnectFrameCodewords;
        const size_t frame_bits =
            static_cast<size_t>(fec::FrameInterleaver::totalFrameBits(cw_count));
        if (soft_bits.size() < frame_bits) {
            return fixed;
        }

        auto status = v2::decodeFixedFrame(soft_bits, CodeRate::R1_4, cw_count);
        for (size_t i = 0; i < status.decoded.size(); ++i) {
            if (status.decoded[i]) {
                fixed.codewords_ok++;
            } else {
                fixed.codewords_failed++;
            }
        }
        if (!status.allSuccess()) {
            // The same span as the M-FSK handshake frame (handshake_mfsk.hpp): one R1/2 codeword
            // over 16-FSK. The receiver cannot tell the payload modulation before a CRC passes.
            auto* mc = dynamic_cast<MCDPSKWaveform*>(waveform_.get());
            if (!mc || !handshake_mfsk::fits(mc_dpsk_config_)) {
                return fixed;
            }
            const size_t handshake_symbols =
                static_cast<size_t>(v2::kHandshakeMfskCodewords) *
                static_cast<size_t>(v2::LDPC_CODEWORD_BITS) /
                static_cast<size_t>(handshake_mfsk::bitsPerTone());
            const auto mfsk_bits =
                mc->mfskSoftBitsOfLastFrame(v2::kHandshakeMfskTones, handshake_symbols);
            const size_t mfsk_frame_bits = static_cast<size_t>(
                fec::FrameInterleaver::totalFrameBits(v2::kHandshakeMfskCodewords));
            if (mfsk_bits.size() < mfsk_frame_bits) {
                return fixed;
            }
            auto mstatus = v2::decodeFixedFrame(mfsk_bits, v2::kHandshakeMfskRate,
                                                v2::kHandshakeMfskCodewords);
            if (!mstatus.allSuccess()) {
                const double sig_z = handshake_mfsk::signatureZ(mc->lastMfskObservation());
                last_handshake_signature_z_ = std::max(last_handshake_signature_z_, sig_z);
                const std::vector<float> combined =
                    sig_z >= handshake_mfsk::kSignatureStoreZ
                        ? combineHandshakeMfskCopies(mfsk_bits, mc->lastMfskObservation())
                        : std::vector<float>{};
                if (sig_z < handshake_mfsk::kSignatureStoreZ) {
                    LOG_MODEM(INFO, "[%s] M-FSK span without the handshake signature (z=%.1f): "
                                    "not kept for combining",
                              log_prefix_.c_str(), sig_z);
                }
                if (!combined.empty()) {
                    mstatus = v2::decodeFixedFrame(combined, v2::kHandshakeMfskRate,
                                                   v2::kHandshakeMfskCodewords);
                }
            }
            if (!mstatus.allSuccess()) {
                LOG_MODEM(INFO, "[%s] M-FSK handshake decode failed too", log_prefix_.c_str());
                return fixed;
            }
            Bytes assembled = mstatus.reassemble();
            auto hdr = v2::parseHeader(assembled);
            if (!hdr.valid || !v2::isConnectFrame(hdr.type)) {
                return fixed;
            }
            noteHandshakeMfskDecoded(assembled);
            mc->adoptPendingMfskReading();
            DecodeResult mfsk_ok;
            mfsk_ok.snr_db = snr;
            mfsk_ok.snr_source = SNRSource::SYNC_QUALITY;
            mfsk_ok.sync_quality_db = snr;
            mfsk_ok.cfo_hz = cfo;
            mfsk_ok.success = true;
            mfsk_ok.handshake_mfsk = true;
            mfsk_ok.codewords_ok = v2::kHandshakeMfskCodewords;
            mfsk_ok.frame_data = std::move(assembled);
            mfsk_ok.frame_type = hdr.type;
            LOG_MODEM(INFO, "[%s] M-FSK handshake frame decode SUCCESS (%d-FSK %s, DBPSK %d/%d CWs)",
                      log_prefix_.c_str(), v2::kHandshakeMfskTones,
                      codeRateToString(v2::kHandshakeMfskRate), fixed.codewords_ok,
                      fixed.codewords_ok + fixed.codewords_failed);
            return mfsk_ok;
        }

        Bytes assembled = status.reassemble();
        auto hdr = v2::parseHeader(assembled);
        if (!hdr.valid || !v2::isConnectFrame(hdr.type)) {
            return fixed;
        }

        fixed.success = true;
        fixed.frame_data = std::move(assembled);
        fixed.frame_type = hdr.type;
        LOG_MODEM(INFO, "[%s] MC-DPSK fixed CONNECT decode SUCCESS (%d/%d CWs)",
                  log_prefix_.c_str(), fixed.codewords_ok,
                  fixed.codewords_ok + fixed.codewords_failed);
        return fixed;
    };

    // Decode CW0 (header codeword)
    std::vector<float> cw0_bits(soft_bits.begin(), soft_bits.begin() + LDPC_BLOCK);
    auto [ok0, data0] = frame_decoder_.codec_->decode(cw0_bits);

    if (!ok0 || data0.size() < 2 || data0[0] != 0x55 || data0[1] != 0x4C) {
        auto fixed = tryFixedConnectFrame();
        if (fixed.success) {
            return fixed;
        }
        LOG_MODEM(INFO, "[%s] MC-DPSK: CW0 decode failed (ok=%d, size=%zu, magic=0x%02X%02X)",
                  log_prefix_.c_str(), ok0 ? 1 : 0, data0.size(),
                  data0.size() >= 1 ? data0[0] : 0, data0.size() >= 2 ? data0[1] : 0);
        return result;
    }

    // Truncate to bytes_per_cw if needed
    if (data0.size() > bytes_per_cw) data0.resize(bytes_per_cw);

    // Parse header
    auto hdr = v2::parseHeader(data0);
    if (!hdr.valid) {
        auto fixed = tryFixedConnectFrame();
        if (fixed.success) {
            return fixed;
        }
        // Log CRC details for control frames (ACK, etc.)
        if (data0.size() >= 20) {
            uint16_t received_crc = (static_cast<uint16_t>(data0[18]) << 8) | data0[19];

            // Full 18 bytes
            uint8_t full18[18];
            for (int i = 0; i < 18; i++) full18[i] = data0[i];
            uint16_t calc18 = v2::ControlFrame::calculateCRC(full18, 18);

            // Print all 20 bytes for inspection
            LOG_MODEM(INFO, "[%s] MC-DPSK: CRC fail - rcv=0x%04X calc18=0x%04X",
                      log_prefix_.c_str(), received_crc, calc18);
            LOG_MODEM(INFO, "[%s] MC-DPSK: bytes[0-9]  = %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X",
                      log_prefix_.c_str(),
                      data0[0], data0[1], data0[2], data0[3], data0[4],
                      data0[5], data0[6], data0[7], data0[8], data0[9]);
            LOG_MODEM(INFO, "[%s] MC-DPSK: bytes[10-19] = %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X",
                      log_prefix_.c_str(),
                      data0[10], data0[11], data0[12], data0[13], data0[14],
                      data0[15], data0[16], data0[17], data0[18], data0[19]);
        } else {
            LOG_MODEM(INFO, "[%s] MC-DPSK: Header invalid - data too small (%zu bytes)",
                      log_prefix_.c_str(), data0.size());
        }
        return result;
    }

    result.frame_type = hdr.type;
    result.codewords_ok = 1;

    if (hdr.type == v2::FrameType::DATA_REPAIR) {
        auto repair_header = v2::DataRepairFrame::parseHeader(data0);
        if (!repair_header) {
            LOG_MODEM(INFO, "[%s] MC-DPSK: DATA_REPAIR header invalid", log_prefix_.c_str());
            return result;
        }

        const int total_cw = static_cast<int>(repair_header->repair_count) + 1;
        const int avail_cw = static_cast<int>(soft_bits.size() / LDPC_BLOCK);
        auto repair_indices = repair_header->repairIndices();

        result.partial_codewords.type = v2::FrameType::DATA;
        result.partial_codewords.flags = v2::Flags::VERSION_V2;
        result.partial_codewords.seq = repair_header->target_seq;
        result.partial_codewords.src_hash = repair_header->src_hash;
        result.partial_codewords.dst_hash = repair_header->dst_hash;
        result.partial_codewords.total_cw = repair_header->original_total_cw;
        result.partial_codewords.decoded_bitmap = 0;
        result.partial_codewords.from_repair = true;
        result.partial_codewords.data.resize(repair_header->original_total_cw);

        v2::DataRepairFrame decoded_repair = *repair_header;
        decoded_repair.repair_codewords.clear();

        bool all_repair_cws_ok = avail_cw >= total_cw;
        const int decodable_repair_cw = std::min<int>(
            static_cast<int>(repair_indices.size()), std::max(0, avail_cw - 1));
        for (int i = 0; i < decodable_repair_cw; ++i) {
            const int cw_num = i + 1;
            const size_t off = static_cast<size_t>(cw_num) * LDPC_BLOCK;
            std::vector<float> bits(soft_bits.begin() + off, soft_bits.begin() + off + LDPC_BLOCK);
            auto [ok, data] = frame_decoder_.codec_->decode(bits);
            const uint8_t original_cw = repair_indices[static_cast<size_t>(i)];
            if (ok && data.size() >= bytes_per_cw) {
                data.resize(bytes_per_cw);
                result.partial_codewords.decoded_bitmap |= (1u << original_cw);
                result.partial_codewords.data[original_cw] = data;
                decoded_repair.repair_codewords.push_back(data);
                result.codewords_ok++;
            } else {
                all_repair_cws_ok = false;
                result.codewords_failed++;
            }
        }
        if (avail_cw < total_cw) {
            result.codewords_failed += total_cw - avail_cw;
        }

        if (all_repair_cws_ok &&
            decoded_repair.repair_codewords.size() == repair_indices.size()) {
            result.success = true;
            result.frame_data = decoded_repair.serialize();
            LOG_MODEM(INFO, "[%s] MC-DPSK: DATA_REPAIR seq=%d bitmap=0x%04X decoded",
                      log_prefix_.c_str(), repair_header->target_seq,
                      repair_header->repair_bitmap);
        } else {
            result.has_partial_codewords = result.partial_codewords.valid();
            LOG_MODEM(INFO, "[%s] MC-DPSK: DATA_REPAIR seq=%d partial bitmap=0x%08X/%04X",
                      log_prefix_.c_str(), repair_header->target_seq,
                      result.partial_codewords.decoded_bitmap,
                      repair_header->repair_bitmap);
        }
        return result;
    }

    // 1-CW frame (control frame like ACK, PROBE, etc.)
    if (hdr.total_cw == 1) {
        result.success = true;
        result.frame_data = data0;
        LOG_MODEM(DEBUG, "[%s] MC-DPSK: Control frame (1 CW) decoded", log_prefix_.c_str());
        return result;
    }

    // Multi-CW frame - decode remaining codewords sequentially
    int total_cw = hdr.total_cw;
    int avail_cw = static_cast<int>(soft_bits.size() / LDPC_BLOCK);

    result.partial_codewords.type = hdr.type;
    result.partial_codewords.flags = data0.size() >= 4 ? data0[3] : v2::Flags::VERSION_V2;
    result.partial_codewords.seq = hdr.seq;
    result.partial_codewords.src_hash = hdr.src_hash;
    result.partial_codewords.dst_hash = hdr.dst_hash;
    result.partial_codewords.total_cw = static_cast<uint8_t>(std::clamp(total_cw, 0, 32));
    result.partial_codewords.decoded_bitmap = 0x1u;
    result.partial_codewords.data.resize(static_cast<size_t>(std::max(total_cw, 0)));
    result.partial_codewords.data[0] = data0;

    if (avail_cw < total_cw) {
        // Not enough codewords available
        result.frame_data = data0;
        result.codewords_failed = std::max(0, total_cw - avail_cw);
        result.has_partial_codewords = result.partial_codewords.valid();
        LOG_MODEM(DEBUG, "[%s] MC-DPSK: Need %d CWs, have %d - partial", log_prefix_.c_str(), total_cw, avail_cw);
        return result;
    }

    // Set up codeword status for reassembly
    v2::CodewordStatus cw_status;
    cw_status.decoded.resize(total_cw, false);
    cw_status.data.resize(total_cw);
    cw_status.decoded[0] = true;
    cw_status.data[0] = data0;

    // Decode CW1+
    for (int i = 1; i < total_cw; i++) {
        size_t off = i * LDPC_BLOCK;
        std::vector<float> bits(soft_bits.begin() + off, soft_bits.begin() + off + LDPC_BLOCK);

        auto [ok, data] = frame_decoder_.codec_->decode(bits);
        if (ok && data.size() >= bytes_per_cw) {
            data.resize(bytes_per_cw);
            cw_status.decoded[i] = true;
            cw_status.data[i] = data;
            result.partial_codewords.decoded_bitmap |= (1u << i);
            result.partial_codewords.data[static_cast<size_t>(i)] = data;
            result.codewords_ok++;
        } else {
            result.codewords_failed++;
        }
    }

    if (cw_status.allSuccess()) {
        result.success = true;
        result.frame_data = cw_status.reassemble();
        LOG_MODEM(DEBUG, "[%s] MC-DPSK: %d/%d CWs decoded OK", log_prefix_.c_str(), total_cw, total_cw);
    } else {
        result.has_partial_codewords = result.partial_codewords.valid();
        LOG_MODEM(DEBUG, "[%s] MC-DPSK: %d/%d CWs failed", log_prefix_.c_str(),
                  result.codewords_failed, total_cw);
    }

    return result;
}

} // namespace gui
} // namespace ultra
