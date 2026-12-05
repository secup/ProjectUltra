#pragma once

// Actual symbol timestamps and all estimator reset rules.
//
// This is documentation, not code. The arithmetic half is executable and pinned
// by the `CyclicPrefixGeometry` test (tests/test_cyclic_prefix_geometry.cpp);
// this file is the single statement of WHICH clock each quantity is on and
// WHEN estimator state disappears. Both are prerequisites for comparing a channel
// estimate against simulator truth: truth H is a function of absolute sample time,
// and an estimate is only meaningful relative to the FFT window it was measured in.
//
// ============================================================================
// 1. WHERE A SYMBOL'S FFT WINDOW STARTS
// ============================================================================
//
//   abs_fft_start(s) = A_frame + (T + s) * S + CP
//
//     A_frame  absolute sample index of the frame's anchor = its FIRST training
//              (LTS) sample. Stored as absolute_training_start_sample_ and set by
//              setAbsoluteTrainingPosition() (waveform/ofdm_chirp_waveform.cpp).
//     T        number of training symbols before the data payload.
//     s        frame-relative data-symbol index, 0-based.
//     S        symbol stride = fft_size + cyclic_prefix + symbol_guard
//              (ModemConfig::getSymbolDuration(), include/ultra/types.hpp).
//     CP       cyclic prefix, skipped at the head of each symbol before the FFT
//              (OFDMDemodulator::Impl::extractSymbol, channel_equalizer_baseband.cpp).
//              getCyclicPrefix() = base_cp * (fft_size/512); MEDIUM base 48 => 96
//              samples = 2.00 ms at fft 1024. Production is MEDIUM (presets::balanced()).
//
// The frame-granularity form of this is written out in production code in
// OFDMDemodulator::Impl::equalize (channel_equalizer_equalize.cpp, the genie anchor):
//     anchor = pc.abs_train + pc.training_symbols * pc.symbol_samples
//
// ============================================================================
// 2. THREE CAVEATS THAT WILL SILENTLY CORRUPT A TRUTH-VS-ESTIMATE COMPARISON
// ============================================================================
//
// C1. THE RX SYNC CONVENTION IS NOT SAMPLE-EXACT WITH THE TX SYMBOL GRID.
//     Measured and documented in-tree at the genie anchor in channel_equalizer_equalize.cpp:
//     "the receiver's sync convention puts the RX position up to ~0.7 symbol away
//     from the transmitted one (measured +796 samples on ITU Good)". There is no
//     per-symbol timing recovery that removes it, so whatever residual exists at
//     acquisition is carried unchanged through every symbol of the frame and,
//     via the fixed stride, through every frame of a burst group.
//
//     CONSEQUENCE: an estimate carries a timing-induced linear phase ramp
//     exp(-j*2*pi*k*delta/N) across carriers relative to truth. This is exactly
//     what the truth-H domain contract removes (see tests/test_channel_truth_h.cpp:
//     fit out a global complex scale AND a linear phase ramp, nothing more).
//     Failing to remove it does not look like a bug -- it looks like a channel
//     estimate that is catastrophically wrong, which is precisely how the
//     cross-pass genie in src/ofdm/genie_true_h.hpp produced 0/20 against a 19/20
//     baseline on a channel with no fading at all.
//
// C2. THE WIENER TIME AXIS IS FRAME-RELATIVE, NOT ABSOLUTE.
//     Observations are stamped current_data_symbol_index_ (the frame's LTS at -1;
//     channel_equalizer_pilot.cpp updateChannelEstimate / prefillWienerPilots, read
//     back by estimateWienerChannel), and the history is reset every frame. So the
//     time index RESTARTS AT 0 EVERY FRAME. Any reasoning that treats it as a
//     session-absolute clock is wrong.
//
// C3. ABSOLUTE SAMPLE INDICES ARE PER-EPOCH, NOT SESSION-MONOTONE.
//     StreamingDecoder::reset() sets total_fed_ = 0 (streaming_decoder.cpp),
//     so the absolute timeline rewinds on every reset. Truth H must therefore be
//     sampled on the SAME epoch as the estimate it is compared against.
//
// ============================================================================
// 3. WHEN ESTIMATOR STATE IS DESTROYED
// ============================================================================
//
// Per frame (the common case, and the reason estimator state does NOT accumulate
// across a burst group):
//   ofdm_stream_processor.cpp processPresynced() -- runs for EVERY OFDM
//       data/control frame. Clears channel_estimate to (1,0), SNR state,
//       noise_variance to 0.1, pilot fading stats, previous pilot phases,
//       carrier erasure/EMA, the measured-residual LLR state, Wiener history,
//       carrier phase, constellation.
//       CFO and phase are DELIBERATELY preserved (the pre-set chirp CFO).
//
// Full demodulator reset:
//   ofdm_stream_processor.cpp OFDMDemodulator::reset() -- everything
//       above PLUS CFO -> 0 and chirp_cfo_estimated -> false.
//   streaming_sync_acquisition.cpp runSyncDetectors()  waveform_->reset() at the top
//       of EVERY sync search.
//   streaming_ofdm_decode.cpp retryBurstMarkerFrameTiming(), recoverFrameAtNearbySync():
//       retry paths; both re-arm setAbsoluteTrainingPosition() and CFO afterwards.
//
// Waveform replacement (all estimator state gone, new object):
//   streaming_decoder.cpp setMode() on a waveform-mode change. Note the old
//       waveform is DEFERRED-retired (retired_waveforms_, released at the top of
//       processBuffer), not destroyed inline: destroying it inline is a use-after-free
//       against the decode thread.
//   streaming_decoder.cpp applyPendingConnectedOFDMMode() rebuilds it.
//
// Turnaround:
//   modem_engine.cpp ModemEngine::clearRxBuffer(for_tx_echo)  the pre-TX echo-clear
//       is SKIPPED for connected OFDM TX echo precisely so warm-sync
//       state and the ring timeline survive the turnaround. Re-enabling that clear
//       wipes warm-sync every turnaround.
//
// ============================================================================
// 4. KNOWN GAP (not fixed here; this contract changes no production behaviour)
// ============================================================================
//
// setAbsoluteTrainingPosition() is NOT called on the normal burst-continuation
// path (streaming_burst_interleave.cpp; only lateJoinBurstAccumulation re-arms it), so
// absolute_training_start_sample_ retains the GROUP-HEAD value for frames 2..N of a burst
// group. Consequences: initial_phase_rad (OFDMChirpWaveform::process) uses a stale
// reference -- live on every continuation frame since there is no sample-domain CFO
// pre-correction, benign in practice because each frame's own LTS estimate absorbs a
// constant phase; and genie::passContext().abs_train is wrong for continuation frames, so
// [eqtrace] abs= values and the genie anchor in channel_equalizer_equalize.cpp are correct
// ONLY for group-head frames.
//
// That last point matters for anyone building on the oracles: any per-frame
// truth-vs-estimate comparison must either restrict itself to group-head frames or
// fix the continuation-path anchor first.
namespace ultra::ofdm::symbol_timing {

// Absolute sample index at which data symbol `s` of a frame begins its FFT window.
// See §1 above for the definition of each term.
inline long long absoluteFftWindowStart(long long frame_anchor_sample,
                                        int training_symbols,
                                        int data_symbol_index,
                                        int symbol_stride_samples,
                                        int cyclic_prefix_samples) {
    return frame_anchor_sample +
           static_cast<long long>(training_symbols + data_symbol_index) *
               static_cast<long long>(symbol_stride_samples) +
           static_cast<long long>(cyclic_prefix_samples);
}

}  // namespace ultra::ofdm::symbol_timing
