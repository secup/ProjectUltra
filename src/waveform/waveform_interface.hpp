#pragma once

// IWaveform - Abstract interface for all waveform types
//
// This interface enables plugin-style architecture where adding a new waveform
// only requires implementing this interface.
//
// Design principles:
// 1. Waveform owns its sync method (the dual chirp; OFDM's light-LTS and frame-structure searches)
// 2. Waveform handles both TX (modulation) and RX (demodulation)
// 3. Waveform exposes status for GUI display
// 4. CFO correction is handled internally by the waveform

#include "ultra/types.hpp"
#include "ultra/physical_snr.hpp"
#include "protocol/frame_v2.hpp"
#include "ofdm/cpe_cfo.hpp"
#include "ofdm/fading_index.hpp"
#include <limits>
#include <string>
#include <vector>
#include <memory>

namespace ultra {

// Types are defined in ultra/types.hpp - included above

// Capabilities exposed by a waveform for mode selection
struct WaveformCapabilities {
    bool requires_pilots = false;           // Needs pilot symbols (coherent modes)
    float preamble_duration_ms = 500.0f;   // Preamble length for this waveform
};

// Result from sync detection
struct SyncResult {
    bool detected = false;
    int start_sample = -1;          // Sample position where data starts
    int preamble_start_sample = -1; // Frame START (up-chirp begin); audio before
                                    // this point is ambient — usable as an
                                    // idle-noise observation. -1 = unknown
                                    // (e.g. warm-LTS syncs with no chirp).
    int interchirp_gap_start_sample = -1; // Silent gap between up- and down-chirp:
    int interchirp_gap_len = 0;     // noise-only audio AT BURST TIME — the
                                    // per-frame noise reference (same channel
                                    // noise state + fade state as the frame;
                                    // S:N-tracking channel sims scale idle
                                    // noise differently from burst noise).
                                    // -1/0 = unavailable (single chirp, LTS).
    float correlation = 0.0f;       // Peak correlation value (0-1)
    float cfo_hz = 0.0f;            // Estimated carrier frequency offset
    // The burst's own CFO measurement where the detector makes one beside cfo_hz (structure
    // acquisition: the tracked value it searched at plus the LTS1->LTS2 rotation it measured,
    // unambiguous to +-fs/(2 x symbol length) = 20.8 Hz). NaN = no own measurement.
    float measured_cfo_hz = std::numeric_limits<float>::quiet_NaN();
    float gap_error_samples = 0.0f; // Dual-chirp actual_gap - expected_gap
    bool has_training = false;      // True if preamble includes training sequence
};

// Abstract waveform interface
class IWaveform {
public:
    virtual ~IWaveform() = default;

    // Physical channel SNR (handoff §2): burst-time noise reference in, pure
    // power-ratio channel SNR out. Default no-op — only waveforms with a
    // known-power training span (MC-DPSK) implement it.
    // rel_sd: the reference's relative sampling error (in_band::meanPowerRelativeSd), which the
    // physical readings' standard deviations carry.
    virtual void setNoiseReferenceRMS(float /*rms*/, double /*rel_sd*/) {}
    // The last frame's physical SNR over one of its spans (ultra/physical_snr.hpp); unmeasured by
    // default.
    virtual PhysicalSnr physicalSnr(PhysicalSpan) const { return {}; }

    // ========================================================================
    // IDENTITY
    // ========================================================================

    // Capabilities for mode selection logic
    virtual WaveformCapabilities getCapabilities() const = 0;

    // ========================================================================
    // CONFIGURATION
    // ========================================================================

    // Set modulation scheme (QPSK, 8PSK, 16QAM, etc.) and code rate
    virtual void configure(Modulation mod, CodeRate rate) = 0;

    // Apply carrier frequency offset correction (Hz)
    // Called after sync detection with estimated CFO
    virtual void setFrequencyOffset(float cfo_hz) = 0;

    // Set TX frequency offset for testing (simulates radio tuning error)
    // Must be called BEFORE generatePreamble() and modulate()
    virtual void setTxFrequencyOffset(float cfo_hz) = 0;

    // Get current configuration
    virtual Modulation getModulation() const = 0;
    virtual CodeRate getCodeRate() const = 0;

    // ========================================================================
    // TX PATH
    // ========================================================================

    // Generate full preamble (sync sequence + training)
    // Used for: PING, CONNECT, first frame, periodic re-sync
    virtual Samples generatePreamble() = 0;

    // Generate light preamble (training only, no sync sequence)
    // Used for: DATA frames when already connected (saves ~1.2s per frame)
    // Default: falls back to full preamble for waveforms that don't support it
    virtual Samples generateDataPreamble() { return generatePreamble(); }

    // Key-up SETTLING fill for a burst that starts WITHOUT a chirp (structure acquisition):
    // `count` OFDM symbols of fixed pseudo-random data at the current data
    // profile's spectrum and crest factor. On a real radio the TX ALC and the peer's RX AGC
    // settle on these (the job the 1.2 s chirp does for chirp-led bursts) instead of on the
    // first structured frame's LTS. Carries no information; default: unsupported (empty).
    virtual Samples generateSettlingSymbols(size_t count) {
        (void)count;
        return {};
    }

    // Modulate encoded data (the FEC's coded bits, turbo or LDPC, packed as bytes)
    // Returns audio samples ready for transmission
    virtual Samples modulate(const Bytes& encoded_data) = 0;

    // Optional OFDM_CHIRP carrier mask. Default is all-on; non-OFDM waveforms ignore it.
    virtual void setCarrierMask(uint64_t active_mask) { (void)active_mask; }

    // Optional OFDM_CHIRP carrier interleaver (wire name CarrierLDPC V1): a bit permutation over
    // the frame's 648-bit air blocks (turbo or LDPC). TX applies the forward permutation before
    // carrier mapping; RX applies the inverse before the FEC decoder. Non-OFDM waveforms ignore it.
    virtual void setCarrierInterleaverEnabled(bool enabled) { (void)enabled; }


    // ========================================================================
    // RX PATH
    // ========================================================================

    // Detect sync/preamble in sample buffer
    // Returns true if sync detected, fills result with details
    virtual bool detectSync(SampleSpan samples, SyncResult& result, float threshold = 0.3f) = 0;

    // Detect sync on training-only preamble (for DATA frames when connected)
    // Uses known CFO from previous frames, correlates against training pattern
    // Default: falls back to full detectSync for waveforms that don't support it
    virtual bool detectDataSync(SampleSpan samples, SyncResult& result,
                                 float known_cfo_hz = 0.0f, float threshold = 0.3f) {
        (void)known_cfo_hz;  // Unused in default implementation
        return detectSync(samples, result, threshold);
    }

    // Preamble-less FRAME-STRUCTURE acquisition (the connected group-start search): finds a
    // connected-mode light frame (LTS pair + data symbols) anywhere in `samples` without a
    // chirp, for a GROUP START whose arrival time is uncertain (the role the dual chirp plays
    // in chirp mode). In-group frames keep detectDataSync. `false_alarm_budget` is the
    // probability of a false detection allowed for this call (the caller derives it from its
    // search cadence). frameStructureSpanSamples() is the minimum window that holds one whole
    // structure template plus its timing refinement; 0 means unsupported.
    virtual size_t frameStructureSpanSamples() const { return 0; }
    virtual bool detectFrameStructure(SampleSpan samples, SyncResult& result,
                                      float known_cfo_hz, double false_alarm_budget) {
        (void)samples;
        (void)result;
        (void)known_cfo_hz;
        (void)false_alarm_budget;
        return false;
    }
    // A pilot grid the frame-structure search also tests (beside the control grid and the data
    // grid in use): the grid of a rung this receiver commanded and whose descriptor it may lose
    // (INV-DESC-RUNG-PRIOR-001). 0 = none.
    virtual void setStructurePriorPilotSpacing(int pilot_spacing) { (void)pilot_spacing; }
    // Monitor only (BUG-MONITOR-LONE-FRAME-NO-PICK): the pilot grids of every rung of the session
    // ladder, tested too by a receiver that does not know the session's rung (the connect pick
    // unheard). Empty on a station.
    virtual void setStructureLadderPilotSpacings(const std::vector<int>& spacings) { (void)spacings; }

    // Check if this waveform supports light/data preamble mode
    virtual bool supportsDataPreamble() const { return false; }

    // Whether the CFO the next frame starts from is CERTIFIED (a decoded frame proved it since
    // the last reset/revoke; CFOTracker::pilotSeeded()). Certified -> the frame keeps it;
    // uncertified (fresh chirp / rolled back) -> the LTS pair's measurement takes over. See
    // src/ofdm/lts_cfo_update.hpp. Default: ignored.
    virtual void setCfoPriorCertified(bool certified) { (void)certified; }
    // Monitor only (StreamingDecoder::MonitorCfoPrior): the next frame's CFO prior carries no
    // information beyond the LTS pair's own unambiguous range. Default: ignored.
    virtual void setCfoPriorUninformed() {}

    // Process samples after sync detection
    // Returns true if a complete symbol/frame is ready
    // Call getSoftBits() to retrieve demodulated data
    virtual bool process(SampleSpan samples) = 0;

    // Set the absolute sample position where training starts (for CFO phase calc)
    // This is needed because detectSync/detectDataSync return positions relative
    // to the search buffer, but CFO phase accumulation needs the absolute position
    // in the audio stream since sample 0.
    // Default implementation does nothing (for waveforms that don't need it)
    virtual void setAbsoluteTrainingPosition(size_t pos) { (void)pos; }

    // Get soft bits from last process() call
    // Returns LLR values for the FEC decoder (turbo or LDPC)
    virtual std::vector<float> getSoftBits() = 0;

    // RX-local carrier erasure is waveform-specific and must be enabled only by callers that know
    // the current frame has two or more air blocks (the caller's condition, streaming_ofdm_decode.cpp).
    virtual void setRXCarrierErasureEnabled(bool enabled) { (void)enabled; }

    // Reset internal state (call between frames)
    virtual void reset() = 0;

    // ========================================================================
    // STATUS
    // ========================================================================

    // Is demodulator currently synced?
    virtual bool isSynced() const = 0;

    // Demodulator-internal SNR scale from the current signal (dB).
    virtual float estimatedSNR() const = 0;

    // Measurement-quality in-band SNR from OFDM pilot/LTS residuals. The
    // accessor name is historical. Non-OFDM waveforms return false and keep
    // their chirp-derived SNR path.
    virtual bool hasLastOFDMBroadbandSNREstimate() const { return false; }
    // OFDM: the LTS meter's reading of the frame just processed (none carried from an earlier frame)
    // and its sampling error; the same frame's LTS span power through the in-band filter.
    virtual bool frameLtsSnrDb(float& /*db*/, float& /*sd_db*/) const { return false; }
    virtual bool frameLtsSpanPower(double& /*power*/, size_t& /*outputs*/) const { return false; }
    virtual float getLastOFDMBroadbandSNREstimate() const { return 0.0f; }

    // Radio-agnostic decision-directed EVM SNR (dB) from the equalized data
    // constellation's own error vector (feeds the EVM rate selector): consume one
    // finalized physical-frame observation.  Non-OFDM waveforms
    // never publish one.  The one-shot contract prevents an erasure path that
    // did not run the demodulator from inheriting a prior frame's value.
    virtual bool takeEvmSnrEstimate(float& /*evm_snr_db*/,
                                    size_t& /*carrier_count*/) { return false; }
    // This pass's carriers as measured (OFDMDemodulator::takeFrameCarriers); one-shot.
    virtual bool takeFrameCarriers(FrameCarrierReadings& /*out*/) { return false; }

    // Estimated CFO from current signal (Hz)
    virtual float estimatedCFO() const = 0;

    // The waveform's fading index on the amplitude-equivalent scale (power CV / 2) the class
    // boundaries read (protocol::kFadingAwgnMax...). OFDM: the last LTS's single-frame value
    // (INV-OFDM-FADING-INDEX-001); MC-DPSK: frequency CV + temporal CV of its carriers.
    virtual float getFadingIndex() const = 0;
    // MEASUREMENT ONLY (no decision reads it): the two terms getFadingIndex() adds, for a waveform
    // whose index is such a sum (MC-DPSK: frequency CV of the per-carrier / per-tone magnitudes, and
    // the noise-corrected temporal CV). false = the waveform's index has no such split (OFDM).
    virtual bool getFadingComponents(float& /*frequency*/, float& /*temporal*/) const { return false; }
    // MEASUREMENT ONLY: the temporal term's significance z and what z would read on the design fading
    // channel (mean, spread, skew; INV-MCDPSK-TEMPORAL-Z-001), from the demodulation
    // getFadingComponents reads. NaN = unmeasured. false = the waveform has none (OFDM: the decoder
    // measures z against its session's LTS profile).
    struct TemporalFadingZ {
        float z = std::numeric_limits<float>::quiet_NaN();
        float design = std::numeric_limits<float>::quiet_NaN();
        float design_sd = std::numeric_limits<float>::quiet_NaN();
        float design_skew = std::numeric_limits<float>::quiet_NaN();
    };
    virtual bool getTemporalFadingZ(TemporalFadingZ& /*out*/) const { return false; }
    // OFDM: the last LTS's carrier powers and estimate variance and its serial (0 = none); the
    // decoder measures them against the session's static profile.
    virtual uint64_t getLastLtsPowers(ofdm::fading_index::LtsPowers& /*out*/) const { return 0; }
    virtual float getLastPilotFrequencyCV() const { return 0.0f; }
    virtual float getLastPilotTemporalCV() const { return 0.0f; }
    virtual float getLastPilotTemporalAutocov() const { return -1.0f; }
    virtual float getLastPilotSymbolMeanCV() const { return 0.0f; }

    // Last OFDM LTS channel metrics. Non-OFDM waveforms return safe defaults.
    virtual float getLastLTSSignalPower() const { return 1.0f; }
    virtual float getLastLTSChannelMagnitude() const { return 1.0f; }
    virtual float getLastLTSResidualCFOHz() const { return 0.0f; }
    // What the last frame measured about its own CFO error (OFDM; src/ofdm/cpe_cfo.hpp).
    virtual cpe_cfo::FrameMeasurement getFrameCfoMeasurement() const { return {}; }
    // LTS-pair structure statistic of the last processed frame (0 = unavailable).
    virtual float getLastLTSPairChi() const { return 0.0f; }

    // Push measured Wiener correlation-model params (Doppler Hz / delay spread s) from the
    // channel-class verdict (OFDM only; non-OFDM modes ignore). See the design doc.
    virtual void setWienerChannelParams(float /*doppler_hz*/, float /*delay_spread_s*/) {}

    // Burst group-start marker: true if last detectDataSync() detected negated LTS1
    // Only meaningful for OFDM (OFDMChirpWaveform, wideband and 500 Hz; uses LTS autocorrelation sign)
    virtual bool groupStartMarkerLatched() const { return false; }
    // The light-LTS sync score (detectDataSync) noise reaches with probability `budget` per search
    // (signal_policy::ltsPairNoiseThreshold over this geometry); 0 = no group-start marker here.
    virtual float groupStartMarkerNoiseThreshold(double /*budget*/) const { return 0.0f; }
    // Drop the latched marker of the last detectDataSync (the frame is sized and judged as an
    // unmarked frame); the demodulator still undoes the negated LTS1 it detected.
    virtual void releaseGroupStartMarkerLatch() {}

    // Last LTS-derived timing offset in samples. Positive means start later.
    virtual float getLastTimingOffsetSamples() const { return 0.0f; }

    // Get constellation symbols for GUI display
    virtual std::vector<std::complex<float>> getConstellationSymbols() const = 0;

    // Modulation of the symbols from getConstellationSymbols(), so the GUI can
    // draw the matching reference grid. Default QPSK for waveforms that don't
    // expose it (e.g. MC-DPSK); OFDM overrides with the buffer's actual modulation.
    virtual Modulation getConstellationModulation() const { return Modulation::QPSK; }

    // ========================================================================
    // FRAME GEOMETRY AND SIZING (the encoder's and decoder's buffer arithmetic)
    // ========================================================================

    // Pilot spacing (0 = no pilots). Used by encoder/decoder to compute data carrier count.
    virtual int getPilotSpacing() const { return 0; }

    // Number of carriers (for multi-carrier modes)
    virtual int getCarrierCount() const = 0;

    // Get samples required for one complete symbol
    virtual int getSamplesPerSymbol() const = 0;

    // Get total preamble duration in samples (full preamble with sync)
    virtual int getPreambleSamples() const = 0;

    // Get light preamble duration in samples (training only)
    // Default: same as full preamble for waveforms that don't support light mode
    virtual int getDataPreambleSamples() const { return getPreambleSamples(); }

    // Get minimum samples needed AFTER sync detection for one complete frame
    // This includes training, reference, and data for at least one codeword
    // Used by streaming receivers to know when enough samples are available
    virtual int getMinSamplesForFrame() const = 0;

    // Get minimum samples for a 1-CW control frame (ACK, NACK, etc.)
    // Default: same as full frame (override for OFDM to get shorter ACK frames)
    virtual int getMinSamplesForControlFrame() const { return getMinSamplesForFrame(); }

    // Get minimum samples for a frame with exactly N codewords
    // Used by decoder to compute exact buffer sizes after peeking CW0 header
    virtual int getMinSamplesForCWCount(int num_cw) const = 0;
};

// Convenience alias
using WaveformPtr = std::unique_ptr<IWaveform>;

} // namespace ultra
