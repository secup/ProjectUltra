#pragma once

// The tone ACK's receiver. A station that sent a burst knows the window its peer's ACK starts in;
// the receiver searches it for the ACK's Costas sync, times the ACK on its whole word, and decodes
// its block (docs/design/rx.md, Tone ACK).

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "dsp/analytic.hpp"
#include "dsp/fft.hpp"
#include "fec/codec.hpp"
#include "phy/fsk16.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::rx {

// Where an ACK may start: its first sample in the stream between `from` and `to`, both included.
struct AckWindow {
    SampleTime from;
    SampleTime to;
    double cfo_hz;  // the session's
    // The block's check: wire::ackAccepts under the call's ACK key, wire::ackKey(pairKey(the ACK's
    // sender, the burst's sender), the call's seq). Under the bare pair key every ACK fails.
    Acceptance accepts;
};

// The window's outcome: the block, or the best timing the search found and what it read there.
struct AckEvent {
    bool decoded;
    std::vector<std::uint8_t> info;  // decoded: the block; else empty
    SampleTime start;                // the ACK's first sample as timed
    double sync;                     // the sync's tone energy over the noise per bin, at its best
    double carrier_snr_db;           // the word's signal over its noise per bin; -inf: none
    fec::DecodeOutcome outcome;
};

class AckReceiver {
   public:
    // code: the ACK block's info bits and its coded bits (air_bits whole 16-FSK symbols).
    explicit AckReceiver(fec::CodeSpec code);

    // The history kept with no window pending: a window may open this far back.
    static constexpr SampleTime kIdleHistory = 96'000;

    // The next ACK's window; it replaces one not yet decided. Set it before the stream passes
    // `from` by more than kIdleHistory: the window is then searched whole, the same whenever it was
    // set.
    void expect(AckWindow window);

    // The next audio, as the sound card delivered it. The window's event comes in the push that
    // takes the stream to the latest ACK's end (`to` plus its length) plus decisionLag().
    void push(std::span<const float> audio, std::vector<AckEvent>& events);

    SampleTime decisionLag() const;

   private:
    AckEvent decide(const AckWindow& window);
    bool searchSync(SampleTime from, SampleTime to, AckEvent& event);
    SampleTime refine(SampleTime start);
    // The 16 tones' energies; the search also keeps the noise bins between them in gaps_.
    void readSymbol(SampleTime at, std::span<double> energies, bool keep_gaps);
    std::size_t indexOf(SampleTime stream_sample) const;  // in history_
    void trimHistory();

    fec::CodeSpec code_;
    fec::Codec codec_;
    dsp::AnalyticFilter analytic_;
    dsp::Fft fft_;
    phy::Fsk16Demodulator demodulator_;
    std::optional<AckWindow> window_;
    std::vector<dsp::Complex> history_;  // analytic output, the first at stream history_start_
    SampleTime history_start_ = 0;
    SampleTime stream_end_ = 0;  // samples pushed
    std::vector<dsp::Complex> block_;
    std::vector<dsp::Complex> mixer_;  // one symbol of exp(-j 2 pi cfo n / fs)
    std::vector<dsp::Complex> work_;
    std::vector<double> energies_;
    std::vector<double> gaps_;  // the noise bins read by the search
    std::vector<float> llrs_;
};

}  // namespace ultra::rx
