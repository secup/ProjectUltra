#pragma once

// The tone ACK's receiver. A station that sent a burst knows the window its peer's ACK starts in;
// the receiver searches it for the ACK's Costas sync as the stream arrives, times the ACK on its
// whole word, and decodes its block: early, at a sync noise alone would not reach, else once the
// window's latest ACK has ended (docs/design/rx.md, Tone ACK).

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
    bool decoded = false;
    std::vector<std::uint8_t> info{};  // decoded: the block; else empty
    SampleTime start = 0;              // the ACK's first sample as timed
    double sync = 0.0;                 // the sync's tone energy over the noise per bin, at its best
    double carrier_snr_db = 0.0;       // the word's signal over its noise per bin; -inf: none
    fec::DecodeOutcome outcome{};
    bool early = false;        // decided at the ACK's own end, before the window's latest
    std::size_t attempts = 0;  // the window's decodes, this one included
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
    // takes the stream to the latest ACK's end (`to` plus its length) plus decisionLag(), or
    // sooner: to the end of an ACK whose sync clears what noise alone reaches in the window, plus
    // decisionLag(), if its block checks. The same whatever the pushes' sizes.
    void push(std::span<const float> audio, std::vector<AckEvent>& events);

    SampleTime decisionLag() const;

   private:
    // The window's search as the stream arrives: every eighth of a symbol from `from`, the 16
    // tones read at each position, the sync summed at each start whose 12 symbols have arrived,
    // and the best start so far.
    struct Scan {
        SampleTime from = 0;
        std::size_t starts = 0;     // the window's
        std::size_t positions = 0;  // read from: the starts and the sync's span after the last
        std::size_t read = 0;
        std::size_t summed = 0;
        std::vector<double> energies;      // positions x tones
        std::vector<std::size_t> gap_end;  // gaps_.size() after each position read
        double bound = 0.0;                // the early decision's (earlyBound)
        double best_sum = -1.0;
        std::size_t best = 0;
        std::optional<std::size_t> pending;  // the best start, above the bound, its word due
        std::optional<AckEvent> refused;     // the last early decode, the check refused
        std::size_t refused_start = 0;
        std::size_t attempts = 0;
    };

    SampleTime startOf(std::size_t start) const;
    void readArrived();
    std::optional<AckEvent> advance(const AckWindow& window);
    std::optional<AckEvent> attemptBy(const AckWindow& window, SampleTime now);
    void sum(std::size_t start);
    double statistic(double sum, std::size_t gaps) const;
    AckEvent decide(const AckWindow& window);
    AckEvent decodeAt(const AckWindow& window, SampleTime start, double sync);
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
    Scan scan_;
    std::vector<dsp::Complex> history_;  // analytic output, the first at stream history_start_
    SampleTime history_start_ = 0;
    SampleTime stream_end_ = 0;  // samples pushed
    std::vector<dsp::Complex> block_;
    std::vector<dsp::Complex> mixer_;  // one symbol of exp(-j 2 pi cfo n / fs)
    std::vector<dsp::Complex> work_;
    std::vector<double> energies_;
    std::vector<double> gaps_;            // the noise bins read by the search, in position order
    mutable std::vector<double> median_;  // statistic's workspace
    std::vector<float> llrs_;
};

}  // namespace ultra::rx
