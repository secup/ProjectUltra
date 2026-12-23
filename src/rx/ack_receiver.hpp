#pragma once

// The tone ACK's receiver. A station that sent a burst knows the window its peer's ACK starts in;
// the receiver searches it as the stream arrives, times the ACK on its whole word's energy (on its
// sync's where no word holds more than noise alone makes), and decodes its block: early, once a
// Costas sync that noise alone would not reach has its word in, else once the window's latest ACK
// has ended (docs/design/rx.md, Tone ACK).

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "dsp/analytic.hpp"
#include "dsp/fft.hpp"
#include "fec/codec.hpp"
#include "phy/ack_tone.hpp"
#include "phy/fsk16.hpp"
#include "rx/ack_grid.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/tone_word_law.hpp"

namespace ultra::rx {

// A run of an ACK's possible starts: stream samples `from` to `to`, both included.
struct AckStarts {
    SampleTime from;
    SampleTime to;
};

// Where an ACK may start: its first sample in the stream between `from` and `to`, both included,
// or in `late`.
struct AckWindow {
    SampleTime from;
    SampleTime to;
    double cfo_hz;  // the session's
    // The block's check: wire::ackAccepts under the call's ACK key, wire::ackKey(pairKey(the ACK's
    // sender, the burst's sender), the call's seq). Under the bare pair key every ACK fails.
    Acceptance accepts;
    // The ACK's one shape: its block's info bits and coded bits (air_bits whole 16-FSK symbols),
    // link's for the acknowledged burst's rung. The search and the decode take only this length.
    // No default, as the fields above: a window must name its code.
    fec::CodeSpec code;
    // A second interval, starting after `from`: a burst may end before the window its receiver
    // reads to, which then answers at the window's end (a short transfer's tail whose descriptor
    // it lost, link.md). One window: its bounds count both intervals' starts, the gap between them
    // is never searched, and it has one event. The late interval is searched once the first's
    // decision failed; intervals whose starts meet are searched as one.
    std::optional<AckStarts> late{};
};

// The window's outcome: the block, or the best timing the search found and what it read there.
struct AckEvent {
    bool decoded = false;
    std::vector<std::uint8_t> info{};  // decoded: the block; else empty
    SampleTime start = 0;              // the ACK's first sample as timed
    double sync = 0.0;                 // the sync's tone energy over the noise per bin, at its best
    double carrier_snr_db = 0.0;       // the word's signal over its noise per bin; -inf: none
    fec::DecodeOutcome outcome{};
    bool early = false;        // decided before the window's latest, at a sync's word end
    bool late = false;         // timed in the late interval, past every start of the first
    std::size_t attempts = 0;  // the window's decodes, this one included
    SampleTime end = 0;        // decoded: one past the last tone, on the same clock as start
};

class AckReceiver {
   public:
    // The tone ACKs of a call on `band`; each window brings its ACK's shape (AckWindow::code).
    explicit AckReceiver(Band band = Band::Wide);

    // The history kept with no window pending: a window may open this far back.
    static constexpr SampleTime kIdleHistory = 96'000;

    // The next ACK's window; it replaces one not yet decided. Set it before the stream passes
    // `from` by more than kIdleHistory: the window is then searched whole, the same whenever it was
    // set.
    void expect(AckWindow window);

    // The next audio, as the sound card delivered it. The window's event comes in the push that
    // takes the stream to the latest ACK's end (`to` plus its length; the late interval's `to`
    // when the first interval's decision failed) plus decisionLag(), or
    // sooner: to the end of a word whose sync clears what noise alone reaches in the window, plus
    // decisionLag() (no later than the latest's), if the block at the timing up to it checks. The
    // same whatever the pushes' sizes.
    void push(std::span<const float> audio, std::vector<AckEvent>& events);

    SampleTime decisionLag() const;

   private:
    // The window's search as the stream arrives: every eighth of a symbol from `from`, the 16
    // tones read at each position; the sync summed at each start whose 12 symbols have arrived
    // (the early decision's evidence), and the whole word's energy at each start whose word has
    // (the timing).
    struct Scan {
        SampleTime from = 0;
        SampleTime last = 0;             // the latest start: the window's, plus the word timing's
        std::size_t starts = 0;          // from `from` to `last`
        std::size_t positions = 0;       // read from: the starts and a word's span after the last
        std::size_t sync_positions = 0;  // whose noise bins are kept: a sync's span after the last
        std::size_t read = 0;
        std::size_t summed = 0;
        std::vector<double> energies;      // positions x tones
        std::vector<std::size_t> gap_end;  // gaps_.size() after each position read
        std::vector<double> words;         // the word's energy at each start whose word is in
        double bound = 0.0;       // the sync's, noise alone's in the window (the early decision)
        double word_bound = 0.0;  // the word's, noise alone's in the window (the timing)
        double best_sum = -1.0;
        std::size_t best_sync = 0;
        std::optional<std::size_t> pending;  // the best sync, above the bound, its word due
        std::optional<AckEvent> refused;     // the last early decode, the check refused
        std::size_t refused_start = 0;
        std::size_t attempts = 0;
    };

    void takeShape(fec::CodeSpec code);
    void openScan(SampleTime from, SampleTime to, std::size_t other, std::size_t attempts);
    std::optional<AckEvent> search(const AckWindow& window);
    SampleTime startOf(std::size_t start) const;
    void readArrived();
    std::optional<AckEvent> advance(const AckWindow& window);
    std::optional<AckEvent> attemptBy(const AckWindow& window, SampleTime now);
    void sum(std::size_t start);
    double wordEnergy(std::size_t start) const;
    std::size_t timing(std::size_t last, std::size_t sync_start, std::size_t gaps) const;
    double statistic(double sum, std::size_t gaps) const;
    AckEvent decide(const AckWindow& window);
    AckEvent decodeAt(const AckWindow& window, SampleTime start, SampleTime latest, double sync);
    SampleTime refine(SampleTime start, SampleTime latest);
    // The 16 tones' energies; the search also keeps the noise bins between them in gaps_.
    void readSymbol(SampleTime at, std::span<double> energies, bool keep_gaps);
    std::size_t indexOf(SampleTime stream_sample) const;  // in history_
    void trimHistory();

    std::size_t startsOver(SampleTime from, SampleTime to) const;

    Band band_;
    phy::ToneBank bank_;
    ack_grid::Steps steps_;
    // The current window's shape (takeShape): its code, word and the word's noise law.
    fec::CodeSpec code_{.info_bits = 0, .air_bits = 0};
    std::size_t word_symbols_ = 0;  // the sync's and the coded bits'
    std::size_t word_span_ = 0;     // search positions past a start: its word's last symbol
    ToneWordLaw sync_law_;          // the sync's energy on noise alone
    ToneWordLaw word_law_;          // the word's
    std::array<int, phy::kAckSyncSymbols> sync_tones_;
    std::vector<fec::Codec> codecs_;  // a decoder per shape met (a call meets one or two)
    std::size_t codec_ = 0;           // the current window's
    dsp::AnalyticFilter analytic_;
    dsp::Fft fft_;
    phy::Fsk16Demodulator demodulator_;
    std::optional<AckWindow> window_;
    std::optional<AckStarts> late_;  // the window's late interval, while its first is searched
    SampleTime late_after_ = 0;      // an event timed past this is the late interval's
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
