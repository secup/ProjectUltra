// The ACK's way through sim::Air (ack_study.hpp): station 0 sends, station 1 receives; each has
// its sound card on its own clock, the sender's PTT keying and peak-limited transmitter, one path
// between them, the receiver's noise. The session's CFO comes from a chirp the same two radios
// exchanged earlier, through an independent realisation of the same channel.

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

#include "ack_study.hpp"
#include "base/design_channel.hpp"
#include "sim/air.hpp"
#include "sim/random.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"
#include "wire/ack_word.hpp"

namespace ackstudy {

namespace {

namespace sim = ultra::sim;

constexpr std::size_t kHistory = 24000;   // 0.5 s of the channel's noise before the window
constexpr std::size_t kTail = 24000;      // after the latest ACK's end
constexpr int kMaxChirpTries = 20;
// The detector reports a chirp up to its reportLag() (2.7 s wide) after it starts; finish() alone
// does not decide a pair whose correlator block has not filled.
constexpr std::size_t kChirpTail = 144000;

class Player final : public sim::CardClient {
   public:
    explicit Player(std::vector<float> audio) : audio_(std::move(audio)) {}
    bool period(std::span<const float>, std::span<float> played) override {
        for (float& s : played) s = pos_ < audio_.size() ? audio_[pos_++] : 0.0F;
        return true;  // keyed throughout: only the receiver's side matters here
    }

   private:
    std::vector<float> audio_;
    std::size_t pos_ = 0;
};

class Recorder final : public sim::CardClient {
   public:
    bool period(std::span<const float> heard, std::span<float> played) override {
        heard_.insert(heard_.end(), heard.begin(), heard.end());
        std::fill(played.begin(), played.end(), 0.0F);
        return false;
    }
    std::vector<float>& heard() { return heard_; }

   private:
    std::vector<float> heard_;
};

std::optional<sim::FadingProfile> fadingOf(ChannelKind kind) {
    switch (kind) {
        case ChannelKind::Good: return ultra::kItuGood;
        case ChannelKind::Moderate: return ultra::kItuModerate;
        case ChannelKind::Poor: return ultra::kItuPoor;
        default: return std::nullopt;
    }
}

struct Run {
    std::vector<float> heard;
    sim::LinkTruth truth;
};

// Plays `audio` from station 0 to station 1 and records station 1's card.
Run play(std::vector<float> audio, const Scenario& s, double clock_ppm, sim::Random random) {
    const std::size_t length = audio.size();
    sim::StationConfig sender{};
    sender.card.clock_ppm = clock_ppm;
    sender.transmitter.pep_amplitude = kPeak;
    sender.receiver.noise_sigma = kNoiseSigma;
    sender.dial_error_hz = s.dial_hz;
    sim::StationConfig receiver{};
    receiver.transmitter.pep_amplitude = kPeak;
    receiver.receiver.noise_sigma = kNoiseSigma;
    const std::array<sim::StationConfig, 2> stations{sender, receiver};
    const std::array<sim::PairConfig, 1> pairs{
        sim::PairConfig{.from = 0, .to = 1, .snr_db = s.snr_db, .fading = fadingOf(s.channel)}};
    Player player(std::move(audio));
    Recorder recorder;
    const std::array<sim::CardClient*, 2> clients{&player, &recorder};
    sim::Air air(stations, pairs, clients, random.next());
    air.run(static_cast<SampleTime>(length + 4800));
    Run run{.heard = std::move(recorder.heard()), .truth = air.truth(0, 1)};
    return run;
}

// The session's CFO: the strongest chirp the detector finds in an earlier frame of the same two
// radios on the same channel (another fading realisation), tried again on a later frame while the
// detector finds none near where it was sent (that frame's receiver would not have decoded it).
double sessionCfo(const Scenario& s, double clock_ppm, int* tries) {
    const std::vector<float> chirp = ultra::sync::dualChirp(ultra::sync::kWideChirp, kPeak);
    for (int t = 0; t < kMaxChirpTries; ++t) {
        std::vector<float> audio(kHistory / 2, 0.0F);
        const std::size_t at = audio.size();
        audio.insert(audio.end(), chirp.begin(), chirp.end());
        audio.resize(audio.size() + kChirpTail, 0.0F);
        const sim::Random random =
            sim::Random(s.seed).child("session").child(std::to_string(t));
        const Run run = play(std::move(audio), s, clock_ppm, random);
        ultra::sync::ChirpDetector detector(ultra::sync::kWideChirp, 1.0);
        std::vector<ultra::sync::ChirpDetection> found;
        detector.push(run.heard, found);
        detector.finish(found);
        const ultra::sync::ChirpDetection* best = nullptr;
        for (const auto& d : found)
            if (best == nullptr || d.strength > best->strength) best = &d;
        const double sent = run.truth.clock_ratio * static_cast<double>(at) + run.truth.offset_samples;
        if (std::getenv("ACK_DEBUG") != nullptr) {
            std::fprintf(stderr, "session chirp try %d: sent at %.1f, heard %zu samples, %zu found:", t, sent,
                         run.heard.size(), found.size());
            for (const auto& d : found)
                std::fprintf(stderr, " [%lld+%.2f cfo %.3f str %.1f]", static_cast<long long>(d.start), d.start_fraction,
                             d.cfo_hz, d.strength);
            std::fprintf(stderr, "\n");
        }
        if (best != nullptr &&
            std::abs(static_cast<double>(best->start) + best->start_fraction - sent) < 2400.0) {
            *tries = t + 1;
            return best->cfo_hz;
        }
    }
    *tries = -1;
    return s.dial_hz;  // never found: the dial (logged as tries -1)
}

}  // namespace

ChannelKind parseChannel(const std::string& s) {
    if (s == "awgn") return ChannelKind::Awgn;
    if (s == "good") return ChannelKind::Good;
    if (s == "moderate") return ChannelKind::Moderate;
    if (s == "poor") return ChannelKind::Poor;
    throw std::invalid_argument("channel awgn|good|moderate|poor");
}

const char* channelName(ChannelKind kind) {
    switch (kind) {
        case ChannelKind::Good: return "good";
        case ChannelKind::Moderate: return "moderate";
        case ChannelKind::Poor: return "poor";
        default: return "awgn";
    }
}

Heard overTheAir(std::span<const float> keyed, std::size_t lead, const Scenario& s) {
    sim::Random draws = sim::Random(s.seed).child("draws");
    const double sign = draws.uniform() < 0.5 ? -1.0 : 1.0;
    const double clock_ppm = sign * s.clock_ppm;
    const auto window = static_cast<std::size_t>(std::lround(s.window_s * kFs));
    const auto late = static_cast<std::size_t>(draws.uniform() * static_cast<double>(window));
    // The sender's output: silence, then the keyed ACK `late` into the window, then silence to
    // past the latest ACK's end.
    const std::size_t body_at = kHistory + late;  // sender sample of the first modulated sample
    std::vector<float> audio(kHistory + window + kTail, 0.0F);
    if (!keyed.empty()) {
        audio.resize(std::max(audio.size(), body_at - lead + keyed.size() + kTail), 0.0F);
        for (std::size_t n = 0; n < keyed.size(); ++n) audio[body_at - lead + n] = keyed[n];
    }
    const std::size_t total = std::max(audio.size(), kHistory + window + kTail + 2 * 73728);
    audio.resize(total, 0.0F);
    Heard heard;
    heard.clock_ppm = clock_ppm;
    heard.session_cfo_hz = sessionCfo(s, clock_ppm, &heard.chirp_tries);
    Run run = play(std::move(audio), s, clock_ppm, sim::Random(s.seed).child("ack"));
    heard.audio = std::move(run.heard);
    heard.true_start = run.truth.clock_ratio * static_cast<double>(body_at) + run.truth.offset_samples;
    // A tone at 1500 Hz on the sender's card plays at 1500 (1 + e_s) Hz, heard by the receiver's
    // card (at 0 ppm here) with the dial on top.
    heard.true_cfo_hz = 1500.0 / run.truth.clock_ratio + run.truth.dial_offset_hz - 1500.0;
    if (std::getenv("ACK_GENIE_CFO") != nullptr) heard.session_cfo_hz = heard.true_cfo_hz;  // diagnosis only
    // The window as the receiver knows it: where the ACK's first sample may be, `late` before it.
    const double from = heard.true_start - static_cast<double>(late) * run.truth.clock_ratio;
    heard.window_from = static_cast<SampleTime>(std::lround(from));
    heard.window_to = heard.window_from + static_cast<SampleTime>(window);
    if (std::getenv("ACK_GENIE_WINDOW") != nullptr) {  // diagnosis only: the start known to +-256
        heard.window_from = static_cast<SampleTime>(std::lround(heard.true_start)) - 256;
        heard.window_to = heard.window_from + 512;
    }
    return heard;
}

bool Check::operator()(std::span<const std::uint8_t> block) {
    offered.emplace_back(block.begin(), block.end());
    return !refuse_all && ultra::wire::ackAccepts(block, &key);
}

std::vector<std::uint8_t> unpackBits(std::span<const std::uint8_t> packed, std::size_t bits) {
    std::vector<std::uint8_t> out(bits);
    for (std::size_t i = 0; i < bits; ++i)
        out[i] = static_cast<std::uint8_t>((packed[i / 8] >> (7 - i % 8)) & 1U);
    return out;
}

}  // namespace ackstudy
