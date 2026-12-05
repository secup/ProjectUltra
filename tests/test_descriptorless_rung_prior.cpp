// A burst whose descriptor is lost, at a rung the receiver commanded (INV-DESC-RUNG-PRIOR-001,
// BUG-DESC-LOST-MEMBERS-AT-OLD-RUNG).
//
// The receiver's last tone ACK commanded a rung switch; the sender obeyed, and the burst's
// descriptor - the only thing that names the new rung on the air - was lost. Until 2026-12-05
// the receiver demodulated every frame of that burst at its OLD rung and delivered nothing.
// StreamingEncoder burst -> StreamingDecoder, compact frames inside a session, light noise:
//
// 1. Members acquired one by one (wideband, chirp-less burst, head and descriptor lost: the
//    structure search finds each member). With the commanded rung as the prior every surviving
//    member is delivered (8PSK R2/3 cw12 over QPSK R2/3 cw8; QPSK R1/2 cw8 over QPSK R1/4 cw4 - a
//    pilot-grid change); without it none is. A prior the sender did not obey (it stayed at the rung
//    in use) costs one demodulation and delivers the same frames. A prior naming the rung in use
//    (no switch commanded) changes nothing: no trial, the same frames as with no prior.
// 2. A marked group head without its descriptor (chirp-anchored burst): the head's CRC names the
//    rung, the group is armed there and delivered whole; without the prior it is lost.
// 3. The 500 Hz grid, same rule (a narrowband switch burst always carries the chirp).
#include "gui/modem/streaming_decoder.hpp"
#include "gui/modem/streaming_encoder.hpp"
#include "gui/modem/streaming_frame_policy.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/ofdm_data_frame.hpp"
#include "ultra/logging.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/types.hpp"

#include <cmath>
#include <iostream>
#include <optional>
#include <random>
#include <set>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;

namespace {
int failures = 0;
#define CHECK(cond, msg)                              \
    do {                                              \
        if (!(cond)) {                                \
            ++failures;                               \
            std::cout << "FAIL: " << msg << "\n";     \
        }                                             \
    } while (0)

using Rung = StreamingDecoder::RungProfile;

const char* name(const Rung& r) {
    static thread_local std::string s;
    s = std::string(modulationToString(r.mod)) + " " + codeRateToString(r.rate) + " cw" +
        std::to_string(r.cw);
    return s.c_str();
}

ModemConfig geometry(protocol::WaveformMode wf, const Rung& r) {
    ModemConfig cfg = wf == protocol::WaveformMode::OFDM_NARROW ? presets::narrowbandOFDM()
                                                                : presets::balanced();
    cfg.modulation = r.mod;
    cfg.code_rate = r.rate;
    cfg.use_pilots = true;
    cfg.pilot_spacing = ofdm_link_adaptation::recommendedPilotSpacing(r.mod, r.rate);
    return cfg;
}

struct Outcome {
    std::set<Bytes> delivered;  // decoded DATA frames, per frame or per group
    uint32_t trials = 0;
    uint32_t fallbacks = 0;
    uint32_t adoptions = 0;
    Modulation final_mod = Modulation::QPSK;
    CodeRate final_rate = CodeRate::R1_4;
};

// One burst of n compact frames at `sender`, no descriptor; the receiver is at `in_use` and holds
// `prior` (the rung its last ACK commanded). kill_head: the head frame is replaced by noise of the
// burst's level (its descriptor and head lost; the burst goes chirp-less, as a warm one does).
Outcome runBurst(protocol::WaveformMode wf, const Rung& sender, const Rung& in_use,
                 std::optional<Rung> prior, int n, bool kill_head, std::vector<Bytes>& sent,
                 uint32_t seed) {
    std::mt19937 rng(seed);
    const size_t capacity = v2::ofdmSessionPayloadCapacity(sender.rate, sender.cw);
    std::vector<Bytes> frames;
    for (int i = 0; i < n; ++i) {
        Bytes payload(capacity);
        for (auto& b : payload) b = static_cast<uint8_t>(rng() & 0xFF);
        auto f = v2::makeFixedDataFrame("ALPHA", "BRAVO", static_cast<uint16_t>(500 + i), payload,
                                        sender.rate, sender.cw, capacity);
        f.flags = static_cast<uint8_t>(v2::Flags::VERSION_V2 |
                                       (i + 1 < n ? v2::Flags::MORE_FRAG : v2::Flags::FINAL));
        frames.push_back(f.serialize());
    }
    StreamingEncoder encoder;
    encoder.setMode(wf);
    encoder.setOFDMConfig(geometry(wf, sender));
    encoder.setDataMode(sender.mod, sender.rate);
    encoder.setFixedFrameCodewords(sender.cw);
    encoder.setBurstGroupSize(n);
    encoder.setBurstDescriptorEnabled(false);  // the descriptor never reaches the receiver
    encoder.setOfdmCompactFrames(true);
    BurstAnchorOptions anchor;
    anchor.force_full_group_start = !kill_head;
    auto tx = encoder.encodeBurstLight(frames, anchor);
    sent = streaming_frame_policy::preparePhysicalBurstFrames(
        frames, streaming_frame_policy::shouldStampPhysicalBurstEnd(frames.size(), wf, true));

    double power = 0.0;
    for (float v : tx) power += static_cast<double>(v) * v;
    power /= static_cast<double>(tx.size());
    std::normal_distribution<double> unit(0.0, 1.0);
    if (kill_head) {
        const auto cfg = geometry(wf, sender);
        StreamingDecoder probe;
        probe.setConnectedOFDMMode(wf, cfg, sender.mod, sender.rate);
        probe.applyPendingConfigForTesting();
        const size_t frame = probe.waveformFrameSamplesForTesting(sender.cw);
        const size_t head = tx.size() - static_cast<size_t>(n) * frame;
        for (size_t i = head; i < head + frame && i < tx.size(); ++i) {
            tx[i] = static_cast<float>(std::sqrt(power) * unit(rng));
        }
    }

    // Light white noise, 25 dB below the burst in a 3 kHz band.
    std::vector<float> audio(24000, 0.0f);
    audio.insert(audio.end(), tx.begin(), tx.end());
    audio.resize(audio.size() + 3 * 48000, 0.0f);
    const double sigma = std::sqrt(power / std::pow(10.0, 25.0 / 10.0) * (24.0 / 3.0));
    for (auto& v : audio) v += static_cast<float>(sigma * unit(rng));

    StreamingDecoder decoder;
    decoder.setConnectedOFDMMode(wf, geometry(wf, in_use), in_use.mod, in_use.rate);
    decoder.setKnownCFO(0.0f);
    decoder.setFixedFrameCodewords(in_use.cw);
    decoder.setBurstGroupSize(8);
    decoder.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    decoder.setCommandedRungPrior(prior);
    decoder.expectFullOFDMAnchorOnce();
    Outcome out;
    decoder.setBurstGroupCallback([&out](uint16_t, const std::vector<Bytes>& group, bool, float,
                                         uint16_t, uint8_t, bool) {
        for (const auto& f : group) out.delivered.insert(f);
    });
    for (size_t pos = 0; pos < audio.size(); pos += 4800) {
        decoder.feedAudio(audio.data() + pos, std::min<size_t>(4800, audio.size() - pos));
        decoder.processBuffer();
        while (decoder.hasFrame()) {
            auto r = decoder.getFrame();
            if (r.success && v2::isDataFrame(r.frame_type)) out.delivered.insert(r.frame_data);
        }
    }
    out.trials = decoder.rungTrialsForTesting();
    out.fallbacks = decoder.rungFallbacksForTesting();
    out.adoptions = decoder.rungAdoptionsForTesting();
    out.final_mod = decoder.getModulation();
    out.final_rate = decoder.getCodeRate();
    return out;
}

size_t matched(const Outcome& o, const std::vector<Bytes>& sent, size_t first) {
    size_t k = 0;
    for (size_t i = first; i < sent.size(); ++i) k += o.delivered.count(sent[i]);
    return k;
}

void report(const char* what, const Outcome& o, size_t got, size_t want) {
    std::cout << what << ": " << got << "/" << want << " delivered, trials=" << o.trials
              << " fallbacks=" << o.fallbacks << " adoptions=" << o.adoptions << "\n";
}

// 1. Members acquired one by one.
void testMembersAcquiredOneByOne() {
    constexpr auto kWide = protocol::WaveformMode::OFDM_CHIRP;
    constexpr int kN = 5;
    struct Case { Rung sender; Rung in_use; };
    const Case cases[] = {
        {{Modulation::QAM8, CodeRate::R2_3, 12}, {Modulation::QPSK, CodeRate::R2_3, 8}},
        {{Modulation::QPSK, CodeRate::R1_2, 8}, {Modulation::QPSK, CodeRate::R1_4, 4}},
    };
    for (const auto& c : cases) {
        std::vector<Bytes> sent;
        const auto with_prior = runBurst(kWide, c.sender, c.in_use, c.sender, kN, true, sent, 7);
        const size_t got = matched(with_prior, sent, 1);
        report((std::string("commanded ") + name(c.sender) + " over " + name(c.in_use)).c_str(),
               with_prior, got, kN - 1);
        CHECK(got == kN - 1, "every member after the lost head is delivered at the commanded rung "
                                 << name(c.sender) << " (" << got << ")");
        CHECK(with_prior.adoptions == 1 && with_prior.trials == 1,
              "the first decoded member adopts the rung; no later member needs a trial");
        CHECK(with_prior.final_mod == c.sender.mod && with_prior.final_rate == c.sender.rate,
              "the decoder ends at the adopted rung");

        const auto without = runBurst(kWide, c.sender, c.in_use, std::nullopt, kN, true, sent, 7);
        report("  no prior", without, matched(without, sent, 1), kN - 1);
        CHECK(matched(without, sent, 1) == 0 && without.trials == 0,
              "without the prior the switched burst is lost (the bug, " << name(c.sender) << ")");
    }

    // The sender did not obey (its ACK was lost): the burst stays at the rung in use. The trial
    // costs one demodulation on the first member, which then settles the burst at the rung in use.
    {
        const Rung in_use{Modulation::QPSK, CodeRate::R2_3, 8};
        const Rung commanded{Modulation::QAM8, CodeRate::R2_3, 12};
        std::vector<Bytes> sent;
        const auto o = runBurst(kWide, in_use, in_use, commanded, kN, true, sent, 9);
        const size_t got = matched(o, sent, 1);
        report("commanded but not obeyed", o, got, kN - 1);
        CHECK(got == kN - 1, "a burst left at the rung in use still decodes (" << got << ")");
        CHECK(o.trials == 1 && o.fallbacks == 1 && o.adoptions == 0,
              "one trial, one move to the rung in use, then the prior is set aside for the burst");
        CHECK(o.final_mod == in_use.mod && o.final_rate == in_use.rate,
              "the decoder stays at the rung in use");
    }

    // No switch commanded: the prior names the rung in use. Nothing changes.
    {
        const Rung in_use{Modulation::QPSK, CodeRate::R2_3, 8};
        std::vector<Bytes> sent_a, sent_b;
        const auto same = runBurst(kWide, in_use, in_use, in_use, kN, true, sent_a, 9);
        const auto none = runBurst(kWide, in_use, in_use, std::nullopt, kN, true, sent_b, 9);
        CHECK(same.trials == 0 && same.fallbacks == 0 && same.adoptions == 0,
              "a prior naming the rung in use starts no trial");
        CHECK(matched(same, sent_a, 1) == matched(none, sent_b, 1) &&
                  matched(none, sent_b, 1) == kN - 1,
              "and delivers exactly what no prior does");
    }
}

// 2. A marked group head without its descriptor (chirp-anchored burst).
void testMarkedHeadWithoutDescriptor() {
    constexpr auto kWide = protocol::WaveformMode::OFDM_CHIRP;
    constexpr int kN = 4;
    const Rung sender{Modulation::QAM8, CodeRate::R2_3, 12};
    const Rung in_use{Modulation::QPSK, CodeRate::R2_3, 8};
    std::vector<Bytes> sent;
    const auto with_prior = runBurst(kWide, sender, in_use, sender, kN, false, sent, 13);
    const size_t got = matched(with_prior, sent, 0);
    report("marked head, commanded 8PSK R2/3", with_prior, got, kN);
    CHECK(got == kN, "the head's CRC names the rung: the whole group is delivered (" << got << ")");
    CHECK(with_prior.adoptions == 1, "the head adopts the commanded rung");

    const auto without = runBurst(kWide, sender, in_use, std::nullopt, kN, false, sent, 13);
    report("  no prior", without, matched(without, sent, 0), kN);
    CHECK(matched(without, sent, 0) == 0,
          "without the prior a marker-only group is armed at the old rung and lost");

    std::vector<Bytes> sent_same;
    const auto unchanged = runBurst(kWide, in_use, in_use, std::nullopt, kN, false, sent_same, 13);
    CHECK(matched(unchanged, sent_same, 0) == kN && unchanged.trials == 0,
          "no switch commanded: the marker group is delivered as before");
}

// 3. The 500 Hz grid: the same rule.
void testNarrowband() {
    constexpr auto kNarrow = protocol::WaveformMode::OFDM_NARROW;
    constexpr int kN = 2;
    const Rung sender{Modulation::QAM8, CodeRate::R2_3, 8};
    const Rung in_use{Modulation::QPSK, CodeRate::R1_2, 8};
    std::vector<Bytes> sent;
    const auto with_prior = runBurst(kNarrow, sender, in_use, sender, kN, false, sent, 17);
    const size_t got = matched(with_prior, sent, 0);
    report("500 Hz, commanded 8PSK R2/3", with_prior, got, kN);
    CHECK(got == kN && with_prior.adoptions == 1,
          "a 500 Hz switch burst without its descriptor is delivered at the commanded rung");
    const auto without = runBurst(kNarrow, sender, in_use, std::nullopt, kN, false, sent, 17);
    CHECK(matched(without, sent, 0) == 0, "500 Hz without the prior: lost");
}

}  // namespace

int main() {
    setLogLevel(LogLevel::ERROR);
    testMembersAcquiredOneByOne();
    testMarkedHeadWithoutDescriptor();
    testNarrowband();
    if (failures) {
        std::cout << failures << " check(s) failed\n";
        return 1;
    }
    std::cout << "all descriptorless rung prior checks passed\n";
    return 0;
}
