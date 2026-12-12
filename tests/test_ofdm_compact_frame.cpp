// Compact OFDM DATA frame (INV-OFDM-FRAME-001, protocol/ofdm_data_frame.hpp).
//
// 1. Codec: every fixed-frame geometry round-trips at its compact capacity (11 bytes more than the
//    v2 layout); the position byte; a frame from another session fails; the decoder still accepts
//    the v2 layout; a failed decode's hard decisions identify the frame by its header CRC.
// 2. End to end (StreamingEncoder burst -> StreamingDecoder, clean channel): inside a session every
//    member decodes at compact capacity and reports its place in the burst; without a session the
//    encoder keeps the v2 layout.
// 3. Lone frame rate (INV-LONE-RATE-001): a DATA frame sent on its own rides the lowest rate on the
//    session's pilot grid that holds it (QPSK R3/4 session -> R1/2); a receiver set to the session
//    rate decodes it; a payload too big for R1/2 stays at R3/4; with noise the lone frame survives
//    where the session-rate frame fails.
// 4. Refusal: a session DATA frame larger than the compact layout is refused (no v2-layout
//    fallback), alone or in a burst; outside a session a frame larger than the v2 layout is refused
//    (it was truncated); a burst pad frame keeps the v2 layout inside a session.
#include "gui/modem/data_frame_combiner.hpp"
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
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;
namespace of = ultra::protocol::ofdm_frame;

namespace {
int failures = 0;
#define CHECK(cond, msg)                                  \
    do {                                                  \
        if (!(cond)) {                                    \
            ++failures;                                   \
            std::cout << "FAIL: " << msg << "\n";         \
        }                                                 \
    } while (0)

std::vector<float> llrsFor(const Bytes& air, size_t bits, float magnitude = 8.0f) {
    std::vector<float> llr(bits);
    for (size_t i = 0; i < bits; ++i) {
        const int bit = (air[i / 8] >> (7 - (i % 8))) & 1;
        llr[i] = bit ? -magnitude : magnitude;
    }
    return llr;
}

Bytes randomBytes(std::mt19937& rng, size_t n) {
    Bytes b(n);
    for (auto& x : b) x = static_cast<uint8_t>(rng() & 0xFF);
    return b;
}

void testCodec() {
    std::mt19937 rng(7);
    const uint32_t alpha = v2::hashCallsign("ALPHA"), bravo = v2::hashCallsign("BRAVO");
    for (CodeRate rate : {CodeRate::R1_4, CodeRate::R1_2, CodeRate::R2_3, CodeRate::R3_4}) {
        for (int cw : {1, 4, 5, 8, 16}) {
            const size_t info = of::infoBytesFor(rate, cw);
            const size_t capacity = info - of::kHeaderBytes;
            CHECK(capacity == v2::getFixedFramePayloadCapacity(rate, cw) + 11,
                  "compact capacity is the v2 one + 11 bytes (cw " << cw << ")");
            auto frame = v2::makeFixedDataFrame("ALPHA", "BRAVO", 0x1234, randomBytes(rng, capacity),
                                                rate, cw, capacity);
            frame.flags = static_cast<uint8_t>(v2::Flags::VERSION_V2 | v2::Flags::MORE_FRAG);
            const Bytes v2_bytes = frame.serialize();
            of::Position pos;
            pos.index = cw % 3;
            pos.count = 3;
            const auto air = of::encode(v2_bytes, rate, cw, pos);
            CHECK(air.has_value(), "a full compact frame encodes");
            if (!air) continue;
            const size_t bits = static_cast<size_t>(cw) * 648;
            CHECK(air->size() * 8 == bits, "same air geometry as the v2 frame");
            const auto llr = llrsFor(*air, bits);
            const auto d = of::decode(llr, rate, cw, alpha, bravo, /*session_known=*/true);
            CHECK(d.ok && d.compact, "decodes as compact");
            CHECK(d.frame == v2_bytes, "rebuilds the v2 frame byte for byte (cw " << cw << ")");
            CHECK(d.position.index == pos.index && d.position.count == 3, "carries its position");
            const auto other = of::decode(llr, rate, cw, alpha, v2::hashCallsign("CHARLIE"), true);
            CHECK(!other.ok, "another session's receiver rejects it");
            const auto unknown = of::decode(llr, rate, cw, 0, 0, /*session_known=*/false);
            CHECK(!unknown.ok, "a receiver outside the session cannot verify it");
            // The v2 layout still decodes, through the same call.
            if (v2_bytes.size() > info) continue;  // the compact capacity does not fit v2
            const auto v2_air = v2::encodeTurboFixedFrame(v2_bytes, rate, cw);
            const auto dv = of::decode(llrsFor(v2_air, bits), rate, cw, alpha, bravo, true);
            CHECK(dv.ok && !dv.compact, "the v2 layout is accepted too");
        }
    }
    // A v2-capacity frame in the v2 layout, decoded by a session receiver.
    {
        auto frame = v2::makeFixedDataFrame("ALPHA", "BRAVO", 9, randomBytes(rng, 40), CodeRate::R1_2, 5);
        const Bytes v2_bytes = frame.serialize();
        const auto v2_air = v2::encodeTurboFixedFrame(v2_bytes, CodeRate::R1_2, 5);
        const auto st = of::decodeStatus(llrsFor(v2_air, 5 * 648), CodeRate::R1_2, 5, alpha, bravo, true);
        CHECK(st.allSuccess() && st.reassemble() == v2_bytes, "v2 layout through decodeStatus");
    }
    // Position byte.
    for (int count = 1; count <= 16; ++count) {
        for (int index = 0; index < count; ++index) {
            of::Position p;
            p.index = index;
            p.count = count;
            const auto q = of::unpackPosition(of::packPosition(p));
            CHECK(q.index == index && q.count == count, "position " << index << "/" << count);
        }
    }
    CHECK(!of::unpackPosition(of::kPositionUnknown).known(), "0xF0 reads as unknown");
    // The header CRC: a failed decode's hard decisions identify the frame when the header bits
    // are right, whatever the payload bits are, and only for this session.
    {
        const CodeRate rate = CodeRate::R1_4;
        const int cw = 4;
        const size_t capacity = of::infoBytesFor(rate, cw) - of::kHeaderBytes;
        auto frame = v2::makeFixedDataFrame("ALPHA", "BRAVO", 77, randomBytes(rng, capacity), rate, cw, capacity);
        of::Position pos;
        pos.index = 1;
        pos.count = 2;
        const auto air = of::encode(frame.serialize(), rate, cw, pos);
        const auto d = of::decode(llrsFor(*air, cw * 648), rate, cw, alpha, bravo, true);
        Bytes info = d.hard_info;
        CHECK(info.size() > of::kHeaderBytes + 10, "the decode exposes its information bytes");
        if (info.size() > of::kHeaderBytes + 10) {
            info[of::kHeaderBytes + 5] ^= 0x5A;  // a payload error
            const auto h = of::parseHeader(info, rate, cw, alpha, bravo);
            CHECK(h && h->seq == 77 && h->position.index == 1 && h->position.count == 2,
                  "a frame with payload errors is still identified by its header CRC");
            CHECK(!of::parseHeader(info, rate, cw, alpha, v2::hashCallsign("CHARLIE")),
                  "the header CRC is session-seeded");
            info[1] ^= 0x01;  // a header error
            CHECK(!of::parseHeader(info, rate, cw, alpha, bravo),
                  "a header error fails the header CRC");
        }
    }
}

ModemConfig ofdmGeometry(Modulation mod, CodeRate rate) {
    ModemConfig cfg;
    cfg.fft_size = 1024;
    cfg.num_carriers = 59;
    cfg.sample_rate = 48000;
    cfg.center_freq = 1500.0f;
    cfg.cp_mode = CyclicPrefixMode::MEDIUM;
    cfg.modulation = mod;
    cfg.code_rate = rate;
    cfg.use_pilots = true;
    cfg.pilot_spacing = ofdm_link_adaptation::recommendedPilotSpacing(mod, rate);
    return cfg;
}

// One clean burst of `n` frames; returns the decoded frames' (payload, position).
struct Member { Bytes frame; int index; int count; };
std::vector<Member> runBurst(bool session, int n, size_t payload_bytes, std::vector<Bytes>& sent) {
    const Modulation mod = Modulation::QPSK;
    const CodeRate rate = CodeRate::R1_2;
    const int cw = 5;
    std::mt19937 rng(3);
    std::vector<Bytes> frames;
    const size_t capacity = v2::ofdmSessionPayloadCapacity(rate, cw);
    for (int i = 0; i < n; ++i) {
        auto f = v2::makeFixedDataFrame("ALPHA", "BRAVO", static_cast<uint16_t>(100 + i),
                                        randomBytes(rng, payload_bytes), rate, cw, capacity);
        f.flags = static_cast<uint8_t>(v2::Flags::VERSION_V2 |
                                       (i + 1 < n ? v2::Flags::MORE_FRAG : v2::Flags::FINAL));
        frames.push_back(f.serialize());
    }
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
    encoder.setOFDMConfig(ofdmGeometry(mod, rate));
    encoder.setDataMode(mod, rate);
    encoder.setFixedFrameCodewords(cw);
    encoder.setBurstGroupSize(n);
    encoder.setBurstDescriptorEnabled(true);
    encoder.setBurstDescriptorIdentity(v2::kBurstDescriptorIdentity, v2::kBurstDescriptorIdentity);
    encoder.setOfdmCompactFrames(session);
    BurstAnchorOptions anchor;
    anchor.force_full_group_start = true;
    const auto tx = encoder.encodeBurstLight(frames, anchor);
    sent = gui::streaming_frame_policy::preparePhysicalBurstFrames(
        frames, gui::streaming_frame_policy::shouldStampPhysicalBurstEnd(
                    frames.size(), protocol::WaveformMode::OFDM_CHIRP, true));

    StreamingDecoder decoder;
    decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP, ofdmGeometry(mod, rate), mod, rate);
    decoder.setKnownCFO(0.0f);
    decoder.setFixedFrameCodewords(cw);
    if (session) {
        decoder.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    }
    // Per-frame delivery (frame queue), so each member's DecodeResult - and its position - is seen.
    decoder.setBurstTransportRxEnabled(false);
    decoder.expectFullOFDMAnchorOnce();
    std::vector<float> audio(24000, 0.0f);
    audio.insert(audio.end(), tx.begin(), tx.end());
    audio.resize(audio.size() + 96000, 0.0f);
    std::vector<Member> got;
    for (size_t pos = 0; pos < audio.size(); pos += 4800) {
        decoder.feedAudio(audio.data() + pos, std::min<size_t>(4800, audio.size() - pos));
        decoder.processBuffer();
        while (decoder.hasFrame()) {
            auto r = decoder.getFrame();
            if (r.success && v2::isDataFrame(r.frame_type)) {
                got.push_back({r.frame_data, r.physical_index, r.physical_count});
            }
        }
    }
    return got;
}

void testEndToEnd() {
    const int n = 4;
    std::vector<Bytes> sent;
    const size_t compact_capacity = v2::ofdmSessionPayloadCapacity(CodeRate::R1_2, 5);
    const auto got = runBurst(/*session=*/true, n, compact_capacity, sent);
    CHECK(static_cast<int>(got.size()) == n, "every member of a compact burst decodes (" << got.size() << ")");
    for (size_t i = 0; i < got.size() && i < sent.size(); ++i) {
        CHECK(got[i].frame == sent[i], "member " << i << " arrives byte for byte at compact capacity");
        CHECK(got[i].index == static_cast<int>(i) && got[i].count == n,
              "member " << i << " says it is frame " << got[i].index << " of " << got[i].count);
    }
    // Outside a session the encoder keeps the v2 layout (and so the v2 capacity).
    const auto plain = runBurst(/*session=*/false, n, 40, sent);
    CHECK(static_cast<int>(plain.size()) == n, "a v2 burst still decodes");
    for (const auto& m : plain) CHECK(m.count == 0, "a v2-layout frame carries no position");
}
// A group whose descriptor never came (encoder without one: the receiver arms on the head's
// sign marker, UNPROVEN_MARKER) and whose LAST frame is destroyed (no CRC tail). The v2 layout gives
// the receiver no way to know N, so it abandons the group: no callback, no ACK. A compact member
// says "frame k of N": the group finalizes at N and is delivered.
struct GroupOutcome { int callbacks = 0; size_t frames = 0; uint32_t proofs = 0; };
GroupOutcome runDescriptorlessGroup(bool compact) {
    const Modulation mod = Modulation::QPSK;
    const CodeRate rate = CodeRate::R1_2;
    const int cw = 5;
    const int n = 4;
    std::mt19937 rng(11);
    std::vector<Bytes> frames;
    for (int i = 0; i < n; ++i) {
        auto f = v2::makeFixedDataFrame("ALPHA", "BRAVO", static_cast<uint16_t>(200 + i),
                                        randomBytes(rng, 60), rate, cw);
        f.flags = static_cast<uint8_t>(v2::Flags::VERSION_V2 | v2::Flags::MORE_FRAG);
        frames.push_back(f.serialize());
    }
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
    encoder.setOFDMConfig(ofdmGeometry(mod, rate));
    encoder.setDataMode(mod, rate);
    encoder.setFixedFrameCodewords(cw);
    encoder.setBurstGroupSize(n);
    encoder.setBurstDescriptorEnabled(false);
    encoder.setOfdmCompactFrames(compact);
    BurstAnchorOptions anchor;
    anchor.force_full_group_start = true;
    auto tx = encoder.encodeBurstLight(frames, anchor);
    // Destroy the last frame with noise of the burst's own level (it keeps its energy, so the
    // slicer still takes it as a member; it just cannot decode).
    double rms = 0.0;
    for (float v : tx) rms += static_cast<double>(v) * v;
    rms = std::sqrt(rms / static_cast<double>(tx.size()));
    std::normal_distribution<double> g(0.0, rms);
    const size_t frame_samples = 28000;  // the last ~0.58 s: inside the 4th member only
    for (size_t i = tx.size() - frame_samples; i < tx.size(); ++i) tx[i] = static_cast<float>(g(rng));

    StreamingDecoder decoder;
    decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP, ofdmGeometry(mod, rate), mod, rate);
    decoder.setKnownCFO(0.0f);
    decoder.setFixedFrameCodewords(cw);
    decoder.setBurstGroupSize(6);  // a stale latched N: the previous group's
    decoder.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    decoder.expectFullOFDMAnchorOnce();
    GroupOutcome out;
    decoder.setBurstGroupCallback([&out](uint16_t, const std::vector<Bytes>& group_frames, bool, float,
                                         uint16_t, uint8_t, bool) {
        ++out.callbacks;
        out.frames += group_frames.size();
    });
    std::vector<float> audio(24000, 0.0f);
    audio.insert(audio.end(), tx.begin(), tx.end());
    audio.resize(audio.size() + 3 * 48000, 0.0f);
    for (size_t pos = 0; pos < audio.size(); pos += 4800) {
        decoder.feedAudio(audio.data() + pos, std::min<size_t>(4800, audio.size() - pos));
        decoder.processBuffer();
        while (decoder.hasFrame()) decoder.getFrame();
    }
    out.proofs = decoder.burstPositionProofsForTesting();
    return out;
}

void testDescriptorlessGroupIsProvenByPosition() {
    const auto v2_layout = runDescriptorlessGroup(/*compact=*/false);
    const auto compact = runDescriptorlessGroup(/*compact=*/true);
    std::cout << "descriptorless group, tail destroyed: v2 " << v2_layout.callbacks << " callback(s) "
              << v2_layout.frames << " frame(s); compact " << compact.callbacks << " callback(s) "
              << compact.frames << " frame(s), " << compact.proofs << " position proof(s)\n";
    CHECK(v2_layout.frames == 0, "without positions the descriptorless, tail-less group is lost");
    CHECK(compact.proofs == 1, "a decoded member's position proves the group");
    CHECK(compact.callbacks == 1 && compact.frames == 3,
          "the proven group is delivered with its three decoded frames");
}

// One frame sent on its own at a QPSK R3/4 session, through AWGN at `inband_snr_db` (3 kHz).
struct LoneOutcome { CodeRate coded = CodeRate::AUTO; bool decoded = false; bool exact = false; };
LoneOutcome runLoneFrame(size_t payload_bytes, float inband_snr_db, uint32_t noise_seed) {
    const Modulation mod = Modulation::QPSK;
    const CodeRate rate = CodeRate::R3_4;
    const int cw = 8;
    std::mt19937 rng(5);
    const size_t capacity = v2::ofdmSessionPayloadCapacity(rate, cw);
    auto f = v2::makeFixedDataFrame("ALPHA", "BRAVO", 300, randomBytes(rng, payload_bytes), rate,
                                    cw, capacity);
    f.flags = static_cast<uint8_t>(v2::Flags::VERSION_V2 | v2::Flags::FINAL);
    const std::vector<Bytes> frames{f.serialize()};
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
    encoder.setOFDMConfig(ofdmGeometry(mod, rate));
    encoder.setDataMode(mod, rate);
    encoder.setFixedFrameCodewords(cw);
    encoder.setBurstDescriptorEnabled(true);
    encoder.setOfdmCompactFrames(true);
    BurstAnchorOptions anchor;
    anchor.force_full_group_start = true;
    auto tx = encoder.encodeBurstLight(frames, anchor);
    const auto sent = gui::streaming_frame_policy::preparePhysicalBurstFrames(
        frames, gui::streaming_frame_policy::shouldStampPhysicalBurstEnd(
                    frames.size(), protocol::WaveformMode::OFDM_CHIRP, true));
    LoneOutcome out;
    out.coded = encoder.lastFrameCodeRate();

    std::vector<float> audio(24000, 0.0f);
    audio.insert(audio.end(), tx.begin(), tx.end());
    audio.resize(audio.size() + 96000, 0.0f);
    if (std::isfinite(inband_snr_db)) {
        // White noise over 0-24 kHz; the in-band (3 kHz) share is 3/24 of its power.
        double p = 0.0;
        for (float v : tx) p += static_cast<double>(v) * v;
        p /= static_cast<double>(tx.size());
        const double sigma = std::sqrt(p / std::pow(10.0, inband_snr_db / 10.0) * (24.0 / 3.0));
        std::mt19937 nrng(noise_seed);
        std::normal_distribution<double> g(0.0, sigma);
        for (auto& v : audio) v += static_cast<float>(g(nrng));
    }
    StreamingDecoder decoder;
    decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP, ofdmGeometry(mod, rate), mod, rate);
    decoder.setKnownCFO(0.0f);
    decoder.setFixedFrameCodewords(cw);
    decoder.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    decoder.setBurstTransportRxEnabled(false);
    decoder.expectFullOFDMAnchorOnce();
    for (size_t pos = 0; pos < audio.size(); pos += 4800) {
        decoder.feedAudio(audio.data() + pos, std::min<size_t>(4800, audio.size() - pos));
        decoder.processBuffer();
        while (decoder.hasFrame()) {
            auto r = decoder.getFrame();
            if (r.success && v2::isDataFrame(r.frame_type)) {
                out.decoded = true;
                out.exact = r.frame_data == sent[0];
            }
        }
    }
    return out;
}

// A session DATA frame that does not fit the compact layout is REFUSED (empty encode, no bare
// preamble): until 2026-12-04 it went out in the v2 layout, which carries 8 bytes fewer, so its
// tail was truncated on the air. Outside a session (no addresses) the v2 layout stays, but a frame
// larger than it is refused instead of truncated. A burst pad frame (addressed away) keeps the v2
// layout inside a session.
void testEncoderRefusesWhatDoesNotFit() {
    const Modulation mod = Modulation::QPSK;
    const CodeRate rate = CodeRate::R1_2;
    const int cw = 5;
    const size_t compact_capacity = v2::ofdmSessionPayloadCapacity(rate, cw);
    const size_t v2_capacity = v2::getFixedFramePayloadCapacity(rate, cw);
    auto data = [&](size_t payload_bytes, uint16_t seq) {
        auto f = v2::DataFrame::makeData("ALPHA", "BRAVO", seq, Bytes(payload_bytes, 0x3C), rate);
        f.total_cw = static_cast<uint8_t>(cw);
        f.flags = static_cast<uint8_t>(v2::Flags::VERSION_V2 | v2::Flags::FINAL);
        return f.serialize();
    };
    auto encoderFor = [&](bool session) {
        auto e = std::make_unique<StreamingEncoder>();
        e->setMode(protocol::WaveformMode::OFDM_CHIRP);
        e->setOFDMConfig(ofdmGeometry(mod, rate));
        e->setDataMode(mod, rate);
        e->setFixedFrameCodewords(cw);
        e->setBurstGroupSize(2);
        e->setBurstDescriptorEnabled(false);
        e->setOfdmCompactFrames(session);
        return e;
    };
    auto session = encoderFor(true);
    CHECK(!session->encodeFrame(data(compact_capacity, 1)).empty(),
          "a session DATA frame at the compact capacity encodes");
    CHECK(session->encodeFrame(data(compact_capacity + 1, 1)).empty(),
          "a session DATA frame one byte over the compact capacity is refused");
    CHECK(session->encodeBurstLight({data(compact_capacity, 1), data(compact_capacity + 1, 2)})
              .empty(),
          "a burst holding an oversized session DATA frame is refused");
    const Bytes pad = v2::makeFixedDataFrame("ALPHA", v2::kOFDMBurstPadCallsign,
                                             v2::kOFDMBurstPadSeq, Bytes(v2_capacity, 0x7F), rate,
                                             cw, v2_capacity)
                          .serialize();
    CHECK(!session->encodeFrame(pad).empty(), "a pad frame keeps the v2 layout in a session");
    auto sessionless = encoderFor(false);
    CHECK(!sessionless->encodeFrame(data(v2_capacity, 1)).empty(),
          "DATA outside a session at the v2 capacity encodes (v2 layout)");
    CHECK(sessionless->encodeFrame(data(v2_capacity + 1, 1)).empty(),
          "DATA outside a session over the v2 capacity is refused, not truncated");
}

void testLoneFrameRate() {
    const float clean = std::numeric_limits<float>::infinity();
    const size_t r12_capacity = v2::ofdmSessionPayloadCapacity(CodeRate::R1_2, 8);
    const size_t r23_capacity = v2::ofdmSessionPayloadCapacity(CodeRate::R2_3, 8);
    const auto lone = runLoneFrame(40, clean, 0);
    CHECK(lone.coded == CodeRate::R1_2, "a 40-byte lone frame at a QPSK R3/4 session is coded R1/2");
    CHECK(lone.decoded && lone.exact, "a receiver set to R3/4 decodes the R1/2 lone frame");
    const auto mid = runLoneFrame(r12_capacity + 20, clean, 0);
    CHECK(mid.coded == CodeRate::R2_3, "a payload too big for R1/2 rides R2/3 (same grid)");
    CHECK(mid.decoded && mid.exact, "a receiver set to R3/4 decodes the R2/3 lone frame");
    const auto big = runLoneFrame(r23_capacity + 10, clean, 0);
    CHECK(big.coded == CodeRate::R3_4, "a payload too big for R2/3 stays at R3/4");
    CHECK(big.decoded && big.exact, "the R3/4 lone frame decodes");
    int lone_ok = 0, big_ok = 0;
    // Measured: QPSK R1/2 decodes from 4 dB in-band (0/6 at 3), R3/4 only from 6 dB.
    const float snr_db = 4.5f;
    for (uint32_t seed = 1; seed <= 6; ++seed) {
        lone_ok += runLoneFrame(40, snr_db, seed).decoded ? 1 : 0;
        big_ok += runLoneFrame(r23_capacity + 10, snr_db, seed).decoded ? 1 : 0;
    }
    std::cout << "lone frame at " << snr_db << " dB in-band: R1/2 " << lone_ok << "/6, R3/4 "
              << big_ok << "/6\n";
    CHECK(lone_ok == 6, "the R1/2 lone frame survives the noise every time");
    CHECK(big_ok <= 1, "the R3/4 frame does not");
}
// rebuildFrame's contract is total: an information block too short for its header and announced
// payload is no frame (until 2026-12-12 it read past the end of a block shorter than the header,
// and serialized a payload_len the payload did not have when the payload was cut).
void testRebuildRefusesShortInfo() {
    of::Header h;
    h.seq = 0x0102;
    h.length = 5;
    const uint32_t src = v2::hashCallsign("W1AW"), dst = v2::hashCallsign("VE2ABC");
    Bytes info(of::kHeaderBytes + 5, 0x5A);
    const auto full = of::rebuildFrame(info, h, 1, src, dst);
    CHECK(full.has_value(), "a block that holds header + payload rebuilds");
    if (full) {
        const auto parsed = v2::DataFrame::deserialize(*full);
        CHECK(parsed && parsed->payload_len == 5 && parsed->payload.size() == 5 &&
                  parsed->seq == 0x0102,
              "the rebuilt frame's payload_len is its payload's");
    }
    info.resize(of::kHeaderBytes + 4);
    CHECK(!of::rebuildFrame(info, h, 1, src, dst), "a block one payload byte short is no frame");
    info.resize(3);
    CHECK(!of::rebuildFrame(info, h, 1, src, dst), "a block shorter than the header is no frame");
    h.length = 0;
    info.assign(of::kHeaderBytes, 0);
    CHECK(of::rebuildFrame(info, h, 1, src, dst).has_value(), "a header alone carries an empty frame");
}
}  // namespace

// INV-OFDM-HARQ-001 (BUG-OFDM-HARQ-NEVER-COMBINES): one DATA frame sent twice - as member 2 of an
// 8-frame turn, then resent alone at the end of the next turn (position 0 of 1, PHYSICAL_BURST_END)
// - is two different turbo codewords: the header carries the position and the flags, and the turbo
// codeword covers the header. Until 2026-12-12 the receiver keyed its chase buffer on the header a
// failed decode read, so no compact frame was ever chase-combined (0 "Turbo HARQ ... recovered" lines
// in ~3000 GUI logs). Each copy is now placed by the slot the receiver sliced it from and matched by
// content (DataFrameCombiner, as MC-DPSK's), so the two copies combine. A reception is identified by
// where it sits in the stream, never by when it is decoded: a second decode of the same reception
// replaces its copy.
std::vector<float> noisyLlrs(const Bytes& air, int n_bits, double esn0_db, std::mt19937& rng) {
    const double sigma = std::sqrt(1.0 / (2.0 * std::pow(10.0, esn0_db / 10.0)));
    std::normal_distribution<double> noise(0.0, sigma);
    std::vector<float> llr(static_cast<size_t>(n_bits));
    for (int a = 0; a < n_bits; ++a) {
        const double s = ((air[static_cast<size_t>(a / 8)] >> (7 - a % 8)) & 1) ? -1.0 : 1.0;
        llr[static_cast<size_t>(a)] = static_cast<float>(2.0 * (s + noise(rng)) / (sigma * sigma));
    }
    return llr;
}

std::vector<uint8_t> airBitsOf(const Bytes& air, int n_bits) {
    std::vector<uint8_t> bits(static_cast<size_t>(n_bits));
    for (int a = 0; a < n_bits; ++a) {
        bits[static_cast<size_t>(a)] = static_cast<uint8_t>((air[static_cast<size_t>(a / 8)] >> (7 - a % 8)) & 1);
    }
    return bits;
}

// The placement pattern: a frame sent at any position, carried by positionFlipPattern, is the same
// frame with the position not known - for any content (the code is affine and the header CRC linear
// in the field); with the end-of-turn flag it differs from that by turnEndFlipPattern alone.
void testPositionPattern() {
    constexpr CodeRate kRate = CodeRate::R2_3;
    constexpr int kCw = 8;
    constexpr int kBits = kCw * 648;
    const size_t cap = v2::ofdmSessionPayloadCapacity(kRate, kCw);
    DataFrameCombiner::Geometry g;
    g.layout = DataFrameCombiner::Layout::OFDM;
    g.codewords = kCw;
    g.rate = kRate;
    std::mt19937 rng(5);
    for (int trial = 0; trial < 3; ++trial) {
        Bytes payload(cap - static_cast<size_t>(7 * trial));
        for (auto& b : payload) b = static_cast<uint8_t>(rng() & 0xFF);
        auto frame = v2::makeFixedDataFrame("ALPHA", "BRAVO", static_cast<uint16_t>(77 + trial),
                                            payload, kRate, kCw, cap);
        const auto unplaced = airBitsOf(*of::encode(frame.serialize(), kRate, kCw, of::Position{}), kBits);
        auto ended = frame;
        ended.flags = static_cast<uint8_t>(ended.flags | v2::Flags::PHYSICAL_BURST_END);
        const auto unplaced_ended =
            airBitsOf(*of::encode(ended.serialize(), kRate, kCw, of::Position{}), kBits);
        const auto& turn_end = DataFrameCombiner::turnEndFlipPattern(g);
        CHECK(turn_end.size() == static_cast<size_t>(kBits), "a turn-end pattern bit per air bit");
        bool turn_end_ok = turn_end.size() == static_cast<size_t>(kBits);
        for (int a = 0; turn_end_ok && a < kBits; ++a) {
            turn_end_ok = (unplaced[static_cast<size_t>(a)] ^ turn_end[static_cast<size_t>(a)]) ==
                          unplaced_ended[static_cast<size_t>(a)];
        }
        CHECK(turn_end_ok, "the end-of-turn flag is one fixed pattern, at the position not known");
        for (const of::Position pos : {of::Position{0, 1}, of::Position{2, 8}, of::Position{15, 16}}) {
            for (const auto* f : {&frame, &ended}) {
                const auto sent = airBitsOf(*of::encode(f->serialize(), kRate, kCw, pos), kBits);
                const auto& place = DataFrameCombiner::positionFlipPattern(g, pos);
                bool ok = place.size() == static_cast<size_t>(kBits);
                const auto& want = f == &frame ? unplaced : unplaced_ended;
                for (int a = 0; ok && a < kBits; ++a) {
                    ok = (sent[static_cast<size_t>(a)] ^ place[static_cast<size_t>(a)]) ==
                         want[static_cast<size_t>(a)];
                }
                CHECK(ok, "frame " << trial << " at " << pos.index << "/" << pos.count
                                   << (f == &ended ? " (turn end)" : "")
                                   << " placed is the frame with the position not known");
            }
        }
    }
    CHECK(DataFrameCombiner::positionFlipPattern(g, of::Position{}).empty(),
          "no pattern for a position the receiver does not know");
}

void testChaseAcrossTransmissions() {
    constexpr CodeRate kRate = CodeRate::R1_2;
    constexpr Modulation kMod = Modulation::QPSK;
    constexpr int kCw = 5;
    constexpr int kBits = kCw * 648;
    const uint32_t alpha = v2::hashCallsign("ALPHA");
    const uint32_t bravo = v2::hashCallsign("BRAVO");
    const size_t cap = v2::ofdmSessionPayloadCapacity(kRate, kCw);
    std::mt19937 rng(11);
    Bytes payload(cap);
    for (auto& b : payload) b = static_cast<uint8_t>(rng() & 0xFF);
    auto first = v2::makeFixedDataFrame("ALPHA", "BRAVO", 321, payload, kRate, kCw, cap);
    first.flags = static_cast<uint8_t>(v2::Flags::VERSION_V2 | v2::Flags::MORE_FRAG);
    auto resend = first;
    resend.flags = static_cast<uint8_t>(first.flags | v2::Flags::PHYSICAL_BURST_END);
    const Bytes air_first = *of::encode(first.serialize(), kRate, kCw, of::Position{2, 8});
    const Bytes air_head = *of::encode(first.serialize(), kRate, kCw, of::Position{0, 8});
    const Bytes air_resend = *of::encode(resend.serialize(), kRate, kCw, of::Position{0, 1});
    int differ = 0;
    for (int a = 0; a < kBits; ++a) {
        differ += ((air_first[static_cast<size_t>(a / 8)] ^ air_resend[static_cast<size_t>(a / 8)]) >>
                   (7 - a % 8)) & 1;
    }
    CHECK(differ > kBits / 10, "the two transmissions are different codewords (" << differ << " of "
                                   << kBits << " air bits differ)");
    auto makeDecoder = [&]() {
        auto d = std::make_unique<StreamingDecoder>();
        d->setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP, ofdmGeometry(kMod, kRate), kMod, kRate);
        d->setFixedFrameCodewords(kCw);
        d->setMcDpskSessionAddresses(bravo, alpha);
        d->applyPendingConfigForTesting();
        return d;
    };
    auto deliveredAs = [&](const v2::CodewordStatus& st, uint16_t seq) {
        if (!st.allSuccess()) return false;
        const auto h = v2::parseHeader(st.data[0]);
        return h.valid && h.seq == seq &&
               (st.data[0][v2::layout::header::kFlags] & v2::Flags::PHYSICAL_BURST_END) != 0;
    };
    constexpr uint64_t kFirstPos = 96000, kResendPos = 480000;

    // Es/N0 -3 dB: one reception of this frame decodes 0 times in 200 (two combined: 200 in 200).
    constexpr double kEsN0 = -3.0;
    int delivered = 0, delivered_same = 0, wrong_seq_delivered = 0, head_delivered = 0;
    size_t worst_held_same = 0, worst_held_head = 0;
    constexpr int kTrials = 6;
    for (int t = 0; t < kTrials; ++t) {
        const auto llr_first = noisyLlrs(air_first, kBits, kEsN0, rng);
        const auto llr_resend = noisyLlrs(air_resend, kBits, kEsN0, rng);
        {   // member 2 of 8, then resent alone: combined, as the resend was sent
            auto d = makeDecoder();
            const auto a = d->decodeTurboFrameForTesting(llr_first, kRate, kCw, kFirstPos, 2, 8);
            CHECK(!a.allSuccess(), "one reception alone fails at Es/N0 -3 dB");
            const auto b = d->decodeTurboFrameForTesting(llr_resend, kRate, kCw, kResendPos, -1, 1);
            delivered += deliveredAs(b, 321) ? 1 : 0;
        }
        {   // one reception decoded three times: one copy, never combined with itself
            auto d = makeDecoder();
            bool any = false;
            for (int k = 0; k < 3; ++k) {
                any |= d->decodeTurboFrameForTesting(llr_first, kRate, kCw, kFirstPos, 2, 8).allSuccess();
                worst_held_same = std::max(worst_held_same, d->ofdmCombinerHeldForTesting());
            }
            delivered_same += any ? 1 : 0;
        }
        {   // another frame's resend does not combine with it
            auto other = resend;
            other.seq = 322;
            const auto llr_other = noisyLlrs(*of::encode(other.serialize(), kRate, kCw, of::Position{0, 1}),
                                             kBits, kEsN0, rng);
            auto d = makeDecoder();
            (void)d->decodeTurboFrameForTesting(llr_first, kRate, kCw, kFirstPos, 2, 8);
            wrong_seq_delivered +=
                d->decodeTurboFrameForTesting(llr_other, kRate, kCw, kResendPos, -1, 1).allSuccess() ? 1 : 0;
        }
        {   // a group head is decoded alone (placed 0 of 1), then as member 0 of 8: one reception,
            // the member decode's placement kept; the resend combines with it
            const auto llr_head = noisyLlrs(air_head, kBits, kEsN0, rng);
            auto d = makeDecoder();
            (void)d->decodeTurboFrameForTesting(llr_head, kRate, kCw, kFirstPos, -1, 1);
            (void)d->decodeTurboFrameForTesting(llr_head, kRate, kCw, kFirstPos, 0, 8);
            worst_held_head = std::max(worst_held_head, d->ofdmCombinerHeldForTesting());
            head_delivered +=
                deliveredAs(d->decodeTurboFrameForTesting(llr_resend, kRate, kCw, kResendPos, -1, 1), 321)
                    ? 1 : 0;
        }
    }
    std::cout << "  chase across transmissions (Es/N0 -3 dB, member 2/8 then resent 0/1): "
              << delivered << "/" << kTrials << " delivered; head decoded alone then as 0/8: "
              << head_delivered << "/" << kTrials << " (held " << worst_held_head
              << "); one reception three times: " << delivered_same << "/" << kTrials << " (held "
              << worst_held_same << "); another seq: " << wrong_seq_delivered << "/" << kTrials << "\n";
    CHECK(delivered == kTrials, "a resend at another position combines with the first copy");
    CHECK(head_delivered == kTrials && worst_held_head == 1,
          "a head decoded alone and as its member is one copy, placed as the member");
    CHECK(delivered_same == 0 && worst_held_same == 1,
          "one reception decoded three times is one copy: never combined with itself");
    CHECK(wrong_seq_delivered == 0, "another frame does not combine");
}

int main() {
    ultra::setLogLevel(ultra::LogLevel::ERROR);
    testPositionPattern();
    testChaseAcrossTransmissions();
    testCodec();
    testEndToEnd();
    testDescriptorlessGroupIsProvenByPosition();
    testLoneFrameRate();
    testEncoderRefusesWhatDoesNotFit();
    testRebuildRefusesShortInfo();
    if (failures) {
        std::cout << "OfdmCompactFrame: " << failures << " failure(s)\n";
        return 1;
    }
    std::cout << "OfdmCompactFrame: all checks passed\n";
    return 0;
}
