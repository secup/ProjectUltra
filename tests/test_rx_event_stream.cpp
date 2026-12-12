// test_rx_event_stream.cpp - the receiver's output is one event stream (INV-RX-EVENT-001,
// ARCHITECTURE_PLAN Layer 5 slice 5a).
//
// Lone OFDM frames: each delivered frame reaches the sink as a Frame event BEFORE its per-kind view
// (setRawDataCallback) fires, with the same bytes and reading. A frame that is present (its preamble
// and LTS intact) but fails its CRC reaches the sink as FrameFailed with its own fading evidence,
// the class decision's unbiased input.
//
// A burst group: the Group event carries exactly what the engine's last-group accessors return during
// the group's view callback (the values the protocol binding read there until slice 5a): per-member
// channel SNRs, EVMs, carriers, temporal CVs, fading evidence, the level verdict, the broadband reading.
//
// With decode threads (the GUI's and the TNC's receiver, INV-RX-THREAD-001, slice 5b): every event and
// its view are delivered on ONE thread, the receiver's dispatcher - never the feeding thread, never a
// decode thread - in the order the decoders produced them.
//
// The binding feeds the session's channel class (INV-FADING-VERDICT-001): every present frame of the
// link - a decoded frame, a lost one (FrameFailed), each member of a proven group with its decoded bit -
// reaches ProtocolEngine::noteFrameFadingEvidence (read off its trace) at the event's capture time on the
// station clock; a stranger's frame (failed at this session's CRC, owner unproven) reaches nothing.

#include "gui/modem/modem_engine.hpp"
#include "gui/modem/modem_protocol_binding.hpp"
#include "protocol/engine_trace.hpp"
#include "protocol/engine_trace_codec.hpp"
#include "protocol/protocol_engine.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/frame_v2.hpp"
#include "ultra/in_band.hpp"
#include "ultra/logging.hpp"
#include "ultra/tx_burst_normalization.hpp"

#include <algorithm>
#include <chrono>
#include <memory>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <set>
#include <thread>
#include <random>
#include <string>
#include <variant>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;
using protocol::WaveformMode;

namespace {

constexpr const char* kLocal = "VE2ABC";
constexpr const char* kPeer = "W1AW";
constexpr float kRadioPeak = 0.8f;
constexpr float kNoiseRms = 0.3048f * 0.178f;  // in-band noise 15 dB under the modem reference
int failures = 0;

void check(bool ok, const std::string& what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what.c_str());
    if (!ok) ++failures;
}

Bytes payloadBytes(size_t n, uint32_t seed) {
    Bytes b(n);
    uint32_t x = seed * 2654435761u + 12345u;
    for (auto& v : b) {
        x = x * 1664525u + 1013904223u;
        v = static_cast<uint8_t>(x >> 24);
    }
    return b;
}

// The burst at the radio's peak, a noise lead-in and tail, white noise throughout. corrupt_from > 0:
// noise ~20 dB over the radio's peak from that fraction of the burst on (the payload; the preamble and
// LTS before it are left intact).
std::vector<float> onAir(std::vector<float> burst, std::mt19937& rng, double corrupt_from = 0.0) {
    radio::normalizeTxBurstForHardware(burst, kRadioPeak);
    if (corrupt_from > 0.0) {
        std::normal_distribution<float> hit(0.0f, 8.0f);
        for (size_t n = static_cast<size_t>(corrupt_from * static_cast<double>(burst.size())); n < burst.size(); ++n) {
            burst[n] += hit(rng);
        }
    }
    const double frac = in_band::noiseBandwidthHz() / 24000.0;
    std::normal_distribution<float> g(0.0f, static_cast<float>(kNoiseRms / std::sqrt(frac)));
    std::vector<float> air(24000, 0.0f);
    air.insert(air.end(), burst.begin(), burst.end());
    air.insert(air.end(), 72000, 0.0f);
    for (float& v : air) v += g(rng);
    return air;
}

void feed(ModemEngine& rx, const std::vector<float>& air) {
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < air.size(); i += kChunk) {
        rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        rx.processRxBuffer();
    }
}

void loneFramesAndAFailedOne() {
    std::mt19937 rng(17);
    constexpr Modulation kMod = Modulation::QPSK;
    constexpr CodeRate kRate = CodeRate::R1_2;
    ModemEngine tx;
    tx.setLogPrefix("TX");
    tx.setLocalCallsign(kLocal);
    tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, kMod, kRate);
    tx.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
    const int cw = tx.getFixedFrameCodewords();
    const size_t cap = v2::getFixedFramePayloadCapacity(kRate, cw);
    ModemEngine rx;
    rx.setLogPrefix("RX");
    rx.setSynchronousMode(true);
    rx.setLocalCallsign(kPeer);
    rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, kMod, kRate);
    rx.setMcDpskSessionAddresses(v2::hashCallsign(kPeer), v2::hashCallsign(kLocal));
    rx.crossConnectedWaveform(WaveformMode::OFDM_CHIRP, kMod, kRate, cw, 0, 0);

    // The order both outputs fire in: 'S' the sink's Frame, 'V' the view.
    std::string order;
    std::vector<rx_event::Frame> sink_frames;
    std::vector<rx_event::FrameFailed> sink_failed;
    std::vector<Bytes> view_frames;
    rx.setRxEventSink([&](const rx_event::RxEvent& e) {
        if (const auto* f = std::get_if<rx_event::Frame>(&e)) {
            order += 'S';
            sink_frames.push_back(*f);
        } else if (const auto* f = std::get_if<rx_event::FrameFailed>(&e)) {
            sink_failed.push_back(*f);
        }
    });
    rx.setRawDataCallback([&](const Bytes& data, bool, const SnrReading&) {
        order += 'V';
        view_frames.push_back(data);
    });

    constexpr int kClean = 3;
    std::vector<Bytes> sent;
    for (int k = 0; k <= kClean; ++k) {
        const Bytes frame = v2::makeFixedDataFrame(kLocal, kPeer, static_cast<uint16_t>(1 + k),
                                                   payloadBytes(cap, 40u + static_cast<uint32_t>(k)), kRate, cw)
                                .serialize();
        if (k < kClean) sent.push_back(frame);
        feed(rx, onAir(tx.transmit(frame), rng, k == kClean ? 0.8 : 0.0));
    }
    std::printf("  order %s, %zu Frame, %zu FrameFailed\n", order.c_str(), sink_frames.size(), sink_failed.size());
    for (const auto& f : sink_failed) {
        const rx_event::FrameEvidence& ev = f.evidence;
        std::printf("  failed: cw %d ok / %d failed, evidence=%d measured=%d freq=%.3f channel=%.1f dB\n",
                    ev.codewords_ok, ev.codewords_failed, ev.frame_evidence ? 1 : 0, ev.fading.measured ? 1 : 0,
                    ev.fading.frequency, ev.channel.db);
    }
    std::string expected;
    for (int i = 0; i < kClean; ++i) expected += "SV";
    check(order == expected, "each delivered frame reaches the sink, then its view (" + order + ")");
    bool same = sink_frames.size() == view_frames.size() && sink_frames.size() == sent.size();
    for (size_t i = 0; same && i < sink_frames.size(); ++i) {
        same = sink_frames[i].data == view_frames[i] && sink_frames[i].data == sent[i] &&
               sink_frames[i].reading.frame_fading.measured && sink_frames[i].evidence.fading.measured &&
               sink_frames[i].evidence.decoded &&
               sink_frames[i].evidence.decoder == rx_event::FrameEvidence::Decoder::Primary;
    }
    check(same, "the sink's frames are the delivered bytes, with their own reading and evidence");
    check(sink_failed.size() == 1 && !sink_failed[0].evidence.mcdpsk && !sink_failed[0].evidence.decoded &&
              (sink_failed[0].evidence.codewords_ok > 0 || sink_failed[0].evidence.frame_evidence) &&
              sink_failed[0].evidence.fading.measured && std::isfinite(sink_failed[0].evidence.fading.frequency),
          "a present OFDM frame that failed its CRC reaches the sink as FrameFailed with its own evidence");
}

void groupCarriesWhatTheAccessorsRead() {
    std::mt19937 rng(19);
    constexpr Modulation kMod = Modulation::QPSK;
    constexpr CodeRate kRate = CodeRate::R1_2;
    ModemEngine tx;
    tx.setLogPrefix("TX");
    tx.setLocalCallsign(kLocal);
    tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, kMod, kRate);
    tx.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
    const int cw = protocol::connection_policy::recommendCWCount(kMod, kRate, WaveformMode::OFDM_CHIRP);
    tx.crossConnectedWaveform(WaveformMode::OFDM_CHIRP, kMod, kRate, cw, 0, 0);
    const int ofdm_cw = tx.getFixedFrameCodewords();
    constexpr int kMembers = 4;
    std::vector<Bytes> group;
    for (int i = 0; i < kMembers; ++i) {
        group.push_back(v2::makeFixedDataFrame(kLocal, kPeer, static_cast<uint16_t>(60 + i),
                                               payloadBytes(40, 70u + static_cast<uint32_t>(i)), kRate, ofdm_cw)
                            .serialize());
    }
    const auto burst = tx.transmitBurst(group);
    ModemEngine rx;
    rx.setLogPrefix("RX");
    rx.setSynchronousMode(true);
    rx.setLocalCallsign(kPeer);
    rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, kMod, kRate);
    rx.setMcDpskSessionAddresses(v2::hashCallsign(kPeer), v2::hashCallsign(kLocal));
    rx.crossConnectedWaveform(WaveformMode::OFDM_CHIRP, kMod, kRate, cw, 0, 0);

    std::vector<rx_event::Group> events;
    int views = 0;
    bool matches = true;
    std::string mismatch;
    rx.setRxEventSink([&](const rx_event::RxEvent& e) {
        if (const auto* g = std::get_if<rx_event::Group>(&e)) events.push_back(*g);
    });
    // The view fires after the sink, inside the group's scope: the accessors the binding read.
    rx.setBurstGroupCallback([&](uint16_t seq, const std::vector<Bytes>& frames, bool all_ok, float, uint16_t mask,
                                 uint8_t size, bool proven) {
        ++views;
        if (events.empty()) {
            matches = false;
            mismatch = "no event before the view";
            return;
        }
        const rx_event::Group& g = events.back();
        auto fail = [&](const char* what) {
            matches = false;
            if (mismatch.empty()) mismatch = what;
        };
        if (g.group_seq != seq || g.frames != frames || g.all_ok != all_ok || g.frame_mask != mask ||
            g.group_size != size || g.geometry_proven != proven) {
            fail("group fields");
        }
        const auto& m = g.members;
        const auto channel = rx.getLastGroupChannelSnrFrames();
        if (channel.size() != m.size()) fail("channel count");
        for (size_t i = 0; i < channel.size() && i < m.size(); ++i) {
            const bool both_nan = std::isnan(channel[i].db) && std::isnan(m[i].channel.db);
            if (!both_nan && channel[i].db != m[i].channel.db) fail("channel db");
            if (channel[i].status != m[i].channel.status) fail("channel status");
        }
        const auto evm = rx.getLastGroupEvmSnrFrames();
        if (evm.size() != m.size()) fail("evm count");
        for (size_t i = 0; i < evm.size() && i < m.size(); ++i) {
            if (!(std::isnan(evm[i]) && std::isnan(m[i].evm_snr_db)) && evm[i] != m[i].evm_snr_db) fail("evm");
        }
        if (rx.getLastGroupFrameCarriers().size() != m.size()) fail("carriers");
        const auto tcv = rx.getLastGroupTemporalCvFrames();
        if (tcv.size() != m.size()) fail("temporal cv count");
        const auto fading = rx.getLastGroupFadingEvidenceFrames();
        if (fading.size() != m.size()) fail("fading count");
        for (size_t i = 0; i < fading.size() && i < m.size(); ++i) {
            if (fading[i].measured != m[i].fading.measured) fail("fading measured");
            if (!(std::isnan(fading[i].frequency) && std::isnan(m[i].fading.frequency)) &&
                fading[i].frequency != m[i].fading.frequency) {
                fail("fading frequency");
            }
            if (m[i].decoded != (i < 16 && ((mask >> i) & 1u) != 0)) fail("member decoded bit");
            if (m[i].rx_ms != g.rx_ms) fail("member time");
            if (m[i].decoder != rx_event::FrameEvidence::Decoder::Primary) fail("member decoder");
        }
        if (rx.getRxLevelVerdict() != g.level_verdict || rx.getRxLevelVerdictSeq() != g.level_verdict_seq) {
            fail("level verdict");
        }
        if (rx.hasLastOFDMBroadbandSNR() != g.ofdm_measured) fail("broadband measured");
        if (g.ofdm_measured && rx.getLastOFDMBroadbandSNR() != g.snr_db) fail("broadband snr");
        const float fi = rx.getGroupFadingIndex();
        if (!(std::isnan(fi) && std::isnan(g.fading_index)) && fi != g.fading_index) fail("fading index");
    });
    feed(rx, onAir(burst, rng));
    std::printf("  %zu Group event(s), %d view call(s), %zu member(s)%s%s\n", events.size(), views,
                events.empty() ? size_t{0} : events.back().members.size(), mismatch.empty() ? "" : ", first mismatch: ",
                mismatch.c_str());
    check(events.size() == 1 && views == 1 && events[0].all_ok && events[0].members.size() == kMembers,
          "the burst reached the sink as one Group event with an evidence slot per member");
    check(matches, "the Group event carries exactly what the last-group accessors read in the group's scope");
}

// An MC-DPSK compact burst whose second frame is buried in noise: the first decodes, the second is
// counted lost by the rate controller and reaches the sink as FrameFailed at the session's rung, with
// the waveform's evidence of its demodulation.
void mcDpskLostFrame() {
    std::mt19937 rng(23);
    ModemEngine tx;
    tx.setLogPrefix("TX");
    tx.setLocalCallsign(kLocal);
    tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    tx.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
    tx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::DBPSK, CodeRate::R1_4, 3, 8, 1024);
    ModemEngine rx;
    rx.setLogPrefix("RX");
    rx.setSynchronousMode(true);
    rx.setLocalCallsign(kPeer);
    rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    rx.setMcDpskSessionAddresses(v2::hashCallsign(kPeer), v2::hashCallsign(kLocal));
    rx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::DBPSK, CodeRate::R1_4, 3, 8, 1024);

    int frames = 0, lost = 0;
    std::vector<rx_event::FrameFailed> failed;
    rx.setRxEventSink([&](const rx_event::RxEvent& e) {
        if (std::holds_alternative<rx_event::Frame>(e)) ++frames;
        if (std::holds_alternative<rx_event::McDpskFrameLost>(e)) ++lost;
        if (const auto* f = std::get_if<rx_event::FrameFailed>(&e)) failed.push_back(*f);
    });
    auto a = v2::DataFrame::makeData(kLocal, kPeer, 1, "lost frame a");
    a.flags |= v2::Flags::MORE_FRAG;
    const auto burst =
        tx.transmitBurst({a.serialize(), v2::DataFrame::makeData(kLocal, kPeer, 2, "lost frame b").serialize()}, 0);
    feed(rx, onAir(burst, rng, 0.6));
    std::printf("  MC-DPSK: %d Frame, %d McDpskFrameLost, %zu FrameFailed\n", frames, lost, failed.size());
    for (const auto& f : failed) {
        std::printf("  failed: mcdpsk=%d mod=%s measured=%d temporal=%.3f z=%.2f\n", f.evidence.mcdpsk ? 1 : 0,
                    modulationToString(f.evidence.mcdpsk_mod), f.evidence.fading.measured ? 1 : 0,
                    f.evidence.fading.temporal, f.evidence.fading.temporal_z);
    }
    check(frames == 1 && lost >= 1 && static_cast<int>(failed.size()) == lost,
          "each MC-DPSK frame the rate controller counts lost reaches the sink as FrameFailed");
    bool rung_and_evidence = !failed.empty();
    for (const auto& f : failed) {
        const rx_event::FrameEvidence& ev = f.evidence;
        rung_and_evidence = rung_and_evidence && ev.mcdpsk && !ev.decoded &&
                            (ev.mcdpsk_mod == Modulation::AUTO
                                 ? !ev.fading.measured
                                 : (ev.mcdpsk_mod == Modulation::DBPSK && ev.fading.measured &&
                                    std::isfinite(ev.fading.temporal_z)));
    }
    check(rung_and_evidence,
          "a lost MC-DPSK frame carries its rung and its demodulation's evidence (none when its rung is unknown)");
}

// The binding's fading feed, read off the protocol engine's trace (every noteFrameFadingEvidence call is
// one FrameFading record, before the pool's own filter).
struct FadingFeed {
    std::vector<protocol::trace::FrameFadingObs> obs;
    std::shared_ptr<protocol::trace::EngineTap> tap() {
        return std::make_shared<protocol::trace::EngineTap>(
            [this](uint64_t, protocol::trace::Kind kind, const Bytes& body) {
                if (kind != protocol::trace::Kind::FrameFading) return;
                protocol::trace::BodyReader r(body);
                obs.push_back(protocol::trace::FrameFadingObs::decode(r));
            });
    }
};

void bindingFeedsTheChannelClass() {
    std::mt19937 rng(29);
    {
        // MC-DPSK: a burst whose first frame decodes and whose second is lost (as mcDpskLostFrame).
        ModemEngine tx;
        tx.setLogPrefix("TX");
        tx.setLocalCallsign(kLocal);
        tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
        tx.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
        tx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::DBPSK, CodeRate::R1_4, 3, 8, 1024);
        protocol::ProtocolEngine protocol;
        protocol.setLocalCallsign(kPeer);
        FadingFeed feed_obs;
        protocol.attachTrace(feed_obs.tap());
        ModemEngine rx;
        rx.setLogPrefix("RX");
        rx.setSynchronousMode(true);
        rx.setLocalCallsign(kPeer);
        rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
        rx.setMcDpskSessionAddresses(v2::hashCallsign(kPeer), v2::hashCallsign(kLocal));
        rx.crossConnectedWaveform(WaveformMode::MC_DPSK, Modulation::DBPSK, CodeRate::R1_4, 3, 8, 1024);
        wireModemToProtocol(rx, protocol);
        int views = 0;
        rx.setRawDataCallback([&](const Bytes&, bool, const SnrReading&) { ++views; });
        auto a = v2::DataFrame::makeData(kLocal, kPeer, 1, "feed frame a");
        a.flags |= v2::Flags::MORE_FRAG;
        const auto burst = tx.transmitBurst(
            {a.serialize(), v2::DataFrame::makeData(kLocal, kPeer, 2, "feed frame b").serialize()}, 0);
        const std::vector<float> air = onAir(burst, rng, 0.6);
        feed(rx, air);
        const int64_t fed_ms = rx.clock().ms();
        int decoded = 0, failed = 0;
        bool sound = true;
        uint64_t decoded_ms = 0;
        for (const auto& o : feed_obs.obs) {
            std::printf("  MC-DPSK feed: decoded=%d above_knee=%d t=%llu ms measured=%d z=%.2f\n", o.decoded ? 1 : 0,
                        o.above_knee ? 1 : 0, static_cast<unsigned long long>(o.modem_ms),
                        o.evidence.measured ? 1 : 0, o.evidence.temporal_z);
            sound = sound && o.above_knee && o.modem_ms > 0 && o.modem_ms <= static_cast<uint64_t>(fed_ms);
            if (o.decoded) {
                ++decoded;
                decoded_ms = o.modem_ms;
                sound = sound && o.evidence.measured && std::isfinite(o.evidence.temporal_z);
            } else {
                ++failed;
                sound = sound && o.modem_ms >= decoded_ms;
            }
        }
        check(views == 1 && decoded == 1 && failed >= 1 && sound,
              "the binding feeds a decoded MC-DPSK frame and the lost one, each at its capture time");
    }
    {
        // An OFDM group (every member decoded), then a stranger's lone frame (not this link's).
        constexpr Modulation kMod = Modulation::QPSK;
        constexpr CodeRate kRate = CodeRate::R1_2;
        constexpr const char* kStranger = "K1XYZ";
        constexpr const char* kStrangerPeer = "N1ABC";
        ModemEngine tx;
        tx.setLogPrefix("TX");
        tx.setLocalCallsign(kLocal);
        tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, kMod, kRate);
        tx.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
        const int cw = protocol::connection_policy::recommendCWCount(kMod, kRate, WaveformMode::OFDM_CHIRP);
        tx.crossConnectedWaveform(WaveformMode::OFDM_CHIRP, kMod, kRate, cw, 0, 0);
        const int ofdm_cw = tx.getFixedFrameCodewords();
        constexpr int kMembers = 4;
        std::vector<Bytes> group;
        for (int i = 0; i < kMembers; ++i) {
            group.push_back(v2::makeFixedDataFrame(kLocal, kPeer, static_cast<uint16_t>(80 + i),
                                                   payloadBytes(40, 90u + static_cast<uint32_t>(i)), kRate, ofdm_cw)
                                .serialize());
        }
        protocol::ProtocolEngine protocol;
        protocol.setLocalCallsign(kPeer);
        FadingFeed feed_obs;
        protocol.attachTrace(feed_obs.tap());
        ModemEngine rx;
        rx.setLogPrefix("RX");
        rx.setSynchronousMode(true);
        rx.setLocalCallsign(kPeer);
        rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, kMod, kRate);
        rx.setMcDpskSessionAddresses(v2::hashCallsign(kPeer), v2::hashCallsign(kLocal));
        rx.crossConnectedWaveform(WaveformMode::OFDM_CHIRP, kMod, kRate, cw, 0, 0);
        wireModemToProtocol(rx, protocol);
        int group_views = 0;
        uint16_t mask = 0;
        rx.setBurstGroupCallback([&](uint16_t, const std::vector<Bytes>&, bool, float, uint16_t m, uint8_t, bool) {
            ++group_views;
            mask = m;
        });
        feed(rx, onAir(tx.transmitBurst(group), rng));
        const size_t clean_n = feed_obs.obs.size();
        int members_decoded = 0;
        bool sound = clean_n == static_cast<size_t>(kMembers);
        for (size_t i = 0; i < clean_n; ++i) {
            const auto& o = feed_obs.obs[i];
            std::printf("  group feed: member %zu decoded=%d t=%llu ms measured=%d\n", i, o.decoded ? 1 : 0,
                        static_cast<unsigned long long>(o.modem_ms), o.evidence.measured ? 1 : 0);
            members_decoded += o.decoded ? 1 : 0;
            sound = sound && o.above_knee && o.decoded == (((mask >> i) & 1u) != 0) &&
                    o.modem_ms == feed_obs.obs[0].modem_ms && o.modem_ms > 0;
        }
        check(group_views == 1 && sound && members_decoded == kMembers,
              "the binding feeds every member of a proven group, decoded by its mask bit, at the group's time");

        // A proven group with a member that fails (another pair's frame in its slot: the session CRC
        // fails, its LTS is as present as its neighbours'). The failed member feeds its own measured
        // evidence, decoded false: a pool fed only the survivors would read a fading channel calmer than
        // it is (survivor bias).
        constexpr int kFailedSlot = 2;
        std::vector<Bytes> holed;
        for (int i = 0; i < kMembers; ++i) {
            holed.push_back((i == kFailedSlot
                                 ? v2::makeFixedDataFrame(kStranger, kStrangerPeer, static_cast<uint16_t>(84 + i),
                                                          payloadBytes(40, 190u + static_cast<uint32_t>(i)), kRate,
                                                          ofdm_cw)
                                 : v2::makeFixedDataFrame(kLocal, kPeer, static_cast<uint16_t>(84 + i),
                                                          payloadBytes(40, 190u + static_cast<uint32_t>(i)), kRate,
                                                          ofdm_cw))
                                .serialize());
        }
        const size_t before_holed = feed_obs.obs.size();
        feed(rx, onAir(tx.transmitBurst(holed), rng));
        const size_t holed_n = feed_obs.obs.size() - before_holed;
        bool holed_sound = holed_n == static_cast<size_t>(kMembers) && group_views == 2;
        for (size_t i = 0; i < holed_n && holed_sound; ++i) {
            const auto& o = feed_obs.obs[before_holed + i];
            std::printf("  holed group feed: member %zu decoded=%d measured=%d z=%.2f (mask bit %u)\n", i,
                        o.decoded ? 1 : 0, o.evidence.measured ? 1 : 0, o.evidence.temporal_z,
                        static_cast<unsigned>((mask >> i) & 1u));
            const bool failed = static_cast<int>(i) == kFailedSlot;
            holed_sound = o.decoded == !failed && o.decoded == (((mask >> i) & 1u) != 0) &&
                          o.evidence.measured && std::isfinite(o.evidence.temporal_z);
        }
        check(holed_sound,
              "a proven group's failed member feeds its own measured evidence (finite z), decoded false");
        const size_t after_group = feed_obs.obs.size();

        int stranger_views = 0;
        rx.setRawDataCallback([&](const Bytes&, bool, const SnrReading&) { ++stranger_views; });
        const Bytes stranger = v2::makeFixedDataFrame(kStranger, kStrangerPeer, 7, payloadBytes(40, 7u), kRate,
                                                      ofdm_cw)
                                   .serialize();
        feed(rx, onAir(tx.transmit(stranger), rng));
        std::printf("  stranger: %d view(s), %zu feed record(s) after the group's %zu\n", stranger_views,
                    feed_obs.obs.size(), after_group);
        for (size_t i = after_group; i < feed_obs.obs.size(); ++i) {
            std::printf("    extra feed: decoded=%d t=%llu measured=%d\n", feed_obs.obs[i].decoded ? 1 : 0,
                        static_cast<unsigned long long>(feed_obs.obs[i].modem_ms),
                        feed_obs.obs[i].evidence.measured ? 1 : 0);
        }
        // Another QSO's frame fails this session's CRC (seeded from the pair's callsigns): a present
        // failed frame whose owner nothing proves - it must not speak for this link's channel.
        check(stranger_views == 0 && feed_obs.obs.size() == after_group,
              "a stranger's frame (it fails this session's CRC) feeds nothing to the channel class");
    }
}

// Feeds one chunk, then waits while the session decoder is more than half a second behind: as fast as
// this build decodes (a sanitizer build decodes slower than real time; audio fed faster than it is
// searched overflows the ring, and that is the machine's speed, not the receiver's verdict).
void feedPaced(ModemEngine& rx, const float* samples, size_t n) {
    rx.feedAudio(samples, n);
    const float backlog_ms = rx.getDecoderStats().backlog_ms;
    const int wait_ms = backlog_ms > 500.0f ? static_cast<int>(std::min(200.0f, backlog_ms / 4.0f)) : 2;
    std::this_thread::sleep_for(std::chrono::milliseconds(wait_ms));
}

// The same lone frames through a receiver with decode threads: one delivery thread, in order.
void asyncDeliveryOnOneThread() {
    std::mt19937 rng(17);
    constexpr Modulation kMod = Modulation::QPSK;
    constexpr CodeRate kRate = CodeRate::R1_2;
    ModemEngine tx;
    tx.setLogPrefix("TX");
    tx.setLocalCallsign(kLocal);
    tx.joinConnectedSession(WaveformMode::OFDM_CHIRP, kMod, kRate);
    tx.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
    const int cw = tx.getFixedFrameCodewords();
    const size_t cap = v2::getFixedFramePayloadCapacity(kRate, cw);

    std::mutex mu;
    std::string order;
    int outcomes = 0;
    std::set<std::thread::id> threads;
    std::vector<Bytes> delivered;
    const std::thread::id feeder = std::this_thread::get_id();
    {
        ModemEngine rx;
        rx.setLogPrefix("RX");
        // Audio arrives faster than real time: the verdict is the delivery thread, not this
        // machine's decode speed (a decoder behind live sheds its backlog, LOAD-SHED).
        rx.setRealTimeAudioForTesting(false);
        rx.setSynchronousMode(false);
        rx.setLocalCallsign(kPeer);
        rx.joinConnectedSession(WaveformMode::OFDM_CHIRP, kMod, kRate);
        rx.setMcDpskSessionAddresses(v2::hashCallsign(kPeer), v2::hashCallsign(kLocal));
        rx.crossConnectedWaveform(WaveformMode::OFDM_CHIRP, kMod, kRate, cw, 0, 0);
        rx.setRxEventSink([&](const rx_event::RxEvent& e) {
            std::lock_guard<std::mutex> lock(mu);
            threads.insert(std::this_thread::get_id());
            if (std::holds_alternative<rx_event::Frame>(e)) {
                order += 'S';
                ++outcomes;
            } else if (std::holds_alternative<rx_event::FrameFailed>(e)) {
                order += 'F';
                ++outcomes;
            }
        });
        rx.setRawDataCallback([&](const Bytes& data, bool, const SnrReading&) {
            std::lock_guard<std::mutex> lock(mu);
            threads.insert(std::this_thread::get_id());
            order += 'V';
            delivered.push_back(data);
        });
        constexpr int kClean = 3;
        std::vector<Bytes> sent;
        for (int k = 0; k <= kClean; ++k) {
            const Bytes frame = v2::makeFixedDataFrame(kLocal, kPeer, static_cast<uint16_t>(1 + k),
                                                       payloadBytes(cap, 40u + static_cast<uint32_t>(k)), kRate, cw)
                                    .serialize();
            if (k < kClean) sent.push_back(frame);
            const auto air = onAir(tx.transmit(frame), rng, k == kClean ? 0.8 : 0.0);
            // A radio's audio never stops: the frame, then noise until its outcome is delivered
            // (each decode pass runs on new audio). Chunks of 20 ms, paced to the decoder.
            constexpr size_t kChunk = 960;
            for (size_t i = 0; i < air.size(); i += kChunk) {
                feedPaced(rx, air.data() + i, std::min(kChunk, air.size() - i));
            }
            const double frac = in_band::noiseBandwidthHz() / 24000.0;
            std::normal_distribution<float> g(0.0f, static_cast<float>(kNoiseRms / std::sqrt(frac)));
            std::vector<float> noise(kChunk);
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(120);
            for (;;) {
                {
                    std::lock_guard<std::mutex> lock(mu);
                    if (outcomes > k) break;
                }
                if (std::chrono::steady_clock::now() > deadline) break;
                for (float& v : noise) v = g(rng);
                feedPaced(rx, noise.data(), noise.size());
            }
        }
        std::lock_guard<std::mutex> lock(mu);
        check(delivered == sent, "with decode threads every frame is delivered, its bytes intact");
    }  // the engine stops its threads here: nothing is delivered after it is gone
    std::printf("  async order %s on %zu thread(s)\n", order.c_str(), threads.size());
    check(order == "SVSVSVF", "with decode threads the events arrive in decode order, each before its view (" +
                                  order + ")");
    check(threads.size() == 1 && threads.count(feeder) == 0,
          "with decode threads every event and view runs on one thread, the receiver's dispatcher");
}

}  // namespace

int main() {
    setLogLevel(LogLevel::WARN);
    loneFramesAndAFailedOne();
    asyncDeliveryOnOneThread();
    groupCarriesWhatTheAccessorsRead();
    mcDpskLostFrame();
    bindingFeedsTheChannelClass();
    std::printf("%s (%d failures)\n", failures == 0 ? "PASS" : "FAIL", failures);
    return failures == 0 ? 0 : 1;
}
