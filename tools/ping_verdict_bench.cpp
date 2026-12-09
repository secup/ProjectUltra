// ping_verdict_bench: what an idle station's receiver makes of a PING or a handshake frame heard through
// noise (BUG-PING-CLASSIFIER-CRASH, INV-PING-SPECTRAL-001). Both ends run ModemEngine as the GUI does:
// the sender's frame is ModemEngine::transmitPing() / transmit(CONNECT), scaled to the hardware TX
// model's peak (--tx-model hardware), passed through OTASim's channel models (createChannelModel: a
// recorded noise bed or AWGN at the gate's --snr-db, the dial offset, the receiving radio's IF filter
// and audio gain) and fed 20 ms at a time to a fresh idle ModemEngine. Each trial draws its own bed
// offset, so atmospheric crashes land anywhere in the frame.
//
// Counted per cell: PING verdicts (and how many were reached before the frame's last audible sample:
// a PONG keyed over a CONNECT) and decoded frames.
//
// Usage: ping_verdict_bench [--bed WAV|awgn|good|moderate|poor] [--snrs -12,-6,0,3] [--trials N] [--narrow]
//                           [--cfo HZ] [--rx-gain-db G] [--frames ping,connect,connect-fsk,
//                           connect-fast,ofdm,toneack] [--after-pong] [--vox-attack-ms MS]
//                           [--seed S] [--snr-index I] [--rx-wide] [--rx-filter LOW-HIGH]
// ofdm: a third party's chirp-anchored OFDM data burst (OFDM_CHIRP, or OFDM_NARROW with --narrow).
// --rx-wide (with --narrow): the receiver is a default-bandwidth station - no 500 Hz IF filter - called
// by a 500 Hz station (its dual-listen hears the narrowband chirp). --rx-filter LOW-HIGH: the receiving
// radio's IF filter passband in Hz (any mode; replaces the --narrow default 1250-1750).
// --after-pong: the receiver has PONGed a PING (a CONNECT may be on the air) and answers bare chirps
// again (StationCore re-arms them 20 s after its PONG). --vox-attack-ms: a VOX-keyed sender, the
// first MS of its audio lost.
#include "gui/modem/modem_engine.hpp"
#include "ota_channel_core/models.hpp"
#include "ota_channel_core/rng.hpp"
#include "protocol/frame_v2.hpp"
#include "ultra/logging.hpp"
#include "ultra/tx_burst_normalization.hpp"
#include "waveform/tone_burst_ack/tone_burst_constants.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <span>
#include <sstream>
#include <string>
#include <vector>

using namespace ultra;
using ultra::gui::ModemEngine;
namespace v2 = ultra::protocol::v2;
namespace occ = ultra::ota_channel_core;

namespace {

constexpr size_t kFs = 48000;

std::vector<float> clean(std::vector<float> s) {
    (void)sim::normalizeTxBurstForHardware(s, sim::kHardwareTxDefaultPeakTarget);
    return s;
}

// The frame a station sends, built by its own ModemEngine in the state that sends it.
std::vector<float> txFrame(const std::string& kind, bool narrow) {
    ModemEngine tx;
    tx.setLogPrefix("TX");
    if (narrow) tx.setNarrowbandControl(true);
    const Bytes connect = v2::ConnectFrame::makeConnect("ALPHA", "BRAVO", 0xFF, 0x00).serialize();
    if (kind == "ping") return clean(tx.transmitPing());
    if (kind == "connect") return clean(tx.transmit(connect));
    if (kind == "connect-fsk") {
        (void)tx.transmit(connect);  // an attempt's first CONNECT is DBPSK, every retry 16-FSK
        return clean(tx.transmit(connect));
    }
    if (kind == "connect-fast") {
        // The initiator heard a PONG with margin (>= 6 dB): its first CONNECT is the fast frame.
        ModemEngine peer;
        peer.setLogPrefix("PEER");
        if (narrow) peer.setNarrowbandControl(true);
        auto pong = clean(peer.transmitPong());
        tx.setSynchronousMode(true);
        std::vector<float> audio(kFs / 2, 0.0f);
        audio.insert(audio.end(), pong.begin(), pong.end());
        audio.resize(audio.size() + 3 * kFs, 0.0f);
        occ::ChannelConfig cfg;
        cfg.type = occ::ChannelType::AWGN;
        cfg.snr_db = 25.0f;
        auto ch = occ::createChannelModel(cfg, occ::RngRoot(7), "pong");
        std::vector<float> y;
        ch->process(std::span<const float>(audio), 0, y);
        for (size_t i = 0; i < y.size(); i += 960) {
            tx.feedAudio(y.data() + i, std::min<size_t>(960, y.size() - i));
            tx.processRxBuffer();
        }
        return clean(tx.transmit(connect));
    }
    if (kind == "toneack") {
        ultra::waveform::tone_burst_ack::ToneBurstAckPayload ack;
        ack.group_seq = 5;
        ack.frame_mask = 0x00FF;
        return clean(tx.transmitToneBurstAck(ack, ultra::waveform::tone_burst_ack::kBaselineSymbolMs));
    }
    if (kind == "ofdm") {
        // A third party's chirp-anchored OFDM burst: wideband OFDM_CHIRP, or at 500 Hz OFDM_NARROW.
        tx.joinConnectedSession(narrow ? protocol::WaveformMode::OFDM_NARROW
                                       : protocol::WaveformMode::OFDM_CHIRP,
                                Modulation::QPSK, CodeRate::R1_2);
        const int cw = tx.getFixedFrameCodewords();
        const std::string text(40, 'x');
        auto frame = v2::makeFixedDataFrame("ALPHA", "BRAVO", 1, Bytes(text.begin(), text.end()),
                                            CodeRate::R1_2, cw);
        return clean(tx.transmit(frame.serialize()));
    }
    std::fprintf(stderr, "unknown frame kind %s\n", kind.c_str());
    std::exit(2);
}

struct Outcome {
    int pings = 0;        // PING verdicts on the frame under test
    int early_pings = 0;  // ... reached before that frame had ended
    int frames = 0;       // frames decoded from it
    bool setup_ok = true; // after a PONG: the setup PING was answered before the frame began
};

struct Setup {
    std::shared_ptr<const std::vector<float>> bed;  // null = the channel type below
    occ::ChannelType channel = occ::ChannelType::AWGN;
    bool narrow = false;
    bool rx_if_500 = true;  // with narrow: the receiving radio's 500 Hz IF filter (--rx-wide: none)
    float rx_filter_low_hz = 0.0f;  // --rx-filter LOW-HIGH: the receiving radio's IF filter (any mode)
    float rx_filter_high_hz = 0.0f;
    float cfo_hz = 7.3f;
    float rx_gain_db = 0.0f;
    bool after_pong = false;
    // A VOX-keyed sender: the first vox_attack_ms of its audio after silence never reach the air.
    float vox_attack_ms = 0.0f;
};

std::vector<float> voxKeyed(std::vector<float> s, float attack_ms) {
    if (attack_ms <= 0.0f) return s;
    size_t first = 0;
    while (first < s.size() && s[first] == 0.0f) ++first;
    const size_t cut = std::min(s.size(), first + static_cast<size_t>(attack_ms * kFs / 1000.0f));
    std::fill(s.begin() + static_cast<std::ptrdiff_t>(first), s.begin() + static_cast<std::ptrdiff_t>(cut),
              0.0f);
    return s;
}

Outcome runTrial(const Setup& s, const std::vector<float>& frame, const std::vector<float>& loud_ping,
                 float snr_db, uint64_t seed) {
    // [1.5 s noise][loud PING + its verdict time, after a PONG][frame][tail]: the receiver hears the
    // bed before the frame, as an idle station does. The setup PING and the tail each outlast a
    // fixed CONNECT's span after a PING (3.5 s wideband, 6.9 s at 500 Hz), where a post-decode
    // verdict comes: the setup PING's verdict must land before the frame starts (a trial where it
    // did not is not "after a PONG" and is counted apart), the frame's before the audio ends.
    const size_t verdict_span = s.narrow ? 9 * kFs : 6 * kFs;
    std::vector<float> audio(3 * kFs / 2, 0.0f);
    if (s.after_pong) {
        for (float v : loud_ping) audio.push_back(v * 10.0f);
        audio.resize(audio.size() + verdict_span, 0.0f);
    }
    const size_t frame_start = audio.size();
    audio.insert(audio.end(), frame.begin(), frame.end());
    // The frame is on the air until its last audible sample (the TX tail after it is silence).
    size_t last = 0;
    for (size_t i = 0; i < frame.size(); ++i) {
        if (frame[i] != 0.0f) last = i;
    }
    const size_t frame_end = frame_start + last + 1;
    audio.resize(audio.size() + verdict_span + kFs, 0.0f);

    occ::ChannelConfig cfg;
    cfg.type = s.bed ? occ::ChannelType::REAL_HF_LOOP : s.channel;
    cfg.real_hf_loop_noise = s.bed;
    cfg.snr_db = snr_db;
    cfg.cfo_hz = s.cfo_hz;
    cfg.rx_gain_db = s.rx_gain_db;
    if (s.rx_filter_high_hz > s.rx_filter_low_hz) {
        cfg.rx_filter_low_hz = s.rx_filter_low_hz;
        cfg.rx_filter_high_hz = s.rx_filter_high_hz;
    } else if (s.narrow && s.rx_if_500) {
        cfg.rx_filter_low_hz = 1250.0f;
        cfg.rx_filter_high_hz = 1750.0f;
    }
    auto ch = occ::createChannelModel(cfg, occ::RngRoot(seed), "rx");
    std::vector<float> y;
    ch->process(std::span<const float>(audio), 0, y);

    ModemEngine rx;
    rx.setSynchronousMode(true);
    Outcome out;
    out.setup_ok = !s.after_pong;
    size_t fed = 0;
    rx.setPingObserver([&](float, float) {
        if (fed <= frame_start) {  // the loud PING that put the receiver after a PONG
            out.setup_ok = true;
            return;
        }
        ++out.pings;
        if (fed < frame_end) ++out.early_pings;
        if (std::getenv("PVB_VERBOSE")) {
            std::fprintf(stderr, "seed %llu: PING verdict %+.0f ms from the frame's last sample\n",
                         static_cast<unsigned long long>(seed),
                         (static_cast<double>(fed) - static_cast<double>(frame_end)) * 1000.0 / kFs);
        }
    });
    rx.setRawDataCallback([&](const Bytes&) {
        if (fed > frame_start) ++out.frames;
    });
    for (size_t i = 0; i < y.size(); i += 960) {
        const size_t n = std::min<size_t>(960, y.size() - i);
        rx.feedAudio(y.data() + i, n);
        fed += n;
        rx.processRxBuffer();
    }
    return out;
}

std::vector<std::string> split(const std::string& s) {
    std::vector<std::string> v;
    std::stringstream ss(s);
    std::string t;
    while (std::getline(ss, t, ',')) v.push_back(t);
    return v;
}

}  // namespace

int main(int argc, char** argv) {
    Setup s;
    std::string bed_path = "awgn";
    std::vector<float> snrs = {-12, -9, -6, -3, 0, 3, 6, 10};
    std::vector<std::string> kinds = {"ping", "connect", "connect-fsk"};
    int trials = 20;
    uint64_t seed0 = 1;
    uint64_t snr_index0 = 0;  // the first SNR's index in the seed (reproduce one column of a wider run)
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string { return i + 1 < argc ? argv[++i] : ""; };
        if (a == "--bed") bed_path = next();
        else if (a == "--snrs") { snrs.clear(); for (auto& t : split(next())) snrs.push_back(std::stof(t)); }
        else if (a == "--trials") trials = std::atoi(next().c_str());
        else if (a == "--narrow") s.narrow = true;
        else if (a == "--rx-wide") s.rx_if_500 = false;
        else if (a == "--rx-filter") {
            const std::string spec = next();
            const size_t dash = spec.find('-');
            if (dash == std::string::npos) { std::fprintf(stderr, "--rx-filter expects LOW-HIGH\n"); return 2; }
            s.rx_filter_low_hz = std::stof(spec.substr(0, dash));
            s.rx_filter_high_hz = std::stof(spec.substr(dash + 1));
        }
        else if (a == "--cfo") s.cfo_hz = std::stof(next());
        else if (a == "--rx-gain-db") s.rx_gain_db = std::stof(next());
        else if (a == "--frames") kinds = split(next());
        else if (a == "--after-pong") s.after_pong = true;
        else if (a == "--vox-attack-ms") s.vox_attack_ms = std::stof(next());
        else if (a == "--seed") seed0 = std::strtoull(next().c_str(), nullptr, 10);
        else if (a == "--snr-index") snr_index0 = std::strtoull(next().c_str(), nullptr, 10);
        else { std::fprintf(stderr, "unknown option %s\n", a.c_str()); return 2; }
    }
    ultra::setLogLevel(std::getenv("PVB_LOG_INFO") ? ultra::LogLevel::INFO : ultra::LogLevel::ERROR);
    if (const auto type = occ::parseChannelType(bed_path);
        type && *type != occ::ChannelType::REAL_HF_LOOP) {
        s.channel = *type;  // awgn, good, moderate, poor, flutter
    } else {
        s.bed = std::make_shared<const std::vector<float>>(occ::loadRealHfLoopNoiseBedWav(bed_path));
    }
    const auto loud_ping = voxKeyed(txFrame("ping", s.narrow), s.vox_attack_ms);
    std::printf("bed=%s %s cfo=%.1f Hz rx_gain=%.0f dB vox_attack=%.0f ms state=%s trials=%d rx_filter=%.0f-%.0f\n",
                bed_path.c_str(), s.narrow ? (s.rx_if_500 ? "500Hz" : "500Hz-to-wide") : "wide", s.cfo_hz, s.rx_gain_db,
                s.vox_attack_ms, s.after_pong ? "after-PONG" : "fresh", trials, s.rx_filter_low_hz,
                s.rx_filter_high_hz);
    // ping/early/dec of the trials counted; excl = after-PONG trials whose setup PING went unanswered.
    std::printf("%-13s", "frame");
    for (float snr : snrs) std::printf(" | %5.0f dB ping/early/dec/excl", snr);
    std::printf("\n");
    for (const auto& kind : kinds) {
        const auto frame = voxKeyed(txFrame(kind, s.narrow), s.vox_attack_ms);
        std::printf("%-13s", kind.c_str());
        std::fflush(stdout);
        for (size_t si = 0; si < snrs.size(); ++si) {
            Outcome sum;
            int excluded = 0;
            for (int t = 0; t < trials; ++t) {
                const auto o = runTrial(s, frame, loud_ping, snrs[si],
                                        seed0 * 1000003ull + (si + snr_index0) * 7919ull + static_cast<uint64_t>(t) + 1);
                if (!o.setup_ok) {
                    ++excluded;
                    continue;
                }
                sum.pings += o.pings > 0 ? 1 : 0;
                sum.early_pings += o.early_pings > 0 ? 1 : 0;
                sum.frames += o.frames > 0 ? 1 : 0;
            }
            std::printf(" |        %3d/%3d/%3d/%3d", sum.pings, sum.early_pings, sum.frames, excluded);
            std::fflush(stdout);
        }
        std::printf("\n");
    }
    return 0;
}
