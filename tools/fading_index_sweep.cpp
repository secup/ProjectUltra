// fading_index_sweep - the OFDM LTS fading index through the production modem, per channel cell.
//
// One SESSION per (geometry, channel, SNR, seed): F data frames, each with its full chirp + LTS
// anchor, spaced like a burst's members, through ONE persistent channel (the Watterson fade keeps
// moving between frames) into ONE connected StreamingDecoder - the receiver a session runs. The TX
// chain is the gate's default: production peak control, every burst at the same peak
// (--tx-model hardware), the dial CFO. Optional static responses: the GUI's optional 101-tap TX
// filter (--tx-filter) and a radio IF filter after the channel and its noise (--rx-filter LO-HI).
//
// Per frame it prints one CSV row: the index the decoder published to its consumers after the frame
// (StreamingDecoder::getLastFadingIndex, NaN until a frame measured one) and whether the frame
// decoded. With ULTRA_PHY_DIAG_LOG set, the demodulator's per-LTS snapshot lines land in that log
// between this tool's own "event=sweep_frame" markers.
//
//   fading_index_sweep --waveform wide|narrow --channel awgn|good|moderate|poor --snr 10
//       [--seeds 3] [--seed0 1] [--frames 24] [--gap-ms 300] [--cfo-hz 7.3] [--tx-filter]
//       [--rx-filter 300-2700] [--no-peak-control] [--mod qpsk --rate r1_2]

#include "gui/modem/streaming_decoder.hpp"
#include "gui/modem/streaming_encoder.hpp"
#include "ota_channel_core/channel.hpp"
#include "ota_channel_core/models.hpp"
#include "ofdm/pilot_pattern.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/evm_rate_selector.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/waveform_selection.hpp"
#include "ultra/dsp.hpp"
#include "ultra/logging.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/peak_control.hpp"
#include "ultra/phy_diagnostics.hpp"
#include "ultra/tx_burst_normalization.hpp"
#include "ultra/types.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <random>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using ultra::Bytes;
namespace gui = ultra::gui;
namespace occ = ultra::ota_channel_core;
namespace protocol = ultra::protocol;
namespace v2 = ultra::protocol::v2;

constexpr int kFs = 48000;
constexpr size_t kChunk = 4800;
constexpr float kTxPeak = 0.8f;  // the hardware TX model's burst peak (ModemEngine output scale)

struct Args {
    protocol::WaveformMode waveform = protocol::WaveformMode::OFDM_CHIRP;
    std::string waveform_name = "wide";
    occ::ChannelType channel = occ::ChannelType::AWGN;
    std::string channel_name = "awgn";
    float snr_db = 10.0f;
    int seeds = 3;
    uint64_t seed0 = 1;
    int frames = 24;
    int gap_ms = 300;
    float cfo_hz = 7.3f;
    bool tx_filter = false;
    float rx_lo = 0.0f, rx_hi = 0.0f;
    bool peak_control = true;
    ultra::Modulation mod = ultra::Modulation::QPSK;
    ultra::CodeRate rate = ultra::CodeRate::R1_2;
};

ultra::ModemConfig geometry(const Args& a) {
    ultra::ModemConfig cfg = a.waveform == protocol::WaveformMode::OFDM_NARROW
                                 ? ultra::presets::narrowbandOFDM()
                                 : ultra::presets::balanced();
    cfg.sample_rate = kFs;
    cfg.modulation = a.mod;
    cfg.code_rate = a.rate;
    cfg.use_pilots = true;
    cfg.pilot_spacing = ultra::ofdm_link_adaptation::recommendedPilotSpacing(a.mod, a.rate);
    return cfg;
}

Args parse(int argc, char** argv) {
    Args a;
    for (int i = 1; i < argc; ++i) {
        const std::string k = argv[i];
        auto val = [&]() -> std::string {
            if (i + 1 >= argc) throw std::runtime_error("missing value for " + k);
            return argv[++i];
        };
        if (k == "--waveform") {
            a.waveform_name = val();
            a.waveform = a.waveform_name == "narrow" ? protocol::WaveformMode::OFDM_NARROW
                                                     : protocol::WaveformMode::OFDM_CHIRP;
        } else if (k == "--channel") {
            a.channel_name = val();
            a.channel = a.channel_name == "good"       ? occ::ChannelType::GOOD
                        : a.channel_name == "moderate" ? occ::ChannelType::MODERATE
                        : a.channel_name == "poor"     ? occ::ChannelType::POOR
                                                       : occ::ChannelType::AWGN;
        } else if (k == "--snr") {
            a.snr_db = std::stof(val());
        } else if (k == "--seeds") {
            a.seeds = std::stoi(val());
        } else if (k == "--seed0") {
            a.seed0 = std::stoull(val());
        } else if (k == "--frames") {
            a.frames = std::stoi(val());
        } else if (k == "--gap-ms") {
            a.gap_ms = std::stoi(val());
        } else if (k == "--cfo-hz") {
            a.cfo_hz = std::stof(val());
        } else if (k == "--tx-filter") {
            a.tx_filter = true;
        } else if (k == "--rx-filter") {
            const std::string s = val();
            const auto d = s.find('-');
            a.rx_lo = std::stof(s.substr(0, d));
            a.rx_hi = std::stof(s.substr(d + 1));
        } else if (k == "--no-peak-control") {
            a.peak_control = false;
        } else if (k == "--mod") {
            const std::string m = val();
            a.mod = m == "8psk" ? ultra::Modulation::QAM8
                    : m == "16qam" ? ultra::Modulation::QAM16
                                   : ultra::Modulation::QPSK;
        } else if (k == "--rate") {
            const std::string r = val();
            a.rate = r == "r1_4" ? ultra::CodeRate::R1_4
                     : r == "r2_3" ? ultra::CodeRate::R2_3
                     : r == "r3_4" ? ultra::CodeRate::R3_4
                                   : ultra::CodeRate::R1_2;
        } else {
            throw std::runtime_error("unknown argument " + k);
        }
    }
    return a;
}

// The production OFDM TX chain after the encoder (ModemEngine::applyOfdmPeakControl + the
// hardware model's peak normalization), with the optional GUI TX filter first.
std::vector<float> txChain(std::vector<float> s, const Args& a, const ultra::ModemConfig& cfg) {
    if (a.tx_filter) {
        ultra::FIRFilter f = ultra::FIRFilter::bandpass(101, 50.0f, 2950.0f, static_cast<float>(kFs));
        s = f.process(ultra::SampleSpan(s.data(), s.size()));
    }
    if (a.peak_control && ultra::peak_control::enabled()) {
        const uint8_t rung = protocol::coherentRungIndexFor(a.mod, a.rate);
        if (rung != protocol::kRungIdxNone) {
            const auto c = ultra::peak_control::chooseHeadroom(protocol::evmDecodeThresholdDb(rung));
            if (c.h_db >= 0.0f) {
                const float df = static_cast<float>(cfg.sample_rate) / static_cast<float>(cfg.fft_size);
                const float lo = ultra::ofdm_pilots::carrierFrequencyHzForLogical(cfg, 0) - 3.0f * df;
                const float hi =
                    ultra::ofdm_pilots::carrierFrequencyHzForLogical(cfg, cfg.num_carriers - 1) + 3.0f * df;
                ultra::peak_control::apply(s, c.h_db, static_cast<float>(cfg.sample_rate), lo, hi);
            }
        }
    }
    ultra::sim::normalizeTxBurstForHardware(s, kTxPeak);
    return s;
}

void runSession(const Args& a, uint64_t seed) {
    const ultra::ModemConfig cfg = geometry(a);
    const int cw = protocol::connection_policy::recommendCWCount(a.mod, a.rate, a.waveform);

    gui::StreamingEncoder enc;
    enc.setMode(a.waveform);
    enc.setOFDMConfig(cfg);
    enc.setDataMode(a.mod, a.rate);
    enc.setFixedFrameCodewords(cw);

    gui::StreamingDecoder dec;
    dec.setLogPrefix("SWEEP");
    dec.setConnectedOFDMMode(a.waveform, cfg, a.mod, a.rate);
    dec.setFixedFrameCodewords(cw);

    occ::SimulatedChannel ch;
    ch.setTxBurstNormalizationEnabled(false);
    ch.setSeed(seed);
    ch.configure(a.snr_db, a.channel);
    ch.setTxCFO(a.cfo_hz);

    std::unique_ptr<occ::RxBandpassChannelModel> rxf;
    if (a.rx_hi > a.rx_lo && a.rx_lo > 0.0f) {
        rxf = std::make_unique<occ::RxBandpassChannelModel>(
            std::make_unique<occ::PassthroughChannelModel>(), a.rx_lo, a.rx_hi, static_cast<uint32_t>(kFs));
    }
    uint64_t rx_pos = 0;
    uint64_t t_samples = 0;
    auto pump = [&](size_t n) {
        for (size_t done = 0; done < n;) {
            const size_t take = std::min(kChunk, n - done);
            auto rx = ch.receiveForB(take);
            if (rxf) {
                std::vector<float> out;
                rxf->process(std::span<const float>(rx.data(), rx.size()), rx_pos, out);
                rx.swap(out);
            }
            rx_pos += take;
            t_samples += take;
            dec.feedAudio(rx.data(), rx.size());
            dec.processBuffer();
            done += take;
        }
    };

    // Band noise before the first frame, as a receiver hears it.
    ch.transmitFromA(std::vector<float>(kFs, 0.0f));
    pump(kFs);

    std::mt19937_64 rng(seed ^ 0x5EEDF00Dull);
    for (int f = 0; f < a.frames; ++f) {
        Bytes payload(24);
        for (auto& b : payload) b = static_cast<uint8_t>(rng());
        const auto frame = v2::makeFixedDataFrame("ALPHA", "BRAVO", static_cast<uint16_t>(f + 1),
                                                  payload, a.rate, cw);
        auto tx = txChain(enc.encodeFrame(frame.serialize()), a, cfg);
        const double t_frame_s = static_cast<double>(t_samples) / kFs;
        if (ultra::phyDiagnosticsEnabled()) {
            char m[256];
            std::snprintf(m, sizeof(m),
                          "event=sweep_frame wf=%s ch=%s snr=%.1f seed=%llu frame=%d t=%.3f",
                          a.waveform_name.c_str(), a.channel_name.c_str(), a.snr_db,
                          static_cast<unsigned long long>(seed), f, t_frame_s);
            ultra::phyDiagLine(m);
        }
        dec.setKnownCFO(a.cfo_hz);
        dec.expectFullOFDMAnchorOnce();
        dec.announceChirpAnchorOnce();
        const auto stats0 = dec.getStats();
        ch.transmitFromA(tx);
        pump(tx.size() + 4 * kChunk);
        const size_t gap = static_cast<size_t>(a.gap_ms) * kFs / 1000;
        ch.transmitFromA(std::vector<float>(gap, 0.0f));
        pump(gap);
        bool decoded = false;
        while (dec.hasFrame()) {
            auto r = dec.getFrame();
            if (!r.is_ping && r.success) decoded = true;
        }
        (void)stats0;
        const float idx = dec.hasLastFadingIndex() ? dec.getLastFadingIndex() : NAN;
        std::printf("%s,%s,%.1f,%llu,%d,%.3f,%d,%.4f\n", a.waveform_name.c_str(), a.channel_name.c_str(),
                    a.snr_db, static_cast<unsigned long long>(seed), f, t_frame_s, decoded ? 1 : 0, idx);
        std::fflush(stdout);
    }
}

}  // namespace

int main(int argc, char** argv) {
    try {
        ultra::setLogLevel(ultra::LogLevel::ERROR);
        const Args a = parse(argc, argv);
        for (int s = 0; s < a.seeds; ++s) runSession(a, a.seed0 + static_cast<uint64_t>(s) * 7919u);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "fading_index_sweep: %s\n", e.what());
        return 2;
    }
    return 0;
}
