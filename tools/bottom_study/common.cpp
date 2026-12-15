#include <algorithm>
#include <cmath>
#include <limits>

#include "base/rung.hpp"
#include "dsp/analytic.hpp"
#include "dsp/resampler.hpp"
#include "sim/card.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/receiver.hpp"
#include "study.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"
#include "tx/peak_control.hpp"
#include "tx/robust_frame.hpp"

namespace bs {

namespace {
constexpr double kPeak = 0.5;
constexpr double kNoiseSigma = 0.01;
constexpr std::size_t kLeadSilence = 14400;  // 0.3 s
constexpr std::size_t kTailSilence = 14400;
constexpr ultra::dsp::AnalyticDesign kAnalytic{.transition_hz = 100.0, .stopband_db = 60.0};
}  // namespace

double dopplerSpreadHz(ChannelKind kind) {
    switch (kind) {
        case ChannelKind::Good: return ultra::kItuGood.spread_hz;
        case ChannelKind::Moderate: return ultra::kItuModerate.spread_hz;
        case ChannelKind::Poor: return ultra::kItuPoor.spread_hz;
        default: return 0.0;
    }
}
double pathDelayS(ChannelKind kind) {
    switch (kind) {
        case ChannelKind::Good: return ultra::kItuGood.delay_s;
        case ChannelKind::Moderate: return ultra::kItuModerate.delay_s;
        case ChannelKind::Poor: return ultra::kItuPoor.delay_s;
        default: return 0.0;
    }
}

Reception transmit(std::span<const float> frame, const Trial& trial, double* papr_db) {
    using namespace ultra;
    // Every candidate through the one robust rule (band 300-2700 Hz, clip 1.0 x RMS, 4 passes).
    const tx::Controlled controlled =
        tx::controlPeak(frame, tx::robustPeakControl(Modulation::Fsk16), kPeak);
    if (papr_db != nullptr) {
        const std::size_t body = frame.size();
        *papr_db = tx::envelopePaprDb(
            std::span(controlled.samples).subspan(controlled.lead, body));
    }
    std::vector<float> audio(kLeadSilence, 0.0F);
    const std::size_t chirp_at = audio.size();
    const std::vector<float> chirp = sync::dualChirp(sync::kWideChirp, kPeak);
    audio.insert(audio.end(), chirp.begin(), chirp.end());
    const std::size_t frame_at = audio.size();
    const std::size_t start = frame_at - controlled.lead;
    audio.resize(std::max(audio.size(), start + controlled.samples.size()) + kTailSilence, 0.0F);
    for (std::size_t n = 0; n < controlled.samples.size(); ++n) audio[start + n] += controlled.samples[n];

    const sim::Random random = sim::Random(trial.seed).child("channel");
    dsp::AnalyticFilter tx_analytic(kAnalytic, kFs);
    std::vector<dsp::Complex> sent(audio.size());
    tx_analytic.process(audio, sent);
    sim::PathConfig path_config;
    path_config.gain = sim::pathGainForSnr(trial.snr_db, kPeak, kNoiseSigma);
    path_config.dial_offset_hz = trial.dial_hz;
    if (trial.channel == ChannelKind::Good) path_config.fading = kItuGood;
    if (trial.channel == ChannelKind::Moderate) path_config.fading = kItuModerate;
    if (trial.channel == ChannelKind::Poor) path_config.fading = kItuPoor;
    sim::Path path(path_config, random.child("path"));
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma = kNoiseSigma;
    sim::Receiver receiver(receiver_config, random.child("receiver"));
    std::vector<float> heard(audio.size());
    for (std::size_t n = 0; n < audio.size(); ++n)
        heard[n] = receiver.step(path.step(std::complex<double>(sent[n])), false);
    // The receiving card's clock: card sample m is air position m * step.
    const double step = 1.0 / (1.0 + trial.clock_ppm * 1e-6);
    auto toCard = [&](std::vector<float>& x) {
        if (trial.clock_ppm == 0.0) return;
        dsp::Resampler resampler(sim::kCardResampler, kFs, step);
        std::vector<float> card;
        card.reserve(x.size() + 64);
        resampler.process(x, card);
        resampler.process(std::vector<float>(2 * resampler.halfWidth() + 8, 0.0F), card);
        card.resize(x.size());
        x.swap(card);
    };
    toCard(heard);
    dsp::AnalyticFilter rx_analytic(kAnalytic, kFs);
    Reception reception;
    reception.analytic.resize(audio.size());
    rx_analytic.process(heard, reception.analytic);
    if (trial.want_clean) {  // the same path realisation, a receiver without noise
        sim::Path clean_path(path_config, random.child("path"));
        sim::ReceiverConfig clean_config = receiver_config;
        clean_config.noise_sigma = 0.0;
        sim::Receiver clean_receiver(clean_config, random.child("receiver"));
        std::vector<float> quiet(audio.size());
        for (std::size_t n = 0; n < audio.size(); ++n)
            quiet[n] = clean_receiver.step(clean_path.step(std::complex<double>(sent[n])), false);
        toCard(quiet);
        dsp::AnalyticFilter clean_analytic(kAnalytic, kFs);
        reception.clean.resize(audio.size());
        clean_analytic.process(quiet, reception.clean);
    }
    const double tx_delay = static_cast<double>(tx_analytic.delaySamples());
    const double rx_delay = static_cast<double>(rx_analytic.delaySamples());
    reception.true_first = (static_cast<double>(frame_at) + tx_delay) / step + rx_delay;
    reception.true_cfo_hz = (1500.0 + trial.dial_hz) * step - 1500.0;
    reception.first = reception.true_first;
    reception.cfo_hz = reception.true_cfo_hz;
    if (!trial.real_sync) return reception;

    sync::ChirpDetector detector(sync::kWideChirp, 1.0);
    std::vector<sync::ChirpDetection> found;
    detector.push(heard, found);
    detector.finish(found);
    const double true_chirp = static_cast<double>(chirp_at) + tx_delay;
    double best = std::numeric_limits<double>::infinity();
    const sync::ChirpDetection* hit = nullptr;
    for (const sync::ChirpDetection& d : found) {
        const double at = static_cast<double>(d.start) + d.start_fraction;
        if (std::abs(at - true_chirp) < std::min(best, 2400.0)) {
            best = std::abs(at - true_chirp);
            hit = &d;
        }
    }
    if (hit == nullptr) {
        reception.chirp_found = false;
        return reception;
    }
    const double chirp_start = static_cast<double>(hit->start) + hit->start_fraction;
    reception.first = chirp_start + static_cast<double>(frame_at - chirp_at) + rx_delay;
    reception.cfo_hz = hit->cfo_hz;
    reception.timing_error = reception.first - reception.true_first;
    reception.cfo_error_hz = reception.cfo_hz - reception.true_cfo_hz;
    return reception;
}

Block makeBlock(const fec::Codec& codec, sim::Random& random) {
    Block block;
    block.info.resize(kInfoBits / 8);
    for (auto& b : block.info) b = static_cast<std::uint8_t>(random.next() & 0xFF);
    const std::size_t air_bits = codec.spec().air_bits;
    block.air.resize(air_bits / 8);
    codec.encode(block.info, block.air);
    block.air_bits.resize(air_bits);
    for (std::size_t n = 0; n < air_bits; ++n)
        block.air_bits[n] = static_cast<std::uint8_t>((block.air[n / 8] >> (7 - n % 8)) & 1);
    return block;
}

namespace {
bool sameInfo(std::span<const std::uint8_t> info, const void* context) {
    const auto* sent = static_cast<const std::vector<std::uint8_t>*>(context);
    return std::equal(info.begin(), info.end(), sent->begin(), sent->end());
}
}  // namespace

bool decodeOnce(fec::Codec& codec, std::span<const float> llrs, const Block& block,
                std::span<float> posterior, int* iterations) {
    std::vector<std::uint8_t> info(kInfoBits / 8);
    const fec::InfoCheck check{.accepts = &sameInfo, .context = &block.info};
    const fec::DecodeOutcome outcome = codec.decode(llrs, check, info, {}, posterior);
    if (iterations != nullptr) *iterations += outcome.iterations;
    return outcome.stop == fec::DecodeStop::Accepted;
}

void demapMary(std::span<const double> metric, int bits_per_group, std::span<const float> prior,
               std::span<float> llrs) {
    const std::size_t m = std::size_t{1} << bits_per_group;
    const std::size_t groups = metric.size() / m;
    std::vector<double> total(m);
    for (std::size_t g = 0; g < groups; ++g) {
        const double* lam = metric.data() + g * m;
        for (std::size_t h = 0; h < m; ++h) {
            double t = lam[h];
            if (!prior.empty()) {
                for (int b = 0; b < bits_per_group; ++b) {
                    const int bit = static_cast<int>((h >> (bits_per_group - 1 - b)) & 1);
                    const double p = prior[g * bits_per_group + b];
                    t += bit == 0 ? 0.5 * p : -0.5 * p;
                }
            }
            total[h] = t;
        }
        for (int b = 0; b < bits_per_group; ++b) {
            double l0 = -1e300, l1 = -1e300;
            const double p = prior.empty() ? 0.0 : prior[g * bits_per_group + b];
            for (std::size_t h = 0; h < m; ++h) {
                const int bit = static_cast<int>((h >> (bits_per_group - 1 - b)) & 1);
                const double t = total[h] - (bit == 0 ? 0.5 * p : -0.5 * p);
                double& acc = bit == 0 ? l0 : l1;
                acc = acc > t ? acc + std::log1p(std::exp(t - acc)) : t + std::log1p(std::exp(acc - t));
            }
            llrs[g * bits_per_group + b] = static_cast<float>(std::clamp(l0 - l1, -60.0, 60.0));
        }
    }
}

DecodeResult decodeMary(fec::Codec& codec, std::span<const double> metric, int bits_per_group,
                        const Block& block, int passes) {
    DecodeResult result;
    const std::size_t n = codec.spec().air_bits;
    std::vector<float> llrs(n), posterior(n), prior;
    // Extrinsic feedback from a max-log decoder overstates its confidence: damped.
    constexpr double kExtrinsicScale = 0.7;
    for (int pass = 0; pass < passes; ++pass) {
        demapMary(metric, bits_per_group, prior, llrs);
        result.outer = pass + 1;
        const bool last = pass + 1 == passes;
        if (decodeOnce(codec, llrs, block, last ? std::span<float>{} : std::span<float>(posterior),
                       &result.iterations)) {
            result.ok = true;
            return result;
        }
        if (last) break;
        prior.assign(n, 0.0F);
        for (std::size_t a = 0; a < n; ++a) {
            const double e = (static_cast<double>(posterior[a]) - llrs[a]) * kExtrinsicScale;
            prior[a] = static_cast<float>(std::clamp(e, -30.0, 30.0));
        }
    }
    return result;
}

std::unique_ptr<Waveform> makeWaveform(const WaveOptions& options) {
    if (options.kind == "fsk16") return makeFsk16(options);
    if (options.kind == "css" || options.kind == "mfsk") return makeCss(options);
    if (options.kind == "dsss") return makeDsss(options);
    if (options.kind == "ref") return makeRef(options);
    return nullptr;
}

}  // namespace bs
