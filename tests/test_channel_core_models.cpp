#include "ultra/in_band.hpp"
#include "ota_channel_core/models.hpp"
#include "ota_channel_core/channel.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <complex>
#include <iostream>
#include <numeric>
#include <vector>

using ultra::ota_channel_core::AWGNChannelModel;
using ultra::ota_channel_core::ChannelConfig;
using ultra::ota_channel_core::ChannelType;
using ultra::ota_channel_core::PassthroughChannelModel;
using ultra::ota_channel_core::RngRoot;
using ultra::ota_channel_core::WattersonChannel;
using ultra::ota_channel_core::createChannelModel;

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr uint32_t kSampleRate = ultra::ota_channel_core::kDefaultSampleRate;

void assertNear(const std::vector<float>& a,
                const std::vector<float>& b,
                float eps = 1.0e-6f) {
    assert(a.size() == b.size());
    for (size_t i = 0; i < a.size(); ++i) {
        assert(std::abs(a[i] - b[i]) <= eps);
    }
}

void assertNear(float actual, float expected, float eps) {
    const float tolerance = eps * std::max(1.0f, std::abs(expected));
    if (std::abs(actual - expected) > tolerance) {
        std::cerr << "assertNear failed actual=" << actual
                  << " expected=" << expected
                  << " tolerance=" << tolerance << "\n";
    }
    assert(std::abs(actual - expected) <= tolerance);
}

double meanOf(const std::vector<float>& samples) {
    return std::accumulate(samples.begin(), samples.end(), 0.0) /
           static_cast<double>(samples.size());
}

double varianceOf(const std::vector<float>& samples, double mean) {
    double sum = 0.0;
    for (float sample : samples) {
        const double centered = static_cast<double>(sample) - mean;
        sum += centered * centered;
    }
    return sum / static_cast<double>(samples.size());
}

double inBandPowerOf(const std::vector<float>& samples) {
    const std::vector<float>& coeffs = ultra::in_band::coefficients();
    std::vector<float> delay_line(coeffs.size(), 0.0f);
    size_t delay_idx = 0;
    double sum_sq = 0.0;
    size_t measured = 0;
    for (size_t n = 0; n < samples.size(); ++n) {
        delay_line[delay_idx] = samples[n];
        float out = 0.0f;
        size_t j = delay_idx;
        for (float coeff : coeffs) {
            out += coeff * delay_line[j];
            if (j == 0) {
                j = coeffs.size();
            }
            --j;
        }
        delay_idx = (delay_idx + 1) % coeffs.size();
        if (n >= coeffs.size()) {
            sum_sq += static_cast<double>(out) * static_cast<double>(out);
            ++measured;
        }
    }
    return measured == 0 ? 0.0 : sum_sq / static_cast<double>(measured);
}

double averageDftBinPower(const std::vector<float>& samples,
                          const std::vector<int>& bins,
                          size_t block_size,
                          size_t blocks) {
    double sum_power = 0.0;
    size_t count = 0;
    for (size_t block = 0; block < blocks; ++block) {
        const size_t offset = block * block_size;
        for (int bin : bins) {
            std::complex<double> acc(0.0, 0.0);
            for (size_t n = 0; n < block_size; ++n) {
                const double phase = -2.0 * static_cast<double>(kPi) *
                                     static_cast<double>(bin) *
                                     static_cast<double>(n) /
                                     static_cast<double>(block_size);
                acc += static_cast<double>(samples[offset + n]) *
                       std::complex<double>(std::cos(phase), std::sin(phase));
            }
            sum_power += std::norm(acc) / static_cast<double>(block_size);
            ++count;
        }
    }
    return sum_power / static_cast<double>(count);
}

double rmsOf(const std::vector<float>& samples, size_t begin = 0, size_t end = 0) {
    if (end == 0 || end > samples.size()) {
        end = samples.size();
    }
    double sum_sq = 0.0;
    for (size_t i = begin; i < end; ++i) {
        sum_sq += static_cast<double>(samples[i]) * static_cast<double>(samples[i]);
    }
    return std::sqrt(sum_sq / static_cast<double>(end - begin));
}

double estimateToneFrequencyHz(const std::vector<float>& samples,
                               size_t begin,
                               size_t end) {
    int crossings = 0;
    for (size_t i = begin + 1; i < end; ++i) {
        if (samples[i - 1] < 0.0f && samples[i] >= 0.0f) {
            ++crossings;
        }
    }
    const double seconds = static_cast<double>(end - begin) /
                           static_cast<double>(kSampleRate);
    return static_cast<double>(crossings) / seconds;
}

std::vector<float> runModel(ChannelType type, uint64_t seed) {
    const std::vector<float> input{0.0f, 0.1f, -0.2f, 0.3f, -0.4f, 0.0f, 0.25f, -0.15f};
    RngRoot root(seed);
    auto model = createChannelModel(
        ChannelConfig{.type = type, .snr_db = 18.0f, .seed = seed},
        root,
        "model:test");
    return model->process(input);
}

void checkRepeat(ChannelType type) {
    const auto first = runModel(type, 0xfeedbeefu);
    const auto second = runModel(type, 0xfeedbeefu);
    assertNear(first, second, 0.0f);
}

void checkDelaySpread(ChannelType type, size_t expected_delay) {
    auto cfg = ultra::ota_channel_core::configForWatterson(type, 80.0f);
    cfg.noise_enabled = false;
    cfg.fading_enabled = false;
    WattersonChannel channel(cfg, 123);

    std::vector<float> impulse(expected_delay + 8, 0.0f);
    impulse[0] = 1.0f;
    const auto out = channel.process(impulse);

    assert(std::abs(out[0] - cfg.path1_gain) <= 1.0e-6f);
    assert(std::abs(out[expected_delay] - cfg.path2_gain) <= 1.0e-6f);
}

void checkAwgnStatisticsAndSpectrum() {
    constexpr float snr_db = 18.0f;
    constexpr size_t sample_count = 65536;
    RngRoot root(0x123456u);
    AWGNChannelModel model(snr_db, root.childSeed("awgn:statistics"));
    const auto noise = model.process(std::vector<float>(sample_count, 0.0f));

    const float sigma = ultra::ota_channel_core::modemReferenceNoiseStddev(snr_db);
    const double mean = meanOf(noise);
    const double variance = varianceOf(noise, mean);
    assert(std::abs(mean) < static_cast<double>(sigma) * 0.02);
    assert(std::abs(variance - static_cast<double>(sigma) * sigma) /
           (static_cast<double>(sigma) * sigma) < 0.015);

    constexpr size_t block_size = 1024;
    constexpr size_t blocks = 64;
    const double low = averageDftBinPower(noise, {4, 8, 12, 16}, block_size, blocks);
    const double mid = averageDftBinPower(noise, {64, 96, 128, 160}, block_size, blocks);
    const double high = averageDftBinPower(noise, {256, 320, 384, 448}, block_size, blocks);
    const double max_band = std::max({low, mid, high});
    const double min_band = std::min({low, mid, high});
    const double flatness_db = 10.0 * std::log10(max_band / min_band);
    std::cout << "awgn_statistics snr_db=" << snr_db
              << " mean=" << mean
              << " variance=" << variance
              << " expected_variance=" << static_cast<double>(sigma) * sigma
              << " spectrum_flatness_db=" << flatness_db
              << "\n";
    assert(flatness_db < 1.0);
}

void checkWattersonNoiseAndFading() {
    constexpr float snr_db = 18.0f;
    constexpr size_t sample_count = 65536;
    auto noise_cfg = ultra::ota_channel_core::itu_r_f1487::awgn(snr_db);
    noise_cfg.cfo_enabled = false;
    WattersonChannel noise_channel(noise_cfg, 0xabcdefu);
    const auto noise = noise_channel.process(std::vector<float>(sample_count, 0.0f));
    const float sigma = ultra::ota_channel_core::modemReferenceNoiseStddev(snr_db);
    const double mean = meanOf(noise);
    const double variance = varianceOf(noise, mean);
    std::cout << "watterson_noise snr_db=" << snr_db
              << " mean=" << mean
              << " variance=" << variance
              << " expected_variance=" << static_cast<double>(sigma) * sigma
              << "\n";
    assert(std::abs(mean) < static_cast<double>(sigma) * 0.02);
    assert(std::abs(variance - static_cast<double>(sigma) * sigma) /
           (static_cast<double>(sigma) * sigma) < 0.015);

    auto flutter_cfg = ultra::ota_channel_core::itu_r_f1487::flutter(80.0f);
    flutter_cfg.noise_enabled = false;
    flutter_cfg.multipath_enabled = false;
    flutter_cfg.cfo_enabled = false;
    WattersonChannel flutter(flutter_cfg, 0x13579u);
    std::vector<float> tone(sample_count);
    for (size_t i = 0; i < tone.size(); ++i) {
        tone[i] = static_cast<float>(
            std::sin(2.0 * static_cast<double>(kPi) * 1000.0 *
                     static_cast<double>(i) /
                     static_cast<double>(kSampleRate)));
    }
    const auto faded = flutter.process(tone);
    const double output_power =
        std::inner_product(faded.begin() + 4096, faded.end(),
                           faded.begin() + 4096, 0.0) /
        static_cast<double>(faded.size() - 4096);
    const double input_power =
        std::inner_product(tone.begin() + 4096, tone.end(),
                           tone.begin() + 4096, 0.0) /
        static_cast<double>(tone.size() - 4096);
    const double mean_square_gain = output_power / input_power;
    std::cout << "watterson_flutter_tone mean_square_gain=" << mean_square_gain
              << " doppler_hz=" << flutter_cfg.doppler_spread_hz
              << "\n";
    assert(mean_square_gain > 0.80 && mean_square_gain < 1.20);
}

// The Watterson model's latency: a tone burst switched on at sample S comes out (fading on, one path)
// with its envelope's half-power point at S + latencySamples(); without fading, at S.
void checkWattersonLatency() {
    constexpr size_t kOn = 20000, kLen = 60000;
    std::vector<float> burst(kLen, 0.0f);
    for (size_t i = kOn; i < kLen; ++i) {
        burst[i] = static_cast<float>(std::sin(2.0 * static_cast<double>(kPi) * 1500.0 *
                                               static_cast<double>(i) / static_cast<double>(kSampleRate)));
    }
    auto edgeOf = [](const std::vector<float>& y) {
        // The first sample whose 48-sample (one 1 kHz-period) RMS reaches half the tail's power.
        double tail = 0.0;
        for (size_t i = y.size() - 4800; i < y.size(); ++i) tail += static_cast<double>(y[i]) * y[i];
        tail /= 4800.0;
        double acc = 0.0;
        for (size_t i = 0; i < y.size(); ++i) {
            acc += static_cast<double>(y[i]) * y[i];
            if (i >= 48) acc -= static_cast<double>(y[i - 48]) * y[i - 48];
            if (i >= 48 && acc / 48.0 >= 0.5 * tail) return i - 24;
        }
        return y.size();
    };
    for (bool fading : {true, false}) {
        auto cfg = ultra::ota_channel_core::itu_r_f1487::good();
        cfg.noise_enabled = false;
        cfg.multipath_enabled = false;
        cfg.cfo_enabled = false;
        cfg.fading_enabled = fading;
        cfg.doppler_spread_hz = 0.01f;  // a fade too slow to move the edge
        WattersonChannel w(cfg, 0x2468u);
        const size_t lag = w.latencySamples();
        const auto y = w.process(burst);
        const size_t edge = edgeOf(y);
        std::cout << "watterson_latency fading=" << fading << " latencySamples=" << lag
                  << " measured_edge_shift=" << static_cast<long>(edge) - static_cast<long>(kOn) << "\n";
        assert(fading ? lag > 0 : lag == 0);
        assert(std::labs(static_cast<long>(edge) - static_cast<long>(kOn + lag)) <= 30);
    }
}

// SimulatedChannel on a fading channel delivers a burst whole: its last latencySamples() arrive after
// the burst's length (in the receiver's next pulls, not held for the next transmission), and the
// silence after it carries the channel's noise (BUG-SIMCHANNEL-FADED-TAIL-HELD).
void checkSimulatedChannelDeliversFadedTail() {
    constexpr size_t kBurst = 48000;
    std::vector<float> burst(kBurst);
    for (size_t i = 0; i < kBurst; ++i) {
        burst[i] = 0.3f * static_cast<float>(std::sin(2.0 * static_cast<double>(kPi) * 1500.0 *
                                                      static_cast<double>(i) / static_cast<double>(kSampleRate)));
    }
    ultra::ota_channel_core::SimulatedChannel ch;
    ch.setSeed(77);
    ch.configure(30.0f, ChannelType::GOOD);
    ch.setTxBurstNormalizationEnabled(false);
    ch.transmitFromA(burst);
    // Pulled in receiver-sized blocks, as the GUI and tools pull.
    std::vector<float> rx;
    while (rx.size() < kBurst + 9600) {
        const auto chunk = ch.receiveForB(480);
        rx.insert(rx.end(), chunk.begin(), chunk.end());
    }
    auto rms = [&](size_t a, size_t b) {
        double acc = 0.0;
        for (size_t i = a; i < b; ++i) acc += static_cast<double>(rx[i]) * rx[i];
        return std::sqrt(acc / static_cast<double>(b - a));
    };
    const double body = rms(kBurst - 2000, kBurst - 100);       // the burst, faded
    const double tail = rms(kBurst + 100, kBurst + 800);        // its last 896 samples, delayed
    const double silence = rms(kBurst + 4000, kBurst + 9000);   // the channel's noise alone
    std::cout << "simulated_channel_tail body_rms=" << body << " tail_rms=" << tail
              << " silence_rms=" << silence << "\n";
    assert(tail > 0.5 * body && tail < 2.0 * body);
    // Noise present between bursts (it was digital zero), and far under the unfaded tone (0.21 RMS).
    assert(silence > 1e-3 && silence < 0.25 * 0.3 / std::sqrt(2.0));
}

void checkRealHfLoopScaling() {
    constexpr float snr_db = 12.0f;
    constexpr size_t sample_count = 96000;
    std::vector<float> loop(sample_count);
    const double amplitude = std::sqrt(2.0);
    for (size_t i = 0; i < loop.size(); ++i) {
        loop[i] = static_cast<float>(
            amplitude * std::sin(2.0 * static_cast<double>(kPi) * 1000.0 *
                                 static_cast<double>(i) /
                                 static_cast<double>(kSampleRate)));
    }

    ultra::ota_channel_core::RealHfLoopChannelModel model(snr_db, loop, 0);
    const auto output = model.process(std::vector<float>(sample_count, 0.0f));
    const double measured_power = inBandPowerOf(output);
    const double expected_power =
        ultra::ota_channel_core::kModemReferencePower *
        std::pow(10.0, -static_cast<double>(snr_db) / 10.0);
    const double error_db = 10.0 * std::log10(measured_power / expected_power);
    std::cout << "real_hf_loop_scaling snr_db=" << snr_db
              << " measured_in_band_power=" << measured_power
              << " expected_in_band_power=" << expected_power
              << " error_db=" << error_db
              << "\n";
    assert(std::abs(error_db) < 0.10);
}

void checkCfoInjectionPreservesBandEdgeTone() {
    constexpr size_t sample_count = 65536;
    constexpr float cfo_hz = 37.0f;
    const double tone_hz = 3800.0 * static_cast<double>(kSampleRate) /
                           static_cast<double>(sample_count);
    std::vector<float> tone(sample_count);
    for (size_t i = 0; i < tone.size(); ++i) {
        tone[i] = static_cast<float>(
            std::sin(2.0 * static_cast<double>(kPi) * tone_hz *
                     static_cast<double>(i) /
                     static_cast<double>(kSampleRate)));
    }

    ultra::ota_channel_core::WattersonChannel::Config cfg;
    cfg.snr_db = 80.0f;
    cfg.delay_spread_ms = 0.0f;
    cfg.doppler_spread_hz = 0.0f;
    cfg.cfo_hz = cfo_hz;
    cfg.path1_gain = 1.0f;
    cfg.path2_gain = 0.0f;
    cfg.sample_rate = kSampleRate;
    cfg.fading_enabled = false;
    cfg.multipath_enabled = false;
    cfg.noise_enabled = false;
    cfg.cfo_enabled = true;

    WattersonChannel channel(cfg, 0x2468u);
    const auto shifted = channel.process(tone);

    constexpr size_t edge = 4096;
    const double rms_ratio =
        rmsOf(shifted, edge, shifted.size() - edge) /
        rmsOf(tone, edge, tone.size() - edge);
    const double estimated_hz =
        estimateToneFrequencyHz(shifted, edge, shifted.size() - edge);
    std::cout << "cfo_injection tone_hz=" << tone_hz
              << " cfo_hz=" << cfo_hz
              << " estimated_hz=" << estimated_hz
              << " rms_ratio=" << rms_ratio
              << "\n";
    assertNear(static_cast<float>(rms_ratio), 1.0f, 0.03f);
    assertNear(static_cast<float>(estimated_hz),
               static_cast<float>(tone_hz + cfo_hz),
               0.003f);
}

}  // namespace

// FrequencyShiftChannelModel: the receiver-side dial offset must be CHUNK-INVARIANT
// (OTASim feeds ~tick-sized chunks: chunked output must equal a single-call output exactly —
// that is what "no block-edge artifacts" means), and must move every in-band frequency by
// exactly +cfo with the image (f - cfo) and the unshifted residual (f) far down. Also: cfo = 0
// must not wrap the model (byte-identical default path).
double probeDb(const std::vector<float>& y, size_t b, size_t e, double f_hz) {
    // Blackman-Harris windowed DFT magnitude at an arbitrary frequency.
    std::complex<double> acc(0.0, 0.0);
    double wsum = 0.0;
    const double len = static_cast<double>(e - b - 1);
    for (size_t n = b; n < e; ++n) {
        const double x = 2.0 * M_PI * static_cast<double>(n - b) / len;
        const double w = 0.35875 - 0.48829 * std::cos(x) + 0.14128 * std::cos(2 * x) -
                         0.01168 * std::cos(3 * x);
        acc += w * static_cast<double>(y[n]) *
               std::polar(1.0, -2.0 * M_PI * f_hz * static_cast<double>(n) / kSampleRate);
        wsum += w;
    }
    return 20.0 * std::log10(std::abs(acc) / wsum + 1e-30);
}

void checkStreamingCfoAcrossChunks() {
    using ultra::ota_channel_core::FrequencyShiftChannelModel;
    constexpr double kCfo = 3.7;
    for (double tone_hz : {141.0, 1500.0, 2880.0}) {
        ChannelConfig cfg;
        cfg.type = ChannelType::PASSTHROUGH;
        cfg.cfo_hz = static_cast<float>(kCfo);
        RngRoot root(0x5151u);
        auto chunked_model = createChannelModel(cfg, root, "cfo-test");
        auto whole_model = createChannelModel(cfg, root, "cfo-test");
        assert(dynamic_cast<FrequencyShiftChannelModel*>(chunked_model.get()) != nullptr);
        const size_t n = 144000;
        std::vector<float> tone(n);
        for (size_t i = 0; i < n; ++i) {
            tone[i] = static_cast<float>(std::sin(2.0 * M_PI * tone_hz * i / kSampleRate));
        }
        std::vector<float> chunked;
        chunked.reserve(n);
        uint32_t lcg = 12345u;
        size_t pos = 0;
        while (pos < n) {
            lcg = lcg * 1664525u + 1013904223u;
            const size_t chunk = std::min<size_t>(n - pos, 96 + (lcg >> 8) % 1824);  // 2-40 ms
            std::vector<float> in(tone.begin() + pos, tone.begin() + pos + chunk), o;
            chunked_model->process(in, pos, o);
            chunked.insert(chunked.end(), o.begin(), o.end());
            pos += chunk;
        }
        std::vector<float> whole;
        whole_model->process(tone, 0, whole);
        assert(chunked == whole);  // chunk-invariant, bit for bit
        const size_t b = 2 * FrequencyShiftChannelModel::groupDelaySamples(), e = n;
        const double wanted = probeDb(chunked, b, e, tone_hz + kCfo);
        const double image = probeDb(chunked, b, e, tone_hz - kCfo) - wanted;
        const double residual = probeDb(chunked, b, e, tone_hz) - wanted;
        double peak_f = tone_hz + kCfo, peak_db = -1e9;
        for (double f = tone_hz + kCfo - 0.3; f <= tone_hz + kCfo + 0.3; f += 0.01) {
            const double d = probeDb(chunked, b, e, f);
            if (d > peak_db) { peak_db = d; peak_f = f; }
        }
        std::cout << "streaming_cfo tone_hz=" << tone_hz << " peak_hz=" << peak_f
                  << " image_db=" << image << " residual_db=" << residual << "\n";
        assert(std::abs(peak_f - (tone_hz + kCfo)) <= 0.02);
        assert(image < -40.0 && residual < -40.0);
    }
    {
        ChannelConfig cfg;
        cfg.type = ChannelType::AWGN;
        cfg.cfo_hz = 0.0f;
        RngRoot root(0x5151u);
        auto model = createChannelModel(cfg, root, "cfo-zero");
        assert(dynamic_cast<FrequencyShiftChannelModel*>(model.get()) == nullptr);
    }
}

// A dial-offset profile (ChannelConfig::cfo_profile) with a step: before it every frequency moves by
// the first value, after it by the second, phase-continuous (no click: the shifted tone's
// sample-to-sample change never exceeds the steady tone's), chunk-invariant; a profile starting at
// 0 Hz still wraps the model; a ramp moves the tone by the interpolated offset. (A web SDR's GPS
// clock correction stepped one receiver by 91 Hz mid-test; a rig drifts as it warms up.)
void checkCfoStep() {
    using ultra::ota_channel_core::FrequencyShiftChannelModel;
    using ultra::ota_channel_core::parseCfoProfileSpec;
    using ultra::ota_channel_core::cfoProfileHzAt;
    constexpr double kBefore = 7.3, kAfter = -18.0, kStepS = 1.5, kTone = 1500.0;
    assert(!parseCfoProfileSpec("1:5,1:6") && !parseCfoProfileSpec("0:600") &&
           !parseCfoProfileSpec("-1:5") && !parseCfoProfileSpec(""));
    const auto ramp = parseCfoProfileSpec("0:0,10:5");
    assert(ramp && std::abs(cfoProfileHzAt(*ramp, 4.0) - 2.0f) < 1e-5f &&
           cfoProfileHzAt(*ramp, 20.0) == 5.0f && cfoProfileHzAt(*ramp, 0.0) == 0.0f);
    ChannelConfig cfg;
    cfg.type = ChannelType::PASSTHROUGH;
    cfg.cfo_profile = *parseCfoProfileSpec("0:7.3,1.5:7.3,1.501:-18");
    RngRoot root(0x5151u);
    auto chunked_model = createChannelModel(cfg, root, "cfo-step");
    auto whole_model = createChannelModel(cfg, root, "cfo-step");
    assert(dynamic_cast<FrequencyShiftChannelModel*>(chunked_model.get()) != nullptr);
    const size_t n = static_cast<size_t>(3.0 * kSampleRate);
    std::vector<float> tone(n);
    for (size_t i = 0; i < n; ++i) {
        tone[i] = static_cast<float>(std::sin(2.0 * M_PI * kTone * i / kSampleRate));
    }
    std::vector<float> chunked, whole;
    size_t pos = 0;
    while (pos < n) {
        const size_t chunk = std::min<size_t>(n - pos, 977);
        std::vector<float> in(tone.begin() + pos, tone.begin() + pos + chunk), o;
        chunked_model->process(in, pos, o);
        chunked.insert(chunked.end(), o.begin(), o.end());
        pos += chunk;
    }
    whole_model->process(tone, 0, whole);
    assert(chunked == whole);
    const size_t delay = FrequencyShiftChannelModel::groupDelaySamples();
    const size_t step = static_cast<size_t>(kStepS * kSampleRate);
    const double before = probeDb(chunked, 2 * delay, step - 1, kTone + kBefore) -
                          probeDb(chunked, 2 * delay, step - 1, kTone + kAfter);
    const double after = probeDb(chunked, step + 1, n, kTone + kAfter) -
                         probeDb(chunked, step + 1, n, kTone + kBefore);
    double max_jump = 0.0;
    for (size_t i = step - 200; i < step + 200; ++i) {
        max_jump = std::max(max_jump, std::abs(static_cast<double>(chunked[i + 1]) - chunked[i]));
    }
    const double steady_jump = 2.0 * M_PI * (kTone + std::abs(kAfter)) / kSampleRate;
    std::cout << "cfo_step before_db=" << before << " after_db=" << after
              << " max_jump=" << max_jump << " steady_jump=" << steady_jump << "\n";
    assert(before > 30.0 && after > 30.0);
    assert(max_jump <= steady_jump * 1.05);
    ChannelConfig zero = cfg;
    zero.cfo_profile = *parseCfoProfileSpec("0:0,1:0,1.001:-18");
    auto zero_model = createChannelModel(zero, root, "cfo-step-zero");
    assert(dynamic_cast<FrequencyShiftChannelModel*>(zero_model.get()) != nullptr);
    // A ramp 0 -> 20 Hz over 2 s: the tone at 1 s (+-0.1 s) sits at ~+10 Hz.
    ChannelConfig drift;
    drift.type = ChannelType::PASSTHROUGH;
    drift.cfo_profile = *parseCfoProfileSpec("0:0,2:20");
    auto drift_model = createChannelModel(drift, root, "cfo-ramp");
    std::vector<float> drifted;
    drift_model->process(tone, 0, drifted);
    const size_t c0 = static_cast<size_t>(0.9 * kSampleRate) + delay;
    const size_t c1 = static_cast<size_t>(1.1 * kSampleRate) + delay;
    double peak_f = 0.0, peak_db = -1e9;
    for (double f = kTone + 5.0; f <= kTone + 15.0; f += 0.1) {
        const double d = probeDb(drifted, c0, c1, f);
        if (d > peak_db) { peak_db = d; peak_f = f; }
    }
    std::cout << "cfo_ramp peak at 1 s: +" << (peak_f - kTone) << " Hz\n";
    assert(std::abs(peak_f - kTone - 10.0) < 1.0);
}

// Receive IF filter: a 500 Hz filter at 1500 Hz passes the band at unity gain,
// rejects what lies outside, and is chunk-invariant.
void checkRxBandpassFilter() {
    using ultra::ota_channel_core::RxBandpassChannelModel;
    ChannelConfig cfg;
    cfg.type = ChannelType::PASSTHROUGH;
    cfg.rx_filter_low_hz = 1250.0f;
    cfg.rx_filter_high_hz = 1750.0f;
    RngRoot root(0x77u);
    const size_t n = 96000;
    const size_t settle = RxBandpassChannelModel::kTaps;  // filter fill
    auto gainDb = [&](double tone_hz) {
        auto model = createChannelModel(cfg, root, "bp");
        assert(dynamic_cast<RxBandpassChannelModel*>(model.get()) != nullptr);
        std::vector<float> tone(n), out;
        for (size_t i = 0; i < n; ++i) {
            tone[i] = static_cast<float>(std::sin(2.0 * M_PI * tone_hz * i / kSampleRate));
        }
        model->process(tone, 0, out);
        double pin = 0.0, pout = 0.0;
        for (size_t i = settle; i < n; ++i) {
            pin += static_cast<double>(tone[i]) * tone[i];
            pout += static_cast<double>(out[i]) * out[i];
        }
        return 10.0 * std::log10(pout / pin + 1e-30);
    };
    const double mid = gainDb(1500.0), edge_lo = gainDb(1250.0), edge_hi = gainDb(1750.0);
    const double stop_lo = gainDb(1000.0), stop_hi = gainDb(2000.0), ack = gainDb(2475.0);
    std::cout << "rx_bandpass 1500=" << mid << " 1250=" << edge_lo << " 1750=" << edge_hi
              << " 1000=" << stop_lo << " 2000=" << stop_hi << " 2475=" << ack << " dB\n";
    assert(std::abs(mid) < 0.1);
    assert(std::abs(edge_lo + 6.0) < 1.0 && std::abs(edge_hi + 6.0) < 1.0);
    assert(stop_lo < -60.0 && stop_hi < -60.0 && ack < -60.0);

    // Chunk-invariant, bit for bit.
    auto chunked_model = createChannelModel(cfg, root, "bp");
    auto whole_model = createChannelModel(cfg, root, "bp");
    std::vector<float> x(n);
    uint32_t lcg = 99u;
    for (size_t i = 0; i < n; ++i) {
        lcg = lcg * 1664525u + 1013904223u;
        x[i] = static_cast<float>(static_cast<int32_t>(lcg >> 8) % 1000) / 1000.0f;
    }
    std::vector<float> chunked, whole;
    size_t pos = 0;
    while (pos < n) {
        lcg = lcg * 1664525u + 1013904223u;
        const size_t chunk = std::min<size_t>(n - pos, 96 + (lcg >> 8) % 1824);
        std::vector<float> in(x.begin() + pos, x.begin() + pos + chunk), o;
        chunked_model->process(in, pos, o);
        chunked.insert(chunked.end(), o.begin(), o.end());
        pos += chunk;
    }
    whole_model->process(x, 0, whole);
    assert(chunked == whole);

    // No filter configured: no wrapper.
    ChannelConfig plain;
    plain.type = ChannelType::PASSTHROUGH;
    auto none = createChannelModel(plain, root, "bp-none");
    assert(dynamic_cast<RxBandpassChannelModel*>(none.get()) == nullptr);
}

// The receiving station's audio level: an exact scale with the sound card's full-scale clip, and
// no wrapper (byte-identical models) at 0 dB.
void checkRxGain() {
    using ultra::ota_channel_core::RxGainChannelModel;
    RngRoot root(0x78u);
    ChannelConfig cfg;
    cfg.type = ChannelType::PASSTHROUGH;
    cfg.rx_gain_db = -20.0f;
    auto quiet = createChannelModel(cfg, root, "gain");
    assert(dynamic_cast<RxGainChannelModel*>(quiet.get()) != nullptr);
    const std::vector<float> in{0.5f, -0.25f, 0.8f, -0.8f, 0.0f};
    std::vector<float> out;
    quiet->process(in, 0, out);
    for (size_t i = 0; i < in.size(); ++i) assert(std::abs(out[i] - 0.1f * in[i]) < 1e-6f);

    cfg.rx_gain_db = 12.0f;  // x3.98: 0.5 and 0.8 clip at full scale
    auto loud = createChannelModel(cfg, root, "gain");
    loud->process(in, 0, out);
    assert(out[0] == 1.0f && out[2] == 1.0f && out[3] == -1.0f);
    assert(std::abs(out[1] + 0.25f * 3.98107f) < 1e-4f);

    cfg.rx_gain_db = 0.0f;
    auto none = createChannelModel(cfg, root, "gain");
    assert(dynamic_cast<RxGainChannelModel*>(none.get()) == nullptr);
    std::cout << "rx_gain -20 dB x0.1, +12 dB clips at 1.0, 0 dB no wrapper\n";
}

// The path's SNR over time: the spec parser, the piecewise-linear profile, and the stage that scales
// the SIGNAL before fading and noise (the noise floor stays at snr_db); no stage without a profile.
void checkSnrProfile() {
    using ultra::ota_channel_core::SnrProfileChannelModel;
    using ultra::ota_channel_core::parseSnrProfileSpec;
    using ultra::ota_channel_core::snrProfileDbAt;

    const auto profile = parseSnrProfileSpec("0:20,1:0,2.5:10");
    assert(profile && profile->size() == 3);
    assert(!parseSnrProfileSpec(""));
    assert(!parseSnrProfileSpec("5:0,5:3"));  // times must increase
    assert(!parseSnrProfileSpec("-1:0"));
    assert(!parseSnrProfileSpec("0:abc"));
    assert(!parseSnrProfileSpec("0:90"));
    assert(!parseSnrProfileSpec("0"));
    assertNear(snrProfileDbAt(*profile, -1.0), 20.0f, 1e-6f);
    assertNear(snrProfileDbAt(*profile, 0.5), 10.0f, 1e-6f);
    assertNear(snrProfileDbAt(*profile, 1.75), 5.0f, 1e-6f);
    assertNear(snrProfileDbAt(*profile, 9.0), 10.0f, 1e-6f);

    RngRoot root(0x5A7u);
    ChannelConfig cfg;
    cfg.type = ChannelType::PASSTHROUGH;
    cfg.snr_db = 20.0f;  // the noise floor's level = the profile's maximum
    cfg.snr_profile = *profile;
    auto model = createChannelModel(cfg, root, "profile");
    assert(dynamic_cast<SnrProfileChannelModel*>(model.get()) != nullptr);

    const std::vector<float> level(3 * kSampleRate, 0.5f);
    std::vector<float> whole;
    model->process(level, 0, whole);
    assert(whole.size() == level.size());
    for (const double t : {0.0, 0.5, 1.0, 1.75, 2.9}) {
        const size_t i = static_cast<size_t>(t * kSampleRate);
        const double rel_db = static_cast<double>(snrProfileDbAt(*profile, t)) - 20.0;
        assertNear(whole[i], static_cast<float>(0.5 * std::pow(10.0, rel_db / 20.0)), 1e-6f);
    }

    // The channel sample index is the clock: any chunking gives the same output.
    auto chunk_model = createChannelModel(cfg, root, "profile");
    std::vector<float> chunked, part;
    for (size_t off = 0; off < level.size(); off += 1000) {
        const size_t n = std::min<size_t>(1000, level.size() - off);
        chunk_model->process(std::span<const float>(level.data() + off, n), off, part);
        chunked.insert(chunked.end(), part.begin(), part.end());
    }
    assert(chunked == whole);

    // Over AWGN the noise is the same with and without the profile: only the signal moves.
    ChannelConfig awgn = cfg;
    awgn.type = ChannelType::AWGN;
    awgn.snr_profile.clear();
    auto plain = createChannelModel(awgn, root, "noise");
    awgn.snr_profile = *profile;
    auto profiled = createChannelModel(awgn, root, "noise");
    const std::vector<float> silence(kSampleRate / 10, 0.0f);
    std::vector<float> noise_plain, noise_profiled;
    plain->process(silence, 0, noise_plain);
    profiled->process(silence, 0, noise_profiled);
    assert(noise_plain == noise_profiled);
    assert(varianceOf(noise_plain, meanOf(noise_plain)) > 0.0);

    cfg.snr_profile.clear();
    auto none = createChannelModel(cfg, root, "profile");
    assert(dynamic_cast<SnrProfileChannelModel*>(none.get()) == nullptr);
    std::cout << "snr_profile: parse, interpolation, signal-only scale, chunk-invariant, "
                 "no stage when empty\n";
}

int main() {
    checkStreamingCfoAcrossChunks();
    checkCfoStep();
    checkRxBandpassFilter();
    checkRxGain();
    checkSnrProfile();
    {
        PassthroughChannelModel model;
        const std::vector<float> input{0.0f, 1.0f, -0.5f, 0.25f};
        assertNear(model.process(input), input, 0.0f);
    }

    {
        RngRoot root(0xabcdefu);
        AWGNChannelModel a(15.0f, root.childSeed("awgn"));
        AWGNChannelModel b(15.0f, root.childSeed("awgn"));
        const std::vector<float> zeros(16, 0.0f);
        assertNear(a.process(zeros), b.process(zeros), 0.0f);
    }

    checkRepeat(ChannelType::AWGN);
    checkRepeat(ChannelType::GOOD);
    checkRepeat(ChannelType::MODERATE);
    checkRepeat(ChannelType::POOR);

    checkDelaySpread(ChannelType::GOOD, 24);
    checkDelaySpread(ChannelType::MODERATE, 48);
    checkDelaySpread(ChannelType::POOR, 96);

    checkAwgnStatisticsAndSpectrum();
    checkWattersonNoiseAndFading();
    checkWattersonLatency();
    checkSimulatedChannelDeliversFadedTail();
    checkRealHfLoopScaling();
    checkCfoInjectionPreservesBandEdgeTone();

    const auto awgn = runModel(ChannelType::AWGN, 0x1234u);
    const std::vector<float> expected_awgn{
        -0.014517599f, 0.017606046f, -0.134695336f, 0.469496787f,
        -0.440251589f, 0.006981332f, 0.318243772f, -0.168747187f};
    assertNear(awgn, expected_awgn, 1.0e-6f);

    std::cout << "channel core models deterministic\n";
    return 0;
}
