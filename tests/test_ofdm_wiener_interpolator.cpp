#include "../src/ofdm/pilot_pattern.hpp"
#include "../src/ofdm/wiener_interpolator.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
#include <utility>
#include <algorithm>

using namespace ultra;

namespace {

int tests_passed = 0;
int tests_failed = 0;

#define TEST(name) \
    std::cout << "Testing " << name << "... "; \
    try

#define PASS() \
    std::cout << "PASS\n"; \
    ++tests_passed

#define FAIL(msg) \
    std::cout << "FAIL: " << msg << "\n"; \
    ++tests_failed

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

ModemConfig makeConfig() {
    ModemConfig cfg;
    cfg.modulation = Modulation::QAM16;
    cfg.code_rate = CodeRate::R1_4;
    cfg.num_carriers = 59;
    cfg.fft_size = 1024;
    cfg.sample_rate = 48000;
    cfg.use_pilots = true;
    cfg.pilot_spacing = 5;
    cfg.scattered_pilots = true;
    return cfg;
}

Complex knownChannel(size_t symbol, size_t logical, size_t carriers) {
    const float x = 2.0f * ofdm_wiener::kPi *
                    static_cast<float>(logical) /
                    static_cast<float>(carriers);
    const Complex freq(1.0f + 0.20f * std::cos(x),
                       0.16f * std::sin(x));
    const float phase = 0.015f * static_cast<float>(symbol);
    const Complex time(std::cos(phase), std::sin(phase));
    return time * freq;
}

void test_scattered_2d_wiener_recovers_smooth_channel() {
    TEST("scattered-pilot separable Wiener recovers a known smooth channel") {
        const ModemConfig cfg = makeConfig();
        const size_t target_symbol = 9;
        const float symbol_period_s =
            static_cast<float>(cfg.getSymbolDuration()) /
            static_cast<float>(cfg.sample_rate);
        const float carrier_spacing_hz =
            static_cast<float>(cfg.sample_rate) /
            static_cast<float>(cfg.fft_size);

        std::vector<std::vector<ofdm_wiener::Observation1D>> histories(cfg.num_carriers);
        for (size_t s = 0; s <= target_symbol; ++s) {
            std::vector<int> all_fft, data_fft, pilot_fft;
            std::vector<size_t> data_logical, pilot_logical;
            std::vector<bool> is_pilot;
            std::vector<Complex> pilot_sequence;
            ofdm_pilots::buildCarrierPattern(cfg, s, all_fft, data_fft, pilot_fft,
                                             data_logical, pilot_logical,
                                             is_pilot, pilot_sequence);
            for (size_t logical : pilot_logical) {
                histories[logical].push_back(ofdm_wiener::Observation1D{
                    static_cast<float>(s),
                    knownChannel(s, logical, cfg.num_carriers),
                    0.001f});
            }
        }

        std::vector<ofdm_wiener::Observation1D> freq_obs;
        freq_obs.reserve(cfg.num_carriers);
        for (size_t logical = 0; logical < cfg.num_carriers; ++logical) {
            const auto time_est = ofdm_wiener::estimate1D(
                histories[logical],
                static_cast<float>(target_symbol),
                4,
                [&](float delta_symbols) {
                    return ofdm_wiener::timeCorrelation(
                        delta_symbols, symbol_period_s, 0.5f);
                });
            require(time_est.valid, "missing time-domain Wiener estimate");
            freq_obs.push_back(ofdm_wiener::Observation1D{
                static_cast<float>(logical),
                time_est.value,
                std::max(time_est.error_var, 0.001f)});
        }

        double mse = 0.0;
        size_t count = 0;
        for (size_t logical = 0; logical < cfg.num_carriers; ++logical) {
            const auto freq_est = ofdm_wiener::estimate1D(
                freq_obs,
                static_cast<float>(logical),
                16,
                [&](float delta_logical) {
                    return ofdm_wiener::frequencyCorrelation(
                        delta_logical, carrier_spacing_hz, 1.0e-3f);
                });
            require(freq_est.valid, "missing frequency-domain Wiener estimate");
            const Complex err =
                freq_est.value - knownChannel(target_symbol, logical, cfg.num_carriers);
            mse += std::norm(err);
            ++count;
        }

        const double rms = std::sqrt(mse / static_cast<double>(count));
        require(rms < 0.08, "known-channel RMS error exceeded tolerance");
        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

}  // namespace

// The ROBUST frequency prior (2026-12-03). The frequency step smooths each carrier's estimate across
// its nearest carriers (kWienerMaxFreqObs = 16 in channel_equalizer_pilot.cpp) under a uniform
// delay-profile prior: correlation sinc(pi df tau). ITU-R F.1487 channels are TWO equal paths tau
// apart (Moderate 1 ms, Poor 2 ms): their frequency correlation is cos(pi df tau), which falls faster
// than the uniform model of the same tau (at 200 Hz and 1 ms: 0.81 against 0.94). A prior narrower
// than the channel smooths across a channel that moves - a bias no noise averaging recovers - while a
// wider one only loses some averaging. Measured (measure_ack_fer, 100 frames a point): a 2 ms prior
// took wideband Poor 15 dB QPSK R1/2 from 46 to 89 decoded frames and 500 Hz Moderate 22 dB 16QAM R3/4
// from 78 to 92, AWGN unchanged.
double smoothingMse(float carrier_spacing_hz, size_t carriers, float path_delay_s, float prior_delay_s,
                    float noise_var, uint32_t seed) {
    uint32_t state = seed * 2654435761u + 12345u;
    auto uni = [&]() {
        state = state * 1664525u + 1013904223u;
        return static_cast<float>(state >> 8) / static_cast<float>(1u << 24);
    };
    auto gauss = [&]() {
        const float u1 = std::max(uni(), 1e-7f), u2 = uni();
        return std::sqrt(-2.0f * std::log(u1)) * std::cos(2.0f * ofdm_wiener::kPi * u2);
    };
    double err = 0.0;
    size_t n = 0;
    for (int trial = 0; trial < 200; ++trial) {
        // Two equal-power paths (the Watterson ITU model), random phases; unit mean power.
        const float p0 = 2.0f * ofdm_wiener::kPi * uni(), p1 = 2.0f * ofdm_wiener::kPi * uni();
        std::vector<Complex> h(carriers), y(carriers);
        for (size_t k = 0; k < carriers; ++k) {
            const float f = static_cast<float>(k) * carrier_spacing_hz;
            const float ph1 = p1 - 2.0f * ofdm_wiener::kPi * f * path_delay_s;
            h[k] = (Complex(std::cos(p0), std::sin(p0)) + Complex(std::cos(ph1), std::sin(ph1))) /
                   std::sqrt(2.0f);
            const float sd = std::sqrt(noise_var / 2.0f);
            y[k] = h[k] + Complex(sd * gauss(), sd * gauss());
        }
        std::vector<ofdm_wiener::Observation1D> obs;
        for (size_t k = 0; k < carriers; ++k) {
            obs.push_back(ofdm_wiener::Observation1D{static_cast<float>(k), y[k], noise_var});
        }
        for (size_t k = 0; k < carriers; ++k) {
            const auto e = ofdm_wiener::estimate1D(obs, static_cast<float>(k), 16, [&](float d) {
                return ofdm_wiener::frequencyCorrelation(d, carrier_spacing_hz, prior_delay_s);
            });
            err += std::norm(e.value - h[k]);
            ++n;
        }
    }
    return err / static_cast<double>(n);
}

void test_robust_frequency_prior_matches_itu_two_path_channels() {
    TEST("2 ms frequency prior on ITU two-path channels") {
        constexpr float kNoise = 0.05f;  // 13 dB per-observation SNR
        for (const auto& geo : {std::pair<float, size_t>{46.875f, 59}, std::pair<float, size_t>{23.4375f, 21}}) {
            const float df = geo.first;
            const size_t nc = geo.second;
            const double poor_1 = smoothingMse(df, nc, 2.0e-3f, 1.0e-3f, kNoise, 1);
            const double poor_2 = smoothingMse(df, nc, 2.0e-3f, 2.0e-3f, kNoise, 1);
            const double mod_1 = smoothingMse(df, nc, 1.0e-3f, 1.0e-3f, kNoise, 2);
            const double mod_2 = smoothingMse(df, nc, 1.0e-3f, 2.0e-3f, kNoise, 2);
            const double flat_1 = smoothingMse(df, nc, 0.0f, 1.0e-3f, kNoise, 3);
            const double flat_2 = smoothingMse(df, nc, 0.0f, 2.0e-3f, kNoise, 3);
            const double good_05 = smoothingMse(df, nc, 0.5e-3f, 0.5e-3f, kNoise, 4);
            const double good_1 = smoothingMse(df, nc, 0.5e-3f, 1.0e-3f, kNoise, 4);
            const double good_2 = smoothingMse(df, nc, 0.5e-3f, 2.0e-3f, kNoise, 4);
            std::cout << "\n  spacing " << df << " Hz: ITU Good (0.5 ms paths) MSE prior 0.5 / 1 / 2 ms "
                      << good_05 << " / " << good_1 << " / " << good_2;
            // A two-path channel tau apart decorrelates like a uniform profile ~sqrt(3) tau wide (equal
            // curvature of cos(pi f tau) and sinc(pi f T) at f = 0): ITU Good is served by ~1 ms, not 0.5.
            require(good_1 <= good_05, "ITU Good's 0.5 ms paths want a ~1 ms uniform prior, not 0.5 ms");
            std::cout << "\n  spacing " << df << " Hz: MSE prior 1 ms / 2 ms - Poor " << poor_1 << " / "
                      << poor_2 << ", Moderate " << mod_1 << " / " << mod_2 << ", flat " << flat_1
                      << " / " << flat_2;
            require(poor_2 < poor_1, "the 2 ms prior estimates an ITU Poor channel better");
            require(mod_2 <= mod_1 * 1.05, "the 2 ms prior costs nothing on ITU Moderate");
            require(flat_2 <= flat_1 * 1.6 && flat_2 < kNoise,
                    "on a flat channel the wider prior only gives up some averaging");
        }
        std::cout << "\n";
        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

int main() {
    test_scattered_2d_wiener_recovers_smooth_channel();
    test_robust_frequency_prior_matches_itu_two_path_channels();

    std::cout << "Passed: " << tests_passed << "\n";
    std::cout << "Failed: " << tests_failed << "\n";
    return tests_failed == 0 ? 0 : 1;
}
