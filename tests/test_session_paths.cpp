// OTASim per-path channel (SessionConfig::pathConfig, SessionContext::renderReceiveLocked):
// every (sender, receiver) pair is its own path - its own fading realisation, frequency offset
// (dial(i) - dial(j)) and clock offset - and a receiver adds its noise floor once.
//
//  1. A two-station session hears exactly what the per-receiver model gave it: the per-station dial
//     / clock / profile maps the gate now passes reproduce the per-receiver maps bit for bit, and so
//     does the single chain createChannelModel builds (the pre-2026-12-07 receiver) - AWGN with PA,
//     level and clock offset, Good with a dial offset, Moderate with a dial profile, Poor with an IF
//     filter, VOX and an SNR profile.
//  2. A listen-only third station changes nothing the two stations hear (bit for bit), and never
//     transmits.
//  3. The listener hears each station at its own dial offset (dial(i) - dial(listener)).
//  4. Its two paths fade independently (one fading process for the sum would correlate them).
//  5. It hears one noise floor, not one per path.
#include "ota_channel_core/session_context.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace ultra::ota_channel_core;

namespace {

int g_fail = 0;
void check(bool ok, const std::string& what) {
    std::printf("%s: %s\n", ok ? "ok  " : "FAIL", what.c_str());
    if (!ok) ++g_fail;
}

constexpr double kFs = 48000.0;
constexpr double kPi = 3.14159265358979323846;

// Band-limited bursts, the two stations taking turns (half-duplex): `which` 0 starts at 1 s, 1 after
// the other's first burst.
std::vector<float> turnAudio(int which, size_t total) {
    std::vector<float> out(total, 0.0f);
    std::mt19937 rng(7u + static_cast<uint32_t>(which) * 101u);
    std::uniform_real_distribution<float> f(300.f, 2700.f), ph(0.f, 6.2831853f);
    const size_t burst = 48000 * 3, gap = 48000 / 2;
    size_t t = which == 0 ? 48000 : 48000 + burst + gap;
    while (t + burst < total) {
        float fr[12], p[12];
        for (int k = 0; k < 12; ++k) {
            fr[k] = f(rng);
            p[k] = ph(rng);
        }
        for (size_t i = 0; i < burst; ++i) {
            float s = 0.f;
            for (int k = 0; k < 12; ++k) {
                s += std::sin(p[k] + 6.2831853f * fr[k] * static_cast<float>(i) / 48000.f);
            }
            out[t + i] = 0.09f * s;
        }
        t += 2 * (burst + gap);
    }
    return out;
}

std::vector<float> tone(size_t total, double hz, size_t from, size_t to, float amp = 0.3f) {
    std::vector<float> out(total, 0.0f);
    for (size_t i = from; i < to && i < total; ++i) {
        out[i] = amp * static_cast<float>(std::sin(2.0 * kPi * hz * static_cast<double>(i) / kFs));
    }
    return out;
}

struct Heard {
    std::vector<float> alpha, bravo, monitor;
    bool listener_tx_refused = false;
};

// Drive a session tick by tick (the wall-clock lobby: enqueueTransmit + advanceSessionClock).
Heard run(SessionConfig c, const std::vector<float>& a, const std::vector<float>& b,
          bool listener) {
    c.session_id = "lobby";
    c.display_name = "Lobby";
    c.station_cap = 16;
    SessionContext s(c);
    s.registerStation("ALPHA");
    s.registerStation("BRAVO");
    Heard h;
    if (listener) {
        s.registerListener("MONITOR");
        h.listener_tx_refused = s.isListenOnly("MONITOR") &&
                                !s.enqueueTransmit("MONITOR", std::vector<float>(480, 0.5f)) &&
                                !s.submitTransmit("MONITOR", 0, std::vector<float>(480, 0.5f));
    }
    const size_t tick = s.sessionTickSamples();
    for (size_t t = 0; t + tick <= a.size(); t += tick) {
        s.enqueueTransmit("ALPHA", std::vector<float>(a.begin() + static_cast<long>(t),
                                                      a.begin() + static_cast<long>(t + tick)));
        s.enqueueTransmit("BRAVO", std::vector<float>(b.begin() + static_cast<long>(t),
                                                      b.begin() + static_cast<long>(t + tick)));
        s.advanceSessionClock();
        for (auto& blk : s.drainReceiveOutbox()) {
            auto& dst = blk.station_id == "ALPHA"   ? h.alpha
                        : blk.station_id == "BRAVO" ? h.bravo
                                                    : h.monitor;
            dst.insert(dst.end(), blk.samples.begin(), blk.samples.end());
        }
    }
    return h;
}

bool identical(const std::vector<float>& x, const std::vector<float>& y) {
    if (x.size() != y.size() || x.empty()) return false;
    for (size_t i = 0; i < x.size(); ++i) {
        if (!(x[i] == y[i])) return false;
    }
    return true;
}

// Strongest frequency in [lo, hi] Hz over x[from, from + n) (Goertzel scan, 0.25 Hz steps).
double peakHz(const std::vector<float>& x, size_t from, size_t n, double lo, double hi) {
    double best_hz = lo, best = -1.0;
    for (double f = lo; f <= hi; f += 0.25) {
        std::complex<double> acc(0.0, 0.0);
        for (size_t i = 0; i < n; ++i) {
            const double w = 0.5 - 0.5 * std::cos(2.0 * kPi * static_cast<double>(i) / (n - 1));
            acc += w * x[from + i] * std::polar(1.0, -2.0 * kPi * f * static_cast<double>(i) / kFs);
        }
        if (std::abs(acc) > best) {
            best = std::abs(acc);
            best_hz = f;
        }
    }
    return best_hz;
}

// Magnitude at `hz` over consecutive windows of `win` samples.
std::vector<double> envelope(const std::vector<float>& x, double hz, size_t from, size_t to,
                             size_t win) {
    std::vector<double> env;
    for (size_t t = from; t + win <= to && t + win <= x.size(); t += win) {
        std::complex<double> acc(0.0, 0.0);
        for (size_t i = 0; i < win; ++i) {
            const double w = 0.5 - 0.5 * std::cos(2.0 * kPi * static_cast<double>(i) / (win - 1));
            acc += w * x[t + i] *
                   std::polar(1.0, -2.0 * kPi * hz * static_cast<double>(t + i) / kFs);
        }
        env.push_back(std::abs(acc));
    }
    return env;
}

double correlation(const std::vector<double>& x, const std::vector<double>& y) {
    const size_t n = std::min(x.size(), y.size());
    double mx = 0, my = 0;
    for (size_t i = 0; i < n; ++i) {
        mx += x[i];
        my += y[i];
    }
    mx /= n;
    my /= n;
    double sxy = 0, sxx = 0, syy = 0;
    for (size_t i = 0; i < n; ++i) {
        sxy += (x[i] - mx) * (y[i] - my);
        sxx += (x[i] - mx) * (x[i] - mx);
        syy += (y[i] - my) * (y[i] - my);
    }
    return sxy / std::sqrt(sxx * syy);
}

double rms(const std::vector<float>& x, size_t from, size_t to) {
    double s = 0;
    for (size_t i = from; i < to; ++i) s += static_cast<double>(x[i]) * x[i];
    return std::sqrt(s / static_cast<double>(to - from));
}

}  // namespace

int main() {
    const size_t total = 48000 * 12;
    const auto a = turnAudio(0, total);
    const auto b = turnAudio(1, total);

    // 1 + 2: per-receiver maps == per-station maps == the single chain, and a listener changes
    // nothing the two stations hear.
    struct Case {
        const char* name;
        ChannelType type;
        float snr_db;
        bool clock, pa, gain, profile, if_vox;
    };
    const Case cases[] = {
        {"AWGN 10 dB, PA, -20 dB level, +-50 ppm", ChannelType::AWGN, 10.f, true, true, true, false, false},
        {"Good 10 dB, 7.3 Hz", ChannelType::GOOD, 10.f, true, false, false, false, false},
        {"Moderate 15 dB, dial profile", ChannelType::MODERATE, 15.f, false, false, false, true, false},
        {"Poor 15 dB, 500 Hz IF, VOX, SNR profile", ChannelType::POOR, 15.f, false, false, false, false, true},
    };
    for (const auto& k : cases) {
        SessionConfig base;
        base.default_channel_model = k.type;
        base.default_snr_db = k.snr_db;
        base.seed = 42;
        base.tx_pa.enabled = k.pa;
        if (k.gain) base.rx_gain_db = -20.f;
        if (k.profile) base.cfo_profile = {{0.0, 7.3f}, {6.0, 7.3f}, {6.001, -20.0f}};
        if (k.if_vox) {
            base.rx_filter_low_hz = 1250.f;
            base.rx_filter_high_hz = 1750.f;
            base.vox_attack_ms = 30.f;
            base.vox_hang_ms = 300.f;
            base.snr_profile = {{0.0, 15.f}, {5.0, 0.f}, {10.0, 15.f}};
        }
        SessionConfig legacy = base;  // the per-receiver maps (gate before 2026-12-07)
        legacy.rx_cfo_hz = {{"BRAVO", 7.3f}, {"ALPHA", -7.3f}};
        if (k.profile) legacy.rx_cfo_profile_scale = {{"BRAVO", 1.0f}, {"ALPHA", -1.0f}};
        if (k.clock) legacy.rx_clock_ppm = {{"ALPHA", 50.0f}, {"BRAVO", -50.0f}};
        SessionConfig dial = base;  // each radio's own dial and clock (the gate's mapping)
        if (k.profile) {
            dial.dial_hz = {{"ALPHA", 0.0f}, {"BRAVO", 0.0f}};
            dial.dial_profile_scale = {{"ALPHA", 0.5f}, {"BRAVO", -0.5f}};
        } else {
            dial.dial_hz = {{"ALPHA", std::stof("3.6499999999999999")},
                            {"BRAVO", std::stof("-3.6499999999999999")}};
        }
        if (k.clock) dial.clock_ppm = {{"ALPHA", -25.0f}, {"BRAVO", 25.0f}};
        SessionConfig with_listener = dial;
        with_listener.dial_hz["MONITOR"] = 4.1f;

        const Heard h_legacy = run(legacy, a, b, false);
        const Heard h_dial = run(dial, a, b, false);
        const Heard h_listen = run(with_listener, a, b, true);
        check(identical(h_legacy.alpha, h_dial.alpha) && identical(h_legacy.bravo, h_dial.bravo),
              std::string(k.name) + ": per-station dials/clocks == per-receiver maps, bit for bit");
        check(identical(h_legacy.alpha, h_listen.alpha) &&
                  identical(h_legacy.bravo, h_listen.bravo),
              std::string(k.name) + ": a listen-only third station changes nothing they hear");
        check(h_listen.listener_tx_refused && h_listen.monitor.size() == h_listen.alpha.size(),
              std::string(k.name) + ": the listener hears the session and cannot transmit");

        if (!k.if_vox) {
            // The single per-receiver chain (createChannelModel, what every receiver ran before
            // the per-path model), fed BRAVO's input: ALPHA's audio, channel time from the first
            // transmitted sample. Half-duplex blanking off (it is the session's, not the chain's).
            SessionConfig full = legacy;
            full.half_duplex_radios = false;
            full.session_id = "lobby";
            const Heard h_full = run(full, a, b, false);
            auto chain = createChannelModel(full.channelConfigFor("BRAVO"), RngRoot(full.seed),
                                            "lobby:channel:rx:BRAVO");
            std::vector<float> ref, out;
            const size_t tick = 480;
            size_t epoch = SIZE_MAX;
            for (size_t t = 0; t + tick <= total; t += tick) {
                std::vector<float> in(a.begin() + static_cast<long>(t),
                                      a.begin() + static_cast<long>(t + tick));
                if (epoch == SIZE_MAX) {
                    for (size_t i = 0; i < tick; ++i) {
                        if (a[t + i] != 0.0f || b[t + i] != 0.0f) {
                            epoch = t;
                            break;
                        }
                    }
                }
                const uint64_t idx = epoch != SIZE_MAX && t >= epoch ? t - epoch : t;
                chain->process(in, idx, out);
                ref.insert(ref.end(), out.begin(), out.end());
            }
            check(identical(ref, h_full.bravo),
                  std::string(k.name) + ": one sender = the single per-receiver chain, bit for bit");
        }
    }

    // 3: each sender at its own dial offset. ALPHA +5 Hz, BRAVO -5 Hz, the listener +20 Hz: BRAVO
    // hears ALPHA's 1000 Hz tone at 1010, ALPHA hears BRAVO's at 990, the listener hears them at
    // 985 and 975 Hz.
    {
        SessionConfig c;
        c.default_channel_model = ChannelType::PASSTHROUGH;
        c.seed = 5;
        c.half_duplex_radios = false;
        c.dial_hz = {{"ALPHA", 5.0f}, {"BRAVO", -5.0f}, {"MONITOR", 20.0f}};
        const size_t n = 48000 * 8;
        const auto ta = tone(n, 1000.0, 48000, 48000 * 3);
        const auto tb = tone(n, 1000.0, 48000 * 4, 48000 * 6);
        const Heard h = run(c, ta, tb, true);
        const size_t w = 48000;  // a 1 s window inside each tone (past the shift's 43 ms delay)
        const double bravo_hears_a = peakHz(h.bravo, 48000 + 9600, w, 960, 1040);
        const double alpha_hears_b = peakHz(h.alpha, 48000 * 4 + 9600, w, 960, 1040);
        const double mon_hears_a = peakHz(h.monitor, 48000 + 9600, w, 960, 1040);
        const double mon_hears_b = peakHz(h.monitor, 48000 * 4 + 9600, w, 960, 1040);
        char buf[200];
        std::snprintf(buf, sizeof(buf),
                      "dials A +5 B -5 M +20: B hears A at %.2f (1010), A hears B at %.2f (990), "
                      "M hears A at %.2f (985), B at %.2f (975)",
                      bravo_hears_a, alpha_hears_b, mon_hears_a, mon_hears_b);
        check(std::abs(bravo_hears_a - 1010.0) <= 0.5 && std::abs(alpha_hears_b - 990.0) <= 0.5 &&
                  std::abs(mon_hears_a - 985.0) <= 0.5 && std::abs(mon_hears_b - 975.0) <= 0.5,
              buf);
    }

    // 4: the listener's two paths fade independently. ITU Moderate (1 ms, 0.5 Hz), 60 dB, ALPHA
    // sends 1000 Hz and BRAVO 1020 Hz at once (20 Hz apart: one channel would give the two tones
    // the same fade, correlation ~0.99 at 1 ms). Control: one sender's two tones through its one
    // path to the listener.
    {
        SessionConfig c;
        c.default_channel_model = ChannelType::MODERATE;
        c.default_snr_db = 60.f;
        c.seed = 11;
        c.half_duplex_radios = false;
        c.dial_hz = {{"ALPHA", 0.0f}, {"BRAVO", 0.0f}, {"MONITOR", 0.0f}};
        const size_t n = 48000 * 60;
        const auto ta = tone(n, 1000.0, 0, n, 0.2f);
        const auto tb = tone(n, 1020.0, 0, n, 0.2f);
        const Heard h = run(c, ta, tb, true);
        const auto env_a = envelope(h.monitor, 1000.0, 48000, n, 24000);
        const auto env_b = envelope(h.monitor, 1020.0, 48000, n, 24000);
        const double rho_paths = correlation(env_a, env_b);
        const auto tab = [&] {
            std::vector<float> x = ta;
            const auto t2 = tone(n, 1020.0, 0, n, 0.2f);
            for (size_t i = 0; i < n; ++i) x[i] += t2[i];
            return x;
        }();
        const Heard h1 = run(c, tab, std::vector<float>(n, 0.0f), true);
        const double rho_one_path = correlation(envelope(h1.monitor, 1000.0, 48000, n, 24000),
                                                envelope(h1.monitor, 1020.0, 48000, n, 24000));
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "fades: listener's paths from A and B rho %.2f (independent, < 0.5); one "
                      "sender's two tones on one path rho %.2f (> 0.8)",
                      rho_paths, rho_one_path);
        check(std::abs(rho_paths) < 0.5 && rho_one_path > 0.8, buf);
    }

    // 5: one noise floor. AWGN 20 dB: after both stations transmitted (each has a path to the
    // listener), the listener's silence carries the noise a station's does (the station hears one
    // path). Both receivers hear their noise through a frequency shift (every offset here is
    // non-zero), so the two floors are the same law; a noise per path would read x1.41.
    {
        SessionConfig c;
        c.default_channel_model = ChannelType::AWGN;
        c.default_snr_db = 20.f;
        c.seed = 3;
        c.dial_hz = {{"ALPHA", 1.0f}, {"BRAVO", -1.0f}, {"MONITOR", 4.1f}};
        const size_t n = 48000 * 8;
        const auto ta = tone(n, 1000.0, 48000, 48000 * 2);
        const auto tb = tone(n, 1500.0, 48000 * 3, 48000 * 4);
        const Heard h = run(c, ta, tb, true);
        const double mon = rms(h.monitor, 48000 * 5, 48000 * 8);
        const double sta = rms(h.alpha, 48000 * 5, 48000 * 8);
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "noise once: listener %.5f, station %.5f, ratio %.3f (per path would be 1.41)",
                      mon, sta, mon / sta);
        check(sta > 0.0 && std::abs(mon / sta - 1.0) < 0.03, buf);
    }

    // 6. A sender's level (tx_level_db): ALPHA at -10 dB arrives 10 dB weaker at BRAVO and at the
    //    listener; BRAVO's own transmissions are untouched.
    {
        SessionConfig c;
        c.default_channel_model = ChannelType::AWGN;
        c.default_snr_db = 60.f;
        c.seed = 5;
        c.dial_hz = {{"ALPHA", 0.0f}, {"BRAVO", 0.0f}, {"MONITOR", 0.0f}};
        const size_t n = 48000 * 8;
        const auto ta = tone(n, 1000.0, 48000, 48000 * 2);
        const auto tb = tone(n, 1500.0, 48000 * 3, 48000 * 4);
        const Heard ref = run(c, ta, tb, true);
        c.tx_level_db = {{"ALPHA", -10.0f}};
        const Heard low = run(c, ta, tb, true);
        const double at_bravo = 20.0 * std::log10(rms(low.bravo, 48000 + 4800, 48000 * 2) /
                                                  rms(ref.bravo, 48000 + 4800, 48000 * 2));
        const double at_mon = 20.0 * std::log10(rms(low.monitor, 48000 + 4800, 48000 * 2) /
                                                rms(ref.monitor, 48000 + 4800, 48000 * 2));
        const double bravo_tx = 20.0 * std::log10(rms(low.alpha, 48000 * 3 + 4800, 48000 * 4) /
                                                  rms(ref.alpha, 48000 * 3 + 4800, 48000 * 4));
        char buf[200];
        std::snprintf(buf, sizeof(buf),
                      "ALPHA at -10 dB: BRAVO hears it %+.2f dB, the listener %+.2f dB; ALPHA hears BRAVO %+.2f dB",
                      at_bravo, at_mon, bravo_tx);
        check(std::abs(at_bravo + 10.0) < 0.1 && std::abs(at_mon + 10.0) < 0.1 && std::abs(bravo_tx) < 0.1,
              buf);
        const ChannelConfig p = c.pathConfig("ALPHA", "BRAVO");
        check(p.snr_profile.size() == 1 && p.snr_profile[0].snr_db == 50.f &&
                  c.pathConfig("BRAVO", "ALPHA").snr_profile.empty(),
              "the level rides the sender's paths as a constant SNR profile, no other path");
    }

    if (g_fail == 0) {
        std::printf("PASS: session paths\n");
        return 0;
    }
    std::printf("%d FAILURE(S)\n", g_fail);
    return 1;
}
