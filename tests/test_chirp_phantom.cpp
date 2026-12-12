// INV-CFO-PHANTOM-001: the dual-chirp multipath CFO phantom bound is computed from the chirp itself
// (sync/chirp_phantom.hpp). Pinned against two independent references:
//   1. a numpy simulation of the production chirps (10 ms raised-cosine ramps) over two-path
//      channels (scratchpad peak_wander2.py / per_tau.py, 2026-12-12): worst per-delay peak spread
//      over gain ratio and phase at tau <= 2 ms -> wideband 4.90, 500 Hz OFDM chirp 1.40, 500 Hz
//      MC-DPSK chirp 0.69 Hz;
//   2. the production detector: ChirpSync::detectDualChirp on a noiseless two-path dual chirp whose
//      dominant path switches between the up and the down chirp, at zero CFO - every reading it
//      returns is a phantom, and none may exceed the bound.
// And the geometry: the bound is never below tau / (2 kappa) (a channel whose first path dominates
// one chirp and whose second dominates the other moves the peak by tau), grows with the delay, and
// the production waveforms' chirps are the ones measured.

#include "sync/chirp_phantom.hpp"
#include "sync/chirp_sync.hpp"
#include "psk/multi_carrier_dpsk_config.hpp"
#include "waveform/ofdm_chirp_waveform.hpp"
#include "ultra/band_plan.hpp"
#include "ultra/types.hpp"

#include <cmath>
#include <complex>
#include <cstdio>
#include <string>
#include <vector>

using namespace ultra;

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what);
    if (!ok) ++failures;
}

double kappaOf(const sync::ChirpConfig& c) {
    return c.sample_rate * (c.duration_ms / 1000.0) / std::abs(c.f_end - c.f_start);
}

// The analytic chirp (cos + j sin) of a template pair.
std::vector<std::complex<double>> analytic(const Samples& s, const Samples& c) {
    std::vector<std::complex<double>> a(s.size());
    for (size_t i = 0; i < s.size(); ++i) a[i] = {c[i], s[i]};
    return a;
}

// A noiseless dual chirp [lead][up][gap][down][gap][tail] at zero CFO through a two-path channel:
// path 2 delayed tau samples, gain/phase (g_up, phi_up) during the up chirp and (g_down, phi_down)
// during the down chirp (a fade between them). Real passband, as the receiver hears it.
Samples twoPathDualChirp(const sync::ChirpSync& cs, const Samples& down_sin, const Samples& down_cos,
                         int tau, double g_up, double phi_up, double g_down, double phi_down) {
    const auto& cfg = cs.getConfig();
    const auto up = analytic(cs.upTemplateSin(), cs.upTemplateCos());
    const auto dn = analytic(down_sin, down_cos);
    const size_t n = up.size();
    const size_t gap = static_cast<size_t>(cfg.sample_rate * cfg.gap_ms / 1000.0f);
    const size_t lead = 4800;
    Samples out(lead + 2 * n + 2 * gap + static_cast<size_t>(tau) + 9600, 0.0f);
    auto add = [&](const std::vector<std::complex<double>>& x, size_t at, double g, double phi) {
        const std::complex<double> a = std::polar(g, phi);
        for (size_t i = 0; i < n; ++i) {
            out[at + i] += static_cast<float>(std::imag(x[i]));
            out[at + static_cast<size_t>(tau) + i] += static_cast<float>(std::imag(a * x[i]));
        }
    };
    add(up, lead, g_up, phi_up);
    add(dn, lead + n + gap, g_down, phi_down);
    return out;
}

}  // namespace

// No argument: the bound and its geometry (fast; runs under the sanitizers). --detector: the production
// detector cross-check alone, 1728 dual-chirp detections (15 s Release, past the sanitizer job's 20 min
// under ASan/UBSan Debug: CTest ChirpPhantomDetector, label "slow", which that job leaves out and the
// Release test jobs run in full).
int main(int argc, char** argv) {
    const bool detector = argc > 1 && std::string(argv[1]) == "--detector";
    const sync::ChirpConfig wide = OFDMChirpWaveform::chirpConfigFor(presets::balanced());
    const sync::ChirpConfig narrow_ofdm = OFDMChirpWaveform::chirpConfigFor(presets::narrowbandOFDM());
    const sync::ChirpConfig narrow_mc = mc_dpsk_presets::narrowband().getChirpConfig();

    // The production geometries are the ones the references measured.
    check(wide.f_start == band_plan::kWideChirp.low_hz && wide.f_end == band_plan::kWideChirp.high_hz &&
              wide.duration_ms == 500.0f && wide.edge_ramp_ms == 10.0f,
          "the wideband OFDM chirp: 300 -> 2700 Hz in 500 ms, 10 ms ramps");
    check(narrow_ofdm.f_start == band_plan::kNarrowChirp.low_hz &&
              narrow_ofdm.f_end == band_plan::kNarrowChirp.high_hz && narrow_ofdm.duration_ms == 500.0f,
          "the 500 Hz OFDM chirp: 1250 -> 1750 Hz in 500 ms");
    check(narrow_mc.f_start == band_plan::kNarrowChirp.low_hz &&
              narrow_mc.f_end == band_plan::kNarrowChirp.high_hz && narrow_mc.duration_ms == 1000.0f,
          "the 500 Hz MC-DPSK chirp: 1250 -> 1750 Hz in 1 s");

    struct Case {
        const char* name;
        sync::ChirpConfig cfg;
        double expected_hz;  // the numpy reference
    };
    const Case cases[] = {{"wideband", wide, 4.90}, {"500 Hz OFDM", narrow_ofdm, 1.40},
                          {"500 Hz MC-DPSK", narrow_mc, 0.69}};
    char m[256];
    for (const auto& c : cases) {
        if (detector) break;
        const double kappa = kappaOf(c.cfg);
        const double b = sync::chirpPhantomBoundHz(c.cfg);
        const double tau_only = sync::kDesignMaxDelaySpreadS * c.cfg.sample_rate / (2.0 * kappa);
        std::snprintf(m, sizeof(m), "%s: bound %.3f Hz, the reference %.2f (+-1 sample / 2 kappa = %.3f); tau / (2 kappa) %.2f",
                      c.name, b, c.expected_hz, 1.0 / (2.0 * kappa), tau_only);
        check(std::abs(b - c.expected_hz) <= 1.0 / (2.0 * kappa) + 0.005, m);
        std::snprintf(m, sizeof(m), "%s: the bound is never below tau / (2 kappa)", c.name);
        check(b >= tau_only - 1e-9, m);
        const double b1 = sync::chirpPhantomBoundHz(c.cfg, 1.0e-3);
        const double b4 = sync::chirpPhantomBoundHz(c.cfg, 4.0e-3);
        std::snprintf(m, sizeof(m), "%s: grows with the delay (1 ms %.3f <= 2 ms %.3f <= 4 ms %.3f)",
                      c.name, b1, b, b4);
        check(b1 <= b + 1e-12 && b <= b4 + 1e-12, m);
    }
    if (!detector) {
    check(std::abs(sync::widebandChirpPhantomBoundHz() - sync::chirpPhantomBoundHz(sync::ChirpConfig{})) < 1e-6 &&
              std::abs(sync::chirpPhantomBoundHz(sync::ChirpConfig{}) - sync::chirpPhantomBoundHz(wide)) < 1e-9,
          "the wideband default is the OFDM wideband chirp's bound");
    sync::ChirpConfig flat = wide;
    flat.f_end = flat.f_start;
    check(sync::chirpPhantomBoundHz(flat) == 0.0, "a chirp with no sweep measures no CFO: bound 0");
    return failures == 0 ? 0 : 1;
    }

    // The production detector at zero CFO: every reading is a phantom. Two paths the design delay
    // apart, each chirp with its own gain ratio (one path 4x stronger, or nearly equal: the lobes'
    // overlap moves the peak beyond the paths) and phase on a 60-degree grid.
    for (const auto& c : cases) {
        const sync::ChirpSync cs(c.cfg);
        // The down-chirp template: the same generator, f_end -> f_start.
        sync::ChirpConfig rev = c.cfg;
        std::swap(rev.f_start, rev.f_end);
        const sync::ChirpSync cs_rev(rev);
        const double bound = sync::chirpPhantomBoundHz(c.cfg);
        const double tol = 1.0 / (2.0 * kappaOf(c.cfg));  // the detector's sub-sample peak refinement
        double worst = 0.0;
        int readings = 0, beyond = 0;
        const int tau = static_cast<int>(std::lround(sync::kDesignMaxDelaySpreadS * c.cfg.sample_rate));
        for (double g_up : {0.25, 0.9, 1.1, 4.0}) {
            for (double g_dn : {0.25, 0.9, 1.1, 4.0}) {
                for (int pu = 0; pu < 6; ++pu) {
                    for (int pd = 0; pd < 6; ++pd) {
                        const Samples x = twoPathDualChirp(cs, cs_rev.upTemplateSin(), cs_rev.upTemplateCos(),
                                                           tau, g_up, M_PI / 3 * pu, g_dn, M_PI / 3 * pd);
                        const auto r = cs.detectDualChirp(SampleSpan(x.data(), x.size()), 0.15f);
                        if (!r.success) continue;
                        ++readings;
                        worst = std::max(worst, static_cast<double>(std::abs(r.cfo_hz)));
                        if (std::abs(r.cfo_hz) > bound + tol) ++beyond;
                    }
                }
            }
        }
        std::snprintf(m, sizeof(m), "%s detector: %d readings, worst phantom %.3f Hz, %d beyond the bound %.3f (+%.3f)",
                      c.name, readings, worst, beyond, bound, tol);
        check(readings >= 200 && beyond == 0, m);
        std::snprintf(m, sizeof(m), "%s detector: the bound is reached (worst %.3f >= 0.7 x %.3f)", c.name,
                      worst, bound);
        check(worst >= 0.7 * bound, m);
    }
    return failures == 0 ? 0 : 1;
}
