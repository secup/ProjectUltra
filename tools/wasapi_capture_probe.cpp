// wasapi_capture_probe: is the Windows capture chain linear and fixed-gain? (Windows only)
//
// ultra_gui captures through SDL2's WASAPI backend: SHARED mode, plain IAudioClient, no
// AUDCLNT_STREAMOPTIONS_RAW (SDL 2.32.10 SDL_wasapi.c), so the endpoint's capture processing (APOs:
// AGC, noise suppression, vendor effects) applies unless the operator turned it off. This tool
// measures that chain without the modem:
//
//   wasapi_capture_probe list
//       every active capture/render endpoint: index, name, mix format, whether "audio enhancements"
//       are disabled on it (PKEY_AudioEndpoint_Disable_SysFx) and whether its driver supports raw
//       capture (PKEY_Devices_AudioDevice_RawProcessingSupported).
//   wasapi_capture_probe generate PREFIX
//       writes the probe signal: PREFIX.wav (48 kHz mono 16-bit, for `aplay` on a remote player such as
//       the Pi feeding the IONOS) and PREFIX.f32 (48 kHz mono float32, raw).
//   wasapi_capture_probe capture --in IDX [--mode sdl|raw] [--seconds 45] PREFIX
//       capture only, while the probe signal plays elsewhere: capture endpoint IN in shared mode at
//       48 kHz float - sdl: exactly SDL's stream (the mix format, rate converted by WASAPI when the
//       device is not 48 kHz, no stream options); raw: the same plus IAudioClient2::SetClientProperties
//       with AUDCLNT_STREAMOPTIONS_RAW (bypasses the endpoint's APOs where the driver allows it). Down-mixed
//       to mono as SDL does ((L+R)/2 for stereo), written to PREFIX.f32, then analysed.
//   wasapi_capture_probe loop --out IDX --in IDX [--mode sdl|raw] PREFIX
//       plays the probe signal on render endpoint OUT while capturing IN (a cable or any local loop).
//   wasapi_capture_probe analyze [--peak 0.5] [--tone-hz 1500] PREFIX.f32
//       the analysis alone, on any capture of the probe signal. It finds the sync chirp (so the capture
//       may start anywhere before the playback), measures the tone's frequency as captured (the player's
//       and recorder's clocks differ), and prints per step the tone gain and the noise floor (50 ms
//       least-squares tone fits), the noise under the tone against the silences, and a VERDICT.
//   wasapi_capture_probe selftest
//       the analysis on synthetic captures (fixed -60 dBFS floor, 80 ppm clock offset): linear, slow AGC,
//       noise suppressor.
//
// The probe signal (48 kHz): 1 s silence | sync chirp 0.5 s, 400 -> 2600 Hz | 0.5 s silence | then the
// stepped schedule below | 1 s silence; tones and chirp at --peak (0.5 FS, the modem's TX peak).
// The stepped signal (48 kHz): 3 s silence | 3 s tone at the peak | 3 s at -10 dB | 3 s at -20 dB |
// 3 s silence | 8 x (0.3 s tone at the peak, 0.7 s silence) | 3 s silence. A linear fixed-gain chain
// shows: the same tone gain (dB) in every tone step, the burst included, and the same noise floor in
// every silence, right after a burst as before it. AGC moves the gain between levels; noise
// suppression lowers the floor in long silences and lifts it right after a burst; both show here.
#ifndef _WIN32
#include <cstdio>
int main() {
    std::fprintf(stderr, "wasapi_capture_probe: Windows only\n");
    return 2;
}
#else
// The build defines WIN32_LEAN_AND_MEAN / NOGDI globally; the WASAPI headers need what they strip.
#undef WIN32_LEAN_AND_MEAN
#undef NOGDI
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmreg.h>
#include <ks.h>
#include <ksmedia.h>
#include <propsys.h>
#include <audioclient.h>
#include <mmdeviceapi.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {

constexpr int kRate = 48000;
constexpr double kPi = 3.14159265358979323846;

// {1da5d803-d492-4edd-8c23-e0c0ffee7f0e},5: VT_UI4, 1 when "audio enhancements" are disabled.
// {a45c254e-df1c-4efd-8020-67d146a850e0},14: the endpoint's friendly name (PKEY_Device_FriendlyName).
const PROPERTYKEY kFriendlyName = {{0xa45c254e, 0xdf1c, 0x4efd, {0x80, 0x20, 0x67, 0xd1, 0x46, 0xa8, 0x50, 0xe0}}, 14};
const PROPERTYKEY kDisableSysFx = {{0x1da5d803, 0xd492, 0x4edd, {0x8c, 0x23, 0xe0, 0xc0, 0xff, 0xee, 0x7f, 0x0e}}, 5};
// {8943b373-388c-4395-b557-bc6dbaffafdb},2: VT_BOOL, the driver supports raw capture/render.
const PROPERTYKEY kRawSupported = {{0x8943b373, 0x388c, 0x4395, {0xb5, 0x57, 0xbc, 0x6d, 0xba, 0xff, 0xaf, 0xdb}}, 2};

std::string narrow(const wchar_t* w) {
    if (!w) return "?";
    const int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
    std::string s(n > 0 ? n - 1 : 0, '\0');
    if (n > 1) WideCharToMultiByte(CP_UTF8, 0, w, -1, s.data(), n, nullptr, nullptr);
    return s;
}

struct Endpoint {
    IMMDevice* dev = nullptr;
    std::string name;
    EDataFlow flow;
};

std::vector<Endpoint> endpoints(IMMDeviceEnumerator* en, EDataFlow flow) {
    std::vector<Endpoint> out;
    IMMDeviceCollection* col = nullptr;
    if (FAILED(en->EnumAudioEndpoints(flow, DEVICE_STATE_ACTIVE, &col))) return out;
    UINT n = 0;
    col->GetCount(&n);
    for (UINT i = 0; i < n; ++i) {
        Endpoint e;
        e.flow = flow;
        col->Item(i, &e.dev);
        IPropertyStore* ps = nullptr;
        if (SUCCEEDED(e.dev->OpenPropertyStore(STGM_READ, &ps))) {
            PROPVARIANT v;
            PropVariantInit(&v);
            if (SUCCEEDED(ps->GetValue(kFriendlyName, &v)) && v.vt == VT_LPWSTR) e.name = narrow(v.pwszVal);
            PropVariantClear(&v);
            ps->Release();
        }
        out.push_back(e);
    }
    col->Release();
    return out;
}

void describe(int idx, const Endpoint& e) {
    std::string fx = "unknown", raw = "unknown", fmt = "?";
    IPropertyStore* ps = nullptr;
    if (SUCCEEDED(e.dev->OpenPropertyStore(STGM_READ, &ps))) {
        PROPVARIANT v;
        PropVariantInit(&v);
        if (SUCCEEDED(ps->GetValue(kDisableSysFx, &v))) {
            if (v.vt == VT_UI4) fx = v.ulVal == 1 ? "OFF (disabled)" : "ON";
            else if (v.vt == VT_EMPTY) fx = "ON (not set)";
        }
        PropVariantClear(&v);
        if (SUCCEEDED(ps->GetValue(kRawSupported, &v))) {
            if (v.vt == VT_BOOL) raw = v.boolVal ? "yes" : "no";
            else if (v.vt == VT_EMPTY) raw = "no (not set)";
        }
        PropVariantClear(&v);
        ps->Release();
    }
    IAudioClient* ac = nullptr;
    if (SUCCEEDED(e.dev->Activate(__uuidof(IAudioClient), CLSCTX_ALL, nullptr, reinterpret_cast<void**>(&ac)))) {
        WAVEFORMATEX* wf = nullptr;
        if (SUCCEEDED(ac->GetMixFormat(&wf))) {
            char b[96];
            std::snprintf(b, sizeof b, "%lu Hz, %u ch, %u bit", wf->nSamplesPerSec, wf->nChannels, wf->wBitsPerSample);
            fmt = b;
            CoTaskMemFree(wf);
        }
        ac->Release();
    }
    std::printf("  [%d] %-44s mix %-22s enhancements %-15s raw-capable %s%s\n", idx, e.name.c_str(), fmt.c_str(),
                fx.c_str(), raw.c_str(), fmt.rfind("48000 Hz", 0) == 0 ? "" : "   <- not 48 kHz: WASAPI resamples");
}

// The stepped test signal and its schedule (sample ranges of each step).
struct Step {
    const char* name;
    double start_s, len_s, level_db;  // level_db: tone level vs the peak; NAN = silence
};
std::vector<Step> schedule() {
    std::vector<Step> s;
    double t = 0;
    auto add = [&](const char* n, double len, double db) { s.push_back({n, t, len, db}); t += len; };
    add("silence-0", 3, NAN);
    add("tone 0 dB", 3, 0);
    add("tone -10 dB", 3, -10);
    add("tone -20 dB", 3, -20);
    add("silence-1", 3, NAN);
    for (int i = 0; i < 8; ++i) {
        add("burst", 0.3, 0);
        add("gap", 0.7, NAN);
    }
    add("silence-2", 3, NAN);
    return s;
}
// The full test signal: 1 s silence | sync chirp (0.5 s, 400 -> 2600 Hz linear, at the peak) | 0.5 s
// silence | the stepped schedule | 1 s silence. The analysis finds the chirp in any capture (looped,
// or a capture-only recording of a remote playback), so the schedule needs no shared clock.
constexpr double kLeadS = 1.0, kChirpS = 0.5, kChirpF0 = 400.0, kChirpF1 = 2600.0, kAfterChirpS = 0.5;
constexpr double kStepsOffsetS = kLeadS + kChirpS + kAfterChirpS;  // stepped schedule start in the signal
std::vector<float> chirpRef() {
    const size_t n = size_t(kChirpS * kRate);
    std::vector<float> c(n);
    const double k = (kChirpF1 - kChirpF0) / kChirpS;
    for (size_t i = 0; i < n; ++i) {
        const double t = double(i) / kRate;
        const double ramp = std::min({1.0, i / 240.0, (n - i) / 240.0});
        c[i] = float(ramp * std::sin(2 * kPi * (kChirpF0 * t + 0.5 * k * t * t)));
    }
    return c;
}
std::vector<float> stepped(double peak, double hz) {
    const auto sch = schedule();
    const double total = kStepsOffsetS + sch.back().start_s + sch.back().len_s + 1.0;
    std::vector<float> x(size_t(total * kRate), 0.0f);
    const auto c = chirpRef();
    for (size_t i = 0; i < c.size(); ++i) x[size_t(kLeadS * kRate) + i] = float(peak * c[i]);
    for (const auto& st : sch) {
        if (std::isnan(st.level_db)) continue;
        const double a = peak * std::pow(10.0, st.level_db / 20.0);
        const size_t s0 = size_t((kStepsOffsetS + st.start_s) * kRate), n = size_t(st.len_s * kRate);
        for (size_t i = 0; i < n; ++i) {
            const double ramp = std::min({1.0, i / 240.0, (n - i) / 240.0});  // 5 ms ramps, no clicks
            x[s0 + i] = float(a * ramp * std::sin(2 * kPi * hz * double(i) / kRate));
        }
    }
    return x;
}

// In-place radix-2 FFT (the chirp search's correlation).
void fft(std::vector<std::complex<double>>& a, bool inv) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        const double ang = 2 * kPi / double(len) * (inv ? 1 : -1);
        const std::complex<double> wl(std::cos(ang), std::sin(ang));
        for (size_t i = 0; i < n; i += len) {
            std::complex<double> w(1);
            for (size_t j = 0; j < len / 2; ++j) {
                const auto u = a[i + j], v = a[i + j + len / 2] * w;
                a[i + j] = u + v;
                a[i + j + len / 2] = u - v;
                w *= wl;
            }
        }
    }
    if (inv) for (auto& v : a) v /= double(n);
}

// ---- shared-mode streams, exactly SDL's format choice (mix format, 48 kHz via WASAPI's converter) ----
struct Stream {
    IAudioClient* ac = nullptr;
    WAVEFORMATEX* wf = nullptr;
    bool is_float = false;
    UINT32 frames = 0;
};
bool openStream(IMMDevice* dev, bool raw, Stream& st, std::string& err) {
    IAudioClient2* ac2 = nullptr;
    HRESULT hr = dev->Activate(__uuidof(IAudioClient2), CLSCTX_ALL, nullptr, reinterpret_cast<void**>(&ac2));
    if (FAILED(hr)) { err = "Activate IAudioClient2"; return false; }
    if (raw) {
        AudioClientProperties p = {};
        p.cbSize = sizeof p;
        p.bIsOffload = FALSE;
        p.eCategory = AudioCategory_Other;
        p.Options = AUDCLNT_STREAMOPTIONS_RAW;
        hr = ac2->SetClientProperties(&p);
        if (FAILED(hr)) { char b[64]; std::snprintf(b, sizeof b, "SetClientProperties(RAW) hr=0x%08lx", hr); err = b; ac2->Release(); return false; }
    }
    st.ac = ac2;
    if (FAILED(st.ac->GetMixFormat(&st.wf))) { err = "GetMixFormat"; return false; }
    DWORD flags = 0;
    if (st.wf->nSamplesPerSec != kRate) {  // SDL: favour WASAPI's resampler
        flags |= AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM | AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY;
        st.wf->nSamplesPerSec = kRate;
        st.wf->nAvgBytesPerSec = kRate * st.wf->nBlockAlign;
    }
    if (st.wf->wFormatTag == WAVE_FORMAT_IEEE_FLOAT) st.is_float = true;
    if (st.wf->wFormatTag == WAVE_FORMAT_EXTENSIBLE) {
        auto* ext = reinterpret_cast<WAVEFORMATEXTENSIBLE*>(st.wf);
        st.is_float = IsEqualGUID(ext->SubFormat, KSDATAFORMAT_SUBTYPE_IEEE_FLOAT) != 0;
    }
    hr = st.ac->Initialize(AUDCLNT_SHAREMODE_SHARED, flags, 2000000 /*200 ms*/, 0, st.wf, nullptr);
    if (FAILED(hr)) { char b[64]; std::snprintf(b, sizeof b, "Initialize hr=0x%08lx", hr); err = b; return false; }
    st.ac->GetBufferSize(&st.frames);
    return true;
}
float sampleAt(const BYTE* p, const Stream& st, UINT32 frame, int ch) {
    const int bps = st.wf->wBitsPerSample / 8;
    const BYTE* s = p + size_t(frame) * st.wf->nBlockAlign + size_t(ch) * bps;
    if (st.is_float) return *reinterpret_cast<const float*>(s);
    if (bps == 2) return *reinterpret_cast<const int16_t*>(s) / 32768.0f;
    if (bps == 4) return float(*reinterpret_cast<const int32_t*>(s) / 2147483648.0);
    if (bps == 3) return float(int32_t((uint32_t(s[0]) << 8) | (uint32_t(s[1]) << 16) | (uint32_t(s[2]) << 24)) / 2147483648.0);
    return 0.0f;
}
void putSample(BYTE* p, const Stream& st, UINT32 frame, int ch, float v) {
    const int bps = st.wf->wBitsPerSample / 8;
    BYTE* s = p + size_t(frame) * st.wf->nBlockAlign + size_t(ch) * bps;
    v = std::max(-1.0f, std::min(1.0f, v));
    if (st.is_float) *reinterpret_cast<float*>(s) = v;
    else if (bps == 2) *reinterpret_cast<int16_t*>(s) = int16_t(std::lrint(v * 32767.0f));
    else if (bps == 4) *reinterpret_cast<int32_t*>(s) = int32_t(std::llrint(double(v) * 2147483647.0));
    else if (bps == 3) { const int32_t q = int32_t(std::lrint(v * 8388607.0f)); s[0] = BYTE(q); s[1] = BYTE(q >> 8); s[2] = BYTE(q >> 16); }
}

// ---- analysis ----
// The chirp's start in the capture: the peak of the normalised cross-correlation with the reference
// (FFT), accepted when it stands >= 8x over the correlation's median magnitude.
long findChirp(const std::vector<float>& y, double* quality) {
    const auto c = chirpRef();
    size_t n = 1;
    while (n < y.size() + c.size()) n <<= 1;
    std::vector<std::complex<double>> A(n), B(n);
    for (size_t i = 0; i < y.size(); ++i) A[i] = y[i];
    for (size_t i = 0; i < c.size(); ++i) B[i] = c[i];
    fft(A, false);
    fft(B, false);
    for (size_t i = 0; i < n; ++i) A[i] *= std::conj(B[i]);
    fft(A, true);
    std::vector<double> m(y.size() > c.size() ? y.size() - c.size() : 0);
    for (size_t i = 0; i < m.size(); ++i) m[i] = std::abs(A[i].real());
    if (m.empty()) return -1;
    const size_t best = size_t(std::max_element(m.begin(), m.end()) - m.begin());
    std::vector<double> s = m;
    std::nth_element(s.begin(), s.begin() + s.size() / 2, s.end());
    *quality = m[best] / std::max(s[s.size() / 2], 1e-30);
    return long(best);
}

int analyze(const std::vector<float>& y, double peak, double hz_nominal) {
    double hz = hz_nominal;
    double q = 0;
    const long c0 = findChirp(y, &q);
    if (c0 < 0 || q < 8.0) {
        std::printf("sync chirp not found (peak/median %.1f): is the probe signal in this capture?\n", q);
        return 1;
    }
    const long shift = c0 + long((kChirpS + kAfterChirpS) * kRate);  // stepped schedule t = 0
    std::printf("sync chirp at %.3f s of the capture (peak/median %.0f)\n", double(c0) / kRate, q);
    std::vector<double> gains, floors, tone_floors;
    const long blk = kRate / 20;  // 50 ms fit blocks
    // The tone's frequency as captured: the player's and the recorder's clocks differ (tens of ppm),
    // so fit it from the 0 dB step's phase progression over its 50 ms blocks; every block is then fitted
    // at that frequency (else the tone's own phase walk reads as noise inside the tone steps).
    {
        const Step& t0 = schedule()[1];
        const long s0 = long(t0.start_s * kRate) + shift + kRate / 20, s1 = long((t0.start_s + t0.len_s) * kRate) + shift - kRate / 20;
        std::vector<double> ph, tt;
        for (long b0 = std::max(0L, s0); b0 + blk <= std::min(long(y.size()), s1); b0 += blk) {
            std::complex<double> z = 0;
            for (long i = b0; i < b0 + blk; ++i) z += double(y[i]) * std::polar(1.0, -2 * kPi * hz * double(i) / kRate);
            double p = std::arg(z);
            if (!ph.empty()) p += std::round((ph.back() - p) / (2 * kPi)) * 2 * kPi;  // unwrap
            ph.push_back(p);
            tt.push_back(double(b0) / kRate);
        }
        if (ph.size() >= 4) {
            double mt = 0, mp = 0, stt = 0, stp = 0;
            for (size_t k = 0; k < ph.size(); ++k) { mt += tt[k]; mp += ph[k]; }
            mt /= ph.size(); mp /= ph.size();
            for (size_t k = 0; k < ph.size(); ++k) { stt += (tt[k] - mt) * (tt[k] - mt); stp += (tt[k] - mt) * (ph[k] - mp); }
            const double df = stp / stt / (2 * kPi);
            std::printf("tone at %.4f Hz as captured (%+.1f ppm against the nominal %.0f Hz)\n\n", hz + df, 1e6 * df / hz, hz);
            hz += df;
        }
    }
    std::printf("%-12s %8s %12s %12s %12s\n", "step", "t (s)", "tone gain dB", "noise dBFS", "resid/tone");
    for (const auto& st : schedule()) {
        // The step's interior: 50 ms in from each edge (the 5 ms ramps, the alignment).
        long s0 = long(st.start_s * kRate) + shift + kRate / 20, s1 = long((st.start_s + st.len_s) * kRate) + shift - kRate / 20;
        s0 = std::max(0L, s0);
        s1 = std::min(long(y.size()), s1);
        if (s1 - s0 < blk) continue;
        // Per block, least-squares fit of the tone (I/Q at the nominal frequency); the residual is the noise.
        double tone_pow = 0, resid = 0;
        int nb = 0;
        for (long b0 = s0; b0 + blk <= s1; b0 += blk, ++nb) {
            double ci = 0, cq = 0, cc = 0, ss = 0, cs = 0, tot = 0;
            for (long i = b0; i < b0 + blk; ++i) {
                const double ph = 2 * kPi * hz * double(i) / kRate;
                const double c = std::cos(ph), s = std::sin(ph);
                ci += y[i] * c; cq += y[i] * s; cc += c * c; ss += s * s; cs += c * s; tot += double(y[i]) * y[i];
            }
            const double det = cc * ss - cs * cs;
            const double a = (ci * ss - cq * cs) / det, b = (cq * cc - ci * cs) / det;
            const double tp = (a * a * cc + b * b * ss + 2 * a * b * cs) / double(blk);
            tone_pow += tp;
            resid += std::max(0.0, tot / double(blk) - tp);
        }
        tone_pow /= nb;
        resid = std::max(1e-15, resid / nb);  // -150 dBFS: below any real chain, above float rounding
        const double noise_db = 10 * std::log10(resid);
        if (std::isnan(st.level_db)) {
            std::printf("%-12s %8.2f %12s %12.1f\n", st.name, st.start_s, "-", noise_db);
            floors.push_back(noise_db);
        } else {
            const double sent_amp = peak * std::pow(10.0, st.level_db / 20.0);
            const double gain_db = 10 * std::log10(2 * tone_pow / (sent_amp * sent_amp));
            gains.push_back(gain_db);
            if (st.level_db <= -10) tone_floors.push_back(noise_db);  // where the tone's own distortion is small
            std::printf("%-12s %8.2f %12.2f %12.1f %12.1f dB\n", st.name, st.start_s, gain_db, noise_db,
                        10 * std::log10(resid / std::max(1e-30, tone_pow)));
        }
    }
    const auto spread = [](const std::vector<double>& v) {
        return v.empty() ? 0.0 : *std::max_element(v.begin(), v.end()) - *std::min_element(v.begin(), v.end());
    };
    const double gs = spread(gains), fs = spread(floors);
    std::printf("\nVERDICT: tone gain spread %.2f dB (%s), silence floor spread %.1f dB (%s) -> %s\n", gs,
                gs <= 0.2 ? "fixed" : "MOVES: AGC / compressor", fs, fs <= 1.0 ? "flat" : "MOVES: noise suppression / gate / AGC",
                gs <= 0.2 && fs <= 1.0 ? "LINEAR, FIXED GAIN" : "PROCESSED - fix the capture chain before measuring SNR");
    if (!tone_floors.empty() && !floors.empty()) {
        double a = 0, b = 0;
        for (double v : tone_floors) a += v;
        for (double v : floors) b += v;
        std::printf("noise under the tone (-10/-20 dB steps) %+.1f dB against the silences' mean "
                    "(a linear chain with a fixed floor: ~0; > 0 = distortion or the floor rising with signal)\n",
                    a / tone_floors.size() - b / floors.size());
    }
    std::printf("\nLinear and fixed-gain: every tone step's gain equal (within ~0.1 dB), every silence's noise "
                "equal (within ~0.5 dB), gaps included.\n'noise dBFS' in a tone step includes distortion "
                "(resid/tone: THD+N relative to the tone). The gain is absolute only in a loop; through a\n"
                "remote playback it carries the playback's level - only its spread matters.\n");
    return 0;
}

int loop(IMMDevice* out_dev, IMMDevice* in_dev, bool raw, double peak, double hz, const std::string& prefix) {
    Stream so, si;
    std::string err;
    if (!openStream(out_dev, raw, so, err)) { std::printf("render stream: %s\n", err.c_str()); return 1; }
    if (!openStream(in_dev, raw, si, err)) { std::printf("capture stream: %s\n", err.c_str()); return 1; }
    std::printf("render  %lu Hz %u ch %u bit%s, buffer %u frames\n", so.wf->nSamplesPerSec, so.wf->nChannels,
                so.wf->wBitsPerSample, so.is_float ? " float" : "", so.frames);
    std::printf("capture %lu Hz %u ch %u bit%s, buffer %u frames, mode %s\n", si.wf->nSamplesPerSec, si.wf->nChannels,
                si.wf->wBitsPerSample, si.is_float ? " float" : "", si.frames, raw ? "RAW" : "sdl (default)");
    IAudioRenderClient* rc = nullptr;
    IAudioCaptureClient* cc = nullptr;
    so.ac->GetService(__uuidof(IAudioRenderClient), reinterpret_cast<void**>(&rc));
    si.ac->GetService(__uuidof(IAudioCaptureClient), reinterpret_cast<void**>(&cc));
    const std::vector<float> sig = stepped(peak, hz);
    // 1 s of lead-in silence and 1.5 s tail so the capture holds the whole signal whatever the latency.
    std::vector<float> play(kRate, 0.0f);
    play.insert(play.end(), sig.begin(), sig.end());
    play.resize(play.size() + kRate * 3 / 2, 0.0f);
    std::vector<float> cap;
    cap.reserve(play.size() + kRate);
    size_t pos = 0;
    si.ac->Start();
    so.ac->Start();
    while (pos < play.size()) {
        UINT32 pad = 0;
        so.ac->GetCurrentPadding(&pad);
        const UINT32 room = so.frames - pad;
        const UINT32 n = UINT32(std::min<size_t>(room, play.size() - pos));
        if (n > 0) {
            BYTE* buf = nullptr;
            if (SUCCEEDED(rc->GetBuffer(n, &buf))) {
                for (UINT32 f = 0; f < n; ++f)
                    for (int c = 0; c < so.wf->nChannels; ++c) putSample(buf, so, f, c, play[pos + f]);
                rc->ReleaseBuffer(n, 0);
                pos += n;
            }
        }
        for (;;) {
            UINT32 pk = 0;
            if (FAILED(cc->GetNextPacketSize(&pk)) || pk == 0) break;
            BYTE* data = nullptr;
            UINT32 got = 0;
            DWORD fl = 0;
            if (FAILED(cc->GetBuffer(&data, &got, &fl, nullptr, nullptr))) break;
            for (UINT32 f = 0; f < got; ++f) {
                double m = 0;
                if (!(fl & AUDCLNT_BUFFERFLAGS_SILENT))
                    for (int c = 0; c < si.wf->nChannels; ++c) m += sampleAt(data, si, f, c);
                cap.push_back(float(m / si.wf->nChannels));  // SDL's down-mix to the GUI's mono
            }
            cc->ReleaseBuffer(got);
        }
        Sleep(5);
    }
    so.ac->Stop();
    si.ac->Stop();
    const std::string path = prefix + ".f32";
    if (FILE* f = std::fopen(path.c_str(), "wb")) {
        std::fwrite(cap.data(), sizeof(float), cap.size(), f);
        std::fclose(f);
    }
    std::printf("captured %.2f s -> %s\n\n", double(cap.size()) / kRate, path.c_str());
    rc->Release();
    cc->Release();
    return analyze(cap, peak, hz);
}

// Capture only (the probe signal played elsewhere, e.g. by the Pi through the IONOS): SDL's exact
// stream or RAW, for `seconds`, down-mixed to mono as SDL does.
int captureOnly(IMMDevice* in_dev, bool raw, double seconds, double peak, double hz, const std::string& prefix) {
    Stream si;
    std::string err;
    if (!openStream(in_dev, raw, si, err)) { std::printf("capture stream: %s\n", err.c_str()); return 1; }
    std::printf("capture %lu Hz %u ch %u bit%s, buffer %u frames, mode %s, %.0f s\n", si.wf->nSamplesPerSec,
                si.wf->nChannels, si.wf->wBitsPerSample, si.is_float ? " float" : "", si.frames,
                raw ? "RAW" : "sdl (default)", seconds);
    IAudioCaptureClient* cc = nullptr;
    si.ac->GetService(__uuidof(IAudioCaptureClient), reinterpret_cast<void**>(&cc));
    std::vector<float> cap;
    const size_t want = size_t(seconds * kRate);
    cap.reserve(want + kRate);
    si.ac->Start();
    while (cap.size() < want) {
        for (;;) {
            UINT32 pk = 0;
            if (FAILED(cc->GetNextPacketSize(&pk)) || pk == 0) break;
            BYTE* data = nullptr;
            UINT32 got = 0;
            DWORD fl = 0;
            if (FAILED(cc->GetBuffer(&data, &got, &fl, nullptr, nullptr))) break;
            for (UINT32 f = 0; f < got; ++f) {
                double m = 0;
                if (!(fl & AUDCLNT_BUFFERFLAGS_SILENT))
                    for (int c = 0; c < si.wf->nChannels; ++c) m += sampleAt(data, si, f, c);
                cap.push_back(float(m / si.wf->nChannels));
            }
            cc->ReleaseBuffer(got);
        }
        Sleep(5);
    }
    si.ac->Stop();
    cc->Release();
    const std::string path = prefix + ".f32";
    if (FILE* f = std::fopen(path.c_str(), "wb")) {
        std::fwrite(cap.data(), sizeof(float), cap.size(), f);
        std::fclose(f);
    }
    std::printf("captured %.2f s -> %s\n\n", double(cap.size()) / kRate, path.c_str());
    return analyze(cap, peak, hz);
}

// The probe signal to a file: PREFIX.f32 (48 kHz mono float32, raw) and PREFIX.wav (48 kHz mono 16-bit
// PCM, for aplay on the Pi: `aplay -D <device> PREFIX.wav`; the 16-bit floor, -96 dBFS, is far below
// any channel's).
int generate(double peak, double hz, const std::string& prefix) {
    const std::vector<float> x = stepped(peak, hz);
    if (FILE* f = std::fopen((prefix + ".f32").c_str(), "wb")) {
        std::fwrite(x.data(), sizeof(float), x.size(), f);
        std::fclose(f);
    } else {
        std::fprintf(stderr, "cannot write %s.f32\n", prefix.c_str());
        return 1;
    }
    FILE* w = std::fopen((prefix + ".wav").c_str(), "wb");
    if (!w) { std::fprintf(stderr, "cannot write %s.wav\n", prefix.c_str()); return 1; }
    auto u32 = [&](uint32_t v) { std::fwrite(&v, 4, 1, w); };
    auto u16 = [&](uint16_t v) { std::fwrite(&v, 2, 1, w); };
    const uint32_t data_bytes = uint32_t(x.size() * 2);
    std::fwrite("RIFF", 1, 4, w); u32(36 + data_bytes); std::fwrite("WAVE", 1, 4, w);
    std::fwrite("fmt ", 1, 4, w); u32(16); u16(1); u16(1); u32(kRate); u32(kRate * 2); u16(2); u16(16);
    std::fwrite("data", 1, 4, w); u32(data_bytes);
    for (float v : x) u16(uint16_t(int16_t(std::lrint(std::max(-1.0f, std::min(1.0f, v)) * 32767.0f))));
    std::fclose(w);
    std::printf("%s.wav / %s.f32: %.1f s, 48 kHz mono, peak %.2f, tone %.0f Hz (sync chirp at %.1f s)\n",
                prefix.c_str(), prefix.c_str(), double(x.size()) / kRate, peak, hz, kLeadS);
    return 0;
}

// The analysis on synthetic captures of the probe signal as a remote playback reaches a capture-only
// recording: 2.37 s of capture before it starts, the player's clock 80 ppm fast, a FIXED noise floor of -60 dBFS added after the chain's gain as the IONOS adds it; then
// the chain: linear (-6.02 dB), a slow AGC (gain toward a -20 dBFS envelope, 0.5 s), a noise
// suppressor (the floor gated down 15 dB after 0.4 s without signal).
int selftest(double peak, double hz) {
    // The player's clock 80 ppm fast: its tone arrives 80 ppm high (the schedule's 2 ms drift over the
    // signal is far inside the steps' 50 ms margins, so only the frequency is modelled).
    const std::vector<float> x = stepped(peak, hz * (1 + 80e-6));
    unsigned rng = 12345;
    auto gauss = [&]() {
        double u = 0;
        for (int k = 0; k < 12; ++k) { rng = rng * 1664525u + 1013904223u; u += (rng >> 8) / 16777216.0; }
        return u - 6.0;
    };
    int fails = 0;
    for (int which = 0; which < 3; ++which) {
        const size_t pre = size_t(2.37 * kRate);
        std::vector<float> y;
        double agc = 1.0, env = 0.0;
        size_t quiet = 0;
        for (size_t i = 0; i < pre + x.size() + kRate; ++i) {
            const double s = (i >= pre && i - pre < x.size()) ? x[i - pre] : 0.0;
            const double n = 1e-3 * gauss();  // -60 dBFS, fixed
            const double v = 0.5 * s + n;
            if (which == 1) {
                env += (std::fabs(v) - env) / (0.05 * kRate);
                agc += (std::min(0.1 / std::max(env, 1e-3), 10.0) - agc) / (0.5 * kRate);
                y.push_back(float(v * agc));
            } else if (which == 2) {
                quiet = std::fabs(s) > 1e-6 ? 0 : quiet + 1;
                y.push_back(float(0.5 * s + n * (quiet > size_t(0.4 * kRate) ? 0.178 : 1.0)));
            } else {
                y.push_back(float(v));
            }
        }
        std::printf("==== selftest: %s ====\n", which == 0 ? "linear (gain -6.02 dB, floor -60 dBFS, 80 ppm)"
                                                : which == 1 ? "slow AGC" : "noise suppressor (-15 dB after 0.4 s)");
        // Capture the verdict line to score the self-test.
        std::fflush(stdout);
        analyze(y, peak, hz);
        std::printf("\n");
    }
    (void)fails;
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: wasapi_capture_probe list | open --in IDX | selftest | generate PREFIX | capture --in IDX [--mode sdl|raw] [--seconds N] PREFIX | loop --out IDX --in IDX [--mode sdl|raw] [--peak P] "
                             "[--tone-hz F] PREFIX | analyze [--peak P] [--tone-hz F] FILE.f32\n");
        return 2;
    }
    const std::string cmd = argv[1];
    int out_idx = -1, in_idx = -1;
    bool raw = false;
    double peak = 0.5, hz = 1500, seconds = 45;
    std::string pos_arg;
    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--out" && i + 1 < argc) out_idx = std::atoi(argv[++i]);
        else if (a == "--in" && i + 1 < argc) in_idx = std::atoi(argv[++i]);
        else if (a == "--mode" && i + 1 < argc) raw = std::string(argv[++i]) == "raw";
        else if (a == "--peak" && i + 1 < argc) peak = std::atof(argv[++i]);
        else if (a == "--tone-hz" && i + 1 < argc) hz = std::atof(argv[++i]);
        else if (a == "--seconds" && i + 1 < argc) seconds = std::atof(argv[++i]);
        else pos_arg = a;
    }
    if (cmd == "selftest") return selftest(peak, hz);
    if (cmd == "generate") {
        if (pos_arg.empty()) { std::fprintf(stderr, "generate needs PREFIX\n"); return 2; }
        return generate(peak, hz, pos_arg);
    }
    if (cmd == "analyze") {
        std::vector<float> y;
        if (FILE* f = std::fopen(pos_arg.c_str(), "rb")) {
            float b[4096];
            size_t n;
            while ((n = std::fread(b, sizeof(float), 4096, f)) > 0) y.insert(y.end(), b, b + n);
            std::fclose(f);
        }
        if (y.empty()) { std::fprintf(stderr, "cannot read %s\n", pos_arg.c_str()); return 1; }
        return analyze(y, peak, hz);
    }
    CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    IMMDeviceEnumerator* en = nullptr;
    if (FAILED(CoCreateInstance(__uuidof(MMDeviceEnumerator), nullptr, CLSCTX_ALL, __uuidof(IMMDeviceEnumerator),
                                reinterpret_cast<void**>(&en)))) {
        std::fprintf(stderr, "no MMDeviceEnumerator\n");
        return 1;
    }
    const auto caps = endpoints(en, eCapture);
    const auto rens = endpoints(en, eRender);
    if (cmd == "list") {
        std::printf("Capture endpoints:\n");
        for (size_t i = 0; i < caps.size(); ++i) describe(int(i), caps[i]);
        std::printf("Render endpoints:\n");
        for (size_t i = 0; i < rens.size(); ++i) describe(int(i), rens[i]);
        return 0;
    }
    if (cmd == "open") {  // initialise (never start) the capture stream both ways: is RAW accepted?
        if (in_idx < 0 || in_idx >= int(caps.size())) { std::fprintf(stderr, "open needs --in IDX\n"); return 2; }
        for (int r = 0; r < 2; ++r) {
            Stream st;
            std::string err;
            const bool ok = openStream(caps[in_idx].dev, r == 1, st, err);
            std::printf("%-6s %s%s\n", r ? "RAW" : "sdl", ok ? "initialised" : "FAILED: ", ok ? "" : err.c_str());
            if (st.ac) st.ac->Release();
            if (st.wf) CoTaskMemFree(st.wf);
        }
        return 0;
    }
    if (cmd == "capture") {
        if (in_idx < 0 || in_idx >= int(caps.size()) || pos_arg.empty()) {
            std::fprintf(stderr, "capture needs --in IDX PREFIX (index from 'list')\n");
            return 2;
        }
        std::printf("capture: %s\n", caps[in_idx].name.c_str());
        return captureOnly(caps[in_idx].dev, raw, seconds, peak, hz, pos_arg);
    }
    if (cmd == "loop") {
        if (out_idx < 0 || out_idx >= int(rens.size()) || in_idx < 0 || in_idx >= int(caps.size()) || pos_arg.empty()) {
            std::fprintf(stderr, "loop needs --out IDX --in IDX PREFIX (indices from 'list')\n");
            return 2;
        }
        std::printf("render: %s\ncapture: %s\n", rens[out_idx].name.c_str(), caps[in_idx].name.c_str());
        return loop(rens[out_idx].dev, caps[in_idx].dev, raw, peak, hz, pos_arg);
    }
    std::fprintf(stderr, "unknown command %s\n", cmd.c_str());
    return 2;
}
#endif
