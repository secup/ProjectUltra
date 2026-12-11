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
//   wasapi_capture_probe loop --out IDX --in IDX [--mode sdl|raw] [--peak 0.5] [--tone-hz 1500] PREFIX
//       plays a stepped-level tone on render endpoint OUT while capturing endpoint IN, both in shared
//       mode at 48 kHz float (sdl: exactly SDL's stream - the mix format, rate converted by WASAPI when
//       the device is not 48 kHz, no stream options; raw: the same plus IAudioClient2::SetClientProperties
//       with AUDCLNT_STREAMOPTIONS_RAW, which bypasses the endpoint's APOs where the driver allows it).
//       The capture is down-mixed to mono as SDL does ((L+R)/2 for stereo) and written to PREFIX.f32
//       (48 kHz mono float32, raw), then analysed. Needs a loop from OUT to IN: a cable, the radio's
//       or the IONOS's audio path.
//   wasapi_capture_probe analyze [--peak 0.5] [--tone-hz 1500] PREFIX.f32
//       the analysis alone, on a capture of the same stepped signal.
//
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
std::vector<float> stepped(double peak, double hz) {
    const auto sch = schedule();
    const double total = sch.back().start_s + sch.back().len_s;
    std::vector<float> x(size_t(total * kRate), 0.0f);
    for (const auto& st : sch) {
        if (std::isnan(st.level_db)) continue;
        const double a = peak * std::pow(10.0, st.level_db / 20.0);
        const size_t s0 = size_t(st.start_s * kRate), n = size_t(st.len_s * kRate);
        for (size_t i = 0; i < n; ++i) {
            const double ramp = std::min({1.0, i / 240.0, (n - i) / 240.0});  // 5 ms ramps, no clicks
            x[s0 + i] = float(a * ramp * std::sin(2 * kPi * hz * double(s0 + i) / kRate));
        }
    }
    return x;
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
int analyze(const std::vector<float>& y, double peak, double hz) {
    // Align: the capture starts before the playback reaches it. The 0 dB tone is the loudest step, so
    // its onset is the first 10 ms block within 10 dB of the loudest block (any gain, any noise floor).
    const size_t blk = kRate / 100;
    std::vector<double> rms;
    for (size_t b = 0; b + blk <= y.size(); b += blk) {
        double e = 0;
        for (size_t i = b; i < b + blk; ++i) e += double(y[i]) * y[i];
        rms.push_back(std::sqrt(e / blk));
    }
    const double loudest = rms.empty() ? 0.0 : *std::max_element(rms.begin(), rms.end());
    size_t onset = SIZE_MAX;
    for (size_t k = 0; k < rms.size() && loudest > 0; ++k) {
        if (rms[k] > loudest * 0.316) { onset = k * blk; break; }
    }
    if (onset == SIZE_MAX) { std::printf("no tone found in the capture (is the loop connected?)\n"); return 1; }
    const auto sch = schedule();
    const double t0 = sch[1].start_s;  // the first tone step
    const long shift = long(onset) - long(t0 * kRate);
    std::printf("tone onset at %.3f s of the capture (latency + start offset)\n\n", double(onset) / kRate);
    std::printf("%-12s %8s %12s %12s %12s\n", "step", "t (s)", "tone gain dB", "noise dBFS", "resid/tone");
    double g_first = NAN;
    std::vector<double> gains, floors;
    for (const auto& st : sch) {
        // The step's interior: 50 ms in from each edge (the 5 ms ramps, the alignment's 10 ms).
        long s0 = long(st.start_s * kRate) + shift + kRate / 20, s1 = long((st.start_s + st.len_s) * kRate) + shift - kRate / 20;
        s0 = std::max(0L, s0);
        s1 = std::min(long(y.size()), s1);
        if (s1 - s0 < kRate / 20) continue;
        // Least-squares fit of the tone (I/Q at the known frequency), the residual is the noise.
        double ci = 0, cq = 0, cc = 0, ss = 0, cs = 0, tot = 0;
        for (long i = s0; i < s1; ++i) {
            const double ph = 2 * kPi * hz * double(i - shift) / kRate;
            const double c = std::cos(ph), s = std::sin(ph);
            ci += y[i] * c; cq += y[i] * s; cc += c * c; ss += s * s; cs += c * s; tot += double(y[i]) * y[i];
        }
        const double det = cc * ss - cs * cs;
        const double a = (ci * ss - cq * cs) / det, b = (cq * cc - ci * cs) / det;
        const double n = double(s1 - s0);
        const double tone_pow = (a * a * cc + b * b * ss + 2 * a * b * cs) / n;
        const double resid = std::max(1e-30, tot / n - tone_pow);
        const double noise_db = 10 * std::log10(resid);
        if (std::isnan(st.level_db)) {
            std::printf("%-12s %8.2f %12s %12.1f\n", st.name, st.start_s, "-", noise_db);
            floors.push_back(noise_db);
        } else {
            const double sent_amp = peak * std::pow(10.0, st.level_db / 20.0);
            const double gain_db = 20 * std::log10(std::sqrt(a * a + b * b) / sent_amp);
            if (std::isnan(g_first)) g_first = gain_db;
            gains.push_back(gain_db);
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
    std::printf("\nLinear and fixed-gain: every tone step's gain equal (within ~0.1 dB), every silence's noise "
                "equal (within ~0.5 dB), gaps included.\n'noise dBFS' in a tone step includes distortion "
                "(resid/tone: THD+N relative to the tone).\n");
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

// The analysis on synthetic captures of the stepped signal: a clean chain (gain -6 dB, noise -80 dBFS,
// 137 ms latency), a slow AGC (gain toward a -20 dBFS RMS target, 0.5 s time constant) and a noise
// suppressor (the floor gated down 15 dB after 0.4 s without signal).
int selftest(double peak, double hz) {
    const std::vector<float> x = stepped(peak, hz);
    unsigned rng = 12345;
    auto gauss = [&]() {
        double u = 0;
        for (int k = 0; k < 12; ++k) { rng = rng * 1664525u + 1013904223u; u += (rng >> 8) / 16777216.0; }
        return u - 6.0;
    };
    const size_t lat = size_t(0.137 * kRate);
    for (int which = 0; which < 3; ++which) {
        std::vector<float> y(kRate + lat, 0.0f);
        double agc = 1.0, env = 0.0;
        size_t quiet = 0;
        for (size_t i = 0; i < x.size(); ++i) {
            double v = 0.5 * x[i];
            const double n = 1e-4 * gauss();
            if (which == 1) {  // AGC on the signal + noise
                env += (std::fabs(v + n) - env) / (0.05 * kRate);
                const double target = 0.1 / std::max(env, 1e-3);
                agc += (std::min(target, 10.0) - agc) / (0.5 * kRate);
                y.push_back(float((v + n) * agc));
            } else if (which == 2) {  // noise gate after 0.4 s quiet
                quiet = std::fabs(x[i]) > 1e-6 ? 0 : quiet + 1;
                y.push_back(float(v + n * (quiet > size_t(0.4 * kRate) ? 0.178 : 1.0)));
            } else {
                y.push_back(float(v + n));
            }
        }
        y.resize(y.size() + kRate, 0.0f);
        for (size_t i = y.size() - kRate; i < y.size(); ++i) y[i] = float(1e-4 * gauss());
        std::printf("==== selftest: %s ====\n", which == 0 ? "linear (gain -6.02 dB, noise -80 dBFS)"
                                                : which == 1 ? "slow AGC" : "noise suppressor (-15 dB after 0.4 s)");
        analyze(y, peak, hz);
        std::printf("\n");
    }
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: wasapi_capture_probe list | open --in IDX | selftest | loop --out IDX --in IDX [--mode sdl|raw] [--peak P] "
                             "[--tone-hz F] PREFIX | analyze [--peak P] [--tone-hz F] FILE.f32\n");
        return 2;
    }
    const std::string cmd = argv[1];
    int out_idx = -1, in_idx = -1;
    bool raw = false;
    double peak = 0.5, hz = 1500;
    std::string pos_arg;
    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--out" && i + 1 < argc) out_idx = std::atoi(argv[++i]);
        else if (a == "--in" && i + 1 < argc) in_idx = std::atoi(argv[++i]);
        else if (a == "--mode" && i + 1 < argc) raw = std::string(argv[++i]) == "raw";
        else if (a == "--peak" && i + 1 < argc) peak = std::atof(argv[++i]);
        else if (a == "--tone-hz" && i + 1 < argc) hz = std::atof(argv[++i]);
        else pos_arg = a;
    }
    if (cmd == "selftest") return selftest(peak, hz);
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
