// protocol_harness.hpp - N3: two protocol engines on one injected clock over a frame channel
// (docs/ARCHITECTURE_PLAN.md Step 1).
//
// Each station is a real ProtocolEngine driven the way ModemEngine + modem_protocol_binding.hpp +
// StationCore drive it, with the PHY replaced by a frame channel:
//   - every transmission occupies the air for the protocol's own airtime model
//     (connection_policy_timing.hpp: the handshake control frame, the wideband / 500 Hz OFDM burst,
//     the MC-DPSK burst; a tone ACK is 34 symbols of the staircase rung StationCore would key);
//   - half-duplex: a station hears nothing while its own transmitter is keyed, from OTASim's
//     150 ms lead-in before its audio to its 50 ms tail + 20 ms T/R recovery after it; a VOX-keyed
//     station from its audio to its VOX hang + 20 ms after it (announced to the protocol as the GUI
//     announces it, ownTxReleaseMs; the peer's modem grows its lead-in to cover it);
//   - loss: whole outages (a deep fade, a QRM burst) and a seeded per-frame loss probability;
//   - the receiver is told what the decoder would tell it: the frame's SNR (one reading, the
//     configured channel SNR, on the scale the frame's waveform measures), the burst descriptor's
//     rung, the group's per-frame EVMs, the waveform a frame arrived on (dual-listen).
// It is a judge of PROTOCOL behaviour (call setup, turns, ARQ, rate and waveform commands, close),
// not of the PHY: a frame that is on the air in full while its receiver listens, and that no loss
// rule takes, decodes.
//
// The run ends in an event trace: one line per transmission, reception, loss and protocol event,
// stamped with the harness clock. Tests pin it against a golden file (protocol_trace/ fixtures).
#pragma once

#include "protocol/connection_policy.hpp"
#include "protocol/connection_policy_timing.hpp"
#include "protocol/descriptor_window_anchor.hpp"
#include "protocol/evm_rate_selector.hpp"
#include "ofdm/dd_evm_model.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/protocol_engine.hpp"
#include "gui/modem/tone_ack_staircase.hpp"
#include "waveform/tone_burst_ack/tone_burst_ack_monitor.hpp"
#include "waveform/tone_burst_ack/tone_burst_constants.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace ultra {
namespace protocol_harness {

namespace cp = protocol::connection_policy;
namespace v2 = protocol::v2;
namespace tba = waveform::tone_burst_ack;

struct StationSetup {
    std::string call;
    int vox_hang_ms = 0;  // 0: PTT-keyed (released at the end of its audio)
};

struct ChannelSetup {
    float snr_db = 20.0f;
    // A fading index the decoder would measure: below kFadingAwgnMax reads AWGN.
    float fading_index = 0.05f;
    // Seeded independent per-frame loss (both directions).
    float frame_loss = 0.0f;
    uint32_t seed = 1;
    struct Outage { uint64_t from_ms, to_ms; };
    std::vector<Outage> outages;  // anything on the air in [from, to) is lost
    // Where the decoder's MC-DPSK reading sits against snr_db (the OFDM readings sit on it). On a
    // peak-limited TX the MC-DPSK CONNECT reads ~6 dB under the dial (GUI land-c: AWGN 20 reads 14.2,
    // -6 reads -11.3); 0 reads every frame at snr_db. The default is that measured gap.
    float mcdpsk_reading_offset_db = -5.8f;
    // The OFDM data frame's decode (the effective-SNR link abstraction, evm_rate_selector.hpp): a frame
    // at true SNR x on rung r = (m, R) reads EVM e = reading_m(x), the decision-directed reading of its
    // constellation (ofdm/dd_evm_model.hpp, measured within 0.3 dB on AWGN), decodes with
    // logistic(kEvmDecodeSlopePerDb * (e - eta_r)), eta_r the measured per-rung threshold on the rung's
    // own frames (7131 GUI-gate frames, the same on AWGN, Good and Moderate), and the receiver is given
    // e. Off: every frame decodes (only the loss rules take one) and reads x.
    bool phy_model = true;
    // Per-frame fading of x: 0 = none (AWGN); k >= 1 = a Rayleigh fade with k-branch diversity (the
    // frame's power over k independent exponential draws, mean 1): wideband OFDM spreads a frame over
    // its band (k ~ 2-4 on ITU Good), a 500 Hz channel fades flat (k = 1). Drawn per frame: a frame
    // (~1 s) spans a fair part of a Good coherence time (Tc ~4 s), so neighbours are not independent -
    // this model is kinder to a rate controller than a real fade.
    int fading_diversity = 0;
};

// OTASim's half-duplex blanking (CLAUDE.md, simulator fidelity 7).
inline constexpr uint32_t kTxLeadInMs = 150;
inline constexpr uint32_t kTrRecoveryMs = 20;
inline constexpr uint32_t kTxTailMs = 50 + kTrRecoveryMs;

class Harness;

class Station {
public:
    enum class AirKind { Frame, Burst, ToneAck, ConnectAckTone };
    struct Air {
        AirKind kind = AirKind::Frame;
        uint64_t start = 0, end = 0;
        std::vector<Bytes> frames;
        uint16_t group_seq = 0;  // a burst: the descriptor's window-anchor word
        bool mcdpsk = true;
        protocol::WaveformMode mode = protocol::WaveformMode::MC_DPSK;
        Modulation mod = Modulation::DBPSK;
        CodeRate rate = CodeRate::R1_2;
        int cw = 1;
        tba::ToneBurstAckPayload payload{};
        uint32_t symbol_ms = 0;
        uint16_t crc_domain = 0;
    };

    Station(Harness& h, int index, const StationSetup& setup, const protocol::ConnectionConfig& cfg);

    protocol::ProtocolEngine& engine() { return *eng_; }
    const std::string& call() const { return setup_.call; }
    char tag() const { return static_cast<char>('A' + index_); }

private:
    friend class Harness;
    void install();
    uint64_t keyAt(uint32_t airtime_ms);  // the start of a new transmission
    void queueAir(Air a);
    uint32_t controlAirtimeMs(const Bytes& frame, bool mcdpsk) const;
    uint32_t burstAirtimeMs(size_t n) const;
    bool sessionOnMcDpsk() const {
        return !connected_ || mode_ == protocol::WaveformMode::MC_DPSK;
    }
    bool narrow() const { return mode_ == protocol::WaveformMode::OFDM_NARROW; }
    // Whether this station's receiver was blanked by its own transmitter at any point of [from, to].
    bool deafDuring(uint64_t from, uint64_t to) const;

    Harness& h_;
    int index_;
    StationSetup setup_;
    std::unique_ptr<protocol::ProtocolEngine> eng_;
    std::string rx_dir_;

    // What the station's modem holds.
    bool connected_ = false;
    protocol::WaveformMode mode_ = protocol::WaveformMode::MC_DPSK;
    Modulation mod_ = Modulation::DBPSK;
    CodeRate rate_ = CodeRate::R1_2;
    int cw_ = v2::kDefaultFixedFrameCodewords;
    int mc_carriers_ = 8;
    int mc_sps_ = 1024;
    Modulation robust_once_ = Modulation::AUTO;
    uint16_t expected_connect_ack_domain_ = 0;
    uint32_t peer_release_ms_ = 0;
    bool rx_rung_known_ = false;
    Modulation rx_mod_ = Modulation::AUTO;
    CodeRate rx_rate_ = CodeRate::AUTO;
    int rx_cw_ = 0;
    gui::ToneAckStaircase staircase_;

    uint64_t tx_busy_until_ = 0;
    struct Key { uint64_t start, end; };
    std::deque<Key> keyed_;  // recent transmissions (for half-duplex blanking)
};

class Harness {
public:
    Harness(const StationSetup& a, const StationSetup& b, const ChannelSetup& ch,
            protocol::ConnectionConfig cfg = {})
        : ch_(ch), rng_(ch.seed ? ch.seed : 1u) {
        cfg_ = cfg;
        stations_.emplace_back(std::make_unique<Station>(*this, 0, a, cfg_));
        stations_.emplace_back(std::make_unique<Station>(*this, 1, b, cfg_));
        for (auto& s : stations_) s->install();
    }

    Station& A() { return *stations_[0]; }
    Station& B() { return *stations_[1]; }
    uint64_t nowMs() const { return now_ms_; }
    std::chrono::steady_clock::time_point steadyNow() const {
        return std::chrono::steady_clock::time_point{} + std::chrono::hours(1) +
               std::chrono::milliseconds(now_ms_);
    }

    // Advance the clock by `ms` in kStepMs steps: each step delivers what finished on the air, then
    // ticks both engines (the GUI ticks its engine from its ~60 Hz render loop).
    static constexpr uint32_t kStepMs = 10;
    void run(uint64_t ms) {
        const uint64_t until = now_ms_ + ms;
        while (now_ms_ < until) step();
    }
    // Run until `done` holds or `limit_ms` passes; true when it held.
    bool runUntil(const std::function<bool()>& done, uint64_t limit_ms) {
        const uint64_t until = now_ms_ + limit_ms;
        while (now_ms_ < until) {
            if (done()) return true;
            step();
        }
        return done();
    }

    void log(char who, const std::string& what) {
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%9.3f %c ", static_cast<double>(now_ms_) / 1000.0, who);
        trace_.push_back(buf + what);
    }
    const std::vector<std::string>& trace() const { return trace_; }
    std::string traceText() const {
        std::string s;
        for (const auto& l : trace_) s += l + "\n";
        return s;
    }
    uint64_t lastAirEnd(int from) const { return last_air_end_[from]; }
    bool onAirNow(int from) const {
        for (const auto& a : air_)
            if (a.from == from && a.air.start <= now_ms_ && now_ms_ < a.air.end) return true;
        return false;
    }
    const ChannelSetup& channel() const { return ch_; }

private:
    friend class Station;
    struct InFlight { int from; Station::Air air; };
public:
    // Speed readout: every burst on the air (rung, frames, airtime).
    struct BurstRecord {
        int from;
        uint64_t start, end;
        bool mcdpsk;
        Modulation mod;
        CodeRate rate;
        size_t frames;
    };
    const std::vector<BurstRecord>& bursts() const { return bursts_; }
    // "QPSK R1/2 x1 7.6 s, 16QAM R2/3 x1 6.3 s; 13.9 s on the air in 2 bursts" for station `from`'s
    // bursts since `since_ms`, rungs in the order first used.
    std::string speedSummary(int from, uint64_t since_ms) const {
        struct Row { std::string rung; int n = 0; uint64_t ms = 0; };
        std::vector<Row> rows;
        uint64_t total = 0;
        int n = 0;
        for (const auto& b : bursts_) {
            if (b.from != from || b.start < since_ms) continue;
            const std::string rung = std::string(modulationToString(b.mod)) +
                                     (b.mcdpsk ? "" : std::string(" ") + codeRateToString(b.rate));
            auto it = std::find_if(rows.begin(), rows.end(), [&](const Row& r) { return r.rung == rung; });
            if (it == rows.end()) it = rows.insert(rows.end(), Row{rung});
            ++it->n;
            it->ms += b.end - b.start;
            total += b.end - b.start;
            ++n;
        }
        std::string s;
        char buf[96];
        for (const auto& r : rows) {
            std::snprintf(buf, sizeof(buf), "%s%s x%d %.1f s", s.empty() ? "" : ", ", r.rung.c_str(), r.n,
                          static_cast<double>(r.ms) / 1000.0);
            s += buf;
        }
        std::snprintf(buf, sizeof(buf), "; %.1f s on the air in %d bursts",
                      static_cast<double>(total) / 1000.0, n);
        return s + buf;
    }
private:

    void step() {
        now_ms_ += kStepMs;
        deliverFinished();
        for (auto& s : stations_) s->eng_->tick(kStepMs);
    }
    void put(int from, Station::Air a) {
        if (a.kind == Station::AirKind::Burst) {
            bursts_.push_back({from, a.start, a.end, a.mcdpsk, a.mod, a.rate, a.frames.size()});
        }
        last_air_end_[from] = std::max(last_air_end_[from], a.end);
        air_.push_back({from, std::move(a)});
    }
    uint32_t nextRandom() {  // xorshift32
        rng_ ^= rng_ << 13;
        rng_ ^= rng_ >> 17;
        rng_ ^= rng_ << 5;
        return rng_;
    }
    // The frame's SNR on the air (dB): the channel's, through the per-frame fade.
    float frameSnrDb() {
        if (ch_.fading_diversity <= 0) return ch_.snr_db;
        double p = 0.0;
        for (int i = 0; i < ch_.fading_diversity; ++i) {
            const double u = (static_cast<double>(nextRandom() % 1000000u) + 0.5) / 1e6;
            p += -std::log(u);
        }
        p /= static_cast<double>(ch_.fading_diversity);
        return ch_.snr_db + static_cast<float>(10.0 * std::log10(p));
    }
    // The frame's EVM reading at true SNR x on constellation m.
    float frameEvmDb(float x_db, Modulation mod) const {
        if (!ch_.phy_model || !dd_evm::modelled(mod)) return x_db;
        const double e = dd_evm::expectedReadingDb(mod, x_db);
        return std::isfinite(e) ? static_cast<float>(e) : x_db;
    }
    bool frameDecodes(float evm_db, Modulation mod, CodeRate rate) {
        if (!ch_.phy_model) return true;
        const uint8_t idx = protocol::coherentRungIndexFor(mod, rate);
        const float eta = protocol::evmDecodeThresholdDb(idx);
        const double ps = 1.0 / (1.0 + std::exp(-static_cast<double>(protocol::kEvmDecodeSlopePerDb) *
                                                 static_cast<double>(evm_db - eta)));
        return static_cast<double>(nextRandom() % 1000000u) / 1e6 < ps;
    }
    bool frameLost() {
        if (ch_.frame_loss <= 0.0f) return false;
        return static_cast<float>(nextRandom() % 1000000u) / 1e6f < ch_.frame_loss;
    }
    bool inOutage(uint64_t from, uint64_t to) const {
        for (const auto& o : ch_.outages)
            if (from < o.to_ms && o.from_ms < to) return true;
        return false;
    }
    void deliverFinished();
    void deliver(Station& rx, const Station::Air& a);
    void feedFrameSnr(Station& rx, const Bytes& frame, bool mcdpsk);

    ChannelSetup ch_;
    protocol::ConnectionConfig cfg_;
    uint32_t rng_;
    uint64_t now_ms_ = 0;
    std::vector<std::unique_ptr<Station>> stations_;
    std::vector<InFlight> air_;
    std::array<uint64_t, 2> last_air_end_{{0, 0}};
    std::vector<std::string> trace_;
    std::vector<BurstRecord> bursts_;
};

// ── naming ─────────────────────────────────────────────────────────────────────
inline std::string frameName(const Bytes& f) {
    const auto h = v2::parseHeader(f);
    if (!h.valid) return "DATA";
    return v2::frameTypeToString(h.type);
}
inline const char* stateName(protocol::ConnectionState s) {
    return protocol::connectionStateToString(s);
}

// ── Station ────────────────────────────────────────────────────────────────────
inline Station::Station(Harness& h, int index, const StationSetup& setup,
                        const protocol::ConnectionConfig& cfg)
    : h_(h), index_(index), setup_(setup) {
    eng_ = std::make_unique<protocol::ProtocolEngine>(cfg);
    eng_->setSteadyClock([&h] { return h.steadyNow(); });
    eng_->setLocalCallsign(setup_.call);
    mc_carriers_ = cfg.mc_dpsk_num_carriers;
    mc_sps_ = cfg.mc_dpsk_samples_per_symbol;
}

// The modem's audio is its TX lead-in of silence, the signal, its tail of silence
// (connection_policy_tx.hpp); the signal's first and last samples bound the blanking.
inline uint64_t Station::keyAt(uint32_t airtime_ms) {
    const uint64_t key = std::max<uint64_t>(h_.nowMs(), tx_busy_until_);
    // The lead-in grows to cover what is left of the peer's announced release since its audio
    // ended (ModemEngine::postProcessTx, INV-TX-RELEASE-001).
    const uint64_t release_end = h_.lastAirEnd(1 - index_) + peer_release_ms_;
    const uint64_t lead = std::max<uint64_t>(static_cast<uint64_t>(cp::configuredTxLeadInMs()),
                                             release_end > key ? release_end - key : 0);
    const uint64_t start = key + lead;
    const uint64_t end = start + airtime_ms;
    tx_busy_until_ = end + static_cast<uint64_t>(cp::configuredTxTailMs());
    keyed_.push_back({start, end});
    while (keyed_.size() > 64) keyed_.pop_front();
    return start;
}

inline bool Station::deafDuring(uint64_t from, uint64_t to) const {
    // OTASim (session_context.cpp): PTT keys kTxLeadInMs ahead of the audio and drops kTxTailMs
    // after it; a VOX keys on the audio and holds its hang, then kTrRecoveryMs.
    const bool vox = setup_.vox_hang_ms > 0;
    const uint64_t after = vox ? static_cast<uint64_t>(setup_.vox_hang_ms) + kTrRecoveryMs : kTxTailMs;
    const uint64_t before = vox ? 0 : kTxLeadInMs;
    for (const auto& k : keyed_) {
        const uint64_t deaf_from = k.start > before ? k.start - before : 0;
        const uint64_t deaf_to = k.end + after;
        if (from < deaf_to && deaf_from < to) return true;
    }
    return false;
}

inline uint32_t Station::controlAirtimeMs(const Bytes& frame, bool mcdpsk) const {
    if (mcdpsk) {
        const auto hd = v2::parseHeader(frame);
        const bool connect_class = hd.valid && (hd.type == v2::FrameType::CONNECT ||
                                                hd.type == v2::FrameType::CONNECT_ACK ||
                                                hd.type == v2::FrameType::CONNECT_NAK);
        if (!connected_ || connect_class) {
            const int cw = (hd.valid && hd.type == v2::FrameType::CONNECT)
                               ? v2::kConnectFrameCodewords
                               : 1;
            return cp::handshakeControlFrameAirtimeMs(Modulation::DBPSK, mc_carriers_, mc_sps_,
                                                      narrow(), cw);
        }
        const Modulation m = robust_once_ != Modulation::AUTO ? robust_once_ : mod_;
        const auto t = cp::mcDpskFrameTiming(m, mc_carriers_, mc_sps_, 1);
        return cp::mcDpskBurstAirtimeMs(t, 1);
    }
    if (narrow()) {
        return cp::narrowOFDMFrameTiming(Modulation::QPSK, CodeRate::R1_4, 1).data_ms +
               cp::kNarrowOFDMFullAnchorExtraMs;
    }
    return cp::wideOFDMBurstAirtimeMs(Modulation::QPSK, CodeRate::R1_4, 1, 1);
}

inline uint32_t Station::burstAirtimeMs(size_t n) const {
    if (sessionOnMcDpsk()) {
        const auto t = cp::mcDpskFrameTiming(mod_, mc_carriers_, mc_sps_, cw_);
        return cp::mcDpskBurstAirtimeMs(t, n);
    }
    if (narrow()) {
        return static_cast<uint32_t>(n) * cp::narrowOFDMFrameTiming(mod_, rate_, cw_).data_ms +
               cp::kNarrowOFDMFullAnchorExtraMs;
    }
    return cp::wideOFDMBurstAirtimeMs(mod_, rate_, n, cw_);
}

inline void Station::queueAir(Air a) {
    const uint32_t airtime = static_cast<uint32_t>(a.end);  // a.end carries the airtime until here
    a.start = keyAt(airtime);
    a.end = a.start + airtime;
    h_.put(index_, std::move(a));
}

inline void Station::install() {
    auto& e = *eng_;
    namespace fs = std::filesystem;
    rx_dir_ = (fs::temp_directory_path() /
               ("ultra_n3_" + setup_.call + "_" + std::to_string(reinterpret_cast<uintptr_t>(this))))
                  .string();
    std::error_code ec;
    fs::create_directories(rx_dir_, ec);
    e.setReceiveDirectory(rx_dir_);
    e.setOwnTxReleaseMs(cp::ownTxReleaseMs(setup_.vox_hang_ms));

    e.setTxDataCallback([this](const Bytes& data, bool) {
        Air a;
        a.kind = AirKind::Frame;
        a.frames = {data};
        a.mcdpsk = sessionOnMcDpsk() || robust_once_ != Modulation::AUTO;
        a.mode = a.mcdpsk ? protocol::WaveformMode::MC_DPSK : mode_;
        a.mod = robust_once_ != Modulation::AUTO ? robust_once_ : mod_;
        a.end = controlAirtimeMs(data, a.mcdpsk);
        robust_once_ = Modulation::AUTO;
        char buf[96];
        std::snprintf(buf, sizeof(buf), "tx %s %s %u ms", frameName(data).c_str(),
                      a.mcdpsk ? "mcdpsk" : "ofdm", static_cast<unsigned>(a.end));
        h_.log(tag(), buf);
        queueAir(std::move(a));
    });
    e.setTransmitBurstCallback([this](const std::vector<Bytes>& frames, uint16_t group_seq,
                                      uint8_t anchor) {
        Air a;
        a.kind = AirKind::Burst;
        a.frames = frames;
        a.group_seq = group_seq;
        a.mcdpsk = sessionOnMcDpsk();
        a.mode = a.mcdpsk ? protocol::WaveformMode::MC_DPSK : mode_;
        a.mod = mod_;
        a.rate = rate_;
        a.cw = cw_;
        a.end = burstAirtimeMs(frames.size());
        char buf[128];
        std::snprintf(buf, sizeof(buf), "tx burst w%04x x%zu %s %s cw%d anchor%u %u ms",
                      static_cast<unsigned>(group_seq), frames.size(), modulationToString(mod_),
                      a.mcdpsk ? "" : codeRateToString(rate_), cw_, static_cast<unsigned>(anchor),
                      static_cast<unsigned>(a.end));
        h_.log(tag(), buf);
        queueAir(std::move(a));
    });
    e.setTransmitToneBurstAckCallback([this](const tba::ToneBurstAckPayload& p, bool complete) {
        Air a;
        a.kind = AirKind::ToneAck;
        a.payload = p;
        a.symbol_ms = tba::capSymbolMsToRung(staircase_.choose().symbol_ms,
                                             eng_->toneAckMaxSymbolMs());
        a.end = a.symbol_ms * tba::kTotalSymbols;
        char buf[128];
        // The receiver's absolute rung word: [rate_hint(3) | rung_cmd(2)] (Connection's SACK emit).
        std::snprintf(buf, sizeof(buf), "tx tone-ack g%u mask %04x word %u%s %u ms",
                      static_cast<unsigned>(p.group_seq), static_cast<unsigned>(p.frame_mask),
                      static_cast<unsigned>((p.rate_hint & 7u) | ((p.rung_cmd & 3u) << 3)),
                      complete ? "" : " partial",
                      static_cast<unsigned>(a.end));
        h_.log(tag(), buf);
        queueAir(std::move(a));
    });
    e.setTransmitConnectAckToneCallback(
        [this](const tba::ToneBurstAckPayload& p, uint16_t domain, uint32_t robust_frame_ms,
               uint32_t, bool) -> bool {
            const uint32_t symbol_ms = staircase_.choose().symbol_ms;
            const uint32_t tone_ms = symbol_ms * tba::kTotalSymbols;
            if (tone_ms >= robust_frame_ms) return false;
            Air a;
            a.kind = AirKind::ConnectAckTone;
            a.payload = p;
            a.symbol_ms = symbol_ms;
            a.crc_domain = domain;
            a.end = tone_ms;
            h_.log(tag(), "tx connect-ack-tone " + std::to_string(tone_ms) + " ms");
            queueAir(std::move(a));
            return true;
        });
    e.setExpectConnectAckToneCallback(
        [this](uint16_t domain, uint32_t, bool) { expected_connect_ack_domain_ = domain; });
    e.setArmToneBurstAckMonitorCallback([](uint32_t) {});

    e.setModeNegotiatedCallback([this](protocol::WaveformMode m) {
        mode_ = m;
        h_.log(tag(), std::string("mode ") + protocol::waveformModeToString(m));
    });
    e.setWaveformCrossingCallback([this](protocol::WaveformMode m, Modulation mod, CodeRate rate,
                                         int cw, int nc, int sps) {
        mode_ = m;
        mod_ = mod;
        rate_ = rate;
        cw_ = cw;
        if (nc > 0) mc_carriers_ = nc;
        if (sps > 0) mc_sps_ = sps;
        h_.log(tag(), std::string("cross ") + protocol::waveformModeToString(m) + " " +
                          modulationToString(mod) + " " + codeRateToString(rate));
    });
    e.setDataModeChangedCallback([this](Modulation mod, CodeRate rate, int cw, float, float,
                                        int nc, int sps, bool) {
        mod_ = mod;
        rate_ = rate;
        cw_ = cw;
        if (nc > 0) mc_carriers_ = nc;
        if (sps > 0) mc_sps_ = sps;
        h_.log(tag(), std::string("data-mode ") + modulationToString(mod) + " " +
                          codeRateToString(rate) + " cw" + std::to_string(cw));
    });
    e.setConnectionChangedCallback([this](protocol::ConnectionState s, const std::string& remote) {
        const bool now_connected = s == protocol::ConnectionState::CONNECTED;
        if (!now_connected && s == protocol::ConnectionState::DISCONNECTED) {
            mode_ = protocol::WaveformMode::MC_DPSK;
            mod_ = Modulation::DBPSK;
            rx_rung_known_ = false;
        }
        connected_ = now_connected;
        h_.log(tag(), std::string("state ") + stateName(s) + " " + remote);
    });
    e.setRobustControlOnceCallback([this](Modulation m) { robust_once_ = m; });
    e.setPeerTxReleaseCallback([this](uint32_t ms) { peer_release_ms_ = ms; });
    e.setChannelBusyQuery([this] {
        const int peer = 1 - index_;
        if (h_.onAirNow(peer)) return true;
        const uint64_t end = h_.lastAirEnd(peer);
        return end > 0 && h_.nowMs() < end + peer_release_ms_;
    });
    e.setRxActivityQuery([this](uint32_t within_ms) {
        const int peer = 1 - index_;
        if (h_.onAirNow(peer)) return true;
        const uint64_t end = h_.lastAirEnd(peer);
        return end > 0 && h_.nowMs() <= end + within_ms;
    });
    e.setFileReceivedCallback([this](const std::string&, bool ok, const std::string& err) {
        h_.log(tag(), std::string("file-received ") + (ok ? "ok" : "FAIL " + err));
    });
    e.setFileSentCallback([this](bool ok, const std::string& err) {
        h_.log(tag(), std::string("file-sent ") + (ok ? "ok" : "FAIL " + err));
    });
    e.setMessageReceivedCallback([this](const std::string& from, const std::string& text) {
        h_.log(tag(), "message from " + from + ": " + text);
    });
}

// ── delivery ───────────────────────────────────────────────────────────────────
inline void Harness::feedFrameSnr(Station& rx, const Bytes& frame, bool mcdpsk) {
    auto& e = *rx.eng_;
    const SNRSource src = mcdpsk ? SNRSource::MCDPSK_IN_BAND : SNRSource::OFDM_BROADBAND;
    // The decoder measures a fading index on an OFDM frame and on the MC-DPSK handshake frames (the
    // CONNECT family, sessionFadingIndex), none on an MC-DPSK DATA frame. (Until 2026-12-11 every
    // MC-DPSK frame here carried none, so the harness's handshake was unmeasured.)
    const bool handshake_frame = mcdpsk && v2::ConnectFrame::deserialize(frame).has_value();
    const float fading = (mcdpsk && !handshake_frame) ? NAN : ch_.fading_index;
    const float reading = ch_.snr_db + (mcdpsk ? ch_.mcdpsk_reading_offset_db : 0.0f);
    if (!e.rxFrameMeasuresOurLink(frame)) return;
    // The staircase reads the frame's channel SNR (the dial), a frame of this link only.
    rx.staircase_.noteFrame(ch_.snr_db, fading);
    if (e.shouldUseRxFrameForChannelQuality(frame)) {
        e.setChannelQuality(reading, fading, src, mcdpsk);
    } else {
        e.setMeasuredSNR(reading, src, mcdpsk);
    }
    // The frame's channel SNR (INV-SNR-SCALE-001): certified within ~0.5 dB of the dial on every
    // span, so the harness gives the dial itself.
    ultra::snr_scale::ChannelSnr channel;
    channel.db = ch_.snr_db;
    channel.lo_db = -30.0f;
    channel.hi_db = 50.0f;
    channel.status = ultra::snr_scale::ChannelStatus::Measured;
    e.addChannelSnr(channel, mcdpsk ? ultra::ReadingLevel::McDpskControl : ultra::ReadingLevel::Ofdm);
}

inline void Harness::deliverFinished() {
    for (size_t i = 0; i < air_.size();) {
        if (air_[i].air.end > now_ms_) {
            ++i;
            continue;
        }
        InFlight f = std::move(air_[i]);
        air_.erase(air_.begin() + static_cast<std::ptrdiff_t>(i));
        Station& rx = *stations_[1 - f.from];
        const auto& a = f.air;
        const char* why = nullptr;
        if (rx.deafDuring(a.start, a.end)) why = "deaf (own transmitter)";
        else if (inOutage(a.start, a.end)) why = "outage";
        if (why) {
            std::string what = a.kind == Station::AirKind::Frame   ? frameName(a.frames[0])
                               : a.kind == Station::AirKind::Burst ? std::string("burst")
                               : a.kind == Station::AirKind::ToneAck ? "tone-ack"
                                                                    : "connect-ack-tone";
            log(rx.tag(), "lost " + what + ": " + why);
            continue;
        }
        deliver(rx, a);
    }
}

inline void Harness::deliver(Station& rx, const Station::Air& a) {
    auto& e = *rx.eng_;
    using K = Station::AirKind;
    if (a.kind == K::ToneAck || a.kind == K::ConnectAckTone) {
        tba::ToneBurstAckDetection d;
        d.payload = a.payload;
        d.symbol_ms_used = a.symbol_ms;
        d.noise_ratio = 10.0f;
        if (a.kind == K::ConnectAckTone) {
            if (!e.connectAckToneExpected() || rx.expected_connect_ack_domain_ != a.crc_domain) {
                log(rx.tag(), "ignored connect-ack-tone (not listening)");
                return;
            }
            log(rx.tag(), "rx connect-ack-tone");
            e.onToneBurstAck(d);
            return;
        }
        if (frameLost()) {
            log(rx.tag(), "lost tone-ack: loss");
            return;
        }
        if (!e.isToneBurstAckCandidatePlausible(a.payload)) {
            log(rx.tag(), "ignored tone-ack (implausible)");
            return;
        }
        char buf[80];
        std::snprintf(buf, sizeof(buf), "rx tone-ack g%u mask %04x",
                      static_cast<unsigned>(a.payload.group_seq),
                      static_cast<unsigned>(a.payload.frame_mask));
        log(rx.tag(), buf);
        if (!e.onToneBurstAck(d)) log(rx.tag(), "tone-ack matched no group");
        return;
    }
    // Dual-listen: a connected wideband station follows a frame on its other waveform first.
    if (rx.connected_ && !rx.narrow() && a.mode != rx.mode_) {
        e.noteRxWaveform(a.mode);
    }
    if (a.kind == K::Frame) {
        const Bytes& f = a.frames[0];
        if (frameLost()) {
            log(rx.tag(), "lost " + frameName(f) + ": loss");
            return;
        }
        log(rx.tag(), "rx " + frameName(f));
        e.noteRxFrameMcDpsk(a.mcdpsk, a.mcdpsk ? a.mod : Modulation::AUTO);
        if (a.mcdpsk) e.noteRxMcDpskModulation(a.mod);
        feedFrameSnr(rx, f, a.mcdpsk);
        e.noteInboundCallBandwidth(f, false);
        e.onRxData(f, true);
        return;
    }
    // A burst.
    std::vector<bool> ok(a.frames.size());
    std::vector<float> evm(a.frames.size(), ch_.snr_db);
    for (size_t i = 0; i < a.frames.size(); ++i) {
        if (!a.mcdpsk) {
            evm[i] = frameEvmDb(frameSnrDb(), a.mod);
            ok[i] = !frameLost() && frameDecodes(evm[i], a.mod, a.rate);
        } else {
            ok[i] = !frameLost();
        }
    }
    const size_t n_ok = static_cast<size_t>(std::count(ok.begin(), ok.end(), true));
    // The descriptor (streaming_ofdm_decode.cpp): its anchor word names the sender's window; the
    // group's seq is the anchor's base, mod 64.
    const auto anchor = protocol::descriptor_window_anchor::unpack(a.group_seq);
    const uint16_t group_seq =
        anchor.present ? static_cast<uint16_t>(anchor.base_low & 0x3Fu) : a.group_seq;
    char buf[96];
    std::snprintf(buf, sizeof(buf), "rx burst g%u %zu/%zu", static_cast<unsigned>(group_seq),
                  n_ok, a.frames.size());
    log(rx.tag(), buf);
    if (a.mcdpsk) {
        size_t delivered = 0;
        for (size_t i = 0; i < a.frames.size(); ++i) {
            if (!ok[i]) {
                e.noteRxMcDpskFrameLost(static_cast<int>(a.mod));
                continue;
            }
            const bool last = i + 1 == a.frames.size();
            e.noteRxFrameMcDpsk(true, a.mod);
            e.noteRxMcDpskModulation(a.mod);
            feedFrameSnr(rx, a.frames[i], true);
            e.onRxData(a.frames[i], last);
            ++delivered;
        }
        if (!ok.back() && delivered > 0) e.onMcDpskBurstTailLost(static_cast<int>(delivered));
        return;
    }
    if (anchor.present) e.noteBurstWindowAnchor(anchor.epoch, anchor.base_low);
    if (!rx.rx_rung_known_ || rx.rx_mod_ != a.mod || rx.rx_rate_ != a.rate || rx.rx_cw_ != a.cw) {
        rx.rx_rung_known_ = true;
        rx.rx_mod_ = a.mod;
        rx.rx_rate_ = a.rate;
        rx.rx_cw_ = a.cw;
        e.onDescriptorModeChange(a.mod, a.rate, a.cw);
    }
    std::vector<Bytes> frames;
    uint16_t mask = 0;
    for (size_t i = 0; i < a.frames.size(); ++i) {
        if (!ok[i]) continue;
        frames.push_back(a.frames[i]);
        mask = static_cast<uint16_t>(mask | (1u << i));
    }
    const bool all_ok = n_ok == a.frames.size();
    rx.staircase_.noteFrame(ch_.snr_db, ch_.fading_index);
    e.noteBurstChannelMeasured();
    e.setBurstFrameEvms(evm);  // one per physical frame, failed ones included (the decoder's form)
    e.setBurstFrameTemporalCvs({});
    e.onBurstGroupReceived(group_seq, frames, all_ok, all_ok ? 0.9f : 0.0f, mask,
                           static_cast<uint8_t>(a.frames.size()), true);
}

}  // namespace protocol_harness
}  // namespace ultra
