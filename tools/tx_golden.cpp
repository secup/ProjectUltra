// tx_golden: a fingerprint of everything the transmitter sends.
//
// The replay corpus checks only the receiver. This tool pins the other half: it renders every
// transmission ModemEngine keys (each TX entry point x waveform x rung x VOX, plus the frontends'
// level normalizers) from a fresh engine in the state a session sends it from, and prints one line
// per case:
//
//   <case> n=<samples> lead=<first non-zero sample> peak=<max |x|> rms=<rms>
//          hash=<FNV-1a 64 of the float bit patterns>
//
// Uses:
//   tx_golden                      print the manifest (compare two builds on ONE machine: a
//                                  behaviour-neutral TX change must leave every line identical)
//   tx_golden --check REF          compare with a committed reference: sample counts and lead-ins exactly,
//                                  peak and RMS within float tolerance, hashes ignored (they differ
//                                  across compilers and math libraries); also renders every case
//                                  twice and fails if the two renders differ (determinism)
//   tx_golden --dump DIR           also write each case's audio as raw float32 (diagnosing a diff)
//
// The manifest is only comparable with no ULTRA_* switch set (they change the TX chain): the tool
// refuses to run with one unless --allow-env.

#include "gui/modem/modem_engine.hpp"
#include "protocol/connect_ack_tone.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/mcdpsk_frame.hpp"
#include "protocol/waveform_selection.hpp"
#include "ultra/logging.hpp"
#include "ultra/tx_burst_normalization.hpp"
#include "ultra/types.hpp"
#include "waveform/tone_burst_ack/tone_burst_constants.hpp"
#include "waveform/tone_burst_ack/tone_burst_payload.hpp"

#include <algorithm>
#include <cinttypes>
#include <cstdint>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#if defined(_WIN32)
#define TXG_ENVIRON _environ
#else
extern char** environ;
#define TXG_ENVIRON environ
#endif

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;
namespace cp = ultra::protocol::connection_policy;
namespace tba = ultra::waveform::tone_burst_ack;

namespace {

constexpr const char* kLocal = "VE2ABC";
constexpr const char* kPeer = "W1AW";

struct Fingerprint {
    size_t n = 0;
    size_t lead = 0;  // index of the first non-zero sample: the silent lead-in the radio keys over
    float peak = 0.0f;
    double rms = 0.0;
    uint64_t hash = 0;
};

Fingerprint fingerprint(const std::vector<float>& x) {
    Fingerprint f;
    f.n = x.size();
    while (f.lead < x.size() && x[f.lead] == 0.0f) ++f.lead;
    uint64_t h = 1469598103934665603ULL;
    double sum_sq = 0.0;
    for (float v : x) {
        uint32_t bits = 0;
        std::memcpy(&bits, &v, sizeof(bits));
        for (int b = 0; b < 4; ++b) {
            h ^= (bits >> (8 * b)) & 0xFFu;
            h *= 1099511628211ULL;
        }
        f.peak = std::max(f.peak, std::fabs(v));
        sum_sq += static_cast<double>(v) * v;
    }
    f.hash = h;
    f.rms = x.empty() ? 0.0 : std::sqrt(sum_sq / static_cast<double>(x.size()));
    return f;
}

// Deterministic payload bytes (no RNG state shared between cases).
Bytes payloadBytes(size_t n, uint32_t seed) {
    Bytes out(n);
    uint32_t s = seed * 2654435761u + 12345u;
    for (size_t i = 0; i < n; ++i) {
        s = s * 1664525u + 1013904223u;
        out[i] = static_cast<uint8_t>(s >> 24);
    }
    return out;
}

std::string modTag(Modulation m) {
    switch (m) {
        case Modulation::QPSK: return "qpsk";
        case Modulation::QAM8: return "8psk";
        case Modulation::QAM16: return "16qam";
        case Modulation::QAM32: return "32qam";
        case Modulation::QAM64: return "64qam";
        case Modulation::MFSK16: return "16fsk";
        case Modulation::MFSK16_FAST: return "16fskf";
        case Modulation::DQPSK: return "dqpsk";
        case Modulation::DBPSK: return "dbpsk";
        default: return "mod" + std::to_string(static_cast<int>(m));
    }
}

std::string rateTag(CodeRate r) {
    switch (r) {
        case CodeRate::R1_4: return "r14";
        case CodeRate::R1_3: return "r13";
        case CodeRate::R1_2: return "r12";
        case CodeRate::R2_3: return "r23";
        case CodeRate::R3_4: return "r34";
        case CodeRate::R5_6: return "r56";
        default: return "rate" + std::to_string(static_cast<int>(r));
    }
}

// A fresh engine per case: no state leaks from one case into the next.
std::unique_ptr<ModemEngine> freshEngine(bool vox) {
    auto m = std::make_unique<ModemEngine>();
    m->setLogPrefix("TXG");
    m->setLocalCallsign(kLocal);
    if (vox) m->setOwnVoxKeying(true);
    return m;
}

void joinMcDpsk(ModemEngine& m, cp::LadderRung rung) {
    const Modulation mod = rung.modulation;
    m.setMCDPSKProfile(rung.num_carriers, rung.samples_per_symbol,
                       (mod == Modulation::DBPSK || isMfskModulation(mod)) ? 1 : 2);
    m.joinConnectedSession(protocol::WaveformMode::MC_DPSK, mod, rung.code_rate);
    m.setDataMode(mod, rung.code_rate);
    m.setFixedFrameCodewords(rung.cw_count);
    m.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
}

void joinOfdm(ModemEngine& m, protocol::WaveformMode mode, Modulation mod, CodeRate rate) {
    if (mode == protocol::WaveformMode::OFDM_NARROW) m.setNarrowbandControl(true);
    m.joinConnectedSession(mode, mod, rate);
    m.setCarrierLdpcInterleaver(true);  // every session negotiates PHY_MASK_V1
    m.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
}

std::vector<Bytes> mcDpskFrames(const cp::LadderRung& rung, int count, uint16_t seq0) {
    const size_t cap = protocol::mcdpsk_frame::payloadCapacity(rung.cw_count, rung.code_rate);
    std::vector<Bytes> frames;
    for (int i = 0; i < count; ++i) {
        frames.push_back(v2::DataFrame::makeData(kLocal, kPeer, static_cast<uint16_t>(seq0 + i),
                                                 payloadBytes(cap, seq0 + i))
                             .serialize());
    }
    return frames;
}

std::vector<Bytes> ofdmFrames(ModemEngine& m, CodeRate rate, int count, uint16_t seq0) {
    const int cw = m.getFixedFrameCodewords();
    const size_t cap = v2::getFixedFramePayloadCapacity(rate, cw);
    std::vector<Bytes> frames;
    for (int i = 0; i < count; ++i) {
        frames.push_back(v2::makeFixedDataFrame(kLocal, kPeer, static_cast<uint16_t>(seq0 + i),
                                                payloadBytes(cap, 100u + seq0 + i), rate, cw)
                             .serialize());
    }
    return frames;
}

tba::ToneBurstAckPayload ackPayload() {
    tba::ToneBurstAckPayload p;
    p.group_seq = 17;
    p.frame_mask = 0xB5F3;
    p.rate_hint = 5;
    p.rung_cmd = 1;
    p.drive_advisory = 1;
    p.move_epoch = 2;
    return p;
}

using Case = std::pair<std::string, std::function<std::vector<float>()>>;

std::vector<Case> buildCases() {
    std::vector<Case> cases;
    auto add = [&](std::string name, std::function<std::vector<float>()> fn) {
        cases.emplace_back(std::move(name), std::move(fn));
    };

    for (bool vox : {false, true}) {
        const std::string v = vox ? "_vox" : "";

        // ---- Calling and handshake, not connected -------------------------------------------
        for (bool narrow : {false, true}) {
            const std::string b = narrow ? "nb" : "wb";
            auto idle = [vox, narrow]() {
                auto m = freshEngine(vox);
                if (narrow) m->setNarrowbandControl(true);
                return m;
            };
            add("ping_" + b + v, [idle] { return idle()->transmitPing(); });
            add("chirp_probe_" + b + v, [idle] { return idle()->transmitChirpProbe(); });
            add("connect_first_" + b + v, [idle] {
                auto m = idle();
                return m->transmit(v2::ConnectFrame::makeConnect(kLocal, kPeer, 0xFF, 0x00).serialize());
            });
            add("connect_retry_" + b + v, [idle] {
                auto m = idle();
                const Bytes f = v2::ConnectFrame::makeConnect(kLocal, kPeer, 0xFF, 0x00).serialize();
                (void)m->transmit(f);
                return m->transmit(f);
            });
            add("disconnect_idle_" + b + v, [idle] {
                return idle()->transmit(v2::ControlFrame::makeDisconnect(kLocal, kPeer).serialize());
            });
            add("connect_ack_tone_" + b + v, [idle, narrow] {
                const uint16_t domain = v2::connectAckCrcDomain(v2::hashCallsign(kPeer),
                                                                v2::hashCallsign(kLocal));
                return idle()->transmitConnectAckTone(ackPayload(), tba::kBaselineSymbolMs, domain,
                                                      narrow);
            });
        }

        // ---- Connected MC-DPSK: every session rung -----------------------------------------
        for (auto id : {protocol::LadderRungId::ROBUST_LOW, protocol::LadderRungId::ROBUST_MID,
                        protocol::LadderRungId::ROBUST}) {
            const cp::LadderRung rung = cp::ladderRungForId(id);
            const std::string t = "mc_" + modTag(rung.modulation);
            auto session = [vox, rung]() {
                auto m = freshEngine(vox);
                joinMcDpsk(*m, rung);
                return m;
            };
            add(t + "_data" + v, [session, rung] {
                return session()->transmit(mcDpskFrames(rung, 1, 1)[0]);
            });
            add(t + "_burst3" + v, [session, rung] {
                return session()->transmitBurst(mcDpskFrames(rung, 3, 4), 5);
            });
            add(t + "_ack_ctl" + v, [session] {
                return session()->transmit(v2::ControlFrame::makeAck(kLocal, kPeer, 9).serialize());
            });
            add(t + "_ident" + v, [session] {
                return session()->renderStationIdent(
                    v2::ControlFrame::makeIdent(kLocal, kPeer).serialize());
            });
            // The tone ACK's band does not depend on the rung: every staircase step is covered in
            // the OFDM session below, the MC-DPSK session keys the baseline one.
            add(t + "_toneack" + v, [session] {
                return session()->transmitToneBurstAck(ackPayload(), tba::kBaselineSymbolMs);
            });
        }

        // ---- Connected wideband OFDM: every ladder rung -------------------------------------
        std::set<std::pair<int, int>> seen;
        for (const auto& row : protocol::kWideCoherentLadder) {
            if (!seen.insert({static_cast<int>(row.mod), static_cast<int>(row.rate)}).second) continue;
            const Modulation mod = row.mod;
            const CodeRate rate = row.rate;
            const std::string t = "ofdm_" + modTag(mod) + "_" + rateTag(rate);
            auto session = [vox, mod, rate]() {
                auto m = freshEngine(vox);
                joinOfdm(*m, protocol::WaveformMode::OFDM_CHIRP, mod, rate);
                return m;
            };
            add(t + "_data" + v, [session, rate] {
                auto m = session();
                return m->transmit(ofdmFrames(*m, rate, 1, 1)[0]);
            });
            // Three bursts on one engine: the anchor progression a session runs (first groups
            // anchored, later ones structure-acquired).
            for (int k = 1; k <= 3; ++k) {
                add(t + "_burst" + std::to_string(k) + v, [session, rate, k] {
                    auto m = session();
                    std::vector<float> out;
                    for (int i = 1; i <= k; ++i) {
                        out = m->transmitBurst(ofdmFrames(*m, rate, 3, static_cast<uint16_t>(3 * i)),
                                               static_cast<uint16_t>(i));
                    }
                    return out;
                });
            }
            add(t + "_burst_resend" + v, [session, rate] {
                auto m = session();
                (void)m->transmitBurst(ofdmFrames(*m, rate, 3, 3), 1);
                BurstAnchorOptions opt;
                opt.force_full_group_start = true;
                opt.force_full_descriptor = true;
                return m->transmitBurst(ofdmFrames(*m, rate, 2, 3), 2, opt);
            });
        }
        {
            auto session = [vox]() {
                auto m = freshEngine(vox);
                joinOfdm(*m, protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
                return m;
            };
            add("ofdm_ctl_disconnect" + v, [session] {
                return session()->transmit(v2::ControlFrame::makeDisconnect(kLocal, kPeer).serialize());
            });
            add("ofdm_ctl_turnover_light" + v, [session] {
                auto m = session();
                m->transmitNextLight();
                return m->transmit(v2::ControlFrame::makeTurnover(kLocal, kPeer).serialize());
            });
            add("ofdm_ctl_robust_once" + v, [session] {
                auto m = session();
                m->transmitNextOnRobustWaveform(Modulation::MFSK16_FAST);
                return m->transmit(v2::ControlFrame::makeTurnRequest(kLocal, kPeer).serialize());
            });
            add("ofdm_ident" + v, [session] {
                return session()->renderStationIdent(
                    v2::ControlFrame::makeIdent(kLocal, kPeer).serialize());
            });
            for (uint32_t ms : tba::kStaircaseSymbolMs) {
                add("ofdm_toneack_" + std::to_string(ms) + "ms" + v, [session, ms] {
                    return session()->transmitToneBurstAck(ackPayload(), ms);
                });
            }
        }

        // ---- Connected 500 Hz OFDM: every narrowband ladder rung ----------------------------
        for (const auto& row : protocol::kNarrowCoherentLadder) {
            const Modulation mod = row.mod;
            const CodeRate rate = row.rate;
            const std::string t = "nb_" + modTag(mod) + "_" + rateTag(rate);
            auto session = [vox, mod, rate]() {
                auto m = freshEngine(vox);
                joinOfdm(*m, protocol::WaveformMode::OFDM_NARROW, mod, rate);
                return m;
            };
            add(t + "_data" + v, [session, rate] {
                auto m = session();
                return m->transmit(ofdmFrames(*m, rate, 1, 1)[0]);
            });
            for (int k = 1; k <= 3; ++k) {
                add(t + "_burst" + std::to_string(k) + v, [session, rate, k] {
                    auto m = session();
                    const int per_burst =
                        static_cast<int>(cp::narrowOFDMBurstFrames(m->getFixedFrameCodewords()));
                    std::vector<float> out;
                    for (int i = 1; i <= k; ++i) {
                        out = m->transmitBurst(
                            ofdmFrames(*m, rate, per_burst, static_cast<uint16_t>(per_burst * i)),
                            static_cast<uint16_t>(i));
                    }
                    return out;
                });
            }
            add(t + "_burst_steady" + v, [session, rate] {
                auto m = session();
                const int per_burst =
                    static_cast<int>(cp::narrowOFDMBurstFrames(m->getFixedFrameCodewords()));
                // Steady after the anchored first groups (burst 3 is the first warm one).
                (void)m->transmitBurst(ofdmFrames(*m, rate, per_burst, 2), 1);
                (void)m->transmitBurst(ofdmFrames(*m, rate, per_burst, 4), 2);
                BurstAnchorOptions opt;
                opt.steady_delivery = true;
                return m->transmitBurst(ofdmFrames(*m, rate, per_burst, 6), 3, opt);
            });
            add(t + "_toneack" + v, [session] {
                return session()->transmitToneBurstAck(ackPayload(), tba::kBaselineSymbolMs);
            });
        }
    }

    // ---- The frontends' level normalizers on representative bursts ------------------------
    auto wbBurst = [] {
        auto m = freshEngine(false);
        joinOfdm(*m, protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        return m->transmitBurst(ofdmFrames(*m, CodeRate::R1_2, 3, 3), 1);
    };
    auto mcBurst = [] {
        auto m = freshEngine(false);
        const auto rung = cp::ladderRungForId(protocol::LadderRungId::ROBUST);
        joinMcDpsk(*m, rung);
        return m->transmitBurst(mcDpskFrames(rung, 3, 4), 5);
    };
    auto connect = [] {
        auto m = freshEngine(false);
        return m->transmit(v2::ConnectFrame::makeConnect(kLocal, kPeer, 0xFF, 0x00).serialize());
    };
    for (auto& [name, src] : std::vector<std::pair<std::string, std::function<std::vector<float>()>>>{
             {"ofdm_burst", wbBurst}, {"mc_burst", mcBurst}, {"connect", connect}}) {
        add("hwnorm_" + name, [src] {
            auto x = src();
            (void)sim::normalizeTxBurstForHardware(x);
            return x;
        });
        add("refnorm_" + name, [src] {
            auto x = src();
            (void)sim::normalizeTxBurstToReference(x);
            return x;
        });
    }
    return cases;
}

std::string formatLine(const std::string& name, const Fingerprint& f) {
    char buf[256];
    std::snprintf(buf, sizeof(buf), "%s n=%zu lead=%zu peak=%.6f rms=%.7f hash=%016" PRIx64,
                  name.c_str(), f.n, f.lead, static_cast<double>(f.peak), f.rms, f.hash);
    return buf;
}

struct RefLine {
    size_t n = 0;
    size_t lead = 0;
    double peak = 0.0;
    double rms = 0.0;
};

std::map<std::string, RefLine> readReference(const std::string& path, bool& ok) {
    std::map<std::string, RefLine> out;
    std::ifstream in(path);
    ok = static_cast<bool>(in);
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ls(line);
        std::string name, tok;
        ls >> name;
        RefLine r;
        while (ls >> tok) {
            if (tok.rfind("n=", 0) == 0) r.n = std::stoull(tok.substr(2));
            else if (tok.rfind("lead=", 0) == 0) r.lead = std::stoull(tok.substr(5));
            else if (tok.rfind("peak=", 0) == 0) r.peak = std::stod(tok.substr(5));
            else if (tok.rfind("rms=", 0) == 0) r.rms = std::stod(tok.substr(4));
        }
        out[name] = r;
    }
    return out;
}

bool nearlyEqual(double a, double b) {
    return std::fabs(a - b) <= 1e-4 + 2e-3 * std::max(std::fabs(a), std::fabs(b));
}

}  // namespace

int main(int argc, char** argv) {
    std::string check_path, dump_dir;
    bool allow_env = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--check" && i + 1 < argc) check_path = argv[++i];
        else if (a == "--dump" && i + 1 < argc) dump_dir = argv[++i];
        else if (a == "--allow-env") allow_env = true;
        else {
            std::cerr << "usage: tx_golden [--check REF] [--dump DIR] [--allow-env]\n";
            return 2;
        }
    }

    std::vector<std::string> env_set;
    for (char** e = TXG_ENVIRON; e && *e; ++e) {
        if (std::strncmp(*e, "ULTRA_", 6) == 0) env_set.emplace_back(*e);
    }
    if (!env_set.empty() && !allow_env) {
        std::cerr << "tx_golden: ULTRA_* switches change the TX chain; unset them or pass --allow-env:\n";
        for (const auto& e : env_set) std::cerr << "  " << e << "\n";
        return 2;
    }

    setLogLevel(LogLevel::ERROR);
    const auto cases = buildCases();

    std::map<std::string, RefLine> ref;
    if (!check_path.empty()) {
        bool ok = false;
        ref = readReference(check_path, ok);
        if (!ok) {
            std::cerr << "tx_golden: cannot read " << check_path << "\n";
            return 2;
        }
    }

    int failures = 0;
    std::set<std::string> names;
    for (const auto& [name, render] : cases) {
        if (!names.insert(name).second) {
            std::cerr << "DUPLICATE case name " << name << "\n";
            ++failures;
            continue;
        }
        const auto audio = render();
        const Fingerprint f = fingerprint(audio);
        std::cout << formatLine(name, f) << "\n";

        bool finite = true;
        for (float s : audio) finite = finite && std::isfinite(s);
        if (audio.empty() || !finite || f.peak > 1.0f) {
            std::cerr << "BAD " << name << ": " << (audio.empty() ? "empty" : !finite ? "non-finite" : "peak > 1") << "\n";
            ++failures;
        }
        if (!dump_dir.empty()) {
            std::ofstream out(dump_dir + "/" + name + ".f32", std::ios::binary);
            out.write(reinterpret_cast<const char*>(audio.data()),
                      static_cast<std::streamsize>(audio.size() * sizeof(float)));
        }
        if (!check_path.empty()) {
            const Fingerprint again = fingerprint(render());
            if (again.hash != f.hash || again.n != f.n) {
                std::cerr << "NONDETERMINISTIC " << name << "\n";
                ++failures;
            }
            const auto it = ref.find(name);
            if (it == ref.end()) {
                std::cerr << "NEW case not in reference: " << name << "\n";
                ++failures;
            } else if (it->second.n != f.n || it->second.lead != f.lead ||
                       !nearlyEqual(it->second.peak, f.peak) ||
                       !nearlyEqual(it->second.rms, f.rms)) {
                std::cerr << "CHANGED " << name << ": reference n=" << it->second.n
                          << " lead=" << it->second.lead << " peak=" << it->second.peak << " rms=" << it->second.rms
                          << " | now " << formatLine(name, f) << "\n";
                ++failures;
            }
        }
    }
    if (!check_path.empty()) {
        for (const auto& [name, r] : ref) {
            if (!names.count(name)) {
                std::cerr << "MISSING case from reference: " << name << "\n";
                ++failures;
            }
        }
    }
    std::cerr << "tx_golden: " << cases.size() << " cases, " << failures << " failures\n";
    return failures == 0 ? 0 : 1;
}
