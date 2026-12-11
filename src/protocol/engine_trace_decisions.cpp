#include "protocol/engine_trace_decisions.hpp"

#include "protocol/engine_trace_codec.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/rung_catalog.hpp"
#include "protocol/waveform_selection.hpp"
#include "ultra/types.hpp"

#include <cstdio>

namespace ultra {
namespace protocol {
namespace trace {

std::string describeRungWord(uint8_t word) {
    const uint8_t index = word & 0x0F;
    if (index == 0) return "none";
    if (index >= rung::kMcDpskWordBase && index < rung::kMcDpskWordBase + rung::kMcDpskCount) {
        return std::string("mcdpsk:") +
               modulationToString(rung::kMcDpsk[index - rung::kMcDpskWordBase].mod);
    }
    for (const rung::OfdmRung& r : rung::kOfdm) {
        if (r.id == index) {
            return std::string("ofdm:") + modulationToString(r.mod) + " " + codeRateToString(r.rate);
        }
    }
    return "word" + std::to_string(index);
}

std::vector<std::string> extractDecisions(const std::vector<Record>& records) {
    std::vector<std::string> out;
    char line[256];
    for (const Record& rec : records) {
        const unsigned long long t = static_cast<unsigned long long>(rec.t_ms);
        BodyReader r(rec.body);
        switch (rec.kind) {
            case Kind::OutToneAck: {
                const auto p = decodeTonePayload(r);
                const bool complete = r.boolean();
                const uint8_t word = static_cast<uint8_t>((p.rate_hint & 0x7) | ((p.rung_cmd & 0x3) << 3));
                std::snprintf(line, sizeof line,
                              "%llu ack g=%u %s word=%u %s probe=%d advisory=%u complete=%d", t,
                              p.group_seq,
                              p.type == waveform::tone_burst_ack::AckType::Nack ? "NACK" : "ACK", word,
                              describeRungWord(word).c_str(),
                              (word & kRungAuthorityStartupProbeFlag) ? 1 : 0, p.drive_advisory,
                              complete ? 1 : 0);
                break;
            }
            case Kind::OutDataModeChanged: {
                const auto mod = static_cast<Modulation>(r.u8());
                const auto rate = static_cast<CodeRate>(r.u8());
                const int cw = r.i32();
                (void)r.f32();  // the SNR the switch carried: a reading, not the decision
                (void)r.f32();
                const int carriers = r.i32();
                const int sps = r.i32();
                std::snprintf(line, sizeof line, "%llu mode %s %s cw=%d carriers=%d sps=%d", t,
                              modulationToString(mod), codeRateToString(rate), cw, carriers, sps);
                break;
            }
            case Kind::OutWaveformCrossing: {
                const auto mode = static_cast<WaveformMode>(r.u8());
                const auto mod = static_cast<Modulation>(r.u8());
                const auto rate = static_cast<CodeRate>(r.u8());
                const int cw = r.i32();
                const int carriers = r.i32();
                const int sps = r.i32();
                std::snprintf(line, sizeof line, "%llu cross %s %s %s cw=%d carriers=%d sps=%d", t,
                              waveformModeToString(mode), modulationToString(mod),
                              codeRateToString(rate), cw, carriers, sps);
                break;
            }
            case Kind::OutRxRungPrior: {
                const bool valid = r.boolean();
                const auto mod = static_cast<Modulation>(r.u8());
                const auto rate = static_cast<CodeRate>(r.u8());
                const int cw = r.i32();
                if (valid) {
                    std::snprintf(line, sizeof line, "%llu prior %s %s cw=%d", t, modulationToString(mod),
                                  codeRateToString(rate), cw);
                } else {
                    std::snprintf(line, sizeof line, "%llu prior none", t);
                }
                break;
            }
            case Kind::OutDriveAdvisory: {
                const unsigned advisory = r.u8();
                const unsigned group = r.u8();
                std::snprintf(line, sizeof line, "%llu advise %u g=%u", t, advisory, group);
                break;
            }
            case Kind::OutModeNegotiated:
                std::snprintf(line, sizeof line, "%llu negotiate %s", t,
                              waveformModeToString(static_cast<WaveformMode>(r.u8())));
                break;
            case Kind::OutConnectWaveform:
                std::snprintf(line, sizeof line, "%llu connect-waveform %s", t,
                              waveformModeToString(static_cast<WaveformMode>(r.u8())));
                break;
            default:
                continue;
        }
        out.emplace_back(line);
    }
    return out;
}

}  // namespace trace
}  // namespace protocol
}  // namespace ultra
