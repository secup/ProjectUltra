#pragma once

#include "protocol/waveform_selection.hpp"
#include "ultra/types.hpp"

#include <algorithm>
#include <cctype>
#include <optional>
#include <string>

namespace ultra::tools::cli {

enum class AllowAuto {
    No,
    Yes
};

enum class AllowExperimentalModulation {
    No,
    Yes
};

enum class BareOFDMMode {
    Reject,
    Chirp
};

inline std::string normalizedToken(std::string value) {
    std::replace(value.begin(), value.end(), '-', '_');
    for (char& c : value) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return value;
}

inline const char* codeRateChoices(AllowAuto allow_auto = AllowAuto::No) {
    return allow_auto == AllowAuto::Yes
        ? "auto, r1_4, r1_2, r2_3, r3_4"
        : "r1_4, r1_2, r2_3, r3_4";
}

inline const char* modulationChoices(
    AllowAuto allow_auto = AllowAuto::No,
    AllowExperimentalModulation allow_experimental = AllowExperimentalModulation::Yes) {
    if (allow_experimental == AllowExperimentalModulation::No) {
        return allow_auto == AllowAuto::Yes ? "auto, dqpsk" : "dqpsk";
    }
    return allow_auto == AllowAuto::Yes
        ? "auto, dqpsk, d8psk, dbpsk, qpsk, bpsk, 8psk, qam8, qam16, qam32, qam64"
        : "dqpsk, d8psk, dbpsk, qpsk, bpsk, 8psk, qam8, qam16, qam32, qam64";
}

inline std::optional<CodeRate> parseCodeRate(const std::string& value,
                                             AllowAuto allow_auto = AllowAuto::No) {
    const std::string v = normalizedToken(value);
    if (allow_auto == AllowAuto::Yes && v == "auto") return CodeRate::AUTO;
    if (v == "r1_4" || v == "1/4") return CodeRate::R1_4;
    if (v == "r1_2" || v == "1/2") return CodeRate::R1_2;
    if (v == "r2_3" || v == "2/3") return CodeRate::R2_3;
    if (v == "r3_4" || v == "3/4") return CodeRate::R3_4;
    return std::nullopt;
}

inline std::optional<Modulation> parseModulation(const std::string& value,
                                                 AllowAuto allow_auto = AllowAuto::No,
                                                 AllowExperimentalModulation allow_experimental =
                                                     AllowExperimentalModulation::Yes) {
    const std::string v = normalizedToken(value);
    if (allow_auto == AllowAuto::Yes && v == "auto") return Modulation::AUTO;
    if (v == "dqpsk") return Modulation::DQPSK;
    if (allow_experimental == AllowExperimentalModulation::No) return std::nullopt;
    if (v == "d8psk") return Modulation::D8PSK;
    if (v == "dbpsk") return Modulation::DBPSK;
    if (v == "qpsk") return Modulation::QPSK;
    if (v == "bpsk") return Modulation::BPSK;
    if (v == "8psk" || v == "qam8" || v == "8qam") return Modulation::QAM8;
    if (v == "qam16" || v == "16qam") return Modulation::QAM16;
    if (v == "qam32" || v == "32qam") return Modulation::QAM32;
    if (v == "qam64" || v == "64qam") return Modulation::QAM64;
    return std::nullopt;
}

inline bool isExpertOnlyModulation(Modulation mod) {
    return mod != Modulation::AUTO && mod != Modulation::DQPSK;
}

inline std::optional<protocol::WaveformMode> parseWaveformMode(
    const std::string& value,
    BareOFDMMode bare_ofdm = BareOFDMMode::Reject,
    AllowAuto allow_auto = AllowAuto::No) {
    const std::string v = normalizedToken(value);
    if (allow_auto == AllowAuto::Yes && v == "auto") return protocol::WaveformMode::AUTO;
    if (v == "mc_dpsk" || v == "mcdpsk" || v == "dpsk") return protocol::WaveformMode::MC_DPSK;
    if (v == "ofdm_chirp" || v == "chirp") return protocol::WaveformMode::OFDM_CHIRP;
    if (v == "ofdm_narrow" || v == "narrow") return protocol::WaveformMode::OFDM_NARROW;
    if (v == "ofdm") {
        if (bare_ofdm == BareOFDMMode::Chirp) return protocol::WaveformMode::OFDM_CHIRP;
    }
    return std::nullopt;
}

}  // namespace ultra::tools::cli
