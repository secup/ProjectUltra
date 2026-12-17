#pragma once

// An independent foreign transmission for docs/study/short_call, question 1.
// Draw the opportunity before the receiver runs, including those it never hears.

#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

#include "base/rung.hpp"
#include "robust_fer/foreign.hpp"
#include "wire/control_frame.hpp"
#include "wire/signature.hpp"
#include "wire/station.hpp"

namespace ultra::robustfer {

// One pair per trial. The mixture excludes the listener and its silent peer.
// The paired comparison uses the very same caller and callee for both frames.
struct TrialStations {
    wire::Callsign caller;
    wire::Callsign callee;
    bool operator==(const TrialStations&) const = default;
};

TrialStations drawStations(std::uint64_t seed);

struct DataMember {
    RungCode rung;
    std::uint64_t seed;
    std::uint32_t key;
};

struct FullControl {
    wire::ControlFrame frame;
    std::uint32_t callee_key;
};

using Traffic = std::variant<DataMember, FullControl, wire::Signature>;

enum class ForeignKind : std::uint8_t {
    Mixture,
    Opposite,
    OneBit,
    Classes,
    NearFar,
    TwoCallers,
    Legacy
};

struct Overlap {
    wire::Signature signature;
    double snr_db;
    bool wanted;
};

struct Opportunity {
    Listening listener;
    double snr_db;
    Traffic traffic;
    std::optional<Overlap> other{};
};

Opportunity drawMixture(std::uint64_t seed);
Opportunity drawForeign(ForeignKind kind, std::uint64_t seed);
std::vector<float> trafficAudio(const Traffic& traffic);

void checkTraffic();

}  // namespace ultra::robustfer
