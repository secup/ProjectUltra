#pragma once

// The short-call comparison (docs/study/short_call, question 2). Each trial reads
// one frame 3, and outside the pilot a signature on the very same channel draw.

#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "engine/receiver_request.hpp"
#include "engine/station_settings.hpp"
#include "fec/codec.hpp"
#include "robust_fer/frame.hpp"
#include "robust_fer/reception.hpp"
#include "robust_fer/traffic.hpp"
#include "rx/rx_event.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sync/chirp.hpp"
#include "wire/control_frame.hpp"
#include "wire/signature.hpp"

namespace ultra::robustfer {

struct ShortPoint {
    std::optional<wire::SignatureKind> role;  // empty for frame 3 alone (the pilot)
    wire::ControlCode code;
    std::optional<sim::FadingProfile> fading;
    double snr_db;
};

struct ShortResult {
    std::optional<bool> signature;
    bool frame3;
};

class ShortRunner {
   public:
    explicit ShortRunner(const ShortPoint& point) : point_(point) {}
    ShortResult run(std::uint64_t seed) const;

   private:
    ShortPoint point_;
};

// A short-call frame as its sender puts it on the air, and what the station receiving it awaits.
struct ShortFrame {
    engine::AcceptanceRequest request;
    fec::CodeSpec code;
    std::vector<std::uint8_t> info;
    std::vector<float> audio;
    bool to_caller = false;  // the caller receives it (the answer signature, frame 4)
    sync::ChirpLength chirp = sync::ChirpLength::Full;
};

// The call's signature: Call (frame 1, heard by the callee) or Answer (frame 2, by the caller,
// naming frame 3's `code`).
ShortFrame shortSignature(wire::SignatureKind role, wire::ControlCode code,
                          const sim::Random& trial, const TrialStations& stations);
// Frame 3 (ShortConnect, caller to callee) and frame 4 (ShortConnectAck, callee to caller) at
// `code` behind `chirp`, their fields drawn from `trial` (one call seq for both).
ShortFrame shortConnect(wire::ControlCode code, const sim::Random& trial,
                        const TrialStations& stations,
                        sync::ChirpLength chirp = sync::ChirpLength::Full);
ShortFrame shortConnectAck(wire::ControlCode code, const sim::Random& trial,
                           const TrialStations& stations,
                           sync::ChirpLength chirp = sync::ChirpLength::Full);

// `sent` through `channel` to the station awaiting it, under its acceptance, its receiver built
// as StationCore builds one (both chirp lengths); on_link sees the link's truth first.
Reception readShort(const ShortFrame& sent, const TrialStations& stations,
                    const FrameSetup& channel, std::uint64_t seed,
                    const std::function<void(const sim::LinkTruth&)>& on_link = {});
// The receiving station's card period: the latest a live report lags its push.
SampleTime shortPeriod(const FrameSetup& channel);
// The station receiving `sent`: its settings, as the sweeps' radios give them.
engine::StationSettings shortStation(const ShortFrame& sent, const TrialStations& stations,
                                     const FrameSetup& channel, std::uint64_t seed);
// Its receiver as StationCore builds one: both chirp lengths, the short call's report lag, at
// sent's acceptance from sample 0.
rx::RobustReceiver shortReceiver(const ShortFrame& sent, const engine::StationSettings& settings);

// The first live acceptance must match every field and arrive within the station's receive
// envelope, its frame as long as `chirp` makes it. Only the scorer sees the sent information.
const rx::RxEvent* shortAccepted(const Reception& heard, const fec::CodeSpec& code,
                                 std::span<const std::uint8_t> sent, SampleTime period,
                                 sync::ChirpLength chirp = sync::ChirpLength::Full);
// Whether `event` decodes the short call frame `sent` was, by code (the frame's fields).
bool isShortFrame(const rx::RxEvent& event, const fec::CodeSpec& code,
                  std::span<const std::uint8_t> sent);
bool shortDecoded(const Reception& heard, const fec::CodeSpec& code,
                  std::span<const std::uint8_t> sent, SampleTime period,
                  sync::ChirpLength chirp = sync::ChirpLength::Full);

void checkShortPair();

}  // namespace ultra::robustfer
