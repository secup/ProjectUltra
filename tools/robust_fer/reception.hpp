#pragma once

// What the receiver actually reports over the two simulated sound cards. The end of the live
// prefix distinguishes frames available to an answering station from decisions at recording end.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/rx_event.hpp"
#include "sim/air.hpp"

namespace ultra::robustfer {

struct FrameSetup;

struct LiveReport {
    SampleTime at;  // receiver sample count after the push
    double push_s;
    rx::DecodeWork work;
};

struct Reception {
    std::vector<rx::RxEvent> events;
    std::vector<LiveReport> live;         // one per event before finish
    std::vector<LiveReport> work_pushes;  // one per push doing decode work, even without an event
    double chirp_start = 0.0;
    double rx_s = 0.0;
    double longest_push_s = 0.0;  // excluding finish
    double finish_s = 0.0;
    rx::DecodeWork live_work{};
    rx::DecodeWork finish_work{};

    void notePush(const LiveReport& report);
};

// Empty audio is an unkeyed transmitter throughout one noise-only listening window. on_link, if
// given, sees the link's truth before any audio plays (an expectation built from what the
// receiver hears).
Reception throughAir(const FrameSetup& setup, std::uint64_t seed, std::span<const float> audio,
                     rx::RobustReceiver& receiver,
                     const std::function<void(const sim::LinkTruth&)>& on_link = {});

// What a run tells its caller as it goes: the link's truth before any audio plays, and after each
// push that reported events those events and the receiver's sample count (a station's control
// step, which may change the receiver's expectation there). `keyed`, if given, says whether the
// receiving station holds its PTT for the period starting at that receiver sample: its own
// transmission, when its half-duplex radio hears nothing.
struct AirHooks {
    std::function<void(const sim::LinkTruth&)> on_link;
    std::function<void(std::span<const rx::RxEvent>, SampleTime)> on_events;
    std::function<bool(SampleTime)> keyed;
};
Reception throughAir(const FrameSetup& setup, std::uint64_t seed, std::span<const float> audio,
                     rx::RobustReceiver& receiver, const AirHooks& hooks);
// Where the run puts sample `k` of the audio in the receiver's stream.
double heardAt(const sim::LinkTruth& truth, SampleTime k);

}  // namespace ultra::robustfer
