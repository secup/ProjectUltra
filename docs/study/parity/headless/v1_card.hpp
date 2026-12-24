#pragma once

#include <cstddef>
#include <memory>
#include <span>
#include <vector>

#include "audio/playout.hpp"
#include "base/sample_time.hpp"
#include "sim/air.hpp"
#include "sim/card.hpp"
#include "v1_adapter.hpp"

namespace ultra::parity {

struct KeyLevel {
    SampleTime queued;
    std::size_t count;
    double raw_peak;
    double gain;
    SampleTime frame_start = -1;
    SampleTime frame_end = -1;
};

// Same card, PTT line and channel as transfer_sweep. Only the station behind
// the callback differs. A station retains pointers to its card until destruction.
class V1Card final : public sim::CardClient {
   public:
    V1Card(const sim::StationConfig& radio, const char* local, const char* peer,
           const char* receive_dir, bool call_narrow = false);
    V1Card(const V1Card&) = delete;
    V1Card& operator=(const V1Card&) = delete;

    bool period(std::span<const float> heard, std::span<float> played) override;
    const V1Report& report() const { return report_; }
    std::span<const KeyLevel> levels() const { return levels_; }
    std::size_t completed() const { return completed_; }
    V1Station* station() const { return station_.get(); }

   private:
    static int queue(void* card, const float* samples, std::size_t count) noexcept;
    static int active(void* card) noexcept;
    bool submit(std::span<const float> audio);

    audio::KeyingTiming timing_;
    audio::Playout playout_;
    V1Report report_;
    SampleTime tail_until_ = 0;
    std::size_t completed_ = 0;
    std::vector<float> capture_;
    std::vector<KeyLevel> levels_;
    std::unique_ptr<V1Station, decltype(&pu_v1_destroy)> station_{nullptr, pu_v1_destroy};
};

}  // namespace ultra::parity
