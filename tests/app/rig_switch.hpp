#pragma once

// A radio's transmit switch of the test's own, never a real port.

#include <atomic>
#include <memory>
#include <utility>

#include "audio/ptt.hpp"

namespace ultra::app {

// What the test sees of its radio, from another thread than the line's.
struct Rig {
    std::atomic<bool> keyed{false};
    std::atomic<int> key_ups{0};
    std::atomic<bool> answers{true};
};

class RigSwitch final : public audio::PttSwitch {
   public:
    explicit RigSwitch(std::shared_ptr<Rig> rig) : rig_(std::move(rig)) {}
    bool set(bool keyed) override {
        if (!rig_->answers) return false;
        if (keyed && !rig_->keyed) ++rig_->key_ups;
        rig_->keyed = keyed;
        return true;
    }

   private:
    std::shared_ptr<Rig> rig_;
};

}  // namespace ultra::app
