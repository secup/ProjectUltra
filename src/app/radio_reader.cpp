#include "app/radio_reader.hpp"

#include <chrono>
#include <optional>
#include <utility>

namespace ultra::app {

namespace {

// Reads are due every half second (rig::kReadEvery).
constexpr std::chrono::milliseconds kLook{50};
constexpr std::chrono::seconds kReachAgain{5};

}  // namespace

RadioReader::RadioReader(rig::RadioConfig config)
    : config_(std::move(config)), thread_([this] { run(); }) {}

RadioReader::~RadioReader() {
    {
        const std::scoped_lock lock(mutex_);
        stop_ = true;
    }
    wake_.notify_all();
    thread_.join();
}

rig::RadioState RadioReader::state() const {
    const std::scoped_lock lock(mutex_);
    if (radio_) return radio_->state();
    rig::RadioState unreached;
    unreached.error = error_;
    return unreached;
}

// Every command runs outside the lock: state() never waits for the radio.
void RadioReader::run() {
    std::optional<rig::OpenedRadio> opened;
    std::unique_lock lock(mutex_);
    while (!stop_) {
        lock.unlock();
        std::string error;
        if (opened)
            opened->keying->rest();
        else
            opened = rig::Radio::openToRead(config_, error);
        lock.lock();
        if (opened) radio_ = opened->radio;
        error_ = error;
        wake_.wait_for(lock, opened ? std::chrono::milliseconds(kLook) : kReachAgain,
                       [this] { return stop_; });
    }
}

}  // namespace ultra::app
