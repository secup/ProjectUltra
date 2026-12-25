#include "audio/ptt_line.hpp"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <utility>

namespace ultra::audio {

namespace {

using Clock = std::chrono::steady_clock;

constexpr auto kPoll = std::chrono::milliseconds(1);
constexpr auto kLastRelease = std::chrono::seconds(2);
constexpr auto kReleaseRetry = std::chrono::milliseconds(50);

SampleTime samplesSince(Clock::time_point start) {
    return samplesFromSeconds(std::chrono::duration<double>(Clock::now() - start).count());
}

// Never 0, which is no time here.
SampleTime clockNow() {
    return 1 + samplesFromSeconds(
                   std::chrono::duration<double>(Clock::now().time_since_epoch()).count());
}

}  // namespace

PttGuard::PttGuard(PttLimits limits) : limits_(limits) {
    assert(limits.longest > 0 && limits.stall > 0);
}

bool PttGuard::keyed(bool asked, std::uint64_t periods, SampleTime now) {
    if (periods != periods_) {
        periods_ = periods;
        progress_ = now;
    }
    if (!asked || fault_ != PttFault::None) {
        up_.reset();
        return false;
    }
    if (!up_) up_ = now;
    if (now - progress_ > limits_.stall) fault_ = PttFault::CardStalled;
    if (now - *up_ > limits_.longest) fault_ = PttFault::HeldTooLong;
    return fault_ == PttFault::None;
}

void PttDriver::step(std::uint64_t edges, std::uint64_t periods, SampleTime now) {
    if (edges - std::exchange(edges_, edges) >= 2) {
        (void)guard_.keyed(false, periods, now);
        (void)release();
    }
    const bool want = guard_.keyed((edges & 1U) != 0, periods, now) && !refused_;
    if (!want) {
        (void)release();
        return;
    }
    if (at_ == At::Keyed) return;
    if (radio_.set(true)) {
        at_ = At::Keyed;
        ++answered_;
        return;
    }
    // The command may have reached the radio and only its answer been lost.
    refused_ = true;
    at_ = At::Unknown;
    (void)release();
}

bool PttDriver::release() {
    if (at_ == At::Released) return true;
    if (radio_.set(false)) {
        at_ = At::Released;
        ++answered_;
        return true;
    }
    at_ = At::Unknown;
    refused_ = true;
    return false;
}

PttFault PttDriver::fault() const {
    if (refused_ && at_ == At::Unknown) return PttFault::ReleaseFailed;
    if (guard_.fault() != PttFault::None) return guard_.fault();
    return refused_ ? PttFault::CommandFailed : PttFault::None;
}

bool TimedSwitch::set(bool keyed) {
    const SampleTime sent = clockNow();
    since_.store(sent, std::memory_order_release);
    const bool answered = radio_.set(keyed);
    SampleTime out = sent;  // no longer so once told as overdue
    if (answered && clockNow() - sent <= bound_ && since_.compare_exchange_strong(out, 0))
        return true;
    // Marked before its time ends: a reader finds one or the other.
    unsettled_.store(true, std::memory_order_release);
    since_.store(0, std::memory_order_release);
    return false;
}

bool TimedSwitch::overdue() {
    const SampleTime sent = sentAt();
    return hangs(sent, clockNow());
}

bool TimedSwitch::hangs(SampleTime sent, SampleTime now) {
    if (sent == 0 || now - sent <= bound_) return false;
    SampleTime out = sent;
    return since_.compare_exchange_strong(out, -sent) || out == -sent;
}

PttLine::PttLine(std::unique_ptr<PttSwitch> radio, Source source, PttLimits limits,
                 SampleTime bound)
    : radio_(std::move(radio)),
      timed_(*radio_, bound),
      source_(std::move(source)),
      driver_(timed_, limits) {
    thread_ = std::thread([this] { run(); });
}

PttLine::~PttLine() {
    (void)close();
}

PttFault PttLine::fault() {
    if (timed_.overdue()) return PttFault::CommandHangs;
    if (timed_.unsettled()) return PttFault::ReleaseFailed;
    return fault_.load(std::memory_order_acquire);
}

void PttLine::publish() {
    keyed_.store(driver_.keyed(), std::memory_order_relaxed);
    fault_.store(driver_.fault(), std::memory_order_release);
    if (driver_.fault() != PttFault::ReleaseFailed) timed_.settled();
}

bool PttLine::close() {
    stop_.store(true, std::memory_order_release);
    if (thread_.joinable()) thread_.join();
    return fault() != PttFault::ReleaseFailed;
}

void PttLine::run() {
    const auto start = Clock::now();
    (void)driver_.release();  // before anything is asked: whatever state the radio was left in
    publish();
    SampleTime last = samplesSince(start);
    while (!stop_.load(std::memory_order_acquire)) {
        const SampleTime now = samplesSince(start);
        const std::uint64_t before = driver_.answered();
        driver_.step(source_.edges(), source_.periods(), now);
        const SampleTime done = samplesSince(start);
        if (driver_.answered() != before)
            slowest_.store(std::max(slowest_.load(std::memory_order_relaxed), done - last),
                           std::memory_order_relaxed);
        last = now;
        publish();
        if (driver_.released()) {
            const SampleTime rested = samplesSince(start);
            radio_->rest();
            last += samplesSince(start) - rested;
        }
        std::this_thread::sleep_for(driver_.fault() == PttFault::ReleaseFailed ? kReleaseRetry
                                                                               : kPoll);
    }
    const auto until = Clock::now() + kLastRelease;
    while (!driver_.release() && Clock::now() < until)
        std::this_thread::sleep_for(kReleaseRetry);
    publish();
}

}  // namespace ultra::audio
