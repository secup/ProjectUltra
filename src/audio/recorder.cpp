#include "audio/recorder.hpp"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <memory>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "base/units.hpp"

namespace ultra::audio {

namespace {

constexpr std::size_t kChannels = 2;
constexpr std::size_t kQueuedBlocks = 2048;  // about ten seconds: a disk waking up
constexpr SampleTime kSyncEvery = samplesFromMs(1'000);

std::string digits(unsigned value, std::size_t width) {
    const std::string text = std::to_string(value);
    return std::string(width - std::min(width, text.size()), '0') + text;
}

// "ultra-20270131-235959Z"
std::string nameAt(std::chrono::system_clock::time_point now) {
    using namespace std::chrono;  // NOLINT(google-build-using-namespace)
    const auto day = floor<days>(now);
    const year_month_day date(day);
    const hh_mm_ss time(floor<seconds>(now - day));
    return "ultra-" + digits(static_cast<unsigned>(static_cast<int>(date.year())), 4) +
           digits(static_cast<unsigned>(date.month()), 2) +
           digits(static_cast<unsigned>(date.day()), 2) + "-" +
           digits(static_cast<unsigned>(time.hours().count()), 2) +
           digits(static_cast<unsigned>(time.minutes().count()), 2) +
           digits(static_cast<unsigned>(time.seconds().count()), 2) + "Z";
}

}  // namespace

Recorder::Recorder(std::filesystem::path folder, SampleTime file_samples)
    : folder_(std::move(folder)),
      file_samples_(file_samples),
      queue_(kQueuedBlocks),
      thread_([this] { run(); }) {
    assert(file_samples > 0);
}

Recorder::~Recorder() {
    stop_.store(true, std::memory_order_release);
    wake_.fetch_add(1, std::memory_order_release);
    wake_.notify_all();
    thread_.join();
}

void Recorder::note(std::span<const float> heard, std::span<const float> played) {
    assert(heard.size() == played.size());
    for (std::size_t from = 0; from < heard.size();) {
        Block block{};
        block.start = card_;
        block.samples = std::min(block.frames.size() / kChannels, heard.size() - from);
        for (std::size_t i = 0; i < block.samples; ++i) {
            block.frames[kChannels * i] = heard[from + i];
            block.frames[kChannels * i + 1] = played[from + i];
        }
        from += block.samples;
        card_ += static_cast<SampleTime>(block.samples);
        if (queue_.pushSome(std::span<const Block>(&block, 1)) == 0)
            lost_.fetch_add(block.samples, std::memory_order_relaxed);
    }
    wake_.fetch_add(1, std::memory_order_release);
    wake_.notify_all();
}

void Recorder::run() {
    std::uint64_t seen = 0;
    Block block;
    while (true) {
        // Read before the queue: what was noted ahead of the stop is written.
        const bool last = stop_.load(std::memory_order_acquire);
        while (queue_.tryPop(block))
            if (!failed()) write(block);
        if (last) break;
        wake_.wait(seen, std::memory_order_acquire);
        seen = wake_.load(std::memory_order_acquire);
    }
    if (file_ && !failed() && !file_->sync()) failed_.store(true, std::memory_order_relaxed);
}

// A block behind lost ones: silence first, for as long as they were.
void Recorder::write(const Block& block) {
    const std::vector<float> silence(block.frames.size());
    while (written_ < block.start && !failed()) {
        const auto samples =
            std::min(static_cast<std::size_t>(block.start - written_), silence.size() / kChannels);
        append(std::span(silence).first(kChannels * samples));
    }
    if (!failed()) append(std::span(block.frames).first(kChannels * block.samples));
}

void Recorder::append(std::span<const float> frames) {
    bool good = (file_ && written_ - file_start_ < file_samples_) || openNext();
    good = good && file_->append(frames);
    written_ += static_cast<SampleTime>(frames.size() / kChannels);
    // The header names the length: brought up to date as it grows, so a crash or a power cut
    // costs the last second and not the file.
    if (good && written_ - synced_ >= kSyncEvery) {
        good = file_->sync();
        synced_ = written_;
    }
    if (!good) failed_.store(true, std::memory_order_relaxed);
}

bool Recorder::openNext() {
    if (file_ && !file_->sync()) return false;
    std::error_code error;
    std::filesystem::create_directories(folder_, error);
    if (error) return false;
    const std::string name = nameAt(std::chrono::system_clock::now());
    std::filesystem::path path = folder_ / (name + ".wav");
    // Two stations on one computer, or a restart within the second.
    for (int again = 2; std::filesystem::exists(path, error); ++again)
        path = folder_ / (name + "-" + std::to_string(again) + ".wav");
    if (error) return false;
    file_ = std::make_unique<WavWriter>(path, kChannels, kSampleRateHz);
    file_start_ = written_;
    synced_ = written_;
    return file_->sync();
}

}  // namespace ultra::audio
