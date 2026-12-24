#pragma once

// Records everything a station hears and plays (docs/design/audio.md, Recording), as evidence of
// what happened on the air. The callback only queues; a writer thread owns the files.

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <thread>

#include "audio/spsc_queue.hpp"
#include "audio/wav_file.hpp"
#include "base/sample_time.hpp"

namespace ultra::audio {

// A file ends here and the next one begins: an hour, some 700 MB. A WAV holds 4 GB at most.
inline constexpr SampleTime kRecordingFileSamples = samplesFromMs(3'600'000);

class Recorder {
   public:
    // Files go in `folder`, made if missing, named by the UTC time they begin.
    explicit Recorder(std::filesystem::path folder,
                      SampleTime file_samples = kRecordingFileSamples);
    ~Recorder();  // writes what is queued
    Recorder(const Recorder&) = delete;
    Recorder& operator=(const Recorder&) = delete;

    // The audio callback: one card period, equal lengths. Never allocates, locks or waits.
    void note(std::span<const float> heard, std::span<const float> played);

    // Any thread. Samples the writer was too slow for: silence stands in for them in the file, so
    // every sample keeps its time.
    std::uint64_t lost() const { return lost_.load(std::memory_order_relaxed); }
    // Any thread: a file could not be written (a full disk), and nothing is recorded since.
    bool failed() const { return failed_.load(std::memory_order_relaxed); }

   private:
    struct Block {
        SampleTime start = 0;
        std::size_t samples = 0;
        std::array<float, 512> frames{};  // heard, played, in turn
    };
    void run();
    void write(const Block& block);
    void append(std::span<const float> frames);
    void silenceTo(SampleTime until);
    bool openNext();

    std::filesystem::path folder_;
    SampleTime file_samples_;
    SpscQueue<Block> queue_;
    SampleTime card_ = 0;               // the callback's position
    std::atomic<SampleTime> noted_{0};  // and as the writer reads it
    std::atomic<std::uint64_t> wake_{0};
    std::atomic<std::uint64_t> lost_{0};
    std::atomic<bool> failed_{false};
    std::atomic<bool> stop_{false};
    // The writer's.
    std::unique_ptr<WavWriter> file_;
    SampleTime written_ = 0;     // card position the files reach
    SampleTime file_start_ = 0;  // and the current file's first
    SampleTime synced_ = 0;
    std::thread thread_;
};

}  // namespace ultra::audio
