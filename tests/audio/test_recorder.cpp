// The recording holds what the callback was given, sample for sample at its time, over file
// boundaries, and a folder that cannot be written costs only the recording.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <vector>

#include "audio/recorder.hpp"
#include "audio/wav_file.hpp"
#include "check.hpp"

namespace ultra::audio {

namespace {

std::filesystem::path emptyFolder(const char* name) {
    std::filesystem::path folder =
        std::filesystem::temp_directory_path() / (std::string("ultra_test_recorder_") + name);
    std::filesystem::remove_all(folder);
    return folder;
}

// Every file's `channel`, in the order the files began (their names sort by time, "-2" behind).
std::vector<std::vector<float>> filesIn(const std::filesystem::path& folder, std::size_t channel) {
    std::vector<std::filesystem::path> paths;
    for (const auto& entry : std::filesystem::directory_iterator(folder))
        paths.push_back(entry.path());
    std::ranges::sort(paths, {}, [](const auto& path) { return path.stem().string(); });
    std::vector<std::vector<float>> files;
    files.reserve(paths.size());
    for (const auto& path : paths) {
        std::string error;
        const std::optional<WavAudio> audio = readWav(path, channel, error);
        CHECK(audio && audio->sample_rate_hz == 48000.0);
        files.push_back(audio ? audio->samples : std::vector<float>{});
    }
    return files;
}

// A value 16 bits carry exactly, different at every sample.
float mark(std::size_t n) {
    return static_cast<float>(n % 30'000) / 32768.0F;
}

void play(Recorder& recorder, std::size_t periods, std::size_t period) {
    std::vector<float> heard(period);
    std::vector<float> played(period);
    for (std::size_t p = 0; p < periods; ++p) {
        for (std::size_t i = 0; i < period; ++i) {
            heard[i] = mark(p * period + i);
            played[i] = -heard[i];
        }
        recorder.note(heard, played);
    }
}

}  // namespace

ULTRA_TEST(aRecordingHoldsBothSidesSampleForSample) {
    const auto folder = emptyFolder("whole");
    constexpr std::size_t kPeriod = 700;  // more than a queued block, and no multiple of one
    {
        Recorder recorder(folder);
        play(recorder, 100, kPeriod);
        CHECK(recorder.lost() == 0);
    }
    for (const std::size_t channel : {0U, 1U}) {
        const auto files = filesIn(folder, channel);
        CHECK(files.size() == 1);
        if (files.size() != 1) return;
        CHECK(files[0].size() == 100 * kPeriod);
        bool same = true;
        for (std::size_t n = 0; n < files[0].size(); ++n)
            same = same && files[0][n] == (channel == 0 ? mark(n) : -mark(n));
        CHECK(same);
    }
    std::filesystem::remove_all(folder);
}

ULTRA_TEST(aFullFileGivesWayToTheNextWithoutAGap) {
    const auto folder = emptyFolder("rolled");
    {
        Recorder recorder(folder, 1024);
        play(recorder, 10, 256);
    }
    std::vector<float> all;
    const auto files = filesIn(folder, 0);
    CHECK(files.size() == 3);
    for (const std::vector<float>& file : files) {
        CHECK(file.size() <= 1024);
        all.insert(all.end(), file.begin(), file.end());
    }
    CHECK(all.size() == 2560);
    bool same = true;
    for (std::size_t n = 0; n < all.size(); ++n)
        same = same && all[n] == mark(n);
    CHECK(same);
    std::filesystem::remove_all(folder);
}

// A burst of periods far past the queue's room: some are lost, and the rest keep their time.
ULTRA_TEST(lostSamplesAreSilenceOfTheSameLength) {
    const auto folder = emptyFolder("lost");
    std::uint64_t lost = 0;
    constexpr std::size_t kPeriods = 20'000;
    {
        Recorder recorder(folder);
        play(recorder, kPeriods, 256);
        lost = recorder.lost();
    }
    const auto files = filesIn(folder, 0);
    CHECK(files.size() == 1);
    if (files.size() != 1) return;
    CHECK(files[0].size() <= kPeriods * 256);
    CHECK(files[0].size() + lost >= kPeriods * 256);
    bool in_time = true;
    for (std::size_t n = 0; n < files[0].size(); ++n)
        in_time = in_time && (files[0][n] == mark(n) || (lost > 0 && files[0][n] == 0.0F));
    CHECK(in_time);
    std::filesystem::remove_all(folder);
}

ULTRA_TEST(aFolderThatCannotBeMadeFailsTheRecordingOnly) {
    const auto file = emptyFolder("not_a_folder");
    std::ofstream(file) << "a file where the folder should go";
    {
        Recorder recorder(file / "inside");
        while (!recorder.failed())
            play(recorder, 1, 256);
    }
    std::filesystem::remove(file);
}

}  // namespace ultra::audio
