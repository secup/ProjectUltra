// What a station's program prints never holds it up, whatever its reader does.

#include <chrono>
#include <cstddef>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>

#include "app/program_output.hpp"
#include "check.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

namespace {

using Clock = std::chrono::steady_clock;

// A reader who reads once it is told to, and keeps what it read.
struct Reader {
    std::promise<void> reads;
    std::shared_future<void> reading = reads.get_future().share();
    std::mutex mutex;
    std::string text;

    std::string got() {
        const std::scoped_lock lock(mutex);
        return text;
    }
};

LineWriter::Write to(const std::shared_ptr<Reader>& reader) {
    return [reader](std::string_view text) {
        reader->reading.wait();
        const std::scoped_lock lock(reader->mutex);
        reader->text += text;
        return true;
    };
}

}  // namespace

ULTRA_TEST(everyLineIsWrittenInOrderBeforeTheEnd) {
    const auto reader = std::make_shared<Reader>();
    reader->reads.set_value();
    {
        LineWriter writer(to(reader));
        for (int k = 0; k < 100; ++k)
            writer.say(std::to_string(k) + "\n");
    }
    std::string all;
    for (int k = 0; k < 100; ++k)
        all += std::to_string(k) + "\n";
    CHECK(reader->got() == all);
}

ULTRA_TEST(aReaderThatStopsCostsTheOldestLinesAndNoTime) {
    const auto reader = std::make_shared<Reader>();
    LineWriter writer(to(reader));
    const auto begun = Clock::now();
    for (int k = 0; k < 5000; ++k)
        writer.say("line " + std::to_string(k) + "\n");
    CHECK(Clock::now() - begun < std::chrono::seconds(1));
    reader->reads.set_value();
    CHECK(within(5.0, [&] { return reader->got().ends_with("line 4999\n"); }));
    // One was with the reader at most; the last thousand waited.
    const std::string text = reader->got();
    CHECK(text.find(" lines lost: output not read\n") != std::string::npos);
    CHECK(text.find("line 4000\n") != std::string::npos);
    CHECK(text.find("line 3000\n") == std::string::npos);
}

ULTRA_TEST(aReaderThatNeverComesBackDoesNotHoldTheEndUp) {
    const auto reader = std::make_shared<Reader>();
    const auto begun = Clock::now();
    {
        LineWriter writer(to(reader));
        writer.say("nobody\n");
    }
    CHECK(Clock::now() - begun < std::chrono::seconds(5));
    reader->reads.set_value();  // the thread's, which is still there
}

ULTRA_TEST(nothingIsWrittenToAReaderThatIsGone) {
    const auto tries = std::make_shared<std::atomic<int>>(0);
    LineWriter writer([tries](std::string_view /*text*/) {
        ++*tries;
        return false;
    });
    writer.say("one\n");
    CHECK(within(5.0, [&] { return *tries == 1; }));
    for (int k = 0; k < 100; ++k)
        writer.say("more\n");
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    CHECK(*tries == 1);
}

}  // namespace ultra::app
