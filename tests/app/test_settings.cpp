// The operator's settings: which make a station, and the file that keeps them.

#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>

#include "app/operator_settings.hpp"
#include "app/settings_file.hpp"
#include "base/parse_number.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"

namespace ultra::app {

namespace {

// A file in the system's temporary directory, gone with the test.
class ScratchFile {
   public:
    explicit ScratchFile(const std::string& name)
        : path_(std::filesystem::temp_directory_path() / name) {}
    ~ScratchFile() {
        std::error_code ignored;
        std::filesystem::remove(path_, ignored);
    }
    ScratchFile(const ScratchFile&) = delete;
    ScratchFile& operator=(const ScratchFile&) = delete;
    const std::filesystem::path& path() const { return path_; }
    void write(const std::string& text) const { std::ofstream(path_) << text; }

   private:
    std::filesystem::path path_;
};

OperatorSettings plain() {
    OperatorSettings settings;
    settings.callsign = "VE2ABC";
    return settings;
}

template <typename Change>
bool refused(Change change) {
    OperatorSettings settings = plain();
    change(settings);
    std::string error;
    return !planStation(settings, error) && !error.empty();
}

}  // namespace

ULTRA_TEST(aCallsignAloneMakesAStationThatAnswersNobody) {
    std::string error;
    const auto plan = planStation(plain(), error);
    CHECK(plan.has_value());
    if (!plan) return;
    CHECK(!plan->station.take_calls && !plan->station.duty_limit);
    CHECK(plan->station.band == Band::Wide);
    CHECK(plan->station.keying.vox_hang == samplesFromMs(500));
    // Unset latencies are the card's own buffering.
    CHECK(plan->station.keying.input_latency ==
          static_cast<SampleTime>(plan->card.period_samples) * plan->card.periods);
}

ULTRA_TEST(settingsNoStationMayRunOnAreRefused) {
    CHECK(refused([](OperatorSettings& s) { s.callsign.clear(); }));
    CHECK(refused([](OperatorSettings& s) { s.callsign = "no such call"; }));
    CHECK(refused([](OperatorSettings& s) { s.tx_level = 1.5; }));
    CHECK(refused([](OperatorSettings& s) { s.vox_attack_ms = -20.0; }));
    CHECK(refused([](OperatorSettings& s) { s.input_latency_ms = std::nan(""); }));
    CHECK(refused([](OperatorSettings& s) { s.duty_limit_pct = 0.0; }));
    CHECK(refused([](OperatorSettings& s) { s.vox_hang_ms = 2540.0; }));  // 2,560 ms deaf
    CHECK(!refused([](OperatorSettings& s) { s.vox_hang_ms = 2530.0; }));
    CHECK(refused([](OperatorSettings& s) { s.input_latency_ms = s.output_latency_ms = 900.0; }));
}

ULTRA_TEST(settingsComeBackFromTheirFileAsTheyWere) {
    const ScratchFile file("ultra_settings_round_trip.txt");
    OperatorSettings settings = plain();
    settings.capture = "USB Audio CODEC";
    settings.vox_hang_ms = 0.1 + 0.2;
    settings.output_latency_ms = 41.7;
    settings.band = Band::Narrow;
    settings.take_calls = true;
    settings.duty_limit_pct = 50.0;
    std::string error;
    CHECK(saveSettings(settings, file.path(), error));
    CHECK(loadSettings(file.path(), error) == settings);
    CHECK(saveSettings(plain(), file.path(), error));  // over the old one
    CHECK(loadSettings(file.path(), error) == plain());
    settings.capture = "two\nlines";
    CHECK(!saveSettings(settings, file.path(), error) && !error.empty());
    CHECK(loadSettings(file.path(), error) == plain());
}

ULTRA_TEST(aSettingsFileWithAnythingUnreadableIsRefusedWhole) {
    const ScratchFile file("ultra_settings_refused.txt");
    std::string error;
    CHECK(!loadSettings(file.path(), error) && !error.empty());  // no such file
    for (const char* text :
         {"callsign VE2ABC\n", "colour = red\n", "tx_level = loud\n", "take_calls = maybe\n",
          "bandwidth_hz = 300\n", "vox_hang_ms = 5s\n", "tx_level = 0.5\ntx_level = 0.6\n"}) {
        file.write(text);
        CHECK(!loadSettings(file.path(), error) && error.find("line ") != std::string::npos);
    }
    file.write("\n  callsign=VE2ABC \r\n");
    CHECK(loadSettings(file.path(), error) == plain());
}

ULTRA_TEST(aNumberParsesWholeOrNotAtAll) {
    CHECK(parseNumber("-1.5e2") == -150.0 && parseNumber("+3") == 3.0);
    for (const char* text : {"", " 5", "5 ", "5s", "nan", "inf", "1e999", "1,5", "--1"})
        CHECK(!parseNumber(text));
}

}  // namespace ultra::app
