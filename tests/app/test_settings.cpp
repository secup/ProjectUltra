// The operator's settings: which make a station, and the file that keeps them.

#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>

#include "app/files.hpp"
#include "app/operator_settings.hpp"
#include "app/settings_file.hpp"
#include "base/parse_number.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "scratch.hpp"

namespace ultra::app {

namespace {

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
    CHECK(plan->station.answering == session::Answering::Off && !plan->station.duty_limit);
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
    settings.answering = session::Answering::Ask;
    settings.duty_limit_pct = 50.0;
    settings.ptt = {.kind = audio::PttKind::Cat, .port = "/dev/radio"};
    settings.radio = "Yaesu FT-891";
    settings.keying_baud = "38400";
    settings.keying_audio = "data";
    settings.cat_lines = "high";
    settings.command_latency_ms = 35.0;
    settings.tx_delay_ms = 15.0;
    settings.ptt_tail_ms = 5.0;
    settings.keep_open = true;
    settings.recording = true;
    settings.recording_folder = "/recordings here";
    std::string error;
    CHECK(saveSettings(settings, file.path(), error));
    CHECK(loadSettings(file.path(), error) == settings);
    CHECK(saveSettings(plain(), file.path(), error));  // over the old one
    CHECK(loadSettings(file.path(), error) == plain());
    settings.capture = "two\nlines";
    CHECK(!saveSettings(settings, file.path(), error) && !error.empty());
    CHECK(loadSettings(file.path(), error) == plain());
}

// Another program may be saving the same file: its part is not ours to write over or publish.
ULTRA_TEST(aSaveLeavesAnotherProgramsPartAlone) {
    const ScratchFile file("ultra_settings_shared.txt");
    const ScratchFile theirs("ultra_settings_shared.txt.part");
    theirs.write("tx_level = 0.");
    std::string error;
    CHECK(saveSettings(plain(), file.path(), error));
    CHECK(loadSettings(file.path(), error) == plain());
    CHECK(std::filesystem::exists(theirs.path()) &&
          std::filesystem::file_size(theirs.path()) == 13);
}

ULTRA_TEST(aSettingsFileWithAnythingUnreadableIsRefusedWhole) {
    const ScratchFile file("ultra_settings_refused.txt");
    std::string error;
    CHECK(!loadSettings(file.path(), error) && !error.empty());  // no such file
    for (const char* text :
         {"callsign VE2ABC\n", "colour = red\n", "tx_level = loud\n", "take_calls = maybe\n",
          "answering = maybe\n", "keying = radio\n", "rigctld_port = 4532\n",
          "answering = ask\ntake_calls = yes\n", "bandwidth_hz = 300\n", "vox_hang_ms = 5s\n",
          "tx_level = 0.5\ntx_level = 0.6\n"}) {
        file.write(text);
        CHECK(!loadSettings(file.path(), error) && error.find("line ") != std::string::npos);
    }
    file.write("\n  callsign=VE2ABC \r\n");
    CHECK(loadSettings(file.path(), error) == plain());
}

ULTRA_TEST(anOldRigctldFileIsToldWhatToWrite) {
    const ScratchFile file("ultra_settings_rigctld.txt");
    file.write("rigctld_host = shack\nkeying = rigctld\n");
    std::string error;
    CHECK(!loadSettings(file.path(), error));
    CHECK(error.starts_with("line 2: ") && error.find("keying = cat") != std::string::npos);
}

ULTRA_TEST(aRadioOnCatIsReadFromItsTexts) {
    std::string error;
    OperatorSettings settings = plain();
    settings.radio = "ft891";
    CHECK(!planStation(settings, error) &&
          error == "no serial port is chosen for the Yaesu FT-891");
    settings.ptt.port = "/dev/radio";
    // Keyed by its VOX, and asked by CAT.
    const auto beside = planStation(settings, error);
    CHECK(beside && beside->radio && beside->radio->keying == rig::RadioKeying::Elsewhere);
    CHECK(beside && beside->station.keying.method == audio::KeyingMethod::Vox);
    settings.ptt.kind = audio::PttKind::Cat;
    settings.keying_baud = "38400";
    settings.cat_lines = "high";
    const auto plan = planStation(settings, error);
    CHECK(plan && plan->radio && plan->radio->baud == 38400 &&
          plan->radio->cat_lines == rig::CatLines::High);
    CHECK(plan && plan->station.keying.method == audio::KeyingMethod::Ptt);
    settings.keying_baud = "fast";
    CHECK(!planStation(settings, error) && !error.empty());
    settings = plain();
    settings.radio = "no such radio";
    CHECK(!planStation(settings, error) && error.starts_with("no radio is named"));
}

ULTRA_TEST(aRecordingNeedsItsFolderAndIsOffByDefault) {
    std::string error;
    OperatorSettings settings = plain();
    // Empty when the station does not record.
    const auto folder = [&] {
        const std::optional<StationPlan> plan = planStation(settings, error);
        CHECK(plan);
        return plan ? plan->station.record_to.value_or("") : std::filesystem::path("no plan");
    };
    CHECK(folder().empty());
    settings.recording = true;
    CHECK(!planStation(settings, error) && error == "no folder is chosen for the recording");
    settings.recording_folder = "recordings";
    CHECK(folder() == pathOf("recordings"));
    settings.recording = false;
    CHECK(folder().empty());
}

ULTRA_TEST(anOldSettingsFileStillSaysWhetherToAnswer) {
    const ScratchFile file("ultra_settings_old.txt");
    std::string error;
    file.write("callsign = VE2ABC\ntake_calls = yes\n");
    auto settings = loadSettings(file.path(), error);
    CHECK(settings && settings->answering == session::Answering::Automatic);
    file.write("callsign = VE2ABC\ntake_calls = no\n");
    settings = loadSettings(file.path(), error);
    CHECK(settings && settings->answering == session::Answering::Off);
}

ULTRA_TEST(aNumberParsesWholeOrNotAtAll) {
    CHECK(parseNumber("-1.5e2") == -150.0 && parseNumber("+3") == 3.0);
    for (const char* text : {"", " 5", "5 ", "5s", "nan", "inf", "1e999", "1,5", "--1"})
        CHECK(!parseNumber(text));
}

}  // namespace ultra::app
