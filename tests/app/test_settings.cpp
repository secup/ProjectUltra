// The operator's settings: which make a station, and the file that keeps them.

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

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
    settings.capture = "in";
    settings.playback = "out";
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

ULTRA_TEST(aCallsignAndItsSoundDevicesMakeAStationThatAnswersNobody) {
    std::string error;
    const auto plan = planStation(plain(), error);
    CHECK(plan.has_value());
    if (!plan) return;
    CHECK(plan->station.answering == session::Answering::Off && !plan->station.duty_limit);
    CHECK(plan->station.band == Band::Wide && plan->station.listen_first);
    CHECK(plan->station.keying.vox_hang == samplesFromMs(500));
    // Unset, the least a card's input can take, and its output's own buffering.
    const auto period = static_cast<SampleTime>(plan->card.period_samples);
    CHECK(plan->station.keying.input_latency == period);
    CHECK(plan->station.keying.output_latency == period * plan->card.periods);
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
    settings.cat_port = "/dev/cat";
    settings.keying_baud = "38400";
    settings.keying_audio = "data";
    settings.cat_lines = "high";
    settings.command_latency_ms = 35.0;
    settings.tx_delay_ms = 15.0;
    settings.ptt_tail_ms = 5.0;
    settings.listen_first = false;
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
    file.write("\n  callsign=VE2ABC \r\ncapture = in\nplayback=out");
    CHECK(loadSettings(file.path(), error) == plain());
}

ULTRA_TEST(anOldRigctldFileIsToldWhatToWrite) {
    const ScratchFile file("ultra_settings_rigctld.txt");
    std::string error;
    for (const char* line : {"keying = rigctld", "rigctld_host = shack", "rigctld_port = 4532"}) {
        file.write("callsign = VE2ABC\n" + std::string(line) + "\n");
        CHECK(!loadSettings(file.path(), error));
        CHECK(error.find("line 2: ") != std::string::npos);
        CHECK(error.find("keying = cat, radio = 2") != std::string::npos);
    }
    // What it says to write is taken.
    file.write(
        "callsign = VE2ABC\nkeying = cat\nradio = 2\nkeying_port = shack:4533\n"
        "capture = in\nplayback = out\n");
    const auto settings = loadSettings(file.path(), error);
    const auto plan = settings ? planStation(*settings, error) : std::nullopt;
    CHECK(plan && plan->radio && plan->radio->host == "shack" && plan->radio->tcp_port == 4533);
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

namespace {

std::string fileText(const ScratchFile& file) {
    std::ifstream in(file.path(), std::ios::binary);
    return {std::istreambuf_iterator<char>(in), {}};
}

}  // namespace

ULTRA_TEST(theTemplateHasReadableDefaultsAndNeverReplacesAFile) {
    const ScratchFile file("ultra settings template.txt");
    std::string error;
    CHECK(createSettings(file.path(), error));
    const std::string text = fileText(file);
    CHECK(text.starts_with("#"));
    CHECK(text.find("\nanswering = off\n") != std::string::npos);
    // The file names what an unset latency is taken as.
    const CardLatency assumed = assumedLatency({});
    for (const auto& [name, latency] :
         {std::pair{"input", assumed.input}, std::pair{"output", assumed.output}})
        CHECK(text.find("\n# " + std::string(name) + "_latency_ms = " +
                        std::to_string(latency / kSamplesPerMs) + "\n") != std::string::npos);
    CHECK(loadSettings(file.path(), error) == OperatorSettings{});
    for (const std::string& bytes : {text, std::string{}, std::string{"sentinel\n"}}) {
        file.write(bytes);
        CHECK(!createSettings(file.path(), error) && !error.empty());
        CHECK(fileText(file) == bytes);
    }
}

ULTRA_TEST(twoTemplateWritersCannotBothWin) {
    const ScratchFile file("ultra_settings_race.txt");
    bool first = false;
    std::string other;
    std::thread writer([&] { first = createSettings(file.path(), other); });
    std::string error;
    const bool second = createSettings(file.path(), error);
    writer.join();
    CHECK(first != second);
    CHECK(first == other.empty() && second == error.empty());
    CHECK(loadSettings(file.path(), error) == OperatorSettings{});
}

ULTRA_TEST(commentsAndBlankLinesCountAndTextCanHoldAHashOrEquals) {
    const ScratchFile file("ultra_settings_lines.txt");
    file.write(
        " \t# radio = mobile\r\n\r\n callsign = ALPHA \r\nrecording_folder = Trips #1 = west\n"
        "take_calls = yes\nrecording = off\nkeep_open = on\n");
    SettingsSource source;
    std::string error;
    const auto settings = loadSettings(file.path(), error, &source);
    CHECK(settings);
    if (!settings) return;
    CHECK(settings->recording_folder == "Trips #1 = west");
    CHECK(!settings->recording && settings->keep_open);
    CHECK(source.lines.at("callsign") == 3 && source.lines.at("answering") == 5);
    CHECK(source.at("capture").empty());
    CHECK(saveSettings(*settings, file.path(), error));
    CHECK(fileText(file).find("take_calls") == std::string::npos);
    CHECK(loadSettings(file.path(), error) == settings);
}

ULTRA_TEST(theRefusalNamesTheFileAndLineEvenWhenTheStationJudgesTheValue) {
    const ScratchFile file("ultra_settings_line_errors.txt");
    SettingsSource source;
    std::string error;
    for (const std::string& line : std::vector<std::string>{
             "tx_levl = 0.5", "callsign = BRAVO", "tx_level = 1.01", "bandwidth_hz = 2300",
             "keep_open = later", "keying = rts", "recording = on", "take_calls = never",
             "vox_hang_ms = 2540", "recording_folder = a\rb", std::string("capture = a\0b", 13)}) {
        file.write("# heading\ncallsign = ALPHA\n" + line + "\ncapture = in\nplayback = out\n");
        const auto settings = loadSettings(file.path(), error, &source);
        if (settings) CHECK(!planStation(*settings, error, source));
        CHECK(error.find(pathText(file.path())) != std::string::npos);
        CHECK(error.find("line 3:") != std::string::npos);
        if (!settings) CHECK(source.lines.empty());
    }
    for (const char* both :
         {"take_calls = yes\nanswering = off", "answering = off\ntake_calls = no"}) {
        file.write(both);
        CHECK(!loadSettings(file.path(), error));
        CHECK(error.find("line 2:") != std::string::npos);
        CHECK(error.find("take_calls") != std::string::npos);
    }
}

ULTRA_TEST(aTimingRefusalNamesBothFileLinesButNeverAnOverride) {
    const ScratchFile file("ultra_settings_timing.txt");
    file.write(
        "callsign = ALPHA\ninput_latency_ms = 900\noutput_latency_ms = 900\n"
        "capture = in\nplayback = out\n");
    SettingsSource source;
    std::string error;
    auto settings = loadSettings(file.path(), error, &source);
    CHECK(settings);
    if (!settings) return;
    std::vector<std::string> fields;
    CHECK(!planStation(*settings, error, source, &fields));
    CHECK((fields ==
           std::vector<std::string>{"input_latency_ms", "output_latency_ms", "vox_attack_ms"}));
    CHECK(error.find("line 2: input_latency_ms") != std::string::npos);
    CHECK(error.find("line 3: output_latency_ms") != std::string::npos);
    settings->input_latency_ms = 800;
    source.lines.erase("input_latency_ms");
    CHECK(!planStation(*settings, error, source));
    CHECK(error.find("line 2:") == std::string::npos);
    CHECK(error.find("line 3: output_latency_ms") != std::string::npos);
}

ULTRA_TEST(theStationFileOffersOnlySettingsItUses) {
    const ScratchFile file("ultra_settings_names.txt");
    std::string error;
    CHECK(createSettings(file.path(), error));
    CHECK(fileText(file).find("tnc_") == std::string::npos);
    CHECK(saveSettings(plain(), file.path(), error));
    CHECK(fileText(file).find("tnc_") == std::string::npos);
    for (const char* line :
         {"tnc_bind = 127.0.0.1", "tnc_command_port = 8300", "tnc_data_port = 8301"}) {
        file.write("callsign = ALPHA\n" + std::string(line));
        CHECK(!loadSettings(file.path(), error));
        CHECK(error.starts_with(pathText(file.path()) + ", line 2: unknown setting tnc_"));
    }
}

ULTRA_TEST(theTransmitLevelIncludesBothLimits) {
    const ScratchFile file("ultra_settings_level.txt");
    std::string error;
    SettingsSource source;
    for (const char* level : {"0.001", "1.0"}) {
        file.write("callsign = ALPHA\ncapture = in\nplayback = out\ntx_level = " +
                   std::string(level));
        const auto settings = loadSettings(file.path(), error, &source);
        CHECK(settings && planStation(*settings, error, source));
        if (!settings) return;
        CHECK(saveSettings(*settings, file.path(), error));
        CHECK(loadSettings(file.path(), error) == settings);
    }
}

ULTRA_TEST(listNumbersBecomeUniqueNamesAndStayNamesWhenTheListChanges) {
    const ScratchFile file("ultra_settings_numbers.txt");
    audio::CardDevices cards;
    cards.capture = {"USB Left", "USB Right", "2"};
    cards.playback = {"Rig", "Speaker", "name:Rig"};
    std::string error;
    SettingsSource source;
    file.write("capture = 2\nplayback = 1\n");
    const auto settings = loadSettings(file.path(), error, &source, &cards);
    CHECK(settings && settings->capture == "USB Right" && settings->playback == "Rig");
    if (!settings) return;
    CHECK(saveSettings(*settings, file.path(), error));
    std::swap(cards.capture[0], cards.capture[1]);
    std::swap(cards.playback[0], cards.playback[1]);
    CHECK(loadSettings(file.path(), error, &source, &cards) == settings);
    const std::string saved_input = source.at("capture");
    CHECK(!saved_input.empty());
    cards.capture[0] = "USB Right 2";
    CHECK(!loadSettings(file.path(), error, &source, &cards));
    CHECK(error.starts_with(saved_input));
    file.write("capture = name:2\nplayback = 3\n");
    const auto literal = loadSettings(file.path(), error, &source, &cards);
    CHECK(literal && literal->capture == "2" && literal->playback == "name:Rig");
    if (!literal) return;
    CHECK(saveSettings(*literal, file.path(), error));
    CHECK(loadSettings(file.path(), error, &source, &cards) == literal);
    CHECK(loadSettings(file.path(), error) == literal);
    OperatorSettings bad = *literal;
    bad.capture = " 2";
    CHECK(!saveSettings(bad, file.path(), error));
    CHECK(loadSettings(file.path(), error) == literal);
}

ULTRA_TEST(noCardOrSeveralNeverFallsBackToTheDefault) {
    const ScratchFile file("ultra_settings_cards.txt");
    audio::CardDevices cards;
    cards.capture = {"USB Left", "USB Right", "USB Right"};
    cards.playback = {"Speaker"};
    std::string error;
    SettingsSource source;
    for (const char* choice : {"0", "2", "4", "18446744073709551616", "USB", "USB Right", "Speaker",
                               "missing", "name:"}) {
        file.write("callsign = ALPHA\ncapture = " + std::string(choice));
        CHECK(!loadSettings(file.path(), error, &source, &cards));
        CHECK(error.find("line 2: capture") != std::string::npos);
    }
    file.write("capture = 1\nplayback = USB Left\n");
    CHECK(!loadSettings(file.path(), error, &source, &cards));
    CHECK(error.find("line 2: playback") != std::string::npos);
    CHECK(error.find("1 Speaker") != std::string::npos);
    CHECK(error.find("USB Left") == std::string::npos);
}

}  // namespace ultra::app
