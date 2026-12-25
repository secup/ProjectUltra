// What the settings must say for the monitor, and what may be kept before a station can run on
// them.

#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "app/operator_settings.hpp"
#include "check.hpp"

namespace ultra::app {

// It neither transmits nor plays, so what a station needs for that is not asked of it.
ULTRA_TEST(theMonitorNeedsOnlyACardToHear) {
    std::string error;
    OperatorSettings settings;
    std::vector<std::string> fields;
    CHECK(!planMonitor(settings, error, {}, &fields));  // never a device nobody chose
    CHECK(fields == std::vector<std::string>{"capture"});
    CHECK(error == "no sound card input is chosen");
    settings.capture = "the radio";
    settings.playback = "gone";
    const auto plan = planMonitor(settings, error);
    CHECK(plan && plan->card.capture == "the radio" && plan->card.capture_only);
    CHECK(plan && plan->card.playback.empty() && !plan->save_to);
    settings.monitor_save = true;
    CHECK(!planMonitor(settings, error, {}, &fields));
    CHECK(fields == std::vector<std::string>{"monitor_folder"} && !error.empty());
    settings.monitor_folder = "received";
    const auto saving = planMonitor(settings, error, {}, &fields);
    CHECK(saving && saving->bytes_a_day == 100'000'000 && fields.empty());
    settings.monitor_mb_a_day = std::nan("");
    CHECK(!planMonitor(settings, error, {}, &fields));
    CHECK(fields == std::vector<std::string>{"monitor_mb_a_day"});
}

ULTRA_TEST(theMonitorHearsTheChosenChannel) {
    std::string error;
    std::vector<std::string> fields;
    OperatorSettings settings;
    settings.capture = "the radio";
    settings.input_channel = 2;
    const auto plan = planMonitor(settings, error);
    CHECK(plan && plan->card.input_channel == 2);
    for (const int none : {-1, 33}) {
        settings.input_channel = none;
        CHECK(!planMonitor(settings, error, {}, &fields));
        CHECK(fields == std::vector<std::string>{"input_channel"});
    }
}

// Its radio on CAT is read where the settings name one; keying not all set yet is no fault here.
ULTRA_TEST(theMonitorReadsTheRadioTheSettingsName) {
    std::string error;
    OperatorSettings settings;
    settings.capture = "the radio";
    settings.ptt.kind = audio::PttKind::Cat;
    CHECK(!planRadio(settings, error));
    std::optional<MonitorPlan> plan = planMonitor(settings, error);
    CHECK(plan && !plan->radio && error.empty());
    settings.radio = "2";  // Hamlib's rigctld
    settings.ptt.port = "127.0.0.1:4532";
    plan = planMonitor(settings, error);
    CHECK(plan && plan->radio && plan->radio->tcp_port == 4532);
}

// Kept without a callsign or sound devices, which only starting asks for.
ULTRA_TEST(whatIsNotChosenYetKeepsNoSettingsFromBeingSaved) {
    std::string error;
    std::vector<std::string> fields;
    OperatorSettings settings;
    CHECK(checkSettings(settings, error) && !planStation(settings, error));
    settings.callsign = "VE2ABC";
    CHECK(checkSettings(settings, error));
    CHECK(!planStation(settings, error, {}, &fields));
    CHECK(fields == std::vector<std::string>{"capture"});
    settings.tx_level = 2.0;
    CHECK(!checkSettings(settings, error, {}, &fields));
    CHECK(fields == std::vector<std::string>{"tx_level"});
}

}  // namespace ultra::app
