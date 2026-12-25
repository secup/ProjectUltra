// A window can name the settings behind a refusal without parsing the operator's message.

#include <string>
#include <vector>

#include "app/operator_settings.hpp"
#include "app/settings_file.hpp"
#include "check.hpp"
#include "scratch.hpp"

namespace ultra::app {

ULTRA_TEST(aRefusalNamesTheFieldEvenWithoutAFile) {
    OperatorSettings s;
    s.callsign = "ALPHA";
    std::string error;
    std::vector<std::string> fields;
    const auto names = [&](const char* name) {
        CHECK(!planStation(s, error, {}, &fields) && !error.empty());
        CHECK(fields == std::vector<std::string>{name});
    };
    s.recording = true;
    s.ptt.kind = audio::PttKind::SerialRts;
    s.tx_level = 2;
    names("tx_level");
    s.tx_level = 1;
    names("keying_port");
    s.ptt.kind = audio::PttKind::Cat;
    names("radio");
    s.radio = "no such radio";
    names("radio");
    s.radio = "Yaesu FT-891";
    names("keying_port");
    s.ptt.port = "/dev/radio";
    s.keying_baud = "fast";
    names("keying_baud");
    s.keying_baud.clear();
    s.keying_audio = "line";
    names("keying_audio");
    s.keying_audio.clear();
    s.cat_lines = "up";
    names("cat_lines");
    s.cat_lines.clear();
    s.radio = "2";
    s.ptt.port = "shack:0";
    names("keying_port");
    s.ptt = {.kind = audio::PttKind::SerialRts, .port = "/dev/lines"};
    s.cat_port = "shack:0";
    names("cat_port");
    s.cat_port.clear();
    s.ptt.port.clear();
    names("keying_port");
    s.radio.clear();
    s.ptt = {};
    names("recording_folder");
    s.recording = false;
    CHECK(planStation(s, error, {}, &fields) && fields.empty() && error.empty());
}

ULTRA_TEST(onlyTheSelectedKeyingSetsTheRadiosTiming) {
    const ScratchFile file("ultra_settings_inactive.txt");
    std::string error;
    for (const auto kind : {audio::PttKind::Vox, audio::PttKind::SerialRts,
                            audio::PttKind::SerialDtr, audio::PttKind::Cat}) {
        OperatorSettings settings;
        settings.callsign = "ALPHA";
        settings.ptt.kind = kind;
        settings.ptt.port = "radio";
        settings.radio = kind == audio::PttKind::Cat ? "Yaesu FT-891" : "";
        const bool vox = kind == audio::PttKind::Vox;
        if (vox) {
            settings.command_latency_ms = 1e60;
            settings.tx_delay_ms = -1;
            settings.ptt_tail_ms = 3000;
        } else {
            settings.vox_attack_ms = -1;
            settings.vox_hang_ms = 1e60;
        }
        CHECK(saveSettings(settings, file.path(), error));
        const auto loaded = loadSettings(file.path(), error);
        CHECK(loaded == settings);
        if (!loaded) return;
        const auto plan = planStation(*loaded, error);
        CHECK(plan && error.empty());
        if (!plan) continue;
        const auto& k = plan->station.keying;
        if (vox)
            CHECK(k.command_latency == 0 && k.tx_delay == 0 && k.ptt_tail == 0);
        else
            CHECK(k.vox_attack == 0 && k.vox_hang == 0);
        settings.ptt.kind = vox ? audio::PttKind::SerialRts : audio::PttKind::Vox;
        CHECK(!planStation(settings, error) && !error.empty());
    }
}

ULTRA_TEST(aTimingFaultNamesOnlyTheSettingsThatCanAffectTheLimit) {
    OperatorSettings s;
    s.callsign = "ALPHA";
    std::vector<std::string> fields;
    std::string error;
    const auto refused = [&](const std::vector<std::string>& names) {
        CHECK(!planStation(s, error, {}, &fields) && !error.empty());
        CHECK(fields == names);
    };

    s.rx_recovery_ms = 2550;
    refused({"rx_recovery_ms", "vox_hang_ms"});
    s.ptt.kind = audio::PttKind::Cat;
    s.radio = "2";
    refused({"rx_recovery_ms", "ptt_tail_ms", "command_latency_ms"});

    s.rx_recovery_ms = 20;
    s.input_latency_ms = s.output_latency_ms = 900;
    refused({"input_latency_ms", "output_latency_ms", "command_latency_ms", "tx_delay_ms"});
    s.ptt.kind = audio::PttKind::Vox;
    refused({"input_latency_ms", "output_latency_ms", "vox_attack_ms"});
}

}  // namespace ultra::app
