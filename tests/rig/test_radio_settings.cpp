// A radio as its operator types it.

#include <optional>
#include <string>
#include <vector>

#include "check.hpp"
#include "rig/radio_config.hpp"
#include "rig/radio_models.hpp"
#include "rig/radio_settings.hpp"

namespace ultra::rig {

namespace {

int numberOf(const char* text) {
    std::string error;
    const RadioModel* model = radioNamed(text, error);
    CHECK((model == nullptr) != error.empty());
    return model == nullptr ? 0 : model->number;
}

std::string refusalOf(const RadioSettings& settings) {
    std::string error;
    CHECK(!radioConfigOf(settings, error).has_value());
    return error;
}

bool holds(const std::string& text, const char* words) {
    return text.find(words) != std::string::npos;
}

}  // namespace

ULTRA_TEST(everyRadioIsFoundByItsNumberAndItsTitle) {
    for (const RadioModel& model : radioModels()) {
        std::string error;
        CHECK(radioNamed(std::to_string(model.number), error) == &model);
        CHECK(radioNamed(radioTitle(model), error) == &model);
    }
}

ULTRA_TEST(aRadioIsFoundHoweverItsNameIsWritten) {
    const int radio = numberOf("Yaesu FT-891");
    CHECK(radio == 1036);
    for (const char* text : {"yaesu ft-891", "FT-891", "ft891", " YAESU  FT 891 ", "1036"})
        CHECK(numberOf(text) == radio);
}

ULTRA_TEST(aNameOfNoRadioIsAnsweredWithTheNearest) {
    std::string error;
    for (const char* text : {"FT-892", "Yeasu FT-891", "891"}) {
        error.clear();
        CHECK(radioNamed(text, error) == nullptr);
        CHECK(holds(error, "Yaesu FT-891"));
    }
    CHECK(radioNamed("  ", error) == nullptr && holds(error, "no radio model"));
}

// Neither is guessed, however the shared name is written; a title still tells them apart.
ULTRA_TEST(aNameOfSeveralRadiosIsNotGuessed) {
    const std::vector<RadioModel> models{{.number = 1, .maker = "North", .name = "TX-7"},
                                         {.number = 2, .maker = "South", .name = "TX-7"},
                                         {.number = 3, .maker = "South", .name = "TX-7+"}};
    for (const char* text : {"TX-7", "tx7"}) {
        std::string error;
        CHECK(radioNamed(text, error, models) == nullptr);
        CHECK(holds(error, "several") && holds(error, "North TX-7, South TX-7"));
    }
    std::string error;
    CHECK(radioNamed("south tx7", error, models) == &models[1]);
    CHECK(radioNamed("TX7+", error, models) == &models[2]);
}

// Titles that differ only in their blanks and dashes: as listed each is its own radio, written
// otherwise it is either, and the order of the list decides nothing.
ULTRA_TEST(aTitleOfSeveralRadiosIsNotGuessed) {
    const std::vector<RadioModel> models{{.number = 1, .maker = "North", .name = "TX-71"},
                                         {.number = 2, .maker = "North", .name = "TX-7 1"},
                                         {.number = 3, .maker = "Far", .name = "North TX71"}};
    std::string error;
    CHECK(radioNamed("north tx-71", error, models) == &models[0]);
    CHECK(radioNamed("North TX-7 1", error, models) == &models[1]);
    CHECK(radioNamed("North TX71", error, models) == &models[2]);
    CHECK(radioNamed("north-tx71", error, models) == nullptr);
    CHECK(holds(error, "several") && holds(error, "North TX-71, North TX-7 1"));
}

ULTRA_TEST(theSettingsTextsMakeARadio) {
    std::string error;
    const auto serial = radioConfigOf({.radio = "FT-891",
                                       .keying = "DTR",
                                       .keying_port = " /dev/cu.usb-1 ",
                                       .keying_baud = "38400",
                                       .cat_lines = "high"},
                                      error);
    CHECK(serial.has_value());
    if (serial) {
        CHECK(serial->model == 1036 && serial->port == "/dev/cu.usb-1" && serial->baud == 38400);
        CHECK(serial->keying == RadioKeying::Dtr && serial->cat_lines == CatLines::High);
    }
    const auto plain = radioConfigOf({.radio = "FT-891", .keying_port = "COM3"}, error);
    CHECK(plain.has_value());
    if (plain) {
        CHECK(plain->keying == RadioKeying::Cat && plain->audio == RadioAudio::Unset);
        CHECK(plain->cat_lines == CatLines::Low && plain->baud == 0);
    }
    const auto vox = radioConfigOf({.radio = "2", .keying = "vox"}, error);
    CHECK(vox && vox->keying == RadioKeying::Elsewhere);
    const auto mic = radioConfigOf({.radio = "2", .keying_audio = "mic"}, error);
    CHECK(mic && mic->audio == RadioAudio::Microphone);
}

// RTS or DTR of another port: CAT has its own, and only asks.
ULTRA_TEST(aCatPortApartFromTheKeyingLinesIsTheRadios) {
    std::string error;
    const auto serial = radioConfigOf(
        {.radio = "FT-891", .keying = "rts", .keying_port = "COM3", .cat_port = "COM4"}, error);
    CHECK(serial && serial->port == "COM4" && serial->keying == RadioKeying::Elsewhere);
    const auto net = radioConfigOf(
        {.radio = "2", .keying = "dtr", .keying_port = "COM3", .cat_port = "shack:4540"}, error);
    CHECK(net && net->host == "shack" && net->tcp_port == 4540);
    CHECK(net && net->port.empty() && net->keying == RadioKeying::Elsewhere);
    const auto cat = radioConfigOf(
        {.radio = "FT-891", .keying = "cat", .keying_port = "COM3", .cat_port = "COM4"}, error);
    CHECK(cat && cat->port == "COM3" && cat->keying == RadioKeying::Cat);
    CHECK(holds(refusalOf({.radio = "2", .keying = "rts", .cat_port = "shack:x"}),
                "cat_port must be"));
}

ULTRA_TEST(aNetworkRadioIsNamedByHostAndPort) {
    struct Case {
        const char* radio;
        const char* text;
        const char* host;
        int port;
    };
    for (const Case& c : {Case{"2", "", "127.0.0.1", 4532}, Case{"2", "shack", "shack", 4532},
                          Case{"2", "shack:4540", "shack", 4540}, Case{"2", "::1", "::1", 4532},
                          Case{"2", "[::1]:4540", "::1", 4540}, Case{"2", "[::1]", "::1", 4532},
                          Case{"4", "", "127.0.0.1", 12345}}) {
        std::string error;
        const auto config = radioConfigOf({.radio = c.radio, .keying_port = c.text}, error);
        CHECK(config && config->host == c.host && config->tcp_port == c.port);
        CHECK(config && config->port.empty());
    }
    for (const char* text : {"shack:", ":4532", "shack:0", "shack:70000", "shack:x", "[::1]x"})
        CHECK(holds(refusalOf({.radio = "2", .keying_port = text}), "host:port"));
}

ULTRA_TEST(aTextThatMeansNothingIsRefusedInPlainWords) {
    CHECK(holds(refusalOf({.radio = "FT-891", .keying = "rigctld"}), "vox, rts, dtr, cat"));
    CHECK(holds(refusalOf({.radio = "FT-891", .keying_audio = "usb"}), "data, mic"));
    CHECK(holds(refusalOf({.radio = "FT-891", .cat_lines = "off"}), "low, high"));
    for (const char* baud : {"fast", "-9600", "0", "9600 8N1"})
        CHECK(holds(refusalOf({.radio = "FT-891", .keying_baud = baud}), "38400"));
    CHECK(!refusalOf({}).empty());
}

}  // namespace ultra::rig
