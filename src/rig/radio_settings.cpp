#include "rig/radio_settings.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <numeric>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "rig/radio_config.hpp"
#include "rig/radio_models.hpp"

namespace ultra::rig {

namespace {

constexpr std::size_t kNearest = 5;  // titles in an error

std::string_view trimmed(std::string_view text) {
    constexpr std::string_view kBlank = " \t\r\n";
    const auto first = text.find_first_not_of(kBlank);
    if (first == std::string_view::npos) return {};
    return text.substr(first, text.find_last_not_of(kBlank) - first + 1);
}

std::string lowered(std::string_view text) {
    std::string low(text);
    std::ranges::transform(low, low.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return low;
}

// Letters, digits and the plus that tells some models apart.
std::string bare(std::string_view text) {
    std::string low = lowered(text);
    std::erase_if(low, [](unsigned char c) { return std::isalnum(c) == 0 && c != '+'; });
    return low;
}

template <class Number>
std::optional<Number> numberIn(std::string_view text) {
    Number number{};
    const std::string digits(text);
    const char* end = digits.data() + digits.size();
    const auto [stopped, failed] = std::from_chars(digits.data(), end, number);
    if (digits.empty() || failed != std::errc{} || stopped != end) return std::nullopt;
    return number;
}

// The letters to change, add or drop between the two.
std::size_t lettersApart(std::string_view from, std::string_view to) {
    std::vector<std::size_t> row(to.size() + 1);
    std::iota(row.begin(), row.end(), std::size_t{0});
    for (std::size_t i = 0; i < from.size(); ++i) {
        std::size_t diagonal = std::exchange(row[0], i + 1);
        for (std::size_t j = 0; j < to.size(); ++j) {
            const std::size_t change = diagonal + (from[i] == to[j] ? 0 : 1);
            diagonal = row[j + 1];
            row[j + 1] = std::min({change, diagonal + 1, row[j] + 1});
        }
    }
    return row.back();
}

using Written = std::string (*)(std::string_view);

std::vector<const RadioModel*> modelsWritten(Written as, std::string_view text,
                                             const std::vector<RadioModel>& among) {
    const std::string wanted = as(text);
    std::vector<const RadioModel*> found;
    if (wanted.empty()) return found;
    for (const RadioModel& model : among)
        if (as(radioTitle(model)) == wanted) found.push_back(&model);
    if (!found.empty()) return found;
    for (const RadioModel& model : among)
        if (as(model.name) == wanted) found.push_back(&model);
    return found;
}

// Those that hold the text first, then by the letters that differ.
std::vector<const RadioModel*> nearestTo(std::string_view text,
                                         const std::vector<RadioModel>& among) {
    const std::string wanted = bare(text);
    std::vector<std::pair<std::size_t, const RadioModel*>> ranked;
    for (const RadioModel& model : among) {
        const std::string title = bare(radioTitle(model));
        const std::size_t apart =
            std::min(lettersApart(wanted, title), lettersApart(wanted, bare(model.name)));
        const bool holds = !wanted.empty() && title.find(wanted) != std::string::npos;
        ranked.emplace_back(holds ? 0 : apart, &model);
    }
    std::ranges::stable_sort(ranked, {}, &std::pair<std::size_t, const RadioModel*>::first);
    std::vector<const RadioModel*> nearest;
    for (const auto& [apart, model] : ranked)
        if (nearest.size() < kNearest) nearest.push_back(model);
    return nearest;
}

std::string titlesOf(const std::vector<const RadioModel*>& models) {
    std::string titles;
    for (const RadioModel* model : models)
        titles += (titles.empty() ? "" : ", ") + radioTitle(*model);
    return titles;
}

template <class Choice>
struct Word {
    std::string_view text;
    Choice choice;
};

// The choice `text` names, `chosen` left as it is by an empty one; false, and `error`, for none.
template <class Choice>
bool choose(std::string_view setting, std::string_view text,
            std::initializer_list<Word<Choice>> words, Choice& chosen, std::string& error) {
    const std::string word = lowered(trimmed(text));
    if (word.empty()) return true;
    std::string known;
    for (const auto& [name, choice] : words) {
        if (name == word) {
            chosen = choice;
            return true;
        }
        known += (known.empty() ? "" : ", ") + std::string(name);
    }
    error = std::string(setting) + " must be " + known + ", not " + word;
    return false;
}

// "host:port", "host" at the radio's usual port, an IPv6 address in brackets before a port.
bool readAddress(std::string_view setting, std::string_view text, RadioConfig& config,
                 std::string& error) {
    if (text.empty()) return true;
    std::string_view host = text;
    std::string_view port;
    const auto colon = text.rfind(':');
    const auto bracket = text.rfind(']');
    if (text.front() == '[' && bracket != std::string_view::npos) {
        host = text.substr(1, bracket - 1);
        port = text.substr(bracket + 1);
    } else if (colon != std::string_view::npos && text.find(':') == colon) {
        host = text.substr(0, colon);
        port = text.substr(colon);
    }
    const bool named = !port.empty();
    const auto number = numberIn<std::uint16_t>(named ? port.substr(1) : port);
    if (host.empty() || (named && (port.front() != ':' || number.value_or(0) == 0))) {
        error =
            std::string(setting) + " must be host:port for this radio, not " + std::string(text);
        return false;
    }
    config.host = std::string(host);
    if (number) config.tcp_port = *number;
    return true;
}

bool readBaud(std::string_view text, RadioConfig& config, std::string& error) {
    if (text.empty()) return true;
    const int baud = numberIn<int>(text).value_or(0);
    if (baud <= 0) {
        error = "keying_baud must be a number such as 38400, not " + std::string(text);
        return false;
    }
    config.baud = baud;
    return true;
}

}  // namespace

std::string radioTitle(const RadioModel& model) {
    return model.maker + " " + model.name;
}

const RadioModel* radioNamed(std::string_view text, std::string& error,
                             const std::vector<RadioModel>& among) {
    const std::string_view name = trimmed(text);
    if (name.empty()) {
        error = "no radio model given";
        return nullptr;
    }
    if (const auto number = numberIn<int>(name)) {
        const auto it = std::ranges::find(among, *number, &RadioModel::number);
        if (it != among.end()) return &*it;
    }
    for (const Written as : {Written{lowered}, Written{bare}}) {
        const auto found = modelsWritten(as, name, among);
        if (found.size() == 1) return found.front();
        if (found.empty()) continue;
        error = "several radio models match " + std::string(name) + ": " + titlesOf(found);
        return nullptr;
    }
    error = "unknown radio model " + std::string(name) +
            ". Closest: " + titlesOf(nearestTo(name, among));
    return nullptr;
}

std::optional<RadioConfig> radioConfigOf(const RadioSettings& settings, std::string& error) {
    const RadioModel* model = radioNamed(settings.radio, error);
    if (model == nullptr) return std::nullopt;
    RadioConfig config{.model = model->number, .tcp_port = model->tcp_port};
    const bool understood =
        choose<RadioKeying>("keying", settings.keying,
                            {{"vox", RadioKeying::Elsewhere},
                             {"rts", RadioKeying::Rts},
                             {"dtr", RadioKeying::Dtr},
                             {"cat", RadioKeying::Cat}},
                            config.keying, error) &&
        choose<RadioAudio>("keying_audio", settings.keying_audio,
                           {{"data", RadioAudio::Data}, {"mic", RadioAudio::Microphone}},
                           config.audio, error) &&
        choose<CatLines>("cat_lines", settings.cat_lines,
                         {{"low", CatLines::Low}, {"high", CatLines::High}}, config.cat_lines,
                         error) &&
        readBaud(trimmed(settings.keying_baud), config, error);
    if (!understood) return std::nullopt;
    const std::string_view cat_port = trimmed(settings.cat_port);
    const bool apart = !cat_port.empty() &&
                       (config.keying == RadioKeying::Rts || config.keying == RadioKeying::Dtr);
    if (apart) config.keying = RadioKeying::Elsewhere;
    const std::string_view port = apart ? cat_port : trimmed(settings.keying_port);
    if (model->port != RadioPort::Network)
        config.port = std::string(port);
    else if (!readAddress(apart ? "cat_port" : "keying_port", port, config, error))
        return std::nullopt;
    return config;
}

}  // namespace ultra::rig
