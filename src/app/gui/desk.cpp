#include "app/gui/desk.hpp"

#include <algorithm>
#include <optional>
#include <system_error>
#include <utility>
#include <vector>

#include "app/settings_file.hpp"

namespace ultra::app::gui {

OperatorSettings settingsAtStart(const std::filesystem::path& file, std::string& error) {
    std::error_code ignored;
    if (file.empty() || !std::filesystem::exists(file, ignored)) return {};
    return loadSettings(file, error).value_or(OperatorSettings{});
}

Desk::Desk(StationController& station, std::filesystem::path settings_file)
    : station_(station),
      settings_file_(std::move(settings_file)),
      spectrum_(station.settings().band) {}

void Desk::update() {
    station_.update();
    spectrum_.listenOn(station_.settings().band);
    HeardBlock block;
    while (station_.takeHeard(block)) {
        spectrum_.take(block);
        level_.take(block);
    }
}

bool Desk::took(bool accepted, const std::string& error) {
    refusal_ = accepted ? std::string{} : error;
    return accepted;
}

void Desk::keepSettings() {
    if (settings_file_.empty()) return;
    std::error_code refused;
    std::filesystem::create_directories(settings_file_.parent_path(), refused);
    std::string error;
    if (!saveSettings(station_.settings(), settings_file_, error))
        refusal_ = "the settings are in use but were not saved: " + error;
}

void Desk::turnOn() {
    std::string error;
    took(station_.start(error), error);
}

void Desk::turnOff() {
    dismiss();
    station_.stop();
}

void Desk::stopAtOnce() {
    dismiss();
    station_.stopAtOnce();
}

void Desk::call() {
    std::string error;
    took(station_.call(form.to, error), error);
}

void Desk::hangUp() {
    std::string error;
    took(station_.hangUp(error), error);
}

void Desk::setTakeCalls(bool on) {
    std::string error;
    if (took(station_.takeCalls(on, error), error)) keepSettings();
}

void Desk::setBand(Band band) {
    OperatorSettings settings = station_.settings();
    settings.band = band;
    std::string error;
    took(apply(settings, error), error);
}

bool Desk::apply(const OperatorSettings& settings, std::string& error) {
    if (!station_.configure(settings, error)) return false;
    dismiss();
    keepSettings();
    return true;
}

void Desk::queueText() {
    std::string error;
    if (took(station_.sendText(form.to, form.text, error), error)) form.text.clear();
}

void Desk::queueFile() {
    std::string error;
    const std::filesystem::path file = pathOf(form.file);
    std::optional<std::vector<std::uint8_t>> bytes = readToSend(file, error);
    if (!bytes) {
        refuse(error);
        return;
    }
    if (took(station_.sendFile(form.to, pathText(file.filename()), std::move(*bytes), error),
             error))
        form.file.clear();
}

std::size_t Desk::queuedForCall() const {
    const std::optional<wire::Callsign> to = wire::makeCallsign(form.to);
    if (!to) return 0;
    const std::string peer = callsignText(*to);
    return static_cast<std::size_t>(
        std::ranges::count_if(station_.log().entries(), [&peer](const LogEntry& entry) {
            return entry.direction == Direction::Sent && entry.progress == Progress::Queued &&
                   entry.peer == peer;
        }));
}

void Desk::close() {
    if (std::exchange(closing_, true))
        station_.stopAtOnce();
    else
        station_.stop();
}

}  // namespace ultra::app::gui
