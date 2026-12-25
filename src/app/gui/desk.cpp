#include "app/gui/desk.hpp"

#include <algorithm>
#include <iterator>
#include <optional>
#include <system_error>
#include <utility>
#include <vector>

#include "app/settings_file.hpp"
#include "app/words.hpp"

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
    if (const std::string late = station_.takeRefusal(); !late.empty()) refuse(late);
    const std::optional<rig::RadioState>& radio = station_.snapshot().radio;
    if (!radio || radio->error.empty()) dismissed_.clear();
    spectrum_.listenOn(station_.settings().band);
    spectrum_.sendAt(station_.settings().tx_level);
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

void Desk::abort() {
    std::string error;
    took(station_.abort(error), error);
}

void Desk::sendOwedIdent() {
    std::string error;
    took(station_.sendOwedIdent(error), error);
}

void Desk::call() {
    std::string error;
    took(station_.call(form.to, error), error);
}

void Desk::hangUp() {
    std::string error;
    took(station_.hangUp(error), error);
}

void Desk::callAnyway() {
    std::string error;
    took(station_.callAnyway(error), error);
}

void Desk::tune(std::int64_t frequency_hz, const std::string& mode) {
    std::string error;
    took(station_.tuneRadio(frequency_hz, mode, error), error);
}

bool Desk::testRadio(const OperatorSettings& settings, std::string& error) {
    return station_.testRadio(settings, error);
}

std::string Desk::radioTrouble() const {
    const std::optional<rig::RadioState>& radio = station_.snapshot().radio;
    const bool told = !radio || station_.snapshot().power == Power::Off;
    return told || radio->error == dismissed_ ? std::string{} : radio->error;
}

void Desk::dismissTrouble() {
    dismissed_ = radioTrouble();
}

void Desk::setAnswering(session::Answering answering) {
    std::string error;
    if (took(station_.setAnswering(answering, error), error)) keepSettings();
}

void Desk::accept(const std::string& caller) {
    std::string error;
    took(station_.acceptCall(caller, error), error);
}

void Desk::refuseCaller(const std::string& caller) {
    std::string error;
    took(station_.refuseCall(caller, error), error);
}

void Desk::setBand(Band band) {
    OperatorSettings settings = station_.settings();
    settings.band = band;
    std::string error;
    if (!apply(settings, error)) refuse(error);  // accepted, it may still warn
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

std::string Desk::queuedForCall() const {
    const std::optional<wire::Callsign> to = wire::makeCallsign(form.to);
    if (!to) return {};
    const std::string peer = callsignText(*to);
    const std::size_t going = station_.outbox().nextBatch(peer).size();
    return queuedText(going, station_.outbox().waiting(peer).size() - going);
}

std::string Desk::timeForCall() const {
    const std::optional<wire::Callsign> to = wire::makeCallsign(form.to);
    if (!to) return {};
    const std::string peer = callsignText(*to);
    if (station_.outbox().nextBatch(peer).empty()) return {};
    return forecastText(peer, station_.forecast(peer));
}

void Desk::remove(const std::vector<std::uint64_t>& ids) {
    std::string error;
    took(station_.remove(ids, error), error);
}

void Desk::removeQueued() {
    std::string error;
    took(station_.removeQueued({}, error), error);
}

std::vector<std::uint64_t> Desk::sentOf(const std::vector<std::uint64_t>& ids) const {
    std::vector<std::uint64_t> sent;
    std::ranges::copy_if(ids, std::back_inserter(sent), [this](std::uint64_t id) {
        const LogEntry* const entry = station_.log().find(id);
        return entry != nullptr && entry->direction == Direction::Sent && isFinished(*entry);
    });
    return sent;
}

void Desk::sendAgain(const std::vector<std::uint64_t>& ids) {
    for (const std::uint64_t id : sentOf(ids)) {
        std::string error;
        if (!took(station_.sendAgain(id, error), error)) return;
    }
}

std::string Desk::questionBefore(const std::vector<std::uint64_t>& ids) const {
    std::size_t queued = 0;
    std::size_t received = 0;
    for (const std::uint64_t id : ids) {
        const LogEntry* const entry = station_.log().find(id);
        if (entry == nullptr || station_.outbox().underWay(*entry)) continue;
        if (entry->progress == Progress::Queued) ++queued;
        if (entry->direction == Direction::Received) ++received;
    }
    std::string question;
    if (queued > 1) question = std::to_string(queued) + " queued entries will not be sent.";
    if (received != 0) {
        if (!question.empty()) question += " ";
        question += received == 1 ? "What was received is lost, unless you saved it."
                                  : std::to_string(received) +
                                        " received entries are lost, but for what you saved.";
    }
    return question;
}

bool Desk::closed() const {
    const StationSnapshot& now = station_.snapshot();
    return closing_ && now.power == Power::Off && !now.may_transmit;
}

void Desk::close() {
    if (std::exchange(closing_, true))
        station_.stopAtOnce();
    else
        station_.stop();
}

}  // namespace ultra::app::gui
