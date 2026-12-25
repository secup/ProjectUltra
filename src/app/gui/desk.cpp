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
    SettingsSource source;
    const std::optional<OperatorSettings> settings = loadSettings(file, error, &source);
    if (settings && !source.host_fault.empty())
        error = "Setting not used, and saving replaces it: " + source.host_fault;
    if (!settings) error.insert(0, "The settings file was not taken, and saving replaces it: ");
    return settings.value_or(OperatorSettings{});
}

namespace {

// A failure shows where the file is written.
void makeFolderOf(const std::filesystem::path& file) {
    std::error_code refused;
    std::filesystem::create_directories(file.parent_path(), refused);
}

}  // namespace

Desk::Desk(StationController& station, std::filesystem::path settings_file)
    : station_(station),
      settings_file_(std::move(settings_file)),
      monitoring_(station, station.machine(), callsignsBeside(settings_file_)),
      spectrum_(station.settings().band) {}

CallStatus Desk::callStatus() const {
    if (!in_monitor_) return station_.snapshot().call;
    CallStatus heard;
    heard.rung = monitoring_.heard().rungNow();
    return heard;
}

void Desk::update() {
    station_.update();
    monitoring_.update();
    if (const std::string late = station_.takeRefusal(); !late.empty()) refuse(late);
    if (!radio() || radio()->error.empty()) dismissed_.clear();
    // The monitor hears calls on either band: the wide one holds both.
    spectrum_.listenOn(in_monitor_ ? Band::Wide : station_.settings().band);
    spectrum_.sendAt(station_.settings().tx_level);
    HeardBlock block;
    while (in_monitor_ ? monitoring_.takeHeard(block) : station_.takeHeard(block)) {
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
    makeFolderOf(settings_file_);
    std::string error;
    if (!saveSettings(station_.settings(), settings_file_, error))
        refusal_ = "the settings are in use but were not saved: " + error;
}

void Desk::toMonitor() {
    if (!settings_file_.empty()) makeFolderOf(settings_file_);
    std::string error;
    if (took(monitoring_.start(error), error))
        in_monitor_ = true;
    else
        sound_wanted_ = station_.settings().capture.empty();
}

void Desk::toStation() {
    std::string error;
    in_monitor_ = false;
    took(monitoring_.stop(error), error);
}

void Desk::turnOn() {
    std::string error;
    if (took(station_.start(error), error)) return;
    const OperatorSettings& settings = station_.settings();
    sound_wanted_ =
        !settings.callsign.empty() && (settings.capture.empty() || settings.playback.empty());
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
    const std::optional<rig::RadioState>& now = radio();
    const bool told = !now || (!in_monitor_ && station_.snapshot().power == Power::Off);
    return told || now->error == dismissed_ ? std::string{} : now->error;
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
    std::string stopped;
    if (!monitoring_.takeSettings(stopped)) refuse(stopped);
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
    monitoring_.finish();
    if (std::exchange(closing_, true))
        station_.stopAtOnce();
    else
        station_.stop();
}

}  // namespace ultra::app::gui
