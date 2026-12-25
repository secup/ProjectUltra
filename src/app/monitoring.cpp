#include "app/monitoring.hpp"

#include <span>
#include <system_error>
#include <utility>
#include <variant>
#include <vector>

#include "app/files.hpp"
#include "audio/sound_card.hpp"
#include "base/sample_time.hpp"

namespace ultra::app {

namespace {

// Two seconds of the card's periods.
constexpr std::size_t kShownBlocks = 200;

}  // namespace

Monitoring::Monitoring(StationController& station, Machine machine)
    : station_(station), machine_(std::move(machine)), shown_(kShownBlocks) {}

Monitoring::~Monitoring() {
    if (!on()) return;
    card_->stop();
    station_.stayOff();
}

bool Monitoring::start(const MonitorSettings& settings, std::string& error) {
    if (on()) return true;
    if (!station_.standAside(error)) return false;
    fault_.clear();
    files_problem_.clear();
    names_.reset();
    files_.reset();
    if (!settings.names_file.empty()) {
        names_.emplace(settings.names_file);
        files_problem_ = names_->problem();
        list_.setNames(names_->names());
    }
    if (settings.save_to) files_.emplace(*settings.save_to, settings.bytes_a_day);
    if (listen(error)) return true;
    card_.reset();
    listener_.reset();
    std::string also;
    if (!station_.comeBack(also)) error += "; the station did not come back: " + also;
    return false;
}

bool Monitoring::listen(std::string& error) {
    const audio::SoundCardConfig config{.capture = station_.settings().capture,
                                        .playback = station_.settings().playback};
    lost_ = 0;
    try {
        listener_ = std::make_unique<Listener>(machine_.threading, shown_, config.period_samples,
                                               list_.names());
    } catch (const std::system_error& refused) {
        error = std::string("the system refused the monitor its thread: ") + refused.what();
        return false;
    }
    card_ = machine_.open(config, *listener_, error);
    return card_ && card_->start(error);
}

bool Monitoring::stop(std::string& error) {
    if (!on()) return true;
    close();
    return station_.comeBack(error);
}

void Monitoring::update() {
    if (!on()) return;
    take();
    std::string fault = card_->fault();
    if (fault.empty()) return;
    fault_ = std::move(fault);
    close();
    station_.stayOff();
}

void Monitoring::close() {
    card_->stop();
    take();
    list_.close();
    saveItems(std::chrono::system_clock::now());
    saveNames();
    card_.reset();
    listener_.reset();
}

void Monitoring::take() {
    const AirClock clock{.utc = std::chrono::system_clock::now(), .samples = listener_->now()};
    lost_ = listener_->lost();
    Listener::Told told = listener_->look();
    if (told.heard.empty()) return;
    for (monitor::Heard& heard : told.heard)
        list_.add(std::move(heard), clock);
    for (const monitor::CallRecord& record : told.calls)
        list_.add(record, clock);
    const bool learned = told.names.size() > list_.names().size();
    list_.setNames(std::move(told.names));
    if (learned) saveNames();
    saveItems(clock.utc);
}

// A message is read in the list; a file is what an operator wants on the disk.
void Monitoring::saveItems(std::chrono::system_clock::time_point now) {
    for (const std::uint64_t id : list_.takeItems()) {
        HeardList::Line* const line = list_.find(id);
        if (!files_ || line == nullptr) continue;
        const auto& read = std::get<monitor::ItemRead>(line->heard.what);
        if (read.described && read.item.metadata.type == link::ContentType::Message) continue;
        const auto today = std::chrono::floor<std::chrono::days>(now);
        std::string error;
        const auto file = files_->save(read.item, today, error);
        line->saved = file ? "saved as " + pathText(*file) : error;
    }
}

void Monitoring::saveNames() {
    if (!names_ || list_.names().empty()) return;
    std::string error;
    files_problem_ = names_->save(list_.names(), error) ? names_->problem() : error;
}

double Monitoring::lostSeconds() const {
    return secondsFromSamples(static_cast<SampleTime>(lost_));
}

}  // namespace ultra::app
