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

Monitoring::Monitoring(StationController& station, Machine machine,
                       std::filesystem::path names_file)
    : station_(station),
      machine_(std::move(machine)),
      names_file_(std::move(names_file)),
      shown_(kShownBlocks) {}

Monitoring::~Monitoring() {
    if (!on()) return;
    card_->stop();
    station_.stayOff();
}

bool Monitoring::start(std::string& error) {
    if (on()) return true;
    const std::optional<MonitorPlan> plan = planMonitor(station_.settings(), error);
    if (!plan || !station_.standAside(error)) return false;
    if (listen(*plan, error)) return true;
    std::string also;
    if (!station_.comeBack(also)) error += "; the station did not come back: " + also;
    return false;
}

bool Monitoring::listen(const MonitorPlan& plan, std::string& error) {
    plan_ = plan;
    lost_ = 0;
    fault_.clear();
    files_problem_.clear();
    names_.reset();
    files_.reset();
    constellation_.clear();
    if (!names_file_.empty()) {
        names_.emplace(names_file_);
        files_problem_ = names_->problem();
        list_.setNames(names_->names());
    }
    if (plan.save_to) files_.emplace(*plan.save_to, plan.bytes_a_day);
    try {
        listener_ = std::make_unique<Listener>(machine_.threading, shown_, plan.card.period_samples,
                                               list_.names());
        if (plan.radio) reader_ = std::make_unique<RadioReader>(*plan.radio);
    } catch (const std::system_error& refused) {
        error = std::string("the system refused the monitor its thread: ") + refused.what();
        listener_.reset();
        return false;
    }
    card_ = machine_.open(plan.card, *listener_, error);
    if (!card_ || !card_->start(error)) {
        card_.reset();
        listener_.reset();
        reader_.reset();
        return false;
    }
    capture_ = card_->captureName();
    return true;
}

bool Monitoring::takeSettings(std::string& error) {
    if (!on()) return true;
    const std::optional<MonitorPlan> plan = planMonitor(station_.settings(), error);
    if (!plan) return false;
    if (*plan == plan_) return true;
    close();
    if (listen(*plan, error)) return true;
    fault_ = error;
    station_.stayOff();
    return false;
}

void Monitoring::finish() {
    if (!on()) return;
    close();
    station_.stayOff();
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
    finish();
    fault_ = std::move(fault);
}

void Monitoring::close() {
    card_->stop();
    take();
    list_.close();
    saveItems(machine_.utc());
    saveNames();
    air_ = {};
    constellation_.clear();
    card_.reset();
    listener_.reset();
    reader_.reset();  // its port is the station's again
    radio_.reset();
}

void Monitoring::take() {
    const AirClock clock{.utc = machine_.utc(), .samples = listener_->now()};
    lost_ = listener_->lost();
    Listener::Told told = listener_->look();
    air_ = told.air;
    if (reader_) radio_ = reader_->state();
    constellation_.robustFrame(told.robust_end);
    if (told.points) constellation_.add(*told.points, clock.samples);
    constellation_.advance(clock.samples);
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

void Monitoring::clearHeard() {
    list_.settle();
    saveItems(machine_.utc());
    list_.clear();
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
        line->on_disk = file.has_value();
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
