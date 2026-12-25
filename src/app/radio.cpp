#include "app/radio.hpp"

#include <utility>

#include "base/sample_time.hpp"

namespace ultra::app {

namespace {

bool isStuck(audio::PttFault fault) {
    return fault == audio::PttFault::ReleaseFailed || fault == audio::PttFault::CommandHangs;
}

const char* reasonOf(audio::PttFault fault) {
    switch (fault) {
        case audio::PttFault::CommandFailed:
            return "a keying command failed, and the radio was released";
        case audio::PttFault::CardStalled:
            return "the sound card stopped while the radio was keyed, and the radio was released";
        case audio::PttFault::HeldTooLong:
            return "the radio was keyed longer than any transmission lasts, and was released";
        case audio::PttFault::ReleaseFailed:
        case audio::PttFault::CommandHangs:
            return "the radio does not answer the command that releases it";
        case audio::PttFault::None:
            break;
    }
    return "";
}

}  // namespace

std::unique_ptr<Radio> Radio::open(const Machine& machine, const StationPlan& plan,
                                   audio::CardCallback& station, std::string& error) {
    std::unique_ptr<Card> card = machine.open(plan.card, station, error);
    if (!card) return nullptr;
    std::unique_ptr<Radio> radio(new Radio(std::move(card)));
    if (plan.ptt.kind == audio::PttKind::Vox) return radio;
    std::unique_ptr<audio::PttSwitch> keys = machine.open_ptt(plan.ptt, error);
    if (!keys) return nullptr;
    Card& followed = *radio->card_;
    radio->line_ = std::make_unique<audio::PttLine>(
        std::move(keys),
        audio::PttLine::Source{.edges = [&followed] { return followed.pttEdges(); },
                               .periods = [&followed] { return followed.periods(); }},
        audio::PttLimits{.longest = plan.longest_key_down, .stall = followed.stallBound()});
    return radio;
}

void Radio::stop() {
    if (line_) released_ = line_->close();
    card_->stop();
}

std::string Radio::fault() {
    std::string why = card_->fault();
    if (why.empty() && line_) why = reasonOf(line_->fault());
    return why;
}

bool Radio::mayTransmit() {
    return !released_ || (line_ && isStuck(line_->fault()));
}

std::optional<double> Radio::slowestCommandMs() const {
    if (!line_) return std::nullopt;
    return secondsFromSamples(line_->slowestCommand()) * 1000.0;
}

}  // namespace ultra::app
