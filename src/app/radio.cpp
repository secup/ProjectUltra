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

// The line's hold on a switch that outlives it.
class KeptSwitch final : public audio::PttSwitch {
   public:
    explicit KeptSwitch(std::shared_ptr<audio::PttSwitch> radio) : radio_(std::move(radio)) {}
    bool set(bool keyed) override { return radio_->set(keyed); }
    void rest() override { radio_->rest(); }

   private:
    std::shared_ptr<audio::PttSwitch> radio_;
};

}  // namespace

std::unique_ptr<Radio> Radio::open(const Machine& machine, const audio::SoundCardConfig& config,
                                   audio::CardCallback& station, std::string& error) {
    std::unique_ptr<Card> card = machine.open(config, station, error);
    if (!card) return nullptr;
    return std::unique_ptr<Radio>(new Radio(std::move(card)));
}

bool RadioConnection::serves(const RadioPlan& plan) const {
    return keying && ptt.kind == plan.ptt.kind && ptt.port == plan.ptt.port && radio == plan.radio;
}

bool Radio::connect(const Machine& machine, const RadioPlan& plan,
                    std::function<rig::RadioUse()> use, RadioConnection kept, std::string& error) {
    keys_ = plan.ptt.kind != audio::PttKind::Vox;
    if (kept.serves(plan)) {
        connection_ = std::move(kept);
    } else {
        kept = {};
        connection_ = {.ptt = plan.ptt, .radio = plan.radio, .keying = {}, .cat = {}};
        if (!openConnection(machine, plan, std::move(use), error)) return false;
    }
    if (!connection_.keying) return true;
    Card& followed = *card_;
    line_ = std::make_unique<audio::PttLine>(
        std::make_unique<KeptSwitch>(connection_.keying),
        audio::PttLine::Source{.edges = [&followed] { return followed.pttEdges(); },
                               .periods = [&followed] { return followed.periods(); }},
        audio::PttLimits{.longest = plan.longest_key_down, .stall = followed.stallBound()});
    return true;
}

bool Radio::openConnection(const Machine& machine, const RadioPlan& plan,
                           std::function<rig::RadioUse()> use, std::string& error) {
    std::unique_ptr<audio::PttSwitch> keying;
    if (keys_ && (!plan.radio || plan.radio->keying == rig::RadioKeying::Elsewhere)) {
        keying = machine.open_ptt(plan.ptt, error);
        if (!keying) return false;
    }
    if (plan.radio) {
        std::optional<rig::OpenedRadio> opened =
            rig::Radio::open(*plan.radio, std::move(use), std::move(keying), error);
        if (!opened) return false;
        connection_.cat = std::move(opened->radio);
        keying = std::move(opened->keying);
    }
    connection_.keying = std::move(keying);
    return true;
}

bool Radio::followDial(engine::StationCore& station) {
    if (!connection_.cat) return true;
    const rig::RadioState now = connection_.cat->state();
    // What it had not told before is no change.
    retuned_ = retuned_ || (dial_hz_ && now.frequency_hz && *dial_hz_ != *now.frequency_hz) ||
               (!dial_mode_.empty() && !now.mode.empty() && dial_mode_ != now.mode);
    if (now.frequency_hz) dial_hz_ = now.frequency_hz;
    if (!now.mode.empty()) dial_mode_ = now.mode;
    // The word keeps the station busy for a moment, which would end a tune still under way.
    if (retuned_ && !now.busy && station.frequencyChanged()) retuned_ = false;
    return !retuned_;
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
    if (!line_ || !keys_) return std::nullopt;
    return secondsFromSamples(line_->slowestCommand()) * 1000.0;
}

}  // namespace ultra::app
