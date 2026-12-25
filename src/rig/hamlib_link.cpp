#include "rig/hamlib_link.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <hamlib/rig.h>
#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace ultra::rig {

namespace {

bool confSet(RIG* rig, const char* name, const std::string& value) {
    const auto token = rig_token_lookup(rig, name);
    return token != RIG_CONF_END && rig_set_conf(rig, token, value.c_str()) == RIG_OK;
}

bool setTimeout(RIG* rig, std::chrono::milliseconds answer) {
    return confSet(rig, "timeout", std::to_string(answer.count()));
}

// The radio or Hamlib said no; every other failure is the connection's.
bool isRefusal(int code) {
    switch (-code) {
        case RIG_EINVAL:
        case RIG_ENIMPL:
        case RIG_ERJCTED:
        case RIG_ETRUNC:
        case RIG_ENAVAIL:
        case RIG_ENTARGET:
        case RIG_EVFO:
        case RIG_EDOM:
        case RIG_EPOWER:
            return true;
        default:
            return false;
    }
}

const char* pttTypeOf(RadioKeying keying) {
    switch (keying) {
        case RadioKeying::Cat:
            return nullptr;  // the model's own
        case RadioKeying::Rts:
            return "RTS";
        case RadioKeying::Dtr:
            return "DTR";
        case RadioKeying::Elsewhere:
            return "None";
    }
    return nullptr;
}

bool ownsALine(RadioKeying keying) {
    return keying == RadioKeying::Rts || keying == RadioKeying::Dtr;
}

// Why `config` cannot work, empty when it can.
std::string faultOf(const RadioConfig& config, const RadioModel* model) {
    if (model == nullptr) return "this version of Hamlib does not know the chosen radio";
    const std::string name = model->maker + " " + model->name;
    if (config.keying == RadioKeying::Cat && !model->keys_by_cat)
        return "Hamlib cannot key the " + name + " by CAT: choose RTS, DTR or VOX";
    if (ownsALine(config.keying) && model->port != RadioPort::Serial)
        return "the " + name + " has no serial port to key by";
    if (model->port == RadioPort::Serial && config.port.empty())
        return "no serial port is chosen for the " + name;
    return {};
}

}  // namespace

struct HamlibLink::Handle {
    explicit Handle(RIG* opened) : rig(opened) {}
    ~Handle() {
        // Closing asks a network radio to say goodbye: one that is gone is not waited for.
        (void)setTimeout(rig, std::chrono::milliseconds(1));
        (void)rig_close(rig);
        (void)rig_cleanup(rig);
    }
    Handle(const Handle&) = delete;
    Handle& operator=(const Handle&) = delete;
    RIG* rig;
};

HamlibLink::HamlibLink(RadioConfig config, RadioPort port)
    : config_(std::move(config)), port_(port), path_(config_.port) {}

HamlibLink::~HamlibLink() = default;

std::unique_ptr<HamlibLink> HamlibLink::make(const RadioConfig& config, std::string& error) {
    const RadioModel* model = findRadioModel(config.model);
    error = faultOf(config, model);
    if (!error.empty()) return nullptr;
    std::unique_ptr<HamlibLink> link(new HamlibLink(config, model->port));
    if (model->port == RadioPort::Network) {
        link->at_ = audio::TcpClient::find(config.host, config.tcp_port, error);
        if (!link->at_) return nullptr;
    }
    return link;
}

// Hamlib's own connect waits as long as the system does, a minute or more for a host that is off:
// it is only sent where a connection was just accepted.
bool HamlibLink::reach() {
    if (port_ != RadioPort::Network) return true;
    const auto peer = audio::TcpClient::connect(*at_, kReach, error_);
    if (!peer) return false;
    const std::string host = peer->address();
    const bool v6 = host.find(':') != std::string::npos;
    path_ = (v6 ? "[" + host + "]" : host) + ":" + std::to_string(config_.tcp_port);
    return true;
}

bool HamlibLink::configure(std::chrono::milliseconds answer) {
    RIG* rig = rig_->rig;
    if (!path_.empty() && !confSet(rig, "rig_pathname", path_)) return false;
    if (port_ == RadioPort::Serial && config_.baud > 0 &&
        !confSet(rig, "serial_speed", std::to_string(config_.baud)))
        return false;
    const char* ptt = pttTypeOf(config_.keying);
    if (ptt != nullptr && !confSet(rig, "ptt_type", ptt)) return false;
    // A read that timed out is not repeated: earlier Hamlibs, without the setting, never did.
    (void)confSet(rig, "timeout_retry", "0");
    // No thread of Hamlib's own asks the radio anything, and no answer is an old one. In this
    // order: the poll interval sets the cache's time too.
    return setTimeout(rig, answer) && confSet(rig, "retry", "0") &&
           confSet(rig, "poll_interval", "0") && confSet(rig, "cache_timeout", "0");
}

bool HamlibLink::open(std::chrono::milliseconds answer) {
    close();
    answered_ = false;
    if (!reach()) return false;
    RIG* rig = rig_init(static_cast<rig_model_t>(config_.model));
    if (rig == nullptr) {
        error_ = "Hamlib cannot set the radio up";
        return false;
    }
    rig_ = std::make_unique<Handle>(rig);
    if (!configure(answer)) {
        close();
        error_ = "Hamlib refuses the radio's settings";
        return false;
    }
    const int code = rig_open(rig);
    if (code == RIG_OK && setTimeout(rig, kAnswer)) {
        error_.clear();
        answered_ = true;
        return true;
    }
    close();
    error_ = saidOf(code);
    return false;
}

void HamlibLink::close() {
    rig_.reset();
}

std::string HamlibLink::saidOf(int code) const {
    const std::string where = path_.empty() ? "the radio" : "the radio at " + path_;
    switch (-code) {
        case RIG_ETIMEOUT:
            return where + " does not answer";
        case RIG_EIO:
            return "no connection to " + where;
        case RIG_EACCESS:
            return path_ + " is in use by another program";
        case RIG_ERJCTED:
            return "the radio refused the command";
        case RIG_ENAVAIL:
        case RIG_ENIMPL:
            return "Hamlib cannot do this on this radio";
        case RIG_EPOWER:
            return "the radio is switched off";
        default:
            return "Hamlib error " + std::to_string(-code) + " from " + where;
    }
}

// A refusal leaves the connection good, and so does a serial radio's silence: Hamlib empties the
// port before each command. On a network connection an answer still on its way would be taken for
// the next command's, and a release believed that never happened, so any other failure drops it.
bool HamlibLink::settle(int code) {
    answered_ = code == RIG_OK || isRefusal(code);
    error_ = code == RIG_OK ? std::string() : saidOf(code);
    if (!answered_ && !(port_ == RadioPort::Serial && code == -RIG_ETIMEOUT)) close();
    return code == RIG_OK;
}

bool HamlibLink::key(bool keyed) {
    return isOpen() &&
           settle(rig_set_ptt(rig_->rig, RIG_VFO_CURR, keyed ? RIG_PTT_ON : RIG_PTT_OFF));
}

std::optional<std::int64_t> HamlibLink::frequencyHz() {
    freq_t hz = 0.0;
    if (!isOpen() || !settle(rig_get_freq(rig_->rig, RIG_VFO_CURR, &hz)) || !(hz > 0.0))
        return std::nullopt;
    return std::llround(hz);
}

std::optional<std::string> HamlibLink::mode() {
    rmode_t mode = RIG_MODE_NONE;
    pbwidth_t width = 0;
    if (!isOpen() || !settle(rig_get_mode(rig_->rig, RIG_VFO_CURR, &mode, &width)) ||
        mode == RIG_MODE_NONE)
        return std::nullopt;
    return std::string(rig_strrmode(mode));
}

bool HamlibLink::setFrequency(std::int64_t hz) {
    return isOpen() && settle(rig_set_freq(rig_->rig, RIG_VFO_CURR, static_cast<freq_t>(hz)));
}

bool HamlibLink::setMode(const std::string& name) {
    if (!isOpen()) return false;
    const rmode_t mode = rig_parse_mode(name.c_str());
    if (mode == RIG_MODE_NONE) {
        answered_ = true;
        error_ = "Hamlib knows no mode " + name;
        return false;
    }
    // Hamlib reports a mode as set when a rigctld's mode lock kept it from being sent, and when the
    // rigctld does not know the lock it may take it for locked: only a reading tells. The reading
    // before it lets a silent radio cost one answer's wait and not one for each question.
    if (!this->mode() && !answered_) return false;
    if (!settle(rig_set_mode(rig_->rig, RIG_VFO_CURR, mode, RIG_PASSBAND_NOCHANGE))) return false;
    const std::optional<std::string> now = this->mode();
    if (!now) return answered_;  // a radio that tells no mode
    if (rig_parse_mode(now->c_str()) == mode) return true;
    error_ = "the radio stays in " + *now + " and does not take " + name;
    return false;
}

}  // namespace ultra::rig
