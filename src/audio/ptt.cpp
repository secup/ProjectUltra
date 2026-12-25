#include "audio/ptt.hpp"

#include <chrono>
#include <optional>
#include <utility>

#include "audio/serial_line.hpp"
#include "audio/tcp_client.hpp"

namespace ultra::audio {

namespace {

class SerialSwitch : public PttSwitch {
   public:
    SerialSwitch(std::unique_ptr<SerialLine> port, SerialLine::Line line)
        : port_(std::move(port)), line_(line) {}
    bool set(bool keyed) override { return port_->set(line_, keyed); }

   private:
    std::unique_ptr<SerialLine> port_;
    SerialLine::Line line_;
};

// rigctld's `T 1` and `T 0`, each answered `RPRT 0` once the radio took it. After any failure the
// connection is dropped and the next command makes a new one: a release must get through a
// restarted rigctld too.
class RigctldSwitch : public PttSwitch {
   public:
    explicit RigctldSwitch(std::shared_ptr<const TcpClient::Addresses> at) : at_(std::move(at)) {}

    bool connect(std::string& error) {
        client_ = TcpClient::connect(*at_, kLimit, error);
        return client_ != nullptr;
    }

    bool set(bool keyed) override {
        std::string error;
        if (!client_ && !connect(error)) return false;
        const std::optional<std::string> answer = client_->ask(keyed ? "T 1" : "T 0", kLimit);
        if (answer == "RPRT 0") return true;
        client_.reset();
        return false;
    }

   private:
    static constexpr std::chrono::milliseconds kLimit{500};  // each, connecting and asking
    std::shared_ptr<const TcpClient::Addresses> at_;
    std::unique_ptr<TcpClient> client_;
};

std::unique_ptr<PttSwitch> openRigctld(const PttConfig& config, std::string& error) {
    // The host is looked up here only: a release must never wait for the system to find it.
    std::shared_ptr<const TcpClient::Addresses> at =
        TcpClient::find(config.host, config.tcp_port, error);
    if (!at) return nullptr;
    auto radio = std::make_unique<RigctldSwitch>(std::move(at));
    if (!radio->connect(error)) return nullptr;
    if (!radio->set(false)) {
        error = "rigctld refused to release the radio: does its rig support PTT by CAT?";
        return nullptr;
    }
    return radio;
}

}  // namespace

std::unique_ptr<PttSwitch> openPtt(const PttConfig& config, std::string& error) {
    if (config.kind == PttKind::Vox) {
        error = "a VOX radio has no PTT to open";
        return nullptr;
    }
    if (config.kind == PttKind::Cat) {
        error = "CAT needs the radio's model: it is opened with the radio";
        return nullptr;
    }
    if (config.kind == PttKind::Rigctld) return openRigctld(config, error);
    std::unique_ptr<SerialLine> port = SerialLine::open(config.port, error);
    if (!port) return nullptr;
    return std::make_unique<SerialSwitch>(std::move(port), config.kind == PttKind::SerialRts
                                                               ? SerialLine::Line::Rts
                                                               : SerialLine::Line::Dtr);
}

}  // namespace ultra::audio
