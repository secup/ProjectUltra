#include "audio/ptt.hpp"

#include <memory>
#include <string>
#include <utility>

#include "audio/serial_line.hpp"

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
    std::unique_ptr<SerialLine> port = SerialLine::open(config.port, error);
    if (!port) return nullptr;
    return std::make_unique<SerialSwitch>(std::move(port), config.kind == PttKind::SerialRts
                                                               ? SerialLine::Line::Rts
                                                               : SerialLine::Line::Dtr);
}

}  // namespace ultra::audio
