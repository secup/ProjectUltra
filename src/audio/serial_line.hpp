#pragma once

// A serial port held for its two output lines alone: no byte is sent or read.

#include <cstdint>
#include <memory>
#include <string>

namespace ultra::audio {

class SerialLine {
   public:
    // Opens `port` for this program alone, both lines low; none, and `error`, when it cannot.
    static std::unique_ptr<SerialLine> open(const std::string& port, std::string& error);
    ~SerialLine();  // both lines low, then closed
    SerialLine(const SerialLine&) = delete;
    SerialLine& operator=(const SerialLine&) = delete;

    enum class Line : std::uint8_t { Rts, Dtr };
    // False when the port is gone.
    bool set(Line line, bool high);

    struct Port;

   private:
    explicit SerialLine(std::unique_ptr<Port> port);
    std::unique_ptr<Port> port_;
};

}  // namespace ultra::audio
