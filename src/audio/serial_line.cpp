#include "audio/serial_line.hpp"

#include <algorithm>
#include <string_view>
#include <utility>
#include <vector>

#include "audio/ptt.hpp"

#if defined(_WIN32)
#include <windows.h>
#else
#include <cerrno>
#include <fcntl.h>
#include <filesystem>
#include <sys/ioctl.h>
#include <system_error>
#include <termios.h>
#include <unistd.h>
#endif

namespace ultra::audio {

#if defined(_WIN32)

struct SerialLine::Port {
    HANDLE handle;
};

std::unique_ptr<SerialLine> SerialLine::open(const std::string& port, std::string& error) {
    // The prefix is what names a port past COM9.
    const std::string path = R"(\\.\)" + port;
    const HANDLE handle = CreateFileA(path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr,
                                      OPEN_EXISTING, 0, nullptr);
    if (handle == INVALID_HANDLE_VALUE) {
        error = "cannot open " + port + " (Windows error " + std::to_string(GetLastError()) + ")";
        return nullptr;
    }
    std::unique_ptr<SerialLine> line(new SerialLine(std::make_unique<Port>(Port{handle})));
    // The port's stored state may raise either line: this one lowers both, and leaves them to us.
    DCB state{};
    state.DCBlength = sizeof(state);
    const bool lowered = GetCommState(handle, &state) != 0 && [&] {
        state.fRtsControl = RTS_CONTROL_DISABLE;
        state.fDtrControl = DTR_CONTROL_DISABLE;
        state.fOutxCtsFlow = FALSE;
        state.fOutxDsrFlow = FALSE;
        return SetCommState(handle, &state) != 0;
    }();
    if (!lowered || !line->set(Line::Rts, false) || !line->set(Line::Dtr, false)) {
        error = port + " has no RTS and DTR lines to set";
        return nullptr;
    }
    return line;
}

SerialLine::~SerialLine() {
    (void)set(Line::Rts, false);
    (void)set(Line::Dtr, false);
    CloseHandle(port_->handle);
}

bool SerialLine::set(Line line, bool high) {
    const DWORD rts = high ? SETRTS : CLRRTS;
    const DWORD dtr = high ? SETDTR : CLRDTR;
    return EscapeCommFunction(port_->handle, line == Line::Rts ? rts : dtr) != 0;
}

std::vector<std::string> listSerialPorts() {
    // Every device name, one after the other, each ended by a zero; the list grows until it fits.
    std::vector<char> names(1U << 16U);
    DWORD used = 0;
    while ((used = QueryDosDeviceA(nullptr, names.data(), static_cast<DWORD>(names.size()))) == 0) {
        if (GetLastError() != ERROR_INSUFFICIENT_BUFFER || names.size() > (1U << 24U)) return {};
        names.resize(names.size() * 2);
    }
    std::vector<std::string> ports;
    for (std::size_t at = 0; at < used && names[at] != '\0';) {
        const std::string name(&names[at]);
        at += name.size() + 1;
        const std::string_view digits =
            std::string_view(name).substr(std::min<std::size_t>(3, name.size()));
        if (name.starts_with("COM") && !digits.empty() &&
            digits.find_first_not_of("0123456789") == std::string_view::npos)
            ports.push_back(name);
    }
    std::ranges::sort(ports, [](const std::string& a, const std::string& b) {
        return a.size() != b.size() ? a.size() < b.size() : a < b;  // COM9 before COM10
    });
    return ports;
}

#else

struct SerialLine::Port {
    int file;
};

namespace {

bool setLines(int file, int lines, bool high) {
    return ioctl(file, high ? TIOCMBIS : TIOCMBIC, &lines) == 0;
}

}  // namespace

std::unique_ptr<SerialLine> SerialLine::open(const std::string& port, std::string& error) {
    // Without O_NONBLOCK the open waits for a carrier no radio interface raises.
    const int file = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (file < 0) {
        error = "cannot open " + port + ": " + std::generic_category().message(errno);
        return nullptr;
    }
    // The open itself raised both lines: down first, before anything else can fail.
    const bool lowered = setLines(file, TIOCM_RTS | TIOCM_DTR, false);
    std::unique_ptr<SerialLine> line(new SerialLine(std::make_unique<Port>(Port{file})));
    if (!lowered) {
        error = port + " has no RTS and DTR lines to set";
        return nullptr;
    }
    // No other program may open it, and hardware flow control may not move RTS.
    termios state{};
    const bool held = ioctl(file, TIOCEXCL) == 0 && tcgetattr(file, &state) == 0 && [&] {
        state.c_cflag &= ~static_cast<tcflag_t>(CRTSCTS);
        state.c_cflag |= static_cast<tcflag_t>(CLOCAL | HUPCL);
        return tcsetattr(file, TCSANOW, &state) == 0;
    }();
    if (!held || !setLines(file, TIOCM_RTS | TIOCM_DTR, false)) {
        error = port + " cannot be set up: " + std::generic_category().message(errno);
        return nullptr;
    }
    return line;
}

SerialLine::~SerialLine() {
    (void)setLines(port_->file, TIOCM_RTS | TIOCM_DTR, false);
    (void)::close(port_->file);
}

bool SerialLine::set(Line line, bool high) {
    return setLines(port_->file, line == Line::Rts ? TIOCM_RTS : TIOCM_DTR, high);
}

std::vector<std::string> listSerialPorts() {
    // macOS names a port twice; only its cu. name opens without a carrier. Linux: USB adapters,
    // then the board's own ports.
    std::vector<std::string> ports;
    std::error_code failed;
    for (const auto& entry : std::filesystem::directory_iterator("/dev", failed)) {
        const std::string name = entry.path().filename().string();
        for (const std::string_view kind : {"cu.", "ttyUSB", "ttyACM", "ttyAMA", "ttyS"})
            if (name.starts_with(kind)) ports.push_back(entry.path().string());
    }
    std::ranges::sort(ports);
    return ports;
}

#endif

SerialLine::SerialLine(std::unique_ptr<Port> port) : port_(std::move(port)) {}

}  // namespace ultra::audio
