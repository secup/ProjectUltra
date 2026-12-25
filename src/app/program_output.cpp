#include "app/program_output.hpp"

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <iostream>
#include <mutex>
#include <thread>
#include <utility>

#if defined(_WIN32)
#include <windows.h>
#else
#include <cerrno>
#include <csignal>
#include <poll.h>
#include <unistd.h>
#endif

namespace ultra::app {

namespace {

constexpr auto kLastWait = std::chrono::seconds(1);

enum class Stream : std::uint8_t { Out, Err };

// Past the C and C++ libraries: the program's end would wait for their locks, which a write that
// is stuck holds.
#if defined(_WIN32)
bool writeAll(Stream stream, std::string_view text) {
    const HANDLE to = GetStdHandle(stream == Stream::Out ? STD_OUTPUT_HANDLE : STD_ERROR_HANDLE);
    while (!text.empty()) {
        DWORD count = 0;
        if (WriteFile(to, text.data(), static_cast<DWORD>(text.size()), &count, nullptr) == 0)
            return false;
        text.remove_prefix(count);
    }
    return true;
}
#else
bool writeAll(Stream stream, std::string_view text) {
    const int to = stream == Stream::Out ? STDOUT_FILENO : STDERR_FILENO;
    while (!text.empty()) {
        const ssize_t count = ::write(to, text.data(), text.size());
        if (count >= 0) {
            text.remove_prefix(static_cast<std::size_t>(count));
        } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
            pollfd on{.fd = to, .events = POLLOUT, .revents = 0};
            static_cast<void>(::poll(&on, 1, -1));
        } else if (errno != EINTR) {
            return false;
        }
    }
    return true;
}
#endif

}  // namespace

struct LineWriter::Shared {
    std::mutex mutex;
    std::condition_variable changed;
    std::deque<std::string> lines;
    std::uint64_t lost = 0;
    bool ending = false;
    bool done = false;  // nothing more is written
    Write write;

    void run() {
        std::unique_lock lock(mutex);
        while (true) {
            changed.wait(lock, [this] { return ending || !lines.empty(); });
            if (lines.empty()) break;
            std::string text = std::move(lines.front());
            lines.pop_front();
            if (const std::uint64_t gone = std::exchange(lost, 0); gone != 0)
                text.insert(0, std::to_string(gone) + " lines lost: output not read\n");
            lock.unlock();
            const bool read = write(text);
            lock.lock();
            if (!read) break;
        }
        done = true;
        lines.clear();
        changed.notify_all();
    }
};

LineWriter::LineWriter(Write write) : shared_(std::make_shared<Shared>()) {
    shared_->write = std::move(write);
    // A write that is stuck ends with the program alone, so nobody waits for the thread.
    std::thread([shared = shared_] { shared->run(); }).detach();
}

LineWriter::~LineWriter() {
    std::unique_lock lock(shared_->mutex);
    shared_->ending = true;
    shared_->changed.notify_all();
    static_cast<void>(shared_->changed.wait_for(lock, kLastWait, [this] { return shared_->done; }));
}

void LineWriter::say(std::string line) {
    const std::scoped_lock lock(shared_->mutex);
    if (shared_->done) return;
    if (shared_->lines.size() == kMostWaiting) {
        shared_->lines.pop_front();
        ++shared_->lost;
    }
    shared_->lines.push_back(std::move(line));
    shared_->changed.notify_all();
}

void ProgramOutput::Lines::take(std::string_view text) {
    while (!text.empty()) {
        const std::size_t end = text.find('\n');
        const std::size_t count = end == std::string_view::npos ? text.size() : end + 1;
        line_.append(text.substr(0, count));
        text.remove_prefix(count);
        if (end != std::string_view::npos) writer_.say(std::exchange(line_, {}));
    }
}

ProgramOutput::Lines::int_type ProgramOutput::Lines::overflow(int_type c) {
    if (traits_type::eq_int_type(c, traits_type::eof())) return traits_type::not_eof(c);
    const char one = traits_type::to_char_type(c);
    take({&one, 1});
    return c;
}

std::streamsize ProgramOutput::Lines::xsputn(const char* text, std::streamsize count) {
    take({text, static_cast<std::size_t>(count)});
    return count;
}

ProgramOutput::ProgramOutput()
    : out_([](std::string_view text) { return writeAll(Stream::Out, text); }),
      err_([](std::string_view text) { return writeAll(Stream::Err, text); }) {
#if !defined(_WIN32)
    static_cast<void>(std::signal(SIGPIPE, SIG_IGN));
#endif
    std::cout.flush();
    former_out_ = std::cout.rdbuf(&out_);
    former_err_ = std::cerr.rdbuf(&err_);
}

ProgramOutput::~ProgramOutput() {
    std::cout.rdbuf(former_out_);
    std::cerr.rdbuf(former_err_);
}

}  // namespace ultra::app
