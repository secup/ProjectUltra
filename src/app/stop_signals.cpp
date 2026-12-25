#include "app/stop_signals.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <limits>

#if defined(_WIN32)
#include <windows.h>
#endif

namespace ultra::app {

namespace {

constexpr std::int64_t kNever = std::numeric_limits<std::int64_t>::max();

std::atomic<int> g_asked{0};
std::atomic<std::int64_t> g_patience_ends{kNever};  // on now()'s clock
static_assert(std::atomic<int>::is_always_lock_free &&
              std::atomic<std::int64_t>::is_always_lock_free);

std::int64_t now() {
    using namespace std::chrono;
    return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

#if defined(_WIN32)
std::atomic<bool> g_done{false};

// On a thread of the system's own.
BOOL WINAPI consoleAsks(DWORD event) {
    if (event == CTRL_C_EVENT || event == CTRL_BREAK_EVENT) {
        askToStop();
        return TRUE;
    }
    askToStop(kConsoleWaits);
    // Windows ends the program when this returns, and after some seconds whatever it does.
    while (!g_done)
        Sleep(10);
    return TRUE;
}
#else
void asks(int signal) {
    if (signal == SIGINT)
        askToStop();
    else
        askToStop(kSystemWaits);
}
#endif

}  // namespace

void watchStopSignals() {
    g_asked = 0;
    g_patience_ends = kNever;
#if defined(_WIN32)
    g_done = false;
    SetConsoleCtrlHandler(consoleAsks, TRUE);
#else
    for (const int signal : {SIGINT, SIGTERM, SIGHUP})
        static_cast<void>(std::signal(signal, asks));
#endif
}

Stop stopAsked() {
    const int asked = g_asked;
    if (asked == 0) return Stop::No;
    return asked > 1 || now() >= g_patience_ends ? Stop::AtOnce : Stop::Orderly;
}

void askToStop() {
    ++g_asked;
}

void askToStop(std::chrono::milliseconds patience) {
    g_patience_ends = now() + patience.count();
    ++g_asked;
}

void stopDone() {
#if defined(_WIN32)
    g_done = true;
#endif
}

}  // namespace ultra::app
