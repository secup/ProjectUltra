#include "app/tnc/stop_signals.hpp"

#include <algorithm>
#include <atomic>
#include <csignal>

#if defined(_WIN32)
#include <windows.h>
#endif

namespace ultra::app::tnc {

namespace {

std::atomic<int> g_asked{0};  // Stop's values: 2 and more is at once
static_assert(std::atomic<int>::is_always_lock_free);

#if defined(_WIN32)
std::atomic<bool> g_done{false};

// On a thread of the system's own.
BOOL WINAPI consoleAsks(DWORD event) {
    g_asked += event == CTRL_C_EVENT || event == CTRL_BREAK_EVENT ? 1 : 2;
    // Windows ends the program when this returns from a closed console, and after some seconds
    // whatever it does.
    while (event != CTRL_C_EVENT && event != CTRL_BREAK_EVENT && !g_done)
        Sleep(10);
    return TRUE;
}
#else
void asks(int signal) {
    g_asked += signal == SIGINT ? 1 : 2;
}
#endif

}  // namespace

void watchStopSignals() {
#if defined(_WIN32)
    SetConsoleCtrlHandler(consoleAsks, TRUE);
#else
    for (const int signal : {SIGINT, SIGTERM, SIGHUP})
        static_cast<void>(std::signal(signal, asks));
#endif
}

Stop stopAsked() {
    return static_cast<Stop>(std::min(g_asked.load(), 2));
}

void stopDone() {
#if defined(_WIN32)
    g_done = true;
#endif
}

}  // namespace ultra::app::tnc
