#include "app/stop_signals.hpp"

#include <algorithm>
#include <atomic>
#include <csignal>

#if defined(_WIN32)
#include <windows.h>
#endif

namespace ultra::app {

namespace {

std::atomic<int> g_asked{0};  // Stop's values: 2 and more is at once
static_assert(std::atomic<int>::is_always_lock_free);

#if defined(_WIN32)
std::atomic<bool> g_done{false};

// On a thread of the system's own.
BOOL WINAPI consoleAsks(DWORD event) {
    askToStop();
    if (event == CTRL_C_EVENT || event == CTRL_BREAK_EVENT) return TRUE;
    // Windows ends the program when this returns, and after some seconds whatever it does.
    constexpr int kLooksInOrder = 250;
    for (int look = 0; !g_done; ++look) {
        if (look == kLooksInOrder) askToStop();
        Sleep(10);
    }
    return TRUE;
}
#else
void asks(int /*signal*/) {
    askToStop();
}
#endif

}  // namespace

void watchStopSignals() {
    g_asked = 0;
#if defined(_WIN32)
    g_done = false;
    SetConsoleCtrlHandler(consoleAsks, TRUE);
#else
    for (const int signal : {SIGINT, SIGTERM, SIGHUP})
        static_cast<void>(std::signal(signal, asks));
#endif
}

Stop stopAsked() {
    return static_cast<Stop>(std::min(g_asked.load(), 2));
}

void askToStop() {
    ++g_asked;
}

void stopDone() {
#if defined(_WIN32)
    g_done = true;
#endif
}

}  // namespace ultra::app
