#include "sync_cost/cpu.hpp"

#include <ctime>
#include <stdexcept>

#if defined(_WIN32)
#include <windows.h>
#endif

namespace ultra::synccost {

double cpuSeconds() {
#if defined(_WIN32)
    // MSVC clock() measures elapsed time. Process times count kernel and user work in 100 ns.
    FILETIME created{}, exit_time{}, kernel{}, user{};
    if (!GetProcessTimes(GetCurrentProcess(), &created, &exit_time, &kernel, &user))
        throw std::runtime_error("process CPU time unavailable");
    const auto seconds = [](FILETIME time) {
        return (static_cast<double>(time.dwHighDateTime) * 0x1p32 + time.dwLowDateTime) * 1e-7;
    };
    return seconds(kernel) + seconds(user);
#else
    const auto now = std::clock();
    if (now == static_cast<std::clock_t>(-1))
        throw std::runtime_error("process CPU time unavailable");
    return static_cast<double>(now) / CLOCKS_PER_SEC;
#endif
}

}  // namespace ultra::synccost
