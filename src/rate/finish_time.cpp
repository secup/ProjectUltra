#include "rate/finish_time.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <vector>

namespace ultra::rate {

namespace {

// Whole windows past this many run at the steady rate: the turns are counted for the rest.
constexpr std::size_t kCountedWindows = 2;

// The chance that k frames fail, k = 0..n, after one more with its own chance `fails`.
void addFrame(std::vector<double>& chance, double fails) {
    chance.push_back(0.0);
    for (std::size_t k = chance.size(); k-- > 0;)
        chance[k] = chance[k] * (1.0 - fails) + (k > 0 ? chance[k - 1] * fails : 0.0);
}

// left[f][h]: the expected seconds from f fresh and h held frames.
using Left = std::vector<std::vector<double>>;

// The same from one state whose next burst has `slots` members.
double afterBurst(const RungBursts& rung, const FrameSends& sends, const Left& left,
                  FramesOwed owed, std::size_t slots) {
    const std::size_t again = std::min(owed.held, rung.window());
    const std::size_t first = std::min(owed.fresh, rung.window() - again);
    const std::size_t frames = again + first;
    const std::size_t cycle = std::min(frames + owed.unreported, rung.window());
    std::vector<double> chance;
    chance.reserve(frames + 2);
    chance.push_back(1.0);
    for (std::size_t i = 0; i < frames; ++i) {
        const std::size_t copies = slots / cycle + (i < slots % cycle ? 1 : 0);
        double fails = i < again ? sends.another_fails : sends.first_fails;
        for (std::size_t copy = 1; copy < copies; ++copy)
            fails *= sends.another_fails;
        addFrame(chance, fails);
    }
    double seconds = rung.overhead_s + static_cast<double>(slots) * rung.member_s;
    // Without a fresh frame sent, all of them failing is this state again.
    const bool same = first == 0 && owed.unreported == 0;
    const std::size_t outcomes = same ? again : chance.size();
    for (std::size_t failed = 0; failed < outcomes; ++failed)
        seconds += chance[failed] * left[owed.fresh - first][owed.held - again + failed];
    return same ? seconds / (1.0 - chance[again]) : seconds;
}

double leastAfterBurst(const RungBursts& rung, const FrameSends& sends, const Left& left,
                       FramesOwed owed) {
    const std::size_t due = owed.fresh + owed.held + owed.unreported;
    const std::size_t window = rung.window();
    if (due > window) return afterBurst(rung, sends, left, owed, window);
    double least = std::numeric_limits<double>::infinity();
    for (std::size_t slots = std::max(due, rung.fewest[due - 1]); slots <= window; ++slots)
        least = std::min(least, afterBurst(rung, sends, left, owed, slots));
    return least;
}

}  // namespace

double finishSeconds(const RungBursts& rung, const FrameSends& sends, FramesOwed owed) {
    if (owed.fresh + owed.held == 0) return 0.0;
    const bool needs_another = owed.held > 0 || sends.first_fails > 0.0;
    if (rung.fewest.empty() || (needs_another && sends.another_fails >= 1.0))
        return std::numeric_limits<double>::infinity();

    const std::size_t window = rung.window();
    assert(owed.held <= window);
    double steady = 0.0;
    const std::size_t counted = kCountedWindows * window;
    if (owed.fresh + owed.held > counted) {
        const std::size_t windows = (owed.fresh + owed.held - counted) / window;
        const double turn = static_cast<double>(window) * rung.member_s + rung.overhead_s;
        steady = static_cast<double>(windows) * turn * sends.mean;
        owed.fresh -= windows * window;
    }

    // A turn never adds frames, so each state rests on ones already priced.
    const std::size_t total = owed.fresh + owed.held;
    Left left(owed.fresh + 1, std::vector<double>(total + 1, 0.0));
    for (std::size_t f = 0; f <= owed.fresh; ++f)
        for (std::size_t h = f == 0 ? 1 : 0; h + f <= total; ++h)
            left[f][h] = leastAfterBurst(rung, sends, left, {.fresh = f, .held = h});
    return steady + (owed.unreported == 0 ? left[owed.fresh][owed.held]
                                          : leastAfterBurst(rung, sends, left, owed));
}

}  // namespace ultra::rate
