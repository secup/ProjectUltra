# Scratch-only receive timers for ofdm_fer (never committed): the primary front end, the first
# read (estimate + soft cells + decode) and the re-read (extrinsic symbols + second estimate + soft
# cells + decode). Run with --jobs 1. Usage: python3 patch.py TREE
import sys

root = sys.argv[1]

p = root + '/tools/ofdm_fer/decode.cpp'
s = open(p).read()
if 'ScratchTimers' in s:
    print('already patched')
    sys.exit(0)
s = s.replace('#include "ofdm_fer/genie.hpp"',
              '#include "ofdm_fer/genie.hpp"\n#include <chrono>\n#include <cstdio>\n#include <cstdlib>', 1)
s = s.replace('namespace ultra::ofdmfer {\n', '''namespace ultra::ofdmfer {
struct ScratchTimers {
    double front = 0, first = 0, reread = 0, front_max = 0, first_max = 0, reread_max = 0;
    long frames = 0, rereads = 0;
};
ScratchTimers g_timers;
static double nowS() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
double scratchNow() { return nowS(); }
static void scratchReport() {
    const ScratchTimers& t = g_timers;
    std::fprintf(stderr,
                 "TIMING frames %ld rereads %ld | front mean %.2f ms max %.2f | first mean %.2f ms "
                 "max %.2f | reread mean %.2f ms max %.2f\\n",
                 t.frames, t.rereads, t.frames ? 1e3 * t.front / static_cast<double>(t.frames) : 0.0, 1e3 * t.front_max,
                 t.frames ? 1e3 * t.first / static_cast<double>(t.frames) : 0.0, 1e3 * t.first_max,
                 t.rereads ? 1e3 * t.reread / static_cast<double>(t.rereads) : 0.0, 1e3 * t.reread_max);
}
static const int g_registered = (std::atexit(scratchReport), 0);
''', 1)
a = '''    const auto first = readOnce(tables, codec, heard, heard.data, sent, read);'''
b = '''    const double t0 = nowS();
    const auto first = readOnce(tables, codec, heard, heard.data, sent, read);
    {
        const double d = nowS() - t0;
        g_timers.first += d;
        g_timers.first_max = std::max(g_timers.first_max, d);
        ++g_timers.frames;
    }'''
assert s.count(a) == 1
s = s.replace(a, b)
a = '''    const std::vector<phy::DataSymbol> guessed ='''
b = '''    const double t1 = nowS();
    const std::vector<phy::DataSymbol> guessed ='''
assert s.count(a) == 1
s = s.replace(a, b)
a = '''    const auto second = readOnce(tables, codec, heard, guessed, sent, read);
    if (!second) return;'''
b = '''    const auto second = readOnce(tables, codec, heard, guessed, sent, read);
    {
        const double d = nowS() - t1;
        g_timers.reread += d;
        g_timers.reread_max = std::max(g_timers.reread_max, d);
        ++g_timers.rereads;
    }
    if (!second) return;'''
assert s.count(a) == 1
s = s.replace(a, b)
open(p, 'w').write(s)

p = root + '/tools/ofdm_fer/frame.cpp'
s = open(p).read()
s = s.replace('namespace ultra::ofdmfer {\n', '''namespace ultra::ofdmfer {
struct ScratchTimers {
    double front = 0, first = 0, reread = 0, front_max = 0, first_max = 0, reread_max = 0;
    long frames = 0, rereads = 0;
};
extern ScratchTimers g_timers;
double scratchNow();
''', 1)
a = '''    phy::OfdmCells cells;
    state_->front_end.read(grid, received.analytic,'''
b = '''    phy::OfdmCells cells;
    const double tf = scratchNow();
    state_->front_end.read(grid, received.analytic,'''
assert s.count(a) == 1
s = s.replace(a, b)
a = '''    const Redecode redecode = setup_.estimate == EstimateSource::Redecode ? Redecode::Hard'''
b = '''    {
        const double d = scratchNow() - tf;
        g_timers.front += d;
        g_timers.front_max = std::max(g_timers.front_max, d);
    }
    const Redecode redecode = setup_.estimate == EstimateSource::Redecode ? Redecode::Hard'''
assert s.count(a) == 1
s = s.replace(a, b)
if '#include <algorithm>' not in s:
    s = '#include <algorithm>\n' + s
open(p, 'w').write(s)
print('patched')
