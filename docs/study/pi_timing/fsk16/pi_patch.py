# Scratch variants of robust_decode.cpp for the Pi timing run (never committed).
import os
home = os.path.expanduser('~/v2-timing-240/variants')
one = os.path.join(home, 'onepass/src/rx/robust_decode.cpp')
s = open(one).read()
assert s.count('constexpr int kDemapPasses = 8;') == 1
open(one, 'w').write(s.replace('constexpr int kDemapPasses = 8;', 'constexpr int kDemapPasses = 1;'))
tim = os.path.join(home, 'timers/src/rx/robust_decode.cpp')
s = open(tim).read()
inc = '#include <cassert>\n'
assert s.count(inc) == 1
s = s.replace(inc, '#include <cassert>\n#include <chrono>\n#include <cstdio>\n')
anchor = 'bool accepted(const fec::DecodeOutcome& outcome) {'
assert s.count(anchor) == 1
timer = ('// SCRATCH (Pi timing, never committed): one line per extra pass, its wall time in ms.\n'
         'struct ScratchPassTimer {\n'
         '    std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();\n'
         '    ScratchPassTimer() = default;\n'
         '    ScratchPassTimer(const ScratchPassTimer&) = delete;\n'
         '    ScratchPassTimer& operator=(const ScratchPassTimer&) = delete;\n'
         '    ~ScratchPassTimer() {\n'
         '        const std::chrono::duration<double, std::milli> took =\n'
         '            std::chrono::steady_clock::now() - begin;\n'
         '        std::fprintf(stderr, "PASS %.4f\\n", took.count());\n'
         '    }\n'
         '};\n\n')
s = s.replace(anchor, timer + anchor)
loop = 'for (int pass = 1; pass < kDemapPasses && outcome.stop != fec::DecodeStop::NoEnergy; ++pass) {\n'
assert s.count(loop) == 1
s = s.replace(loop, loop + '        const ScratchPassTimer scratch_timer;\n')
open(tim, 'w').write(s)
print('patched')
