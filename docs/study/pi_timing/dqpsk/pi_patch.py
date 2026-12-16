# Scratch variants for the Pi DPSK timing run (never committed): onepass (DPSK without rereads)
# and timers (rx's pass loop printing each extra pass's wall time).
import os
home = os.path.expanduser('~/v2-timing-spread/dpsk/variants')
one = os.path.join(home, 'onepass/src/phy/dpsk_modem.cpp')
s = open(one).read()
old = '.decode = {.rereads = bitsPerSymbol(M) > 1, .residual_rule = true}'
assert s.count(old) == 1
open(one, 'w').write(s.replace(old, '.decode = {.rereads = false, .residual_rule = true}'))
tim = os.path.join(home, 'timers/src/rx/robust_decode.cpp')
s = open(tim).read()
inc = '#include <cassert>\n'
assert s.count(inc) == 1
s = s.replace(inc, '#include <cassert>\n#include <chrono>\n#include <cstdio>\n')
anchor = 'bool accepted(const fec::DecodeOutcome& outcome) {'
assert s.count(anchor) == 1
timer = ('struct ScratchPassTimer {\n'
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
loop = 'for (std::size_t pass = 1; pass < passes && outcome.stop != fec::DecodeStop::NoEnergy; ++pass) {\n'
assert s.count(loop) == 1
s = s.replace(loop, loop + '        const ScratchPassTimer scratch_timer;\n')
open(tim, 'w').write(s)
print('patched')
