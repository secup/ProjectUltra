#include <algorithm>
#include <cmath>
#include <cstddef>
#include <sstream>
#include <string>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "phy/information_curve.hpp"
#include "transfer_sweep/write_readings.hpp"

namespace ultra::sweep {

namespace {

using engine::CallTrace;
using engine::TraceKind;

// A member on a flat channel at 6 dB, the same at every rung.
CallTrace member(std::uint32_t burst, std::uint16_t slot, bool alone) {
    CallTrace row{};
    row.kind = TraceKind::MemberRead;
    row.rx_burst = burst;
    row.slot = slot;
    row.alone = alone;
    for (std::size_t i = 0; i < kOfdmRungCodes.size(); ++i)
        if (const Rung* rung = rungOfCode(kOfdmRungCodes[i]))
            row.information.per_bit[i] =
                phy::InformationCurve(rung->modulation).at(std::pow(10.0, 0.6));
    return row;
}

CallTrace settled(std::uint32_t burst, RungCode announced, RungCode read, std::uint16_t decoded,
                  std::uint16_t failed) {
    CallTrace row{};
    row.kind = TraceKind::Settled;
    row.rx_burst = burst;
    row.rung = announced;
    row.read_rung = read;
    row.count = decoded;
    row.failed = failed;
    return row;
}

}  // namespace

// A row a member that left a reading, at its burst's rung. A burst without its descriptor may have
// been read in the wrong shape: none of its members.
ULTRA_TEST(readingsAreTheMembersOfBurstsWithADescriptor) {
    std::vector<CallTrace> trace{member(1, 0, true), member(1, 1, false),
                                 settled(1, RungCode{6}, RungCode{6}, 1, 1), member(2, 0, true),
                                 settled(2, kNoRung, RungCode{6}, 1, 0)};
    trace[1].information = {};  // no reading
    std::ostringstream out;
    writeReadingColumns(out);
    CHECK(writeReadings(out, "3,17,", trace));
    const std::string text = out.str();
    CHECK(std::ranges::count(text, '\n') == 2);
    CHECK(text.starts_with("cell,seed,rx_burst,rung,slot,last,alone,x_db_r4,"));
    CHECK(text.find("\n3,17,1,6,0,0,1,") != std::string::npos);
}

// Two members of an abandoned burst, then one of the burst that took its number.
ULTRA_TEST(anAbandonedBurstsMembersAreNotTheNextOnes) {
    const std::vector<CallTrace> trace{member(1, 0, true), member(1, 1, true), member(1, 0, true),
                                       settled(1, RungCode{8}, RungCode{8}, 1, 0)};
    std::ostringstream out;
    CHECK(writeReadings(out, "0,1,", trace));
    CHECK(std::ranges::count(out.str(), '\n') == 1);
    CHECK(out.str().starts_with("0,1,1,8,0,1,1,"));
}

}  // namespace ultra::sweep
