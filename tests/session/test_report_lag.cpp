// The short call's report-lag bound (report_lag.hpp).

#include "check.hpp"
#include "session/report_lag.hpp"

namespace ultra::session {

// The fast call, 13 segments of 128 chips: 98,560 samples nominal, 98,510 at -500 ppm, so a
// detector may report at most 100,557 samples after the call's start (the agreed figure).
ULTRA_TEST(theFastCallsReportLagIsItsShortestEndPlusTheAllowance) {
    CHECK(maxReportLag(98'560, 500e-6, 2'048) == 100'557);
    // Without clock slack the bound is the nominal end plus the allowance, less one.
    CHECK(maxReportLag(98'560, 0.0, 2'048) == 98'560 + 2'047);
    // The slope shortens a call by whole samples only: 98,560 x 0.9995 = 98,510.72 floors.
    CHECK(maxReportLag(98'560, 500e-6, 1) == 98'510);
}

}  // namespace ultra::session
