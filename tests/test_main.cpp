#include "check.hpp"

#if defined(_MSC_VER)
#include <crtdbg.h>
#include <stdlib.h>
#endif

namespace {

// MSVC's debug runtime reports a failed assert(), a CRT check or abort() in a modal dialog that
// waits for someone at the screen: an unattended run hangs until its timeout. Every test binary
// writes them to stderr instead, and exits failing.
void reportFailuresToStderr() {
#if defined(_MSC_VER)
    _set_error_mode(_OUT_TO_STDERR);
#if defined(_DEBUG)  // the _Crt* reports exist in the debug runtime only
    for (const int type : {_CRT_WARN, _CRT_ERROR, _CRT_ASSERT}) {
        _CrtSetReportMode(type, _CRTDBG_MODE_FILE);
        _CrtSetReportFile(type, _CRTDBG_FILE_STDERR);
    }
#endif
    _set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
#endif
}

}  // namespace

int main() {
    reportFailuresToStderr();
    return ultra::test::runAll();
}
