// CTest OffAirSafety (INV-OFFAIR-001, 2026-12-07): what comes off the air - a file's name, its bytes,
// a callsign, a message - is shown and saved safely. Hostile names through the one sanitizer the
// station and the monitor share; the display escapes every log, terminal, TNC line and GUI pane
// uses; the writer (exclusive create, never an overwrite, mode 0644, the platform's quarantine
// mark); the executable-type flag; the auto-save budget; diagnostics' JSON escape.

#include "diagnostics/redaction.hpp"
#include "protocol/off_air_file.hpp"
#include "ultra/display_safe.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <system_error>
#include <vector>

#ifndef _WIN32
#include <sys/stat.h>
#endif

using namespace ultra;
using namespace ultra::protocol;

namespace {

int failures = 0;

// Test output itself goes through the escape: the hostile inputs below must not drive the terminal
// that runs the test.
void check(bool ok, const std::string& what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", displaySafe(what).c_str());
    if (!ok) ++failures;
}

bool safeName(const std::string& n) {
    if (n.empty() || n.size() > kMaxOffAirFileNameBytes || n[0] == '.' || n[0] == '-' || n[0] == ' ' ||
        n.back() == '.' || n.back() == ' ' || n.find("  ") != std::string::npos ||
        n.find("..") != std::string::npos) {
        return false;
    }
    return std::all_of(n.begin(), n.end(), [](char c) {
        const auto u = static_cast<unsigned char>(c);
        return (u >= 'a' && u <= 'z') || (u >= 'A' && u <= 'Z') || (u >= '0' && u <= '9') || c == '.' ||
               c == '-' || c == '_' || c == ' ';
    });
}

void testSanitizer() {
    struct Case {
        std::string raw;
        std::string want;
    };
    const std::vector<Case> cases = {
        {"report.txt", "report.txt"},
        {"../../etc/passwd", "passwd"},
        {"..\\..\\Windows\\win.ini", "win.ini"},
        {"/absolute/path.bin", "path.bin"},
        {"C:evil.txt", "C_evil.txt"},
        {"name:stream.txt", "name_stream.txt"},
        // Bidi: "invoice<RLO>txt.exe" shows as "invoiceexe.txt"; each control one '_'.
        {"invoice\xE2\x80\xAEtxt.exe", "invoice_txt.exe"},
        {"a\xE2\x80\xAA" "b\xE2\x80\xAB" "c\xE2\x80\xAC" "d\xE2\x80\xAD" "e.txt", "a_b_c_d_e.txt"},
        {"x\xE2\x81\xA6y\xE2\x81\xA9z.txt", "x_y_z.txt"},          // isolates U+2066 / U+2069
        {"l\xE2\x80\x8Er\xE2\x80\x8F.txt", "l_r_.txt"},            // LRM / RLM
        {"ar\xD8\x9C.txt", "ar_.txt"},                              // U+061C arabic letter mark
        {"zero\xE2\x80\x8Bwidth.txt", "zero_width.txt"},           // U+200B
        {"bom\xEF\xBB\xBF.txt", "bom_.txt"},                        // U+FEFF
        {"del\x7F.txt", "del_.txt"},
        {"c1\xC2\x85.txt", "c1_.txt"},                              // U+0085 NEL
        {"bad\xFF\xFE.txt", "bad__.txt"},                           // not UTF-8: one '_' a byte
        {"over\xC0\xAF.txt", "over__.txt"},                         // overlong '/': two bytes
        {"sur\xED\xA0\x80.txt", "sur___.txt"},                      // a surrogate: three bytes
        {std::string("nul\0.txt", 8), "nul_.txt"},
        {"new\nline\r.txt", "new_line_.txt"},
        {"esc\x1B[31m.txt", "esc__31m.txt"},
        {"a<b>c\"d|e?f*g.txt", "a_b_c_d_e_f_g.txt"},
        {"CON", "_CON"},
        {"con.txt", "_con.txt"},
        {"Aux.tar.gz", "_Aux.tar.gz"},
        {"nul.", "_nul"},
        {"COM1.log", "_COM1.log"},
        {"lpt9.dat", "_lpt9.dat"},
        {"COM10.txt", "COM10.txt"},
        {"CONSOLE.txt", "CONSOLE.txt"},
        {"trailing. . .", "trailing"},
        {"trailing.", "trailing"},
        {"trailing ", "trailing"},
        {"photo test.bin", "photo test.bin"},                       // the sender's name, its space kept
        {"  lead.txt", "lead.txt"},
        {"tab\there.txt", "tab_here.txt"},
        {"invoice.txt" + std::string(60, ' ') + ".exe", "invoice.txt .exe"},  // padding cannot hide .exe
        {"CON .txt", "_CON .txt"},                                  // Windows opens CON
        {"nul .", "_nul"},
        {"...", "file"},
        {".hidden", "hidden"},
        {"-rf", "rf"},
        {"", "file"},
        {"/", "file"},
        {"caf\xC3\xA9.txt", "caf_.txt"},
        {"\xF0\x9F\x93\x84.pdf", "_.pdf"},
    };
    for (const auto& c : cases) {
        const std::string got = sanitizeOffAirFileName(c.raw);
        check(got == c.want && safeName(got), "sanitize \"" + c.raw + "\" -> \"" + got + "\" (want \"" +
                                                  c.want + "\")");
    }
    // A byte-length cap, the extension kept, and a cut never in the middle of a character (the
    // result is ASCII).
    std::string long_utf8;
    for (int i = 0; i < 120; ++i) long_utf8 += "\xC3\xA9";
    long_utf8 += ".txt";
    const std::string cut = sanitizeOffAirFileName(long_utf8);
    check(safeName(cut) && cut.size() == kMaxOffAirFileNameBytes && cut.substr(cut.size() - 4) == ".txt",
          "a 244-byte UTF-8 name is cut to " + std::to_string(cut.size()) + " ASCII bytes, .txt kept");
    const std::string no_ext = sanitizeOffAirFileName(std::string(300, 'b'));
    check(no_ext.size() == kMaxOffAirFileNameBytes, "a 300-byte name without an extension is cut");
    // Random bytes: always a safe name.
    uint32_t x = 2026;
    bool all_safe = true;
    for (int n = 0; n < 2000; ++n) {
        std::string raw;
        const int len = static_cast<int>((x >> 7) % 300);
        for (int i = 0; i < len; ++i) {
            x = x * 1664525u + 1013904223u;
            raw.push_back(static_cast<char>(x >> 24));
        }
        x = x * 1664525u + 1013904223u;
        all_safe = all_safe && safeName(sanitizeOffAirFileName(raw));
    }
    check(all_safe, "2000 random names: every one safe");
}

void testDisplay() {
    check(displaySafe("W1AW de K1ABC 73") == "W1AW de K1ABC 73", "plain ASCII is unchanged");
    check(displaySafe("caf\xC3\xA9 \xE2\x82\xAC") == "caf\xC3\xA9 \xE2\x82\xAC", "valid UTF-8 text is unchanged");
    check(displaySafe("a\x1B[2Jb") == "a\\x1B[2Jb", "ESC is escaped");
    check(displaySafe("x\x1B]0;title\x07y") == "x\\x1B]0;title\\x07y", "an OSC title sequence is escaped");
    check(displaySafe("a\r\nFAKE LOG LINE") == "a\\x0D\\x0AFAKE LOG LINE", "CR LF cannot start a new line");
    check(displaySafe("d\x7F") == "d\\x7F", "DEL is escaped");
    check(displaySafe("c1\xC2\x9B" "31m") == "c1\\u009B31m", "a C1 CSI is escaped");
    check(displaySafe("invoice\xE2\x80\xAEtxt.exe") == "invoice\\u202Etxt.exe", "a bidi override is escaped");
    check(displaySafe("\xE2\x81\xA6x\xE2\x81\xA9") == "\\u2066x\\u2069", "bidi isolates are escaped");
    check(displaySafe("\xE2\x80\x8E\xE2\x80\x8F\xD8\x9C") == "\\u200E\\u200F\\u061C", "LRM, RLM, ALM are escaped");
    check(displaySafe("z\xE2\x80\x8Bw\xEF\xBB\xBF") == "z\\u200Bw\\uFEFF", "zero-width characters are escaped");
    check(displaySafe("ls\xE2\x80\xA8ps\xE2\x80\xA9") == "ls\\u2028ps\\u2029", "line / paragraph separators");
    check(displaySafe("tag\xF3\xA0\x80\x81") == "tag\\U000E0001", "a tag character is escaped");
    check(displaySafe("bad\xFF\xC3") == "bad\\xFF\\xC3", "bytes that are not UTF-8 are escaped");
    check(displaySafe("\xC0\xAF\xED\xA0\x80") == "\\xC0\\xAF\\xED\\xA0\\x80", "overlong and surrogate forms");
    check(displaySafe(std::string("n\0l", 3)) == "n\\x00l", "NUL is escaped");
    const std::string once = displaySafe("\x1B\xE2\x80\xAE\xFF\n");
    check(displaySafe(once) == once, "escaping is idempotent");
    check(displaySafeText("line 1\r\nline 2\rline 3\n\tx") == "line 1\nline 2\nline 3\n    x",
          "text: line breaks kept (CR LF and CR made LF), a tab four spaces");
    check(displaySafeText("a\x1B[1mb\n") == "a\\x1B[1mb\n", "text: ESC still escaped");
    check(displaySafeCallsign("W1AW-5") == "W1AW-5" && displaySafeCallsign("VP2E/P") == "VP2E/P",
          "callsigns in the callsign alphabet are unchanged");
    check(displaySafeCallsign("k1abc") == "\\x6B1\\x61\\x62\\x63", "lowercase is not the callsign alphabet");
    check(displaySafeCallsign("W1AW\nCONNECTED X") == "W1AW\\x0ACONNECTED\\x20X",
          "a forged TNC line in a callsign is one token");
    check(displaySafeCallsign("") == "", "an empty callsign stays empty");
    bool one_line = true;
    uint32_t x = 7;
    for (int n = 0; n < 2000; ++n) {
        std::string raw;
        for (int i = 0; i < 64; ++i) {
            x = x * 1664525u + 1013904223u;
            raw.push_back(static_cast<char>(x >> 24));
        }
        const std::string s = displaySafe(raw);
        const std::string c = displaySafeCallsign(raw);
        one_line = one_line && s.find_first_of("\r\n\x1B") == std::string::npos &&
                   c.find_first_of("\r\n\x1B ") == std::string::npos && isPlainPrintableAscii(c);
        // No unsafe code point survives.
        for (size_t i = 0; i < s.size();) {
            uint32_t cp = 0;
            const size_t len = display_safe_detail::decodeUtf8(s, i, cp);
            if (len == 0 || isUnsafeCodePoint(cp)) {
                one_line = false;
                break;
            }
            i += len;
        }
    }
    check(one_line, "2000 random strings: one line, valid UTF-8, nothing unsafe left");
}

void testJson() {
    using diagnostics::jsonEscape;
    check(jsonEscape("a\"b\\c\n") == "a\\\"b\\\\c\\n", "JSON: quote, backslash, LF");
    check(jsonEscape("x\x1B y\x7F") == "x\\u001b y\\u007f", "JSON: ESC and DEL as \\u escapes");
    check(jsonEscape("r\xE2\x80\xAEl") == "r\\u202el", "JSON: a bidi override as \\u202e");
    check(jsonEscape("t\xF3\xA0\x80\x81") == "t\\udb40\\udc01", "JSON: a tag as its surrogate pair");
    check(jsonEscape("bad\xFF") == "bad\\ufffd", "JSON: a byte that is not UTF-8 as U+FFFD");
    check(jsonEscape("caf\xC3\xA9") == "caf\xC3\xA9", "JSON: valid UTF-8 kept");
}

void testExecutableTypes() {
    for (const char* n : {"setup.exe", "a.SCR", "run.bat", "x.cmd", "y.com", "p.ps1", "v.vbs", "j.js",
                          "k.jar", "Tool.app", "i.pkg", "d.dmg", "s.sh", "o.command", "py.py",
                          "m.msi", "l.lnk", "page.html", "img.svg", "hta.hta"}) {
        check(isExecutableFileType(n), std::string(n) + " is flagged");
    }
    for (const char* n : {"notes.txt", "photo.jpg", "data.bin", "archive.zip", "README", "log.csv"}) {
        check(!isExecutableFileType(n), std::string(n) + " is not flagged");
    }
    check(executableFileType("invoice_txt.exe") == ".exe", "the sanitized bidi name is flagged .exe");
}

Bytes readAll(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    return Bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
}

void testWriter() {
    namespace fs = std::filesystem;
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const fs::path dir = fs::temp_directory_path() / ("ultra_off_air_" + std::to_string(stamp)) / "rx";
    const Bytes one{'o', 'n', 'e'};
    const Bytes two{'t', 'w', 'o'};
    const OffAirFileWrite a = writeOffAirFile(dir.string(), "notes.txt", one);
    const OffAirFileWrite b = writeOffAirFile(dir.string(), "notes.txt", two);
    check(a.ok && fs::path(a.path).filename() == "notes.txt" && readAll(a.path) == one,
          "a new file is written (" + a.path + a.error + ")");
    check(b.ok && fs::path(b.path).filename() == "notes_1.txt" && readAll(b.path) == two &&
              readAll(a.path) == one,
          "the same name again: _1, the first file untouched");
    for (const char* bad : {"../x.txt", "a/b.txt", "a\\b.txt", ".hidden", "", "c:d"}) {
        check(!writeOffAirFile(dir.string(), bad, one).ok, "writer refuses \"" + std::string(bad) + "\"");
    }
#ifndef _WIN32
    struct stat st {};
    // Created 0644 (the umask may take more away, never adds): readable, never executable.
    check(::stat(a.path.c_str(), &st) == 0 && (st.st_mode & 0777 & ~0644u) == 0 &&
              (st.st_mode & 0600) == 0600,
          "mode 0644 (or less), never executable");
    const OffAirFileWrite sh = writeOffAirFile(dir.string(), "payload.sh", Bytes{'#', '!'});
    check(sh.ok && ::stat(sh.path.c_str(), &st) == 0 && (st.st_mode & 0111) == 0,
          "a script type is saved without an execute bit");
#endif
#if defined(__APPLE__)
    check(a.quarantined && hasQuarantineMark(a.path), "macOS: com.apple.quarantine is set");
#elif defined(_WIN32)
    check(a.quarantined && hasQuarantineMark(a.path), "Windows: Zone.Identifier ZoneId=3 is set");
#else
    std::printf("[SKIP] no quarantine mark on this platform (mode bits checked)\n");
#endif
    std::error_code ec;
    fs::remove_all(dir.parent_path(), ec);
}

void testBudget() {
    OffAirSaveBudget budget(1000);
    check(budget.take(600, 0) && budget.take(400, 10), "within the hour's budget: taken");
    check(!budget.take(1, 20) && budget.usedInLastHour(20) == 1000, "past it: refused, nothing taken");
    check(budget.take(600, 3600 * 1000) && budget.usedInLastHour(3600 * 1000) == 1000,
          "an hour later the first save no longer counts");
    check(!OffAirSaveBudget(100).take(101, 0), "one file past the budget is refused");
    check(kOffAirAutoSaveBytesPerHour >= 64ull << 20, "the default budget is far past HF's ~3 MB an hour");
}

}  // namespace

int main() {
    testSanitizer();
    testDisplay();
    testJson();
    testExecutableTypes();
    testWriter();
    testBudget();
    std::printf("\n%s: %d failure(s)\n", failures == 0 ? "PASS" : "FAIL", failures);
    return failures == 0 ? 0 : 1;
}
