#pragma once
// display_safe.hpp - text that came off the air, made safe to show (INV-OFFAIR-001, 2026-12-07).
//
// Anyone on the frequency can transmit a frame, and a callsign, a file name or a message in it is
// whatever its sender put there. Shown as it is, it can drive the device that shows it: an ESC
// sequence repaints or retitles a terminal (or worse, on some emulators), a CR or LF forges a log or
// TNC line, a Unicode bidi override shows "invoice<RLO>txt.exe" as "invoiceexe.txt", a zero-width or
// format character hides what a name really is. Every display, log and command-port line of this
// program shows off-air text through these functions; the bytes the protocol DELIVERS (a message to
// the GUI's sender-side logic, the TNC's data port) are the host's and are never changed here.
//
// Unsafe, and escaped visibly (never dropped, so the reader sees that something was there):
//   - C0 controls and DEL                       -> \xNN       (multi-line text keeps LF; CR LF and
//                                                                lone CR become LF; TAB 4 spaces)
//   - bytes that are not strict UTF-8           -> \xNN       (overlong forms, surrogates, > U+10FFFF,
//                                                                truncated or lone continuation bytes)
//   - C1 controls, the format characters (Unicode category Cf: bidi embeddings / overrides /
//     isolates / marks, zero-width space / joiners, word joiner, invisible operators, the BOM, soft
//     hyphen, Arabic number signs, interlinear annotation, tags) and the line / paragraph separators
//                                               -> \uXXXX or \UXXXXXXXX
// Everything else - printable ASCII and every other valid UTF-8 character - is shown as it is.
// Header-only: the logger (logging.hpp) uses it, so it depends on nothing but the standard library.

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace ultra {

namespace display_safe_detail {

// Strict UTF-8 (RFC 3629): the sequence at s[i], its length (1-4), or 0 when it is not a
// well-formed shortest-form sequence of a scalar value.
inline size_t decodeUtf8(std::string_view s, size_t i, uint32_t& cp) {
    const auto b0 = static_cast<unsigned char>(s[i]);
    if (b0 < 0x80) {
        cp = b0;
        return 1;
    }
    size_t len = 0;
    uint32_t min = 0;
    if (b0 >= 0xC2 && b0 <= 0xDF) {
        len = 2;
        cp = b0 & 0x1Fu;
        min = 0x80;
    } else if (b0 >= 0xE0 && b0 <= 0xEF) {
        len = 3;
        cp = b0 & 0x0Fu;
        min = 0x800;
    } else if (b0 >= 0xF0 && b0 <= 0xF4) {
        len = 4;
        cp = b0 & 0x07u;
        min = 0x10000;
    } else {
        return 0;  // a continuation byte, C0/C1 (overlong 2-byte), or F5..FF
    }
    if (i + len > s.size()) return 0;
    for (size_t k = 1; k < len; ++k) {
        const auto b = static_cast<unsigned char>(s[i + k]);
        if ((b & 0xC0u) != 0x80u) return 0;
        cp = (cp << 6) | (b & 0x3Fu);
    }
    if (cp < min || cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF)) return 0;
    return len;
}

inline char hexDigit(unsigned v) { return "0123456789ABCDEF"[v & 0xFu]; }

inline void appendHexByte(std::string& out, unsigned char b) {
    out += "\\x";
    out += hexDigit(b >> 4);
    out += hexDigit(b);
}

inline void appendCodePointEscape(std::string& out, uint32_t cp) {
    const int digits = cp > 0xFFFF ? 8 : 4;
    out += digits == 8 ? "\\U" : "\\u";
    for (int shift = (digits - 1) * 4; shift >= 0; shift -= 4) out += hexDigit(cp >> shift);
}

}  // namespace display_safe_detail

// A code point no display may interpret: C0, DEL, C1, the format characters (category Cf),
// U+2028 / U+2029. The Cf ranges are Unicode 15's, listed whole (a short, stable list).
inline bool isUnsafeCodePoint(uint32_t cp) {
    if (cp < 0x20 || cp == 0x7F) return true;
    if (cp < 0x80) return false;
    if (cp <= 0x9F) return true;  // C1
    struct Range {
        uint32_t lo, hi;
    };
    static constexpr Range kFormat[] = {
        {0x00AD, 0x00AD},   {0x0600, 0x0605},   {0x061C, 0x061C},   {0x06DD, 0x06DD},
        {0x070F, 0x070F},   {0x0890, 0x0891},   {0x08E2, 0x08E2},   {0x180E, 0x180E},
        {0x200B, 0x200F},   {0x2028, 0x202E},   {0x2060, 0x2064},   {0x2066, 0x206F},
        {0xFEFF, 0xFEFF},   {0xFFF9, 0xFFFB},   {0x110BD, 0x110BD}, {0x110CD, 0x110CD},
        {0x13430, 0x1343F}, {0x1BCA0, 0x1BCA3}, {0x1D173, 0x1D17A}, {0xE0001, 0xE0001},
        {0xE0020, 0xE007F},
    };
    for (const Range& r : kFormat) {
        if (cp >= r.lo && cp <= r.hi) return true;
    }
    return false;
}

// True when every byte is printable ASCII: nothing to escape (the common case, checked first).
inline bool isPlainPrintableAscii(std::string_view s) {
    for (char c : s) {
        const auto u = static_cast<unsigned char>(c);
        if (u < 0x20 || u > 0x7E) return false;
    }
    return true;
}

// Appends `s`, escaped. One line (keep_newlines false): every control is escaped, so the result
// never spans lines. Text (keep_newlines true): LF kept, CR LF and lone CR made LF, TAB 4 spaces.
inline void appendDisplaySafe(std::string& out, std::string_view s, bool keep_newlines = false) {
    using namespace display_safe_detail;
    out.reserve(out.size() + s.size());
    for (size_t i = 0; i < s.size();) {
        const auto b = static_cast<unsigned char>(s[i]);
        if (b >= 0x20 && b < 0x7F) {
            out += static_cast<char>(b);
            ++i;
            continue;
        }
        if (keep_newlines) {
            if (b == '\n') {
                out += '\n';
                ++i;
                continue;
            }
            if (b == '\r') {
                out += '\n';
                i += (i + 1 < s.size() && s[i + 1] == '\n') ? 2 : 1;
                continue;
            }
            if (b == '\t') {
                out += "    ";
                ++i;
                continue;
            }
        }
        uint32_t cp = 0;
        const size_t len = decodeUtf8(s, i, cp);
        if (len == 0) {
            appendHexByte(out, b);
            ++i;
        } else if (isUnsafeCodePoint(cp)) {
            if (cp < 0x80) {
                appendHexByte(out, static_cast<unsigned char>(cp));
            } else {
                appendCodePointEscape(out, cp);
            }
            i += len;
        } else {
            out.append(s.data() + i, len);
            i += len;
        }
    }
}

// One line of off-air text, safe to print anywhere (a log line, a TNC line, a table cell).
inline std::string displaySafe(std::string_view s) {
    if (isPlainPrintableAscii(s)) return std::string(s);
    std::string out;
    appendDisplaySafe(out, s, false);
    return out;
}

// Off-air text of several lines (a chat message, a text file's view): LF kept, the rest escaped.
inline std::string displaySafeText(std::string_view s) {
    if (isPlainPrintableAscii(s)) return std::string(s);
    std::string out;
    appendDisplaySafe(out, s, true);
    return out;
}

// A callsign off the air (CONNECT / CONNECT_ACK / a station name): shown in the callsign
// alphabet only - A-Z, 0-9, '/', '-' - every other byte \xNN, so a forged "callsign" can never
// pass for a real one or carry anything else. What is on the wire and in the address hashes is
// never this string: only displays and logs use it.
inline std::string displaySafeCallsign(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        const auto u = static_cast<unsigned char>(c);
        if ((u >= 'A' && u <= 'Z') || (u >= '0' && u <= '9') || u == '/' || u == '-') {
            out += c;
        } else {
            display_safe_detail::appendHexByte(out, u);
        }
    }
    return out;
}

}  // namespace ultra
