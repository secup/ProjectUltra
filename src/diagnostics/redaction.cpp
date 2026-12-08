#include "diagnostics/redaction.hpp"

#include "ultra/display_safe.hpp"

#include <cctype>
#include <cstdint>

namespace ultra::diagnostics {

// A JSON string body. Diagnostics carry text off the air (a peer's callsign, a received file's
// path): every control character, DEL and every bidi / format character becomes a \u escape (a
// viewer of the bundle never interprets one), and a byte that is not UTF-8 becomes U+FFFD - the
// result is valid JSON whatever the input (INV-OFFAIR-001).
std::string jsonEscape(const std::string& text) {
    static const char kHex[] = "0123456789abcdef";
    auto unit = [](std::string& out, uint32_t u) {
        out += "\\u";
        for (int shift = 12; shift >= 0; shift -= 4) out += kHex[(u >> shift) & 0xFu];
    };
    std::string out;
    out.reserve(text.size() + 8);
    for (size_t i = 0; i < text.size();) {
        const char c = text[i];
        switch (c) {
            case '\\': out += "\\\\"; ++i; continue;
            case '"': out += "\\\""; ++i; continue;
            case '\n': out += "\\n"; ++i; continue;
            case '\r': out += "\\r"; ++i; continue;
            case '\t': out += "\\t"; ++i; continue;
            default: break;
        }
        uint32_t cp = 0;
        const size_t len = display_safe_detail::decodeUtf8(text, i, cp);
        if (len == 0) {
            unit(out, 0xFFFD);  // not UTF-8
            ++i;
        } else if (isUnsafeCodePoint(cp)) {
            if (cp > 0xFFFF) {  // as its UTF-16 surrogate pair
                unit(out, 0xD800 + ((cp - 0x10000) >> 10));
                unit(out, 0xDC00 + ((cp - 0x10000) & 0x3FFu));
            } else {
                unit(out, cp);
            }
            i += len;
        } else {
            out.append(text, i, len);
            i += len;
        }
    }
    return out;
}

namespace {

std::string lowerCopy(std::string s) {
    for (char& c : s) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return s;
}

bool keyLooksSensitive(const std::string& key) {
    const std::string k = lowerCopy(key);
    return k.find("callsign") != std::string::npos ||
           k == "call" ||
           k.find("mycall") != std::string::npos ||
           k.find("remote_call") != std::string::npos;
}

} // namespace

std::string redactConfigJson(std::string json, const RedactionOptions& options) {
    if (options.include_callsigns || json.empty()) {
        return json;
    }

    size_t pos = 0;
    while ((pos = json.find('"', pos)) != std::string::npos) {
        const size_t key_start = pos + 1;
        const size_t key_end = json.find('"', key_start);
        if (key_end == std::string::npos) {
            break;
        }
        const std::string key = json.substr(key_start, key_end - key_start);
        size_t colon = key_end + 1;
        while (colon < json.size() && std::isspace(static_cast<unsigned char>(json[colon]))) {
            ++colon;
        }
        if (colon >= json.size() || json[colon] != ':') {
            pos = key_end + 1;
            continue;
        }
        size_t value = colon + 1;
        while (value < json.size() && std::isspace(static_cast<unsigned char>(json[value]))) {
            ++value;
        }
        if (!keyLooksSensitive(key) || value >= json.size() || json[value] != '"') {
            pos = value + 1;
            continue;
        }
        const size_t val_start = value + 1;
        size_t val_end = val_start;
        bool escaped = false;
        while (val_end < json.size()) {
            const char c = json[val_end];
            if (escaped) {
                escaped = false;
            } else if (c == '\\') {
                escaped = true;
            } else if (c == '"') {
                break;
            }
            ++val_end;
        }
        if (val_end >= json.size()) {
            break;
        }
        json.replace(val_start, val_end - val_start, "REDACTED");
        pos = val_start + 8;
    }
    return json;
}

} // namespace ultra::diagnostics
