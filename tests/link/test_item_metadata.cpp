#include <cstdint>
#include <string>
#include <vector>

#include "check.hpp"
#include "link/item_metadata.hpp"

using namespace ultra;
using link::ContentType;

namespace {

void checkContent(const link::ItemMetadata& item, const std::vector<std::uint8_t>& content) {
    CHECK(link::encodeMetadata(item) == content);
    const auto read = link::decodeMetadata(content);
    CHECK(read && read->type == item.type && read->name == item.name);
}

// Hand the receiver the forbidden bytes even though the sender refuses to emit them.
void refusedBothWays(ContentType type, const std::string& name) {
    CHECK(!link::encodeMetadata({type, name}));
    std::vector<std::uint8_t> content{static_cast<std::uint8_t>(type),
                                      static_cast<std::uint8_t>(name.size())};
    content.insert(content.end(), name.begin(), name.end());
    CHECK(!link::decodeMetadata(content));
}

}  // namespace

ULTRA_TEST(metadataCarriesTheTypeAndExactUtf8Name) {
    checkContent({}, {0, 0});
    checkContent({ContentType::Message, "Q?"}, {0, 2, 'Q', '?'});
    checkContent({ContentType::File, "m\xC3\xA9t\xC3\xA9o"},
                 {1, 7, 'm', 0xC3, 0xA9, 't', 0xC3, 0xA9, 'o'});
    checkContent({ContentType::Opaque, ""}, {2, 0});
    checkContent({ContentType::Opaque, ".a.."}, {2, 4, '.', 'a', '.', '.'});
    refusedBothWays(ContentType::File, "");
    for (int code = 3; code <= 255; ++code)
        refusedBothWays(static_cast<ContentType>(code), "a");
}

ULTRA_TEST(metadataNeedsExactlyItsDeclaredBytes) {
    CHECK(!link::decodeMetadata({}));
    CHECK(!link::decodeMetadata(std::vector<std::uint8_t>{0}));
    CHECK(!link::decodeMetadata(std::vector<std::uint8_t>{0, 1}));
    CHECK(!link::decodeMetadata(std::vector<std::uint8_t>{0, 0, 'x'}));
    CHECK(!link::decodeMetadata(std::vector<std::uint8_t>{1, 2, 'x'}));
    CHECK(!link::decodeMetadata(std::vector<std::uint8_t>{1, 1, 'x', 'y'}));
}

ULTRA_TEST(metadataCountsNameBytesAtTheLimit) {
    const std::string name = std::string(251, 'x') + "\xF0\x9F\x8C\x8D";
    std::vector<std::uint8_t> content{1, 255};
    content.insert(content.end(), 251, 'x');
    content.insert(content.end(), {0xF0, 0x9F, 0x8C, 0x8D});
    checkContent({ContentType::File, name}, content);
    refusedBothWays(ContentType::File, name + 'x');
    refusedBothWays(ContentType::Message, std::string(256, 'x'));
}

ULTRA_TEST(metadataRefusesSeparatorsControlsAndDotNamesForEveryType) {
    for (const auto type : {ContentType::Message, ContentType::File, ContentType::Opaque}) {
        for (const char* name : {".", "..", "a/b", "a\\b", "\x7F"})
            refusedBothWays(type, name);
        for (int code = 0; code < 0x20; ++code)
            refusedBothWays(type, std::string("a") + static_cast<char>(code) + "b");
    }
}

ULTRA_TEST(metadataAcceptsTheEdgesOfTheUtf8Ranges) {
    // Space, tilde, U+0080, U+07FF, U+0800, U+D7FF, U+E000, U+FFFF, U+10000 and U+10FFFF.
    checkContent(
        {ContentType::File,
         " ~\xC2\x80\xDF\xBF\xE0\xA0\x80\xED\x9F\xBF\xEE\x80\x80"
         "\xEF\xBF\xBF\xF0\x90\x80\x80\xF4\x8F\xBF\xBF"},
        {1,    26,   ' ',  '~',  0xC2, 0x80, 0xDF, 0xBF, 0xE0, 0xA0, 0x80, 0xED, 0x9F, 0xBF,
         0xEE, 0x80, 0x80, 0xEF, 0xBF, 0xBF, 0xF0, 0x90, 0x80, 0x80, 0xF4, 0x8F, 0xBF, 0xBF});
}

ULTRA_TEST(metadataRefusesMalformedUtf8InEitherDirection) {
    for (const char* name : {
             "x\x80", "\xC2", "\xE1\x80", "\xF0\x90\x80",                 // stray or missing tail
             "\xC2 ", "\xE1\x80\xC0", "\xF1\x80\x80 ",                    // invalid tails
             "\xC0\xAF", "\xC1\xBF", "\xE0\x9F\xBF", "\xF0\x8F\xBF\xBF",  // overlong
             "\xED\xA0\x80", "\xED\xBF\xBF",                              // surrogate range
             "\xF4\x90\x80\x80", "\xF5\x80\x80\x80", "\xFF"               // past U+10FFFF
         })
        refusedBothWays(ContentType::File, name);
}
