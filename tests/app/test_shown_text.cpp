// Text others sent, as it is shown: safe, and told apart from what is none.

#include <string>

#include "app/shown_text.hpp"
#include "check.hpp"

namespace ultra::app {

ULTRA_TEST(whatAPersonWroteIsShownAsItIs) {
    const std::string text = "Caf\xC3\xA9 at 5\n\t73, \xF0\x9F\x93\xBB";
    CHECK(isText(bytesOf(text)) && shownText(bytesOf(text)) == text);
    CHECK(isText(bytesOf("a\r\nb")) && shownText(bytesOf("a\r\nb")) == "a\nb");
    CHECK(shownText({}).empty());
}

ULTRA_TEST(whatCouldDeceiveIsWrittenOut) {
    const auto shown = [](const std::string& text) {
        CHECK(!isText(bytesOf(text)));
        return shownText(bytesOf(text));
    };
    CHECK(shown("a\x1B[2Jb") == "a\\x1B[2Jb");
    CHECK(shown(std::string("a\0b", 3)) == "a\\x00b");
    CHECK(shown("a\rb") == "a\\x0Db");
    CHECK(shown("photo\xE2\x80\xAEgpj.exe") == "photo\\u202Egpj.exe");
    CHECK(shown("\xC2\x9B") == "\\x9B");                // a terminal's escape in one character
    CHECK(shown("\xC0\xAF") == "\\xC0\\xAF");           // an overlong "/"
    CHECK(shown("\xED\xA0\x80") == "\\xED\\xA0\\x80");  // half of a pair
    CHECK(shown("ab\xE2\x82") == "ab\\xE2\\x82");       // cut inside a character
}

ULTRA_TEST(aLongTextIsCutAndSaysSo) {
    const std::string letters = "aaa\xC3\xA9zz";
    const auto text = bytesOf(letters);
    CHECK(shownText(text, 4) == "aaa\n... first 3 bytes of 7 bytes shown");
    CHECK(shownText(text, 7) == letters);
    CHECK(cutAt(text, 4) == 3 && cutAt(text, 5) == 5 && cutAt(text, 0) == 0);
    CHECK(cutAt(bytesOf("a\r\nb"), 2) == 1 && cutAt(bytesOf("a\r\nb"), 3) == 3);
    CHECK(cutAt(bytesOf("\x80\x80\x80\x80\x80\x80"), 5) == 5);  // no character to go back to
}

}  // namespace ultra::app
