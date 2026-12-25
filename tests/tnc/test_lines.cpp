// A host's lines and commands, however its connection cuts them: no station, no socket.

#include <cstddef>
#include <string>
#include <vector>

#include "app/tnc/command.hpp"
#include "app/tnc/line_reader.hpp"
#include "base/splitmix64.hpp"
#include "check.hpp"

namespace ultra::app::tnc {

namespace {

using Texts = std::vector<std::string>;

Texts linesOf(const std::string& bytes, std::size_t piece) {
    LineReader reader;
    Texts lines;
    for (std::size_t from = 0; from < bytes.size(); from += piece) {
        const std::string part = bytes.substr(from, piece);
        reader.take({reinterpret_cast<const std::uint8_t*>(part.data()), part.size()});
        while (const auto line = reader.next())
            lines.push_back(line->too_long ? "<too long>" : line->text);
    }
    return lines;
}

}  // namespace

ULTRA_TEST(linesAreTheSameHoweverTheyAreCut) {
    const std::string bytes = "  ver\r\n\r\r  \t \rMYCALL A1B\r\nSENDMSG  two  words \rnot over";
    for (std::size_t piece = 1; piece <= bytes.size(); ++piece)
        CHECK((linesOf(bytes, piece) == Texts{"ver", "MYCALL A1B", "SENDMSG  two  words"}));
}

ULTRA_TEST(aLineOneByteTooLongIsToldOnceAndTheNextIsRead) {
    const std::string longest(LineReader::kLongest, 'x');
    for (const std::size_t piece : {std::size_t{1}, std::size_t{1000}, std::size_t{100000}}) {
        CHECK((linesOf(longest + "\r\n", piece) == Texts{longest}));
        CHECK((linesOf(longest + "yVERSION\rBUFFER\r", piece) == Texts{"<too long>", "BUFFER"}));
        CHECK((linesOf(std::string(300000, ' ') + "\rBUFFER\r", piece) ==
               Texts{"<too long>", "BUFFER"}));
    }
}

ULTRA_TEST(commandsAreReadInAnyCaseWithTheirTextAsWritten) {
    const auto message = readCommand("sendMSG \t Hello,  World ");
    CHECK(message && message->verb == Verb::SendMessage && message->rest == "Hello,  World ");
    const auto call = readCommand("connect ve2abc-1 \t w1aw");
    CHECK(call && call->verb == Verb::Connect && (call->words == Texts{"VE2ABC-1", "W1AW"}));
    const auto wide = readCommand("bw2750");
    CHECK(wide && wide->verb == Verb::Bandwidth && wide->words == Texts{"2750"});
    const auto bare = readCommand("VERSION");
    CHECK(bare && bare->rest.empty());
}

ULTRA_TEST(argumentsACommandDoesNotTakeAreRefused) {
    for (const char* line : {"",
                             " ",
                             "UNKNOWN",
                             "VERSION extra",
                             "MYCALL",
                             "MYCALL A1B C2D",
                             "BW",
                             "BW1000",
                             "BW500 1",
                             "LISTEN",
                             "LISTEN maybe",
                             "LISTEN ON OFF",
                             "ACCEPT now",
                             "REJECT 1",
                             "CONNECT",
                             "CONNECT A1B",
                             "CONNECT A1B C2D VIA E3F",
                             "DISCONNECT 1",
                             "ABORT 1",
                             "BUFFER 0",
                             "SN 1",
                             "BITRATE 1",
                             "STATS 1",
                             "SENDMSG",
                             "SENDFILE",
                             "MONITOR",
                             "MONITOR SAVE",
                             "MONITOR ON 1",
                             "COMPRESSION other",
                             "CHAT",
                             "CWID maybe",
                             "PUBLIC",
                             "P2P x",
                             "WINLINK x",
                             "RETRIES",
                             "RETRIES -1",
                             "RETRIES 1.5",
                             "RETRIES 99999999999",
                             "CALLINT off",
                             "SENDMSG a\nb",
                             "SENDMSG a\x1b[2J",
                             "MYCALL \x7f"})
        CHECK(!readCommand(line));
    CHECK(!readCommand(std::string("VERSION\0", 8)));
}

ULTRA_TEST(whatChangesNothingSaysWhy) {
    for (const char* line : {"COMPRESSION", "COMPRESSION FILES", "CHAT ON", "CWID OFF", "PUBLIC ON",
                             "P2P", "P2P SESSION", "WINLINK SESSION", "IGNOREKISSDCD",
                             "IGNOREKISSDCD 1 2", "RETRIES 0", "CALLINT 10"}) {
        const auto command = readCommand(line);
        CHECK(command && command->verb == Verb::Nothing && !command->notice.empty());
    }
}

// Whatever comes, it is read or refused: the sanitizers watch.
ULTRA_TEST(noiseIsReadOrRefusedAndNothingElse) {
    std::uint64_t state = 5;
    LineReader reader;
    std::size_t lines = 0;
    for (int k = 0; k < 2000; ++k) {
        std::vector<std::uint8_t> noise(splitmix64Next(state) % 300);
        for (std::uint8_t& byte : noise) {
            const std::uint64_t draw = splitmix64Next(state);
            byte = draw % 40 == 0 ? std::uint8_t{'\r'} : static_cast<std::uint8_t>(draw >> 56U);
        }
        reader.take(noise);
        for (; const auto line = reader.next(); ++lines)
            static_cast<void>(readCommand(line->text));
    }
    CHECK(lines > 1000);
}

}  // namespace ultra::app::tnc
