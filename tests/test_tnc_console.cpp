// ultra_tnc --console: what a typed line becomes, and how a command-port line reads to a person
// (src/tnc/tnc_console.hpp). The end-to-end check is tools/gui_tnc_scenario.py --console.

#include "tnc/tnc_console.hpp"

#include <cstdio>
#include <string>

using ultra::tnc::console::Action;
using ultra::tnc::console::format;
using ultra::tnc::console::translate;

namespace {

int g_failures = 0;

void check(bool ok, const std::string& what) {
    if (!ok) {
        std::printf("FAIL: %s\n", what.c_str());
        ++g_failures;
    }
}

void expectCommands(const std::string& typed, const std::string& mycall,
                    const std::vector<std::string>& want) {
    const Action a = translate(typed, mycall);
    check(a.kind == Action::Kind::Commands && a.commands == want,
          "'" + typed + "' -> " + (want.empty() ? std::string("()") : want.front()) +
              (a.kind == Action::Kind::Commands && !a.commands.empty() ? " (got " + a.commands.front() + ")"
                                                                       : " (got no commands)"));
}

void expectKind(const std::string& typed, const std::string& mycall, Action::Kind kind) {
    check(translate(typed, mycall).kind == kind, "'" + typed + "' kind");
}

void expectFormat(const std::string& line, const std::string& mycall, const char* want) {
    const auto got = format(line, mycall);
    if (!want) {
        check(!got.has_value(), "'" + line + "' should print nothing (got '" + got.value_or("") + "')");
    } else {
        check(got.has_value() && *got == want,
              "'" + line + "' -> '" + want + "' (got '" + got.value_or("<nothing>") + "')");
    }
}

}  // namespace

int main() {
    // Typed lines.
    expectCommands("Hello there", "N0CALL", {"SENDMSG Hello there"});
    expectCommands("  spaced  ", "N0CALL", {"SENDMSG spaced"});
    expectCommands("/connect w1aw", "N0CALL", {"CONNECT N0CALL W1AW"});
    expectCommands("/C W1AW-7", "N0CALL", {"CONNECT N0CALL W1AW-7"});
    expectCommands("/disconnect", "N0CALL", {"DISCONNECT"});
    expectCommands("/listen off", "N0CALL", {"LISTEN OFF"});
    expectCommands("/LISTEN on", "N0CALL", {"LISTEN ON"});
    expectCommands("/listen ask", "N0CALL", {"LISTEN ASK"});
    expectCommands("/accept", "N0CALL", {"ACCEPT"});
    expectCommands("/Reject", "N0CALL", {"REJECT"});
    expectCommands("/send /tmp/a b.txt", "N0CALL", {"SENDFILE \"/tmp/a b.txt\""});
    expectCommands("/send \"/tmp/q.txt\"", "N0CALL", {"SENDFILE \"/tmp/q.txt\""});
    expectCommands("/mycall k1abc", "N0CALL", {"MYCALL K1ABC"});
    expectCommands("/status", "N0CALL", {"STATS"});
    expectCommands("/raw VERSION", "N0CALL", {"VERSION"});
    expectCommands("/abort", "N0CALL", {"ABORT"});
    expectKind("", "N0CALL", Action::Kind::None);
    expectKind("   ", "N0CALL", Action::Kind::None);
    expectKind("/quit", "N0CALL", Action::Kind::Quit);
    expectKind("/help", "N0CALL", Action::Kind::Help);
    expectKind("/connect", "N0CALL", Action::Kind::Error);           // no callsign
    expectKind("/connect W1AW; rm", "N0CALL", Action::Kind::Error);  // not a callsign
    expectKind("/connect W1AW", "NOCALL", Action::Kind::Error);      // ours is unset
    expectKind("/connect W1AW", "", Action::Kind::Error);
    expectKind("/listen maybe", "N0CALL", Action::Kind::Error);
    expectCommands("/monitor on", "N0CALL", {"MONITOR ON"});
    expectCommands("/MONITOR off", "N0CALL", {"MONITOR OFF"});
    expectKind("/monitor", "N0CALL", Action::Kind::Error);
    expectKind("/monitor maybe", "N0CALL", Action::Kind::Error);
    expectCommands("/monitor save /tmp/My Files", "N0CALL", {"MONITOR SAVE /tmp/My Files"});
    expectCommands("/monitor SAVE off", "N0CALL", {"MONITOR SAVE OFF"});
    expectKind("/monitor save", "N0CALL", Action::Kind::Error);
    expectKind("/send", "N0CALL", Action::Kind::Error);
    expectKind("/bogus", "N0CALL", Action::Kind::Error);

    // TNC lines as the operator reads them (the TNC ends each with a bare CR).
    expectFormat("MSG RECEIVED W1AW Hello there\r", "N0CALL", "<W1AW> Hello there");
    expectFormat("CONNECTED N0CALL W1AW 2300\r", "N0CALL",
                 "*** Connected to W1AW - type to chat, /disconnect to end");
    expectFormat("CONNECTED W1AW N0CALL 2300\r", "n0call",
                 "*** Connected to W1AW - type to chat, /disconnect to end");
    expectFormat("DISCONNECTED\r", "N0CALL", "*** Disconnected");
    expectFormat("PENDING\r", "N0CALL", "*** Incoming call...");
    expectFormat("INCOMING W1AW\r", "N0CALL", "*** W1AW is calling - /accept or /reject");
    expectFormat("CANCELINCOMING W1AW\r", "N0CALL", "*** W1AW is no longer calling");
    expectFormat("MSG DELIVERED 3\r", "N0CALL", "  [delivered]");
    expectFormat("MSG FAILED 3\r", "N0CALL", "  [NOT delivered - the session ended first]");
    expectFormat("BITRATE (0) 550 BPS\r", "N0CALL", "  [link: 550 bps]");
    expectFormat("FILE QUEUED 8000 photo.jpg\r", "N0CALL", "  [sending photo.jpg, 8000 bytes]");
    expectFormat("FILE RECEIVED 8000 /home/op/photo.jpg\r", "N0CALL",
                 "*** File received (8000 bytes): /home/op/photo.jpg");
    expectFormat("WRONG\r", "N0CALL", "  [the TNC refused that - not connected, or a bad argument]");
    expectFormat("VERSION 0.6.4.5\r", "N0CALL", "  VERSION 0.6.4.5");
    // MONITOR lines (docs/TNC_INTERFACE.md "Monitoring the frequency") as a person reads them.
    expectFormat("MONITOR START 19:33:51Z ALPHA 0xABCDEF\r", "N0CALL",
                 "*** [monitor 19:33:51Z] session ALPHA -> 0xABCDEF");
    expectFormat("MONITOR END 19:35:10Z ALPHA BRAVO copied=14 missed=2 dur=79 DISCONNECT acknowledged\r",
                 "N0CALL",
                 "*** [monitor 19:35:10Z] session ALPHA -> BRAVO ended: DISCONNECT acknowledged "
                 "(14 frames copied, 2 missed, 79 s)");
    expectFormat("MONITOR END 19:35:10Z ALPHA BRAVO copied=- missed=- dur=- end of audio\r", "N0CALL",
                 "*** [monitor 19:35:10Z] session ALPHA -> BRAVO ended: end of audio");
    expectFormat("MONITOR MSG 19:34:21Z BRAVO ALPHA roger, 73\r", "N0CALL", "<BRAVO -> ALPHA> roger, 73");
    expectFormat("MONITOR DATA 19:34:22Z ALPHA BRAVO 900\r", "N0CALL",
                 "  [monitor 19:34:22Z] ALPHA -> BRAVO: data block, 900 bytes");
    expectFormat("MONITOR FILE 19:34:31Z ALPHA BRAVO receiving heard=200/? holes=0 size=500 my log.txt\r",
                 "N0CALL", "  [monitor 19:34:31Z] ALPHA -> BRAVO: file my log.txt, 200/? bytes heard");
    expectFormat("MONITOR FILE 19:34:31Z ALPHA BRAVO receiving heard=300/400 holes=2 size=500 my log.txt\r",
                 "N0CALL", "  [monitor 19:34:31Z] ALPHA -> BRAVO: file my log.txt, 300/400 bytes heard, 2 holes");
    expectFormat("MONITOR FILE 19:34:32Z ALPHA BRAVO complete crc=ok size=500 my log.txt\r", "N0CALL",
                 "  [monitor 19:34:32Z] ALPHA -> BRAVO: file my log.txt, 500 bytes, complete, CRC OK");
    expectFormat("MONITOR FILE 19:34:32Z ALPHA BRAVO complete crc=fail size=500 my log.txt\r", "N0CALL",
                 "  [monitor 19:34:32Z] ALPHA -> BRAVO: file my log.txt, 500 bytes, complete, CRC FAIL "
                 "(not the sender's file)");
    expectFormat("MONITOR FILE 19:34:40Z ALPHA BRAVO incomplete heard=350/400 holes=1 size=500 my log.txt\r",
                 "N0CALL", "  [monitor 19:34:40Z] ALPHA -> BRAVO: file my log.txt, incomplete: 350/400 bytes heard, 1 hole");
    expectFormat("MONITOR SAVED 19:34:32Z ALPHA BRAVO /tmp/heard/x.txt\r", "N0CALL",
                 "  [monitor 19:34:32Z] ALPHA -> BRAVO: intercepted file saved as /tmp/heard/x.txt");
    expectFormat("MONITOR FRAME 19:33:53Z ALPHA BRAVO DATA seq=3 bytes=120 mode=OFDM-CHIRP mod=QPSK rate=R1/2 "
                 "snr=12.0 cfo=-\r", "N0CALL",
                 "  [monitor 19:33:53Z] DATA ALPHA -> BRAVO  OFDM-CHIRP QPSK R1/2  SNR 12.0 dB");
    expectFormat("MONITOR PING 19:33:41Z snr=10.3 cfo=-7.3 bw=2300\r", "N0CALL",
                 "  [monitor 19:33:41Z] PING, SNR 10.3 dB");
    expectFormat("MONITOR LOST 19:35:40Z events=3 samples=960\r", "N0CALL",
                 "  [monitor 19:35:40Z] fell behind: events=3 samples=960");
    for (const char* chatter : {"OK\r", "IAMALIVE\r", "BUFFER 0\r", "BUFFER 120\r", "PTT ON\r",
                                "PTT OFF\r", "SN 12.5\r", "MSG QUEUED 1\r", "CANCELPENDING\r", "\r"}) {
        expectFormat(chatter, "N0CALL", nullptr);
    }

    if (g_failures == 0) std::printf("TNCConsole: all checks passed\n");
    return g_failures == 0 ? 0 : 1;
}
