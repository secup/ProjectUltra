#include <array>
#include <charconv>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <iostream>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <variant>

#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "engine/recording.hpp"

namespace ultra::cli {

namespace {

constexpr std::string_view kUsage =
    "ultra-cli encode ident wide|narrow OUT.wav STATION [PEER]\n"
    "ultra-cli decode IN.wav [CHANNEL] [--call CALLER CALLEE]\n"
    "Encode writes a new mono 48 kHz WAV. Decode reads both bands on one 48 kHz channel.\n"
    "Channels start at 0 (the default). Decode reads public Idents from all stations.\n"
    "Use --call for both directions of one station pair, caller first.\n";

constexpr std::array<std::string_view, kBands.size()> kBandNames{"wide", "narrow"};

using Arguments = std::span<char* const>;

int usage() {
    std::cerr << kUsage;
    return 2;
}

int failed(std::string_view error) {
    std::cerr << "ultra-cli: " << error << '\n';
    return 1;
}

std::optional<Band> bandOf(std::string_view name) {
    for (const Band band : kBands)
        if (kBandNames[indexOf(band)] == name) return band;
    return std::nullopt;
}

int encode(Arguments args) {
    if (args.size() < 4 || args.size() > 5 || std::string_view(args[0]) != "ident") return usage();
    const auto band = bandOf(args[1]);
    if (!band) return usage();
    const std::filesystem::path path(args[2]);
    if (std::filesystem::symlink_status(path).type() != std::filesystem::file_type::not_found)
        return failed("choose a new WAV file for output");
    engine::IdentRecording ident{.band = *band, .station = args[3]};
    if (args.size() == 5) ident.peer = args[4];
    std::string error;
    if (!engine::writeIdent(path, ident, error)) return failed(error);
    return 0;
}

void printCallsign(const wire::Callsign& name) {
    for (const char c : name.chars) {
        if (c == '\0') break;
        std::cout << c;
    }
    if (name.ssid != 0) std::cout << '-' << static_cast<unsigned>(name.ssid);
}

std::string_view controlName(const wire::FrameBody& body) {
    if (std::holds_alternative<wire::Connect>(body)) return "Connect";
    if (std::holds_alternative<wire::ConnectAck>(body)) return "ConnectAck";
    if (std::holds_alternative<wire::ConnectNak>(body)) return "ConnectNak";
    if (std::holds_alternative<wire::ShortConnect>(body)) return "ShortConnect";
    if (std::holds_alternative<wire::ShortConnectAck>(body)) return "ShortConnectAck";
    if (std::holds_alternative<wire::ModeChange>(body)) return "ModeChange";
    if (std::holds_alternative<wire::Disconnect>(body)) return "Disconnect";
    if (std::holds_alternative<wire::TurnOver>(body)) return "TurnOver";
    if (std::holds_alternative<wire::TurnRequest>(body)) return "TurnRequest";
    if (std::holds_alternative<wire::FileCancel>(body)) return "FileCancel";
    return "control";
}

void printFrame(const engine::RecordedFrame& frame) {
    const auto& at = frame.event.evidence;
    std::cout << at.start << " samples  " << secondsFromSamples(at.start) << " s  "
              << kBandNames[indexOf(at.band)] << "  " << at.channel_snr_db << " dB SNR  ";
    const auto* ident = frame.control ? std::get_if<wire::Ident>(&frame.control->body) : nullptr;
    if (ident) {
        std::cout << "Ident ";
        printCallsign(ident->station);
        if (ident->peer) {
            std::cout << " TO ";
            printCallsign(*ident->peer);
        }
    } else if (frame.control && frame.sender) {
        std::cout << controlName(frame.control->body) << " FROM ";
        printCallsign(*frame.sender);
        std::cout << " SEQ " << frame.control->seq;
    } else {
        std::cout << "undecoded";
    }
    std::cout << '\n';
}

bool readChannel(std::string_view text, std::size_t& channel) {
    const char* first = text.data();
    const char* end = first + text.size();
    const auto [next, error] = std::from_chars(first, end, channel);
    return error == std::errc{} && next == end;
}

int decode(Arguments args) {
    std::optional<engine::RecordingCall> call;
    if (args.size() >= 4 && std::string_view(args[args.size() - 3]) == "--call") {
        call = engine::RecordingCall{args[args.size() - 2], args.back()};
        args = args.first(args.size() - 3);
    }
    if (args.empty() || args.size() > 2) return usage();
    std::size_t channel = 0;
    if (args.size() == 2 && !readChannel(args[1], channel))
        return failed("channel must be a nonnegative integer");
    std::string error;
    const auto frames = engine::readRecording(args[0], channel, error, call);
    if (!frames) return failed(error);
    if (call)
        std::cerr << "Public Idents and full-chirp controls for this pair. "
                     "Signatures, short chirps, burst descriptors, DATA and ACKs remain unread.\n";
    else
        std::cerr << "Public Idents only. Call traffic, DATA and ACKs remain unread.\n";
    for (const auto& frame : *frames)
        printFrame(frame);
    if (frames->empty()) std::cout << "No frames heard.\n";
    return std::cout.flush() ? 0 : failed("could not write results");
}

int run(Arguments args) {
    if (args.empty()) return usage();
    const std::string_view command(args.front());
    if (command == "encode") return encode(args.subspan(1));
    if (command == "decode") return decode(args.subspan(1));
    if (command == "--help" && args.size() == 1) {
        std::cout << kUsage;
        return 0;
    }
    return usage();
}

}  // namespace

}  // namespace ultra::cli

int main(int argc, char** argv) {
    try {
        const std::span arguments(argv, static_cast<std::size_t>(argc));
        return ultra::cli::run(arguments.empty() ? arguments : arguments.subspan(1));
    } catch (const std::exception& error) {
        std::fprintf(stderr, "ultra-cli: %s\n", error.what());
        return 1;
    }
}
