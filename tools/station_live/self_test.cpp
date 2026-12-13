// station_live --self-test: the command line's checks, with no sound device.

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>
#include <vector>

#include "station_live/plan.hpp"

namespace ultra::live {

namespace {

int failures = 0;

void expect(bool ok, const char* what) {
    if (ok) return;
    ++failures;
    std::cerr << "self-test failed: " << what << "\n";
}

bool refused(const std::vector<std::string>& args) {
    std::string error;
    return !planOf(args, error) && !error.empty();
}

// A file run's decisions (keepRunning, fileDelivered) along a transfer's events: Connected at
// 10 s, --seconds out at 120 s, FileSent at 165 s (Codex on 0ae46f10).
void runs() {
    Progress sender{.sends = true};
    expect(keepRunning(sender, false), "a sender waits for its call");
    expect(!keepRunning(sender, true), "a sender never connected ends at --seconds");
    sender.connected = true;
    expect(keepRunning(sender, true), "a connected sender outlives --seconds");
    expect(!fileDelivered(sender), "no FileSent, not delivered");
    sender.sent = true;
    expect(!keepRunning(sender, false), "a sender ends at FileSent");
    expect(fileDelivered(sender), "FileSent is delivered");
    const Progress failed{.sends = true, .connected = true, .failed = true};
    expect(!keepRunning(failed, false), "a sender ends at TransferFailed");
    expect(!fileDelivered(failed), "TransferFailed is not delivered");
    const Progress unanswered{.sends = true, .failed = true};
    expect(!keepRunning(unanswered, false) && !fileDelivered(unanswered),
           "a sender ends, undelivered, at CallFailed");
    Progress receiver{.saves = true, .connected = true};
    expect(keepRunning(receiver, true), "a connected receiver outlives --seconds");
    receiver.connected = false;
    expect(!keepRunning(receiver, true), "a receiver with no call ends at --seconds");
    expect(fileDelivered(receiver), "a receiver's run has nothing to deliver");
    const Progress listener{.connected = true};
    expect(!keepRunning(listener, true), "a run without a file ends at --seconds");
    expect(savedPathOf("f.bin", 1) == "f.bin" && savedPathOf("f.bin", 2) == "f.bin.2",
           "each received file its own path");
}

// probeSave's removals, recorded; the `failing`-th (from 1) refused, leaving its file.
std::vector<std::string> removals;
std::size_t failing = 0;

bool recordedRemove(const std::string& path) {
    removals.push_back(path);
    return removals.size() != failing && removeFile(path);
}

// The --save-file check in the test's directory (Codex on 18ee4e2b): it never makes a file at the
// path itself, removes both of its own files, each checked, and refuses the plan, naming it, when
// one stays; the directory is as it was after every outcome.
void probes(const std::filesystem::path& dir) {
    namespace fs = std::filesystem;
    const std::string saved = (dir / "probed.bin").string();
    const auto count = [&dir] {
        return static_cast<std::size_t>(std::distance(fs::directory_iterator(dir), {}));
    };
    const std::size_t before = count();
    std::string error;
    removals.clear();
    failing = 0;
    const bool passed = probeSave(saved, error, recordedRemove);
    expect(passed, "the check passes in a writable directory");
    expect(
        removals.size() == 2 && removals[0] != saved && removals[1] != saved && !fs::exists(saved),
        "the check makes and removes two files of its own, never the path");
    expect(count() == before, "the check leaves the directory as it was");
    // A directory where the check cannot make and link its files has failed above; the injected
    // removal failures need both files (Codex on c742461c: never index a missing record).
    if (!passed || removals.size() != 2) return;
    for (const std::size_t stuck : {std::size_t{1}, std::size_t{2}}) {
        removals.clear();
        failing = stuck;
        error.clear();
        const bool refused = !probeSave(saved, error, recordedRemove);
        expect(refused && removals.size() == 2, "a removal that fails refuses, both attempted");
        if (removals.size() != 2) continue;
        expect(error.find(removals[stuck - 1]) != std::string::npos, "the leftover is named");
        std::error_code failed;
        fs::remove(removals[stuck - 1], failed);
        expect(count() == before && !fs::exists(saved), "only the named file was left");
    }
    failing = 0;
}

// A dangling symbolic link at PATH or PATH.part is taken (Codex on c742461c): refused before any
// device opens, the link unchanged, its target never made. Where links cannot be made (Windows
// without the privilege) there is nothing to check.
void danglingLinks(const std::filesystem::path& dir) {
    namespace fs = std::filesystem;
    const fs::path saved = dir / "linked.bin";
    const fs::path target = dir / "nowhere.bin";
    for (const fs::path& link : {saved, fs::path(saved.string() + ".part")}) {
        std::error_code failed;
        fs::create_symlink(target, link, failed);
        if (failed) return;
        std::string error;
        expect(!probeSave(saved.string(), error) && !error.empty(), "a dangling link is refused");
        expect(fs::is_symlink(fs::symlink_status(link)) && !fs::exists(target),
               "the link is unchanged and its target never made");
        fs::remove(link, failed);
    }
}

// Received files (saveReceived) in the test's directory: never over a file, nor over a staging
// file another left (Codex on 91f5e87c).
void saves(const std::filesystem::path& dir) {
    namespace fs = std::filesystem;
    std::error_code failed;
    const std::string saved = (dir / "saved.bin").string();
    const std::string nowhere = (dir / "no_such_dir" / "saved.bin").string();
    const auto bytes_of = [](const std::string& path) {
        std::ifstream in(path, std::ios::binary);
        return std::vector<std::uint8_t>(std::istreambuf_iterator<char>(in), {});
    };
    const std::vector<std::uint8_t> first{0x00, 0xFF, 0x0A};
    const std::vector<std::uint8_t> second{0x0D, 0x0A, 0x00, 0x80};
    const std::vector<std::uint8_t> sentinel{'k', 'e', 'e', 'p'};
    const auto seed = [&](const std::string& path) {
        std::ofstream(path, std::ios::binary)
            .write(reinterpret_cast<const char*>(sentinel.data()),
                   static_cast<std::streamsize>(sentinel.size()));
    };
    seed(saved + ".part");
    expect(refused({"--me", "W1AW", "--take-calls", "1", "--save-file", saved}),
           "--save-file refused over another's staging file");
    expect(saveReceived(saved, first) == SaveResult::NotWritten && !fs::exists(saved),
           "a receipt refused over another's staging file");
    expect(bytes_of(saved + ".part") == sentinel, "another's staging file survives both");
    fs::remove(saved + ".part", failed);
    seed(savedPathOf(saved, 2) + ".part");
    expect(saveReceived(savedPathOf(saved, 2), second) == SaveResult::NotWritten &&
               bytes_of(savedPathOf(saved, 2) + ".part") == sentinel,
           "a numbered receipt refused over another's staging file, which survives");
    fs::remove(savedPathOf(saved, 2) + ".part", failed);
    fs::create_directory(saved + ".part", failed);
    expect(
        saveReceived(saved, first) == SaveResult::NotWritten && fs::is_directory(saved + ".part"),
        "a directory at the staging name survives");
    fs::remove(saved + ".part", failed);
    expect(saveReceived(saved, first) == SaveResult::Saved && !fs::exists(saved + ".part"),
           "a received file saved, its staging file gone");
    // Published only where nothing is: a file at the path (as one made while this one was
    // written) is never replaced, and this one is kept staged, whole.
    expect(saveReceived(saved, second) == SaveResult::KeptStaged, "never over a file");
    expect(bytes_of(saved) == first && bytes_of(saved + ".part") == second,
           "the first intact, the second kept whole at .part");
    fs::remove(saved + ".part", failed);
    expect(saveReceived(savedPathOf(saved, 2), second) == SaveResult::Saved &&
               bytes_of(savedPathOf(saved, 2)) == second,
           "the second at its own path, binary bytes as received");
    expect(saveReceived(nowhere, first) == SaveResult::NotWritten && !fs::exists(nowhere) &&
               !fs::exists(nowhere + ".part"),
           "an unwritable path leaves nothing");
}

// --send-file and --save-file, in a directory of the test's own (Codex on 0ae46f10: never on
// shared names), removed with all it holds.
void files() {
    namespace fs = std::filesystem;
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const fs::path dir =
        fs::temp_directory_path() / ("station_live_self_test_" + std::to_string(stamp));
    std::error_code failed;
    if (!fs::create_directory(dir, failed)) {
        expect(false, "a directory of the test's own");
        return;
    }
    const std::string sent = (dir / "sent.bin").string();
    const std::string empty = (dir / "empty.bin").string();
    const std::string saved = (dir / "saved.bin").string();
    const std::string nowhere = (dir / "no_such_dir" / "saved.bin").string();
    std::ofstream(sent, std::ios::binary) << "four";
    {
        const std::ofstream make_empty(empty, std::ios::binary);
    }
    std::string error;
    const auto sender = planOf({"--me", "VE2ABC", "--call", "W1AW", "--send-file", sent}, error);
    expect(sender && sender->file && sender->file->size() == 4, "--send-file reads the file");
    expect(refused({"--me", "VE2ABC", "--send-file", sent}), "--send-file without --call");
    expect(refused({"--me", "VE2ABC", "--call", "W1AW", "--send-file", nowhere}),
           "--send-file of a missing file");
    expect(refused({"--me", "VE2ABC", "--call", "W1AW", "--send-file", empty}),
           "--send-file of an empty file");
    const auto saver = planOf({"--me", "W1AW", "--take-calls", "1", "--save-file", saved}, error);
    expect(saver && saver->save_path == saved, "--save-file with --take-calls 1");
    expect(refused({"--me", "W1AW", "--save-file", saved}), "--save-file without --take-calls 1");
    expect(refused({"--me", "W1AW", "--take-calls", "1", "--save-file", nowhere}),
           "--save-file to an unwritable path");
    expect(refused({"--me", "W1AW", "--take-calls", "1", "--save-file", sent}),
           "--save-file over an existing file");
    expect(!fs::exists(saved) && !fs::exists(saved + ".part"), "the probe leaves nothing behind");
    saves(dir);
    probes(dir);
    danglingLinks(dir);
    fs::remove_all(dir, failed);
}

}  // namespace

int selfTest() {
    failures = 0;
    std::string error;
    const auto quiet = planOf({"--me", "VE2ABC"}, error);
    expect(quiet && !quiet->settings.take_calls, "answering is off unless asked for");
    const auto answering = planOf({"--me", "VE2ABC", "--take-calls", "1"}, error);
    expect(answering && answering->settings.take_calls, "--take-calls 1 answers");
    expect(refused({"--me", "VE2ABC", "--take-call", "0"}), "a misspelt option");
    expect(refused({"--me", "VE2ABC", "--playbak", "USB"}), "an unknown output option");
    expect(refused({"--me", "VE2ABC", "--take-calls", "yes"}), "--take-calls not 0 or 1");
    expect(refused({"--me", "VE2ABC", "--capture"}), "an option with no value");
    expect(refused({"--me", "VE2ABC", "--seconds", "5", "--seconds", "6"}), "an option twice");
    expect(refused({"--call", "W1AW"}), "no --me");
    expect(refused({"--me", "VE2ABC", "--vox-attack-ms", "-20"}), "a negative VOX attack");
    expect(refused({"--me", "VE2ABC", "--vox-hang-ms", "2540", "--rx-recovery-ms", "20"}),
           "a deaf-after past 2550 ms");
    expect(planOf({"--me", "VE2ABC", "--vox-hang-ms", "2530", "--rx-recovery-ms", "20"}, error)
               .has_value(),
           "a deaf-after of 2550 ms");
    // 2530.03125 + 19.96875 = 2550 ms, but 121441.5 and 958.5 samples each round up: one over.
    expect(
        refused({"--me", "VE2ABC", "--vox-hang-ms", "2530.03125", "--rx-recovery-ms", "19.96875"}),
        "a deaf-after past 2550 ms once rounded to samples");
    expect(refused({"--me", "VE2ABC", "--input-latency-ms", "nan"}), "a non-finite latency");
    expect(refused({"--me", "VE2ABC", "--seconds", " 5"}), "a number with a leading space");
    expect(refused({"--me", "VE2ABC", "--seconds", "5s"}), "a number with a unit");
    expect(refused({"--me", "VE2ABC", "--input-latency-ms", "900", "--output-latency-ms", "900"}),
           "latencies past the answer envelope");
    expect(refused({"--me", "VE2ABC", "--peak", "1.5"}), "a peak above full scale");
    runs();
    files();
    std::cout << (failures == 0 ? "self-test passed\n" : "self-test FAILED\n");
    return failures;
}

}  // namespace ultra::live
