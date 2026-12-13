#pragma once

// station_live's command line, read and checked before any device is touched: a malformed or
// misspelt option must never leave a station answering calls, and every timing must fit the wire
// and the protocol's answer envelope.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "audio/sound_card.hpp"
#include "engine/station_core.hpp"

namespace ultra::live {

struct Plan {
    bool list = false;
    bool self_test = false;
    engine::StationSettings settings;  // Threads, VOX
    std::optional<wire::Callsign> call;
    audio::SoundCardConfig card;
    double seconds = 120.0;
    // --send-file (with --call): the file's bytes, read before any device opens; sent once the
    // call connects, and the caller hangs up at its FileSent or TransferFailed.
    std::optional<std::vector<std::uint8_t>> file;
    // --save-file (with --take-calls 1): where a received file's bytes go, checked writable first.
    std::optional<std::string> save_path;
};

// A file run's progress, as its events tell it (main.cpp's Watch).
struct Progress {
    bool sends = false;      // --send-file
    bool saves = false;      // --save-file
    bool connected = false;  // a call is up
    bool sent = false;       // FileSent
    bool failed = false;     // the sender's TransferFailed or CallFailed
};

// Whether the run goes on, `past_seconds` once --seconds has run out. A sender ends at its
// transfer's end (FileSent, TransferFailed, CallFailed). --seconds bounds the wait for a call; a
// connected call of a file run outlives it (Codex on 0ae46f10: a 1 KB file at ~50 bps takes longer
// than the default 120 s), bounded by the engine instead: nothing from the peer for 180 s ends the
// call (kLinkLostSamples).
bool keepRunning(const Progress& progress, bool past_seconds);

// A sender's run succeeds only on FileSent (its file acknowledged whole by the peer's link, not a
// proof of the peer's disk write); any other run as before, on the card and the drain alone.
bool fileDelivered(const Progress& progress);

// The n-th received file's path (n from 1): the first at `path`, later ones at path.n. A receipt
// never overwrites: an existing path is refused before any device opens, and a later one that
// exists at its turn is not written.
std::string savedPathOf(const std::string& path, int n);

// Removes a file a check made; false if it is still there (the self-test's seam).
using RemoveFile = bool (*)(const std::string& path);
bool removeFile(const std::string& path);

// --save-file's check before any device opens (Codex on 0ae46f10, 91f5e87c, 18ee4e2b): refused if
// `path` or path.part exists, or its directory cannot make a new file and hard-link it the way a
// receipt will. The check's own two files have private names, never `path` (nothing appears there
// before a whole file does); each is removed and checked on its own, and one that stays refuses
// the plan, named, rather than blocking the receipt later.
bool probeSave(const std::string& path, std::string& error, RemoveFile remove = removeFile);

// Writes a received file at `path`, never over a file: created new at path.part (refused if
// anything is there, and then nothing is touched), written whole, closed, then hard-linked to
// `path`, which fails if anything is there, in the one step that would make it; the staging file
// removed after. KeptStaged: written whole but not published (a file reached `path` meanwhile),
// left at path.part rather than lost. NotWritten: nothing of it remains.
enum class SaveResult : std::uint8_t { Saved, KeptStaged, NotWritten };
SaveResult saveReceived(const std::string& path, const std::vector<std::uint8_t>& bytes);

// The largest file --send-file takes: 1 MiB, hours on the air at any rung (the wire's own bound is
// 4 GiB, the file stream's 32-bit length); a larger one is a wrong path, not a test.
inline constexpr std::size_t kMaxSendBytes = std::size_t{1} << 20U;

// The plan, or none and `error`.
std::optional<Plan> planOf(const std::vector<std::string>& args, std::string& error);

// The checks of planOf; failures to stderr. Returns how many failed.
int selfTest();

}  // namespace ultra::live
