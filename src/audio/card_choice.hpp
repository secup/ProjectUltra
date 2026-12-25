#pragma once

// Which of the system's sound devices a card opens (docs/design/audio.md, sound_card.hpp): by the
// name the operator gave, or the system's default. No device is touched here.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace ultra::audio {

// The one of `names` equal to `name`; none, and `error`, when no name or several are (two devices
// may share a name). What SoundCard::open goes by.
std::optional<std::size_t> cardDeviceNamed(std::span<const std::string> names,
                                           const std::string& name, std::string& error);

// Which of `names` the operator meant by `wanted` (not empty), as typed: the one name equal to it,
// else the one name holding it; none, and `error` naming the candidates, when no name or several
// do. A typed name is resolved once, before it is kept: the part that names one device today may
// name another once a card is unplugged.
std::optional<std::size_t> pickCardDevice(std::span<const std::string> names,
                                          const std::string& wanted, std::string& error);

// How a direction the operator did not name opens (SoundCard::open): by an id - the backend's
// default by id (`resolved_id`, listed or not), else the enumerator's lone flag (`lone_flag`) -;
// else with no id, the backend's default at open, where nothing then moves it
// (`null_follows_default` false: WASAPI with its routing off, ALSA); else refused, where a null id
// would follow the system default afterwards (CoreAudio tracks the whole duplex device if either
// id is null; PulseAudio moves an unpinned stream): the operator names the device.
enum class DefaultOpen : std::uint8_t { ById, BackendDefault, Refused };
DefaultOpen defaultOpen(bool resolved_id, bool lone_flag, bool null_follows_default);

// The backend's answer for a direction's default: whether it named one by id (`named`; ALSA names
// none, and a direction the operator named is never asked) and, if so, where it is listed (`at`;
// none when the list, taken before the question, lacks it: a device changed in between), and
// whether the enumerator's flags speak for this direction at all (`flags_trusted`; CoreAudio's do
// not: one record serves both directions of a duplex device, so its output default arrives flagged
// as an input too, miniaudio 34852-34880).
struct ResolvedDefault {
    bool named = false;
    std::optional<std::size_t> at;
    bool flags_trusted = true;
};

// Which listed device is a direction's default: the one the backend named, if listed; else, when
// the backend named none, the one the enumerator flags if it flags one alone and its flags are
// trusted. Nothing when it is unlisted, ambiguous or unknown (never a stale flag against a newer
// answer). It orders the listing; the device opens as defaultOpen says.
std::optional<std::size_t> soleDefault(const std::vector<bool>& flagged,
                                       const ResolvedDefault& resolved);

}  // namespace ultra::audio
