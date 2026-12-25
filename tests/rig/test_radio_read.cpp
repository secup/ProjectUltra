// The radio that is only read by CAT: keyed by something else, or not at all by one who listens.

#include <memory>
#include <optional>
#include <string>

#include "check.hpp"
#include "rig/fake_rigctld.hpp"
#include "rig/opened_radio.hpp"
#include "rig/radio.hpp"

namespace ultra::rig {

namespace {

// Read, lost, reached again and closed.
void readsWithoutAKeyCommand(RadioKeying keying) {
    FakeRigctld rigctld;
    std::string error;
    std::optional<OpenedRadio> opened = Radio::openToRead(rigctldAt(rigctld.port(), keying), error);
    CHECK(opened.has_value());
    if (!opened) return;
    const auto rest_until = [&opened](const auto& holds) {
        return until([&] {
            opened->keying->rest();
            return holds();
        });
    };
    const Radio& radio = *opened->radio;
    CHECK(radio.state().frequency_hz == 7'074'000);
    rigctld.hz = 14'105'000;
    CHECK(rest_until([&] { return radio.state().frequency_hz == 14'105'000; }));
    CHECK(opened->keying->set(true) && opened->keying->set(false));
    rigctld.silent = true;
    CHECK(rest_until([&] { return !radio.state().connected; }));
    rigctld.silent = false;
    CHECK(rest_until([&] { return radio.state().connected; }));
    const int reads = rigctld.ptt_reads;
    CHECK(rest_until([&] { return rigctld.ptt_reads > reads + 1; }));
    opened.reset();
    CHECK(rigctld.openings == 2 && rigctld.key_commands == 0 && !rigctld.keyed);
}

}  // namespace

// Beside VOX, or a key line on another port, CAT only asks, and its loss is not the keying's.
ULTRA_TEST(aRadioKeyedElsewhereIsOnlyRead) {
    auto rigctld = std::make_unique<FakeRigctld>();
    const Opened net(rigctldAt(rigctld->port(), RadioKeying::Elsewhere), RadioUse::Soon);
    CHECK(static_cast<bool>(net));
    if (!net) return;
    CHECK(net.radio().state().frequency_hz == 7'074'000);
    CHECK(net.keying().set(true) && net.keying().set(false) && rigctld->key_commands == 0);
    rigctld.reset();
    CHECK(net.radio().refresh());
    net.keying().rest();
    CHECK(!net.radio().state().connected && !net.radio().state().error.empty());
    CHECK(net.keying().set(true) && net.keying().set(false));
}

// For one who only listens, whatever keys the radio: not even the release goes out, which every
// other opening sends, nor when the connection is made anew.
ULTRA_TEST(aRadioOpenedToReadIsNeverSentAKeyCommand) {
    readsWithoutAKeyCommand(RadioKeying::Cat);
    readsWithoutAKeyCommand(RadioKeying::Elsewhere);
}

}  // namespace ultra::rig
