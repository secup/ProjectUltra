// Waveform agreement state (protocol/waveform_agreement.hpp), slice 3 of
// docs/LINK_STATE_MACHINE_DESIGN_2026_11_24.md: the transitions and the invariants the loose
// fields they replaced could not enforce.
#include "protocol/waveform_agreement.hpp"

#include <iostream>

using namespace ultra;
using namespace ultra::protocol;

namespace {
int failures = 0;
int checks = 0;
#define CHECK(cond, msg)                          \
    do {                                          \
        ++checks;                                 \
        if (!(cond)) {                            \
            ++failures;                           \
            std::cout << "FAIL: " << msg << "\n"; \
        }                                         \
    } while (0)

void sender_probation_remembers_the_rung_it_left() {
    CrossingProbation p;
    CHECK(!p.active() && !p.sender(), "starts with no crossing on probation");
    p.beginSender(Modulation::DQPSK);
    CHECK(p.active() && p.sender() && p.returnMod() == Modulation::DQPSK,
          "a sender probation remembers the rung it left");
}

void ending_clears_what_belongs_to_the_crossing() {
    CrossingProbation p;
    p.beginSender(Modulation::DQPSK);
    p.markLaunchAck(7, 0x00F0);
    CHECK(p.launchAckValid() && p.launchAckSeq() == 7 && p.launchAckMask() == 0x00F0,
          "the launching ACK is recorded");
    p.end();
    CHECK(!p.active() && !p.launchAckValid(), "ending clears the side and the launch ACK");
    CHECK(p.returnMod() == Modulation::DQPSK, "the rung left is kept after the probation ends");
    p.reset();
    CHECK(p.launchAckSeq() == 0 && p.launchAckMask() == 0, "a session reset clears the launch identity");
}

void rx_command_transitions() {
    RxCrossingCommand c;
    c.stampPending(13);
    CHECK(c.pending() && c.word() == 13 && !c.upCommanded(), "a pending command carries its word");
    c.clearPending();
    CHECK(!c.pending() && c.word() == 0, "applied or withdrawn: nothing pending");
    c.setWord(5);
    c.markUpCommanded();
    CHECK(c.upCommanded() && !c.pending() && c.word() == 5,
          "a dual-listen up-command rides the ACKs without being pending");
    c.clearPending();
    CHECK(c.upCommanded(), "clearing the pending command leaves the up-command flag");
    c.reset();
    CHECK(!c.upCommanded() && !c.pending() && c.word() == 0, "a reset clears everything");
}
}  // namespace

int main() {
    sender_probation_remembers_the_rung_it_left();
    ending_clears_what_belongs_to_the_crossing();
    rx_command_transitions();
    if (failures) {
        std::cout << "WaveformAgreement: " << failures << "/" << checks << " failed\n";
        return 1;
    }
    std::cout << "WaveformAgreement: " << checks << "/" << checks << " passed\n";
    return 0;
}
