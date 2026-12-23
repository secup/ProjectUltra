#include "transfer_sweep/sent_path.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <string>

#include "base/rung.hpp"
#include "link/turns.hpp"
#include "wire/ack_word.hpp"
#include "wire/field_widths.hpp"

namespace ultra::sweep {
namespace {

using engine::CallTrace;
using engine::TraceDisposition;
using engine::TraceKind;

// Only an applied word can command a move. An unusable answer may have a word
// (ARQ refused it) or none (wire refused it). Neither commands the sender.
enum class Action : std::uint8_t { Hold, Command, Recovery, End };

Action actionOf(const CallTrace& reply, RungCode sent) {
    const auto& word = reply.word;
    if (reply.word_set && word.rung != kNoRung && !rungOfCode(word.rung))
        throw std::runtime_error("unknown ACK rung");
    const bool ack = reply.word_set && word.type == wire::AckType::Ack;
    switch (reply.disposition) {
        case TraceDisposition::Applied:
            if (ack && word.rung != sent)
                return word.rung == kNoRung ? Action::Hold : Action::Command;
            break;
        case TraceDisposition::OwnRung:
            if (ack && word.rung == sent) return Action::Recovery;
            break;
        case TraceDisposition::Unusable:
            if (!reply.word_set || ack) return Action::Recovery;
            break;
        case TraceDisposition::Missed:
            if (!reply.word_set) return Action::Recovery;
            break;
        case TraceDisposition::Closed:
            if (reply.word_set && word.type == wire::AckType::Close) return Action::End;
            break;
        case TraceDisposition::Expired:
            return Action::End;
        case TraceDisposition::Pending:
        case TraceDisposition::Cancelled:
            if (!reply.word_set) return Action::End;
            break;
        case TraceDisposition::None:
            break;
    }
    throw std::runtime_error("ACK disposition disagrees with its word");
}

struct Turn {
    const CallTrace* burst = nullptr;
    const CallTrace* reply = nullptr;
    const CallTrace* move = nullptr;
    Action action = Action::End;
    // Turns in a row at this rung without a usable answer, before this one.
    int unheard_before = 0;

    int unheard() const { return action == Action::Recovery ? unheard_before + 1 : 0; }

    void record(const CallTrace& row) {
        if (!burst || burst->call != row.call || burst->turn != row.turn)
            throw std::runtime_error("sender evidence outside its DATA turn");
        if (row.kind == TraceKind::AckDisposition) {
            if (reply) throw std::runtime_error("duplicate ACK disposition");
            reply = &row;
            action = actionOf(row, burst->rung);
            return;
        }
        if (!reply || move || row.at != reply->at)
            throw std::runtime_error("unexpected sender recut");
        if (!explains(row) || !rungOfCode(row.requested) || row.epoch >= wire::kEpochs ||
            row.rung != (row.flag ? row.requested : burst->rung) ||
            (!row.flag && row.epoch != burst->epoch))
            throw std::runtime_error("recut disagrees with DATA and ACK");
        move = &row;
    }

    // Whether the replies allow the move's cause. The sender's own step down takes its unheard
    // turns in a row at the rung, on probation too (link.md, Timeouts and failure). Probation can
    // return the sender several rungs to the robust rung it left. A frame's spent sends step it
    // down one whatever the reply was: a command then in the word was refused.
    bool explains(const CallTrace& row) const {
        if (!row.cause) return false;
        switch (*row.cause) {
            case link::MoveCause::Command:
                return action == Action::Command && row.requested == reply->word.rung;
            case link::MoveCause::Unheard:
                return unheard() >= link::kUnheardTurnsToStepDown &&
                       row.requested.value < burst->rung.value;
            case link::MoveCause::SendsSpent:
                return action != Action::End && row.requested.value + 1 == burst->rung.value;
        }
        return false;
    }

    void check(const CallTrace* next) const {
        if (action == Action::Command && !move) throw std::runtime_error("missing commanded recut");
        // A timeout can leave the final window open. Even an accepted final move
        // tells us nothing about a transmission beyond the observed trace.
        if (!next) return;
        const CallTrace& result = move ? *move : *burst;
        if (action == Action::End || next->call != burst->call || next->turn != burst->turn + 1 ||
            next->rung != result.rung || next->epoch != result.epoch)
            throw std::runtime_error("DATA does not follow the preceding turn");
    }
};

}  // namespace

std::string sentPath(std::span<const CallTrace> sender) {
    Turn turn;
    std::string path;
    std::size_t count = 0;
    bool answered = false;
    for (const auto& row : sender) {
        if (row.kind == TraceKind::AckDisposition || row.kind == TraceKind::Recut) turn.record(row);
        answered = answered || (row.kind == TraceKind::AckDisposition && row.word_set);
        if (row.kind != TraceKind::DataKeyDown) continue;
        if (!rungOfCode(row.rung) || !row.call || !row.turn || row.epoch >= wire::kEpochs)
            throw std::runtime_error("invalid DATA identity");
        // A first burst nobody answered gives way to the full Connect's setup, a new call.
        const bool renewed = turn.burst && row.call != turn.burst->call;
        if (renewed && (answered || row.turn != turn.burst->turn + 1))
            throw std::runtime_error("DATA of another call");
        if (turn.burst && !renewed) turn.check(&row);
        if (renewed || (turn.burst && row.rung != turn.burst->rung)) {
            path += std::to_string(count);
            path += renewed                                        ? " connect "
                    : turn.move->cause == link::MoveCause::Command ? " command "
                                                                   : " local ";
            count = 0;
        }
        if (!count) path += std::to_string(row.rung.value) + "x";
        ++count;
        // An accepted move starts the count again, and so does a new call.
        const bool stayed = turn.burst && !renewed && !(turn.move && turn.move->flag);
        turn = Turn{.burst = &row, .unheard_before = stayed ? turn.unheard() : 0};
    }
    turn.check(nullptr);
    if (count) path += std::to_string(count);
    return path;
}

}  // namespace ultra::sweep
