#include "link/arq.hpp"

#include <algorithm>
#include <cassert>
#include <utility>

namespace ultra::link {

namespace {

constexpr std::uint8_t kGroupMask = 0x3F;  // the ACK's group: a seq's low 6 bits

std::uint16_t offset(std::uint16_t seq, std::uint16_t from) {
    return static_cast<std::uint16_t>(seq - from);
}

}  // namespace

ArqSender::ArqSender(std::size_t window) : window_(window) {
    assert(window >= 1 && window <= kMaxWindow);
}

void ArqSender::setWindow(std::size_t window) {
    assert(window >= 1 && window <= kMaxWindow);
    window_ = window;
}

std::uint16_t ArqSender::push(std::vector<std::uint8_t> payload) {
    frames_.push_back(Frame{.payload = std::move(payload)});
    return static_cast<std::uint16_t>(base_ + frames_.size() - 1);
}

void ArqSender::freshSends() {
    // Only the sent span holds sends (at most kMaxWindow frames, kept through a window shrink):
    // never the whole queued file (Codex on #123).
    for (std::size_t i = 0; i < sent_; ++i)
        frames_[i].sends = 0;
}

std::vector<std::uint16_t> ArqSender::nextBurst() {
    std::vector<std::uint16_t> burst;
    if (failed_ || awaiting_) return burst;  // one burst at a time: no send charged while it waits
    const std::size_t reach = std::min(window_, frames_.size());
    for (std::size_t i = 0; i < reach; ++i) {
        if (frames_[i].acked) continue;
        if (frames_[i].sends >= kMaxSends) {
            failed_ = true;
            return {};
        }
        burst.push_back(static_cast<std::uint16_t>(base_ + i));
    }
    for (const std::uint16_t seq : burst) {
        const std::size_t at = offset(seq, base_);
        ++frames_[at].sends;
        sent_ = std::max(sent_, at + 1);
    }
    for (std::size_t i = 0; !burst.empty() && burst.size() < window_; ++i)
        burst.push_back(burst[i]);  // the leftover slots repeat the frames due, oldest first
    awaiting_ = !burst.empty();
    return burst;
}

bool ArqSender::onAck(const wire::AckWord& word) {
    if (!awaiting_ || word.type != wire::AckType::Ack || word.move_epoch != epoch_) return false;
    // The receiver's next lies in base_ .. base_ + sent_, a span of at most kMaxWindow: one
    // candidate for the group (sent_ keeps its reach when the window shrinks).
    const auto lead = static_cast<std::size_t>((word.group - base_) & kGroupMask);
    if (lead > sent_) return false;
    // Bit 0 is the expected seq, never held; bits past the sent span name frames never sent.
    const std::size_t room = sent_ - lead;
    const std::uint32_t allowed = room >= kMaxWindow ? 0xFFFFU : (1U << room) - 1U;
    if ((word.frame_mask & 1U) != 0 || (word.frame_mask & ~allowed & 0xFFFEU) != 0) return false;
    bool progress = false;
    const auto acknowledge = [&](Frame& frame) {
        progress = progress || !frame.acked;
        frame.acked = true;
    };
    for (std::size_t i = 0; i < lead; ++i)
        acknowledge(frames_[i]);
    for (std::size_t bit = 1; bit < kMaxWindow; ++bit)
        if ((word.frame_mask >> bit) & 1U) acknowledge(frames_[lead + bit]);
    retireFront();
    awaiting_ = false;
    missed_acks_ = 0;
    answered(progress);
    return true;
}

void ArqSender::onNoAck() {
    if (!awaiting_) return;
    awaiting_ = false;
    ++missed_acks_;
    answered(false);
}

void ArqSender::answered(bool progress) {
    without_progress_ = progress ? 0 : without_progress_ + 1;
    if (without_progress_ >= kMaxBurstsWithoutProgress) failed_ = true;
}

const std::vector<std::uint8_t>& ArqSender::payload(std::uint16_t seq) const {
    return frame(seq).payload;
}

const ArqSender::Frame& ArqSender::frame(std::uint16_t seq) const {
    const std::uint16_t i = offset(seq, base_);
    assert(i < frames_.size());
    return frames_[i];
}

void ArqSender::retireFront() {
    while (!frames_.empty() && frames_.front().acked) {
        frames_.pop_front();
        ++base_;
        if (sent_ > 0) --sent_;
    }
}

bool ArqReceiver::receive(std::uint16_t seq, std::span<const std::uint8_t> payload) {
    const std::uint16_t ahead = offset(seq, next_);
    const std::size_t slot = seq % kMaxWindow;
    if (ahead >= kMaxWindow || present_[slot]) return false;
    held_[slot].assign(payload.begin(), payload.end());
    present_[slot] = true;
    while (present_[next_ % kMaxWindow]) {
        const std::size_t head = next_ % kMaxWindow;
        delivered_.push_back(std::move(held_[head]));
        held_[head].clear();
        present_[head] = false;
        ++next_;
    }
    return true;
}

wire::AckWord ArqReceiver::ack(RungCode rung, wire::DriveAdvice drive) const {
    std::uint16_t mask = 0;
    for (std::size_t bit = 1; bit < kMaxWindow; ++bit)
        if (present_[(next_ + bit) % kMaxWindow])
            mask = static_cast<std::uint16_t>(mask | (1U << bit));
    return wire::AckWord{.type = wire::AckType::Ack,
                         .group = static_cast<std::uint8_t>(next_ & kGroupMask),
                         .frame_mask = mask,
                         .rung = rung,
                         .drive = drive,
                         .move_epoch = epoch_};
}

std::vector<std::vector<std::uint8_t>> ArqReceiver::takeDelivered() {
    return std::exchange(delivered_, {});
}

}  // namespace ultra::link
