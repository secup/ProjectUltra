#include "link/arq.hpp"

#include <algorithm>
#include <cassert>
#include <utility>

#include "wire/data_frame.hpp"

namespace ultra::link {

namespace {

constexpr std::uint8_t kGroupMask = 0x3F;  // the ACK's group: a seq's low 6 bits

std::uint16_t offset(std::uint16_t seq, std::uint16_t from) {
    return static_cast<std::uint16_t>(seq - from);
}

// The unacknowledged bytes as contiguous intervals, in seq order: adjacent pieces of one interval
// joined, two holes never (a frame carries one interval, docs/design/wire.md).
std::vector<StreamPiece> intervalsOf(const std::vector<const StreamPiece*>& pieces) {
    std::vector<StreamPiece> runs;
    for (const StreamPiece* piece : pieces) {
        if (!runs.empty() && runs.back().offset + runs.back().bytes.size() == piece->offset) {
            runs.back().bytes.insert(runs.back().bytes.end(), piece->bytes.begin(),
                                     piece->bytes.end());
            continue;
        }
        runs.push_back(*piece);
    }
    return runs;
}

}  // namespace

ArqSender::ArqSender(std::size_t window) : window_(window) {
    assert(window >= 1 && window <= kMaxWindow);
}

void ArqSender::setWindow(std::size_t window) {
    assert(window >= 1 && window <= kMaxWindow);
    window_ = window;
}

std::uint16_t ArqSender::push(StreamPiece piece) {
    frames_.push_back(Frame{.piece = std::move(piece)});
    return static_cast<std::uint16_t>(base_ + frames_.size() - 1);
}

void ArqSender::freshSends() {
    // Only the sent span holds sends (at most kMaxSpan frames, kept through a window shrink): never
    // the whole queued file.
    for (std::size_t i = 0; i < sent_; ++i)
        frames_[i].sends = 0;
}

bool ArqSender::recut(std::size_t capacity, std::size_t window) {
    assert(capacity > 0 && window >= 1 && window <= kMaxWindow);
    if (awaiting_) return false;
    std::vector<const StreamPiece*> unacknowledged;
    for (const Frame& frame : frames_)
        if (!frame.acked && !frame.abandoned) unacknowledged.push_back(&frame.piece);
    if (unacknowledged.empty()) {
        window_ = window;
        return true;
    }
    if (open_.size() >= kMaxOpenEpochs || sent_ >= kMaxSpan) return false;
    const std::vector<StreamPiece> runs = intervalsOf(unacknowledged);
    // Unsent frames go (their seqs never reached the air); sent ones stay, abandoned unless
    // acknowledged, until an ACK passes them.
    frames_.resize(sent_);
    for (Frame& frame : frames_)
        frame.abandoned = !frame.acked;
    open_.push_back(Epoch{.id = static_cast<std::uint8_t>((open_.back().id + 1) % wire::kEpochs),
                          .first = static_cast<std::uint16_t>(base_ + sent_)});
    for (const StreamPiece& run : runs)
        for (StreamPiece& piece : cutRun(run.offset, run.bytes, capacity))
            frames_.push_back(Frame{.piece = std::move(piece)});
    window_ = window;
    return true;
}

std::size_t ArqSender::firstOwed() const {
    const auto first = std::ranges::find_if(frames_, &Frame::owed);
    return static_cast<std::size_t>(first - frames_.begin());
}

std::optional<std::size_t> ArqSender::tailDue() const {
    const std::size_t first = firstOwed();
    if (first == frames_.size() ||
        std::min(first + kReachBursts * window_, kMaxSpan) < frames_.size())
        return std::nullopt;
    const auto owed = static_cast<std::size_t>(std::ranges::count_if(frames_, &Frame::owed));
    return owed <= window_ ? std::optional<std::size_t>(owed) : std::nullopt;
}

bool ArqSender::owes(std::uint16_t seq) const {
    const std::size_t at = offset(seq, base_);
    // An unsent piece one sequence wrap ahead can share a retired frame's number.
    return at < sent_ && frames_[at].owed();
}

bool ArqSender::unreported(std::uint16_t seq) const {
    return owes(seq) && frame(seq).unreported;
}

std::vector<std::uint16_t> ArqSender::due() const {
    // The reach runs from the oldest frame still owed: abandoned ones are never sent again.
    const std::size_t end =
        std::min({firstOwed() + kReachBursts * window_, frames_.size(), kMaxSpan});
    std::vector<std::uint16_t> seqs;
    for (const bool unreported : {false, true})
        for (std::size_t i = 0; i < end && seqs.size() < window_; ++i)
            if (frames_[i].owed() && frames_[i].unreported == unreported)
                seqs.push_back(static_cast<std::uint16_t>(base_ + i));
    return seqs;
}

bool ArqSender::sendsSpent() const {
    return std::ranges::any_of(due(),
                               [this](std::uint16_t seq) { return frame(seq).sends >= kMaxSends; });
}

std::vector<std::uint16_t> ArqSender::nextBurst(std::size_t slots) {
    assert(slots >= 1 && slots <= window_);
    if (failed_ || awaiting_) return {};  // one burst at a time: no send charged while it waits
    if (sendsSpent()) {
        failed_ = true;
        return {};
    }
    std::vector<std::uint16_t> burst = due();
    if (burst.size() > slots) burst.resize(slots);  // the opening: the oldest due
    for (const std::uint16_t seq : burst) {
        const std::size_t at = offset(seq, base_);
        ++frames_[at].sends;
        sent_ = std::max(sent_, at + 1);
    }
    assert(sent_ <= kMaxSpan);
    for (std::size_t i = 0; !burst.empty() && burst.size() < slots; ++i)
        burst.push_back(burst[i]);  // the leftover slots repeat the frames due, oldest first
    awaiting_ = !burst.empty();
    return burst;
}

std::vector<std::uint16_t> ArqSender::unsent(std::size_t count) const {
    std::vector<std::uint16_t> seqs;
    for (std::size_t i = sent_; i < frames_.size() && seqs.size() < count; ++i)
        if (!frames_[i].abandoned) seqs.push_back(static_cast<std::uint16_t>(base_ + i));
    return seqs;
}

bool ArqSender::onAck(const wire::AckWord& word) {
    newly_acked_.clear();
    newly_released_.clear();
    if (!awaiting_ || word.type != wire::AckType::Ack) return false;
    // The ACK speaks for the epoch it names (link.md, An ACK is read in its own epoch): its next
    // is a legal next there, from the epoch's first seq (or the base, if later) up to one past
    // its last sent. The sender's span is under 64, so one candidate matches the group.
    std::size_t k = 0;
    while (k < open_.size() && open_[k].id != word.move_epoch)
        ++k;
    if (k == open_.size()) return false;
    // The oldest open epoch's first seq may lie below the base (retired); a later one's never
    // does (the base reaches it only by an ACK that closes the epochs before it).
    const std::size_t lo = k == 0 ? 0 : offset(open_[k].first, base_);
    const std::size_t hi = k + 1 < open_.size() ? offset(open_[k + 1].first, base_) : sent_;
    const std::size_t lead = lo + ((word.group - base_ - lo) & kGroupMask);
    if (lead > hi) return false;
    // Bit 0 is the expected seq, never held; bits past the epoch's last sent name frames it never
    // sent (or a later epoch's, which this one never holds).
    const std::size_t room = hi - lead;
    const std::uint32_t allowed = room >= kMaxWindow ? 0xFFFFU : (1U << room) - 1U;
    if ((word.frame_mask & 1U) != 0 || (word.frame_mask & ~allowed & 0xFFFEU) != 0) return false;
    bool progress = false;
    const auto acknowledge = [&](Frame& frame) {
        progress = progress || (!frame.acked && !frame.abandoned);
        if (!frame.acked) newly_acked_.push_back(frame.interval());
        frame.acked = true;
    };
    for (std::size_t i = lo; i < lead; ++i)
        acknowledge(frames_[i]);
    for (std::size_t bit = 1; bit < kMaxWindow; ++bit)
        if ((word.frame_mask >> bit) & 1U) acknowledge(frames_[lead + bit]);
    for (std::size_t i = lead; i < hi; ++i)
        frames_[i].unreported = i >= lead + kMaxWindow;
    // Only a later epoch named confirms it: the earlier ones close.
    open_.erase(open_.begin(), open_.begin() + static_cast<std::ptrdiff_t>(k));
    retireFront(lo);
    awaiting_ = false;
    missed_acks_ = 0;
    answered(progress);
    return true;
}

void ArqSender::onNoAck() {
    newly_acked_.clear();
    newly_released_.clear();
    if (!awaiting_) return;
    awaiting_ = false;
    ++missed_acks_;
    answered(false);
}

void ArqSender::answered(bool progress) {
    without_progress_ = progress ? 0 : without_progress_ + 1;
    if (without_progress_ >= kMaxBurstsWithoutProgress) failed_ = true;
}

const StreamPiece& ArqSender::piece(std::uint16_t seq) const {
    return frame(seq).piece;
}

std::uint32_t ArqSender::unwrapped(std::uint16_t seq) const {
    return retired_ + offset(seq, base_);
}

const ArqSender::Frame& ArqSender::frame(std::uint16_t seq) const {
    const std::uint16_t i = offset(seq, base_);
    assert(i < frames_.size());
    return frames_[i];
}

// Adoption drains held pieces from older epochs but retires their holes
// without a claim. In the current epoch a gap still holds every later piece.
void ArqSender::retireFront(std::size_t superseded) {
    while (!frames_.empty() && (superseded > 0 || frames_.front().acked)) {
        if (frames_.front().acked) newly_released_.push_back(frames_.front().interval());
        if (superseded > 0) --superseded;
        frames_.pop_front();
        ++base_;
        ++retired_;
        if (sent_ > 0) --sent_;
    }
}

bool ArqReceiver::receiveIn(std::uint8_t epoch, std::uint16_t seq, const StreamPiece& piece) {
    if (epoch == epoch_) return receive(seq, piece);
    if (epoch != staged_epoch_ || staged_.empty()) {
        staged_.clear();
        staged_epoch_ = epoch;
    }
    for (const Staged& kept : staged_)
        if (kept.seq == seq) return false;
    if (staged_.size() >= kMaxReach) return false;
    staged_.push_back(Staged{.seq = seq, .piece = piece});
    return true;
}

bool ArqReceiver::adopt(std::uint8_t epoch, std::uint16_t base_field, unsigned bits) {
    assert(bits >= 1 && bits <= 16);
    const std::uint32_t modulus = 1U << bits;
    if (epoch == epoch_) {  // a repeat: its base moves nothing
        origin_disputed_ = origin_disputed_ || ((base_field ^ origin_) & (modulus - 1U)) != 0;
        return false;
    }
    const std::uint32_t ahead = (base_field - next_) & (modulus - 1U);
    if (ahead > kMaxSpan) return false;
    const auto base = static_cast<std::uint16_t>(next_ + ahead);
    // Every seq below the base is abandoned: held frames among them give up their bytes (the
    // assembler places them by offset); none at or past the base can be held (the old epoch
    // never sent one there).
    for (std::size_t slot = 0; slot < kMaxReach; ++slot) {
        if (!present_[slot]) continue;
        delivered_.push_back(std::move(held_[slot]));
        held_[slot] = {};
        present_[slot] = false;
    }
    next_ = base;
    origin_ = base;
    origin_disputed_ = false;
    epoch_ = epoch;
    if (staged_epoch_ == epoch)
        for (const Staged& kept : staged_)
            (void)receive(kept.seq, kept.piece);
    staged_.clear();
    return true;
}

bool ArqReceiver::belongs(std::uint8_t epoch, std::uint16_t seq, std::uint8_t from_origin) {
    const bool far = from_origin == wire::kFarFromOrigin;
    if (!far) (void)adopt(epoch, offset(seq, from_origin), 16);
    if (epoch == epoch_) return from_origin == wire::fromOrigin(seq, origin_);
    // A later epoch starts at next or past it, and the sender's span bounds its newest seq.
    const std::uint16_t ahead = offset(seq, next_);
    return far && ahead >= wire::kFarFromOrigin && ahead < kMaxSpan;
}

bool ArqReceiver::receive(std::uint16_t seq, const StreamPiece& piece) {
    const std::uint16_t ahead = offset(seq, next_);
    const std::size_t slot = seq % kMaxReach;
    if (ahead >= kMaxReach || present_[slot]) return false;
    held_[slot] = piece;
    present_[slot] = true;
    accepted_.push_back({.epoch = epoch_,
                         .seq = seq,
                         .offset = piece.offset,
                         .length = static_cast<std::uint32_t>(piece.bytes.size())});
    while (present_[next_ % kMaxReach]) {
        const std::size_t head = next_ % kMaxReach;
        delivered_.push_back(std::move(held_[head]));
        held_[head] = {};
        present_[head] = false;
        ++next_;
    }
    return true;
}

wire::AckWord ArqReceiver::ack(RungCode rung, wire::DriveAdvice drive) const {
    std::uint16_t mask = 0;
    for (std::size_t bit = 1; bit < kMaxWindow; ++bit)
        if (present_[(next_ + bit) % kMaxReach])
            mask = static_cast<std::uint16_t>(mask | (1U << bit));
    return wire::AckWord{.type = wire::AckType::Ack,
                         .group = static_cast<std::uint8_t>(next_ & kGroupMask),
                         .frame_mask = mask,
                         .rung = rung,
                         .drive = drive,
                         .move_epoch = epoch_};
}

std::vector<StreamInterval> ArqReceiver::claimed() const {
    return heldWithin(kMaxWindow);
}

std::vector<StreamInterval> ArqReceiver::heldAhead() const {
    return heldWithin(kMaxReach);
}

std::vector<StreamInterval> ArqReceiver::heldWithin(std::size_t reach) const {
    std::vector<StreamInterval> pieces;
    for (std::size_t i = 1; i < reach; ++i) {
        const std::size_t slot = (next_ + i) % kMaxReach;
        if (present_[slot])
            pieces.push_back({.offset = held_[slot].offset,
                              .length = static_cast<std::uint32_t>(held_[slot].bytes.size())});
    }
    return pieces;
}

std::size_t ArqReceiver::unreportedBytes() const {
    std::size_t bytes = 0;
    for (std::size_t i = kMaxWindow; i < kMaxReach; ++i)
        bytes += held_[(next_ + i) % kMaxReach].bytes.size();  // an empty slot holds none
    return bytes;
}

std::vector<StreamPiece> ArqReceiver::takeDelivered() {
    return std::exchange(delivered_, {});
}

std::vector<ArqReceiver::Accepted> ArqReceiver::takeAccepted() {
    return std::exchange(accepted_, {});
}

}  // namespace ultra::link
