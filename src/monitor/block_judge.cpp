#include "monitor/block_judge.hpp"

#include <algorithm>
#include <utility>
#include <variant>

#include "base/rung.hpp"
#include "rx/data_shape.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::monitor {

namespace {

bool parsesAsData(std::span<const std::uint8_t> info) {
    std::vector<std::uint8_t> content(wire::contentBytes(info.size()));
    wire::openInfoBlock(info, content);
    return wire::parseData(content).has_value();
}

// The descriptor a CallBurst stands for: it starts the stream behind an anchor.
wire::Descriptor descriptorOf(const wire::CallBurst& head) {
    const fec::CodeSpec code = rx::dataShapeOf(*rungOfCode(head.rung)).code;
    return {.frames = head.frames,
            .codewords = static_cast<std::uint8_t>(code.air_bits / wire::kCodewordAirBits),
            .rung = head.rung,
            .full_anchor = true,
            .window_base = 0,
            .move_epoch = 0};
}

}  // namespace

bool UnopenedBlocks::hold(std::span<const std::uint8_t> info, SampleTime at) {
    // A frame's copies and a decoder's second pass give the same block again.
    if (std::ranges::any_of(blocks_,
                            [&](const Block& b) { return std::ranges::equal(b.info, info); }))
        return false;
    blocks_.push_back(
        {.info = {info.begin(), info.end()}, .key = wire::keyOfBlock(info), .at = at});
    bytes_ += info.size();
    while (bytes_ > kMaxBytes) {
        bytes_ -= blocks_.front().info.size();
        blocks_.pop_front();
    }
    return true;
}

std::vector<UnopenedBlocks::Block> UnopenedBlocks::open(
    const std::function<bool(std::uint32_t)>& opens) {
    std::vector<Block> opened;
    std::deque<Block> left;
    for (Block& block : blocks_) {
        if (opens(block.key)) {
            bytes_ -= block.info.size();
            opened.push_back(std::move(block));
        } else {
            left.push_back(std::move(block));
        }
    }
    blocks_ = std::move(left);
    return opened;
}

bool BlockJudge::again(std::vector<std::uint8_t>& last, std::span<const std::uint8_t> info) {
    const bool same = std::ranges::equal(last, info);
    if (!same) last.assign(info.begin(), info.end());
    return same;
}

bool BlockJudge::accepts(std::span<const std::uint8_t> info, const fec::CodeSpec& code) {
    if (info.size() <= wire::kCrcBytes) return false;
    return rx::isDataCode(code) ? acceptsData(info, std::nullopt) : acceptsControl(info);
}

bool BlockJudge::acceptsData(std::span<const std::uint8_t> info,
                             std::optional<std::uint32_t> shown) {
    const std::uint32_t key = wire::keyOfBlock(info);
    if (key == shown || keys_.ofData(key)) return true;
    const bool stands = again(last_data_, info);
    const bool set_aside = !settled_.empty() && std::ranges::equal(settled_.back(), info);
    if (stands && !set_aside && parsesAsData(info)) settled_.emplace_back(info.begin(), info.end());
    return false;
}

bool BlockJudge::acceptsControl(std::span<const std::uint8_t> info) {
    const std::optional<wire::ControlFrame> frame = wire::openControl(info);
    if (!frame || wire::headsBurst(frame->body)) return false;
    const std::uint32_t key = wire::keyOfBlock(info);
    if (std::holds_alternative<wire::Ident>(frame->body)) return key == wire::publicKey();
    if (const auto* answer = std::get_if<wire::ConnectAck>(&frame->body))
        return key == wire::controlKey(*frame, wire::callsignKey(answer->answerer));
    if (keys_.ofControl(*frame, key)) return true;
    return candidateOf(*frame, key).has_value() && again(last_request_, info);
}

std::optional<rx::FirstBurst> BlockJudge::openHead(std::span<const std::uint8_t> info) {
    const std::optional<wire::ControlFrame> frame = wire::openControl(info);
    if (!frame) return std::nullopt;
    const std::uint32_t key = wire::keyOfBlock(info);
    if (const auto* descriptor = std::get_if<wire::Descriptor>(&frame->body)) {
        if (key != wire::pairKey(frame->from, frame->to)) return std::nullopt;
        return rx::FirstBurst{
            .from = frame->from,
            .descriptor = *descriptor,
            .accepts = [this](std::span<const std::uint8_t> block, const fec::CodeSpec& code) {
                return rx::isDataCode(code) && acceptsData(block, std::nullopt);
            }};
    }
    const auto* head = std::get_if<wire::CallBurst>(&frame->body);
    const std::optional<PathKey> candidate = candidateOf(*frame, key);
    if (!head || !candidate || !carries(band_, head->rung)) return std::nullopt;
    if (!keys_.ofControl(*frame, key) && !again(last_head_, info)) return std::nullopt;
    return rx::FirstBurst{
        .from = frame->from,
        .descriptor = descriptorOf(*head),
        .accepts = [this, shown = candidate->dataKey()](std::span<const std::uint8_t> block,
                                                        const fec::CodeSpec& code) {
            return rx::isDataCode(code) && acceptsData(block, shown);
        }};
}

std::vector<std::vector<std::uint8_t>> BlockJudge::takeSettled() {
    return std::exchange(settled_, {});
}

}  // namespace ultra::monitor
