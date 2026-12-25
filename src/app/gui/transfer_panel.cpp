#include "app/gui/transfer_panel.hpp"

#include <imgui.h>
#include <optional>
#include <string>

#include "app/gui/style.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

void drawTransfer(const Desk& desk) {
    const std::optional<engine::TransferProgress>& moving = desk.station().snapshot().call.transfer;
    if (!moving) {
        const std::string queued = desk.queuedForCall();
        if (!queued.empty()) quietText(queued + ".\n" + sentence(desk.timeForCall()));
        return;
    }
    ImGui::TextUnformatted(transferText(*moving).c_str());
    if (const std::optional<double> part = partDone(*moving))
        ImGui::ProgressBar(static_cast<float>(*part), {-1.0F, em(0.9F)}, "");
}

}  // namespace ultra::app::gui
