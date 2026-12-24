// The log's marking and deleting as an operator does them, by mouse and key, with neither window
// nor renderer.

#include <cstdint>
#include <exception>
#include <imgui.h>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "app/gui/desk.hpp"
#include "app/gui/log_panel.hpp"
#include "app/simulated_stations.hpp"
#include "check.hpp"

namespace ultra::app::gui {

namespace {

using Ids = std::vector<std::uint64_t>;

class Panel {
   public:
    explicit Panel(Desk& desk) : desk_(desk) {
        ImGui::CreateContext();
        ImGuiIO& io = ImGui::GetIO();
        io.DisplaySize = {900.0F, 600.0F};
        io.DeltaTime = 1.0F;  // no two clicks are a double click
        io.IniFilename = nullptr;
        io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
        frames();
        findRows();
    }
    ~Panel() { ImGui::DestroyContext(); }
    Panel(const Panel&) = delete;
    Panel& operator=(const Panel&) = delete;

    void click(std::uint64_t entry, ImGuiKey held = ImGuiKey_None) {
        clickAt(row_at_.at(entry), held);
    }
    void press(ImGuiKey key) {
        ImGui::GetIO().AddKeyEvent(key, true);
        frames();
        ImGui::GetIO().AddKeyEvent(key, false);
        frames();
    }
    Ids marked() const { return log_.chosen(); }

   private:
    void frames() {
        constexpr int kSettle = 3;
        for (int k = 0; k < kSettle; ++k) {
            ImGui::NewFrame();
            ImGui::SetNextWindowPos({0.0F, 0.0F});
            ImGui::SetNextWindowSize(ImGui::GetIO().DisplaySize);
            ImGui::Begin("log", nullptr, ImGuiWindowFlags_NoDecoration);
            log_.draw(desk_);
            ImGui::End();
            ImGui::Render();
        }
    }
    void clickAt(float y, ImGuiKey held) {
        ImGuiIO& io = ImGui::GetIO();
        if (held != ImGuiKey_None) io.AddKeyEvent(held, true);
        io.AddMousePosEvent(300.0F, y);
        frames();
        io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
        frames();
        io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
        if (held != ImGuiKey_None) io.AddKeyEvent(held, false);
        frames();
    }
    // Where each row takes a click.
    void findRows() {
        for (int at = 50; at < 300; at += 5) {
            const auto y = static_cast<float>(at);
            clickAt(y, ImGuiKey_None);
            if (const Ids ids = marked(); ids.size() == 1) row_at_.try_emplace(ids.front(), y);
        }
        press(ImGuiKey_Escape);
        CHECK(marked().empty());
    }

    Desk& desk_;
    LogPanel log_;
    std::map<std::uint64_t, float> row_at_;
};

void clicksAndKeys() {
    SimulatedComputer computer(1);
    StationController station(operatorOf("VE2ABC"), computer.machine());
    Desk desk(station, {});
    std::string error;
    for (const char* text : {"0", "1", "2", "3", "4", "5"})
        CHECK(station.sendText("W1AW", text, error));
    Panel panel(desk);
    const ImGuiKey also = ImGui::GetIO().ConfigMacOSXBehaviors ? ImGuiMod_Super : ImGuiMod_Ctrl;
    panel.click(1);
    CHECK(panel.marked() == Ids{1});
    panel.click(4, ImGuiMod_Shift);
    CHECK(panel.marked() == Ids({1, 2, 3, 4}));
    panel.click(2, also);
    CHECK(panel.marked() == Ids({1, 3, 4}));
    panel.click(5);
    CHECK(panel.marked() == Ids{5});
    // One goes unasked, and takes no other with it.
    panel.press(ImGuiKey_Delete);
    CHECK(station.log().queued() == Ids({0, 1, 2, 3, 4}) && panel.marked().empty());
    // Several are asked about: Escape keeps them.
    panel.click(0);
    panel.click(3, also);
    panel.press(ImGuiKey_Backspace);
    CHECK(station.log().queued() == Ids({0, 1, 2, 3, 4}));
    panel.press(ImGuiKey_Escape);
    CHECK(station.log().queued() == Ids({0, 1, 2, 3, 4}));
}

}  // namespace

}  // namespace ultra::app::gui

int main() {
    try {
        ultra::app::gui::clicksAndKeys();
        return ultra::test::registry().failures == 0 ? 0 : 1;
    } catch (const std::exception& failure) {
        std::cerr << "gui_clicks: " << failure.what() << "\n";
        return 1;
    }
}
