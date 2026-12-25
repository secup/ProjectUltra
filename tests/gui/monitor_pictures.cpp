// The window that only listens: as it opens for the first time, while two others are in a call, and
// what it shows of what it heard; its switch and its tables are clicked as an operator does.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <imgui_internal.h>
#include <string>
#include <vector>

#include "app/cat_station.hpp"
#include "app/files.hpp"
#include "app/gui/style.hpp"
#include "app/heard_items.hpp"
#include "app/scratch.hpp"
#include "app/three_stations.hpp"
#include "pictures.hpp"

namespace ultra::app::gui {

namespace {

// em() between two frames, where the font has not the display's scale yet.
float textHeights(float heights) {
    const ImGuiStyle& style = ImGui::GetStyle();
    return heights * style.FontSizeBase * style.FontScaleDpi;
}

// The mouse in the window.
class Mouse {
   public:
    Mouse(Pictures& pictures, View& view) : pictures_(pictures), view_(view) {}
    ~Mouse() { ImGui::GetIO().AddMousePosEvent(0.0F, 0.0F); }
    Mouse(const Mouse&) = delete;
    Mouse& operator=(const Mouse&) = delete;

    void click(float x, float y) {
        ImGuiIO& io = ImGui::GetIO();
        io.AddMousePosEvent(x, y);
        pictures_.settle(view_);
        for (const bool down : {true, false}) {
            io.AddMouseButtonEvent(ImGuiMouseButton_Left, down);
            pictures_.settle(view_);
        }
    }
    // Clicks down the window at `x` until `done`; false when nothing there did it.
    template <typename Done>
    bool clickDown(float x, float from, float to, Done done) {
        const float step = textHeights(0.8F);
        for (int k = 0; from + step * static_cast<float>(k) < to; ++k) {
            click(x, from + step * static_cast<float>(k));
            if (done()) return true;
        }
        return false;
    }

   private:
    Pictures& pictures_;
    View& view_;
};

std::vector<std::uint8_t> bytesOf(const std::string& text) {
    return {text.begin(), text.end()};
}

// Nothing entered yet: a station, or only to listen, by a click on the switch.
void theFirstStart(Pictures& pictures) {
    SimulatedComputer computer(1);
    StationController station(OperatorSettings{}, computer.machine());
    Desk desk(station, {});
    View view(desk, twoCards);
    pictures.take(view, "70-first-start");
    const auto modal = [] { return ImGui::GetTopMostPopupModal() != nullptr; };
    {
        Mouse mouse(pictures, view);
        // "Start Monitor", in the right half.
        const ImVec2 size = ImGui::GetIO().DisplaySize;
        CHECK(mouse.clickDown(size.x * 0.75F, size.y * 0.5F, size.y, modal));
        CHECK(!desk.inMonitor());
        pictures.take(view, "95-monitor-wants-input");
        for (const bool down : {true, false}) {
            ImGui::GetIO().AddKeyEvent(ImGuiKey_Escape, down);
            pictures.settle(view);
        }
        CHECK(!modal());
        OperatorSettings settings = station.settings();
        settings.capture = "simulated";
        std::string error;
        CHECK(desk.apply(settings, error));
        CHECK(mouse.clickDown(textHeights(3.0F), 0.0F, textHeights(8.0F),
                              [&desk] { return desk.inMonitor(); }));
    }
    CHECK(desk.monitoring().on() && desk.refusal().empty());
    pictures.take(view, "71-monitor-nothing-heard");
    computer.fault = "audio device disconnected";
    desk.update();
    pictures.take(view, "72-monitor-stopped");
    Mouse mouse(pictures, view);
    CHECK(mouse.clickDown(textHeights(3.0F), 0.0F, textHeights(12.0F),
                          [&desk] { return !desk.inMonitor(); }));
}

// The radio on CAT in the monitor's header: read, and nothing to click.
void theDialThatIsRead(Pictures& pictures) {
    CatStation on;
    on.rigctld.hz = 7'102'000;
    Desk desk(on.station, {});
    View view(desk, twoCards);
    desk.toMonitor();
    CHECK(within(20.0, [&] {
        (void)on.period();
        desk.update();
        return desk.radio() && desk.radio()->live;
    }));
    pictures.take(view, "96-monitor-dial");
    Mouse mouse(pictures, view);
    CHECK(!mouse.clickDown(ImGui::GetIO().DisplaySize.x - textHeights(33.0F), 0.0F,
                           textHeights(6.0F),
                           [] { return ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId); }));
    CHECK(on.rigctld.key_commands == 0);
}

bool ended(const Desk& desk, std::size_t calls) {
    const auto& heard = desk.monitoring().heard().calls();
    return heard.size() == calls &&
           std::ranges::all_of(heard, [](const auto& call) { return call.record.end.has_value(); });
}

const HeardItem* itemNamed(const std::vector<HeardItem>& items, const std::string& name) {
    const auto found = std::ranges::find_if(
        items, [&name](const HeardItem& item) { return itemName(item, 100) == name; });
    return found != items.end() ? &*found : nullptr;
}

// Clear asks first: what was read is on no disk.
void theClearing(Pictures& pictures, const Desk& desk, View& view) {
    const ImVec2 size = ImGui::GetIO().DisplaySize;
    const auto asked = [] {
        const ImGuiWindow* const question = ImGui::FindWindowByName("Delete?");
        return question != nullptr && question->Active;
    };
    Mouse mouse(pictures, view);
    CHECK(mouse.clickDown(size.x - textHeights(3.0F), size.y * 0.35F, size.y, asked));
    pictures.take(view, "94-monitor-clear-asked");
    CHECK(!desk.monitoring().heard().lines().empty());
    for (const bool down : {true, false}) {
        ImGui::GetIO().AddKeyEvent(ImGuiKey_Escape, down);
        pictures.settle(view);
    }
    CHECK(!asked() && !desk.monitoring().heard().lines().empty());
}

// What is chosen, read and saved of a list with a message, a text, a program and a file not whole.
void theHeard(Pictures& pictures, const Desk& desk, View& view) {
    const std::vector<HeardItem> items = heardItems(desk.monitoring().heard());
    const HeardItem* const text = itemNamed(items, "schedule.txt");
    const HeardItem* const program = itemNamed(items, "logbook setup.exe");
    CHECK(text != nullptr && program != nullptr);
    if (text == nullptr || program == nullptr) return;
    {
        Mouse mouse(pictures, view);
        const ImVec2 size = ImGui::GetIO().DisplaySize;
        CHECK(mouse.clickDown(textHeights(40.0F), size.y / 2.0F, size.y,
                              [&] { return view.monitor().chosen() == items.front().id; }));
    }
    CHECK(items.front().isMessage());
    pictures.take(view, "75-monitor-message");
    view.monitor().choose(text->id);
    pictures.settle(view);
    view.monitor().view(true);
    pictures.take(view, "76-monitor-text-file");
    view.monitor().choose(program->id);
    pictures.take(view, "77-monitor-program");
    view.monitor().turnTo(MonitorPanel::Page::Calls);
    view.monitor().choose(desk.monitoring().heard().calls().back().record.number);
    pictures.take(view, "78-monitor-calls");
    view.monitor().turnTo(MonitorPanel::Page::All);
    pictures.take(view, "79-monitor-all");
    theClearing(pictures, desk, view);
}

void theOthersCall(Pictures& pictures) {
    ThreeStations air;
    Desk desk(air.c, {});
    View view(desk, twoCards);
    view.monitor().offerFolder("heard");  // not this computer's own, which names its user
    const auto until = [&](double seconds, auto done) {
        return air.runUntil(seconds, [&] {
            desk.update();
            return done();
        });
    };
    desk.toMonitor();
    std::string error;
    CHECK(air.a.sendText("W1AW", "Good evening. The band is quiet here, how is it there?", error));
    CHECK(air.a.sendFile("W1AW", "schedule.txt",
                         bytesOf("Net on 80 m\n  Monday     20:00\n  Thursday   20:30\n"), error));
    CHECK(air.a.sendFile("W1AW", "logbook setup.exe", incompressible(700), error));
    CHECK(air.a.call("W1AW", error) && until(200.0, [&] { return ended(desk, 1); }));
    const auto idle = [&air] {
        return air.a.snapshot().call.phase == CallPhase::Idle &&
               air.b.snapshot().call.phase == CallPhase::Idle;
    };
    CHECK(until(60.0, idle));
    CHECK(air.b.sendFile("VE2ABC", "antenna.jpg", incompressible(14'000), error));
    // Its short call goes unanswered, so a full one follows: only that names both to a third
    // station before the data.
    CHECK(air.a.setAnswering(session::Answering::Off, error));
    CHECK(air.b.call("VE2ABC", error));
    // On the air for the last call's closing callsign, the short call and the full one.
    for (const bool on_air : {true, false, true, false, true})
        CHECK(until(60.0, [&] { return air.b.snapshot().transmitting == on_air; }));
    CHECK(air.a.setAnswering(session::Answering::Automatic, error));
    // Its first burst is announced, and no member of it is read yet.
    CHECK(until(200.0, [&] { return desk.callStatus().rung.has_value(); }));
    CHECK(desk.constellation().latest() == nullptr);
    pictures.take(view, "97-monitor-nothing-received");
    CHECK(until(200.0, [&] {
        const auto items = heardItems(desk.monitoring().heard());
        return !items.empty() && items.back().going_on && items.back().part->held > 4000 &&
               desk.constellation().latest() != nullptr;
    }));
    view.monitor().choose(heardItems(desk.monitoring().heard()).back().id);
    pictures.take(view, "73-monitor-receiving");
    CHECK(until(200.0, [&] { return ended(desk, 2); }));
    pictures.take(view, "74-monitor-heard");
    theHeard(pictures, desk, view);
}

}  // namespace

void theMonitor(Pictures& pictures) {
    theFirstStart(pictures);
    theDialThatIsRead(pictures);
    theOthersCall(pictures);
}

}  // namespace ultra::app::gui
