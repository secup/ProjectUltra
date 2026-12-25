#include "app/gui/choices.hpp"

#include <array>
#include <imgui.h>
#include <string>
#include <vector>

#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

constexpr std::array<const char*, 2> kBandNames{"2.8 kHz", "500 Hz"};  // kBands' order
constexpr std::array kAnswering{session::Answering::Off, session::Answering::Ask,
                                session::Answering::Automatic};

template <typename Choice, typename Offered, typename NameOf>
bool choose(const char* id, Choice& chosen, const Offered& offered, float width,
            const NameOf& name_of) {
    ImGui::SetNextItemWidth(width);
    if (!ImGui::BeginCombo(id, name_of(chosen).c_str())) return false;
    const Choice before = chosen;
    for (const Choice choice : offered)
        if (ImGui::Selectable(name_of(choice).c_str(), choice == before)) chosen = choice;
    ImGui::EndCombo();
    return chosen != before;
}

}  // namespace

bool chooseBand(Band& band, float width) {
    return choose("##band", band, kBands, width,
                  [](Band which) { return std::string(kBandNames.at(indexOf(which))); });
}

bool chooseAnswering(session::Answering& answering, float width) {
    return choose("##answering", answering, kAnswering, width, answeringText);
}

bool chooseInputChannel(int& channel, float width) {
    std::vector<int> offered{0, 1, 2};
    if (channel > 2) offered.push_back(channel);
    return choose("##input channel", channel, offered, width, inputChannelText);
}

}  // namespace ultra::app::gui
