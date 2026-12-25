#include "app/tnc/monitor_lines.hpp"

#include <algorithm>
#include <string>
#include <vector>

#include "app/monitor_words.hpp"
#include "app/words.hpp"

namespace ultra::app::tnc {

void MonitorLines::look(const Monitoring& monitoring, Replies& replies) {
    std::vector<const HeardList::Line*> fresh;
    for (const HeardList::Line& line : monitoring.heard().lines())
        if (line.id >= next_) fresh.push_back(&line);
    std::ranges::sort(fresh, {}, &HeardList::Line::id);
    for (const HeardList::Line* const line : fresh) {
        next_ = line->id + 1;
        std::string text = "MONITOR " + clockText(line->at) + "Z " +
                           heardText(line->heard, monitoring.heard().names());
        if (!line->saved.empty()) text += ", " + line->saved;
        std::ranges::replace_if(text, [](char c) { return c == '\r' || c == '\n'; }, ' ');
        replies.say(text);
    }
}

}  // namespace ultra::app::tnc
