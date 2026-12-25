#include "app/tnc/kept_files.hpp"

#include "app/files.hpp"
#include "app/received_files.hpp"

namespace ultra::app::tnc {

namespace {

constexpr double kTryEvery = 10.0;

}  // namespace

void KeptFiles::take(const LogEntry& entry, double now) {
    if (folder_.empty()) {
        note_("file from " + entry.peer + " dropped: received_folder is not set");
        return;
    }
    waiting_.push_back(
        {.item = {.metadata = entry.content, .bytes = entry.bytes, .end = 0}, .from = entry.peer});
    save();
    next_try_ = now + kTryEvery;
}

void KeptFiles::update(double now) {
    if (waiting_.empty() || (next_try_ && now < *next_try_)) return;
    save();
    next_try_ = now + kTryEvery;
}

void KeptFiles::save() {
    std::erase_if(waiting_, [this](const File& file) {
        std::string error;
        const auto saved = saveReceived(folder_, file.item, error);
        if (!saved) {
            if (fault_ != error) note_("file from " + file.from + " not saved: " + error);
            fault_ = error;
            return false;
        }
        if (file.told)
            replies_.say("FILE RECEIVED " + std::to_string(file.item.bytes.size()) + " " +
                         pathText(*saved));
        return true;
    });
    if (waiting_.empty()) fault_.clear();
}

void KeptFiles::hostLeft() {
    for (File& file : waiting_)
        file.told = false;
}

void KeptFiles::end() {
    save();
    if (!waiting_.empty()) note_(std::to_string(waiting_.size()) + " received files lost");
    waiting_.clear();
}

}  // namespace ultra::app::tnc
