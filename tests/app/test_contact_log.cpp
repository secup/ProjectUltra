#include <cstdint>
#include <string>
#include <vector>

#include "app/contact_log.hpp"
#include "check.hpp"

namespace ultra::app {

namespace {

std::uint64_t addTo(ContactLog& log, const std::string& peer, Progress progress) {
    LogEntry entry;
    entry.peer = peer;
    entry.progress = progress;
    return log.add(entry);
}

}  // namespace

ULTRA_TEST(aRemovedEntrysIdIsNeverGivenAgain) {
    using Ids = std::vector<std::uint64_t>;
    ContactLog log;
    const std::uint64_t first = addTo(log, "W1AW", Progress::Queued);
    const std::uint64_t second = addTo(log, "K1ABC", Progress::Queued);
    const std::uint64_t third = addTo(log, "W1AW", Progress::Failed);
    log.remove(third);
    log.remove(first);
    log.remove(first);  // no longer there
    CHECK(log.find(first) == nullptr && log.find(third) == nullptr);
    CHECK(log.entry(second).peer == "K1ABC");
    const std::uint64_t fourth = addTo(log, "W1AW", Progress::Queued);
    CHECK(fourth > third && log.entry(fourth).peer == "W1AW" && log.entries().size() == 2);
    CHECK(log.queued() == Ids({second, fourth}) && log.queued("W1AW") == Ids{fourth});
    log.progress(second, Progress::Delivered);
    CHECK(log.queued() == Ids{fourth} && log.finished() == Ids{second});
}

}  // namespace ultra::app
