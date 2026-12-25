// The operator's recording: off unless asked for, and what it says when its folder fails.

#include <algorithm>
#include <filesystem>
#include <string>

#include "app/station_controller.hpp"
#include "app/words.hpp"
#include "check.hpp"
#include "scratch.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

ULTRA_TEST(aStationRecordsIntoTheOperatorsFolderWhileItIsOn) {
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() / "ultra_test_app_recording";
    std::filesystem::remove_all(folder);
    SimulatedComputer computer(1);
    StationController station(recordingTo(folder), computer.machine());
    std::string error;
    CHECK(station.start(error) && station.snapshot().recording);
    aSecond(computer, station);
    CHECK(recordingText(station.snapshot()) == "Recording");
    station.stopAtOnce();
    CHECK(!station.snapshot().recording && std::filesystem::is_directory(folder));
    const auto files = std::filesystem::directory_iterator(folder);
    CHECK(std::ranges::count_if(files, [](const auto& file) {
              return file.path().extension() == ".wav" && file.file_size() > 48'000;
          }) == 1);
    std::filesystem::remove_all(folder);
}

ULTRA_TEST(aRecordingThatCannotBeWrittenIsSaidAndTheStationRunsOn) {
    const ScratchFile file("ultra_test_not_a_folder");
    file.write("a file, where the folder should be");
    SimulatedComputer computer(1);
    StationController station(recordingTo(file.path()), computer.machine());
    std::string error;
    CHECK(station.start(error));
    aSecond(computer, station);
    CHECK(station.snapshot().recording_failed && !station.snapshot().recording);
    CHECK(station.snapshot().power == Power::On && station.snapshot().fault.empty());
}

}  // namespace ultra::app
