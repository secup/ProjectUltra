#include "tx/tx_job.hpp"

#include "tx/robust_frame.hpp"

namespace ultra::tx {

std::vector<float> renderJob(const TxJob& job, double peak) {
    std::vector<float> audio;
    for (const TxFrame& frame : job.frames) {
        const std::vector<float> rendered =
            robustFrame(frame.modulation, frame.air, frame.air_bits, peak);
        audio.insert(audio.end(), rendered.begin(), rendered.end());
    }
    return audio;
}

}  // namespace ultra::tx
