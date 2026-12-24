#include "sweep_common/end_name.hpp"

namespace ultra::sweep {

const char* endName(engine::TransferEnd end) {
    switch (end) {
        case engine::TransferEnd::SendsSpent:
            return "sends spent";
        case engine::TransferEnd::NoProgress:
            return "no progress";
        case engine::TransferEnd::LinkLost:
            return "link lost";
        case engine::TransferEnd::FileCorrupt:
            return "file corrupt";
        case engine::TransferEnd::PeerClosed:
            return "peer closed";
        case engine::TransferEnd::PeerUnidentified:
            return "peer unidentified";
        case engine::TransferEnd::HungUp:
            return "hung up";
        case engine::TransferEnd::None:
            break;
    }
    return "none";
}

}  // namespace ultra::sweep
