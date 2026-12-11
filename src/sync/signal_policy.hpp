#pragma once

// The receiver's signal policy (namespace ultra::sync::signal_policy), one header per
// responsibility. Include the part you use; this header includes them all.
#include "sync/cfo_policy.hpp"             // chirp / pilot CFO clamps, phantom bound, anchor seed
#include "sync/digital_silence.hpp"        // kDigitalSilenceRms, the one absolute level
#include "sync/false_lock_policy.hpp"      // LLR and LTS false-lock rejection after a sync
#include "sync/light_sync_policy.hpp"      // light-LTS acceptance thresholds and decision
#include "sync/lts_pair_noise_law.hpp"     // false group-start budget, light-LTS score noise law
#include "sync/training_start_policy.hpp"  // a detected training start: ready / defer / invalid
