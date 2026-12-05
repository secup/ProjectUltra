// multi_carrier_dpsk.hpp - Multi-Carrier DPSK for mid-SNR range
//
// Fills the gap between single-carrier DPSK (very low SNR) and OFDM (high SNR)
// Based on commercial HF modem levels 5-10: 3-13 carriers at ~94 baud
//
// Features:
// - Configurable carrier count (3-16)
// - ~94 baud symbol rate per carrier
// - DQPSK modulation (differential, no pilots needed)
// - Integrated chirp sync (follows OFDM demodulator pattern)
// - Frequency diversity (survives selective fading)

#pragma once

#include "multi_carrier_dpsk_config.hpp"  // IWYU pragma: export
#include "multi_carrier_dpsk_modulator.hpp"  // IWYU pragma: export
#include "multi_carrier_dpsk_demodulator.hpp"  // IWYU pragma: export
