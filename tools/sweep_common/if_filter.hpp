#pragma once

// The receiving radio's IF filter on the tools' command line (`--if-filter`, docs/design/tools.md),
// one parser and one name for every tool that takes it.

#include <optional>
#include <string>

#include "sim/if_filter.hpp"

namespace ultra::sweep {

// `LOW,HIGH[,SKIRT[,TILT]]`: the filter's -6 dB edges in Hz, then its skirt (transition_hz) and its
// tilt (tilt_db), each at sim::IfFilterConfig's default when not given; designed once, before any
// worker starts. None when the text does not parse or the designer refuses the filter.
std::optional<sim::IfFilter> parseIfFilter(const std::string& text);

// The filter as rows and outcomes name it, with no comma (a CSV field): "LOW-HIGH Hz", then
// " skirt S Hz" when its skirt is not the default and " tilt T dB" when it tilts; "none" without
// one.
std::string ifFilterText(const std::optional<sim::IfFilter>& filter);

}  // namespace ultra::sweep
