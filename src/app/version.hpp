#pragma once

// Which build this is, as every program says it (cmake/Version.cmake).

#include <string_view>

namespace ultra::app {

std::string_view version();

}  // namespace ultra::app
