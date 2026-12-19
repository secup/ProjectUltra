# Read v1's source declarations as data. Configuring its top-level project would require
# gRPC even for a station with neither a channel server nor a hardware frontend.
file(READ "${baseline}/CMakeLists.txt" declarations)
string(REGEX REPLACE "#[^\n]*" "" declarations "${declarations}")
set(station_sources)
foreach(group IN ITEMS "ultra_dsp_base STATIC" "ultra_core STATIC" "ota_channel_core STATIC"
                       ULTRA_STREAMING_DECODER_SOURCES ULTRA_STREAMING_MODEM_SOURCES
                       ULTRA_MODEM_ENGINE_SOURCES)
  string(REGEX MATCH "\\(${group}\n[^)]*\\)" block "${declarations}")
  if(NOT block)
    message(FATAL_ERROR "Missing frozen v1 source declaration for ${group}")
  endif()
  string(REGEX MATCHALL "(src|thirdparty)/[a-zA-Z0-9_./]+\\.c(pp)?" sources "${block}")
  list(APPEND station_sources ${sources})
endforeach()

# Keep the radio functions from ota_channel_core. Its server-side channel, TNC, GUI image
# support and off-air monitor are outside a station's modem and protocol path.
list(FILTER station_sources EXCLUDE REGEX "^src/(ota_channel_core/|tnc/|gui/image_util|gui/modem/monitor_)")

# Verify the station inputs even for a git archive. Hash normalized text so Windows CRLF
# and Linux LF checkouts give the same result. Reconfigure if an input changes.
file(GLOB_RECURSE headers RELATIVE "${baseline}" CONFIGURE_DEPENDS
     "${baseline}/include/*.hpp" "${baseline}/include/*.hpp.in" "${baseline}/src/*.hpp"
     "${baseline}/src/*.h" "${baseline}/thirdparty/miniz/*.h" "${baseline}/thirdparty/pocketfft/*.h")
set(inputs CMakeLists.txt tests/test_call_bandwidth.cpp ${station_sources} ${headers})
list(SORT inputs)
set(manifest "")
foreach(path IN LISTS inputs)
  file(READ "${baseline}/${path}" source)
  string(REPLACE "\r\n" "\n" source "${source}")
  string(SHA256 digest "${source}")
  string(APPEND manifest "${path} ${digest}\n")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${baseline}/${path}")
endforeach()
string(SHA256 fingerprint "${manifest}")
if(NOT fingerprint STREQUAL "630121cf6cbf69bbd95ab069e174494e03d15b322809219664f2ad8fa5ea0110")
  message(FATAL_ERROR "Station sources differ from c683e31b (input digest ${fingerprint})")
endif()
list(TRANSFORM station_sources PREPEND "${baseline}/")
