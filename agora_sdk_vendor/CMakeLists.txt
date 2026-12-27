cmake_minimum_required(VERSION 3.18)
project(agora_sdk_vendor)

find_package(ament_cmake REQUIRED)

if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" OR
   NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64)$")
  message(FATAL_ERROR "agora_sdk_vendor only supports Linux x86_64")
endif()

set(AGORA_RTC_VERSION "4.4.32")
set(AGORA_RTM_VERSION "2.2.4")
set(AGORA_RTC_URL
  "https://download.agora.io/rtsasdk/release/Agora-RTC-x86_64-linux-gnu-v4.4.32-20250425_144419-675648.tgz")
set(AGORA_RTM_URL
  "https://download.agora.io/rtm2/release/Agora_RTM_C%2B%2B_SDK_for_Linux_v2.2.4.zip")
set(AGORA_RTC_SHA256
  "9a71c4a5d6fca717e0cdb0bb407086b266466977d10c987ff7d6ba0e3fc14f38")
set(AGORA_RTM_SHA256
  "1c88ce46c73cf5a73ef2bafc5a95a457102004185a0ac7148eadff41f861c001")

set(AGORA_RTC_ARCHIVE "" CACHE FILEPATH
  "Path to a local Agora RTC Linux x86_64 SDK archive to use instead of downloading")
set(AGORA_RTM_ARCHIVE "" CACHE FILEPATH
  "Path to a local Agora RTM Linux x86_64 SDK archive to use instead of downloading")

function(agora_fetch_archive out_var filename url expected_sha256 local_archive option_name)
  if(local_archive)
    if(NOT EXISTS "${local_archive}")
      message(FATAL_ERROR "${option_name} points to a missing file: ${local_archive}")
    endif()
    message(STATUS "Using local Agora SDK archive: ${local_archive}")
    set(${out_var} "${local_archive}" PARENT_SCOPE)
    return()
  endif()

  set(_archive "${CMAKE_CURRENT_BINARY_DIR}/archives/${filename}")
  file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/archives")

  if(EXISTS "${_archive}")
    file(SHA256 "${_archive}" _actual_sha256)
    if(_actual_sha256 STREQUAL expected_sha256)
      set(${out_var} "${_archive}" PARENT_SCOPE)
      return()
    endif()
    file(REMOVE "${_archive}")
  endif()

  message(STATUS "Downloading Agora SDK archive: ${url}")
  file(DOWNLOAD "${url}" "${_archive}"
    EXPECTED_HASH "SHA256=${expected_sha256}"
    TLS_VERIFY ON
    STATUS _status)
  list(GET _status 0 _code)
  if(NOT _code EQUAL 0)
    list(GET _status 1 _message)
    file(REMOVE "${_archive}")
    message(FATAL_ERROR
      "Failed to download Agora SDK archive ${url}: ${_message}\n"
      "Download the archive manually and rebuild with ${option_name}=<path>.")
  endif()

  set(${out_var} "${_archive}" PARENT_SCOPE)
endfunction()

function(agora_extract_archive archive destination)
  file(REMOVE_RECURSE "${destination}")
  file(MAKE_DIRECTORY "${destination}")
  file(ARCHIVE_EXTRACT INPUT "${archive}" DESTINATION "${destination}")
  foreach(_expected_file IN LISTS ARGN)
    if(NOT EXISTS "${destination}/${_expected_file}")
      message(FATAL_ERROR
        "Archive ${archive} did not contain expected file: ${_expected_file}")
    endif()
  endforeach()
endfunction()

agora_fetch_archive(AGORA_RTC_ARCHIVE_FILE
  "Agora-RTC-x86_64-linux-gnu-v${AGORA_RTC_VERSION}.tgz"
  "${AGORA_RTC_URL}"
  "${AGORA_RTC_SHA256}"
  "${AGORA_RTC_ARCHIVE}"
  "AGORA_RTC_ARCHIVE")

agora_fetch_archive(AGORA_RTM_ARCHIVE_FILE
  "Agora_RTM_C++_SDK_for_Linux_v${AGORA_RTM_VERSION}.zip"
  "${AGORA_RTM_URL}"
  "${AGORA_RTM_SHA256}"
  "${AGORA_RTM_ARCHIVE}"
  "AGORA_RTM_ARCHIVE")

set(_rtc_extract_dir "${CMAKE_CURRENT_BINARY_DIR}/rtc_src")
set(_rtc_sdk_dir "${_rtc_extract_dir}/agora_rtc_sdk/agora_sdk")
agora_extract_archive("${AGORA_RTC_ARCHIVE_FILE}" "${_rtc_extract_dir}"
  "agora_rtc_sdk/agora_sdk/include/AgoraBase.h"
  "agora_rtc_sdk/agora_sdk/libagora_rtc_sdk.so"
  "agora_rtc_sdk/agora_sdk/libagora-fdkaac.so"
  "agora_rtc_sdk/agora_sdk/libaosl.so")

set(_rtm_extract_dir "${CMAKE_CURRENT_BINARY_DIR}/rtm_src")
set(_rtm_sdk_dir
  "${_rtm_extract_dir}/Agora_RTM_SDK_for_Linux_MINI_RTM/rtm/sdk")
agora_extract_archive("${AGORA_RTM_ARCHIVE_FILE}" "${_rtm_extract_dir}"
  "Agora_RTM_SDK_for_Linux_MINI_RTM/rtm/sdk/high_level_api/include/IAgoraRtmClient.h"
  "Agora_RTM_SDK_for_Linux_MINI_RTM/rtm/sdk/libagora_rtm_sdk.so")

install(DIRECTORY "${_rtc_sdk_dir}/include/"
  DESTINATION include/agora_rtc_sdk)
install(FILES
  "${_rtc_sdk_dir}/libagora_rtc_sdk.so"
  "${_rtc_sdk_dir}/libagora-fdkaac.so"
  "${_rtc_sdk_dir}/libaosl.so"
  DESTINATION lib)

install(DIRECTORY "${_rtm_sdk_dir}/high_level_api/include/"
  DESTINATION include/agora_rtm_sdk)
install(FILES "${_rtm_sdk_dir}/libagora_rtm_sdk.so"
  DESTINATION lib)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/environment/library_path.dsv")
ament_package(
  CONFIG_EXTRAS "${CMAKE_CURRENT_SOURCE_DIR}/cmake/agora_sdk_vendorConfigExtras.cmake")
