set(_agora_sdk_vendor_prefix "${agora_sdk_vendor_DIR}/../../..")
get_filename_component(
  _agora_sdk_vendor_prefix "${_agora_sdk_vendor_prefix}" ABSOLUTE)

set(agora_sdk_vendor_INCLUDE_DIRS "${_agora_sdk_vendor_prefix}/include")
set(agora_sdk_vendor_LIBRARY_DIRS "${_agora_sdk_vendor_prefix}/lib")

if(NOT TARGET agora_sdk_vendor::aosl)
  add_library(agora_sdk_vendor::aosl SHARED IMPORTED)
  set_target_properties(agora_sdk_vendor::aosl PROPERTIES
    IMPORTED_LOCATION "${_agora_sdk_vendor_prefix}/lib/libaosl.so")
endif()

if(NOT TARGET agora_sdk_vendor::fdkaac)
  add_library(agora_sdk_vendor::fdkaac SHARED IMPORTED)
  set_target_properties(agora_sdk_vendor::fdkaac PROPERTIES
    IMPORTED_LOCATION "${_agora_sdk_vendor_prefix}/lib/libagora-fdkaac.so")
endif()

if(NOT TARGET agora_sdk_vendor::rtc_sdk)
  add_library(agora_sdk_vendor::rtc_sdk SHARED IMPORTED)
  set_target_properties(agora_sdk_vendor::rtc_sdk PROPERTIES
    IMPORTED_LOCATION "${_agora_sdk_vendor_prefix}/lib/libagora_rtc_sdk.so"
    INTERFACE_INCLUDE_DIRECTORIES
      "${_agora_sdk_vendor_prefix}/include;${_agora_sdk_vendor_prefix}/include/agora_rtc_sdk"
    INTERFACE_LINK_LIBRARIES
      "agora_sdk_vendor::aosl;agora_sdk_vendor::fdkaac")
endif()

if(NOT TARGET agora_sdk_vendor::rtm_sdk)
  add_library(agora_sdk_vendor::rtm_sdk SHARED IMPORTED)
  set_target_properties(agora_sdk_vendor::rtm_sdk PROPERTIES
    IMPORTED_LOCATION "${_agora_sdk_vendor_prefix}/lib/libagora_rtm_sdk.so"
    INTERFACE_INCLUDE_DIRECTORIES
      "${_agora_sdk_vendor_prefix}/include;${_agora_sdk_vendor_prefix}/include/agora_rtm_sdk"
    INTERFACE_LINK_LIBRARIES "agora_sdk_vendor::aosl")
endif()

unset(_agora_sdk_vendor_prefix)
