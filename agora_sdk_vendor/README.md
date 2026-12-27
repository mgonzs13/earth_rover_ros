# agora_sdk_vendor

Vendor package for the Agora RTC and RTM Linux x86_64 C++ SDKs used by
`earth_rover_ros`.

The Agora SDK is proprietary software and is not redistributed in this
repository. During configuration, this package downloads the pinned official
Agora archives into its build directory and installs them into the local
workspace install tree:

- Agora RTC SDK `4.4.32` (build `675648`)
- Agora RTM SDK `2.2.4` (build `633272`)

Use of the downloaded SDK is governed by the
[Agora SDK License Agreement](https://www.agora.io/en/sdk-licence-agreement/).
Do not redistribute the downloaded archives or the installed SDK files.

## Exported targets

`find_package(agora_sdk_vendor REQUIRED)` provides:

- `agora_sdk_vendor::rtc_sdk`
- `agora_sdk_vendor::rtm_sdk`
- `agora_sdk_vendor::aosl`
- `agora_sdk_vendor::fdkaac`

## Offline builds

Download the two archives manually and pass them to CMake:

```bash
colcon build --packages-select agora_sdk_vendor \
  --cmake-args \
  -DAGORA_RTC_ARCHIVE=/path/to/Agora-RTC-x86_64-linux-gnu-v4.4.32.tgz \
  -DAGORA_RTM_ARCHIVE=/path/to/Agora_RTM_C++_SDK_for_Linux_v2.2.4.zip
```
