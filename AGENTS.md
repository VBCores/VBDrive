# VBDrive: integrated BLDC FOC controller

## Repository Structure

- `Core` - STM32CubeMX generated code. Nearly no user code (except for heap guard in `sysmem.c` : `_sbrk`)
- `App` - main code
- `Drivers/libcxxcanard` - cyphal over fdcan communication lib
- `Drivers/libvoltbro` - our shared library of hardware drivers. Main FOC control code lives here:
  - `Drivers/libvoltbro/voltbro/motors/bldc/bldc.[h,cpp]`: base class
  - `Drivers/libvoltbro/voltbro/motors/bldc/foc/foc.[hpp,cpp]`: foc generic class
  - `Drivers/libvoltbro/voltbro/motors/bldc/vbdrive/vbdrive.hpp`: specific class to handle this specific hardware
- `var/` holds disposable local artifacts. Keep permanent verification reports with their OpenSpec changes.

## Dev notes

- Heap is disabled after initial setup. Newlib `strtof` can allocate for long decimal inputs and halt the MCU in `_sbrk`. Use short decimals in Serial bench scripts (e.g. six fractional digits).
- All `std::string` should be less then 16 chars long to exploit SSO
- No new cyphal subscriptions should be created unless explicitly specified

## Bench checks

- Before flashing, follow [ST-Link workflow](../ETH-FDCAN_firmware/runtime/stlink_workflow.md) and verify the probe serial, MCU UID and node ID against the [bench map](../ETH-FDCAN_firmware/runtime/stlink_map.md). See [VM access](../ETH-FDCAN_firmware/runtime/MOUNT.md) for EthernetCAN.
- Capture related FOC values in one control tick, then read the saved snapshot over SWD. Sequential reads of live values can span multiple ticks.
- After FOC changes, check control frequency, Serial replies, Cyphal RX handler cadence and State traffic together. Verify on ordinary Release because profiling can reduce throughput. See [hardware checks](tests/README.md#hardware-checks).
