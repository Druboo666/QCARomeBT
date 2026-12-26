# QCARomeBT

A macOS kext that loads firmware into the Bluetooth half of a QCA6174A (ROME 3.2, ROM 0x302,
USB `0b05:1825`). macOS' own `bluetoothd` then drives the controller.

- Needs Lilu and BlueToolFixup, plus these NVRAM values under
  `7C436110-AB2A-4BBB-A880-FE41995C9F82`: `bluetoothInternalControllerInfo` =
  14 zero bytes, `bluetoothExternalDongleFailed` = `00`.
- `firmware/` holds `rampatch_usb_00000302.bin` and `nvm_usb_00000302.bin` from
  linux-firmware, unmodified. They are under their own license, see
  `firmware/LICENSE.QualcommAtheros_ath10k` and `firmware/NOTICE.qca`.
- To build:

      git clone --depth 1 https://github.com/acidanthera/MacKernelSDK
      sh build.sh

- Tested only on macOS 26.7.3 (25G342), x86_64, with an ASUS Z170 board.
- For another USB ID, change `idVendor` / `idProduct` in `Info.plist`. Other ROM
  versions are refused; they need their own firmware.

## Sleep

Where the USB controller loses power in S3, the chip returns as a new device and
`bluetoothd` never reopens it. 15 s after such a wake the kext restarts
`bluetoothd`. The delay matters: Control Center stalls around wake and would
miss the change, then keep showing Bluetooth as off.

When the controller comes back with its firmware still loaded (USB standby
power keeps it alive through sleep), the kext sends an HCI Reset first, so
bluetoothd starts from a clean controller instead of the pre-sleep state.

## bluetoothd crashing with SIGBUS

BlueToolFixup patches `bluetoothd` in the file's cached pages. When macOS evicts
a page next to a patched one, loading it again fails APFS' integrity check and
`bluetoothd` crashes at every launch, so Bluetooth stays off
(acidanthera/bugtracker#2575). Until that is fixed in BlueToolFixup, the kext
reads the file every 2 s, which keeps its pages loaded and brings back any that
went missing. This makes the crash unlikely and short, not impossible.

## Boot-args

- `-qcabtoff` (or `-x`): disables the kext
- `-qcabtkeep`: no restart of `bluetoothd` after wake
- `-qcabtnoreset`: no HCI Reset
- `-qcabtnokeep`: no regular reading of `bluetoothd`'s file

The upload sequence follows Linux `btusb_setup_qca()`. The kext code is GPL-3.0,
see LICENSE.
