# Pixel OSD library image, SPRACINGH7EF

`SPRACINGH7EF_PRODUCTION_RELEASE.bin` is the prebuilt vendor video library. The firmware holds only the host side. Without this image in external flash the OSD stays off: the driver checks the library descriptor code and API version before it touches the hardware.

Source: https://github.com/spracing/spracingpixelosd, head `72b4a36`, directory `source/library`, Apache License 2.0 (see `../LICENSE` and `../NOTICE`). Built unmodified.

Build:
- `make TARGET=SPRACINGH7EF BUILD_ROOT=<dir>` in `source/library`, production build, external-flash layout.
- Compiler: GCC 9.3.1 (`gcc-arm-none-eabi-9-2020-q2-update`). The library Makefile rejects other versions.

Flash:
- Address `0x900DE000`, size 32 KB. The firmware image sits at `0x90100000`.
- Check the file with `sha256sum -c SHA256SUMS`.

Checked against the firmware link:
- Library descriptor `0x00008000` and vtable `0x00008004` equal `__library_descriptor_start` and `__library_vtable_start`.
- Library RAM sections fall inside the reserved windows: DTCM `0x2000F000` (4 KB), AXI RAM `0x2404F800` (last 2 KB), D2 RAM `0x30000000` (1 KB).

Unverified (no hardware):
- The image was not flashed or run.
- The board boot loader must copy the image into ITCM. Not checked.
- The library configures PE5 as TIM15 channel 1. PE5 is `LED0_PIN` on this target. Not checked whether it drives a waveform.
