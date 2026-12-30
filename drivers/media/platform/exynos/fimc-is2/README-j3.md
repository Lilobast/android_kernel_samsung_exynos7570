# J3 cameras on kernel 4.19 (rear S5K3L2, front S5K5E3, fimc-is v3.20) - notes

**Milestone 1 (2026-12-23 08:37): the kernel part compiles and links in the full kernel. Branch `cam` in
`~/oneui9/kernel/cam`: `831e23c3f` (238 stock files, unchanged) + `3709ed7cd` (the port). Never run, neither on the phone
nor in the emulator: everything below about behaviour on hardware is expectation from the code.**

Proven: clang build without errors and without new warnings, `check_call26` 0 bad, image ends at 0x41b54000 (limit 0x43000000),
device tree builds. Off by default: without `j3_camera=1` on the kernel command line no camera driver registers and the camera
nodes stay `disabled` (one flag test per init function).

## Take it over into another 4.19 tree
Base of the branch is `cda9ba324` = copy of the LOS 24 tree pf71-pf74.
`git -C ~/oneui9/kernel/cam format-patch cda9ba324..3709ed7cd` then `git am`, or `git fetch ~/oneui9/kernel/cam cam`.
Take commit 2 or later together with commit 1.

| part | files |
|---|---|
| driver | `drivers/media/platform/exynos/fimc-is2/` (own files: `Makefile`, `Kconfig`, `j3-*`, `fimc-is-mem.[ch]`) |
| hooks | `drivers/media/platform/{Kconfig,Makefile}`, `include/dt-bindings/camera/fimc_is.h` |
| device tree | `arch/arm64/boot/dts/exynos/exynos7570-j3y17lte-camera.dtsi` (nodes) and `.dts` (pf71's tree + the dtsi), `dts/exynos/Makefile` |
| config | `arch/arm64/configs/j3y17lte_camera.fragment`: `CONFIG_VIDEO_J3_FIMC_IS2=y` (nothing else) |

Own parts: `j3-cam-main.c` switch; `j3-is-iommu.c` driver of the ISP MMU (a fault goes to a scratch page and is logged);
`j3-csis-phy.c` MIPI PHY; `fimc-is-mem.c` buffers from ordinary pages, freed on close; `j3-cam-test.c` sensor ID test.

## Firmware (stock, proprietary, local only - never publish)
From the 18.1 vendor files `~/los24-ref/vendor-18.1-j3y17lte/proprietary/vendor/firmware/` to `/vendor/firmware/`:
`fimc_is_lib.bin` 3209406, `setfile_3l2.bin` 410168, `setfile_5e3.bin` 572440 bytes. Needed for pictures, **not** for the ID test.
The driver reads them itself from `/vendor/firmware/` (never from /data or the SD card). `fimc_is_lib.bin` is Samsung code that runs
inside the kernel at 0xffffff80FA000000 (3.5 MB, address reserved only with `j3_camera=1`, RAM only while the camera is open).

## What it switches
| when | what |
|---|---|
| boot with `j3_camera=1` | probes only: no sensor supply, no library. New: power domain `pd_isp` (0x11C84040, child of pd_mfcmscl) is known to the kernel, which **turns it off at the end of boot if it was on** (first risk) |
| ID test | mclk (clock 43 `mif_isp_sensor0`, 24.375 MHz, pin gpe0-0), S2MPU06 LDO24 2.8 V, LDO23 1.2 V, LDO18 2.8 V (AF, rear only), LDO17 1.8 V, reset gpd1-1 rear / gpd1-6 front, hsi2c_2 (clock 321) |
| open | also hsi2c_3 (clock 320): EEPROM 0x58, focus DW9807 0x0C |
| stream | also pd_isp + pd_mfcmscl, clocks 801 802 803 804 810 610, ISP MMU 0x14470000 (irq 128), PHY 0x144F1040, PMU isolation 0x0714 rear / 0x070C front |

The front isolation bit is shared with the display's DSI: the driver only sets it and never clears it.
Order rear: reset low, LDO24, LDO23, LDO18 (12 ms), LDO17 (2 ms), mclk, reset high. Front: reset low, LDO24, LDO23, LDO17, reset high, mclk.

## First phone test (needs the user's yes; boot the kernel with the camera device tree)
0. Same kernel **without** `j3_camera=1`: must behave as before; `dmesg | grep -i fimc` empty, `/dev/video110` absent.
1. With `j3_camera=1` in the command line. Expect in dmesg: `j3_camera: on, 10 device tree nodes enabled`, `ISP MMU ready`,
   `sensor_module_3l2_probe done`, `cis_3l2_probe done` (same for 5e3), `fimc_is_probe:end`; `/dev/video110` and `/dev/video170` exist.
   Check display, touch, USB, sound, battery still work and wait 2 minutes (pd_isp off).
2. ID test, one camera at a time, watching dmesg:
   `echo 0 > /sys/module/fimc_is/parameters/sensor_test; cat /sys/module/fimc_is/parameters/sensor_test`
   Expect something like `sensor 0 at 138a0000.hsi2c 0x2d: model 30c2 revision xx, power off 0`; for `1` (front) `... 0x10: model 5e30 revision xx`.
   (IDs from Samsung's sensor naming, not read from this phone; any stable value other than 0000/ffff means that power, clock and i2c work.)
3. Only then pictures (HAL).

## What can go wrong
- **Hang or reset when pd_isp is switched** (step 1, end of boot, or first open): a wrong bus/clock order there hangs the SoC. Read /proc/last_kmsg.
  Fallback: boot without `j3_camera=1`; keep the known good boot image at hand (recovery/Download mode is not affected).
- `no answer (-6/-110)`: sensor without power, clock or reset; the test always powers down again. A PMIC LDO name that does not match gives `power on failed`.
- LDO17/18/23/24 are used by the cameras only in the stock tree; voltages are the stock ones.
- `fault at ...` from the ISP MMU: the DMA used an unmapped address; it goes to a scratch page, the picture is damaged, memory is not. The first 20 faults are logged; after 4096 no more scratch pages are given.
- No devfreq on 4.19: MIF/INT/CAM stay at the bootloader's rates (stock asks INT 467 MHz, CAM 444-666 MHz, MIF 830 MHz): the full 4144x3106 mode may overflow. The first tests use 2072x1552.
- The library expects 3.18 behaviour (its FPU use, timers, tasklets are wrapped in `fimc-is-interface-library.c`): the first `open` that loads it is the second big risk (oops in address range 0xffffff80fa......).
