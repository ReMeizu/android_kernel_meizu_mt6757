# Linux kernel for the Meizu PRO 7 Standard

Linux 4.4.302 for the Meizu PRO 7 Standard (`pro7s`, M1792L, MediaTek MT6757CD), branch
`lineage-20.0`. It is the source of the kernel in the
[LineageOS 20 build](https://github.com/ReMeizu/remeizu-releases/releases/tag/pro7s-lineage-20.0-20261219)
of 2026-12-19 and works on the phone with Android 13.

It does not fit the PRO 7 Plus (MT6799).

## Origin

The first commit is the MediaTek ALPS Linux 4.4.15 source for the MT6757. The second
one adds the PRO 7 drivers and device tree, kernel updates, and the features Android 13
needs, such as eBPF.

## Hardware

| Part | Driver |
| --- | --- |
| Displays | Main 1080 x 1920 and rear 240 x 536 AMOLED |
| Touch | STMicro FTS (main display), FocalTech (rear display) |
| Cameras | Two IMX386 (colour and monochrome), S5K3P8SP in front |
| Charger and USB-C | RT5081 |
| Battery gauge | BQ27532 |
| Audio | CS43130 DAC, TFA9891 speaker amplifier |
| Vibration | DRV2604 |
| Fingerprint | Goodix |

## Building

Use the AOSP GCC 4.9 toolchain (`aarch64-linux-android-4.9`).

```sh
make O=out ARCH=arm64 CROSS_COMPILE=aarch64-linux-android- pro7s_defconfig
make O=out ARCH=arm64 CROSS_COMPILE=aarch64-linux-android- DRVGEN_FILE_LIST= HOSTCFLAGS=-fcommon -j8 Image.gz-dtb
```

The device tree is `arch/arm64/boot/dts/mediatek/pro7s.dts`. The
`pro7s_k*.fragment` files are optional settings for `merge_config.sh`.

## License

GPL version 2, see [COPYING](COPYING). Original authorship and copyright
notices are kept. Firmware and vendor libraries are not included.
