<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/banner-dark.svg">
    <img alt="qemu-raspi5" src="assets/banner-light.svg" width="800">
  </picture>
</p>

<p align="center">Run Raspberry Pi 5 software on your computer.</p>

<p align="center"><b>English</b> · <a href="README.ko.md">한국어</a> · <a href="README.ja.md">日本語</a> · <a href="README.zh-CN.md">简体中文</a> · <a href="README.zh-TW.md">繁體中文</a></p>

A fork of QEMU 11.2.0 with a Raspberry Pi 5 machine. It boots unmodified Raspberry Pi OS and bare-metal kernels, with the board's own peripherals behind the stock Linux drivers.

<p align="center">
  <img alt="Raspberry Pi OS desktop running in qemu-raspi5" src="assets/desktop.png" width="800">
</p>

## Install

Download the package for your computer and unpack it. The emulator needs nothing else.

| System | Download |
|---|---|
| macOS 13+ (Apple silicon) | [macos-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz) |
| macOS 13+ (Intel) | [macos-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-x86_64.tar.gz) |
| Linux (x86_64) | [linux-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-x86_64.tar.gz) |
| Linux (ARM64) | [linux-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-arm64.tar.gz) |
| Windows (x86_64) | [windows-x86_64.zip](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-windows-x86_64.zip) |

Or from a terminal, here for a Mac with Apple silicon:

```sh
curl -L https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz | tar xz
cd qemu-raspi5
```

On macOS, use the terminal command: macOS blocks unsigned apps downloaded with a browser.

On Windows, run the commands below in [WSL](https://learn.microsoft.com/windows/wsl/install) with the Linux package. The Windows package is for running kernels directly.

## Raspberry Pi OS

QEMU starts where the Pi's boot firmware hands over, so the boot files come out of the image first. This needs `mtools` and `dtc` (`brew install mtools dtc xz` or `sudo apt install mtools device-tree-compiler xz-utils`).

Download the image and prepare it once:

```sh
curl -L https://downloads.raspberrypi.com/raspios_lite_arm64_latest | xz -d > os.img

mcopy -i os.img@@8M ::kernel_2712.img ::initramfs_2712 ::cmdline.txt ::bcm2712-rpi-5-b.dtb \
    ::overlays/bcm2712d0.dtbo ::overlays/vc4-kms-v3d-pi5.dtbo .
fdtoverlay -i bcm2712-rpi-5-b.dtb -o pi5.dtb bcm2712d0.dtbo vc4-kms-v3d-pi5.dtbo

echo "pi:$(openssl passwd -1 raspberry)" > userconf.txt
touch ssh
mcopy -i os.img@@8M userconf.txt ssh ::
./qemu-img resize -f raw os.img 4G
```

Boot it, and log in as `pi` / `raspberry`:

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user,hostfwd=tcp:127.0.0.1:2222-:22
```

Quit with <kbd>Ctrl</kbd>+<kbd>A</kbd>, then <kbd>X</kbd>. After a kernel update inside the OS, copy the boot files out again with the `mcopy` and `fdtoverlay` commands above.

### SSH

The image above has SSH turned on. With the emulator running:

```sh
ssh -p 2222 pi@localhost
```

### Desktop

Use the [desktop image](https://www.raspberrypi.com/software/operating-systems/) with `16G` in the resize step, then boot with a window, keyboard and mouse:

```sh
./qemu-system-aarch64 -M raspi5b -m 4G -serial stdio \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user -device usb-kbd -device usb-tablet
```

## Your own kernel

Any kernel image runs as is, whether it is written in Go, C, Rust or assembly. The debug UART is your terminal.

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic -kernel kernel_2712.img
```

## What is emulated

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/board-dark.svg">
    <img alt="Raspberry Pi 5 board with the emulated parts labelled" src="assets/board-light.svg" width="800">
  </picture>
</p>

Also: hardware HEVC decoding, the firmware mailbox (`vcgencmd`), hardware RNG, watchdog and RTC.

## Add hardware

| Device | Option | Overlay |
|---|---|---|
| Pisound | `-M raspi5b,hat=pisound` | `pisound` |
| Camera Module 2 | `-M raspi5b,cam1=imx219` | `imx219` |
| Touch Display | `-M raspi5b,dsi1-panel=7inch` | `vc4-kms-dsi-7inch` |
| Wi-Fi network | `-nic user,model=bcm43455` |  |

Merge the overlay into `pi5.dtb` with `fdtoverlay`, as above. `-M raspi5b,help` lists every board option.

## Limits

- Speed and timing are not those of a real Pi 5. Measure performance on hardware.
- Wi-Fi and Bluetooth talk to virtual devices, not to real radio.
- The boot firmware does not run, so `config.txt` is not applied for you.
- Saving and restoring the machine state (snapshots) is not supported.
- LDAC audio and the AI Camera's on-sensor inference are missing.
- Pisound support is not verified against the physical board.

## Build from source

Install the dependencies (macOS shown; see [QEMU's list](https://wiki.qemu.org/Hosts/Linux) for Linux), then build:

```sh
brew install ninja pkg-config glib pixman libslirp

git clone --depth 1 https://github.com/jeonghyeon-net/qemu-raspi5 && cd qemu-raspi5
mkdir build && cd build
../configure --target-list=aarch64-softmmu --enable-slirp
ninja
```

## Documentation

- [Raspberry Pi machines](../docs/system/arm/raspi.rst)
- [Camera](../docs/raspi5b-camera.md)
- [Displays](../docs/raspi5b-displays.md)
- [Audio and Pisound](../docs/raspi5b-audio-integration.md)
- [HEVC decoder](../docs/raspi5b-hevc.md)

## License

GPL-2.0, like QEMU. Not affiliated with the QEMU project or Raspberry Pi Ltd.
