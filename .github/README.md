<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/banner-dark.svg">
    <img alt="qemu-raspi5" src="assets/banner-light.svg" width="800">
  </picture>
</p>

<p align="center">A Raspberry Pi 5 on your computer.</p>

<p align="center"><b>English</b> · <a href="README.ko.md">한국어</a> · <a href="README.ja.md">日本語</a> · <a href="README.zh-CN.md">简体中文</a> · <a href="README.zh-TW.md">繁體中文</a></p>

qemu-raspi5 adds a Raspberry Pi 5 machine to QEMU 11.2.0. Raspberry Pi OS and bare-metal kernels boot unmodified, and the board's peripherals work with the standard Linux drivers.

<p align="center">
  <img alt="Raspberry Pi OS desktop running in qemu-raspi5" src="assets/desktop.png" width="800">
</p>

## Install

Download the file for your computer and unpack it. There is nothing else to install.

| System | Download |
|---|---|
| macOS 13+ (Apple silicon) | [macos-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz) |
| macOS 13+ (Intel) | [macos-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-x86_64.tar.gz) |
| Linux (x86_64) | [linux-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-x86_64.tar.gz) |
| Linux (ARM64) | [linux-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-arm64.tar.gz) |
| Windows (x86_64) | [windows-x86_64.zip](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-windows-x86_64.zip) |

From a terminal (example for a Mac with Apple silicon):

```sh
curl -L https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz | tar xz
cd qemu-raspi5
```

On macOS, use this command rather than a browser. macOS blocks unsigned apps that a browser downloaded.

On Windows, use the Linux file inside [WSL](https://learn.microsoft.com/windows/wsl/install) to run Raspberry Pi OS. The Windows file is for running your own kernel.

## Raspberry Pi OS

QEMU boots the kernel directly, without the Pi's boot firmware, so the boot files have to be copied out of the OS image first. Install the tools for that:

```sh
brew install mtools dtc xz                               # macOS
sudo apt install mtools device-tree-compiler xz-utils    # Debian, Ubuntu, WSL
```

Download and prepare the image. This is needed only once:

```sh
curl -L https://downloads.raspberrypi.com/raspios_lite_arm64_latest | xz -d > os.img

mcopy -i os.img@@8M ::kernel_2712.img ::initramfs_2712 ::cmdline.txt ::bcm2712-rpi-5-b.dtb \
    ::overlays/bcm2712d0.dtbo ::overlays/vc4-kms-v3d-pi5.dtbo .
fdtput -r vc4-kms-v3d-pi5.dtbo /__symbols__
fdtoverlay -i bcm2712-rpi-5-b.dtb -o pi5.dtb bcm2712d0.dtbo vc4-kms-v3d-pi5.dtbo

echo "pi:$(openssl passwd -1 raspberry)" > userconf.txt
touch ssh
mcopy -i os.img@@8M userconf.txt ssh ::
./qemu-img resize -f raw os.img 4G
```

Start it, and log in as `pi` with the password `raspberry`:

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user,hostfwd=tcp:127.0.0.1:2222-:22
```

To quit, press <kbd>Ctrl</kbd>+<kbd>A</kbd>, then <kbd>X</kbd>. After a kernel update in the OS, copy the boot files out of `os.img` again and rebuild `pi5.dtb`.

### SSH

SSH is already enabled in the image prepared above. Connect from another terminal while the emulator is running:

```sh
ssh -p 2222 pi@localhost
```

### Desktop

Prepare the [desktop image](https://www.raspberrypi.com/software/operating-systems/) the same way, but resize it to `16G`. Then start it with a window, keyboard and mouse:

```sh
./qemu-system-aarch64 -M raspi5b -m 4G -serial stdio \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user -device usb-kbd -device usb-tablet
```

## Your own kernel

Kernels written in any language run as they are, be it Go, C, Rust or assembly. The debug UART is connected to the terminal.

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic -kernel kernel_2712.img
```

## Emulated hardware

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/board-dark.svg">
    <img alt="Raspberry Pi 5 board with the emulated parts labelled" src="assets/board-light.svg" width="800">
  </picture>
</p>

The HEVC hardware decoder, firmware mailbox (`vcgencmd`), random number generator, watchdog and RTC are emulated as well.

## Cameras, displays and Wi-Fi

| Device | Option | Overlay |
|---|---|---|
| Camera Module 2 | `-M raspi5b,cam1=imx219` | `imx219` |
| Touch Display 2 (7-inch) | `-M raspi5b,dsi1-panel=touch2-7inch` | `vc4-kms-dsi-ili9881-7inch` |
| Wi-Fi | `-nic user,model=bcm43455` | – |

Add the option to the command, and merge the overlay into `pi5.dtb`. For Camera Module 2:

```sh
mcopy -i os.img@@8M ::overlays/imx219.dtbo .
fdtput -r imx219.dtbo /__symbols__
fdtoverlay -i pi5.dtb -o pi5.dtb imx219.dtbo
```

To see all board options, run `./qemu-system-aarch64 -M raspi5b,help`.

## Limits

- Speed and timing differ from a real Pi 5. Measure performance on the real board.
- Wi-Fi and Bluetooth connect to virtual devices and do not use real radio.
- The boot firmware does not run, so `config.txt` has no effect.
- Snapshots (saving and restoring a running machine) are not supported.
- The Bluetooth LDAC codec and the AI Camera's on-sensor inference are not supported.

## Build from source

This is for macOS. On Linux, install the packages from [QEMU's list](https://wiki.qemu.org/Hosts/Linux) instead of using `brew`.

```sh
brew install ninja pkg-config glib pixman libslirp

git clone --depth 1 https://github.com/jeonghyeon-net/qemu-raspi5 && cd qemu-raspi5
mkdir build && cd build
../configure --target-list=aarch64-softmmu --enable-slirp
ninja
```

## Documentation

- [Raspberry Pi boards in QEMU](../docs/system/arm/raspi.rst)
- [Camera](../docs/raspi5b-camera.md)
- [Displays](../docs/raspi5b-displays.md)
- [Audio, DMA and SPI](../docs/raspi5b-audio.md)
- [HEVC decoder](../docs/raspi5b-hevc.md)

## License

Like QEMU, this project is released under the [GNU General Public License, version 2](../COPYING). Individual files may carry other compatible licenses; see [LICENSE](../LICENSE).

This is an unofficial project, not affiliated with QEMU or Raspberry Pi Ltd. Raspberry Pi is a trademark of Raspberry Pi Ltd.
