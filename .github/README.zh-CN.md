<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/banner-dark.svg">
    <img alt="qemu-raspi5" src="assets/banner-light.svg" width="800">
  </picture>
</p>

<p align="center">在你的电脑上运行树莓派 5</p>

<p align="center"><a href="README.md">English</a> · <a href="README.ko.md">한국어</a> · <a href="README.ja.md">日本語</a> · <b>简体中文</b> · <a href="README.zh-TW.md">繁體中文</a></p>

本项目为 QEMU 11.2.0 增加了树莓派 5 开发板。Raspberry Pi OS 和裸机内核无需修改即可启动，板载设备使用 Linux 自带的驱动程序即可工作。

<p align="center">
  <img alt="在 qemu-raspi5 中运行的 Raspberry Pi OS 桌面" src="assets/desktop.png" width="800">
</p>

## 安装

下载适合你电脑的文件并解压即可，无需安装其他软件。

| 系统 | 下载 |
|---|---|
| macOS 13+ (Apple silicon) | [macos-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz) |
| macOS 13+ (Intel) | [macos-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-x86_64.tar.gz) |
| Linux (x86_64) | [linux-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-x86_64.tar.gz) |
| Linux (ARM64) | [linux-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-arm64.tar.gz) |
| Windows (x86_64) | [windows-x86_64.zip](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-windows-x86_64.zip) |

在终端中下载（以搭载 Apple 芯片的 Mac 为例）：

```sh
curl -L https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz | tar xz
cd qemu-raspi5
```

在 macOS 上，请使用上面的命令，不要用浏览器下载。macOS 会阻止运行通过浏览器下载的未签名应用。

要在 Windows 上运行 Raspberry Pi OS，请在 [WSL](https://learn.microsoft.com/windows/wsl/install) 中使用 Linux 版文件。Windows 版文件用于运行你自己的内核。

## Raspberry Pi OS

QEMU 不经过树莓派的启动固件，而是直接启动内核，因此需要先从系统镜像中取出启动文件。请先安装所需工具：

```sh
brew install mtools dtc xz                               # macOS
sudo apt install mtools device-tree-compiler xz-utils    # Debian, Ubuntu, WSL
```

下载并准备镜像，只需操作一次：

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

启动后，使用用户名 `pi` 和密码 `raspberry` 登录：

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user,hostfwd=tcp:127.0.0.1:2222-:22
```

要退出，请先按 <kbd>Ctrl</kbd>+<kbd>A</kbd>，再按 <kbd>X</kbd>。 在系统中更新内核后，请从 `os.img` 中重新取出启动文件，并重新生成 `pi5.dtb`。

### SSH

上面准备的镜像已经启用 SSH。保持模拟器运行，在另一个终端中连接：

```sh
ssh -p 2222 pi@localhost
```

### 桌面

[桌面版镜像](https://www.raspberrypi.com/software/operating-systems/)的准备方法相同，只需将大小改为 `16G`。然后带上窗口、键盘和鼠标启动：

```sh
./qemu-system-aarch64 -M raspi5b -m 4G -serial stdio \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user -device usb-kbd -device usb-tablet
```

## 运行自己的内核

无论使用 Go、C、Rust 还是汇编编写，内核都可以直接运行。调试串口会连接到终端。

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic -kernel kernel_2712.img
```

## 支持的硬件

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/board-dark.svg">
    <img alt="标注了模拟部件的树莓派 5 开发板" src="assets/board-light.svg" width="800">
  </picture>
</p>

同时支持 HEVC 硬件解码器、固件邮箱（`vcgencmd`）、随机数生成器、看门狗和 RTC。

## 摄像头、显示屏和 Wi-Fi

| 设备 | 选项 | 设备树叠加层 |
|---|---|---|
| 摄像头模块 2 | `-M raspi5b,cam1=imx219` | `imx219` |
| 触摸显示屏 2（7 英寸） | `-M raspi5b,dsi1-panel=touch2-7inch` | `vc4-kms-dsi-ili9881-7inch` |
| Wi-Fi | `-nic user,model=bcm43455` | – |

在启动命令中加入选项，并将叠加层合并到 `pi5.dtb`。以摄像头模块 2 为例：

```sh
mcopy -i os.img@@8M ::overlays/imx219.dtbo .
fdtput -r imx219.dtbo /__symbols__
fdtoverlay -i pi5.dtb -o pi5.dtb imx219.dtbo
```

运行 `./qemu-system-aarch64 -M raspi5b,help` 可查看开发板的全部选项。

## 局限

- 速度和时序与真实的树莓派 5 不同，请在真机上测量性能。
- Wi-Fi 和蓝牙连接的是虚拟设备，不使用真实的无线电。
- 不运行启动固件，因此 `config.txt` 中的设置不会生效。
- 不支持快照（保存和恢复运行状态）。
- 不支持蓝牙 LDAC 编解码器和 AI 摄像头的传感器端推理。

## 从源码编译

以下步骤适用于 macOS。在 Linux 上，请改为安装 [QEMU 文档](https://wiki.qemu.org/Hosts/Linux)中列出的软件包，而不使用 `brew`。

```sh
brew install ninja pkg-config glib pixman libslirp

git clone --depth 1 https://github.com/jeonghyeon-net/qemu-raspi5 && cd qemu-raspi5
mkdir build && cd build
../configure --target-list=aarch64-softmmu --enable-slirp
ninja
```

## 文档

- [QEMU 中的树莓派开发板](../docs/system/arm/raspi.rst)
- [摄像头](../docs/raspi5b-camera.md)
- [显示屏](../docs/raspi5b-displays.md)
- [音频、DMA 和 SPI](../docs/raspi5b-audio.md)
- [HEVC 解码器](../docs/raspi5b-hevc.md)

## 许可证

与 QEMU 一样，本项目以 [GNU 通用公共许可证第 2 版](../COPYING)发布。部分文件采用与之兼容的其他许可证，详见 [LICENSE](../LICENSE)。

本项目为非官方项目，与 QEMU 项目及 Raspberry Pi Ltd 无关。Raspberry Pi 是 Raspberry Pi Ltd 的商标。
