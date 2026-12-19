<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/banner-dark.svg">
    <img alt="qemu-raspi5" src="assets/banner-light.svg" width="800">
  </picture>
</p>

<p align="center">在你的电脑上运行树莓派 5 软件。</p>

<p align="center"><a href="README.md">English</a> · <a href="README.ko.md">한국어</a> · <a href="README.ja.md">日本語</a> · <b>简体中文</b> · <a href="README.zh-TW.md">繁體中文</a></p>

这是加入了树莓派 5 机型的 QEMU 11.2.0 分支。无需修改即可启动 Raspberry Pi OS 和裸机内核，板载设备由 Linux 自带驱动直接驱动。

<p align="center">
  <img alt="在 qemu-raspi5 中运行的 Raspberry Pi OS 桌面" src="assets/desktop.png" width="800">
</p>

## 安装

下载适合你电脑的文件并解压即可，运行模拟器不需要其他软件。

| 系统 | 下载 |
|---|---|
| macOS 13+ (Apple silicon) | [macos-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz) |
| macOS 13+ (Intel) | [macos-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-x86_64.tar.gz) |
| Linux (x86_64) | [linux-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-x86_64.tar.gz) |
| Linux (ARM64) | [linux-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-arm64.tar.gz) |
| Windows (x86_64) | [windows-x86_64.zip](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-windows-x86_64.zip) |

也可以在终端中下载，以下以 Apple 芯片的 Mac 为例：

```sh
curl -L https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz | tar xz
cd qemu-raspi5
```

macOS 会阻止通过浏览器下载的未签名应用，请使用终端命令下载。

在 Windows 上，请在 [WSL](https://learn.microsoft.com/windows/wsl/install) 中使用 Linux 版运行以下命令。Windows 版用于直接运行内核。

## Raspberry Pi OS

QEMU 从树莓派启动固件完成工作之后开始运行，因此需要先从镜像中取出启动文件。需要 `mtools` 和 `dtc`（`brew install mtools dtc xz` 或 `sudo apt install mtools device-tree-compiler xz-utils`）。

下载并准备镜像，只需执行一次：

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

启动，并使用 `pi` / `raspberry` 登录：

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user,hostfwd=tcp:127.0.0.1:2222-:22
```

先按 <kbd>Ctrl</kbd>+<kbd>A</kbd>，再按 <kbd>X</kbd> 即可退出。 在系统内更新内核后，请用上面的 `mcopy` 和 `fdtoverlay` 命令重新取出启动文件。

### SSH

上面准备的镜像已启用 SSH。在模拟器运行时连接：

```sh
ssh -p 2222 pi@localhost
```

### 桌面

使用[桌面版镜像](https://www.raspberrypi.com/software/operating-systems/)，在调整大小时指定 `16G`，然后连同窗口、键盘和鼠标一起启动：

```sh
./qemu-system-aarch64 -M raspi5b -m 4G -serial stdio \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user -device usb-kbd -device usb-tablet
```

## 自己的内核

无论用 Go、C、Rust 还是汇编编写，内核镜像都可以直接运行。调试串口会连接到终端。

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic -kernel kernel_2712.img
```

## 支持的硬件

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/board-dark.svg">
    <img alt="标注了模拟部件的树莓派 5 电路板" src="assets/board-light.svg" width="800">
  </picture>
</p>

此外还支持 HEVC 硬件解码器、固件邮箱（`vcgencmd`）、硬件随机数生成器、看门狗和 RTC。

## 添加硬件

| 设备 | 选项 | 设备树叠加层 |
|---|---|---|
| Pisound | `-M raspi5b,hat=pisound` | `pisound` |
| 摄像头模块 2 | `-M raspi5b,cam1=imx219` | `imx219` |
| 触摸显示屏 | `-M raspi5b,dsi1-panel=7inch` | `vc4-kms-dsi-7inch` |
| Wi-Fi 网络 | `-nic user,model=bcm43455` |  |

按上述方法用 `fdtoverlay` 将叠加层合并到 `pi5.dtb`。`-M raspi5b,help` 会列出所有开发板选项。

## 局限

- 速度和时序与真实的树莓派 5 不同，性能请在真机上测量。
- Wi-Fi 和蓝牙只与虚拟设备通信，不使用真实的无线电。
- 不运行启动固件，因此 `config.txt` 不会自动生效。
- 不支持保存和恢复运行状态（快照）。
- 不支持 LDAC 音频和 AI 摄像头的传感器端推理。
- Pisound 未与实体扩展板对照验证。

## 从源码编译

安装依赖后编译。以下以 macOS 为例，Linux 请参阅 [QEMU 文档](https://wiki.qemu.org/Hosts/Linux)。

```sh
brew install ninja pkg-config glib pixman libslirp

git clone --depth 1 https://github.com/jeonghyeon-net/qemu-raspi5 && cd qemu-raspi5
mkdir build && cd build
../configure --target-list=aarch64-softmmu --enable-slirp
ninja
```

## 文档

- [树莓派机型](../docs/system/arm/raspi.rst)
- [摄像头](../docs/raspi5b-camera.md)
- [显示](../docs/raspi5b-displays.md)
- [音频与 Pisound](../docs/raspi5b-audio-integration.md)
- [HEVC 解码器](../docs/raspi5b-hevc.md)

## 许可证

与 QEMU 相同，采用 GPL-2.0。本项目与 QEMU 项目及 Raspberry Pi Ltd 无关。
