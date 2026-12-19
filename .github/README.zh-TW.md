<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/banner-dark.svg">
    <img alt="qemu-raspi5" src="assets/banner-light.svg" width="800">
  </picture>
</p>

<p align="center">在你的電腦上執行樹莓派 5 軟體。</p>

<p align="center"><a href="README.md">English</a> · <a href="README.ko.md">한국어</a> · <a href="README.ja.md">日本語</a> · <a href="README.zh-CN.md">简体中文</a> · <b>繁體中文</b></p>

這是加入樹莓派 5 機型的 QEMU 11.2.0 分支。不必修改即可啟動 Raspberry Pi OS 與裸機核心，板上裝置由 Linux 內建驅動程式直接驅動。

<p align="center">
  <img alt="在 qemu-raspi5 中執行的 Raspberry Pi OS 桌面" src="assets/desktop.png" width="800">
</p>

## 安裝

下載適合你電腦的檔案並解壓縮即可，執行模擬器不需要其他軟體。

| 系統 | 下載 |
|---|---|
| macOS 13+ (Apple silicon) | [macos-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz) |
| macOS 13+ (Intel) | [macos-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-x86_64.tar.gz) |
| Linux (x86_64) | [linux-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-x86_64.tar.gz) |
| Linux (ARM64) | [linux-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-arm64.tar.gz) |
| Windows (x86_64) | [windows-x86_64.zip](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-windows-x86_64.zip) |

也可以在終端機下載，以下以 Apple 晶片的 Mac 為例：

```sh
curl -L https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz | tar xz
cd qemu-raspi5
```

macOS 會封鎖透過瀏覽器下載的未簽署應用程式，請使用終端機指令下載。

在 Windows 上，請於 [WSL](https://learn.microsoft.com/windows/wsl/install) 中使用 Linux 版執行以下指令。Windows 版用於直接執行核心。

## Raspberry Pi OS

QEMU 從樹莓派開機韌體完成工作之後開始執行，因此需要先從映像檔取出開機檔案。需要 `mtools` 與 `dtc`（`brew install mtools dtc xz` 或 `sudo apt install mtools device-tree-compiler xz-utils`）。

下載並準備映像檔，只需執行一次：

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

開機，並以 `pi` / `raspberry` 登入：

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user,hostfwd=tcp:127.0.0.1:2222-:22
```

先按 <kbd>Ctrl</kbd>+<kbd>A</kbd>，再按 <kbd>X</kbd> 即可結束。 在系統內更新核心後，請用上面的 `mcopy` 與 `fdtoverlay` 指令重新取出開機檔案。

### SSH

上面準備的映像檔已啟用 SSH。在模擬器執行時連線：

```sh
ssh -p 2222 pi@localhost
```

### 桌面

使用[桌面版映像檔](https://www.raspberrypi.com/software/operating-systems/)，在調整大小時指定 `16G`，再連同視窗、鍵盤與滑鼠一起開機：

```sh
./qemu-system-aarch64 -M raspi5b -m 4G -serial stdio \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user -device usb-kbd -device usb-tablet
```

## 自己的核心

無論以 Go、C、Rust 或組合語言撰寫，核心映像檔都能直接執行。除錯序列埠會連接到終端機。

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic -kernel kernel_2712.img
```

## 支援的硬體

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/board-dark.svg">
    <img alt="標示了模擬元件的樹莓派 5 電路板" src="assets/board-light.svg" width="800">
  </picture>
</p>

此外也支援 HEVC 硬體解碼器、韌體信箱（`vcgencmd`）、硬體亂數產生器、看門狗與 RTC。

## 加入硬體

| 裝置 | 選項 | 裝置樹覆疊 |
|---|---|---|
| Pisound | `-M raspi5b,hat=pisound` | `pisound` |
| 相機模組 2 | `-M raspi5b,cam1=imx219` | `imx219` |
| 觸控顯示器 | `-M raspi5b,dsi1-panel=7inch` | `vc4-kms-dsi-7inch` |
| Wi-Fi 網路 | `-nic user,model=bcm43455` |  |

依上述方式以 `fdtoverlay` 將覆疊合併至 `pi5.dtb`。`-M raspi5b,help` 會列出所有開發板選項。

## 限制

- 速度與時序和真實的樹莓派 5 不同，效能請在實機上測量。
- Wi-Fi 與藍牙只與虛擬裝置通訊，不使用真實的無線電。
- 不執行開機韌體，因此 `config.txt` 不會自動套用。
- 不支援儲存與還原執行狀態（快照）。
- 不支援 LDAC 音訊與 AI 相機的感測器端推論。
- Pisound 未與實體擴充板對照驗證。

## 從原始碼編譯

安裝相依套件後編譯。以下以 macOS 為例，Linux 請參閱 [QEMU 文件](https://wiki.qemu.org/Hosts/Linux)。

```sh
brew install ninja pkg-config glib pixman libslirp

git clone --depth 1 https://github.com/jeonghyeon-net/qemu-raspi5 && cd qemu-raspi5
mkdir build && cd build
../configure --target-list=aarch64-softmmu --enable-slirp
ninja
```

## 文件

- [樹莓派機型](../docs/system/arm/raspi.rst)
- [相機](../docs/raspi5b-camera.md)
- [顯示](../docs/raspi5b-displays.md)
- [音訊與 Pisound](../docs/raspi5b-audio-integration.md)
- [HEVC 解碼器](../docs/raspi5b-hevc.md)

## 授權條款

與 QEMU 相同，採用 GPL-2.0。本專案與 QEMU 專案及 Raspberry Pi Ltd 無關。
