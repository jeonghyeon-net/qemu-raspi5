<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/banner-dark.svg">
    <img alt="qemu-raspi5" src="assets/banner-light.svg" width="800">
  </picture>
</p>

<p align="center">在你的電腦上執行樹莓派 5</p>

<p align="center"><a href="README.md">English</a> · <a href="README.ko.md">한국어</a> · <a href="README.ja.md">日本語</a> · <a href="README.zh-CN.md">简体中文</a> · <b>繁體中文</b></p>

本專案為 QEMU 11.2.0 加入了樹莓派 5 開發板。Raspberry Pi OS 與裸機核心不需修改即可開機，板上裝置使用 Linux 內建的驅動程式即可運作。

<p align="center">
  <img alt="在 qemu-raspi5 中執行的 Raspberry Pi OS 桌面" src="assets/desktop.png" width="800">
</p>

## 安裝

下載適合你電腦的檔案並解壓縮即可，不需要安裝其他軟體。

| 系統 | 下載 |
|---|---|
| macOS 13+ (Apple silicon) | [macos-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz) |
| macOS 13+ (Intel) | [macos-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-x86_64.tar.gz) |
| Linux (x86_64) | [linux-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-x86_64.tar.gz) |
| Linux (ARM64) | [linux-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-arm64.tar.gz) |
| Windows (x86_64) | [windows-x86_64.zip](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-windows-x86_64.zip) |

在終端機中下載（以搭載 Apple 晶片的 Mac 為例）：

```sh
curl -L https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz | tar xz
cd qemu-raspi5
```

在 macOS 上，請使用上面的指令，不要用瀏覽器下載。macOS 會阻擋透過瀏覽器下載的未簽署應用程式。

若要在 Windows 上執行 Raspberry Pi OS，請在 [WSL](https://learn.microsoft.com/windows/wsl/install) 中使用 Linux 版檔案。Windows 版檔案用於執行你自己的核心。

## Raspberry Pi OS

QEMU 不經過樹莓派的開機韌體，而是直接啟動核心，因此需要先從系統映像檔取出開機檔案。請先安裝所需工具：

```sh
brew install mtools dtc xz                               # macOS
sudo apt install mtools device-tree-compiler xz-utils    # Debian, Ubuntu, WSL
```

下載並準備映像檔，只需操作一次：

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

啟動後，以使用者名稱 `pi` 與密碼 `raspberry` 登入：

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user,hostfwd=tcp:127.0.0.1:2222-:22
```

若要結束，請先按 <kbd>Ctrl</kbd>+<kbd>A</kbd>，再按 <kbd>X</kbd>。 在系統中更新核心後，請從 `os.img` 重新取出開機檔案，並重新產生 `pi5.dtb`。

### SSH

上面準備的映像檔已經啟用 SSH。讓模擬器保持執行，從另一個終端機連線：

```sh
ssh -p 2222 pi@localhost
```

### 桌面

[桌面版映像檔](https://www.raspberrypi.com/software/operating-systems/)的準備方式相同，只需將大小改為 `16G`。接著加上視窗、鍵盤與滑鼠啟動：

```sh
./qemu-system-aarch64 -M raspi5b -m 4G -serial stdio \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user -device usb-kbd -device usb-tablet
```

## 執行自己的核心

不論以 Go、C、Rust 或組合語言撰寫，核心都能直接執行。除錯序列埠會連接到終端機。

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic -kernel kernel_2712.img
```

## 支援的硬體

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/board-dark.svg">
    <img alt="標示了模擬元件的樹莓派 5 開發板" src="assets/board-light.svg" width="800">
  </picture>
</p>

同時支援 HEVC 硬體解碼器、韌體信箱（`vcgencmd`）、亂數產生器、看門狗與 RTC。

## 相機、顯示器與 Wi-Fi

| 裝置 | 選項 | 裝置樹覆疊 |
|---|---|---|
| 相機模組 2 | `-M raspi5b,cam1=imx219` | `imx219` |
| 觸控顯示器 2（7 吋） | `-M raspi5b,dsi1-panel=touch2-7inch` | `vc4-kms-dsi-ili9881-7inch` |
| Wi-Fi | `-nic user,model=bcm43455` | – |

在啟動指令中加入選項，並將覆疊合併至 `pi5.dtb`。以相機模組 2 為例：

```sh
mcopy -i os.img@@8M ::overlays/imx219.dtbo .
fdtput -r imx219.dtbo /__symbols__
fdtoverlay -i pi5.dtb -o pi5.dtb imx219.dtbo
```

執行 `./qemu-system-aarch64 -M raspi5b,help` 可查看開發板的所有選項。

## 限制

- 速度與時序和真實的樹莓派 5 不同，請在實機上測量效能。
- Wi-Fi 與藍牙連接的是虛擬裝置，不使用真實的無線電。
- 不執行開機韌體，因此 `config.txt` 中的設定不會生效。
- 不支援快照（儲存與還原執行狀態）。
- 不支援藍牙 LDAC 編解碼器與 AI 相機的感測器端推論。

## 從原始碼編譯

以下步驟適用於 macOS。在 Linux 上，請改為安裝 [QEMU 文件](https://wiki.qemu.org/Hosts/Linux)中列出的套件，而不使用 `brew`。

```sh
brew install ninja pkg-config glib pixman libslirp

git clone --depth 1 https://github.com/jeonghyeon-net/qemu-raspi5 && cd qemu-raspi5
mkdir build && cd build
../configure --target-list=aarch64-softmmu --enable-slirp
ninja
```

## 文件

- [QEMU 中的樹莓派開發板](../docs/system/arm/raspi.rst)
- [相機](../docs/raspi5b-camera.md)
- [顯示器](../docs/raspi5b-displays.md)
- [音訊、DMA 與 SPI](../docs/raspi5b-audio.md)
- [HEVC 解碼器](../docs/raspi5b-hevc.md)

## 授權條款

與 QEMU 相同，本專案以 [GNU 通用公共授權條款第 2 版](../COPYING)發布。部分檔案採用與其相容的其他授權，詳見 [LICENSE](../LICENSE)。

本專案為非官方專案，與 QEMU 專案及 Raspberry Pi Ltd 無關。Raspberry Pi 是 Raspberry Pi Ltd 的商標。
