<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/banner-dark.svg">
    <img alt="qemu-raspi5" src="assets/banner-light.svg" width="800">
  </picture>
</p>

<p align="center">Raspberry Pi 5 のソフトウェアを手元のコンピューターで。</p>

<p align="center"><a href="README.md">English</a> · <a href="README.ko.md">한국어</a> · <b>日本語</b> · <a href="README.zh-CN.md">简体中文</a> · <a href="README.zh-TW.md">繁體中文</a></p>

QEMU 11.2.0 に Raspberry Pi 5 を追加したフォークです。無改造の Raspberry Pi OS とベアメタルカーネルが起動し、ボード上のデバイスは Linux の標準ドライバーで動作します。

<p align="center">
  <img alt="qemu-raspi5 で動作する Raspberry Pi OS デスクトップ" src="assets/desktop.png" width="800">
</p>

## インストール

お使いのコンピューターに合うファイルをダウンロードして展開してください。エミュレーターの実行にほかに必要なものはありません。

| システム | ダウンロード |
|---|---|
| macOS 13+ (Apple silicon) | [macos-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz) |
| macOS 13+ (Intel) | [macos-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-x86_64.tar.gz) |
| Linux (x86_64) | [linux-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-x86_64.tar.gz) |
| Linux (ARM64) | [linux-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-arm64.tar.gz) |
| Windows (x86_64) | [windows-x86_64.zip](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-windows-x86_64.zip) |

ターミナルからも取得できます。以下は Apple シリコン搭載 Mac の例です。

```sh
curl -L https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz | tar xz
cd qemu-raspi5
```

macOS はブラウザーで取得した未署名のアプリをブロックするため、ターミナルのコマンドを使ってください。

Windows では、[WSL](https://learn.microsoft.com/windows/wsl/install) 上で Linux 版を使って以下のコマンドを実行してください。Windows 版はカーネルを直接実行するためのものです。

## Raspberry Pi OS

QEMU は Pi のブートファームウェアが処理を終えた時点から始まるため、まずイメージから起動ファイルを取り出します。`mtools` と `dtc` が必要です（`brew install mtools dtc xz` または `sudo apt install mtools device-tree-compiler xz-utils`）。

イメージをダウンロードして準備します。最初の一度だけです。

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

起動して `pi` / `raspberry` でログインします。

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user,hostfwd=tcp:127.0.0.1:2222-:22
```

終了するには <kbd>Ctrl</kbd>+<kbd>A</kbd> のあとに <kbd>X</kbd> を押します。 OS 内でカーネルを更新したら、上の `mcopy` と `fdtoverlay` のコマンドで起動ファイルを取り出し直してください。

### SSH

上で準備したイメージは SSH が有効です。エミュレーターの実行中に接続します。

```sh
ssh -p 2222 pi@localhost
```

### デスクトップ

[デスクトップ版イメージ](https://www.raspberrypi.com/software/operating-systems/)を使い、サイズ変更の手順で `16G` を指定してから、ウィンドウ、キーボード、マウス付きで起動します。

```sh
./qemu-system-aarch64 -M raspi5b -m 4G -serial stdio \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user -device usb-kbd -device usb-tablet
```

## 自作カーネル

Go、C、Rust、アセンブリなど、どの言語で書いたカーネルイメージもそのまま動きます。デバッグ UART がターミナルにつながります。

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic -kernel kernel_2712.img
```

## 対応ハードウェア

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/board-dark.svg">
    <img alt="エミュレートする部品を示した Raspberry Pi 5 ボード" src="assets/board-light.svg" width="800">
  </picture>
</p>

このほか、HEVC ハードウェアデコーダー、ファームウェアのメールボックス（`vcgencmd`）、ハードウェア乱数生成器、ウォッチドッグ、RTC にも対応しています。

## ハードウェアの追加

| デバイス | オプション | オーバーレイ |
|---|---|---|
| Pisound | `-M raspi5b,hat=pisound` | `pisound` |
| カメラモジュール 2 | `-M raspi5b,cam1=imx219` | `imx219` |
| タッチディスプレイ | `-M raspi5b,dsi1-panel=7inch` | `vc4-kms-dsi-7inch` |
| Wi-Fi ネットワーク | `-nic user,model=bcm43455` |  |

オーバーレイは上と同じく `fdtoverlay` で `pi5.dtb` に適用します。ボードの全オプションは `-M raspi5b,help` で確認できます。

## 制限事項

- 速度とタイミングは実機の Pi 5 と異なります。性能は実機で測定してください。
- Wi-Fi と Bluetooth は仮想デバイスと通信し、実際の電波は使いません。
- ブートファームウェアは実行されないため、`config.txt` は自動では適用されません。
- 実行状態の保存と復元（スナップショット）には対応していません。
- LDAC オーディオと AI カメラのセンサー内推論には対応していません。
- Pisound は実機のボードと照合した検証を行っていません。

## ソースからビルド

必要なパッケージをインストールしてビルドします。以下は macOS の例です。Linux は [QEMU のドキュメント](https://wiki.qemu.org/Hosts/Linux)を参照してください。

```sh
brew install ninja pkg-config glib pixman libslirp

git clone --depth 1 https://github.com/jeonghyeon-net/qemu-raspi5 && cd qemu-raspi5
mkdir build && cd build
../configure --target-list=aarch64-softmmu --enable-slirp
ninja
```

## ドキュメント

- [Raspberry Pi マシン](../docs/system/arm/raspi.rst)
- [カメラ](../docs/raspi5b-camera.md)
- [ディスプレイ](../docs/raspi5b-displays.md)
- [オーディオと Pisound](../docs/raspi5b-audio-integration.md)
- [HEVC デコーダー](../docs/raspi5b-hevc.md)

## ライセンス

QEMU と同じ GPL-2.0 です。QEMU プロジェクトおよび Raspberry Pi Ltd とは関係ありません。
