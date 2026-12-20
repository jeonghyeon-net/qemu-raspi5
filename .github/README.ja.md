<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/banner-dark.svg">
    <img alt="qemu-raspi5" src="assets/banner-light.svg" width="800">
  </picture>
</p>

<p align="center">Raspberry Pi 5 をあなたのコンピューターで</p>

<p align="center"><a href="README.md">English</a> · <a href="README.ko.md">한국어</a> · <b>日本語</b> · <a href="README.zh-CN.md">简体中文</a> · <a href="README.zh-TW.md">繁體中文</a></p>

QEMU 11.2.0 に Raspberry Pi 5 のボードを追加しました。Raspberry Pi OS やベアメタルカーネルを変更なしで起動でき、ボード上のデバイスは Linux の標準ドライバーで動作します。

<p align="center">
  <img alt="qemu-raspi5 で動作する Raspberry Pi OS デスクトップ" src="assets/desktop.png" width="800">
</p>

## インストール

お使いのコンピューターに合うファイルをダウンロードして展開するだけです。ほかにインストールするものはありません。

| システム | ダウンロード |
|---|---|
| macOS 13+ (Apple silicon) | [macos-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz) |
| macOS 13+ (Intel) | [macos-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-x86_64.tar.gz) |
| Linux (x86_64) | [linux-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-x86_64.tar.gz) |
| Linux (ARM64) | [linux-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-arm64.tar.gz) |
| Windows (x86_64) | [windows-x86_64.zip](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-windows-x86_64.zip) |

ターミナルでは次のように取得します（Apple シリコン搭載 Mac の例）。

```sh
curl -L https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz | tar xz
cd qemu-raspi5
```

macOS では、ブラウザーではなくこのコマンドを使ってください。ブラウザーでダウンロードした未署名のアプリは macOS にブロックされます。

Windows で Raspberry Pi OS を動かすには、[WSL](https://learn.microsoft.com/windows/wsl/install) で Linux 用のファイルを使ってください。Windows 用のファイルは自作カーネルの実行に使います。

## Raspberry Pi OS

QEMU は Pi のブートファームウェアを使わず、カーネルを直接起動します。そのため、先に OS イメージから起動ファイルを取り出す必要があります。必要なツールをインストールします。

```sh
brew install mtools dtc xz                               # macOS
sudo apt install mtools device-tree-compiler xz-utils    # Debian, Ubuntu, WSL
```

イメージをダウンロードして準備します。この作業は最初の一度だけです。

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

起動したら、ユーザー名 `pi`、パスワード `raspberry` でログインします。

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user,hostfwd=tcp:127.0.0.1:2222-:22
```

終了するには、<kbd>Ctrl</kbd>+<kbd>A</kbd> に続けて <kbd>X</kbd> を押します。 OS でカーネルを更新したら、`os.img` から起動ファイルを取り出し直し、`pi5.dtb` も作り直してください。

### SSH

上で準備したイメージでは SSH がすでに有効です。エミュレーターを動かしたまま、別のターミナルから接続します。

```sh
ssh -p 2222 pi@localhost
```

### デスクトップ

[デスクトップ版のイメージ](https://www.raspberrypi.com/software/operating-systems/)も同じ手順で準備し、サイズだけ `16G` にします。そのあと、ウィンドウ、キーボード、マウスを付けて起動します。

```sh
./qemu-system-aarch64 -M raspi5b -m 4G -serial stdio \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user -device usb-kbd -device usb-tablet
```

## 自作カーネル

Go、C、Rust、アセンブリなど、どの言語で書いたカーネルもそのまま動きます。デバッグ UART はターミナルにつながります。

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

HEVC ハードウェアデコーダー、ファームウェアのメールボックス（`vcgencmd`）、乱数生成器、ウォッチドッグ、RTC にも対応しています。

## カメラ、ディスプレイ、Wi-Fi

| デバイス | オプション | オーバーレイ |
|---|---|---|
| カメラモジュール 2 | `-M raspi5b,cam1=imx219` | `imx219` |
| タッチディスプレイ 2（7 インチ） | `-M raspi5b,dsi1-panel=touch2-7inch` | `vc4-kms-dsi-ili9881-7inch` |
| Wi-Fi | `-nic user,model=bcm43455` | – |

起動コマンドにオプションを追加し、オーバーレイを `pi5.dtb` に適用します。カメラモジュール 2 の場合は次のとおりです。

```sh
mcopy -i os.img@@8M ::overlays/imx219.dtbo .
fdtput -r imx219.dtbo /__symbols__
fdtoverlay -i pi5.dtb -o pi5.dtb imx219.dtbo
```

ボードの全オプションは `./qemu-system-aarch64 -M raspi5b,help` で確認できます。

## 制限事項

- 速度とタイミングは実機の Pi 5 と異なります。性能は実機で測定してください。
- Wi-Fi と Bluetooth は仮想デバイスに接続し、実際の電波は使いません。
- ブートファームウェアを実行しないため、`config.txt` の設定は反映されません。
- スナップショット（実行状態の保存と復元）には対応していません。
- Bluetooth の LDAC コーデックと、AI カメラのセンサー内推論には対応していません。

## ソースからビルド

macOS での手順です。Linux では `brew` の代わりに、[QEMU のドキュメント](https://wiki.qemu.org/Hosts/Linux)にあるパッケージをインストールしてください。

```sh
brew install ninja pkg-config glib pixman libslirp

git clone --depth 1 https://github.com/jeonghyeon-net/qemu-raspi5 && cd qemu-raspi5
mkdir build && cd build
../configure --target-list=aarch64-softmmu --enable-slirp
ninja
```

## ドキュメント

- [QEMU の Raspberry Pi ボード](../docs/system/arm/raspi.rst)
- [カメラ](../docs/raspi5b-camera.md)
- [ディスプレイ](../docs/raspi5b-displays.md)
- [オーディオ、DMA、SPI](../docs/raspi5b-audio.md)
- [HEVC デコーダー](../docs/raspi5b-hevc.md)

## ライセンス

QEMU と同じく [GNU General Public License バージョン 2](../COPYING) で配布しています。一部のファイルには互換性のある別のライセンスが適用されます。詳しくは [LICENSE](../LICENSE) をご覧ください。

本プロジェクトは非公式のもので、QEMU プロジェクトおよび Raspberry Pi Ltd とは関係ありません。Raspberry Pi は Raspberry Pi Ltd の商標です。
