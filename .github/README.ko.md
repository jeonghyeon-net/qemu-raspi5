<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/banner-dark.svg">
    <img alt="qemu-raspi5" src="assets/banner-light.svg" width="800">
  </picture>
</p>

<p align="center">내 컴퓨터에서 라즈베리파이 5 소프트웨어를 실행하세요.</p>

<p align="center"><a href="README.md">English</a> · <b>한국어</b> · <a href="README.ja.md">日本語</a> · <a href="README.zh-CN.md">简体中文</a> · <a href="README.zh-TW.md">繁體中文</a></p>

QEMU 11.2.0에 라즈베리파이 5를 추가한 포크입니다. 수정하지 않은 Raspberry Pi OS와 베어메탈 커널이 부팅되고, 보드의 장치들은 리눅스 기본 드라이버로 동작합니다.

<p align="center">
  <img alt="qemu-raspi5에서 실행 중인 Raspberry Pi OS 데스크톱" src="assets/desktop.png" width="800">
</p>

## 설치

사용하는 컴퓨터에 맞는 파일을 받아 압축을 푸세요. 에뮬레이터 실행에 더 필요한 것은 없습니다.

| 시스템 | 다운로드 |
|---|---|
| macOS 13+ (Apple silicon) | [macos-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz) |
| macOS 13+ (인텔) | [macos-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-x86_64.tar.gz) |
| Linux (x86_64) | [linux-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-x86_64.tar.gz) |
| Linux (ARM64) | [linux-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-arm64.tar.gz) |
| Windows (x86_64) | [windows-x86_64.zip](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-windows-x86_64.zip) |

터미널에서 받을 수도 있습니다. 아래는 Apple 칩 Mac의 예입니다.

```sh
curl -L https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz | tar xz
cd qemu-raspi5
```

macOS는 브라우저로 받은 서명되지 않은 앱을 차단하므로 터미널 명령으로 받으세요.

Windows에서는 [WSL](https://learn.microsoft.com/windows/wsl/install)에서 Linux용 파일로 아래 명령을 실행하세요. Windows용 파일은 커널을 직접 실행할 때 사용합니다.

## Raspberry Pi OS

QEMU는 Pi의 부팅 펌웨어가 할 일을 마친 시점부터 시작하므로, 먼저 이미지에서 부팅 파일을 꺼냅니다. `mtools`와 `dtc`가 필요합니다(`brew install mtools dtc xz` 또는 `sudo apt install mtools device-tree-compiler xz-utils`).

이미지를 받아 준비합니다. 처음 한 번만 하면 됩니다.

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

부팅하고 `pi` / `raspberry`로 로그인합니다.

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user,hostfwd=tcp:127.0.0.1:2222-:22
```

<kbd>Ctrl</kbd>+<kbd>A</kbd>를 누른 뒤 <kbd>X</kbd>를 누르면 종료됩니다. OS 안에서 커널을 업데이트했다면 위의 `mcopy`와 `fdtoverlay` 명령으로 부팅 파일을 다시 꺼내세요.

### SSH

위에서 준비한 이미지는 SSH가 켜져 있습니다. 에뮬레이터를 실행한 상태에서 접속하세요.

```sh
ssh -p 2222 pi@localhost
```

### 데스크톱

[데스크톱 이미지](https://www.raspberrypi.com/software/operating-systems/)를 받아 크기 조정 단계에서 `16G`를 지정한 뒤, 창과 키보드, 마우스를 붙여 부팅합니다.

```sh
./qemu-system-aarch64 -M raspi5b -m 4G -serial stdio \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user -device usb-kbd -device usb-tablet
```

## 직접 만든 커널

Go, C, Rust, 어셈블리 등 무엇으로 만든 커널 이미지든 그대로 실행됩니다. 디버그 UART가 터미널에 연결됩니다.

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic -kernel kernel_2712.img
```

## 지원하는 하드웨어

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/board-dark.svg">
    <img alt="에뮬레이션하는 부품을 표시한 라즈베리파이 5 보드" src="assets/board-light.svg" width="800">
  </picture>
</p>

이 밖에 HEVC 하드웨어 디코더, 펌웨어 메일박스(`vcgencmd`), 하드웨어 난수 생성기, 워치독, RTC도 지원합니다.

## 하드웨어 연결

| 장치 | 옵션 | 오버레이 |
|---|---|---|
| Pisound | `-M raspi5b,hat=pisound` | `pisound` |
| 카메라 모듈 2 | `-M raspi5b,cam1=imx219` | `imx219` |
| 터치 디스플레이 | `-M raspi5b,dsi1-panel=7inch` | `vc4-kms-dsi-7inch` |
| Wi-Fi 네트워크 | `-nic user,model=bcm43455` |  |

오버레이는 위와 같이 `fdtoverlay`로 `pi5.dtb`에 합칩니다. 보드 옵션 전체는 `-M raspi5b,help`로 볼 수 있습니다.

## 한계

- 속도와 타이밍은 실제 Pi 5와 다릅니다. 성능은 실제 보드에서 측정하세요.
- Wi-Fi와 블루투스는 가상 장치와 통신하며, 실제 전파는 쓰지 않습니다.
- 부팅 펌웨어를 실행하지 않으므로 `config.txt`가 자동으로 적용되지 않습니다.
- 실행 상태 저장과 복원(스냅샷)은 지원하지 않습니다.
- LDAC 오디오와 AI 카메라의 센서 내 추론은 지원하지 않습니다.
- Pisound는 실제 보드와 대조해 검증하지 않았습니다.

## 소스에서 빌드

필요한 패키지를 설치하고 빌드합니다. 아래는 macOS 기준이며, Linux는 [QEMU 문서](https://wiki.qemu.org/Hosts/Linux)를 참고하세요.

```sh
brew install ninja pkg-config glib pixman libslirp

git clone --depth 1 https://github.com/jeonghyeon-net/qemu-raspi5 && cd qemu-raspi5
mkdir build && cd build
../configure --target-list=aarch64-softmmu --enable-slirp
ninja
```

## 문서

- [라즈베리파이 머신](../docs/system/arm/raspi.rst)
- [카메라](../docs/raspi5b-camera.md)
- [디스플레이](../docs/raspi5b-displays.md)
- [오디오와 Pisound](../docs/raspi5b-audio-integration.md)
- [HEVC 디코더](../docs/raspi5b-hevc.md)

## 라이선스

QEMU와 같은 GPL-2.0입니다. QEMU 프로젝트나 Raspberry Pi Ltd와는 관련이 없습니다.
