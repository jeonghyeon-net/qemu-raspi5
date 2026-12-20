<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/banner-dark.svg">
    <img alt="qemu-raspi5" src="assets/banner-light.svg" width="800">
  </picture>
</p>

<p align="center">내 컴퓨터에서 돌리는 라즈베리파이 5</p>

<p align="center"><a href="README.md">English</a> · <b>한국어</b> · <a href="README.ja.md">日本語</a> · <a href="README.zh-CN.md">简体中文</a> · <a href="README.zh-TW.md">繁體中文</a></p>

QEMU 11.2.0에 라즈베리파이 5 보드를 추가했습니다. Raspberry Pi OS와 베어메탈 커널을 수정 없이 부팅할 수 있고, 보드의 장치는 리눅스 기본 드라이버로 동작합니다.

<p align="center">
  <img alt="qemu-raspi5에서 실행 중인 Raspberry Pi OS 데스크톱" src="assets/desktop.png" width="800">
</p>

## 설치

사용하는 컴퓨터에 맞는 파일을 받아 압축을 풀면 됩니다. 따로 설치할 것은 없습니다.

| 시스템 | 다운로드 |
|---|---|
| macOS 13+ (Apple silicon) | [macos-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz) |
| macOS 13+ (인텔) | [macos-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-x86_64.tar.gz) |
| Linux (x86_64) | [linux-x86_64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-x86_64.tar.gz) |
| Linux (ARM64) | [linux-arm64.tar.gz](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-linux-arm64.tar.gz) |
| Windows (x86_64) | [windows-x86_64.zip](https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-windows-x86_64.zip) |

터미널에서는 이렇게 받습니다(Apple silicon Mac 예시).

```sh
curl -L https://github.com/jeonghyeon-net/qemu-raspi5/releases/latest/download/qemu-raspi5-macos-arm64.tar.gz | tar xz
cd qemu-raspi5
```

macOS에서는 브라우저 대신 이 명령으로 받으세요. 브라우저로 받은 서명되지 않은 앱은 macOS가 실행을 차단합니다.

Windows에서 Raspberry Pi OS를 실행하려면 [WSL](https://learn.microsoft.com/windows/wsl/install)에서 Linux용 파일을 사용하세요. Windows용 파일은 직접 만든 커널을 실행할 때 씁니다.

## Raspberry Pi OS

QEMU는 Pi의 부트 펌웨어를 거치지 않고 커널을 바로 부팅합니다. 그래서 OS 이미지에서 부팅 파일을 먼저 꺼내야 합니다. 필요한 도구를 설치하세요.

```sh
brew install mtools dtc xz                               # macOS
sudo apt install mtools device-tree-compiler xz-utils    # Debian, Ubuntu, WSL
```

이미지를 받아 준비합니다. 처음 한 번만 하면 됩니다.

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

실행한 뒤 사용자 `pi`, 비밀번호 `raspberry`로 로그인합니다.

```sh
./qemu-system-aarch64 -M raspi5b -m 1G -nographic \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user,hostfwd=tcp:127.0.0.1:2222-:22
```

종료하려면 <kbd>Ctrl</kbd>+<kbd>A</kbd>를 누른 다음 <kbd>X</kbd>를 누르세요. OS에서 커널을 업데이트했다면 `os.img`에서 부팅 파일을 다시 꺼내고 `pi5.dtb`도 다시 만드세요.

### SSH

위에서 준비한 이미지에는 SSH가 이미 켜져 있습니다. 에뮬레이터를 켜 둔 채 다른 터미널에서 접속하세요.

```sh
ssh -p 2222 pi@localhost
```

### 데스크톱

[데스크톱 이미지](https://www.raspberrypi.com/software/operating-systems/)도 같은 방법으로 준비하되, 크기는 `16G`로 늘립니다. 그런 다음 창, 키보드, 마우스를 붙여 실행하세요.

```sh
./qemu-system-aarch64 -M raspi5b -m 4G -serial stdio \
    -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
    -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' cmdline.txt)" \
    -drive file=os.img,if=sd,format=raw \
    -nic user -device usb-kbd -device usb-tablet
```

## 직접 만든 커널

Go, C, Rust, 어셈블리 등 어떤 언어로 만든 커널이든 그대로 실행됩니다. 디버그 UART는 터미널에 연결됩니다.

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

HEVC 하드웨어 디코더, 펌웨어 메일박스(`vcgencmd`), 난수 생성기, 워치독, RTC도 지원합니다.

## 카메라, 디스플레이, Wi-Fi

| 장치 | 옵션 | 오버레이 |
|---|---|---|
| 카메라 모듈 2 | `-M raspi5b,cam1=imx219` | `imx219` |
| 터치 디스플레이 2 (7인치) | `-M raspi5b,dsi1-panel=touch2-7inch` | `vc4-kms-dsi-ili9881-7inch` |
| Wi-Fi | `-nic user,model=bcm43455` | – |

실행 명령에 옵션을 추가하고, 오버레이를 `pi5.dtb`에 합칩니다. 카메라 모듈 2는 이렇게 합니다.

```sh
mcopy -i os.img@@8M ::overlays/imx219.dtbo .
fdtput -r imx219.dtbo /__symbols__
fdtoverlay -i pi5.dtb -o pi5.dtb imx219.dtbo
```

전체 보드 옵션은 `./qemu-system-aarch64 -M raspi5b,help`로 볼 수 있습니다.

## 한계

- 속도와 타이밍은 실제 Pi 5와 다릅니다. 성능은 실제 보드에서 측정하세요.
- Wi-Fi와 블루투스는 가상 장치에 연결되며 실제 전파를 쓰지 않습니다.
- 부트 펌웨어를 실행하지 않으므로 `config.txt` 설정은 적용되지 않습니다.
- 스냅샷(실행 상태 저장과 복원)은 지원하지 않습니다.
- 블루투스 LDAC 코덱과 AI 카메라의 센서 내 추론은 지원하지 않습니다.

## 소스에서 빌드

macOS 기준입니다. Linux에서는 `brew` 대신 [QEMU 문서](https://wiki.qemu.org/Hosts/Linux)에 나온 패키지를 설치하세요.

```sh
brew install ninja pkg-config glib pixman libslirp

git clone --depth 1 https://github.com/jeonghyeon-net/qemu-raspi5 && cd qemu-raspi5
mkdir build && cd build
../configure --target-list=aarch64-softmmu --enable-slirp
ninja
```

## 문서

- [QEMU의 라즈베리파이 보드](../docs/system/arm/raspi.rst)
- [카메라](../docs/raspi5b-camera.md)
- [디스플레이](../docs/raspi5b-displays.md)
- [오디오, DMA, SPI](../docs/raspi5b-audio.md)
- [HEVC 디코더](../docs/raspi5b-hevc.md)

## 라이선스

QEMU와 마찬가지로 [GNU 일반 공중 사용 허가서(GPL) 버전 2](../COPYING)로 배포합니다. 일부 파일에는 이와 호환되는 다른 라이선스가 적용되며, 자세한 내용은 [LICENSE](../LICENSE)에 있습니다.

QEMU 프로젝트나 Raspberry Pi Ltd와 관련 없는 비공식 프로젝트입니다. Raspberry Pi는 Raspberry Pi Ltd의 상표입니다.
