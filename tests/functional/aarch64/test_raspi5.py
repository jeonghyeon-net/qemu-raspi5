#!/usr/bin/env python3
#
# Functional test that boots the Raspberry Pi OS kernel on the raspi5b
# machine and checks the devices it finds
#
# SPDX-License-Identifier: GPL-2.0-or-later

from qemu_test import LinuxKernelTest, Asset
from qemu_test import exec_command_and_wait_for_pattern


class Aarch64Raspi5Machine(LinuxKernelTest):

    # the 4 KiB page kernel: the initrd's binaries cannot run with the
    # 16 KiB pages of the rpi-2712 one
    KVER = '6.18.65+rpt-rpi-v8'

    ASSET_KERNEL = Asset(
        ('http://archive.raspberrypi.org/debian/pool/main/l/linux/'
         'linux-image-6.18.65+rpt-rpi-v8_6.18.65-1+rpt1_arm64.deb'),
        '96ff98d3b92e72c3a856e3e26564ef2eebd3442850bab68d8308a60a60cec997')

    ASSET_INITRD = Asset(
        ('https://github.com/groeck/linux-build-test/raw/'
         '86b2be1384d41c8c388e63078a847f1e1c4cb1de/rootfs/'
         'arm64/rootfs.cpio.gz'),
        '7c0b16d1853772f6f4c3ca63e789b3b9ff4936efac9c8a01fb0c98c05c7a7648')

    def test_arm_raspi5_initrd(self):
        self.require_netdev('user')
        kernel_path = self.archive_extract(
            self.ASSET_KERNEL, member=f'boot/vmlinuz-{self.KVER}')
        dtb_path = self.archive_extract(
            self.ASSET_KERNEL,
            member=(f'usr/lib/modules/{self.KVER}/dtb/broadcom/'
                    'bcm2712d0-rpi-5-b.dtb'))
        initrd_path = self.uncompress(self.ASSET_INITRD)

        self.set_machine('raspi5b')
        self.vm.set_console()
        self.vm.add_args('-m', '1G',
                         '-kernel', kernel_path,
                         '-dtb', dtb_path,
                         '-initrd', initrd_path,
                         '-append', (self.KERNEL_COMMON_COMMAND_LINE +
                                     'console=ttyAMA10,115200 '
                                     'panic=-1 noreboot'),
                         '-nic', 'user',
                         '-no-reboot')
        self.vm.launch()
        self.wait_for_console_pattern('Boot successful.')

        for command, pattern in (
                ('cat /proc/device-tree/model', 'Raspberry Pi 5'),
                ('cat /proc/cpuinfo', '0xd0b'),
                ('cat /sys/devices/system/cpu/online', '0-3'),
                # RP1, behind the second PCIe port
                ('cat /sys/bus/pci/devices/0002:01:00.0/vendor', '0x1de4'),
                ('ip link show eth0', 'LOWER_UP'),
                ('head -c 8 /dev/hwrng | xxd', '00000000:')):
            exec_command_and_wait_for_pattern(self, command, pattern)

        exec_command_and_wait_for_pattern(self, 'halt',
                                                'reboot: System halted')


if __name__ == '__main__':
    LinuxKernelTest.main()
