Raspberry Pi boards (``raspi0``, ``raspi1ap``, ``raspi2b``, ``raspi3ap``, ``raspi3b``, ``raspi4b``, ``raspi5b``)
================================================================================================================


QEMU provides models of the following Raspberry Pi boards:

``raspi0`` and ``raspi1ap``
  ARM1176JZF-S core, 512 MiB of RAM
``raspi2b``
  Cortex-A7 (4 cores), 1 GiB of RAM
``raspi3ap``
  Cortex-A53 (4 cores), 512 MiB of RAM
``raspi3b``
  Cortex-A53 (4 cores), 1 GiB of RAM
``raspi4b``
  Cortex-A72 (4 cores), 2 GiB of RAM
``raspi5b``
  Cortex-A76 (4 cores), see `Raspberry Pi 5`_

Implemented devices
-------------------

 * ARM1176JZF-S, Cortex-A7, Cortex-A53 or Cortex-A72 CPU
 * Interrupt controller
 * DMA controller
 * Clock and reset controller (CPRMAN)
 * System Timer
 * GPIO controller
 * Serial ports (BCM2835 AUX - 16550 based - and PL011)
 * Random Number Generator (RNG)
 * Frame Buffer
 * USB host (USBH)
 * GPIO controller
 * SD/MMC host controller
 * SoC thermal sensor
 * USB2 host controller (DWC2 and MPHI)
 * MailBox controller (MBOX)
 * VideoCore firmware (property)
 * Peripheral SPI controller (SPI)
 * Broadcom Serial Controller (I2C)
 * PCIe Root Complex (raspi4b)
 * GENET Ethernet Controller (raspi4b)

Missing devices
---------------

 * Pulse Width Modulation (PWM)
 * PCIe MSI/MSI-X interrupt delivery (raspi4b) -- INTx works; a PCIe
   device that only signals via MSI/MSI-X needs ``msi=off,msix=off``

Raspberry Pi 5
--------------

``raspi5b`` models the BCM2712 and the RP1 south bridge behind its PCIe
port. It starts where the boot firmware hands over to the OS: give it the
kernel, device tree and command line the firmware would load.

A bare-metal image needs nothing else; the debug UART is the first serial
port:

.. code-block:: bash

  $ qemu-system-aarch64 -M raspi5b -m 1G -nographic -kernel kernel_2712.img

For Raspberry Pi OS, copy the boot files out of the image's first partition,
which starts at 8 MiB (here with mtools), and grow the image to a power of
two, as an SD card needs. The overlays are those ``config.txt`` would apply:
``bcm2712d0`` for the board's stepping and ``vc4-kms-v3d-pi5`` for graphics.
Removing the latter's own symbols lets dtc before 1.7.1 merge it.

.. code-block:: bash

  $ mcopy -i os.img@@8M ::kernel_2712.img ::initramfs_2712 ::cmdline.txt \
        ::bcm2712-rpi-5-b.dtb ::overlays/bcm2712d0.dtbo \
        ::overlays/vc4-kms-v3d-pi5.dtbo .
  $ fdtput -r vc4-kms-v3d-pi5.dtbo /__symbols__
  $ fdtoverlay -i bcm2712-rpi-5-b.dtb -o pi5.dtb \
        bcm2712d0.dtbo vc4-kms-v3d-pi5.dtbo
  $ qemu-img resize -f raw os.img 4G
  $ qemu-system-aarch64 -M raspi5b -m 1G -nographic \
        -kernel kernel_2712.img -initrd initramfs_2712 -dtb pi5.dtb \
        -append "$(sed 's/serial0/ttyAMA10/; s|PARTUUID=[^ ]*|/dev/mmcblk0p2|' \
                  cmdline.txt)" \
        -drive file=os.img,if=sd,format=raw -nic user

The root partition is named by its device because the first boot gives the
disk a new PARTUUID.

``-M raspi5b,help`` lists the cameras, displays and Bluetooth devices
that can be attached. Settings of ``config.txt`` that the firmware itself
acts on are given one per line, for example
``-global bcm2712-firmware.config=pciex4_reset=0``.
