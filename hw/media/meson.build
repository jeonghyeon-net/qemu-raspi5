# SPDX-License-Identifier: GPL-2.0-or-later

system_ss.add(when: 'CONFIG_CSI2', if_true: files('csi2.c', 'camera_scene.c'))
system_ss.add(when: 'CONFIG_PISP', if_true: files('pisp_common.c'))
system_ss.add(when: 'CONFIG_IMX219', if_true: files('imx219.c'))
system_ss.add(when: 'CONFIG_RP1_CFE', if_true: files('rp1_cfe.c'))
system_ss.add(when: 'CONFIG_PISP_BE', if_true: files('pisp_be.c'))
