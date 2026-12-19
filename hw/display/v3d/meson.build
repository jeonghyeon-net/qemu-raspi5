# SPDX-License-Identifier: GPL-2.0-or-later
# Mesa's QPU instruction decoder (MIT), see mesa/README
v3d_mesa = static_library('v3d_mesa',
  files('mesa/qpu_instr.c', 'mesa/qpu_pack.c', 'mesa/qpu_disasm.c'),
  c_args: ['-Wno-unused-parameter', '-Wno-sign-compare',
           '-Wno-missing-prototypes', '-Wno-shadow', '-w'],
  build_by_default: false)

system_ss.add(when: 'CONFIG_BCM2712_V3D', if_true: [files(
  'v3d_dev.c',
  'v3d_qpu.c',
  'v3d_csd.c',
  'v3d_tex.c',
  'v3d_texcomp.c',
  'v3d_cl.c',
  'v3d_raster.c',
  'v3d_tlb.c',
  'v3d_pool.c',
), declare_dependency(link_with: v3d_mesa)])
