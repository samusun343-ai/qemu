if not have_tcg
   subdir_done()
endif

tcg_ss = ss.source_set()

tcg_ss.add(files(
  'optimize.c',
  'region.c',
  'tcg.c',
  'tcg-common.c',
  'tcg-op.c',
  'tcg-op-ldst.c',
  'tcg-op-gvec.c',
  'tcg-op-vec.c',
  'tcg-inline-fp.c',
))

if get_option('tcg_interpreter')
  libffi = dependency('libffi', version: '>=3.0', required: true,
                      method: 'pkg-config')
  tcg_ss.add(libffi)
  tcg_ss.add(files('tci.c'))
endif

if get_option('tcg_threaded_interpreter') or get_option('tcg_hybrid') != 'disabled'
  # The gadgets TCTI dispatches through are generated, a few collections of
  # them to a file so the compile parallelises. The list must match what
  # tcti-gadget-gen.py writes.
  tcti_collections = [
    'misc', 'setcond', 'brcond', 'movcond', 'mov',
    'load_unsigned', 'load_signed', 'store',
    'arithmetic', 'logical', 'bitwise', 'extension', 'byteswap',
    'qemu_ld_aligned_unsigned_le', 'qemu_ld_aligned_signed_le',
    'qemu_ld_unaligned_unsigned_le', 'qemu_ld_unaligned_signed_le',
    'qemu_ld_slowpath_unsigned_le', 'qemu_ld_slowpath_signed_le',
    'qemu_st_aligned_le', 'qemu_st_unaligned_le', 'qemu_st_slowpath_le',
    'qemu_ld_aligned_ord_unsigned_le', 'qemu_ld_aligned_ord_signed_le',
    'qemu_ld_unaligned_ord_unsigned_le', 'qemu_ld_unaligned_ord_signed_le',
    'qemu_ld_slowpath_ord_unsigned_le', 'qemu_ld_slowpath_ord_signed_le',
    'qemu_st_aligned_ord_le', 'qemu_st_unaligned_ord_le', 'qemu_st_slowpath_ord_le',
    'qemu_ldst_i128',
    'simd_base', 'simd_arithmetic', 'simd_logical', 'simd_immediate',
  ]
  tcti_outputs = ['tcti_gadgets.h']
  foreach c : tcti_collections
    tcti_outputs += ['tcti_@0@_gadgets.c'.format(c), 'tcti_@0@_gadgets.h'.format(c)]
  endforeach
  tcti_gadget_gen = files(meson.project_source_root() / 'tcg' / 'aarch64-tcti' / 'tcti-gadget-gen.py')
  tcti_memory = files(meson.project_source_root() / 'tcg' / 'aarch64-tcti' / 'tcti_memory.py')
  tcti_gadgets = custom_target('tcti-gadgets',
                               output: tcti_outputs,
                               input: tcti_gadget_gen,
                               depend_files: tcti_memory,
                               command: [python, '@INPUT@', '@OUTDIR@'])
  tcg_ss.add(declare_dependency(sources: tcti_gadgets))
endif

tcg_ss.add(when: libdw, if_true: files('debuginfo.c'))
if host_os == 'linux'
  tcg_ss.add(files('perf.c'))
endif

if get_option('tcg_threaded_interpreter')
  # Tell our compiler how to generate our TCTI gadgets.
  gadget_generator = '@0@/tcti-gadget-gen.py'.format(tcg_arch)
  tcti_sources = [
      'tcti_gadgets.h',
      'tcti_misc_gadgets.c',
      'tcti_misc_gadgets.h',
      'tcti_setcond_gadgets.c',
      'tcti_setcond_gadgets.h',
      'tcti_brcond_gadgets.c',
      'tcti_brcond_gadgets.h',
      'tcti_mov_gadgets.c',
      'tcti_mov_gadgets.h',
      'tcti_load_signed_gadgets.c',
      'tcti_load_signed_gadgets.h',
      'tcti_load_unsigned_gadgets.c',
      'tcti_load_unsigned_gadgets.h',
      'tcti_store_gadgets.c',
      'tcti_store_gadgets.h',
      'tcti_arithmetic_gadgets.c',
      'tcti_arithmetic_gadgets.h',
      'tcti_logical_gadgets.c',
      'tcti_logical_gadgets.h',
      'tcti_extension_gadgets.c',
      'tcti_extension_gadgets.h',
      'tcti_bitwise_gadgets.c',
      'tcti_bitwise_gadgets.h',
      'tcti_byteswap_gadgets.c',
      'tcti_byteswap_gadgets.h',
      'tcti_qemu_ld_aligned_signed_le_gadgets.c',
      'tcti_qemu_ld_aligned_signed_le_gadgets.h',
      'tcti_qemu_ld_unaligned_signed_le_gadgets.c',
      'tcti_qemu_ld_unaligned_signed_le_gadgets.h',
      'tcti_qemu_ld_slowpath_signed_le_gadgets.c',
      'tcti_qemu_ld_slowpath_signed_le_gadgets.h',
      'tcti_qemu_ld_aligned_unsigned_le_gadgets.c',
      'tcti_qemu_ld_aligned_unsigned_le_gadgets.h',
      'tcti_qemu_ld_unaligned_unsigned_le_gadgets.c',
      'tcti_qemu_ld_unaligned_unsigned_le_gadgets.h',
      'tcti_qemu_ld_slowpath_unsigned_le_gadgets.c',
      'tcti_qemu_ld_slowpath_unsigned_le_gadgets.h',
      'tcti_qemu_st_aligned_le_gadgets.c',
      'tcti_qemu_st_aligned_le_gadgets.h',
      'tcti_qemu_st_unaligned_le_gadgets.c',
      'tcti_qemu_st_unaligned_le_gadgets.h',
      'tcti_qemu_st_slowpath_le_gadgets.c',
      'tcti_qemu_st_slowpath_le_gadgets.h',
      'tcti_simd_base_gadgets.c',
      'tcti_simd_base_gadgets.h',
      'tcti_simd_arithmetic_gadgets.c',
      'tcti_simd_arithmetic_gadgets.h',
      'tcti_simd_logical_gadgets.c',
      'tcti_simd_logical_gadgets.h',
      'tcti_simd_immediate_gadgets.c',
      'tcti_simd_immediate_gadgets.h',
  ]
  tcti_gadgets = custom_target('tcti-gadgets.h',
                            output: tcti_sources,
                            input: gadget_generator,
                            command: [find_program(gadget_generator)],
                            build_by_default: false,
                            build_always_stale: false)
  tcti_gadgets = declare_dependency(sources: tcti_gadgets)
  tcg_ss.add(tcti_gadgets)
endif

user_ss.add_all(tcg_ss)
system_ss.add_all(tcg_ss)
