# Copyright 2019-2022 David Robillard <d@drobilla.net>
# SPDX-License-Identifier: 0BSD OR ISC

if get_option('lint')
  if not meson.is_subproject()
    # Check release metadata
    autoship = find_program('autoship', required: get_option('tests'))
    if autoship.found()
      test(
        'autoship', autoship,
        args: ['test', jalv_src_root],
        suite: 'data',
      )
    endif
  endif

  # Check licensing metadata
  reuse = find_program('reuse', required: false)
  if reuse.found()
    test(
      'REUSE', reuse,
      args: ['--root', jalv_src_root, 'lint'],
      suite: 'data',
    )
  endif
endif

##############
# Unit Tests #
##############

test(
  'test_symap',
  executable(
    'test_symap',
    files('../src/symap.c'),
    c_args: ['-DSYMAP_STANDALONE'],
    dependencies: [zix_dep],
  ),
)

# Timed parameter input (src/tpi.h): rings and time mapping, plain C11
foreach test_name : ['test_tpi_ring', 'test_tpi_time']
  test(
    test_name,
    executable(
      test_name,
      files(test_name + '.c'),
      c_args: ['-std=c11', '-D_POSIX_C_SOURCE=200809L'],
      dependencies: [m_dep, thread_dep],
      include_directories: include_directories('../src'),
    ),
    suite: 'unit',
    timeout: 120,
  )
endforeach

# The test plugin of the timed automation, for the end-to-end test
# (test_automation_e2e.py, run by hand or by the VM scripts: it needs a JACK server)
subdir('tpi-probe.lv2')
