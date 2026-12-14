# Copyright 2026 Hannes Janetzek
# SPDX-License-Identifier: ISC

# tpi-probe.lv2: a test plugin for the timed automation (built here as a
# bundle: LV2_PATH=<build>/test)

probe_module = shared_module(
  'tpi_probe',
  files('tpi_probe.c'),
  dependencies: [lv2_dep],
  name_prefix: '',
  install: false,
)

probe_config = configuration_data()
probe_config.set('LIB_EXT', '.' + probe_module.full_path().split('.')[-1])

configure_file(
  configuration: probe_config,
  input: files('manifest.ttl.in'),
  output: 'manifest.ttl',
)

configure_file(
  copy: true,
  input: files('tpi-probe.ttl'),
  output: 'tpi-probe.ttl',
)
