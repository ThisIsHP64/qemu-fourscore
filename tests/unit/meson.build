
testblock = declare_dependency(dependencies: [block], sources: 'iothread.c')

# the sgx543's shader instructions, which the usse interpreter dispatches to
sgx_usse2 = files('../../hw/arm/s5l8930/sgx/usse2-decode.c', '../../hw/arm/s5l8930/sgx/usse2-alu.c',
                  '../../hw/arm/s5l8930/sgx/usse2-data.c')

tests = {
  'check-block-qdict': [],
  'check-qdict': [],
  'check-qnum': [],
  'check-qstring': [],
  'check-qlist': [],
  'check-qnull': [],
  'check-qobject': [],
  'check-qjson': [],
  'check-json-parser': [],
  'check-qlit': [],
  'test-error-report': [],
  'test-qobject-output-visitor': [testqapi],
  'test-clone-visitor': [testqapi],
  'test-qobject-input-visitor': [testqapi],
  'test-forward-visitor': [testqapi],
  'test-string-input-visitor': [testqapi],
  'test-string-output-visitor': [testqapi],
  'test-visitor-serialization': [testqapi],
  'test-bitmap': [],
  'test-resv-mem': [],
  # all code tested by test-x86-topo is inside topology.h
  'test-x86-topo': [],
  'test-cutils': [],
  'test-div128': [],
  'test-shift128': [],
  'test-mul64': [],
  # all code tested by test-int128 is inside int128.h
  'test-int128': [],
  'rcutorture': [],
  'test-rcu-list': [],
  'test-rcu-simpleq': [],
  'test-rcu-tailq': [],
  'test-rcu-slist': [],
  'test-qdist': [],
  'test-qht': [],
  'test-qtree': [],
  'test-bitops': [],
  'test-bitcnt': [],
  'test-qgraph': ['../qtest/libqos/qgraph.c'],
  'test-sgx-usse': ['../../hw/arm/s5l8930/sgx/usse-decode.c', '../../hw/arm/s5l8930/sgx/usse-alu.c', '../../hw/arm/s5l8930/sgx/usse-int.c', '../../hw/arm/s5l8930/sgx/usse-flow.c', sgx_usse2],
  'test-sgx-usse2': ['../../hw/arm/s5l8930/sgx/usse-decode.c', '../../hw/arm/s5l8930/sgx/usse-alu.c', '../../hw/arm/s5l8930/sgx/usse-int.c', '../../hw/arm/s5l8930/sgx/usse-flow.c', sgx_usse2],
  'test-sgx-pds': ['../../hw/arm/s5l8930/sgx/pds-exec.c'],
  'test-sgx-pbe': ['../../hw/arm/s5l8930/sgx/pbe.c', '../../hw/arm/s5l8930/sgx/bif.c'],
  'test-sgx-tex-arena': ['../../hw/arm/s5l8930/sgx/vk/tex-arena.c'],
  'test-sgx-tex': ['../../hw/arm/s5l8930/sgx/tex.c', '../../hw/arm/s5l8930/sgx/usse-decode.c', '../../hw/arm/s5l8930/sgx/usse-alu.c', '../../hw/arm/s5l8930/sgx/usse-int.c', '../../hw/arm/s5l8930/sgx/usse-flow.c', sgx_usse2],
  'test-sgx-render': ['../../hw/arm/s5l8930/sgx/render.c', '../../hw/arm/s5l8930/sgx/overlap.c', '../../hw/arm/s5l8930/sgx/zls.c', '../../hw/arm/s5l8930/sgx/bif.c', '../../hw/arm/s5l8930/sgx/xfer.c', '../../hw/arm/s5l8930/sgx/job.c', '../../hw/arm/s5l8930/sgx/vdm.c',
                      '../../hw/arm/s5l8930/sgx/vertex.c', '../../hw/arm/s5l8930/sgx/tsp.c',
                      '../../hw/arm/s5l8930/sgx/isp.c', '../../hw/arm/s5l8930/sgx/tex.c',
                      '../../hw/arm/s5l8930/sgx/pbe.c',
                      '../../hw/arm/s5l8930/sgx/pds-exec.c',
                      '../../hw/arm/s5l8930/sgx/usse-decode.c', '../../hw/arm/s5l8930/sgx/usse-alu.c', '../../hw/arm/s5l8930/sgx/usse-int.c', '../../hw/arm/s5l8930/sgx/usse-flow.c', sgx_usse2],
  'test-sgx-overlap': ['../../hw/arm/s5l8930/sgx/render.c', '../../hw/arm/s5l8930/sgx/overlap.c', '../../hw/arm/s5l8930/sgx/zls.c', '../../hw/arm/s5l8930/sgx/bif.c', '../../hw/arm/s5l8930/sgx/xfer.c', '../../hw/arm/s5l8930/sgx/job.c', '../../hw/arm/s5l8930/sgx/vdm.c',
                       '../../hw/arm/s5l8930/sgx/vertex.c', '../../hw/arm/s5l8930/sgx/tsp.c',
                       '../../hw/arm/s5l8930/sgx/isp.c', '../../hw/arm/s5l8930/sgx/tex.c',
                       '../../hw/arm/s5l8930/sgx/pbe.c',
                       '../../hw/arm/s5l8930/sgx/pds-exec.c',
                       '../../hw/arm/s5l8930/sgx/usse-decode.c', '../../hw/arm/s5l8930/sgx/usse-alu.c', '../../hw/arm/s5l8930/sgx/usse-int.c', '../../hw/arm/s5l8930/sgx/usse-flow.c', sgx_usse2],
  'test-sgx-job': ['../../hw/arm/s5l8930/sgx/job.c', '../../hw/arm/s5l8930/sgx/zls.c', '../../hw/arm/s5l8930/sgx/pds-exec.c',
                   '../../hw/arm/s5l8930/sgx/usse-decode.c', '../../hw/arm/s5l8930/sgx/usse-alu.c', '../../hw/arm/s5l8930/sgx/usse-int.c', '../../hw/arm/s5l8930/sgx/usse-flow.c', sgx_usse2],
  'test-fourscore-remote': ['../../hw/arm/s5l8930/remote-proto.c'],
  'check-qom-interface': [qom],
  'check-qom-proplist': [qom],
  'test-qemu-opts': [],
  'test-keyval': [testqapi],
  'test-logging': [],
  'test-qapi-util': [],
  'test-interval-tree': [],
  'test-fifo': [],
  'test-envlist': [],
}

if have_system or have_tools
  tests += {
    'test-qmp-event': [testqapi],
  }

  if seccomp.found()
    tests += {'test-seccomp': ['../../system/qemu-seccomp.c', seccomp]}
  endif
endif

if have_block
  tests += {
    'test-coroutine': [testblock],
    'test-aio': [testblock],
    'test-aio-multithread': [testblock],
    'test-throttle': [testblock],
    'test-thread-pool': [testblock],
    'test-hbitmap': [testblock],
    'test-bdrv-drain': [testblock],
    'test-bdrv-graph-mod': [testblock],
    'test-blockjob': [testblock],
    'test-blockjob-txn': [testblock],
    'test-block-backend': [testblock],
    'test-block-accounting': [testblock],
    'test-block-iothread': [testblock],
    'test-write-threshold': [testblock],
    'test-crypto-hash': [crypto],
    'test-crypto-hmac': [crypto],
    'test-crypto-cipher': [crypto],
    'test-crypto-akcipher': [crypto],
    'test-crypto-secret': [crypto, keyutils],
    'test-crypto-der': [crypto],
    'test-authz-simple': [authz],
    'test-authz-list': [authz],
    'test-authz-listfile': [authz],
    'test-io-task': [testblock],
    'test-io-channel-socket': ['socket-helpers.c', 'io-channel-helpers.c', io],
    'test-io-channel-file': ['io-channel-helpers.c', io],
    'test-io-channel-command': ['io-channel-helpers.c', io],
    'test-io-channel-buffer': ['io-channel-helpers.c', io],
    'test-io-channel-null': [io],
    'test-crypto-ivgen': [io],
    'test-crypto-afsplit': [io],
    'test-crypto-block': [io],
    'test-timed-average': [],
    'test-uuid': [],
  }
  if gnutls.found() and \
     tasn1.found() and \
     host_os != 'windows'
    tests += {
      'test-crypto-tlscredsx509': ['crypto-tls-x509-helpers.c',
                                   tasn1, crypto, gnutls],
      'test-crypto-tlssession': ['crypto-tls-x509-helpers.c', 'crypto-tls-psk-helpers.c',
                                 tasn1, crypto, gnutls],
      'test-io-channel-tls': ['io-channel-helpers.c', 'crypto-tls-x509-helpers.c',
                              tasn1, io, crypto, gnutls]}
  endif
  if pam.found()
    tests += {'test-authz-pam': [authz]}
  endif
  if host_os != 'windows'
    tests += {
      'test-io-channel-websock': [io],
      'test-image-locking': [testblock],
      'test-nested-aio-poll': [],
    }
  endif
  if config_host_data.get('CONFIG_REPLICATION')
    tests += {'test-replication': [testblock]}
  endif
  tests += {'test-crypto-pbkdf': [io]}
endif

if is_variable('vxd_avcodec')
  tests += {
    'test-vxd-h264': ['../../hw/arm/s5l8930/vxd/h264-headers.c', '../../hw/arm/s5l8930/vxd/decode.c',
                      vxd_avcodec],
    'test-vxd-render': ['../../hw/arm/s5l8930/vxd/h264-headers.c', '../../hw/arm/s5l8930/vxd/decode.c',
                        vxd_avcodec, qom],
  }
endif

if is_variable('sgx_vulkan_found') and sgx_vulkan_found
  tests += {
    'test-sgx-vk': ['../../hw/arm/s5l8930/sgx/vk/vk-context.c', '../../hw/arm/s5l8930/sgx/vk/vk-pixel.c',
                    '../../hw/arm/s5l8930/sgx/vk/tex-arena.c', sgx_vulkan],
    'test-sgx-render-vk': ['../../hw/arm/s5l8930/sgx/render.c', '../../hw/arm/s5l8930/sgx/overlap.c', '../../hw/arm/s5l8930/sgx/zls.c',
                           '../../hw/arm/s5l8930/sgx/bif.c', '../../hw/arm/s5l8930/sgx/xfer.c',
                           '../../hw/arm/s5l8930/sgx/job.c', '../../hw/arm/s5l8930/sgx/vdm.c',
                           '../../hw/arm/s5l8930/sgx/vertex.c', '../../hw/arm/s5l8930/sgx/tsp.c',
                           '../../hw/arm/s5l8930/sgx/isp.c', '../../hw/arm/s5l8930/sgx/tex.c',
                           '../../hw/arm/s5l8930/sgx/pbe.c', '../../hw/arm/s5l8930/sgx/pds-exec.c',
                           '../../hw/arm/s5l8930/sgx/usse-decode.c', '../../hw/arm/s5l8930/sgx/usse-alu.c',
                           '../../hw/arm/s5l8930/sgx/usse-int.c', '../../hw/arm/s5l8930/sgx/usse-flow.c', sgx_usse2,
                           '../../hw/arm/s5l8930/sgx/vk/vk-context.c', '../../hw/arm/s5l8930/sgx/vk/vk-pixel.c',
                           '../../hw/arm/s5l8930/sgx/vk/vk-stage.c', '../../hw/arm/s5l8930/sgx/vk/vk-vertex.c',
                           '../../hw/arm/s5l8930/sgx/vk/usse-shader.c',
                           '../../hw/arm/s5l8930/sgx/vk/tex-arena.c', sgx_glsl_h, sgx_vulkan],
    'test-sgx-usse-glsl': ['../../hw/arm/s5l8930/sgx/vk/vk-context.c', '../../hw/arm/s5l8930/sgx/vk/usse-shader.c',
                           '../../hw/arm/s5l8930/sgx/usse-decode.c', '../../hw/arm/s5l8930/sgx/usse-alu.c',
                           '../../hw/arm/s5l8930/sgx/usse-int.c', '../../hw/arm/s5l8930/sgx/usse-flow.c', sgx_usse2,
                           sgx_glsl_h, sgx_vulkan],
  }
endif

if have_system
  tests += {
    'ptimer-test': ['ptimer-test-stubs.c', meson.project_source_root() / 'hw/core/ptimer.c'],
    'test-iov': [],
    'test-opts-visitor': [testqapi],
    'test-xs-node': [qom],
    'test-sgx-worker': [qom, hwcore, meson.project_source_root() / 'hw/arm/s5l8930/sgx-worker.c'],
    'test-virtio-dmabuf': [meson.project_source_root() / 'hw/display/virtio-dmabuf.c'],
    'test-qmp-cmds': [testqapi],
    'test-xbzrle': [migration],
    'test-util-sockets': ['socket-helpers.c'],
    'test-base64': [],
    'test-bufferiszero': [],
    'test-smp-parse': [qom, meson.project_source_root() / 'hw/core/machine-smp.c'],
    'test-vmstate': [migration, io],
    'test-yank': ['socket-helpers.c', qom, io, chardev],
    'test-ram-discard-manager': [
      'test-ram-discard-manager.c',
      'test-ram-discard-manager-stubs.c',
      meson.project_source_root() / 'system/ram-discard-manager.c',
      genh, qemuutil, qom
    ],
  }
  if config_host_data.get('CONFIG_INOTIFY1')
    tests += {'test-util-filemonitor': []}
  endif

  # Some tests: test-char, test-qdev-global-props, and test-qga,
  # are not runnable under TSan due to a known issue.
  # https://github.com/google/sanitizers/issues/1116
  if not get_option('tsan')
    if host_os != 'windows'
        tests += {
          'test-char': ['socket-helpers.c', qom, io, chardev]
        }
    endif

    tests += {
      'test-qdev-global-props': [qom, hwcore]
    }
  endif
  tests += {'test-qdev': [qom, hwcore]}
endif

if have_ga and host_os == 'linux'
  tests += {'test-qga': ['../qtest/libqmp.c', '../qtest/libqtest.c']}
  test_deps += {'test-qga': qga}
endif

test_env = environment()
test_env.set('G_TEST_SRCDIR', meson.current_source_dir())
test_env.set('G_TEST_BUILDDIR', meson.current_build_dir())

slow_tests = {
  'test-aio-multithread' : 120,
  'test-bufferiszero': 60,
  'test-crypto-block' : 300,
  'test-crypto-tlscredsx509': 90,
  'test-crypto-tlssession': 90,
  'test-replication': 60,
  # the gpu usse interpreter's differential fuzz: about 130 s on the software vulkan device
  'test-sgx-usse-glsl': 300,
  # every synthetic render on both pixel stages, the gpu's pipelines compiled on the software device
  'test-sgx-render-vk': 300,
}

foreach test_name, extra: tests
  src = [test_name + '.c']
  deps = [qemuutil]
  if extra.length() > 0
    # use a sourceset to quickly separate sources and deps
    test_ss = ss.source_set()
    test_ss.add(extra)
    src += test_ss.all_sources()
    deps += test_ss.all_dependencies()
  endif
  exe = executable(test_name, src, genh, dependencies: deps)

  test(test_name, exe,
       depends: test_deps.get(test_name, []),
       env: test_env,
       args: ['--tap', '-k'],
       protocol: 'tap',
       timeout: slow_tests.get(test_name, 30),
       priority: slow_tests.get(test_name, 30),
       suite: ['unit'])
endforeach
