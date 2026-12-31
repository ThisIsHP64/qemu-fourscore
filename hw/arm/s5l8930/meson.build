arm_common_ss.add(when: 'CONFIG_FOURSCORE_N90', if_true: [files(
  'fourscore-n90.c',
  's5l8930.c',
  'iotrace.c',
  'pmgr.c',
  'vic.c',
  'spi.c',
  'chipid.c',
  'i2c.c',
  'pmu-d1815.c',
  'i2c-regfile.c',
  'mikey-cd3282.c',
  'codec-cs42l61.c',
  'lis331dlh.c',
  'audio-stream.c',
  'i2s.c',
  'sdhci.c',
  'bcm4329.c',
  'bcm-wlan-fw.c',
  'displaypipe.c',
  'dart.c',
  'cdma.c',
  'fmi.c',
  'mipi-dsim.c',
  'gpio.c',
  'input.c',
  'skin.c',
  'skin-layout.c',
  'multitouch-n1.c',
  'uart.c',
  'iop.c',
  'sgx-mmu.c',
  'sgx-worker.c',
  'sgx535.c',
  'sgx-dump.c',
  'sgx-host.c',
  'm2scaler.c',
  'vxd375.c',
  'vxd375-dump.c',
  'vxd375-render.c',
  'vxd/h264-headers.c',
), png])

# host decoding for the vxd375 video decoder: built when libavcodec is found, else the core still
# answers every picture but leaves the output surfaces untouched. tests/unit uses vxd_avcodec too
vxd_avcodec = declare_dependency()
vxd_avcodec_libs = [dependency('libavcodec', required: false), dependency('libavutil', required: false)]
if vxd_avcodec_libs[0].found() and vxd_avcodec_libs[1].found()
  vxd_avcodec = declare_dependency(dependencies: vxd_avcodec_libs, compile_args: ['-DCONFIG_VXD_AVCODEC'])
endif
arm_common_ss.add(when: 'CONFIG_FOURSCORE_N90', if_true: [files('vxd/decode.c'), vxd_avcodec])

# the software renderer of the sgx535 and sgx543
sgx_render_src = [files(
  'sgx/job.c',
  'sgx/pbe.c',
  'sgx/pds-exec.c',
  'sgx/render.c',
  'sgx/overlap.c',
  'sgx/zls.c',
  'sgx/bif.c',
  'sgx/xfer.c',
  'sgx/vdm.c',
  'sgx/vertex.c',
  'sgx/tsp.c',
  'sgx/isp.c',
  'sgx/tex.c',
  'sgx/usse-decode.c',
  'sgx/usse-alu.c',
  'sgx/usse-int.c',
  'sgx/usse-flow.c',
  'sgx/usse2-decode.c',
  'sgx/usse2-alu.c',
  'sgx/usse2-data.c',
)]

# gpu pixel stage of the sgx535 and sgx543 renderer: built when vulkan and shaderc are both found, else the renderer
# stays on the cpu. tests/unit uses sgx_vulkan too
sgx_vulkan = declare_dependency()
sgx_vulkan_found = false
sgx_vulkan_libs = [dependency('vulkan', required: false), dependency('shaderc', required: false)]
if sgx_vulkan_libs[0].found() and sgx_vulkan_libs[1].found()
  sgx_vulkan_found = true
  sgx_vulkan = declare_dependency(dependencies: sgx_vulkan_libs, compile_args: ['-DCONFIG_SGX_VULKAN'])
  # the gpu usse interpreter's glsl, embedded as c strings (hw/arm/s5l8930/sgx-glsl.h)
  sgx_glsl_h = custom_target('sgx-glsl.h',
    input: files('sgx/vk/glsl/usse-core.glsl', 'sgx/vk/glsl/usse-alu.glsl', 'sgx/vk/glsl/usse-int.glsl',
                 'sgx/vk/glsl/usse2.glsl', 'sgx/vk/glsl/usse-flow.glsl', 'sgx/vk/glsl/raster-head.glsl',
                 'sgx/vk/glsl/raster-tsp.glsl', 'sgx/vk/glsl/raster-main.glsl', 'sgx/vk/glsl/vertex-head.glsl',
                 'sgx/vk/glsl/vertex-main.glsl'),
    output: 'sgx-glsl.h',
    command: [python, files('sgx/vk/glsl-embed.py'), '@OUTPUT@', '@INPUT@'])
  sgx_render_src += [files(
    'sgx/vk/vk-context.c',
    'sgx/vk/vk-pixel.c',
    'sgx/vk/vk-stage.c',
    'sgx/vk/vk-vertex.c',
    'sgx/vk/usse-shader.c',
    'sgx/vk/tex-arena.c',
  ), sgx_glsl_h]
endif

# the renderer is a library of its own for the higher optimisation level, which its shader interpreter and pixel loops
# need
sgx_render = static_library('sgx-render', sgx_render_src, c_args: ['-O3'], dependencies: [sgx_vulkan],
                            build_by_default: false)
arm_common_ss.add(when: 'CONFIG_FOURSCORE_N90',
                  if_true: [declare_dependency(objects: sgx_render.extract_all_objects(recursive: false)), sgx_vulkan])

# web remote: built when libjpeg is found, as it sends the panel as jpeg pictures. without it the
# machine refuses its remote-port option instead of serving nothing
if jpeg.found()
  remote_page_h = custom_target('remote-page.h',
    input: files('remote/index.html', 'remote/remote.js'),
    output: 'remote-page.h',
    command: [python, files('remote/embed.py'), '@OUTPUT@', '@INPUT@'])
  arm_common_ss.add(when: 'CONFIG_FOURSCORE_N90', if_true: [files('remote.c', 'remote-proto.c'),
                                                             remote_page_h, jpeg])
endif
