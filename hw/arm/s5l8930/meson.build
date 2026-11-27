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
  'i2s.c',
  'sdhci.c',
  'bcm4329.c',
  'bcm4329-fw.c',
  'displaypipe.c',
  'dart.c',
  'cdma.c',
  'fmi.c',
  'mipi-dsim.c',
  'usbip.c',
  'otg.c',
  'gpio.c',
  'skin.c',
  'skin-layout.c',
  'multitouch-n1.c',
  'uart.c',
  'iop.c',
  'sgx535.c',
  'sgx535-dump.c',
  'sgx/job.c',
  'sgx/pbe.c',
  'sgx/pds-exec.c',
  'sgx/render.c',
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
), png])

# gpu pixel stage of the sgx535 renderer: built when vulkan and shaderc are both found, else the renderer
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
                 'sgx/vk/glsl/usse-flow.glsl', 'sgx/vk/glsl/raster-head.glsl', 'sgx/vk/glsl/raster-tsp.glsl',
                 'sgx/vk/glsl/raster-main.glsl'),
    output: 'sgx-glsl.h',
    command: [python, files('sgx/vk/glsl-embed.py'), '@OUTPUT@', '@INPUT@'])
  arm_common_ss.add(when: 'CONFIG_FOURSCORE_N90', if_true: [files(
    'sgx/vk/vk-context.c',
    'sgx/vk/vk-pixel.c',
    'sgx/vk/vk-stage.c',
    'sgx/vk/usse-shader.c',
    'sgx/vk/tex-arena.c',
  ), sgx_glsl_h, sgx_vulkan])
endif
