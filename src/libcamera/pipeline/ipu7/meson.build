#
#  Copyright (C) 2024 Intel Corporation
#
#  Licensed under the Apache License, Version 2.0 (the "License");
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#       http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an "AS IS" BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.
#
# The pipeline handler is in the internal sources, which are linked in the
# order of the pipeline handlers, see ../meson.build.
libcamera_internal_sources += files('ipu7.cpp')

libcamera_sources += files([
    'Frames.cpp',
    'ZslCapture.cpp',
    'ParameterConverter.cpp',
    'Camera3AMetadata.cpp',
    'AEStateMachine.cpp',
    'AFStateMachine.cpp',
    'AWBStateMachine.cpp',
    'PrivacyControl.cpp',
    'HwPrivacyControl.cpp',
# LIBCAMERA_NONE_UPSTREAM_S
    'MakerNoteBuilder.cpp',
# LIBCAMERA_NONE_UPSTREAM_E
])

# The sources that no HAL camera uses are cameras of the multistream pipeline
# handler, which are built with it.
if 'multistream' not in pipelines
    libcamera_sources += files('../multistream/multistream_camera.cpp')
endif
includes += include_directories('../multistream')

# The Intel 3A (CCA) algorithms run in the ipa_ipu7 IPA module; the pipeline
# handler provides the IPC client.
subdir('ipa')

# The HAL core (3A control, capture/processing units, platform data) is built
# from the ipu7-camera-hal submodule, which is used unmodified. The libcamera
# variants of HAL files take precedence over the HAL ones through the include
# order:
# - hal/, hal/v4l2: libcamera-owned overrides (MediaControl on top of the
#   libcamera MediaDevice, IntelCcaWorker.h for the IPA CCA client)
# - hal/platformdata/CameraParserInvoker.cpp replaces the HAL source to
#   generate the MediaCtlConfig of the cameras from the paths that the
#   MediaPathAllocator selected (MediaCtlConfGenerator.cpp)
# - ipu7-camera-hal/libcamera/src: the HAL's libcamera variant of
#   iutils/Thread.h, based on libcamera::Thread
ipu7_version = get_option('ipu7-version')
ipu7_hal = 'ipu7-camera-hal'

ipu7_hal_sysver = {
    'ipu7x': ['ipu7', 'IPU7X', 'Ipu7x'],
    'ipu75xa': ['ipu75', 'IPU75XA', 'Ipu75xa'],
    'ipu8': ['ipu8', 'IPU8', 'Ipu8'],
}[ipu7_version]

ipu7_hal_args = [
    '-DHAVE_LINUX_OS',
    '-D__STDC_FORMAT_MACROS',
    '-DHAVE_PTHREADS',
    '-DHAVE_IA_TYPES',
    '-DHAVE_PRCTL',
    '-DCAMERA_HAL_DEBUG',
    '-DDUMP_IMAGE',
    '-DHAL_PIXEL_FORMAT_NV12_LINEAR_CAMERA_INTEL=0x10F',
    '-DMAX_PAC_BUFFERS=10',
    '-DIPU_SYSVER_' + ipu7_hal_sysver[0],
    '-DGRC_' + ipu7_hal_sysver[1],
    '-DCAMERA_DEFAULT_CFG_PATH="' + get_option('prefix') / get_option('sysconfdir') / 'camera' / ipu7_version + '/"',
    '-DPAC_ENABLE',
    '-DSTATIC_GRAPH_USE_IA_AIC_TYPES',
    '-DIPA_SANDBOXING',
# PNP_DEBUG_S
    '-DPNP_DEBUG_TEST',
# PNP_DEBUG_E
]

ipu7_hal_includes = include_directories(
    'hal',
    'hal/v4l2',
    ipu7_hal / 'libcamera/src',
    'ipa',
    'ipa/client',
    ipu7_hal / 'include',
    ipu7_hal / 'include/api',
    ipu7_hal / 'include/utils',
    ipu7_hal / 'include/ia_imaging',
    ipu7_hal,
    ipu7_hal / 'src',
    ipu7_hal / 'src/v4l2',
    ipu7_hal / 'src/core',
    ipu7_hal / 'src/core/processingUnit',
    ipu7_hal / 'src/metadata',
    ipu7_hal / 'src/platformdata',
    ipu7_hal / 'src/platformdata/gc',
    ipu7_hal / 'src/3a',
    ipu7_hal / 'src/3a/intel3a',
    ipu7_hal / 'src/fd',
    ipu7_hal / 'src/image_process',
    ipu7_hal / 'src/scheduler',
    ipu7_hal / 'src/jpeg',
    ipu7_hal / 'src/iutils',
    ipu7_hal / 'modules',
    ipu7_hal / 'modules/v4l2',
    ipu7_hal / 'modules/ipu_desc',
    ipu7_hal / 'modules/ipu_desc' / ipu7_version,
)

# The libcamera MediaControl uses the libcamera kernel headers, so it is built
# with the pipeline handler.
libcamera_sources += files([
    'hal/v4l2/MediaControl.cpp',
    'MediaCtlConfGenerator.cpp',
])

ipu7_hal_sources = files(
    ipu7_hal / 'src/3a/AiqCore.cpp',
    ipu7_hal / 'src/3a/AiqEngine.cpp',
    ipu7_hal / 'src/3a/AiqResult.cpp',
    ipu7_hal / 'src/3a/AiqResultStorage.cpp',
    ipu7_hal / 'src/3a/AiqSetting.cpp',
    ipu7_hal / 'src/3a/AiqUnit.cpp',
    ipu7_hal / 'src/3a/AiqUtils.cpp',
    ipu7_hal / 'src/3a/I3AControlFactory.cpp',
    ipu7_hal / 'src/3a/MakerNote.cpp',
    ipu7_hal / 'src/3a/LensManager.cpp',
    ipu7_hal / 'src/3a/SensorManager.cpp',
    ipu7_hal / 'src/3a/intel3a/Intel3AParameter.cpp',
    ipu7_hal / 'src/core/BufferQueue.cpp',
    ipu7_hal / 'src/core/CameraBuffer.cpp',
    ipu7_hal / 'src/core/CameraContext.cpp',
    ipu7_hal / 'src/core/CameraEvent.cpp',
    ipu7_hal / 'src/core/CameraStream.cpp',
    ipu7_hal / 'src/core/CaptureUnit.cpp',
    ipu7_hal / 'src/core/DeviceBase.cpp',
    ipu7_hal / 'src/core/LensHw.cpp',
    ipu7_hal / 'src/core/IProcessingUnitFactory.cpp',
    ipu7_hal / 'src/core/ProcessingUnit.cpp',
    ipu7_hal / 'src/core/RequestThread.cpp',
    ipu7_hal / 'src/core/SensorHwCtrl.cpp',
    ipu7_hal / 'src/core/PSysDevice.cpp',
    ipu7_hal / 'src/core/SofSource.cpp',
    ipu7_hal / 'src/core/CsiMetaDevice.cpp',
    ipu7_hal / 'src/core/SwImageProcessor.cpp',
    ipu7_hal / 'src/core/IpuPacAdaptor.cpp',
    ipu7_hal / 'src/core/processingUnit/PipeManager.cpp',
    ipu7_hal / 'src/core/processingUnit/PipeLine.cpp',
    ipu7_hal / 'src/core/processingUnit/CBStage.cpp',
# FILE_SOURCE_S
    ipu7_hal / 'src/core/FileSource.cpp',
# FILE_SOURCE_E
    ipu7_hal / 'src/iutils/CameraDump.cpp',
    ipu7_hal / 'src/iutils/CameraLog.cpp',
    ipu7_hal / 'src/iutils/Trace.cpp',
    ipu7_hal / 'src/iutils/ScopedAtrace.cpp',
    ipu7_hal / 'src/iutils/SwImageConverter.cpp',
    ipu7_hal / 'src/iutils/Utils.cpp',
    ipu7_hal / 'src/iutils/ModuleTags.cpp',
    ipu7_hal / 'src/iutils/LogSink.cpp',
    ipu7_hal / 'src/platformdata/AiqInitData.cpp',
    # libcamera variant: generates the MediaCtlConfig from the media graph
    'hal/platformdata/CameraParserInvoker.cpp',
    ipu7_hal / 'src/platformdata/CameraSensorsParser.cpp',
    ipu7_hal / 'src/platformdata/JsonCommonParser.cpp',
    ipu7_hal / 'src/platformdata/JsonParserBase.cpp',
    ipu7_hal / 'src/platformdata/PlatformData.cpp',
    ipu7_hal / 'src/platformdata/gc/GraphConfig.cpp',
    ipu7_hal / 'src/platformdata/gc/GraphConfigManager.cpp',
    ipu7_hal / 'src/platformdata/gc/GraphUtils.cpp',
    ipu7_hal / 'src/scheduler/CameraScheduler.cpp',
    ipu7_hal / 'src/scheduler/CameraSchedulerPolicy.cpp',
    ipu7_hal / 'src/v4l2/SysCall.cpp',
    ipu7_hal / 'src/v4l2/V4l2DeviceFactory.cpp',
    ipu7_hal / 'src/v4l2/NodeInfo.cpp',
    ipu7_hal / 'modules/v4l2/v4l2_device.cc',
    ipu7_hal / 'modules/v4l2/v4l2_subdevice.cc',
    ipu7_hal / 'modules/v4l2/v4l2_video_node.cc',
)

ipu7_hal_desc = ipu7_hal / 'modules/ipu_desc' / ipu7_version
ipu7_hal_sources += files(
    ipu7_hal_desc / 'CBLayoutUtils.cpp',
    ipu7_hal_desc / 'GraphResolutionConfigurator.cpp',
    ipu7_hal_desc / ipu7_hal_sysver[2] + 'GraphResolutionConfiguratorAutogen.cpp',
    ipu7_hal_desc / ipu7_hal_sysver[2] + 'TerminalDescriptorAutogen.cpp',
    ipu7_hal_desc / ipu7_hal_sysver[2] + 'StaticGraphAutogen.cpp',
    ipu7_hal_desc / ipu7_hal_sysver[2] + 'StaticGraphReaderAutogen.cpp',
)

if ipu7_version == 'ipu8'
    ipu7_hal_sources += files(ipu7_hal_desc / 'FragmentsConfigurator.cpp')
endif

# Intel imaging libraries; set PKG_CONFIG_PATH to use a non-installed release.
# Only the headers and the IA log library are needed here, the 3A libraries
# are loaded by the IPA module.
ia_imaging_dep = dependency('ia_imaging-' + ipu7_version, required : true)
ia_log = cc.find_library('ia_log-' + ipu7_version, required : true,
                         dirs : ia_imaging_dep.get_variable(pkgconfig : 'libdir'))

ipu7_hal_warning_args = [
    '-Wno-shadow',
    '-Wno-sign-compare',
    '-Wno-missing-field-initializers',
    '-Wno-non-virtual-dtor',
    '-Wno-unused-parameter',
    '-Wno-changes-meaning',
]

ipu7_hal_lib = static_library('ipu7-hal-core',
                              [
                                  ipu7_hal_sources,
                                  libcamera_public_headers,
                                  libcamera_internal_headers,
                              ],
                              pic : true,
                              # The HAL sources are third-party code.
                              override_options : ['werror=false'],
                              include_directories : [
                                  ipu7_hal_includes,
                                  libcamera_includes,
                              ],
                              cpp_args : [
                                  ipu7_hal_args,
                                  ipu7_hal_warning_args,
                                  '-Wno-unused-variable',
                                  '-Wno-unused-but-set-variable',
                                  '-Wno-unused-function',
                                  '-Wno-deprecated-declarations',
                              ],
                              dependencies : [
                                  libcamera_base_private,
                                  ia_imaging_dep.partial_dependency(compile_args : true),
                              ])

# Compile arguments and include directories needed by code that includes HAL
# headers. They are added after the libcamera include directories.
ipu7_hal_dep = declare_dependency(compile_args : ipu7_hal_args,
                                  include_directories : ipu7_hal_includes,
                                  dependencies : ia_imaging_dep.partial_dependency(compile_args : true))

libcamera_deps += [
    ipu7_hal_dep,
    declare_dependency(link_whole : ipu7_hal_lib),
    ia_log,
    cc.find_library('expat', required : true),
    cc.find_library('jsoncpp', required : true),
    cc.find_library('dl', required : true),
    cc.find_library('rt', required : true),
]

includes += include_directories('.')

libcamera_args += ipu7_hal_warning_args

if get_option('ipu7-igpu')
    libcamera_args += '-DIPU7_IGPU_IPA'
endif
