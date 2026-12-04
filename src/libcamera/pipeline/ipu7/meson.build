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
libcamera_sources += files([
    'ipu7.cpp',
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

# The HAL core (3A control, capture/processing units, platform data) comes
# from libcamhal, built from ipu7-camera-hal with -DBUILD_FOR_LIBCAMERA=ON.
# libcamhal.pc carries the definitions that its internal headers depend on.
libcamhal_dep = dependency('libcamhal', required : true)
libcamera_deps += libcamhal_dep

includes += include_directories('.')

libcamera_args += [
    '-DCAMERA_DEFAULT_CFG_PATH="' + libcamhal_dep.get_variable(pkgconfig : 'cameracfgdir') + '"',
    '-Wno-shadow',
    '-Wno-sign-compare',
    '-Wno-missing-field-initializers',
    '-Wno-non-virtual-dtor',
    '-Wno-unused-parameter',
    '-Wno-changes-meaning',
]

# The Intel 3A (CCA) algorithms run in the ipa_ipu7 IPA module; the pipeline
# handler provides the IPC client and registers it with libcamhal.
subdir('ipa')
