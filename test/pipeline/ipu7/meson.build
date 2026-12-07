# SPDX-License-Identifier: CC0-1.0

ipu7_tests = [
    {'name': 'ipu7_sensor_enumerator', 'sources': ['sensor_enumerator_test.cpp']},
]

foreach test : ipu7_tests
    exe = executable(test['name'], test['sources'],
                     dependencies : libcamera_private,
                     link_with : [test_libraries, lib_mdev_test],
                     include_directories : [
                         test_includes_internal,
                         include_directories('../../media_device'),
                         include_directories('../../../src/libcamera/pipeline/ipu7'),
                     ])

    test(test['name'], exe, suite : 'pipeline', is_parallel : false)
endforeach
