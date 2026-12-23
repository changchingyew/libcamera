# SPDX-License-Identifier: CC0-1.0

# Location of pipeline specific configuration files
pipeline_data_dir = libcamera_datadir / 'pipeline'

# Allow multi-level directory structuring for the pipeline handlers if needed.
subdirs = []

# Pipeline handlers try to match media devices in the order of their sources.
# The ipu7 pipeline handler must come before the multistream pipeline handler,
# which would otherwise claim the devices of the IPU7 HAL cameras.
ordered_pipelines = pipelines
if pipelines.contains('ipu7')
    ordered_pipelines = ['ipu7']
    foreach pipeline : pipelines
        if pipeline != 'ipu7'
            ordered_pipelines += pipeline
        endif
    endforeach
endif

foreach pipeline : ordered_pipelines
    pipeline = pipeline.split('/')[0]
    if pipeline in subdirs
        continue
    endif

    subdirs += pipeline
    subdir(pipeline)

    # Don't reuse the pipeline variable below, the subdirectory may have
    # overwritten it.
endforeach
