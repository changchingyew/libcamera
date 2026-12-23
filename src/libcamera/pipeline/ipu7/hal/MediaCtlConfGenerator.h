/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * Media controller configuration generated from the media graph
 */

#pragma once

#include <string>

#include "PlatformData.h"

namespace icamera {

class MediaControl;

/*
 * Generate the media controller configurations (MediaCtlConfig) of a camera
 * from the path that the MediaPathAllocator selected for a free source of its
 * sensor model, keeping the sensor formats and controls of the configurations
 * of the sensor configuration file. sinkEntityName is the CSI-2 receiver the
 * sensor is connected to, or empty if the sensor configuration isn't tied to
 * a CSI-2 port.
 *
 * Implemented by the libcamera pipeline handler, called by the HAL
 * configuration parser.
 */
int generateMediaCtlConfs(MediaControl *mc, const std::string &sinkEntityName,
			  PlatformData::StaticCfg::CameraInfo *cam);

} /* namespace icamera */
