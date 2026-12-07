/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * Cameras that output processed images, captured by the ISYS directly
 */

#pragma once

#include <map>
#include <memory>
#include <set>
#include <span>
#include <string>
#include <vector>

#include <libcamera/camera.h>
#include <libcamera/geometry.h>
#include <libcamera/pixel_format.h>
#include <libcamera/stream.h>

#include "libcamera/internal/camera.h"
#include "libcamera/internal/media_graph_walker.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

#include "SensorEnumerator.h"

namespace libcamera {

class FrameBuffer;
class MediaDevice;
class PipelineHandler;
class Request;

/*
 * A camera whose source outputs YUV or RGB images, such as a GMSL sensor
 * with an on-board ISP or an HDMI to CSI-2 bridge. It needs neither the
 * processing system nor 3A: the ISYS captures the source formats as they are.
 */
class NativeCameraData : public Camera::Private
{
public:
	NativeCameraData(PipelineHandler *pipe, SensorEnumerator *enumerator,
			 MediaEntity *source);
	~NativeCameraData();

	int init();
	std::string id() const;

	std::unique_ptr<CameraConfiguration>
	generateConfiguration(std::span<const StreamRole> roles);
	int configure(CameraConfiguration *config);
	int exportFrameBuffers(Stream *stream,
			       std::vector<std::unique_ptr<FrameBuffer>> *buffers);
	int start();
	void stop();
	int queueRequest(Request *request);

	Stream *stream() { return &stream_; }

	struct Format {
		unsigned int mbusCode;
		V4L2PixelFormat fourcc;
		std::vector<SizeRange> sizes;
	};

	const std::map<PixelFormat, Format> &formats() const { return formats_; }
	Size adjustSize(const Format &format, const Size &size) const;
	V4L2VideoDevice *video() const { return video_.get(); }

private:
	int setupLinks();
	int setupRouting(std::set<const MediaEntity *> *rerouted);
	void prepareOtherSources(const std::set<const MediaEntity *> &rerouted);
	void prepareCaptureNode(const SensorEnumerator::Source &source);
	int setupFormats(const Format &format, const Size &size);
	void bufferReady(FrameBuffer *buffer);

	SensorEnumerator *enumerator_;
	MediaEntity *sourceEntity_;
	MediaGraphWalker::Path path_;

	std::unique_ptr<V4L2VideoDevice> video_;
	std::map<PixelFormat, Format> formats_;
	Stream stream_;
	unsigned int bufferCount_;
};

} /* namespace libcamera */
