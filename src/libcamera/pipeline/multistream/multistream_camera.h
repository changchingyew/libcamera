/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * Cameras of sources multiplexed on shared links
 */

#pragma once

#include <map>
#include <memory>
#include <queue>
#include <set>
#include <span>
#include <string>
#include <vector>

#include <libcamera/camera.h>
#include <libcamera/geometry.h>
#include <libcamera/pixel_format.h>
#include <libcamera/stream.h>

#include "libcamera/internal/camera.h"
#include "libcamera/internal/media_path_allocator.h"
#include "libcamera/internal/v4l2_videodevice.h"

namespace libcamera {

class CameraSensor;
class DelayedControls;
class FrameBuffer;
class MediaEntity;
class PipelineHandler;
class Request;
class SoftwareIsp;

class MultiStreamCameraData : public Camera::Private
{
public:
	/* A memory format of the capture node and the bus format it captures. */
	struct Format {
		unsigned int mbusCode;
		V4L2PixelFormat fourcc;
		std::vector<SizeRange> sizes;
	};

	/* A sensor format and the outputs of the software ISP for it. */
	struct RawConfig {
		PixelFormat captureFormat;
		Size sensorSize;
		std::vector<PixelFormat> outputFormats;
		SizeRange outputSizes;
	};

	MultiStreamCameraData(PipelineHandler *pipe, MediaPathAllocator *allocator,
			      MediaEntity *source);
	~MultiStreamCameraData();

	int init();
	std::string id() const;
	bool isRaw() const { return swIsp_ != nullptr; }
	Stream *stream() { return &stream_; }

	std::unique_ptr<CameraConfiguration>
	generateConfiguration(std::span<const StreamRole> roles);
	int configure(CameraConfiguration *config, MediaPathAllocator::Sharing sharing);
	int exportFrameBuffers(Stream *stream,
			       std::vector<std::unique_ptr<FrameBuffer>> *buffers);
	int start();
	void stop();
	int queueRequest(Request *request);

	static std::vector<std::shared_ptr<Camera>>
	createCameras(PipelineHandler *pipe, MediaPathAllocator *allocator);
	static std::string sourceId(MediaPathAllocator *allocator, const MediaEntity *source);
	static bool hasMultiplexedSources(MediaPathAllocator *allocator);

private:
	friend class MultiStreamCameraConfiguration;

	Size adjustSize(const Format &format, const Size &size) const;
	const RawConfig *findRawConfig(const PixelFormat &format, const Size &size) const;

	int initRaw();
	int setupFormats(const Format &format, const Size &size, uint32_t stride,
			 V4L2DeviceFormat *captureFormat);
	int configureRaw(const RawConfig *rawConfig, const StreamConfiguration &cfg);

	void bufferReady(FrameBuffer *buffer);
	void rawBufferReady(FrameBuffer *buffer);
	void ispInputDone(FrameBuffer *buffer);
	void ispOutputDone(FrameBuffer *buffer);
	void ispStatsReady(uint32_t frame, uint32_t bufferId);
	void ispMetadataReady(uint32_t frame, const ControlList &metadata);
	void setSensorControls(const ControlList &sensorControls);
	void tryCompleteRequest(Request *request);
	void cancelFrames();

	MediaPathAllocator *allocator_;
	MediaEntity *sourceEntity_;
	MediaPathAllocator::Path path_;

	std::unique_ptr<V4L2VideoDevice> video_;
	std::map<PixelFormat, Format> formats_;
	Stream stream_;
	unsigned int bufferCount_;

	std::unique_ptr<CameraSensor> sensor_;
	std::unique_ptr<DelayedControls> delayedCtrls_;
	std::unique_ptr<SoftwareIsp> swIsp_;
	std::vector<RawConfig> rawConfigs_;
	std::vector<std::unique_ptr<FrameBuffer>> rawBuffers_;

	/* Requests waiting for a raw frame, and the requests in flight. */
	std::queue<Request *> pendingRequests_;
	std::map<uint32_t, Request *> frames_;
	std::set<uint32_t> metadataDone_;
};

} /* namespace libcamera */
