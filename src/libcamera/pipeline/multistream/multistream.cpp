/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * Pipeline handler for sources multiplexed on shared links
 */

#include <memory>
#include <string.h>
#include <vector>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/camera.h>

#include "libcamera/internal/camera.h"
#include "libcamera/internal/camera_manager.h"
#include "libcamera/internal/device_enumerator.h"
#include "libcamera/internal/global_configuration.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/media_path_allocator.h"
#include "libcamera/internal/pipeline_handler.h"

#include "multistream_camera.h"

/*
 * The multistream pipeline handler supports capture devices whose sources are
 * multiplexed on shared links, such as GMSL serializers and deserializers in
 * front of a CSI-2 receiver, or a depth camera module whose depth and colour
 * sensors share a CSI-2 link. Each source is registered as a camera with one
 * stream, see MultiStreamCameraData.
 *
 * The pipeline handler only claims media devices with multiplexed sources, and
 * leaves the others to other pipeline handlers.
 */

namespace libcamera {

LOG_DECLARE_CATEGORY(MultiStream)

namespace {

const char *const supportedDrivers[] = {
	"intel-ipu6",
	"intel-ipu7",
};

MediaPathAllocator::Sharing sharing()
{
	const char *value = utils::secure_getenv("LIBCAMERA_MULTISTREAM_SINGLE_CAMERA");

	return value && !strcmp(value, "1") ? MediaPathAllocator::Sharing::Exclusive
					    : MediaPathAllocator::Sharing::Shared;
}

} /* namespace */

class PipelineHandlerMultiStream : public PipelineHandler
{
public:
	PipelineHandlerMultiStream(CameraManager *manager);

	std::unique_ptr<CameraConfiguration>
	generateConfiguration(Camera *camera, std::span<const StreamRole> roles) override;
	int configure(Camera *camera, CameraConfiguration *config) override;

	int exportFrameBuffers(Camera *camera, Stream *stream,
			       std::vector<std::unique_ptr<FrameBuffer>> *buffers) override;

	int start(Camera *camera, const ControlList *controls) override;
	void stopDevice(Camera *camera) override;

	int queueRequestDevice(Camera *camera, Request *request) override;

	bool match(DeviceEnumerator *enumerator) override;

private:
	MultiStreamCameraData *cameraData(Camera *camera)
	{
		return static_cast<MultiStreamCameraData *>(camera->_d());
	}

	MediaPathAllocator allocator_;
};

PipelineHandlerMultiStream::PipelineHandlerMultiStream(CameraManager *manager)
	: PipelineHandler(manager)
{
}

std::unique_ptr<CameraConfiguration>
PipelineHandlerMultiStream::generateConfiguration(Camera *camera,
						  std::span<const StreamRole> roles)
{
	return cameraData(camera)->generateConfiguration(roles);
}

int PipelineHandlerMultiStream::configure(Camera *camera, CameraConfiguration *config)
{
	return cameraData(camera)->configure(config, sharing());
}

int PipelineHandlerMultiStream::exportFrameBuffers(Camera *camera, Stream *stream,
						   std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	return cameraData(camera)->exportFrameBuffers(stream, buffers);
}

int PipelineHandlerMultiStream::start(Camera *camera,
				      [[maybe_unused]] const ControlList *controls)
{
	return cameraData(camera)->start();
}

void PipelineHandlerMultiStream::stopDevice(Camera *camera)
{
	cameraData(camera)->stop();
}

int PipelineHandlerMultiStream::queueRequestDevice(Camera *camera, Request *request)
{
	return cameraData(camera)->queueRequest(request);
}

bool PipelineHandlerMultiStream::match(DeviceEnumerator *enumerator)
{
	const GlobalConfiguration &configuration = cameraManager()->_d()->configuration();
	std::vector<std::string> ignored =
		configuration.listOption({ "pipelines", "multistream", "ignored_sources" })
			.value_or(std::vector<std::string>{});

	for (const char *driver : supportedDrivers) {
		DeviceMatch dm(driver);
		std::shared_ptr<MediaDevice> media = acquireMediaDevice(enumerator, dm);
		if (!media)
			continue;

		allocator_.enumerate(media.get(), ignored);

		/*
		 * Leave the media devices without multiplexed sources to the
		 * pipeline handlers of single stream devices. The media device
		 * is released when this pipeline handler is destroyed.
		 */
		if (!MultiStreamCameraData::hasMultiplexedSources(&allocator_)) {
			LOG(MultiStream, Debug)
				<< media->deviceNode() << " has no multiplexed sources";
			return false;
		}

		std::vector<std::shared_ptr<Camera>> cameras =
			MultiStreamCameraData::createCameras(this, &allocator_);
		for (std::shared_ptr<Camera> &camera : cameras)
			registerCamera(std::move(camera));

		return !cameras.empty();
	}

	return false;
}

REGISTER_PIPELINE_HANDLER(PipelineHandlerMultiStream, "multistream")

} /* namespace libcamera */
