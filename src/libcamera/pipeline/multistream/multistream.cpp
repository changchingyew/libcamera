/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * Pipeline handler for sources multiplexed on shared links
 */

#include <algorithm>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <stdlib.h>
#include <string.h>
#include <sys/sysmacros.h>
#include <tuple>
#include <vector>

#include <linux/media.h>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/camera.h>
#include <libcamera/control_ids.h>
#include <libcamera/formats.h>
#include <libcamera/property_ids.h>
#include <libcamera/request.h>
#include <libcamera/stream.h>

#include "libcamera/internal/camera.h"
#include "libcamera/internal/camera_manager.h"
#include "libcamera/internal/device_enumerator.h"
#include "libcamera/internal/formats.h"
#include "libcamera/internal/global_configuration.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/media_object.h"
#include "libcamera/internal/media_path_allocator.h"
#include "libcamera/internal/pipeline_handler.h"
#include "libcamera/internal/request.h"
#include "libcamera/internal/sysfs.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

/*
 * The multistream pipeline handler supports capture devices whose sources are
 * multiplexed on shared links, such as GMSL serializers and deserializers in
 * front of a CSI-2 receiver, or a depth camera module whose depth and colour
 * sensors share a CSI-2 link. Each source that outputs YUV or RGB images is
 * registered as a camera with one stream, captured by a capture video node of
 * its own, in the formats and sizes of the source.
 *
 * The MediaPathAllocator gives each source a path to a free capture node and
 * distinct stream IDs on the routed subdevices, which deserializer drivers map
 * to CSI-2 virtual channels. Configuring a camera sets up the links, routes
 * and formats of its path, and prepares the paths of the other cameras of the
 * same media pipeline: once one of its streams runs, the kernel refuses link,
 * routing and format changes on the shared entities, and validates all of
 * their enabled links when another stream starts.
 *
 * The pipeline handler only claims media devices with multiplexed sources, and
 * leaves the others to other pipeline handlers.
 */

namespace libcamera {

LOG_DEFINE_CATEGORY(MultiStream)

namespace {

constexpr unsigned int kDefaultBufferCount = 4;

struct MultiStreamDeviceInfo {
	const char *driver;
};

const MultiStreamDeviceInfo supportedDevices[] = {
	{ "intel-ipu6" },
	{ "intel-ipu7" },
};

bool singleCameraMode()
{
	const char *value = utils::secure_getenv("LIBCAMERA_MULTISTREAM_SINGLE_CAMERA");

	return value && !strcmp(value, "1");
}

} /* namespace */

class MultiStreamCameraData : public Camera::Private
{
public:
	struct Format {
		unsigned int mbusCode;
		V4L2PixelFormat fourcc;
		std::vector<SizeRange> sizes;
	};

	MultiStreamCameraData(PipelineHandler *pipe, MediaPathAllocator *allocator,
			      MediaEntity *source);

	int init();
	std::string id() const;

	Size adjustSize(const Format &format, const Size &size) const;

	MediaPathAllocator *allocator_;
	MediaEntity *sourceEntity_;
	MediaPathAllocator::Path path_;

	std::unique_ptr<V4L2VideoDevice> video_;
	std::map<PixelFormat, Format> formats_;
	Stream stream_;
	unsigned int bufferCount_;

private:
	void bufferReady(FrameBuffer *buffer);
};

class MultiStreamCameraConfiguration : public CameraConfiguration
{
public:
	MultiStreamCameraConfiguration(MultiStreamCameraData *data)
		: data_(data)
	{
	}

	Status validate() override;

private:
	MultiStreamCameraData *data_;
};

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

	bool hasMultiplexedSources();
	int setupFormats(MultiStreamCameraData *data, const MultiStreamCameraData::Format &format,
			 const Size &size);
	unsigned int registerCameras();

	MediaPathAllocator allocator_;
};

MultiStreamCameraData::MultiStreamCameraData(PipelineHandler *pipe,
					     MediaPathAllocator *allocator,
					     MediaEntity *source)
	: Camera::Private(pipe), allocator_(allocator), sourceEntity_(source),
	  bufferCount_(0)
{
}

int MultiStreamCameraData::init()
{
	const MediaPathAllocator::Source *source = allocator_->find(sourceEntity_);
	if (!source || !source->hasPath())
		return -ENODEV;

	path_ = source->path;

	video_ = std::make_unique<V4L2VideoDevice>(source->captureNode());
	int ret = video_->open();
	if (ret < 0)
		return ret;

	video_->bufferReady.connect(this, &MultiStreamCameraData::bufferReady);

	V4L2Subdevice *sd = allocator_->subdev(sourceEntity_);
	if (!sd)
		return -ENODEV;

	const PipelineNode &origin = path_.back();
	V4L2Subdevice::Formats sourceFormats = sd->formats({ origin.pad, origin.stream });
	if (sourceFormats.empty()) {
		/* Bridges may only report the format of the detected signal. */
		V4L2SubdeviceFormat format;
		ret = sd->getFormat({ origin.pad, origin.stream }, &format);
		if (ret == 0 && format.code)
			sourceFormats[format.code] = { SizeRange(format.size) };
	}

	/* The memory formats the capture node writes each bus format in. */
	for (const auto &[code, sizes] : sourceFormats) {
		if (sizes.empty())
			continue;

		for (const auto &[fourcc, frameSizes] : video_->formats(code)) {
			PixelFormat pixelFormat = fourcc.toPixelFormat(false);
			if (!pixelFormat.isValid() || formats_.count(pixelFormat))
				continue;

			formats_[pixelFormat] = { code, fourcc, sizes };
		}
	}

	if (formats_.empty()) {
		LOG(MultiStream, Error)
			<< "No format of " << sourceEntity_->name()
			<< " can be captured by " << video_->deviceNode();
		return -EINVAL;
	}

	std::string model = sourceEntity_->name();
	model = model.substr(0, model.find(' '));
	properties_.set(properties::Model, model);

	/*
	 * The camera uses one of the capture nodes of the media device. Report
	 * only that one, so that the V4L2 compatibility layer maps each capture
	 * node to its own camera.
	 */
	const MediaEntity *captureNode = path_.front().entity;
	properties_.set(properties::SystemDevices,
			{ static_cast<int64_t>(makedev(captureNode->deviceMajor(),
						       captureNode->deviceMinor())) });

	return 0;
}

/*
 * Name the camera like CameraSensor does: by the firmware node of the source,
 * which is stable, or else by its entity name. When several sources share a
 * device, such as the depth and colour sensors of a depth camera module, the
 * first word after the model in the entity name tells them apart.
 */
std::string MultiStreamCameraData::id() const
{
	V4L2Subdevice *sd = allocator_->subdev(sourceEntity_);
	std::string id = sd ? sysfs::firmwareNodePath(sd->devicePath()) : std::string();
	if (id.empty())
		return sourceEntity_->name();

	bool shared = std::any_of(allocator_->sources().begin(),
				  allocator_->sources().end(),
				  [&](const auto &source) {
					  if (source->entity == sourceEntity_ ||
					      !source->hasPath())
						  return false;
					  V4L2Subdevice *other = allocator_->subdev(source->entity);
					  return other && other->devicePath() == sd->devicePath();
				  });
	if (!shared)
		return id;

	/* "D4XX depth 7-0010" -> "depth" */
	const std::string &name = sourceEntity_->name();
	size_t begin = name.find(' ');
	if (begin == std::string::npos)
		return id + "/" + name;

	size_t end = name.find(' ', begin + 1);
	return id + "/" + name.substr(begin + 1, end == std::string::npos ? std::string::npos : end - begin - 1);
}

/*
 * Pick the supported size closest to the requested one, preferring the
 * larger one of equally close sizes.
 */
Size MultiStreamCameraData::adjustSize(const Format &format, const Size &size) const
{
	Size best;
	uint64_t bestDistance = std::numeric_limits<uint64_t>::max();

	for (const SizeRange &range : format.sizes) {
		Size candidate = size.boundedTo(range.max).expandedTo(range.min);
		if (range.hStep > 1)
			candidate.width -= (candidate.width - range.min.width) % range.hStep;
		if (range.vStep > 1)
			candidate.height -= (candidate.height - range.min.height) % range.vStep;

		uint64_t distance =
			std::abs(static_cast<int64_t>(candidate.width) - size.width) +
			std::abs(static_cast<int64_t>(candidate.height) - size.height);
		if (distance < bestDistance ||
		    (distance == bestDistance &&
		     candidate.width * candidate.height > best.width * best.height)) {
			best = candidate;
			bestDistance = distance;
		}
	}

	return best;
}

void MultiStreamCameraData::bufferReady(FrameBuffer *buffer)
{
	Request *request = buffer->request();

	request->_d()->metadata().set(controls::SensorTimestamp,
				      static_cast<int64_t>(buffer->metadata().timestamp));

	pipe()->completeBuffer(request, buffer);
	pipe()->completeRequest(request);
}

CameraConfiguration::Status MultiStreamCameraConfiguration::validate()
{
	if (config_.empty())
		return Invalid;

	Status status = Valid;

	if (config_.size() > 1) {
		config_.resize(1);
		status = Adjusted;
	}

	StreamConfiguration &cfg = config_[0];

	auto it = data_->formats_.find(cfg.pixelFormat);
	if (it == data_->formats_.end()) {
		it = data_->formats_.begin();
		LOG(MultiStream, Debug)
			<< "Adjusting format " << cfg.pixelFormat << " to " << it->first;
		cfg.pixelFormat = it->first;
		status = Adjusted;
	}

	Size size = data_->adjustSize(it->second, cfg.size);
	if (size != cfg.size) {
		LOG(MultiStream, Debug)
			<< "Adjusting size " << cfg.size << " to " << size;
		cfg.size = size;
		status = Adjusted;
	}

	if (!cfg.bufferCount)
		cfg.bufferCount = kDefaultBufferCount;

	V4L2DeviceFormat format;
	format.fourcc = it->second.fourcc;
	format.size = cfg.size;
	int ret = data_->video_->tryFormat(&format);
	if (ret < 0 || format.fourcc != it->second.fourcc || format.size != cfg.size) {
		LOG(MultiStream, Error)
			<< "The capture node doesn't support " << cfg.toString();
		return Invalid;
	}

	cfg.stride = format.planes[0].bpl;
	cfg.frameSize = format.planes[0].size;
	cfg.setStream(&data_->stream_);

	return status;
}

PipelineHandlerMultiStream::PipelineHandlerMultiStream(CameraManager *manager)
	: PipelineHandler(manager)
{
}

std::unique_ptr<CameraConfiguration>
PipelineHandlerMultiStream::generateConfiguration(Camera *camera,
						  std::span<const StreamRole> roles)
{
	MultiStreamCameraData *data = cameraData(camera);
	auto config = std::make_unique<MultiStreamCameraConfiguration>(data);

	if (roles.empty())
		return config;

	if (roles.size() > 1) {
		LOG(MultiStream, Error) << "Only one stream is supported";
		return nullptr;
	}

	std::map<PixelFormat, std::vector<SizeRange>> streamFormats;
	for (const auto &[pixelFormat, format] : data->formats_)
		streamFormats[pixelFormat] = format.sizes;

	StreamConfiguration cfg{ StreamFormats{ streamFormats } };
	const auto &[pixelFormat, format] = *data->formats_.begin();
	cfg.pixelFormat = pixelFormat;

	/* Drivers don't necessarily list their sizes in increasing order. */
	auto largest = std::max_element(format.sizes.begin(), format.sizes.end(),
					[](const SizeRange &a, const SizeRange &b) {
						return a.max.width * a.max.height <
						       b.max.width * b.max.height;
					});
	cfg.size = largest->max;
	cfg.bufferCount = kDefaultBufferCount;
	config->addConfiguration(cfg);

	if (config->validate() == CameraConfiguration::Invalid)
		return nullptr;

	return config;
}

/* Set the format along the path, and then on the capture node. */
int PipelineHandlerMultiStream::setupFormats(MultiStreamCameraData *data,
					     const MultiStreamCameraData::Format &format,
					     const Size &size)
{
	V4L2SubdeviceFormat fmt{};
	fmt.code = format.mbusCode;
	fmt.size = size;

	int ret = allocator_.applyFormat(data->path_, &fmt);
	if (ret < 0)
		return ret;

	V4L2DeviceFormat captureFormat;
	captureFormat.fourcc = format.fourcc;
	captureFormat.size = fmt.size;
	ret = data->video_->setFormat(&captureFormat);
	if (ret < 0)
		return ret;

	if (captureFormat.fourcc != format.fourcc || captureFormat.size != fmt.size) {
		LOG(MultiStream, Error)
			<< "The capture node doesn't accept " << format.fourcc
			<< "/" << fmt.size << ", got " << captureFormat;
		return -EINVAL;
	}

	LOG(MultiStream, Debug)
		<< "Configured " << MediaPathAllocator::toString(data->path_)
		<< " with " << fmt << ", capture " << captureFormat;

	return 0;
}

int PipelineHandlerMultiStream::configure(Camera *camera, CameraConfiguration *config)
{
	MultiStreamCameraData *data = cameraData(camera);
	StreamConfiguration &cfg = config->at(0);

	auto it = data->formats_.find(cfg.pixelFormat);
	if (it == data->formats_.end())
		return -EINVAL;

	const MediaPathAllocator::Sharing sharing = singleCameraMode()
							    ? MediaPathAllocator::Sharing::Exclusive
							    : MediaPathAllocator::Sharing::Shared;
	const MediaPathAllocator::Source *source = allocator_.find(data->sourceEntity_);

	int ret = allocator_.setupLinks(*source, sharing);
	if (ret < 0)
		return ret;

	std::set<const MediaEntity *> rerouted;
	ret = allocator_.setupRouting(*source, sharing, &rerouted);
	if (ret < 0)
		return ret;

	ret = setupFormats(data, it->second, cfg.size);
	if (ret < 0)
		return ret;

	if (sharing == MediaPathAllocator::Sharing::Shared)
		allocator_.prepareOtherPaths(*source, rerouted);

	data->bufferCount_ = cfg.bufferCount;

	LOG(MultiStream, Info)
		<< "Configured " << data->sourceEntity_->name() << " for "
		<< cfg.toString() << " on " << data->video_->deviceNode();

	return 0;
}

int PipelineHandlerMultiStream::exportFrameBuffers(Camera *camera, Stream *stream,
						   std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	MultiStreamCameraData *data = cameraData(camera);

	return data->video_->exportBuffers(stream->configuration().bufferCount, buffers);
}

int PipelineHandlerMultiStream::start(Camera *camera,
				      [[maybe_unused]] const ControlList *controls)
{
	MultiStreamCameraData *data = cameraData(camera);

	int ret = data->video_->importBuffers(data->bufferCount_);
	if (ret < 0)
		return ret;

	ret = data->video_->streamOn();
	if (ret < 0) {
		LOG(MultiStream, Error)
			<< "Failed to start " << data->video_->deviceNode();
		data->video_->releaseBuffers();
		return ret;
	}

	allocator_.setStreaming(data->path_, true);

	return 0;
}

void PipelineHandlerMultiStream::stopDevice(Camera *camera)
{
	MultiStreamCameraData *data = cameraData(camera);

	data->video_->streamOff();
	data->video_->releaseBuffers();
	allocator_.setStreaming(data->path_, false);
}

int PipelineHandlerMultiStream::queueRequestDevice(Camera *camera, Request *request)
{
	MultiStreamCameraData *data = cameraData(camera);

	FrameBuffer *buffer = request->findBuffer(&data->stream_);
	if (!buffer) {
		LOG(MultiStream, Error) << "No buffer for the stream in the request";
		return -ENOENT;
	}

	return data->video_->queueBuffer(buffer);
}

/*
 * Tell if the paths of several sources go through the same source pad of a
 * stream-aware subdevice, as on a GMSL deserializer that multiplexes the
 * streams of several serializers on its CSI-2 output.
 */
bool PipelineHandlerMultiStream::hasMultiplexedSources()
{
	std::map<std::tuple<const MediaEntity *, unsigned int>, unsigned int> users;

	for (const auto &source : allocator_.sources()) {
		const MediaPathAllocator::Path &path = source->path;

		for (size_t i = 0; i + 1 < path.size(); ++i) {
			if (!MediaPathAllocator::isEntityHop(path, i) ||
			    !allocator_.supportsStreams(path[i].entity))
				continue;

			if (++users[{ path[i].entity, path[i].pad }] > 1)
				return true;
		}
	}

	return false;
}

unsigned int PipelineHandlerMultiStream::registerCameras()
{
	unsigned int registered = 0;

	for (const auto &source : allocator_.sources()) {
		const std::string &name = source->entity->name();

		if (source->encoding != MediaPathAllocator::Encoding::Yuv &&
		    source->encoding != MediaPathAllocator::Encoding::Rgb) {
			LOG(MultiStream, Info)
				<< "Not registering "
				<< MediaPathAllocator::encodingName(source->encoding)
				<< " source '" << name << "'";
			continue;
		}

		if (!source->hasPath()) {
			LOG(MultiStream, Warning)
				<< "Not registering '" << name << "': no free capture node";
			continue;
		}

		auto data = std::make_unique<MultiStreamCameraData>(this, &allocator_,
								    source->entity);
		int ret = data->init();
		if (ret < 0) {
			LOG(MultiStream, Warning)
				<< "Failed to create the camera of '" << name << "': "
				<< strerror(-ret);
			continue;
		}

		source->claimed = true;

		const std::string id = data->id();
		std::set<Stream *> streams{ &data->stream_ };
		const std::string captureNode = source->captureNode()->name();
		std::shared_ptr<Camera> camera =
			Camera::create(std::move(data), id, streams);
		registerCamera(std::move(camera));

		LOG(MultiStream, Info)
			<< "Registered camera \"" << id << "\" for '" << name
			<< "' on " << captureNode;
		registered++;
	}

	return registered;
}

bool PipelineHandlerMultiStream::match(DeviceEnumerator *enumerator)
{
	const GlobalConfiguration &configuration = cameraManager()->_d()->configuration();
	std::vector<std::string> ignored =
		configuration.listOption({ "pipelines", "multistream", "ignored_sources" })
			.value_or(std::vector<std::string>{});

	for (const MultiStreamDeviceInfo &info : supportedDevices) {
		DeviceMatch dm(info.driver);
		std::shared_ptr<MediaDevice> media = acquireMediaDevice(enumerator, dm);
		if (!media)
			continue;

		allocator_.enumerate(media.get(), ignored);

		/*
		 * Leave the media devices without multiplexed sources to the
		 * pipeline handlers of single stream devices. The media device
		 * is released when this pipeline handler is destroyed.
		 */
		if (!hasMultiplexedSources()) {
			LOG(MultiStream, Debug)
				<< media->deviceNode() << " has no multiplexed sources";
			return false;
		}

		return registerCameras() > 0;
	}

	return false;
}

REGISTER_PIPELINE_HANDLER(PipelineHandlerMultiStream, "multistream")

} /* namespace libcamera */
