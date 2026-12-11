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
#include <queue>
#include <set>
#include <stdlib.h>
#include <string.h>
#include <sys/sysmacros.h>
#include <tuple>
#include <unordered_map>
#include <vector>

#include <linux/media.h>
#include <linux/v4l2-controls.h>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/camera.h>
#include <libcamera/control_ids.h>
#include <libcamera/formats.h>
#include <libcamera/property_ids.h>
#include <libcamera/request.h>
#include <libcamera/stream.h>

#include <libcamera/ipa/softisp_ipa_interface.h>

#include "libcamera/internal/camera.h"
#include "libcamera/internal/camera_manager.h"
#include "libcamera/internal/camera_sensor.h"
#include "libcamera/internal/camera_sensor_properties.h"
#include "libcamera/internal/delayed_controls.h"
#include "libcamera/internal/device_enumerator.h"
#include "libcamera/internal/formats.h"
#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/global_configuration.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/media_object.h"
#include "libcamera/internal/media_path_allocator.h"
#include "libcamera/internal/pipeline_handler.h"
#include "libcamera/internal/request.h"
#include "libcamera/internal/software_isp/software_isp.h"
#include "libcamera/internal/sysfs.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

/*
 * The multistream pipeline handler supports capture devices whose sources are
 * multiplexed on shared links, such as GMSL serializers and deserializers in
 * front of a CSI-2 receiver, or a depth camera module whose depth and colour
 * sensors share a CSI-2 link. Each source is registered as a camera with one
 * stream, captured by a capture video node of its own:
 *
 * - Sources that output YUV or RGB images are captured in their formats and
 *   sizes, without processing.
 * - Sources that output raw images are processed by the software ISP, which
 *   also runs the auto exposure and white balance algorithms.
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
constexpr unsigned int kRawBufferCount = 4;

const char *const supportedDrivers[] = {
	"intel-ipu6",
	"intel-ipu7",
};

bool singleCameraMode()
{
	const char *value = utils::secure_getenv("LIBCAMERA_MULTISTREAM_SINGLE_CAMERA");

	return value && !strcmp(value, "1");
}

Size alignedSize(const SizeRange &range, const Size &size)
{
	Size aligned = size.boundedTo(range.max).expandedTo(range.min);
	if (range.hStep > 1)
		aligned.width -= (aligned.width - range.min.width) % range.hStep;
	if (range.vStep > 1)
		aligned.height -= (aligned.height - range.min.height) % range.vStep;

	return aligned;
}

} /* namespace */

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

	int init();
	std::string id() const;
	bool isRaw() const { return swIsp_ != nullptr; }

	Size adjustSize(const Format &format, const Size &size) const;
	const RawConfig *findRawConfig(const PixelFormat &format, const Size &size) const;

	void bufferReady(FrameBuffer *buffer);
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

private:
	int initRaw();
	void rawBufferReady(FrameBuffer *buffer);
	void ispInputDone(FrameBuffer *buffer);
	void ispOutputDone(FrameBuffer *buffer);
	void ispStatsReady(uint32_t frame, uint32_t bufferId);
	void ispMetadataReady(uint32_t frame, const ControlList &metadata);
	void setSensorControls(const ControlList &sensorControls);
	void tryCompleteRequest(Request *request);
};

class MultiStreamCameraConfiguration : public CameraConfiguration
{
public:
	MultiStreamCameraConfiguration(MultiStreamCameraData *data)
		: rawConfig_(nullptr), data_(data)
	{
	}

	Status validate() override;

	const MultiStreamCameraData::RawConfig *rawConfig_;

private:
	Status validateRaw(StreamConfiguration &cfg);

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
			 const Size &size, uint32_t stride, V4L2DeviceFormat *captureFormat);
	int configureRaw(MultiStreamCameraData *data, MultiStreamCameraConfiguration *config);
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

	/*
	 * The memory formats the capture node writes each bus format in, for
	 * the bus formats of the class of images the source outputs.
	 */
	const bool raw = source->encoding == MediaPathAllocator::Encoding::Raw;
	for (const auto &[code, sizes] : sourceFormats) {
		const MediaBusFormatInfo &info = MediaBusFormatInfo::info(code);
		const bool rawCode = info.isValid() &&
				     info.colourEncoding == PixelFormatInfo::ColourEncodingRAW;
		if (sizes.empty() || rawCode != raw)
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

	if (raw) {
		ret = initRaw();
		if (ret < 0)
			return ret;
	} else {
		std::string model = sourceEntity_->name();
		model = model.substr(0, model.find(' '));
		properties_.set(properties::Model, model);
	}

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
 * Set up the processing of a raw source by the software ISP: the camera sensor
 * and its delayed controls, the software ISP, and the outputs of the software
 * ISP for each sensor format.
 */
int MultiStreamCameraData::initRaw()
{
	sensor_ = CameraSensorFactoryBase::create(sourceEntity_);
	if (!sensor_)
		return -ENODEV;

	const CameraSensorProperties::SensorDelays &delays = sensor_->sensorDelays();
	const std::unordered_map<uint32_t, DelayedControls::ControlParams> allParams = {
		{ V4L2_CID_ANALOGUE_GAIN, { delays.gainDelay, false } },
		{ V4L2_CID_EXPOSURE, { delays.exposureDelay, false } },
		{ V4L2_CID_VBLANK, { delays.vblankDelay, true } },
	};
	std::unordered_map<uint32_t, DelayedControls::ControlParams> params;
	for (const auto &[id, param] : allParams) {
		if (sensor_->controls().find(id) != sensor_->controls().end())
			params[id] = param;
	}
	delayedCtrls_ = std::make_unique<DelayedControls>(sensor_->device(), params);

	swIsp_ = std::make_unique<SoftwareIsp>(pipe(), sensor_.get(), &controlInfo_);
	if (!swIsp_->isValid()) {
		LOG(MultiStream, Warning)
			<< "Failed to create the software ISP for " << sourceEntity_->name();
		swIsp_.reset();
		return -ENODEV;
	}

	swIsp_->inputBufferReady.connect(this, &MultiStreamCameraData::ispInputDone);
	swIsp_->outputBufferReady.connect(this, &MultiStreamCameraData::ispOutputDone);
	swIsp_->ispStatsReady.connect(this, &MultiStreamCameraData::ispStatsReady);
	swIsp_->metadataReady.connect(this, &MultiStreamCameraData::ispMetadataReady);
	swIsp_->setSensorControls.connect(this, &MultiStreamCameraData::setSensorControls);

	for (const auto &[pixelFormat, format] : formats_) {
		std::vector<PixelFormat> outputFormats = swIsp_->formats(pixelFormat);
		if (outputFormats.empty())
			continue;

		for (const Size &size : sensor_->sizes(format.mbusCode)) {
			SizeRange outputSizes = swIsp_->sizes(pixelFormat, size);
			if (outputSizes.max.isNull())
				continue;

			rawConfigs_.push_back({ pixelFormat, size, outputFormats, outputSizes });
		}
	}

	if (rawConfigs_.empty()) {
		LOG(MultiStream, Error)
			<< "The software ISP can't process the formats of "
			<< sourceEntity_->name();
		return -EINVAL;
	}

	properties_ = sensor_->properties();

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
		Size candidate = alignedSize(range, size);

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

/*
 * Pick the sensor format with the smallest sensor size whose software ISP
 * output covers the requested size, or else the one with the largest output.
 */
const MultiStreamCameraData::RawConfig *
MultiStreamCameraData::findRawConfig(const PixelFormat &format, const Size &size) const
{
	const RawConfig *best = nullptr;
	const RawConfig *largest = nullptr;

	for (const RawConfig &config : rawConfigs_) {
		if (std::find(config.outputFormats.begin(), config.outputFormats.end(),
			      format) == config.outputFormats.end())
			continue;

		if (!largest || config.outputSizes.max > largest->outputSizes.max)
			largest = &config;

		if (config.outputSizes.max.width < size.width ||
		    config.outputSizes.max.height < size.height)
			continue;

		if (!best || config.sensorSize < best->sensorSize)
			best = &config;
	}

	return best ? best : largest;
}

void MultiStreamCameraData::bufferReady(FrameBuffer *buffer)
{
	if (isRaw()) {
		rawBufferReady(buffer);
		return;
	}

	Request *request = buffer->request();

	request->_d()->metadata().set(controls::SensorTimestamp,
				      static_cast<int64_t>(buffer->metadata().timestamp));

	pipe()->completeBuffer(request, buffer);
	pipe()->completeRequest(request);
}

/*
 * Hand a captured raw frame to the software ISP with the output buffer of the
 * oldest pending request. Raw buffers are internal and free-wheeling: they are
 * requeued for capture when no request waits for a frame, or once the
 * software ISP is done with them.
 */
void MultiStreamCameraData::rawBufferReady(FrameBuffer *buffer)
{
	if (buffer->metadata().status != FrameMetadata::FrameSuccess) {
		if (buffer->metadata().status == FrameMetadata::FrameCancelled)
			return;

		video_->queueBuffer(buffer);

		if (pendingRequests_.empty())
			return;

		Request *request = pendingRequests_.front();
		pendingRequests_.pop();
		frames_.erase(request->sequence());
		metadataDone_.erase(request->sequence());
		pipe()->cancelRequest(request);
		return;
	}

	if (pendingRequests_.empty()) {
		video_->queueBuffer(buffer);
		return;
	}

	Request *request = pendingRequests_.front();
	pendingRequests_.pop();

	request->_d()->metadata().set(controls::SensorTimestamp,
				      static_cast<int64_t>(buffer->metadata().timestamp));

	FrameBuffer *output = request->findBuffer(&stream_);
	swIsp_->queueBuffers(request->sequence(), buffer, { { &stream_, output } });
}

void MultiStreamCameraData::ispInputDone(FrameBuffer *buffer)
{
	if (buffer->metadata().status != FrameMetadata::FrameCancelled)
		video_->queueBuffer(buffer);
}

void MultiStreamCameraData::ispOutputDone(FrameBuffer *buffer)
{
	Request *request = buffer->request();
	if (pipe()->completeBuffer(request, buffer))
		tryCompleteRequest(request);
}

void MultiStreamCameraData::ispStatsReady(uint32_t frame, uint32_t bufferId)
{
	swIsp_->processStats(frame, bufferId, delayedCtrls_->get(frame));
}

void MultiStreamCameraData::ispMetadataReady(uint32_t frame, const ControlList &metadata)
{
	auto it = frames_.find(frame);
	if (it == frames_.end())
		return;

	it->second->_d()->metadata().merge(metadata);
	metadataDone_.insert(frame);
	tryCompleteRequest(it->second);
}

/*
 * \todo Apply the controls at frame start through the delayed controls when the
 * capture path can signal it, to apply them to the right frame.
 */
void MultiStreamCameraData::setSensorControls(const ControlList &sensorControls)
{
	delayedCtrls_->push(sensorControls);

	ControlList ctrls(sensorControls);
	sensor_->setControls(&ctrls);
}

void MultiStreamCameraData::tryCompleteRequest(Request *request)
{
	const uint32_t frame = request->sequence();

	if (request->hasPendingBuffers() || !metadataDone_.count(frame))
		return;

	frames_.erase(frame);
	metadataDone_.erase(frame);
	pipe()->completeRequest(request);
}

/* Cancel the requests that are still queued, oldest first. */
void MultiStreamCameraData::cancelFrames()
{
	pendingRequests_ = {};
	metadataDone_.clear();

	std::map<uint32_t, Request *> frames;
	frames.swap(frames_);
	for (const auto &[frame, request] : frames)
		pipe()->cancelRequest(request);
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

	if (!cfg.bufferCount)
		cfg.bufferCount = kDefaultBufferCount;

	if (data_->isRaw()) {
		Status rawStatus = validateRaw(cfg);
		return rawStatus == Valid ? status : rawStatus;
	}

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

CameraConfiguration::Status
MultiStreamCameraConfiguration::validateRaw(StreamConfiguration &cfg)
{
	Status status = Valid;

	rawConfig_ = data_->findRawConfig(cfg.pixelFormat, cfg.size);
	if (!rawConfig_) {
		const PixelFormat format = data_->rawConfigs_.front().outputFormats.front();
		LOG(MultiStream, Debug)
			<< "Adjusting format " << cfg.pixelFormat << " to " << format;
		cfg.pixelFormat = format;
		rawConfig_ = data_->findRawConfig(cfg.pixelFormat, cfg.size);
		status = Adjusted;
	}

	Size size = alignedSize(rawConfig_->outputSizes, cfg.size);
	if (size != cfg.size) {
		LOG(MultiStream, Debug)
			<< "Adjusting size " << cfg.size << " to " << size;
		cfg.size = size;
		status = Adjusted;
	}

	std::tie(cfg.stride, cfg.frameSize) =
		data_->swIsp_->strideAndFrameSize(cfg.pixelFormat, cfg.size);
	if (!cfg.stride)
		return Invalid;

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
	Size defaultSize;

	if (data->isRaw()) {
		for (const auto &rawConfig : data->rawConfigs_) {
			for (const PixelFormat &format : rawConfig.outputFormats)
				streamFormats[format].push_back(rawConfig.outputSizes);
		}

		/*
		 * Each sensor size gives a range of output sizes. Merge the
		 * overlapping ranges, as a format needs a single range to be
		 * unambiguous.
		 */
		for (auto &[format, sizes] : streamFormats) {
			std::sort(sizes.begin(), sizes.end(),
				  [](const SizeRange &a, const SizeRange &b) {
					  return a.min < b.min;
				  });

			std::vector<SizeRange> merged;
			for (const SizeRange &range : sizes) {
				if (!merged.empty() &&
				    merged.back().max.width >= range.min.width &&
				    merged.back().max.height >= range.min.height) {
					merged.back().max = merged.back().max.expandedTo(range.max);
					continue;
				}
				merged.push_back(range);
			}
			sizes = std::move(merged);
		}
	} else {
		for (const auto &[pixelFormat, format] : data->formats_)
			streamFormats[pixelFormat] = format.sizes;
	}

	/* Default to the largest size, sizes aren't necessarily in increasing order. */
	for (const SizeRange &range : streamFormats.begin()->second) {
		if (range.max.width * range.max.height >
		    defaultSize.width * defaultSize.height)
			defaultSize = range.max;
	}

	StreamConfiguration cfg{ StreamFormats{ streamFormats } };
	cfg.pixelFormat = streamFormats.begin()->first;
	cfg.size = defaultSize;
	cfg.bufferCount = kDefaultBufferCount;
	config->addConfiguration(cfg);

	if (config->validate() == CameraConfiguration::Invalid)
		return nullptr;

	return config;
}

/* Set the format along the path, and then on the capture node. */
int PipelineHandlerMultiStream::setupFormats(MultiStreamCameraData *data,
					     const MultiStreamCameraData::Format &format,
					     const Size &size, uint32_t stride,
					     V4L2DeviceFormat *captureFormat)
{
	V4L2SubdeviceFormat fmt{};
	fmt.code = format.mbusCode;
	fmt.size = size;

	int ret = allocator_.applyFormat(data->path_, &fmt);
	if (ret < 0)
		return ret;

	captureFormat->fourcc = format.fourcc;
	captureFormat->size = fmt.size;
	captureFormat->planes[0].bpl = stride;
	ret = data->video_->setFormat(captureFormat);
	if (ret < 0)
		return ret;

	if (captureFormat->fourcc != format.fourcc || captureFormat->size != fmt.size) {
		LOG(MultiStream, Error)
			<< "The capture node doesn't accept " << format.fourcc
			<< "/" << fmt.size << ", got " << *captureFormat;
		return -EINVAL;
	}

	LOG(MultiStream, Debug)
		<< "Configured " << MediaPathAllocator::toString(data->path_)
		<< " with " << fmt << ", capture " << *captureFormat;

	return 0;
}

/* Configure the sensor format and capture node, and the software ISP. */
int PipelineHandlerMultiStream::configureRaw(MultiStreamCameraData *data,
					     MultiStreamCameraConfiguration *config)
{
	const MultiStreamCameraData::RawConfig *rawConfig = config->rawConfig_;
	const MultiStreamCameraData::Format &format =
		data->formats_.at(rawConfig->captureFormat);

	uint32_t stride = data->swIsp_->preferredInputStride(rawConfig->captureFormat,
							     rawConfig->sensorSize);
	V4L2DeviceFormat captureFormat;
	int ret = setupFormats(data, format, rawConfig->sensorSize, stride, &captureFormat);
	if (ret < 0)
		return ret;

	StreamConfiguration inputCfg;
	inputCfg.pixelFormat = rawConfig->captureFormat;
	inputCfg.size = captureFormat.size;
	inputCfg.stride = captureFormat.planes[0].bpl;
	inputCfg.bufferCount = kRawBufferCount;

	ipa::softisp::IPAConfigInfo configInfo;
	configInfo.sensorControls = data->sensor_->controls();

	std::vector<std::reference_wrapper<const StreamConfiguration>> outputCfgs{
		config->at(0)
	};

	return data->swIsp_->configure(inputCfg, outputCfgs, configInfo,
				       &data->controlInfo_);
}

int PipelineHandlerMultiStream::configure(Camera *camera, CameraConfiguration *c)
{
	MultiStreamCameraConfiguration *config =
		static_cast<MultiStreamCameraConfiguration *>(c);
	MultiStreamCameraData *data = cameraData(camera);
	StreamConfiguration &cfg = config->at(0);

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

	if (data->isRaw()) {
		ret = configureRaw(data, config);
	} else {
		auto it = data->formats_.find(cfg.pixelFormat);
		if (it == data->formats_.end())
			return -EINVAL;

		V4L2DeviceFormat captureFormat;
		ret = setupFormats(data, it->second, cfg.size, 0, &captureFormat);
	}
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
	unsigned int count = stream->configuration().bufferCount;

	if (data->isRaw())
		return data->swIsp_->exportBuffers(stream, count, buffers);

	return data->video_->exportBuffers(count, buffers);
}

int PipelineHandlerMultiStream::start(Camera *camera,
				      [[maybe_unused]] const ControlList *controls)
{
	MultiStreamCameraData *data = cameraData(camera);
	int ret;

	if (data->isRaw())
		ret = data->video_->allocateBuffers(kRawBufferCount, &data->rawBuffers_);
	else
		ret = data->video_->importBuffers(data->bufferCount_);
	if (ret < 0)
		return ret;

	if (data->isRaw())
		data->delayedCtrls_->reset();

	ret = data->video_->streamOn();
	if (ret < 0) {
		LOG(MultiStream, Error)
			<< "Failed to start " << data->video_->deviceNode();
		data->video_->releaseBuffers();
		data->rawBuffers_.clear();
		return ret;
	}

	if (data->isRaw()) {
		ret = data->swIsp_->start();
		if (ret < 0) {
			data->video_->streamOff();
			data->video_->releaseBuffers();
			data->rawBuffers_.clear();
			return ret;
		}

		for (std::unique_ptr<FrameBuffer> &buffer : data->rawBuffers_)
			data->video_->queueBuffer(buffer.get());
	}

	allocator_.setStreaming(data->path_, true);

	return 0;
}

void PipelineHandlerMultiStream::stopDevice(Camera *camera)
{
	MultiStreamCameraData *data = cameraData(camera);

	if (data->isRaw())
		data->swIsp_->stop();

	data->video_->streamOff();
	data->video_->releaseBuffers();
	allocator_.setStreaming(data->path_, false);

	if (data->isRaw()) {
		data->rawBuffers_.clear();
		data->cancelFrames();
	}
}

int PipelineHandlerMultiStream::queueRequestDevice(Camera *camera, Request *request)
{
	MultiStreamCameraData *data = cameraData(camera);

	FrameBuffer *buffer = request->findBuffer(&data->stream_);
	if (!buffer) {
		LOG(MultiStream, Error) << "No buffer for the stream in the request";
		return -ENOENT;
	}

	if (!data->isRaw())
		return data->video_->queueBuffer(buffer);

	/* The output buffer is handed to the software ISP with a raw frame. */
	data->frames_[request->sequence()] = request;
	data->pendingRequests_.push(request);
	data->swIsp_->queueRequest(request->sequence(), request->controls());

	return 0;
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

		if (source->encoding == MediaPathAllocator::Encoding::Unknown) {
			LOG(MultiStream, Info)
				<< "Not registering '" << name << "': no image format";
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
		const bool raw = data->isRaw();
		std::set<Stream *> streams{ &data->stream_ };
		const std::string captureNode = source->captureNode()->name();
		std::shared_ptr<Camera> camera =
			Camera::create(std::move(data), id, streams);
		registerCamera(std::move(camera));

		LOG(MultiStream, Info)
			<< "Registered " << (raw ? "software ISP" : "direct capture")
			<< " camera \"" << id << "\" for '" << name << "' on "
			<< captureNode;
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
