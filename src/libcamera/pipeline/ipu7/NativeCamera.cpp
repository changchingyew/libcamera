/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * Cameras that output processed images, captured by the ISYS directly
 */

#include "NativeCamera.h"

#include <algorithm>
#include <limits>
#include <set>
#include <stdlib.h>
#include <string.h>
#include <sys/sysmacros.h>

#include <linux/media-bus-format.h>
#include <linux/media.h>
#include <linux/v4l2-subdev.h>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>
#include <libcamera/formats.h>
#include <libcamera/property_ids.h>
#include <libcamera/request.h>

#include "libcamera/internal/camera.h"
#include "libcamera/internal/formats.h"
#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/media_object.h"
#include "libcamera/internal/pipeline_handler.h"
#include "libcamera/internal/request.h"
#include "libcamera/internal/sysfs.h"

#include "SensorEnumerator.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPU7Native)

namespace {

/* The memory formats that the ISYS writes the source bus formats in. */
const std::map<unsigned int, PixelFormat> mbusToPixelFormat = {
	{ MEDIA_BUS_FMT_UYVY8_1X16, formats::UYVY },
	{ MEDIA_BUS_FMT_UYVY8_2X8, formats::UYVY },
	{ MEDIA_BUS_FMT_YUYV8_1X16, formats::YUYV },
	{ MEDIA_BUS_FMT_YUYV8_2X8, formats::YUYV },
	{ MEDIA_BUS_FMT_VYUY8_1X16, formats::VYUY },
	{ MEDIA_BUS_FMT_VYUY8_2X8, formats::VYUY },
	{ MEDIA_BUS_FMT_YVYU8_1X16, formats::YVYU },
	{ MEDIA_BUS_FMT_YVYU8_2X8, formats::YVYU },
	{ MEDIA_BUS_FMT_RGB565_1X16, formats::RGB565 },
	{ MEDIA_BUS_FMT_RGB888_1X24, formats::RGB888 },
	{ MEDIA_BUS_FMT_BGR888_1X24, formats::BGR888 },
};

constexpr unsigned int kDefaultBufferCount = 4;

class NativeCameraConfiguration : public CameraConfiguration
{
public:
	NativeCameraConfiguration(NativeCameraData *data)
		: data_(data)
	{
	}

	Status validate() override;

private:
	NativeCameraData *data_;
};

CameraConfiguration::Status NativeCameraConfiguration::validate()
{
	if (config_.empty())
		return Invalid;

	Status status = Valid;

	if (config_.size() > 1) {
		config_.resize(1);
		status = Adjusted;
	}

	StreamConfiguration &cfg = config_[0];
	const auto &formats = data_->formats();

	auto it = formats.find(cfg.pixelFormat);
	if (it == formats.end()) {
		it = formats.begin();
		LOG(IPU7Native, Debug)
			<< "Adjusting format " << cfg.pixelFormat << " to " << it->first;
		cfg.pixelFormat = it->first;
		status = Adjusted;
	}

	Size size = data_->adjustSize(it->second, cfg.size);
	if (size != cfg.size) {
		LOG(IPU7Native, Debug)
			<< "Adjusting size " << cfg.size << " to " << size;
		cfg.size = size;
		status = Adjusted;
	}

	if (!cfg.bufferCount)
		cfg.bufferCount = kDefaultBufferCount;

	V4L2DeviceFormat format;
	format.fourcc = it->second.fourcc;
	format.size = cfg.size;
	int ret = data_->video()->tryFormat(&format);
	if (ret < 0 || format.fourcc != it->second.fourcc || format.size != cfg.size) {
		LOG(IPU7Native, Error)
			<< "The capture node doesn't support " << cfg.toString();
		return Invalid;
	}

	cfg.stride = format.planes[0].bpl;
	cfg.frameSize = format.planes[0].size;
	cfg.setStream(data_->stream());

	return status;
}

} /* namespace */

NativeCameraData::NativeCameraData(PipelineHandler *pipe, SensorEnumerator *enumerator,
				   MediaEntity *source)
	: Camera::Private(pipe), enumerator_(enumerator), sourceEntity_(source),
	  bufferCount_(0)
{
}

NativeCameraData::~NativeCameraData() = default;

int NativeCameraData::init()
{
	const SensorEnumerator::Source *source = enumerator_->find(sourceEntity_);
	if (!source || !source->hasPath())
		return -ENODEV;

	path_ = source->path;

	video_ = std::make_unique<V4L2VideoDevice>(source->captureNode());
	int ret = video_->open();
	if (ret < 0)
		return ret;

	video_->bufferReady.connect(this, &NativeCameraData::bufferReady);

	V4L2Subdevice *sd = enumerator_->subdev(sourceEntity_);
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

	V4L2VideoDevice::Formats captureFormats = video_->formats();

	for (const auto &[code, sizes] : sourceFormats) {
		auto it = mbusToPixelFormat.find(code);
		if (it == mbusToPixelFormat.end() || sizes.empty())
			continue;

		const PixelFormat &pixelFormat = it->second;
		if (formats_.count(pixelFormat))
			continue;

		V4L2PixelFormat fourcc = video_->toV4L2PixelFormat(pixelFormat);
		if (!captureFormats.count(fourcc))
			continue;

		formats_[pixelFormat] = { code, fourcc, sizes };
	}

	if (formats_.empty()) {
		LOG(IPU7Native, Error)
			<< "No format of " << sourceEntity_->name()
			<< " can be captured by " << video_->deviceNode();
		return -EINVAL;
	}

	std::string model = sourceEntity_->name();
	model = model.substr(0, model.find(' '));
	properties_.set(properties::Model, model);

	/*
	 * The camera uses one of the many capture nodes of the ISYS. Report
	 * only that one, so that the V4L2 adaptation layer maps each capture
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
std::string NativeCameraData::id() const
{
	V4L2Subdevice *sd = enumerator_->subdev(sourceEntity_);
	std::string id = sd ? sysfs::firmwareNodePath(sd->devicePath()) : std::string();
	if (id.empty())
		return sourceEntity_->name();

	bool shared = std::any_of(enumerator_->sources().begin(),
				  enumerator_->sources().end(),
				  [&](const auto &source) {
					  if (source->entity == sourceEntity_ ||
					      !source->isNative())
						  return false;
					  V4L2Subdevice *other = enumerator_->subdev(source->entity);
					  return other && other->devicePath() == sd->devicePath();
				  });
	if (!shared)
		return id;

	/* "D4XX depth 7-0010" -> "depth" */
	const std::string &name = sourceEntity_->name();
	size_t begin = name.find(' ');
	size_t end = begin == std::string::npos ? begin : name.find(' ', begin + 1);
	std::string suffix = begin == std::string::npos
				     ? name
				     : name.substr(begin + 1, end == std::string::npos
								      ? std::string::npos
								      : end - begin - 1);

	return id + "/" + suffix;
}

/*
 * Pick the supported size closest to the requested one, preferring the
 * larger one of equally close sizes.
 */
Size NativeCameraData::adjustSize(const Format &format, const Size &size) const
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
		    (distance == bestDistance && candidate.width * candidate.height >
							 best.width * best.height)) {
			best = candidate;
			bestDistance = distance;
		}
	}

	return best;
}

std::unique_ptr<CameraConfiguration>
NativeCameraData::generateConfiguration(std::span<const StreamRole> roles)
{
	auto config = std::make_unique<NativeCameraConfiguration>(this);

	if (roles.empty())
		return config;

	if (roles.size() > 1) {
		LOG(IPU7Native, Error) << "Only one stream is supported";
		return nullptr;
	}

	std::map<PixelFormat, std::vector<SizeRange>> streamFormats;
	for (const auto &[pixelFormat, format] : formats_)
		streamFormats[pixelFormat] = format.sizes;

	StreamConfiguration cfg{ StreamFormats{ streamFormats } };
	const auto &[pixelFormat, format] = *formats_.begin();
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

/*
 * Enable the links of the path. When \a exclusive is set, other links to the
 * same sink pads are disabled, otherwise a link whose sink pad already has
 * another mutable link enabled is left alone.
 */
static int enablePath(const MediaGraphWalker::Path &path, bool exclusive)
{
	for (size_t i = 0; i + 1 < path.size(); ++i) {
		if (SensorEnumerator::isEntityHop(path, i))
			continue;

		const PipelineNode &sink = path[i];
		const PipelineNode &source = path[i + 1];
		const MediaPad *sinkPad = sink.entity->getPadByIndex(sink.pad);

		MediaLink *link = nullptr;
		for (MediaLink *l : sinkPad->links()) {
			if (l->source()->entity() == source.entity &&
			    l->source()->index() == source.pad)
				link = l;
		}

		if (!link)
			return -ENOLINK;

		if (link->flags() & MEDIA_LNK_FL_ENABLED)
			continue;

		for (MediaLink *l : sinkPad->links()) {
			if (l == link || !(l->flags() & MEDIA_LNK_FL_ENABLED) ||
			    (l->flags() & MEDIA_LNK_FL_IMMUTABLE))
				continue;

			if (!exclusive)
				return -EBUSY;

			int ret = l->setEnabled(false);
			if (ret < 0)
				return ret;
		}

		int ret = link->setEnabled(true);
		if (ret < 0) {
			LOG(IPU7Native, Debug)
				<< "Failed to enable the link " << source << " -> " << sink;
			return ret;
		}
	}

	return 0;
}

/*
 * Enable the links of the path, disabling others to the same sink pads.
 *
 * Links can't be changed on the entities of a started media pipeline, which
 * includes all those that share a multiplexed link with a streaming camera.
 * The first camera configured thus also enables the links of the paths of the
 * other native cameras, when this doesn't disturb links already in use.
 */
int NativeCameraData::setupLinks()
{
	int ret = enablePath(path_, true);
	if (ret < 0) {
		LOG(IPU7Native, Error)
			<< "Failed to enable the links of " << pathToString(path_)
			<< ": " << strerror(-ret);
		return ret;
	}

	for (const auto &source : enumerator_->sources()) {
		if (source->entity == sourceEntity_ || !source->hasPath() ||
		    !source->isNative() || source->reserved)
			continue;

		ret = enablePath(source->path, false);
		if (ret < 0)
			LOG(IPU7Native, Debug)
				<< "Links of " << pathToString(source->path)
				<< " left as they are: " << strerror(-ret);
	}

	return 0;
}

/*
 * Make sure the routing table of each stream-aware subdevice of the path
 * holds the routes that the enumerator selected for all the sources through
 * it, not only the route of this camera: the routing of a subdevice can't be
 * changed while a stream flows through it, so the first camera configured
 * prepares the routes of the others. The new table keeps the active routes
 * that don't conflict with the selected ones, as setting the routing
 * replaces the whole table.
 *
 * Failing to add the routes of other sources, typically because one of them
 * streams, isn't fatal. Failing to add the route of this camera is.
 */
int NativeCameraData::setupRouting(std::set<const MediaEntity *> *rerouted)
{
	auto isActive = [](const V4L2Subdevice::Routing &table,
			   const V4L2Subdevice::Route &route) {
		return std::any_of(table.begin(), table.end(),
				   [&](const V4L2Subdevice::Route &r) {
					   return (r.flags & V4L2_SUBDEV_ROUTE_FL_ACTIVE) &&
						  r.sink.pad == route.sink.pad &&
						  r.sink.stream == route.sink.stream &&
						  r.source.pad == route.source.pad &&
						  r.source.stream == route.source.stream;
				   });
	};

	for (size_t i = 0; i + 1 < path_.size(); ++i) {
		if (!SensorEnumerator::isEntityHop(path_, i) ||
		    !enumerator_->supportsStreams(path_[i].entity))
			continue;

		MediaEntity *entity = path_[i].entity;
		V4L2Subdevice *sd = enumerator_->subdev(entity);
		const V4L2Subdevice::Route own{ { path_[i + 1].pad, path_[i + 1].stream },
						{ path_[i].pad, path_[i].stream },
						V4L2_SUBDEV_ROUTE_FL_ACTIVE };

		V4L2Subdevice::Routing current;
		int ret = sd->getRouting(&current);
		if (ret < 0)
			return ret;

		V4L2Subdevice::Routing routing = enumerator_->routes(entity);
		const bool ownMissing = !isActive(current, own);
		if (!ownMissing &&
		    std::all_of(routing.begin(), routing.end(),
				[&](const V4L2Subdevice::Route &r) { return isActive(current, r); }))
			continue;

		for (const V4L2Subdevice::Route &r : current) {
			if (!(r.flags & V4L2_SUBDEV_ROUTE_FL_ACTIVE))
				continue;

			bool conflict = std::any_of(routing.begin(), routing.end(),
						    [&](const V4L2Subdevice::Route &n) {
							    return (n.sink.pad == r.sink.pad &&
								    n.sink.stream == r.sink.stream) ||
								   (n.source.pad == r.source.pad &&
								    n.source.stream == r.source.stream);
						    });
			if (!conflict)
				routing.push_back(r);
		}

		if (enumerator_->isStreaming(entity)) {
			if (!ownMissing)
				continue;

			LOG(IPU7Native, Error)
				<< "Can't route " << path_[i + 1] << " to " << path_[i]
				<< " while streams flow through " << entity->name();
			return -EBUSY;
		}

		LOG(IPU7Native, Info)
			<< "Setting " << routing.size() << " route(s) on " << entity->name();

		ret = sd->setRouting(&routing);
		if (ret < 0 && !ownMissing) {
			LOG(IPU7Native, Warning)
				<< "Failed to add the routes of other sources to "
				<< entity->name() << ": " << strerror(-ret);
			continue;
		}
		if (ret < 0) {
			LOG(IPU7Native, Error)
				<< "Failed to set the routing of " << entity->name();
			return ret;
		}

		rerouted->insert(entity);
	}

	return 0;
}

/* Set the format along the path, and then on the capture node. */
int NativeCameraData::setupFormats(const Format &format, const Size &size)
{
	V4L2SubdeviceFormat fmt{};
	fmt.code = format.mbusCode;
	fmt.size = size;

	int ret = enumerator_->applyFormat(path_, &fmt);
	if (ret < 0)
		return ret;

	V4L2DeviceFormat captureFormat;
	captureFormat.fourcc = format.fourcc;
	captureFormat.size = fmt.size;
	ret = video_->setFormat(&captureFormat);
	if (ret < 0)
		return ret;

	if (captureFormat.fourcc != format.fourcc || captureFormat.size != fmt.size) {
		LOG(IPU7Native, Error)
			<< "The capture node doesn't accept " << format.fourcc
			<< "/" << fmt.size << ", got " << captureFormat;
		return -EINVAL;
	}

	LOG(IPU7Native, Debug)
		<< "Configured " << pathToString(path_) << " with " << fmt
		<< ", capture " << captureFormat;

	return 0;
}

/*
 * Starting a stream validates all the enabled links of its media pipeline,
 * which spans the paths of all the sources that share a multiplexed link, up
 * to their capture nodes. Make the paths of the other sources valid:
 *
 * - Setting the routing of a subdevice resets the formats of all its streams.
 *   Restore those of the sources routed through the subdevices whose routing
 *   changed, from the current format of each source.
 * - Set the format of the capture node of the other native sources whose
 *   capture link is enabled to the format of their receiver stream.
 */
void NativeCameraData::prepareOtherSources(const std::set<const MediaEntity *> &rerouted)
{
	for (const auto &source : enumerator_->sources()) {
		if (source->entity == sourceEntity_ || !source->hasPath())
			continue;

		const MediaGraphWalker::Path &path = source->path;
		bool affected = std::any_of(path.begin(), path.end(),
					    [&](const PipelineNode &node) {
						    return rerouted.count(node.entity);
					    });
		if (affected) {
			V4L2Subdevice *sd = enumerator_->subdev(source->entity);
			V4L2SubdeviceFormat fmt{};
			if (sd && sd->getFormat({ path.back().pad, path.back().stream }, &fmt) == 0) {
				LOG(IPU7Native, Debug)
					<< "Restoring " << fmt << " along " << pathToString(path);

				if (enumerator_->applyFormat(path, &fmt) < 0)
					LOG(IPU7Native, Warning)
						<< "Failed to restore the format of "
						<< source->entity->name();
			}
		}

		if (!source->isNative() || source->reserved ||
		    enumerator_->isStreaming(source->captureNode()))
			continue;

		prepareCaptureNode(*source);
	}
}

/* Set the capture node format of \a source to match its receiver stream. */
void NativeCameraData::prepareCaptureNode(const SensorEnumerator::Source &source)
{
	const MediaGraphWalker::Path &path = source.path;
	const MediaPad *sinkPad = path[0].entity->getPadByIndex(path[0].pad);
	bool enabled = std::any_of(sinkPad->links().begin(), sinkPad->links().end(),
				   [&](const MediaLink *link) {
					   return (link->flags() & MEDIA_LNK_FL_ENABLED) &&
						  link->source()->entity() == path[1].entity &&
						  link->source()->index() == path[1].pad;
				   });
	if (!enabled)
		return;

	V4L2Subdevice *receiver = enumerator_->subdev(path[1].entity);
	V4L2SubdeviceFormat fmt{};
	if (!receiver || receiver->getFormat({ path[1].pad, path[1].stream }, &fmt) < 0)
		return;

	auto it = mbusToPixelFormat.find(fmt.code);
	if (it == mbusToPixelFormat.end())
		return;

	V4L2VideoDevice video(path[0].entity);
	if (video.open() < 0)
		return;

	V4L2DeviceFormat captureFormat;
	captureFormat.fourcc = video.toV4L2PixelFormat(it->second);
	captureFormat.size = fmt.size;
	int ret = video.setFormat(&captureFormat);
	if (ret < 0)
		LOG(IPU7Native, Warning)
			<< "Failed to set " << captureFormat << " on "
			<< video.deviceNode() << " for " << source.entity->name();
	else
		LOG(IPU7Native, Debug)
			<< "Prepared " << video.deviceNode() << " with " << captureFormat
			<< " for " << source.entity->name();
}

int NativeCameraData::configure(CameraConfiguration *config)
{
	StreamConfiguration &cfg = config->at(0);

	auto it = formats_.find(cfg.pixelFormat);
	if (it == formats_.end())
		return -EINVAL;

	int ret = setupLinks();
	if (ret < 0)
		return ret;

	std::set<const MediaEntity *> rerouted;
	ret = setupRouting(&rerouted);
	if (ret < 0)
		return ret;

	ret = setupFormats(it->second, cfg.size);
	if (ret < 0)
		return ret;

	prepareOtherSources(rerouted);

	bufferCount_ = cfg.bufferCount;

	LOG(IPU7Native, Info)
		<< "Configured " << sourceEntity_->name() << " for " << cfg.toString()
		<< " on " << video_->deviceNode();

	return 0;
}

int NativeCameraData::exportFrameBuffers(Stream *stream,
					 std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	return video_->exportBuffers(stream->configuration().bufferCount, buffers);
}

int NativeCameraData::start()
{
	int ret = video_->importBuffers(bufferCount_);
	if (ret < 0)
		return ret;

	ret = video_->streamOn();
	if (ret < 0) {
		LOG(IPU7Native, Error) << "Failed to start " << video_->deviceNode();
		video_->releaseBuffers();
		return ret;
	}

	enumerator_->setStreaming(path_, true);

	return 0;
}

void NativeCameraData::stop()
{
	video_->streamOff();
	video_->releaseBuffers();
	enumerator_->setStreaming(path_, false);
}

int NativeCameraData::queueRequest(Request *request)
{
	FrameBuffer *buffer = request->findBuffer(&stream_);
	if (!buffer) {
		LOG(IPU7Native, Error) << "No buffer for the stream in the request";
		return -ENOENT;
	}

	return video_->queueBuffer(buffer);
}

void NativeCameraData::bufferReady(FrameBuffer *buffer)
{
	Request *request = buffer->request();

	request->_d()->metadata().set(controls::SensorTimestamp,
				      static_cast<int64_t>(buffer->metadata().timestamp));

	pipe()->completeBuffer(request, buffer);
	pipe()->completeRequest(request);
}

} /* namespace libcamera */
