/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * Enumeration of the image sources attached to the ISYS capture nodes
 */

#include "SensorEnumerator.h"

#include <algorithm>
#include <sstream>
#include <tuple>

#include <linux/media.h>
#include <linux/v4l2-subdev.h>

#include <libcamera/base/log.h>

#include "libcamera/internal/media_device.h"
#include "libcamera/internal/media_object.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPU7Sensors)

/*
 * The enumerator walks the media graph upstream from every capture video node
 * with the MediaGraphWalker, and records each origin of the walks (an entity
 * with no sink pad: an image sensor, an HDMI bridge, a test pattern
 * generator...) as a source. The media bus formats of the source pad classify
 * it as a Bayer, YUV or RGB source.
 *
 * Each source then gets one path to a capture node:
 *
 * - The path of the current routing tables and link states, if one ends at
 *   the source. Such a path doesn't need the routing to be changed, which
 *   would reset the stream state of subdevices that other cameras share.
 * - Otherwise the first topology path through a capture node that no other
 *   source uses, with stream IDs allocated on the routed hops of stream-aware
 *   subdevices so that the streams of different sources multiplexed on the
 *   same pad, as by a GMSL deserializer, don't collide.
 */

MediaEntity *SensorEnumerator::Source::captureNode() const
{
	return path.empty() ? nullptr : path.front().entity;
}

MediaEntity *SensorEnumerator::Source::receiver() const
{
	return path.size() < 2 ? nullptr : path[1].entity;
}

bool SensorEnumerator::Source::isNative() const
{
	return busFormat == BusFormat::Yuv || busFormat == BusFormat::Rgb;
}

SensorEnumerator::SensorEnumerator()
	: media_(nullptr)
{
}

SensorEnumerator::~SensorEnumerator() = default;

const char *SensorEnumerator::busFormatName(BusFormat format)
{
	switch (format) {
	case BusFormat::Bayer:
		return "Bayer";
	case BusFormat::Yuv:
		return "YUV";
	case BusFormat::Rgb:
		return "RGB";
	default:
		return "unknown";
	}
}

std::string pathToString(const MediaGraphWalker::Path &path)
{
	std::ostringstream out;
	for (const PipelineNode &node : path)
		out << (&node == &path.front() ? "" : " <- ") << node;
	return out.str();
}

/*
 * The hop from path[i], a source pad stream of an entity, to path[i + 1], the
 * sink pad stream of the same entity that feeds it.
 */
bool SensorEnumerator::isEntityHop(const MediaGraphWalker::Path &path, size_t i)
{
	return i + 1 < path.size() && path[i].entity == path[i + 1].entity;
}

/*
 * Enable the links of the path. When \a exclusive is set, other links to the
 * same sink pads are disabled, otherwise a link whose sink pad already has
 * another mutable link enabled is left alone.
 */
int SensorEnumerator::enablePath(const MediaGraphWalker::Path &path, bool exclusive)
{
	for (size_t i = 0; i + 1 < path.size(); ++i) {
		if (isEntityHop(path, i))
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
			LOG(IPU7Sensors, Debug)
				<< "Failed to enable the link " << source << " -> " << sink;
			return ret;
		}
	}

	return 0;
}

V4L2Subdevice *SensorEnumerator::subdev(const MediaEntity *entity)
{
	if (entity->type() != MediaEntity::Type::V4L2Subdevice)
		return nullptr;

	auto it = subdevs_.find(entity);
	if (it != subdevs_.end())
		return it->second.get();

	auto sd = std::make_unique<V4L2Subdevice>(entity);
	if (sd->open() < 0) {
		LOG(IPU7Sensors, Warning) << "Failed to open " << entity->name();
		sd.reset();
	}

	return subdevs_.emplace(entity, std::move(sd)).first->second.get();
}

bool SensorEnumerator::supportsStreams(const MediaEntity *entity)
{
	V4L2Subdevice *sd = subdev(entity);
	return sd && sd->caps().hasStreams();
}

SensorEnumerator::BusFormat SensorEnumerator::classify(Source *source)
{
	V4L2Subdevice *sd = subdev(source->entity);
	if (!sd)
		return BusFormat::Unknown;

	const V4L2Subdevice::Stream stream{ source->pad, 0 };
	for (const auto &[code, sizes] : sd->formats(stream))
		source->mbusCodes.push_back(code);

	/* Bridges may only report the format of the detected signal. */
	if (source->mbusCodes.empty()) {
		V4L2SubdeviceFormat format;
		if (sd->getFormat(stream, &format) == 0 && format.code)
			source->mbusCodes.push_back(format.code);
	}

	bool yuv = false, rgb = false, raw = false;
	for (unsigned int code : source->mbusCodes) {
		const MediaBusFormatInfo &info = MediaBusFormatInfo::info(code);
		if (!info.isValid() || info.type != MediaBusFormatInfo::Type::Image)
			continue;

		switch (info.colourEncoding) {
		case PixelFormatInfo::ColourEncodingYUV:
			yuv = true;
			break;
		case PixelFormatInfo::ColourEncodingRGB:
			rgb = true;
			break;
		case PixelFormatInfo::ColourEncodingRAW:
			raw = true;
			break;
		}
	}

	if (yuv)
		return BusFormat::Yuv;
	if (rgb)
		return BusFormat::Rgb;
	if (raw)
		return BusFormat::Bayer;
	return BusFormat::Unknown;
}

int SensorEnumerator::enumerate(MediaDevice *media,
				const std::vector<std::string> &ignored)
{
	media_ = media;
	sources_.clear();
	activePaths_.clear();

	auto provider = [this](const MediaEntity *entity) { return subdev(entity); };
	MediaGraphWalker topology(media, MediaGraphWalker::Mode::Topology, provider);
	MediaGraphWalker active(media, MediaGraphWalker::Mode::ActiveStreams, provider);

	for (MediaEntity *entity : media->entities()) {
		if (entity->type() != MediaEntity::Type::V4L2VideoDevice)
			continue;

		std::vector<MediaGraphWalker::Path> paths;
		if (topology.walkUpstream(entity, &paths) < 0)
			continue;

		for (MediaGraphWalker::Path &path : paths) {
			if (path.size() < 2)
				continue;

			const PipelineNode &origin = path.back();
			auto it = std::find_if(sources_.begin(), sources_.end(),
					       [&](const std::unique_ptr<Source> &s) {
						       return s->entity == origin.entity &&
							      s->pad == origin.pad;
					       });
			if (it == sources_.end()) {
				auto source = std::make_unique<Source>();
				source->entity = origin.entity;
				source->pad = origin.pad;
				source->busFormat = BusFormat::Unknown;
				source->reserved = false;
				source->claimed = false;
				sources_.push_back(std::move(source));
				it = std::prev(sources_.end());
			}

			(*it)->candidates.push_back(std::move(path));
		}

		/* The capture node pad carries a single stream. */
		if (active.walkUpstream({ entity, 0, 0 }, &paths) < 0)
			continue;

		for (MediaGraphWalker::Path &path : paths) {
			if (path.size() >= 2)
				activePaths_.push_back(std::move(path));
		}
	}

	/*
	 * Drop the ignored sources, such as the IMU of a depth camera module
	 * behind the same mux as its image sources, so that no path, route or
	 * link is set up for them. Names match whole words from the start.
	 */
	auto isIgnored = [&](const std::unique_ptr<Source> &source) {
		const std::string &name = source->entity->name();
		bool skip = std::any_of(ignored.begin(), ignored.end(),
					[&](const std::string &prefix) {
						return !prefix.empty() &&
						       name.compare(0, prefix.size(), prefix) == 0 &&
						       (name.size() == prefix.size() ||
							name[prefix.size()] == ' ');
					});
		if (skip)
			LOG(IPU7Sensors, Info) << "Ignoring source '" << name << "'";
		return skip;
	};
	sources_.erase(std::remove_if(sources_.begin(), sources_.end(), isIgnored),
		       sources_.end());

	for (std::unique_ptr<Source> &source : sources_)
		source->busFormat = classify(source.get());

	selectPaths();

	for (const std::unique_ptr<Source> &source : sources_) {
		LOG(IPU7Sensors, Info)
			<< "Found " << busFormatName(source->busFormat)
			<< " source '" << source->entity->name() << "'["
			<< source->pad << "]: "
			<< (source->hasPath() ? pathToString(source->path)
					      : "no capture path available");
	}

	return sources_.size();
}

void SensorEnumerator::markUsed(const MediaGraphWalker::Path &path,
				std::set<PadStream> &usedStreams)
{
	for (const PipelineNode &node : path)
		usedStreams.insert({ node.entity, node.pad, node.stream });
}

void SensorEnumerator::selectPaths(const std::set<const MediaEntity *> &reservedNodes)
{
	std::set<const MediaEntity *> usedNodes = reservedNodes;
	std::set<PadStream> usedStreams;

	/* Claimed sources keep their path. */
	for (std::unique_ptr<Source> &source : sources_) {
		if (source->claimed && source->hasPath()) {
			usedNodes.insert(source->captureNode());
			markUsed(source->path, usedStreams);
		} else {
			source->path.clear();
		}
	}

	for (std::unique_ptr<Source> &source : sources_) {
		if (!source->claimed)
			selectActivePath(source.get(), usedNodes, usedStreams);
	}

	for (std::unique_ptr<Source> &source : sources_) {
		if (!source->claimed && !source->hasPath())
			allocatePath(source.get(), usedNodes, usedStreams);
	}
}

bool SensorEnumerator::selectActivePath(Source *source,
					std::set<const MediaEntity *> &usedNodes,
					std::set<PadStream> &usedStreams)
{
	for (const MediaGraphWalker::Path &path : activePaths_) {
		const PipelineNode &origin = path.back();
		if (origin.entity != source->entity || origin.pad != source->pad)
			continue;

		if (usedNodes.count(path.front().entity))
			continue;

		bool conflict = std::any_of(path.begin(), path.end(),
					    [&](const PipelineNode &node) {
						    return usedStreams.count({ node.entity, node.pad,
									       node.stream });
					    });
		if (conflict)
			continue;

		source->path = path;
		usedNodes.insert(path.front().entity);
		markUsed(path, usedStreams);
		return true;
	}

	return false;
}

bool SensorEnumerator::allocatePath(Source *source,
				    std::set<const MediaEntity *> &usedNodes,
				    std::set<PadStream> &usedStreams)
{
	for (const MediaGraphWalker::Path &candidate : source->candidates) {
		if (usedNodes.count(candidate.front().entity))
			continue;

		MediaGraphWalker::Path path = candidate;
		if (!allocateStreams(path, usedStreams))
			continue;

		source->path = std::move(path);
		usedNodes.insert(source->captureNode());
		markUsed(source->path, usedStreams);
		return true;
	}

	return false;
}

/*
 * Assign the streams of a topology path downstream from the source: a link
 * carries the stream of its source pad to its sink pad, an entity without
 * routing support passes it through, and a routed hop of a stream-aware
 * subdevice gets a stream on its source pad that no other path uses.
 */
bool SensorEnumerator::allocateStreams(MediaGraphWalker::Path &path,
				       const std::set<PadStream> &usedStreams)
{
	for (size_t i = path.size() - 1; i > 0; --i) {
		PipelineNode &next = path[i - 1];

		if (isEntityHop(path, i - 1) && supportsStreams(path[i].entity))
			next.stream = activeRouteStream(path[i].entity, path[i],
							next.pad, usedStreams);
		else
			next.stream = path[i].stream;

		if (usedStreams.count({ next.entity, next.pad, next.stream }))
			return false;
	}

	return true;
}

/*
 * Select the source stream of a routed hop: the one of an active route of
 * the same sink stream if it is free, or else the lowest stream of the source
 * pad that neither another path nor another active route uses.
 */
unsigned int SensorEnumerator::activeRouteStream(const MediaEntity *entity,
						 const PipelineNode &sink,
						 unsigned int sourcePad,
						 const std::set<PadStream> &usedStreams)
{
	V4L2Subdevice::Routing routing;
	if (subdev(entity)->getRouting(&routing) < 0)
		routing.clear();

	std::set<unsigned int> taken;
	for (const V4L2Subdevice::Route &route : routing) {
		if (!(route.flags & V4L2_SUBDEV_ROUTE_FL_ACTIVE) ||
		    route.source.pad != sourcePad)
			continue;

		bool sameSink = route.sink.pad == sink.pad &&
				route.sink.stream == sink.stream;
		if (sameSink && !usedStreams.count({ entity, sourcePad, route.source.stream }))
			return route.source.stream;

		if (!sameSink)
			taken.insert(route.source.stream);
	}

	unsigned int stream = 0;
	while (taken.count(stream) || usedStreams.count({ entity, sourcePad, stream }))
		stream++;

	return stream;
}

/*
 * The routes of the selected paths of all the sources through a subdevice,
 * sorted by sink pad and stream. As setting the routing of a subdevice
 * replaces its routing table, the table of a subdevice shared by several
 * sources must hold the routes of all of them.
 */
V4L2Subdevice::Routing SensorEnumerator::routes(const MediaEntity *entity) const
{
	V4L2Subdevice::Routing routing;

	for (const std::unique_ptr<Source> &source : sources_) {
		const MediaGraphWalker::Path &path = source->path;
		for (size_t i = 0; i + 1 < path.size(); ++i) {
			if (path[i].entity != entity || !isEntityHop(path, i))
				continue;

			routing.emplace_back(V4L2Subdevice::Stream{ path[i + 1].pad, path[i + 1].stream },
					     V4L2Subdevice::Stream{ path[i].pad, path[i].stream },
					     V4L2_SUBDEV_ROUTE_FL_ACTIVE);
		}
	}

	std::sort(routing.begin(), routing.end(),
		  [](const V4L2Subdevice::Route &a, const V4L2Subdevice::Route &b) {
			  return std::tie(a.sink.pad, a.sink.stream) <
				 std::tie(b.sink.pad, b.sink.stream);
		  });

	return routing;
}

/*
 * Set a format on the source pad of a path, and then on each subdevice pad
 * downstream: the sink pads, and the source pads of the routed hops whose
 * format the subdevice didn't propagate. The source may adjust the size, in
 * which case fmt is updated.
 *
 * Pads that already have the format are skipped. Besides saving ioctls, this
 * lets a path be configured while another one that shares subdevices with it
 * streams: the kernel includes every entity routed through a shared
 * subdevice, such as a GMSL deserializer, in the started media pipeline, and
 * drivers refuse format changes on those.
 *
 * On failure, the pads already changed get their previous formats back, as a
 * path left with different formats on the two ends of a link would make the
 * start of any stream that shares subdevices with it fail link validation.
 */
int SensorEnumerator::applyFormat(const MediaGraphWalker::Path &path,
				  V4L2SubdeviceFormat *format)
{
	V4L2SubdeviceFormat &fmt = *format;

	struct Change {
		V4L2Subdevice *sd;
		V4L2Subdevice::Stream stream;
		V4L2SubdeviceFormat previous;
	};
	std::vector<Change> changes;

	auto rollback = [&](int ret) {
		for (Change &change : changes) {
			if (change.sd->setFormat(change.stream, &change.previous) < 0)
				LOG(IPU7Sensors, Warning)
					<< "Failed to restore " << change.previous
					<< " on " << change.sd->entity()->name();
		}
		return ret;
	};

	for (size_t i = path.size() - 1; i > 0; --i) {
		const PipelineNode &node = path[i];
		V4L2Subdevice *sd = subdev(node.entity);
		if (!sd)
			return rollback(-ENODEV);

		const V4L2Subdevice::Stream stream{ node.pad, node.stream };
		const bool routedSource = i < path.size() - 1 &&
					  SensorEnumerator::isEntityHop(path, i);

		V4L2SubdeviceFormat current{};
		bool known = sd->getFormat(stream, &current) == 0;
		if (known && current.code == fmt.code && current.size == fmt.size)
			continue;

		V4L2SubdeviceFormat request = fmt;
		int ret = sd->setFormat(stream, &request);
		if (ret < 0 && routedSource) {
			/* The capture node format check catches a mismatch. */
			LOG(IPU7Sensors, Warning)
				<< "Failed to set " << fmt << " on " << node;
			continue;
		}
		if (ret < 0) {
			LOG(IPU7Sensors, Error)
				<< "Failed to set " << fmt << " on " << node;
			return rollback(ret);
		}

		if (known && current.code)
			changes.push_back({ sd, stream, current });

		if (request.code != fmt.code || request.size != fmt.size) {
			if (i != path.size() - 1) {
				LOG(IPU7Sensors, Error)
					<< node << " doesn't accept " << fmt
					<< ", got " << request;
				return rollback(-EINVAL);
			}

			/* The source may adjust the size. */
			if (request.code != fmt.code)
				return rollback(-EINVAL);
			fmt = request;
		}
	}

	return 0;
}

/*
 * Track the entities that streams flow through. Some drivers accept routing
 * changes while streaming, which breaks the running streams, so the routing
 * of those entities must be left alone.
 */
void SensorEnumerator::setStreaming(const MediaGraphWalker::Path &path, bool streaming)
{
	std::set<const MediaEntity *> entities;
	for (const PipelineNode &node : path)
		entities.insert(node.entity);

	for (const MediaEntity *entity : entities) {
		if (streaming)
			streaming_[entity]++;
		else if (streaming_[entity] && !--streaming_[entity])
			streaming_.erase(entity);
	}
}

bool SensorEnumerator::isStreaming(const MediaEntity *entity) const
{
	return streaming_.count(entity);
}

SensorEnumerator::Source *SensorEnumerator::find(const MediaEntity *entity) const
{
	for (const std::unique_ptr<Source> &source : sources_) {
		if (source->entity == entity)
			return source.get();
	}

	return nullptr;
}

SensorEnumerator::Source *
SensorEnumerator::findByDeviceNode(const std::string &deviceNode) const
{
	for (const std::unique_ptr<Source> &source : sources_) {
		if (source->entity->deviceNode() == deviceNode)
			return source.get();
	}

	return nullptr;
}

/*
 * Find a source for a HAL sensor configuration that isn't reserved for
 * another one yet. The HAL names sensor entities by the sensor name of the
 * configuration file, followed by the I2C address.
 */
SensorEnumerator::Source *
SensorEnumerator::findForSensorName(const std::string &sensorName,
				    const std::string &throughEntity) const
{
	for (const std::unique_ptr<Source> &source : sources_) {
		if (source->reserved || !source->hasPath() ||
		    source->entity->function() != MEDIA_ENT_F_CAM_SENSOR)
			continue;

		const std::string &name = source->entity->name();
		if (name != sensorName && name.rfind(sensorName + " ", 0) != 0)
			continue;

		if (!throughEntity.empty() &&
		    std::none_of(source->path.begin(), source->path.end(),
				 [&](const PipelineNode &node) {
					 return node.entity->name() == throughEntity;
				 }))
			continue;

		return source.get();
	}

	return nullptr;
}

} /* namespace libcamera */
