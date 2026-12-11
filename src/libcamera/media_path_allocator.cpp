/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * Allocation of media graph paths from sources to capture video nodes
 */

#include "libcamera/internal/media_path_allocator.h"

#include <algorithm>
#include <errno.h>
#include <sstream>
#include <string.h>
#include <tuple>

#include <linux/media.h>
#include <linux/v4l2-subdev.h>

#include <libcamera/base/log.h>

#include "libcamera/internal/formats.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/media_object.h"
#include "libcamera/internal/v4l2_videodevice.h"

/**
 * \file media_path_allocator.h
 * \brief Allocation of media graph paths from sources to capture video nodes
 */

namespace libcamera {

LOG_DEFINE_CATEGORY(MediaPath)

/**
 * \class MediaPathAllocator
 * \brief Find the sources of a media graph and give each one a capture path
 *
 * The allocator walks the media graph upstream from every capture video node
 * with the MediaGraphWalker, and records each origin of the walks (an entity
 * with no sink pad: an image sensor, an HDMI bridge, a test pattern
 * generator...) as a Source. The media bus formats of the source pad classify
 * it as a raw, YUV or RGB source.
 *
 * Each source then gets one path to a capture node that no other source uses:
 *
 * - The path of the current routing tables and link states, if one ends at
 *   the source. Such a path doesn't need the routing to be changed, which
 *   would reset the stream state of subdevices that other sources share.
 * - Otherwise the first topology path through a free capture node, with
 *   stream IDs allocated on the routed hops of stream-aware subdevices, so
 *   that the streams of different sources multiplexed on the same pad, as by
 *   a GMSL deserializer, don't collide.
 *
 * The allocator also sets up the links, routes and formats of the path of a
 * source, and prepares the paths of the other sources claimed by cameras
 * which share a media pipeline with it. Once one stream of a media pipeline
 * runs, the kernel refuses link, routing and format changes on its entities,
 * and validates all of its enabled links when another stream starts.
 *
 * Pipeline handlers mark the sources they register cameras for as claimed.
 */

/**
 * \enum MediaPathAllocator::Encoding
 * \brief The class of images a source outputs
 * \var MediaPathAllocator::Encoding::Unknown
 * \brief The source has no image bus format
 * \var MediaPathAllocator::Encoding::Raw
 * \brief The source outputs raw (Bayer or monochrome sensor) images
 * \var MediaPathAllocator::Encoding::Yuv
 * \brief The source outputs YUV images
 * \var MediaPathAllocator::Encoding::Rgb
 * \brief The source outputs RGB images
 */

/**
 * \enum MediaPathAllocator::Sharing
 * \brief How the path of a source is set up with regard to the other sources
 * \var MediaPathAllocator::Sharing::Shared
 * \brief Also set up the links and routes of the paths of the other claimed
 * sources, so that the cameras sharing a media pipeline can run together
 * \var MediaPathAllocator::Sharing::Exclusive
 * \brief Set up the path of the source only, and disable the capture links of
 * the other sources
 */

/**
 * \typedef MediaPathAllocator::Path
 * \brief A path from a capture video node (front) to a source (back)
 */

/**
 * \struct MediaPathAllocator::Source
 * \brief A source of the media graph and its capture path
 *
 * \var MediaPathAllocator::Source::entity
 * \brief The source entity
 * \var MediaPathAllocator::Source::pad
 * \brief The source pad of the entity
 * \var MediaPathAllocator::Source::encoding
 * \brief The class of images the source outputs
 * \var MediaPathAllocator::Source::mbusCodes
 * \brief The media bus formats of the source pad
 * \var MediaPathAllocator::Source::candidates
 * \brief The topology paths from the capture nodes to the source
 * \var MediaPathAllocator::Source::path
 * \brief The selected path, with the streams of its routed hops
 * \var MediaPathAllocator::Source::claimed
 * \brief The source is used by a camera, and keeps its path
 *
 * \fn MediaPathAllocator::Source::hasPath()
 * \brief Tell if a path is selected for the source
 * \return True if the source has a path to a capture node
 */

/**
 * \brief Retrieve the capture video node of the path of the source
 * \return The capture node entity, or nullptr if the source has no path
 */
MediaEntity *MediaPathAllocator::Source::captureNode() const
{
	return path.empty() ? nullptr : path.front().entity;
}

/**
 * \brief Retrieve the entity that feeds the capture video node
 * \return The receiver entity, or nullptr if the source has no path
 */
MediaEntity *MediaPathAllocator::Source::receiver() const
{
	return path.size() < 2 ? nullptr : path[1].entity;
}

/**
 * \brief Construct a MediaPathAllocator
 */
MediaPathAllocator::MediaPathAllocator()
	: media_(nullptr)
{
}

MediaPathAllocator::~MediaPathAllocator() = default;

/**
 * \brief Retrieve the name of an encoding
 * \param[in] encoding The encoding
 * \return The name of the encoding
 */
const char *MediaPathAllocator::encodingName(Encoding encoding)
{
	switch (encoding) {
	case Encoding::Raw:
		return "raw";
	case Encoding::Yuv:
		return "YUV";
	case Encoding::Rgb:
		return "RGB";
	default:
		return "unknown";
	}
}

/**
 * \brief Format a path as a string, from the capture node to the source
 * \param[in] path The path
 * \return The path as a string
 */
std::string MediaPathAllocator::toString(const Path &path)
{
	std::ostringstream out;
	for (const PipelineNode &node : path)
		out << (&node == &path.front() ? "" : " <- ") << node;
	return out.str();
}

/**
 * \brief Tell if a hop of a path crosses an entity
 * \param[in] path The path
 * \param[in] i The index of the hop
 *
 * A hop goes from path[i], a source pad stream of an entity, to path[i + 1],
 * the sink pad stream of the same entity that feeds it. Other hops are links.
 *
 * \return True if path[i] and path[i + 1] are pads of the same entity
 */
bool MediaPathAllocator::isEntityHop(const Path &path, size_t i)
{
	return i + 1 < path.size() && path[i].entity == path[i + 1].entity;
}

/**
 * \brief Enable the links of a path
 * \param[in] path The path
 * \param[in] exclusive Disable the other links to the sink pads of the path
 *
 * When \a exclusive is false, a link whose sink pad already has another
 * mutable link enabled is left alone and the function fails with -EBUSY.
 *
 * \return 0 on success or a negative error code otherwise
 */
int MediaPathAllocator::enablePath(const Path &path, bool exclusive)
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
			LOG(MediaPath, Debug)
				<< "Failed to enable the link " << source << " -> " << sink;
			return ret;
		}
	}

	return 0;
}

/**
 * \brief Retrieve the subdevice of an entity
 * \param[in] entity The entity
 *
 * The subdevices are opened on first use and cached.
 *
 * \return The subdevice, or nullptr if the entity isn't a subdevice or can't
 * be opened
 */
V4L2Subdevice *MediaPathAllocator::subdev(const MediaEntity *entity)
{
	if (entity->type() != MediaEntity::Type::V4L2Subdevice)
		return nullptr;

	auto it = subdevs_.find(entity);
	if (it != subdevs_.end())
		return it->second.get();

	auto sd = std::make_unique<V4L2Subdevice>(entity);
	if (sd->open() < 0) {
		LOG(MediaPath, Warning) << "Failed to open " << entity->name();
		sd.reset();
	}

	return subdevs_.emplace(entity, std::move(sd)).first->second.get();
}

/**
 * \brief Tell if an entity is a subdevice that supports streams
 * \param[in] entity The entity
 * \return True if the entity supports the V4L2 streams API
 */
bool MediaPathAllocator::supportsStreams(const MediaEntity *entity)
{
	V4L2Subdevice *sd = subdev(entity);
	return sd && sd->caps().hasStreams();
}

MediaPathAllocator::Encoding MediaPathAllocator::classify(Source *source)
{
	V4L2Subdevice *sd = subdev(source->entity);
	if (!sd)
		return Encoding::Unknown;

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

	/* A source that outputs processed images is used as such. */
	if (yuv)
		return Encoding::Yuv;
	if (rgb)
		return Encoding::Rgb;
	if (raw)
		return Encoding::Raw;
	return Encoding::Unknown;
}

/**
 * \brief Enumerate the sources of a media device and select their paths
 * \param[in] media The media device
 * \param[in] ignored Names of the sources to leave out
 *
 * A source is ignored when its entity name starts with one of the \a ignored
 * names followed by a space or the end of the name: "D4XX imu" matches
 * "D4XX imu 25-0010" but "D4XX i" doesn't. No path, route or link is set up
 * for ignored sources.
 *
 * \return The number of sources found
 */
int MediaPathAllocator::enumerate(MediaDevice *media,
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

		std::vector<Path> paths;
		if (topology.walkUpstream(entity, &paths) < 0)
			continue;

		for (Path &path : paths) {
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
				source->encoding = Encoding::Unknown;
				source->claimed = false;
				sources_.push_back(std::move(source));
				it = std::prev(sources_.end());
			}

			(*it)->candidates.push_back(std::move(path));
		}

		/* The capture node pad carries a single stream. */
		if (active.walkUpstream({ entity, 0, 0 }, &paths) < 0)
			continue;

		for (Path &path : paths) {
			if (path.size() >= 2)
				activePaths_.push_back(std::move(path));
		}
	}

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
			LOG(MediaPath, Info) << "Ignoring source '" << name << "'";
		return skip;
	};
	sources_.erase(std::remove_if(sources_.begin(), sources_.end(), isIgnored),
		       sources_.end());

	for (std::unique_ptr<Source> &source : sources_)
		source->encoding = classify(source.get());

	selectPaths();

	for (const std::unique_ptr<Source> &source : sources_) {
		LOG(MediaPath, Info)
			<< "Found " << encodingName(source->encoding)
			<< " source '" << source->entity->name() << "'["
			<< source->pad << "]: "
			<< (source->hasPath() ? toString(source->path)
					      : "no capture path available");
	}

	return sources_.size();
}

void MediaPathAllocator::markUsed(const Path &path, std::set<PadStream> &usedStreams)
{
	for (const PipelineNode &node : path)
		usedStreams.insert({ node.entity, node.pad, node.stream });
}

/**
 * \brief Select the paths of the sources
 * \param[in] reservedNodes Capture nodes that no source may use
 *
 * Claimed sources keep their path. The others get a path of the current
 * routing and link states if one is free, or else a free topology path.
 */
void MediaPathAllocator::selectPaths(const std::set<const MediaEntity *> &reservedNodes)
{
	std::set<const MediaEntity *> usedNodes = reservedNodes;
	std::set<PadStream> usedStreams;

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

bool MediaPathAllocator::selectActivePath(Source *source,
					  std::set<const MediaEntity *> &usedNodes,
					  std::set<PadStream> &usedStreams)
{
	for (const Path &path : activePaths_) {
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

bool MediaPathAllocator::allocatePath(Source *source,
				      std::set<const MediaEntity *> &usedNodes,
				      std::set<PadStream> &usedStreams)
{
	for (const Path &candidate : source->candidates) {
		if (usedNodes.count(candidate.front().entity))
			continue;

		Path path = candidate;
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
bool MediaPathAllocator::allocateStreams(Path &path, const std::set<PadStream> &usedStreams)
{
	for (size_t i = path.size() - 1; i > 0; --i) {
		PipelineNode &next = path[i - 1];

		if (i >= 2 && isEntityHop(path, i - 1) &&
		    path[i - 2].entity->type() == MediaEntity::Type::V4L2VideoDevice)
			next.stream = 0;
		else if (isEntityHop(path, i - 1) && supportsStreams(path[i].entity))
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
unsigned int MediaPathAllocator::activeRouteStream(const MediaEntity *entity,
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

/**
 * \brief Retrieve the routes of the selected paths through a subdevice
 * \param[in] entity The subdevice entity
 *
 * As setting the routing of a subdevice replaces its routing table, the table
 * of a subdevice shared by several sources must hold the routes of all of
 * them.
 *
 * \return The routes, sorted by sink pad and stream
 */
V4L2Subdevice::Routing MediaPathAllocator::routes(const MediaEntity *entity) const
{
	V4L2Subdevice::Routing routing;

	for (const std::unique_ptr<Source> &source : sources_) {
		const Path &path = source->path;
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

/**
 * \brief Apply a format along a path
 * \param[in] path The path
 * \param[inout] format The format of the source pad
 *
 * Set the format on the source pad of the path, and then on each subdevice
 * pad downstream: the sink pads, and the source pads of the routed hops whose
 * format the subdevice didn't propagate. The source may adjust the size, in
 * which case \a format is updated.
 *
 * Pads that already have the format are skipped. This lets a path be
 * configured while another one that shares subdevices with it streams, as
 * drivers refuse format changes on the entities of a started media pipeline.
 *
 * On failure, the pads already changed get their previous formats back, as a
 * path left with different formats on the two ends of a link would make the
 * start of any stream that shares subdevices with it fail link validation.
 *
 * \return 0 on success or a negative error code otherwise
 */
int MediaPathAllocator::applyFormat(const Path &path, V4L2SubdeviceFormat *format)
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
				LOG(MediaPath, Warning)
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
		const bool routedSource = i < path.size() - 1 && isEntityHop(path, i);

		V4L2SubdeviceFormat current{};
		bool known = sd->getFormat(stream, &current) == 0;
		if (known && current.code == fmt.code && current.size == fmt.size)
			continue;

		V4L2SubdeviceFormat request = fmt;
		int ret = sd->setFormat(stream, &request);
		if (ret < 0 && routedSource) {
			/* The capture node format check catches a mismatch. */
			LOG(MediaPath, Warning)
				<< "Failed to set " << fmt << " on " << node;
			continue;
		}
		if (ret < 0) {
			LOG(MediaPath, Error)
				<< "Failed to set " << fmt << " on " << node;
			return rollback(ret);
		}

		if (known && current.code)
			changes.push_back({ sd, stream, current });

		if (request.code != fmt.code || request.size != fmt.size) {
			if (i != path.size() - 1) {
				LOG(MediaPath, Error)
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

/**
 * \brief Enable the links of the path of a source
 * \param[in] source The source
 * \param[in] sharing How to treat the paths of the other sources
 *
 * The links of the path of \a source are enabled, disabling the other links to
 * the same sink pads.
 *
 * Links can't be changed on the entities of a started media pipeline, which
 * includes all those that share a multiplexed link with a streaming camera.
 * With Sharing::Shared, the links of the paths of the other claimed sources
 * are thus enabled too, when this doesn't disturb links already in use. With
 * Sharing::Exclusive, the capture links of the other sources are disabled
 * instead, which fails with -EBUSY if one of them streams.
 *
 * \return 0 on success or a negative error code otherwise
 */
int MediaPathAllocator::setupLinks(const Source &source, Sharing sharing)
{
	if (sharing == Sharing::Exclusive) {
		for (const auto &other : sources_) {
			if (other.get() == &source || !other->hasPath())
				continue;
			if (isStreaming(other->captureNode()))
				return -EBUSY;

			const MediaPad *pad =
				other->captureNode()->getPadByIndex(other->path.front().pad);
			for (MediaLink *link : pad->links()) {
				if (!(link->flags() & MEDIA_LNK_FL_ENABLED) ||
				    (link->flags() & MEDIA_LNK_FL_IMMUTABLE))
					continue;
				int ret = link->setEnabled(false);
				if (ret < 0)
					return ret;
			}
		}
	}

	int ret = enablePath(source.path, true);
	if (ret < 0) {
		LOG(MediaPath, Error)
			<< "Failed to enable the links of " << toString(source.path)
			<< ": " << strerror(-ret);
		return ret;
	}

	if (sharing == Sharing::Exclusive)
		return 0;

	for (const auto &other : sources_) {
		if (other.get() == &source || !other->hasPath() || !other->claimed)
			continue;

		ret = enablePath(other->path, false);
		if (ret < 0)
			LOG(MediaPath, Debug)
				<< "Links of " << toString(other->path)
				<< " left as they are: " << strerror(-ret);
	}

	return 0;
}

/**
 * \brief Set the routes of the path of a source
 * \param[in] source The source
 * \param[in] sharing How to treat the paths of the other sources
 * \param[out] rerouted The subdevices whose routing changed
 *
 * Make sure the routing table of each stream-aware subdevice of the path holds
 * the route of \a source. With Sharing::Shared, the table also holds the
 * routes of the other claimed sources through the same receiver: the routing
 * of a subdevice can't be changed while a stream flows through it, so the
 * first camera configured prepares the routes of the others. With
 * Sharing::Exclusive, the table holds the route of \a source only.
 *
 * The routing of a subdevice is left alone when it already holds exactly the
 * routes, as setting it resets the stream state of the subdevice. It is never
 * changed while streams flow through the subdevice: some drivers accept it,
 * which breaks the running streams.
 *
 * Failing to add the routes of the other sources isn't fatal, failing to add
 * the route of \a source is.
 *
 * \return 0 on success or a negative error code otherwise
 */
int MediaPathAllocator::setupRouting(const Source &source, Sharing sharing,
				     std::set<const MediaEntity *> *rerouted)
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

	std::vector<const Path *> paths{ &source.path };
	if (sharing == Sharing::Shared) {
		for (const auto &other : sources_) {
			if (other.get() != &source && other->hasPath() && other->claimed &&
			    other->receiver() == source.receiver())
				paths.push_back(&other->path);
		}
	}

	for (const Path *selectedPath : paths) {
		const Path &path = *selectedPath;

		for (size_t i = 0; i + 1 < path.size(); ++i) {
			if (!isEntityHop(path, i) || !supportsStreams(path[i].entity))
				continue;

			MediaEntity *entity = path[i].entity;
			V4L2Subdevice *sd = subdev(entity);
			const V4L2Subdevice::Route own{ { path[i + 1].pad, path[i + 1].stream },
							{ path[i].pad, path[i].stream },
							V4L2_SUBDEV_ROUTE_FL_ACTIVE };

			V4L2Subdevice::Routing current;
			int ret = sd->getRouting(&current);
			if (ret < 0)
				return ret;

			V4L2Subdevice::Routing routing = sharing == Sharing::Exclusive
								 ? V4L2Subdevice::Routing{ own }
								 : routes(entity);
			const bool ownMissing = !isActive(current, own);
			const size_t activeCount =
				std::count_if(current.begin(), current.end(),
					      [](const V4L2Subdevice::Route &route) {
						      return route.flags & V4L2_SUBDEV_ROUTE_FL_ACTIVE;
					      });
			if (!ownMissing && activeCount == routing.size() &&
			    std::all_of(routing.begin(), routing.end(),
					[&](const V4L2Subdevice::Route &r) {
						return isActive(current, r);
					}))
				continue;

			if (isStreaming(entity)) {
				if (!ownMissing)
					continue;

				LOG(MediaPath, Error)
					<< "Can't route " << path[i + 1] << " to " << path[i]
					<< " while streams flow through " << entity->name();
				return -EBUSY;
			}

			LOG(MediaPath, Info)
				<< "Setting " << routing.size() << " route(s) on "
				<< entity->name();

			ret = sd->setRouting(&routing);
			if (ret < 0 && !ownMissing) {
				LOG(MediaPath, Warning)
					<< "Failed to add the routes of other sources to "
					<< entity->name() << ": " << strerror(-ret);
				continue;
			}
			if (ret < 0) {
				LOG(MediaPath, Error)
					<< "Failed to set the routing of " << entity->name();
				return ret;
			}

			rerouted->insert(entity);
		}
	}

	return 0;
}

/**
 * \brief Make the paths of the other sources valid after setting up a path
 * \param[in] source The source whose path was set up
 * \param[in] rerouted The subdevices whose routing changed
 *
 * Starting a stream validates all the enabled links of its media pipeline,
 * which spans the paths of all the sources that share a multiplexed link, up
 * to their capture nodes. This function makes the paths of the other sources
 * valid:
 *
 * - Setting the routing of a subdevice resets the formats of all its streams.
 *   The formats of the sources routed through the subdevices in \a rerouted
 *   are restored from the current format of each source.
 * - The capture node of each other claimed source that shares subdevices with
 *   the path of \a source, isn't streaming, and whose capture link is
 *   enabled, gets the format of its receiver stream.
 */
void MediaPathAllocator::prepareOtherPaths(const Source &source,
					   const std::set<const MediaEntity *> &rerouted)
{
	for (const auto &other : sources_) {
		if (other.get() == &source || !other->hasPath())
			continue;

		const Path &path = other->path;
		bool affected = std::any_of(path.begin(), path.end(),
					    [&](const PipelineNode &node) {
						    return rerouted.count(node.entity);
					    });
		if (affected) {
			V4L2Subdevice *sd = subdev(other->entity);
			V4L2SubdeviceFormat fmt{};
			if (sd && sd->getFormat({ path.back().pad, path.back().stream }, &fmt) == 0) {
				LOG(MediaPath, Debug)
					<< "Restoring " << fmt << " along " << toString(path);

				if (applyFormat(path, &fmt) < 0)
					LOG(MediaPath, Warning)
						<< "Failed to restore the format of "
						<< other->entity->name();
			}
		}

		if (!other->claimed || isStreaming(other->captureNode()))
			continue;

		/* Only the sources that share subdevices with the path matter. */
		bool shared = std::any_of(path.begin(), path.end(),
					  [&](const PipelineNode &node) {
						  return node.entity->type() ==
								 MediaEntity::Type::V4L2Subdevice &&
							 std::any_of(source.path.begin(),
								     source.path.end(),
								     [&](const PipelineNode &own) {
									     return own.entity == node.entity;
								     });
					  });
		if (shared)
			prepareCaptureNode(*other);
	}
}

/*
 * Set the capture node format of a source to match its receiver stream, with
 * the first memory format that the capture node writes the bus format in.
 */
void MediaPathAllocator::prepareCaptureNode(const Source &source)
{
	const Path &path = source.path;
	const MediaPad *sinkPad = path[0].entity->getPadByIndex(path[0].pad);
	bool enabled = std::any_of(sinkPad->links().begin(), sinkPad->links().end(),
				   [&](const MediaLink *link) {
					   return (link->flags() & MEDIA_LNK_FL_ENABLED) &&
						  link->source()->entity() == path[1].entity &&
						  link->source()->index() == path[1].pad;
				   });
	if (!enabled)
		return;

	V4L2Subdevice *receiver = subdev(path[1].entity);
	V4L2SubdeviceFormat fmt{};
	if (!receiver || receiver->getFormat({ path[1].pad, path[1].stream }, &fmt) < 0)
		return;

	V4L2VideoDevice video(path[0].entity);
	if (video.open() < 0)
		return;

	V4L2PixelFormat fourcc;
	for (const auto &[format, sizes] : video.formats(fmt.code)) {
		if (format.toPixelFormat(false).isValid()) {
			fourcc = format;
			break;
		}
	}
	if (!fourcc.isValid())
		return;

	V4L2DeviceFormat captureFormat;
	captureFormat.fourcc = fourcc;
	captureFormat.size = fmt.size;
	int ret = video.setFormat(&captureFormat);
	if (ret < 0)
		LOG(MediaPath, Warning)
			<< "Failed to set " << captureFormat << " on "
			<< video.deviceNode() << " for " << source.entity->name();
	else
		LOG(MediaPath, Debug)
			<< "Prepared " << video.deviceNode() << " with " << captureFormat
			<< " for " << source.entity->name();
}

/**
 * \brief Record that a stream starts or stops flowing along a path
 * \param[in] path The path
 * \param[in] streaming True when the stream starts, false when it stops
 *
 * Streams are counted per entity, so that the routing of entities that
 * streams flow through is left alone.
 */
void MediaPathAllocator::setStreaming(const Path &path, bool streaming)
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

/**
 * \brief Tell if a stream flows through an entity
 * \param[in] entity The entity
 * \return True if a stream recorded with setStreaming() flows through \a entity
 */
bool MediaPathAllocator::isStreaming(const MediaEntity *entity) const
{
	return streaming_.count(entity);
}

/**
 * \brief Find the source of an entity
 * \param[in] entity The source entity
 * \return The source, or nullptr if \a entity isn't a source
 */
MediaPathAllocator::Source *MediaPathAllocator::find(const MediaEntity *entity) const
{
	for (const std::unique_ptr<Source> &source : sources_) {
		if (source->entity == entity)
			return source.get();
	}

	return nullptr;
}

/**
 * \brief Find the source of a subdevice node
 * \param[in] deviceNode The subdevice node path
 * \return The source, or nullptr if no source has the device node
 */
MediaPathAllocator::Source *
MediaPathAllocator::findByDeviceNode(const std::string &deviceNode) const
{
	for (const std::unique_ptr<Source> &source : sources_) {
		if (source->entity->deviceNode() == deviceNode)
			return source.get();
	}

	return nullptr;
}

/**
 * \fn MediaPathAllocator::media()
 * \brief Retrieve the media device
 * \return The media device of the last enumeration
 */

/**
 * \fn MediaPathAllocator::sources()
 * \brief Retrieve the sources
 * \return The sources found by the last enumeration
 */

} /* namespace libcamera */
