/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * Stream-aware media graph traversal
 */

#include "libcamera/internal/media_graph_walker.h"

#include <algorithm>
#include <errno.h>
#include <set>
#include <string.h>

#include <linux/media.h>
#include <linux/v4l2-subdev.h>

#include <libcamera/base/log.h>

#include "libcamera/internal/media_device.h"
#include "libcamera/internal/media_object.h"

/**
 * \file media_graph_walker.h
 * \brief Traversal of the media graph upstream of an entity, with pad and
 * stream tracking
 */

namespace libcamera {

LOG_DEFINE_CATEGORY(MediaGraphWalker)

/**
 * \struct PipelineNode
 * \brief A traversal state of the media graph walker: a stream on a pad
 *
 * A PipelineNode identifies a stream on one pad of a media entity. The
 * walker records a node for every pad it crosses, so a path through a
 * subdevice contains both the source pad and stream the walker arrived on
 * and the sink pad and stream the subdevice routes them from.
 *
 * Tracking the pad and stream, and not only the entity, keeps multiplexed
 * streams apart: a deserializer can carry the streams of several sensors
 * through a single source pad.
 */

/**
 * \var PipelineNode::entity
 * \brief The media entity
 */

/**
 * \var PipelineNode::pad
 * \brief The index of the pad on the entity
 */

/**
 * \var PipelineNode::stream
 * \brief The stream ID on the pad
 *
 * The stream ID is always 0 in MediaGraphWalker::Mode::Topology, and for
 * pads of entities that do not support streams.
 */

/**
 * \brief Compare two pipeline nodes for equality
 * \param[in] lhs The first node
 * \param[in] rhs The second node
 * \return True if the two nodes refer to the same stream on the same pad
 */
bool operator==(const PipelineNode &lhs, const PipelineNode &rhs)
{
	return lhs.entity == rhs.entity && lhs.pad == rhs.pad &&
	       lhs.stream == rhs.stream;
}

/**
 * \fn bool operator!=(const PipelineNode &lhs, const PipelineNode &rhs)
 * \brief Compare two pipeline nodes for inequality
 * \param[in] lhs The first node
 * \param[in] rhs The second node
 * \return True if the two nodes differ
 */

/**
 * \brief Insert a text representation of a PipelineNode into an output stream
 * \param[in] out The output stream
 * \param[in] node The pipeline node
 * \return The output stream \a out
 */
std::ostream &operator<<(std::ostream &out, const PipelineNode &node)
{
	out << "'" << (node.entity ? node.entity->name() : "<null>") << "'["
	    << node.pad << "/" << node.stream << "]";
	return out;
}

/**
 * \class MediaGraphWalker
 * \brief Walk the media graph upstream from a sink pad
 *
 * The MediaGraphWalker finds the paths that lead to a sink pad, typically
 * the pad of a capture video node or of a CSI-2 receiver, from the entities
 * that feed it, typically camera sensors. It knows nothing about specific
 * entities or platforms: it relies only on the media graph of a MediaDevice
 * and, in Mode::ActiveStreams, on the routing tables of the subdevices.
 *
 * A walk produces a list of paths. Each path is a list of PipelineNode,
 * ordered from the start node upstream. It holds a node for every pad
 * crossed: for each link, the sink pad and then the source pad on the other
 * side of the link, and for each entity, the source pad and then the sink
 * pad it is fed from. A path ends at the origin of the data: on the source
 * pad of an entity that has no sink pads (for instance a sensor without
 * internal pads), or on an internal sink pad that a route originates from
 * (for instance the image or embedded data pad of a sensor that supports
 * streams). Dead ends, such as a CSI-2 receiver with no sensor connected or
 * a source pad stream that no active route feeds, are not reported.
 *
 * A deserializer that multiplexes four sensors on one source pad yields
 * four paths in Mode::ActiveStreams, one per stream, each with the pad and
 * stream IDs used on every hop:
 *
 * \code{.unparsed}
 * 'csi2'[0/1] <- 'deser'[4/1] <- 'deser'[1/0] <- 'sensor b'[0/0]
 * \endcode
 */

/**
 * \enum MediaGraphWalker::Mode
 * \brief Select which links and routes the walker follows
 *
 * \var MediaGraphWalker::Mode::Topology
 * \brief Follow every link, enabled or not, and from each entity, every sink
 * pad that has a link, regardless of routing. This discovers all the
 * entities, such as sensors and bridges, that can feed the start pad. The
 * stream IDs are always 0.
 *
 * \var MediaGraphWalker::Mode::ActiveStreams
 * \brief Follow enabled links only and, through subdevices that support
 * streams, the active routes only, preserving the pad and stream IDs. This
 * finds the current data path of each stream. Entities that do not support
 * streams pass the stream through every sink pad that has an enabled link.
 */

/**
 * \typedef MediaGraphWalker::Path
 * \brief A path through the media graph, from the start node upstream
 */

/**
 * \typedef MediaGraphWalker::SubdevProvider
 * \brief A function that returns an open V4L2Subdevice for a media entity
 *
 * Pipeline handlers usually own the V4L2Subdevice instances of their
 * entities. The provider lets the walker use them to read the routing
 * tables, instead of opening the subdevices again. The provider can return
 * nullptr for entities it doesn't own, in which case the walker opens the
 * subdevice itself.
 */

/**
 * \brief Construct a MediaGraphWalker
 * \param[in] media The media device whose graph to walk
 * \param[in] mode The traversal mode
 * \param[in] provider The optional provider of open subdevices
 */
MediaGraphWalker::MediaGraphWalker(MediaDevice *media, Mode mode,
				   SubdevProvider provider)
	: media_(media), mode_(mode), provider_(std::move(provider))
{
}

MediaGraphWalker::~MediaGraphWalker() = default;

/**
 * \fn MediaGraphWalker::media()
 * \brief Retrieve the media device whose graph the walker walks
 * \return The media device
 */

/**
 * \fn MediaGraphWalker::mode()
 * \brief Retrieve the traversal mode
 * \return The traversal mode
 */

/**
 * \brief Find the paths that lead to a sink pad stream
 * \param[in] start The sink pad and stream to start from
 * \param[out] paths The paths found, each starting with \a start
 *
 * In Mode::Topology, the stream of \a start is ignored and treated as 0.
 *
 * The routing tables are read once per walk, at the time of the walk.
 *
 * \return 0 on success, or a negative error code if \a start is invalid or
 * a routing table can't be read
 */
int MediaGraphWalker::walkUpstream(const PipelineNode &start,
				   std::vector<Path> *paths)
{
	paths->clear();
	routing_.clear();

	if (!start.entity || start.entity->device() != media_) {
		LOG(MediaGraphWalker, Error)
			<< "Start entity is not part of " << media_->deviceNode();
		return -EINVAL;
	}

	const MediaPad *pad = start.entity->getPadByIndex(start.pad);
	if (!pad || !(pad->flags() & MEDIA_PAD_FL_SINK)) {
		LOG(MediaGraphWalker, Error)
			<< start << " is not a sink pad";
		return -EINVAL;
	}

	PipelineNode first = start;
	if (mode_ == Mode::Topology)
		first.stream = 0;

	Path path{ first };
	int ret = walk(path, paths);
	if (ret)
		paths->clear();

	return ret;
}

/**
 * \brief Find the paths that lead to any sink pad of an entity
 * \param[in] entity The entity to start from
 * \param[out] paths The paths found
 *
 * Walk upstream from stream 0 of every sink pad of \a entity, for instance
 * from a capture video node.
 *
 * \return 0 on success, or a negative error code otherwise
 */
int MediaGraphWalker::walkUpstream(MediaEntity *entity, std::vector<Path> *paths)
{
	paths->clear();

	if (!entity)
		return -EINVAL;

	for (const MediaPad *pad : entity->pads()) {
		if (!(pad->flags() & MEDIA_PAD_FL_SINK))
			continue;

		std::vector<Path> padPaths;
		int ret = walkUpstream({ entity, pad->index(), 0 }, &padPaths);
		if (ret) {
			paths->clear();
			return ret;
		}

		paths->insert(paths->end(), padPaths.begin(), padPaths.end());
	}

	return 0;
}

/**
 * \brief Retrieve the entities of a set of paths
 * \param[in] paths The paths
 * \return The entities found in \a paths, without duplicates, in the order
 * they first appear
 */
std::vector<MediaEntity *>
MediaGraphWalker::entities(const std::vector<Path> &paths)
{
	std::vector<MediaEntity *> result;
	std::set<MediaEntity *> seen;

	for (const Path &path : paths) {
		for (const PipelineNode &node : path) {
			if (seen.insert(node.entity).second)
				result.push_back(node.entity);
		}
	}

	return result;
}

/**
 * \brief Retrieve the entities of a set of paths that have a function
 * \param[in] paths The paths
 * \param[in] function The entity function (MEDIA_ENT_F_*)
 *
 * For instance, MEDIA_ENT_F_CAM_SENSOR selects the camera sensors and
 * MEDIA_ENT_F_VID_IF_BRIDGE the bridges such as CSI-2 receivers and
 * deserializers.
 *
 * \return The entities found in \a paths with function \a function, without
 * duplicates, in the order they first appear
 */
std::vector<MediaEntity *>
MediaGraphWalker::entities(const std::vector<Path> &paths, unsigned int function)
{
	std::vector<MediaEntity *> result = entities(paths);

	std::erase_if(result, [function](const MediaEntity *entity) {
		return entity->function() != function;
	});

	return result;
}

/*
 * Extend path, whose last node is a sink pad stream, through each link of
 * that pad, and record the complete paths.
 */
int MediaGraphWalker::walk(Path &path, std::vector<Path> *paths)
{
	const PipelineNode sinkNode = path.back();
	const MediaPad *sink = sinkNode.entity->getPadByIndex(sinkNode.pad);
	std::vector<MediaPad *> sources = linkedSourcePads(sink);

	if (sources.empty()) {
		/*
		 * expandSource() only continues through sink pads that have
		 * upstream links or are internal, so this is an internal pad
		 * that a route originates from, or a start pad without links.
		 */
		if (path.size() > 1)
			paths->push_back(path);
		return 0;
	}

	for (const MediaPad *source : sources) {
		PipelineNode sourceNode{ source->entity(), source->index(),
					 sinkNode.stream };

		if (std::find(path.begin(), path.end(), sourceNode) != path.end()) {
			LOG(MediaGraphWalker, Warning)
				<< "Loop detected at " << sourceNode;
			continue;
		}

		path.push_back(sourceNode);

		std::vector<PipelineNode> next;
		int ret = expandSource(path, &next);
		if (ret)
			return ret;

		if (next.empty()) {
			if (isOrigin(source->entity()))
				paths->push_back(path);
			else
				LOG(MediaGraphWalker, Debug)
					<< "Dead end at " << sourceNode;
		}

		for (const PipelineNode &node : next) {
			if (std::find(path.begin(), path.end(), node) != path.end()) {
				LOG(MediaGraphWalker, Warning)
					<< "Loop detected at " << node;
				continue;
			}

			path.push_back(node);
			ret = walk(path, paths);
			path.pop_back();
			if (ret)
				return ret;
		}

		path.pop_back();
	}

	return 0;
}

/*
 * Find the sink pad streams of the entity of the last node of path, a source
 * pad stream, that feed that source pad stream.
 */
int MediaGraphWalker::expandSource(Path &path, std::vector<PipelineNode> *next)
{
	const PipelineNode &sourceNode = path.back();
	MediaEntity *entity = sourceNode.entity;

	if (mode_ == Mode::ActiveStreams &&
	    entity->type() == MediaEntity::Type::V4L2Subdevice) {
		const EntityRouting *routing;
		int ret = this->routing(entity, &routing);
		if (ret)
			return ret;

		if (routing->supportsStreams) {
			for (const V4L2Subdevice::Route &route : routing->routes) {
				if (!(route.flags & V4L2_SUBDEV_ROUTE_FL_ACTIVE) ||
				    route.source.pad != sourceNode.pad ||
				    route.source.stream != sourceNode.stream)
					continue;

				const MediaPad *pad = entity->getPadByIndex(route.sink.pad);
				if (!pad) {
					LOG(MediaGraphWalker, Error)
						<< "Entity '" << entity->name()
						<< "' has a route from invalid pad "
						<< route.sink.pad;
					return -EINVAL;
				}

				if (!(pad->flags() & MEDIA_PAD_FL_INTERNAL) &&
				    !hasUpstream(pad)) {
					LOG(MediaGraphWalker, Debug)
						<< "Ignoring route " << route.sink
						<< " -> " << route.source << " of '"
						<< entity->name()
						<< "': sink pad has no enabled link";
					continue;
				}

				next->push_back({ entity, route.sink.pad,
						  route.sink.stream });
			}

			return 0;
		}
	}

	/* Without routing, every connected sink pad feeds every source pad. */
	for (const MediaPad *pad : entity->pads()) {
		if (!(pad->flags() & MEDIA_PAD_FL_SINK) || !hasUpstream(pad))
			continue;

		next->push_back({ entity, pad->index(), sourceNode.stream });
	}

	return 0;
}

/*
 * Retrieve the source pads linked to a sink pad: through all links in
 * Mode::Topology, through enabled links in Mode::ActiveStreams.
 */
std::vector<MediaPad *> MediaGraphWalker::linkedSourcePads(const MediaPad *sink) const
{
	std::vector<MediaPad *> sources;

	for (const MediaLink *link : sink->links()) {
		if (link->sink() != sink)
			continue;

		if (mode_ == Mode::ActiveStreams &&
		    !(link->flags() & MEDIA_LNK_FL_ENABLED))
			continue;

		sources.push_back(link->source());
	}

	return sources;
}

bool MediaGraphWalker::hasUpstream(const MediaPad *sink) const
{
	return !linkedSourcePads(sink).empty();
}

/*
 * An entity is the origin of the data on its source pads if it has no sink
 * pads, other than internal ones.
 */
bool MediaGraphWalker::isOrigin(const MediaEntity *entity)
{
	return std::none_of(entity->pads().begin(), entity->pads().end(),
			    [](const MediaPad *pad) {
				    return (pad->flags() & MEDIA_PAD_FL_SINK) &&
					   !(pad->flags() & MEDIA_PAD_FL_INTERNAL);
			    });
}

/*
 * Retrieve the active routing table of a subdevice, read once per walk.
 */
int MediaGraphWalker::routing(MediaEntity *entity, const EntityRouting **routing)
{
	auto it = routing_.find(entity);
	if (it != routing_.end()) {
		*routing = &it->second;
		return 0;
	}

	V4L2Subdevice *sd = subdev(entity);
	if (!sd)
		return -ENODEV;

	EntityRouting entry{ sd->caps().hasStreams(), {} };
	if (entry.supportsStreams) {
		int ret = sd->getRouting(&entry.routes, V4L2Subdevice::ActiveFormat);
		if (ret) {
			LOG(MediaGraphWalker, Error)
				<< "Failed to read the routing of '"
				<< entity->name() << "': " << strerror(-ret);
			return ret;
		}
	}

	*routing = &routing_.emplace(entity, std::move(entry)).first->second;
	return 0;
}

/*
 * Retrieve an open subdevice for an entity, from the provider if it has one,
 * or else opened by the walker and kept for its lifetime.
 */
V4L2Subdevice *MediaGraphWalker::subdev(MediaEntity *entity)
{
	if (provider_) {
		V4L2Subdevice *sd = provider_(entity);
		if (sd)
			return sd;
	}

	auto it = subdevs_.find(entity);
	if (it != subdevs_.end())
		return it->second.get();

	auto sd = std::make_unique<V4L2Subdevice>(entity);
	int ret = sd->open();
	if (ret) {
		LOG(MediaGraphWalker, Error)
			<< "Failed to open subdevice '" << entity->name()
			<< "': " << strerror(-ret);
		return nullptr;
	}

	return subdevs_.emplace(entity, std::move(sd)).first->second.get();
}

} /* namespace libcamera */
