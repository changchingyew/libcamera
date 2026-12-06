/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * Media controller configuration generated from the media graph
 */

#include "MediaCtlConfGenerator.h"

#include <algorithm>
#include <map>
#include <memory>
#include <set>
#include <sstream>

#include <linux/media.h>
#include <linux/v4l2-subdev.h>

#include <libcamera/base/log.h>

#include "libcamera/internal/bayer_format.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/media_graph_walker.h"
#include "libcamera/internal/media_object.h"
#include "libcamera/internal/v4l2_subdevice.h"

#include "iutils/Utils.h"

#include "MediaControl.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPU7Topology)

namespace {

/*
 * Open subdevices on demand, for the routing tables and the sensor formats,
 * and keep them open while the configuration is generated.
 */
class SubdevCache
{
public:
	V4L2Subdevice *get(const MediaEntity *entity)
	{
		auto it = subdevs_.find(entity);
		if (it != subdevs_.end())
			return it->second.get();

		auto sd = std::make_unique<V4L2Subdevice>(entity);
		if (sd->open() < 0) {
			LOG(IPU7Topology, Error)
				<< "Failed to open " << entity->name();
			sd.reset();
		}

		return subdevs_.emplace(entity, std::move(sd)).first->second.get();
	}

private:
	std::map<const MediaEntity *, std::unique_ptr<V4L2Subdevice>> subdevs_;
};

/*
 * The hop from path[i], a source pad stream of an entity, to path[i + 1], the
 * sink pad stream of the same entity that feeds it.
 */
bool isEntityHop(const MediaGraphWalker::Path &path, size_t i)
{
	return i + 1 < path.size() && path[i].entity == path[i + 1].entity;
}

bool supportsStreams(SubdevCache &subdevs, const MediaEntity *entity)
{
	if (entity->type() != MediaEntity::Type::V4L2Subdevice)
		return false;

	V4L2Subdevice *sd = subdevs.get(entity);
	return sd && sd->caps().hasStreams();
}

/*
 * Check that the current routing tables of the subdevices of a path route
 * each of its streams. Such a path is preferred, as it doesn't need the
 * routing to be changed: setting the routing of a subdevice resets its stream
 * state, which other cameras sharing it depend on.
 */
bool routedByCurrentRouting(SubdevCache &subdevs, const MediaGraphWalker::Path &path)
{
	for (size_t i = 1; i < path.size(); ++i) {
		if (!isEntityHop(path, i) || !supportsStreams(subdevs, path[i].entity))
			continue;

		V4L2Subdevice::Routing routing;
		if (subdevs.get(path[i].entity)->getRouting(&routing) < 0)
			return false;

		const PipelineNode &source = path[i];
		const PipelineNode &sink = path[i + 1];
		bool found = std::any_of(routing.begin(), routing.end(),
					 [&](const V4L2Subdevice::Route &route) {
						 return (route.flags & V4L2_SUBDEV_ROUTE_FL_ACTIVE) &&
							route.sink.pad == sink.pad &&
							route.sink.stream == sink.stream &&
							route.source.pad == source.pad &&
							route.source.stream == source.stream;
					 });
		if (!found)
			return false;
	}

	return true;
}

/*
 * Match the sensor entity name the way the HAL does: the sensor name of the
 * configuration file up to the first '-', followed by the I2C address.
 */
bool matchesSensor(const MediaEntity *entity, const std::string &sensorName)
{
	if (entity->function() != MEDIA_ENT_F_CAM_SENSOR)
		return false;

	const std::string &name = entity->name();
	return name == sensorName || name.rfind(sensorName + " ", 0) == 0;
}

/* Select the largest Bayer format of the sensor source pad. */
bool sensorFormat(SubdevCache &subdevs, const PipelineNode &node,
		  unsigned int *code, Size *size)
{
	V4L2Subdevice *sd = subdevs.get(node.entity);
	if (!sd)
		return false;

	*code = 0;
	*size = {};
	for (const auto &[mbusCode, ranges] : sd->formats({ node.pad, node.stream })) {
		if (!BayerFormat::fromMbusCode(mbusCode).isValid())
			continue;

		for (const SizeRange &range : ranges) {
			if (range.max.width * range.max.height > size->width * size->height) {
				*code = mbusCode;
				*size = range.max;
			}
		}
	}

	return *code != 0;
}

} /* namespace */

} /* namespace libcamera */

namespace icamera {

using namespace libcamera;

int generateMediaCtlConfs(MediaControl *mc, const std::string &sinkEntityName,
			  PlatformData::StaticCfg::CameraInfo *cam)
{
	MediaDevice *media = mc ? mc->mediaDevice() : nullptr;
	if (!media)
		return -ENODEV;

	std::string sensorName = cam->sensorName.substr(0, cam->sensorName.find('-'));

	/* Topology paths from the capture video nodes to the sensor. */
	MediaGraphWalker walker(media, MediaGraphWalker::Mode::Topology);
	std::vector<MediaGraphWalker::Path> candidates;

	for (MediaEntity *entity : media->entities()) {
		if (entity->type() != MediaEntity::Type::V4L2VideoDevice)
			continue;

		std::vector<MediaGraphWalker::Path> paths;
		if (walker.walkUpstream(entity, &paths) < 0)
			continue;

		for (MediaGraphWalker::Path &path : paths) {
			if (path.size() < 2 || !matchesSensor(path.back().entity, sensorName))
				continue;

			if (!sinkEntityName.empty() &&
			    std::none_of(path.begin(), path.end(), [&](const PipelineNode &n) {
				    return n.entity->name() == sinkEntityName;
			    }))
				continue;

			candidates.push_back(std::move(path));
		}
	}

	if (candidates.empty()) {
		LOG(IPU7Topology, Warning)
			<< "No path from sensor " << sensorName
			<< (sinkEntityName.empty() ? "" : " through " + sinkEntityName)
			<< " to a capture video node";
		return -ENOENT;
	}

	/*
	 * Prefer the first path that the current routing tables feed, or else
	 * use the first path, whose routes are set when the camera starts.
	 */
	SubdevCache subdevs;
	auto it = std::find_if(candidates.begin(), candidates.end(),
			       [&](const MediaGraphWalker::Path &path) {
				       return routedByCurrentRouting(subdevs, path);
			       });
	if (it == candidates.end()) {
		LOG(IPU7Topology, Info)
			<< "No path from " << candidates[0].back().entity->name()
			<< " matches the current routing, the routing will be set";
		it = candidates.begin();
	}
	const MediaGraphWalker::Path &path = *it;
	const PipelineNode &sensor = path.back();

	unsigned int code;
	Size size;
	if (!sensorFormat(subdevs, sensor, &code, &size)) {
		LOG(IPU7Topology, Warning)
			<< "No Bayer format on " << sensor;
		return -EINVAL;
	}

	MediaCtlConf conf;
	conf.configMode.push_back(CameraUtils::getConfigModeByName("AUTO"));
	conf.outputWidth = size.width;
	conf.outputHeight = size.height;
	conf.format = BayerFormat::fromMbusCode(code).toV4L2PixelFormat().fourcc();

	/* Walk the path downstream, from the sensor to the capture node. */
	for (size_t i = path.size() - 1; i > 0; --i) {
		const PipelineNode &node = path[i];
		const std::string &name = node.entity->name();

		if (isEntityHop(path, i - 1)) {
			/* path[i] is a sink pad stream, routed to path[i - 1]. */
			if (supportsStreams(subdevs, node.entity)) {
				McRoute route;
				route.entityName = name;
				route.entity = mc->getEntityIdByName(name);
				route.sinkPad = node.pad;
				route.sinkStream = node.stream;
				route.srcPad = path[i - 1].pad;
				route.srcStream = path[i - 1].stream;
				route.flag = V4L2_SUBDEV_ROUTE_FL_ACTIVE;
				conf.routings[name].push_back(route);
			}
			continue;
		}

		/* path[i] is a source pad stream, linked to path[i - 1]. */
		const PipelineNode &sink = path[i - 1];

		if (i == path.size() - 1) {
			McFormat fmt;
			fmt.entityName = name;
			fmt.entity = mc->getEntityIdByName(name);
			fmt.pad = node.pad;
			fmt.stream = node.stream;
			fmt.width = size.width;
			fmt.height = size.height;
			fmt.pixelCode = code;
			fmt.type = RESOLUTION_TARGET;
			fmt.formatType = FC_FORMAT;
			conf.formats.push_back(fmt);
		}

		McLink link;
		link.srcEntityName = name;
		link.srcEntity = mc->getEntityIdByName(name);
		link.srcPad = node.pad;
		link.sinkEntityName = sink.entity->name();
		link.sinkEntity = mc->getEntityIdByName(link.sinkEntityName);
		link.sinkPad = sink.pad;
		link.enable = true;
		conf.links.push_back(link);

		if (sink.entity->type() == MediaEntity::Type::V4L2Subdevice) {
			McFormat fmt;
			fmt.entityName = link.sinkEntityName;
			fmt.entity = link.sinkEntity;
			fmt.pad = sink.pad;
			fmt.stream = sink.stream;
			fmt.width = size.width;
			fmt.height = size.height;
			fmt.pixelCode = code;
			fmt.type = RESOLUTION_TARGET;
			fmt.formatType = FC_FORMAT;
			conf.formats.push_back(fmt);
		}
	}

	McVideoNode node;
	node.name = path[0].entity->name();
	node.videoNodeType = VIDEO_GENERIC;
	conf.videoNodes.push_back(node);
	node.name = path[1].entity->name();
	node.videoNodeType = VIDEO_ISYS_RECEIVER;
	conf.videoNodes.push_back(node);
	node.name = sensor.entity->name();
	node.videoNodeType = VIDEO_PIXEL_ARRAY;
	conf.videoNodes.push_back(node);

	/* One configuration per MC ID that the stream configurations use. */
	std::set<int> mcIds;
	for (const auto &entry : cam->mStreamToMcMap) {
		if (entry.first >= 0)
			mcIds.insert(entry.first);
	}
	if (mcIds.empty())
		mcIds.insert(0);

	for (int mcId : mcIds) {
		conf.mcId = mcId;
		cam->mMediaCtlConfs.push_back(conf);
	}

	std::ostringstream route;
	for (const PipelineNode &n : path)
		route << (&n == &path.front() ? "" : " <- ") << n;
	LOG(IPU7Topology, Info)
		<< "Generated the topology of " << cam->sensorName << ": "
		<< route.str() << ", " << size << "-"
		<< BayerFormat::fromMbusCode(code).toString();

	return 0;
}

} /* namespace icamera */
