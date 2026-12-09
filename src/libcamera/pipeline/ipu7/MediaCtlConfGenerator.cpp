/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * Media controller configuration generated from the media graph
 */

#include "MediaCtlConfGenerator.h"

#include <set>

#include <linux/media.h>
#include <linux/v4l2-subdev.h>

#include <libcamera/base/log.h>

#include "libcamera/internal/bayer_format.h"
#include "libcamera/internal/media_object.h"
#include "libcamera/internal/v4l2_subdevice.h"

#include "iutils/Utils.h"

#include "MediaControl.h"
#include "SensorEnumerator.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPU7Topology)

namespace {

/* Select the largest Bayer format of the sensor source pad. */
bool sensorFormat(SensorEnumerator *enumerator, const PipelineNode &node,
		  unsigned int *code, Size *size)
{
	V4L2Subdevice *sd = enumerator->subdev(node.entity);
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
	SensorEnumerator *enumerator = mc ? mc->sensorEnumerator() : nullptr;
	if (!enumerator)
		return -ENODEV;

	std::string sensorName = cam->sensorName.substr(0, cam->sensorName.find('-'));

	/*
	 * The enumerator selected the path of each source: the current routing
	 * if it feeds the sensor, or else a free capture node with streams
	 * allocated on the multiplexed pads. Several configurations may name
	 * the same sensor model, reserve the source for this one.
	 */
	SensorEnumerator::Source *source =
		enumerator->findForSensorName(sensorName, sinkEntityName);
	/*
	 * GMSL configurations are named <model>_acpi-<n> (e.g. ar0234_acpi-1),
	 * while the sensor entity is named after the model: retry with it.
	 */
	if (!source && sensorName.find('_') != std::string::npos) {
		sensorName = sensorName.substr(0, sensorName.find('_'));
		source = enumerator->findForSensorName(sensorName, sinkEntityName);
	}
	if (!source) {
		LOG(IPU7Topology, Warning)
			<< "No path from sensor " << sensorName
			<< (sinkEntityName.empty() ? "" : " through " + sinkEntityName)
			<< " to a capture video node";
		return -ENOENT;
	}
	source->reserved = true;

	const MediaGraphWalker::Path &path = source->path;
	const PipelineNode &sensor = path.back();

	unsigned int code;
	Size size;
	if (!sensorFormat(enumerator, sensor, &code, &size)) {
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

		if (SensorEnumerator::isEntityHop(path, i - 1)) {
			/* path[i] is a sink pad stream, routed to path[i - 1]. */
			if (!enumerator->supportsStreams(node.entity) ||
			    conf.routings.count(name))
				continue;

			/*
			 * The HAL replaces the routing table of the subdevice
			 * with the routes of the configuration: include those
			 * of the other sources multiplexed on the subdevice.
			 */
			for (const libcamera::V4L2Subdevice::Route &r :
			     enumerator->routes(node.entity)) {
				McRoute route;
				route.entityName = name;
				route.entity = mc->getEntityIdByName(name);
				route.sinkPad = r.sink.pad;
				route.sinkStream = r.sink.stream;
				route.srcPad = r.source.pad;
				route.srcStream = r.source.stream;
				route.flag = r.flags;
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

	LOG(IPU7Topology, Info)
		<< "Generated the topology of " << cam->sensorName << ": "
		<< pathToString(path) << ", " << size << "-"
		<< BayerFormat::fromMbusCode(code).toString();

	return 0;
}

} /* namespace icamera */
