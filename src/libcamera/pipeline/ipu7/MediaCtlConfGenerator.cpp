/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * Media controller configuration generated from the media graph
 */

#include "MediaCtlConfGenerator.h"

#include <algorithm>
#include <set>

#include <libcamera/base/log.h>

#include "libcamera/internal/bayer_format.h"
#include "libcamera/internal/media_object.h"
#include "libcamera/internal/media_path_allocator.h"
#include "libcamera/internal/v4l2_subdevice.h"

#include "iutils/Utils.h"

#include "MediaControl.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPU7Topology)

namespace {

/*
 * Find the raw source of a sensor model, whose path goes through the CSI-2
 * receiver sinkEntityName if it isn't empty, and which no other HAL camera
 * uses yet.
 */
MediaPathAllocator::Source *findSource(MediaPathAllocator *allocator,
				       const std::string &sensorName,
				       const std::string &sinkEntityName,
				       const std::set<const MediaEntity *> &reserved)
{
	for (const auto &source : allocator->sources()) {
		if (!source->hasPath() || reserved.count(source->entity) ||
		    source->encoding != MediaPathAllocator::Encoding::Raw)
			continue;

		const std::string &name = source->entity->name();
		if (name != sensorName && name.rfind(sensorName + " ", 0) != 0)
			continue;

		if (!sinkEntityName.empty() &&
		    std::none_of(source->path.begin(), source->path.end(),
				 [&](const PipelineNode &node) {
					 return node.entity->name() == sinkEntityName;
				 }))
			continue;

		return source.get();
	}

	return nullptr;
}

/*
 * Select the sensor format: the one of the sensor configuration file if the
 * sensor supports it, or else its largest Bayer format.
 */
bool sensorFormat(MediaPathAllocator *allocator, const PipelineNode &node,
		  const icamera::McFormat *configured, unsigned int *code, Size *size)
{
	V4L2Subdevice *sd = allocator->subdev(node.entity);
	if (!sd)
		return false;

	const V4L2Subdevice::Formats formats = sd->formats({ node.pad, node.stream });

	if (configured) {
		auto it = formats.find(configured->pixelCode);
		const Size wanted(configured->width, configured->height);
		if (it != formats.end() &&
		    std::any_of(it->second.begin(), it->second.end(),
				[&](const SizeRange &range) { return range.contains(wanted); })) {
			*code = configured->pixelCode;
			*size = wanted;
			return true;
		}
	}

	*code = 0;
	*size = {};
	for (const auto &[mbusCode, ranges] : formats) {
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

const icamera::McVideoNode *pixelArray(const icamera::MediaCtlConf &conf)
{
	for (const icamera::McVideoNode &node : conf.videoNodes) {
		if (node.videoNodeType == VIDEO_PIXEL_ARRAY)
			return &node;
	}

	return nullptr;
}

/* The format of the sensor in a configuration of the sensor configuration file. */
const icamera::McFormat *configuredSensorFormat(const icamera::MediaCtlConf &conf)
{
	const icamera::McVideoNode *sensor = pixelArray(conf);
	const icamera::McFormat *first = nullptr;

	for (const icamera::McFormat &fmt : conf.formats) {
		if (fmt.formatType != icamera::FC_FORMAT)
			continue;
		if (sensor && fmt.entityName == sensor->name)
			return &fmt;
		if (!first)
			first = &fmt;
	}

	return first;
}

/*
 * Generate the configuration of a path: the formats and links from the sensor
 * to the capture node, and its video nodes. The routes are set up by the
 * allocator, with those of the other sources of the media pipeline. An empty
 * configuration is returned if the sensor has no Bayer format.
 */
icamera::MediaCtlConf generateConf(icamera::MediaControl *mc, MediaPathAllocator *allocator,
				   const MediaPathAllocator::Path &path,
				   const icamera::MediaCtlConf *configured)
{
	const PipelineNode &sensor = path.back();

	unsigned int code;
	Size size;
	if (!sensorFormat(allocator, sensor,
			  configured ? configuredSensorFormat(*configured) : nullptr,
			  &code, &size))
		return {};

	icamera::MediaCtlConf conf;
	if (configured) {
		conf.mcId = configured->mcId;
		conf.configMode = configured->configMode;
		conf.ctls = configured->ctls;

		/* Controls of the sensor apply to the sensor of the path. */
		const icamera::McVideoNode *node = pixelArray(*configured);
		for (icamera::McCtl &ctl : conf.ctls) {
			if (node && ctl.entityName == node->name) {
				ctl.entityName = sensor.entity->name();
				ctl.entity = mc->getEntityIdByName(ctl.entityName);
			}
		}
	} else {
		conf.configMode.push_back(icamera::CameraUtils::getConfigModeByName("AUTO"));
	}
	conf.outputWidth = size.width;
	conf.outputHeight = size.height;
	conf.format = BayerFormat::fromMbusCode(code).toV4L2PixelFormat().fourcc();

	/* Walk the path downstream, from the sensor to the capture node. */
	for (size_t i = path.size() - 1; i > 0; --i) {
		const PipelineNode &node = path[i];

		/* path[i] is a sink pad stream routed to path[i - 1]. */
		if (MediaPathAllocator::isEntityHop(path, i - 1))
			continue;

		/* path[i] is a source pad stream, linked to path[i - 1]. */
		const PipelineNode &sink = path[i - 1];
		const std::string &name = node.entity->name();

		icamera::McFormat fmt;
		fmt.pad = node.pad;
		fmt.stream = node.stream;
		fmt.width = size.width;
		fmt.height = size.height;
		fmt.pixelCode = code;
		fmt.type = icamera::RESOLUTION_TARGET;
		fmt.formatType = icamera::FC_FORMAT;

		if (i == path.size() - 1) {
			fmt.entityName = name;
			fmt.entity = mc->getEntityIdByName(name);
			conf.formats.push_back(fmt);
		}

		icamera::McLink link;
		link.srcEntityName = name;
		link.srcEntity = mc->getEntityIdByName(name);
		link.srcPad = node.pad;
		link.sinkEntityName = sink.entity->name();
		link.sinkEntity = mc->getEntityIdByName(link.sinkEntityName);
		link.sinkPad = sink.pad;
		link.enable = true;
		conf.links.push_back(link);

		if (sink.entity->type() == MediaEntity::Type::V4L2Subdevice) {
			fmt.entityName = link.sinkEntityName;
			fmt.entity = link.sinkEntity;
			fmt.pad = sink.pad;
			fmt.stream = sink.stream;
			conf.formats.push_back(fmt);
		}
	}

	icamera::McVideoNode node;
	node.name = path[0].entity->name();
	node.videoNodeType = VIDEO_GENERIC;
	conf.videoNodes.push_back(node);
	node.name = path[1].entity->name();
	node.videoNodeType = VIDEO_ISYS_RECEIVER;
	conf.videoNodes.push_back(node);
	node.name = sensor.entity->name();
	node.videoNodeType = VIDEO_PIXEL_ARRAY;
	conf.videoNodes.push_back(node);

	return conf;
}

} /* namespace */

} /* namespace libcamera */

namespace icamera {

using namespace libcamera;

int generateMediaCtlConfs(MediaControl *mc, const std::string &sinkEntityName,
			  PlatformData::StaticCfg::CameraInfo *cam)
{
	MediaPathAllocator *allocator = mc ? mc->allocator() : nullptr;
	if (!allocator)
		return -ENODEV;

	std::string sensorName = cam->sensorName.substr(0, cam->sensorName.find('-'));

	MediaPathAllocator::Source *source =
		findSource(allocator, sensorName, sinkEntityName, mc->halSources());
	/*
	 * GMSL configurations are named <model>_acpi-<n> (e.g. ar0234_acpi-1),
	 * while the sensor entity is named after the model: retry with it.
	 */
	if (!source && sensorName.find('_') != std::string::npos) {
		sensorName = sensorName.substr(0, sensorName.find('_'));
		source = findSource(allocator, sensorName, sinkEntityName, mc->halSources());
	}
	if (!source) {
		LOG(IPU7Topology, Info)
			<< "No free path from sensor " << sensorName
			<< (sinkEntityName.empty() ? "" : " through " + sinkEntityName)
			<< " to a capture video node for " << cam->sensorName;
		return -ENOENT;
	}

	/*
	 * Replace the configurations of the sensor configuration file, keeping
	 * their sensor formats and controls: the path must be the one that the
	 * allocator selected for the source, as the other cameras of the media
	 * device use the other capture nodes and streams.
	 */
	std::vector<MediaCtlConf> confs;
	for (const MediaCtlConf &configured : cam->mMediaCtlConfs) {
		MediaCtlConf conf = generateConf(mc, allocator, source->path, &configured);
		if (conf.videoNodes.empty())
			return -EINVAL;
		confs.push_back(conf);
	}

	if (confs.empty()) {
		/* One configuration per MC ID that the stream configurations use. */
		std::set<int> mcIds;
		for (const auto &entry : cam->mStreamToMcMap) {
			if (entry.first >= 0)
				mcIds.insert(entry.first);
		}
		if (mcIds.empty())
			mcIds.insert(0);

		MediaCtlConf conf = generateConf(mc, allocator, source->path, nullptr);
		if (conf.videoNodes.empty()) {
			LOG(IPU7Topology, Warning)
				<< "No Bayer format on " << source->entity->name();
			return -EINVAL;
		}

		for (int mcId : mcIds) {
			conf.mcId = mcId;
			confs.push_back(conf);
		}
	}

	cam->mMediaCtlConfs = std::move(confs);
	mc->halSources().insert(source->entity);

	const MediaCtlConf &conf = cam->mMediaCtlConfs.front();
	LOG(IPU7Topology, Info)
		<< "Topology of " << cam->sensorName << ": "
		<< MediaPathAllocator::toString(source->path) << ", "
		<< Size(conf.outputWidth, conf.outputHeight) << "-"
		<< BayerFormat::fromV4L2PixelFormat(V4L2PixelFormat(conf.format)).toString();

	return 0;
}

} /* namespace icamera */
