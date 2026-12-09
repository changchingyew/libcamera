/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * Enumeration of the image sources attached to the ISYS capture nodes
 */

#pragma once

#include <map>
#include <memory>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include <libcamera/base/class.h>

#include "libcamera/internal/media_graph_walker.h"
#include "libcamera/internal/v4l2_subdevice.h"

namespace libcamera {

class MediaDevice;
class MediaEntity;

class SensorEnumerator
{
public:
	enum class BusFormat {
		Unknown,
		Bayer,
		Yuv,
		Rgb,
	};

	struct Source {
		MediaEntity *entity;
		unsigned int pad;
		BusFormat busFormat;
		std::vector<unsigned int> mbusCodes;

		/* Topology paths from the capture nodes to the source. */
		std::vector<MediaGraphWalker::Path> candidates;
		/* The selected path, with the streams of its routed hops. */
		MediaGraphWalker::Path path;

		bool reserved;
		bool claimed;

		bool hasPath() const { return !path.empty(); }
		MediaEntity *captureNode() const;
		MediaEntity *receiver() const;
		bool isNative() const;
	};

	SensorEnumerator();
	~SensorEnumerator();

	int enumerate(MediaDevice *media, const std::vector<std::string> &ignored = {});
	void selectPaths(const std::set<const MediaEntity *> &reservedNodes = {});

	MediaDevice *media() const { return media_; }
	const std::vector<std::unique_ptr<Source>> &sources() const { return sources_; }

	Source *find(const MediaEntity *entity) const;
	Source *findByDeviceNode(const std::string &deviceNode) const;
	Source *findForSensorName(const std::string &sensorName,
				  const std::string &throughEntity) const;

	V4L2Subdevice *subdev(const MediaEntity *entity);
	bool supportsStreams(const MediaEntity *entity);
	V4L2Subdevice::Routing routes(const MediaEntity *entity) const;
	int applyFormat(const MediaGraphWalker::Path &path, V4L2SubdeviceFormat *format);

	void setStreaming(const MediaGraphWalker::Path &path, bool streaming);
	bool isStreaming(const MediaEntity *entity) const;

	static bool isEntityHop(const MediaGraphWalker::Path &path, size_t i);
	static int enablePath(const MediaGraphWalker::Path &path, bool exclusive);
	static const char *busFormatName(BusFormat format);

private:
	LIBCAMERA_DISABLE_COPY_AND_MOVE(SensorEnumerator)

	using PadStream = std::tuple<const MediaEntity *, unsigned int, unsigned int>;

	BusFormat classify(Source *source);
	bool selectActivePath(Source *source, std::set<const MediaEntity *> &usedNodes,
			      std::set<PadStream> &usedStreams);
	bool allocatePath(Source *source, std::set<const MediaEntity *> &usedNodes,
			  std::set<PadStream> &usedStreams);
	bool allocateStreams(MediaGraphWalker::Path &path,
			     const std::set<PadStream> &usedStreams);
	unsigned int activeRouteStream(const MediaEntity *entity,
				       const PipelineNode &sink, unsigned int sourcePad,
				       const std::set<PadStream> &usedStreams);
	static void markUsed(const MediaGraphWalker::Path &path,
			     std::set<PadStream> &usedStreams);

	MediaDevice *media_;
	std::vector<std::unique_ptr<Source>> sources_;
	/* Paths of the current routing, from each capture node to its source. */
	std::vector<MediaGraphWalker::Path> activePaths_;
	std::map<const MediaEntity *, std::unique_ptr<V4L2Subdevice>> subdevs_;
	/* Number of streaming paths through each entity. */
	std::map<const MediaEntity *, unsigned int> streaming_;
};

std::string pathToString(const MediaGraphWalker::Path &path);

/* Implemented with the native cameras, in NativeCamera.cpp. */
void prepareNativeSources(SensorEnumerator *enumerator);

} /* namespace libcamera */
