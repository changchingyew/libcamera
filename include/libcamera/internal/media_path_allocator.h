/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * Allocation of media graph paths from sources to capture video nodes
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

class MediaPathAllocator
{
public:
	using Path = MediaGraphWalker::Path;

	enum class Encoding {
		Unknown,
		Raw,
		Yuv,
		Rgb,
	};

	enum class Sharing {
		Shared,
		Exclusive,
	};

	struct Source {
		MediaEntity *entity;
		unsigned int pad;
		Encoding encoding;
		std::vector<unsigned int> mbusCodes;

		std::vector<Path> candidates;
		Path path;

		bool claimed;

		bool hasPath() const { return !path.empty(); }
		MediaEntity *captureNode() const;
		MediaEntity *receiver() const;
	};

	MediaPathAllocator();
	~MediaPathAllocator();

	int enumerate(MediaDevice *media, const std::vector<std::string> &ignored = {});
	void selectPaths(const std::set<const MediaEntity *> &reservedNodes = {});

	MediaDevice *media() const { return media_; }
	const std::vector<std::unique_ptr<Source>> &sources() const { return sources_; }

	Source *find(const MediaEntity *entity) const;
	Source *findByDeviceNode(const std::string &deviceNode) const;

	V4L2Subdevice *subdev(const MediaEntity *entity);
	bool supportsStreams(const MediaEntity *entity);
	V4L2Subdevice::Routing routes(const MediaEntity *entity) const;
	int applyFormat(const Path &path, V4L2SubdeviceFormat *format);

	int setupLinks(const Source &source, Sharing sharing);
	int setupRouting(const Source &source, Sharing sharing,
			 std::set<const MediaEntity *> *rerouted);
	void prepareOtherPaths(const Source &source,
			       const std::set<const MediaEntity *> &rerouted);

	void setStreaming(const Path &path, bool streaming);
	bool isStreaming(const MediaEntity *entity) const;

	static bool isEntityHop(const Path &path, size_t i);
	static int enablePath(const Path &path, bool exclusive);
	static const char *encodingName(Encoding encoding);
	static std::string toString(const Path &path);

private:
	LIBCAMERA_DISABLE_COPY_AND_MOVE(MediaPathAllocator)

	using PadStream = std::tuple<const MediaEntity *, unsigned int, unsigned int>;

	Encoding classify(Source *source);
	bool selectActivePath(Source *source, std::set<const MediaEntity *> &usedNodes,
			      std::set<PadStream> &usedStreams);
	bool allocatePath(Source *source, std::set<const MediaEntity *> &usedNodes,
			  std::set<PadStream> &usedStreams);
	bool allocateStreams(Path &path, const std::set<PadStream> &usedStreams);
	unsigned int activeRouteStream(const MediaEntity *entity,
				       const PipelineNode &sink, unsigned int sourcePad,
				       const std::set<PadStream> &usedStreams);
	void prepareCaptureNode(const Source &source);
	static void markUsed(const Path &path, std::set<PadStream> &usedStreams);

	MediaDevice *media_;
	std::vector<std::unique_ptr<Source>> sources_;
	std::vector<Path> activePaths_;
	std::map<const MediaEntity *, std::unique_ptr<V4L2Subdevice>> subdevs_;
	std::map<const MediaEntity *, unsigned int> streaming_;
};

} /* namespace libcamera */
