/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * Stream-aware media graph traversal
 */

#pragma once

#include <functional>
#include <map>
#include <memory>
#include <ostream>
#include <vector>

#include <libcamera/base/class.h>

#include "libcamera/internal/v4l2_subdevice.h"

namespace libcamera {

class MediaDevice;
class MediaEntity;
class MediaPad;

struct PipelineNode {
	MediaEntity *entity;
	unsigned int pad;
	unsigned int stream;
};

bool operator==(const PipelineNode &lhs, const PipelineNode &rhs);
static inline bool operator!=(const PipelineNode &lhs, const PipelineNode &rhs)
{
	return !(lhs == rhs);
}

std::ostream &operator<<(std::ostream &out, const PipelineNode &node);

class MediaGraphWalker
{
public:
	enum class Mode {
		Topology,
		ActiveStreams,
	};

	using Path = std::vector<PipelineNode>;
	using SubdevProvider = std::function<V4L2Subdevice *(const MediaEntity *)>;

	MediaGraphWalker(MediaDevice *media, Mode mode,
			 SubdevProvider provider = {});
	~MediaGraphWalker();

	MediaDevice *media() const { return media_; }
	Mode mode() const { return mode_; }

	int walkUpstream(const PipelineNode &start, std::vector<Path> *paths);
	int walkUpstream(MediaEntity *entity, std::vector<Path> *paths);

	static std::vector<MediaEntity *> entities(const std::vector<Path> &paths);
	static std::vector<MediaEntity *> entities(const std::vector<Path> &paths,
						   unsigned int function);

private:
	LIBCAMERA_DISABLE_COPY_AND_MOVE(MediaGraphWalker)

	struct EntityRouting {
		bool supportsStreams;
		V4L2Subdevice::Routing routes;
	};

	int walk(Path &path, std::vector<Path> *paths);
	int expandSource(Path &path, std::vector<PipelineNode> *next);
	std::vector<MediaPad *> linkedSourcePads(const MediaPad *sink) const;
	bool hasUpstream(const MediaPad *sink) const;
	static bool isOrigin(const MediaEntity *entity);
	int routing(MediaEntity *entity, const EntityRouting **routing);
	V4L2Subdevice *subdev(MediaEntity *entity);

	MediaDevice *media_;
	Mode mode_;
	SubdevProvider provider_;

	std::map<const MediaEntity *, std::unique_ptr<V4L2Subdevice>> subdevs_;
	std::map<const MediaEntity *, EntityRouting> routing_;
};

} /* namespace libcamera */
