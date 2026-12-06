/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * MediaGraphWalker test on the VIMC media device
 */

#include "libcamera/internal/media_graph_walker.h"

#include <algorithm>
#include <iostream>

#include <linux/media.h>

#include "libcamera/internal/media_object.h"

#include "media_device_test.h"

using namespace libcamera;
using namespace std;

/*
 * The vimc scaler is fed by two debayers, each fed by a sensor, and by the
 * RGB/YUV input. With only the Debayer A link enabled, the topology walk
 * from the RGB/YUV capture must find the three sources, and the active walk
 * only Sensor A, through the pads of each hop.
 */
class MediaGraphWalkerTest : public MediaDeviceTest
{
	int init()
	{
		int ret = MediaDeviceTest::init();
		if (ret)
			return ret;

		if (!media_->acquire()) {
			cerr << "Unable to acquire media device" << endl;
			return TestFail;
		}

		return TestPass;
	}

	int setLink(const char *source, const char *sink, bool enable)
	{
		MediaLink *link = media_->link(source, 1, sink, 0);
		if (!link) {
			cerr << "No link " << source << " -> " << sink << endl;
			return -ENODEV;
		}

		return link->setEnabled(enable);
	}

	static bool contains(const vector<MediaEntity *> &entities,
			     const string &name)
	{
		return std::any_of(entities.begin(), entities.end(),
				   [&](const MediaEntity *e) { return e->name() == name; });
	}

	static void print(const vector<MediaGraphWalker::Path> &paths)
	{
		for (const MediaGraphWalker::Path &path : paths) {
			for (const PipelineNode &node : path)
				cout << (&node == &path.front() ? "" : " <- ") << node;
			cout << endl;
		}
	}

	int run()
	{
		if (media_->disableLinks() ||
		    setLink("Debayer A", "Scaler", true) ||
		    setLink("Debayer B", "Scaler", false)) {
			cerr << "Failed to set up the links" << endl;
			return TestFail;
		}

		MediaEntity *capture = media_->getEntityByName("RGB/YUV Capture");
		if (!capture) {
			cerr << "No RGB/YUV Capture entity" << endl;
			return TestFail;
		}

		/* Topology: every sensor, through enabled and disabled links. */
		MediaGraphWalker topology(media_.get(), MediaGraphWalker::Mode::Topology);
		vector<MediaGraphWalker::Path> paths;
		if (topology.walkUpstream(capture, &paths)) {
			cerr << "Topology walk failed" << endl;
			return TestFail;
		}
		print(paths);

		/* vimc reports the RGB/YUV input as a sensor too. */
		vector<MediaEntity *> sensors =
			MediaGraphWalker::entities(paths, MEDIA_ENT_F_CAM_SENSOR);
		if (paths.size() != 3 || sensors.size() != 3 ||
		    !contains(sensors, "Sensor A") || !contains(sensors, "Sensor B") ||
		    !contains(sensors, "RGB/YUV Input")) {
			cerr << "Topology walk didn't find all the sources" << endl;
			return TestFail;
		}

		/* Active: Sensor A only, with the pads of each hop. */
		MediaGraphWalker active(media_.get(), MediaGraphWalker::Mode::ActiveStreams);
		if (active.walkUpstream({ capture, 0, 0 }, &paths)) {
			cerr << "Active walk failed" << endl;
			return TestFail;
		}
		print(paths);

		MediaEntity *scaler = media_->getEntityByName("Scaler");
		MediaEntity *debayer = media_->getEntityByName("Debayer A");
		MediaEntity *sensor = media_->getEntityByName("Sensor A");
		const MediaGraphWalker::Path expected = {
			{ capture, 0, 0 },
			{ scaler, 1, 0 },
			{ scaler, 0, 0 },
			{ debayer, 1, 0 },
			{ debayer, 0, 0 },
			{ sensor, 0, 0 },
		};

		if (paths.size() != 1 || paths[0] != expected) {
			cerr << "Unexpected active path" << endl;
			return TestFail;
		}

		/* Invalid start: a source pad. */
		if (active.walkUpstream({ sensor, 0, 0 }, &paths) != -EINVAL) {
			cerr << "Walk from a source pad didn't fail" << endl;
			return TestFail;
		}

		return TestPass;
	}

	void cleanup()
	{
		media_->release();
	}
};

TEST_REGISTER(MediaGraphWalkerTest)
