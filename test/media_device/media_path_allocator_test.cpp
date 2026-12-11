/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * MediaPathAllocator test on the VIMC media device
 */

#include "libcamera/internal/media_path_allocator.h"

#include <iostream>
#include <set>
#include <string>

#include <linux/media-bus-format.h>

#include "libcamera/internal/media_object.h"
#include "libcamera/internal/v4l2_subdevice.h"

#include "media_device_test.h"

using namespace libcamera;
using namespace std;

/*
 * vimc has three sources: Sensor A and Sensor B, each linked to a raw capture
 * node and to a debayer, and the RGB/YUV Input. The debayers and the input
 * feed the scaler, which feeds the RGB/YUV Capture node. With only the
 * Debayer A link to the scaler enabled:
 *
 * - Sensor A and Sensor B keep the active paths to their raw capture nodes,
 *   found first as the raw capture nodes come first in the entity list.
 * - The RGB/YUV Input, which has no active path, gets the topology path
 *   through the scaler, as the RGB/YUV Capture node is free.
 *
 * Reserving Raw Capture 1 then moves Sensor B to the RGB/YUV Capture node,
 * which leaves the RGB/YUV Input without a capture node, while Sensor A,
 * claimed by a camera, keeps its path.
 */
class MediaPathAllocatorTest : public MediaDeviceTest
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

	static string captureName(const MediaPathAllocator::Source *source)
	{
		return source->hasPath() ? source->captureNode()->name() : "(none)";
	}

	int checkCapture(const MediaPathAllocator &allocator, const char *source,
			 const char *capture)
	{
		const MediaPathAllocator::Source *s =
			allocator.find(media_->getEntityByName(source));
		if (!s) {
			cerr << "Source " << source << " not found" << endl;
			return TestFail;
		}

		const string expected = capture ? capture : "(none)";
		if (captureName(s) != expected) {
			cerr << source << " uses " << captureName(s)
			     << ", expected " << expected << endl;
			return TestFail;
		}

		if (s->hasPath() && (s->path.back().entity != s->entity ||
				     s->path.back().pad != s->pad)) {
			cerr << "The path of " << source << " doesn't start at it" << endl;
			return TestFail;
		}

		return TestPass;
	}

	int run()
	{
		if (media_->disableLinks() ||
		    setLink("Debayer A", "Scaler", true) ||
		    setLink("Debayer B", "Scaler", false)) {
			cerr << "Failed to set up the links" << endl;
			return TestFail;
		}

		MediaPathAllocator allocator;
		int ret = allocator.enumerate(media_.get());
		if (ret != 3) {
			cerr << "Found " << ret << " sources, expected 3" << endl;
			return TestFail;
		}

		for (const auto &source : allocator.sources()) {
			cout << source->entity->name() << " ("
			     << MediaPathAllocator::encodingName(source->encoding)
			     << "): " << MediaPathAllocator::toString(source->path) << endl;

			/*
			 * vimc sources offer both RGB and raw bus formats, and
			 * RGB prevails as the sources output processed images.
			 */
			if (source->encoding != MediaPathAllocator::Encoding::Rgb) {
				cerr << source->entity->name() << " classified as "
				     << MediaPathAllocator::encodingName(source->encoding)
				     << ", expected RGB" << endl;
				return TestFail;
			}

			/* vimc subdevices don't support streams. */
			for (const PipelineNode &node : source->path) {
				if (node.stream != 0) {
					cerr << "Unexpected stream on " << node << endl;
					return TestFail;
				}
			}
		}

		if (checkCapture(allocator, "Sensor A", "Raw Capture 0") ||
		    checkCapture(allocator, "Sensor B", "Raw Capture 1") ||
		    checkCapture(allocator, "RGB/YUV Input", "RGB/YUV Capture"))
			return TestFail;

		/* The RGB/YUV Input path crosses the scaler and its pads. */
		const MediaPathAllocator::Source *input =
			allocator.find(media_->getEntityByName("RGB/YUV Input"));
		MediaEntity *scaler = media_->getEntityByName("Scaler");
		if (input->path.size() != 4 || input->path[1].entity != scaler ||
		    input->path[2].entity != scaler || input->receiver() != scaler ||
		    !MediaPathAllocator::isEntityHop(input->path, 1)) {
			cerr << "Unexpected RGB/YUV Input path" << endl;
			return TestFail;
		}

		/* Lookup by device node. */
		MediaPathAllocator::Source *sensorA =
			allocator.find(media_->getEntityByName("Sensor A"));
		if (allocator.findByDeviceNode(sensorA->entity->deviceNode()) != sensorA) {
			cerr << "Lookup by device node failed" << endl;
			return TestFail;
		}

		/* Claimed sources keep their path, reserved nodes are skipped. */
		sensorA->claimed = true;
		allocator.selectPaths({ media_->getEntityByName("Raw Capture 1") });
		for (const auto &source : allocator.sources())
			cout << source->entity->name() << ": "
			     << MediaPathAllocator::toString(source->path) << endl;

		if (checkCapture(allocator, "Sensor A", "Raw Capture 0") ||
		    checkCapture(allocator, "Sensor B", "RGB/YUV Capture") ||
		    checkCapture(allocator, "RGB/YUV Input", nullptr))
			return TestFail;

		/* Formats are applied from the source down the path. */
		V4L2SubdeviceFormat fmt{};
		fmt.code = MEDIA_BUS_FMT_RGB888_1X24;
		fmt.size = { 640, 480 };
		ret = allocator.applyFormat(sensorA->path, &fmt);
		if (ret < 0) {
			cerr << "Failed to apply " << fmt << ": " << ret << endl;
			return TestFail;
		}

		V4L2SubdeviceFormat current{};
		V4L2Subdevice *sd = allocator.subdev(sensorA->entity);
		if (!sd || sd->getFormat({ sensorA->pad, 0 }, &current) < 0 ||
		    current.code != fmt.code || current.size != fmt.size) {
			cerr << "Sensor A format not applied" << endl;
			return TestFail;
		}

		/* Applying the same format again leaves the pads alone. */
		if (allocator.applyFormat(sensorA->path, &fmt) < 0) {
			cerr << "Failed to apply the current format" << endl;
			return TestFail;
		}

		/* Streaming state is counted per entity. */
		const MediaPathAllocator::Source *sensorB =
			allocator.find(media_->getEntityByName("Sensor B"));
		allocator.setStreaming(sensorA->path, true);
		allocator.setStreaming(sensorB->path, true);
		allocator.setStreaming(sensorA->path, false);
		if (allocator.isStreaming(sensorA->entity) ||
		    !allocator.isStreaming(sensorB->entity) ||
		    !allocator.isStreaming(scaler)) {
			cerr << "Wrong streaming state" << endl;
			return TestFail;
		}

		allocator.setStreaming(sensorB->path, false);
		if (allocator.isStreaming(scaler)) {
			cerr << "Scaler still streaming" << endl;
			return TestFail;
		}

		/* Ignored sources match whole words from the start of the name. */
		MediaPathAllocator filtered;
		ret = filtered.enumerate(media_.get(), { "Sensor B", "Senso", "RGB/YUV" });
		if (ret != 1 || filtered.find(media_->getEntityByName("Sensor B")) ||
		    !filtered.find(media_->getEntityByName("Sensor A"))) {
			cerr << "Ignored sources not dropped, " << ret << " sources" << endl;
			return TestFail;
		}

		return TestPass;
	}

	void cleanup()
	{
		media_->release();
	}
};

TEST_REGISTER(MediaPathAllocatorTest)
