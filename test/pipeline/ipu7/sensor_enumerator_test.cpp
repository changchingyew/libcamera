/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Copyright (C) 2026, Intel Corporation
 *
 * IPU7 SensorEnumerator test on the VIMC media device
 */

#include <iostream>
#include <set>
#include <string>

#include <linux/media-bus-format.h>

#include "libcamera/internal/media_object.h"
#include "libcamera/internal/v4l2_subdevice.h"

#include "SensorEnumerator.h"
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
class SensorEnumeratorTest : public MediaDeviceTest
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

	static string captureName(const SensorEnumerator::Source *source)
	{
		return source->hasPath() ? source->captureNode()->name() : "(none)";
	}

	int checkCapture(const SensorEnumerator &enumerator, const char *source,
			 const char *capture)
	{
		const SensorEnumerator::Source *s =
			enumerator.find(media_->getEntityByName(source));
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

		SensorEnumerator enumerator;
		int ret = enumerator.enumerate(media_.get());
		if (ret != 3) {
			cerr << "Found " << ret << " sources, expected 3" << endl;
			return TestFail;
		}

		for (const auto &source : enumerator.sources()) {
			cout << source->entity->name() << " ("
			     << SensorEnumerator::busFormatName(source->busFormat)
			     << "): " << pathToString(source->path) << endl;

			/*
			 * vimc sources offer both RGB and Bayer bus formats, and
			 * RGB prevails as the sources output images as they are.
			 */
			if (source->busFormat != SensorEnumerator::BusFormat::Rgb ||
			    !source->isNative()) {
				cerr << source->entity->name() << " classified as "
				     << SensorEnumerator::busFormatName(source->busFormat)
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

		if (checkCapture(enumerator, "Sensor A", "Raw Capture 0") ||
		    checkCapture(enumerator, "Sensor B", "Raw Capture 1") ||
		    checkCapture(enumerator, "RGB/YUV Input", "RGB/YUV Capture"))
			return TestFail;

		/* The RGB/YUV Input path crosses the scaler and its pads. */
		const SensorEnumerator::Source *input =
			enumerator.find(media_->getEntityByName("RGB/YUV Input"));
		MediaEntity *scaler = media_->getEntityByName("Scaler");
		if (input->path.size() != 4 || input->path[1].entity != scaler ||
		    input->path[2].entity != scaler || input->receiver() != scaler ||
		    !SensorEnumerator::isEntityHop(input->path, 1)) {
			cerr << "Unexpected RGB/YUV Input path" << endl;
			return TestFail;
		}

		/* Lookup by device node and by HAL sensor name. */
		SensorEnumerator::Source *sensorA =
			enumerator.find(media_->getEntityByName("Sensor A"));
		if (enumerator.findByDeviceNode(sensorA->entity->deviceNode()) != sensorA) {
			cerr << "Lookup by device node failed" << endl;
			return TestFail;
		}

		/*
		 * The HAL names sensors without the I2C address that follows a
		 * space in the entity name: a partial word doesn't match, nor a
		 * source whose path doesn't cross the requested entity.
		 */
		if (enumerator.findForSensorName("Senso", "") ||
		    enumerator.findForSensorName("Sensor B", "Scaler")) {
			cerr << "Unexpected match of a HAL sensor name" << endl;
			return TestFail;
		}

		if (enumerator.findForSensorName("Sensor B", "") !=
		    enumerator.find(media_->getEntityByName("Sensor B"))) {
			cerr << "Lookup by HAL sensor name failed" << endl;
			return TestFail;
		}

		/* Claimed sources keep their path, reserved nodes are skipped. */
		sensorA->claimed = true;
		enumerator.selectPaths({ media_->getEntityByName("Raw Capture 1") });
		for (const auto &source : enumerator.sources())
			cout << source->entity->name() << ": "
			     << pathToString(source->path) << endl;

		if (checkCapture(enumerator, "Sensor A", "Raw Capture 0") ||
		    checkCapture(enumerator, "Sensor B", "RGB/YUV Capture") ||
		    checkCapture(enumerator, "RGB/YUV Input", nullptr))
			return TestFail;

		/* Formats are applied from the source down the path. */
		V4L2SubdeviceFormat fmt{};
		fmt.code = MEDIA_BUS_FMT_RGB888_1X24;
		fmt.size = { 640, 480 };
		ret = enumerator.applyFormat(sensorA->path, &fmt);
		if (ret < 0) {
			cerr << "Failed to apply " << fmt << ": " << ret << endl;
			return TestFail;
		}

		V4L2SubdeviceFormat current{};
		V4L2Subdevice *sd = enumerator.subdev(sensorA->entity);
		if (!sd || sd->getFormat({ sensorA->pad, 0 }, &current) < 0 ||
		    current.code != fmt.code || current.size != fmt.size) {
			cerr << "Sensor A format not applied" << endl;
			return TestFail;
		}

		/* Applying the same format again leaves the pads alone. */
		if (enumerator.applyFormat(sensorA->path, &fmt) < 0) {
			cerr << "Failed to apply the current format" << endl;
			return TestFail;
		}

		/* Streaming state is counted per entity. */
		const SensorEnumerator::Source *sensorB =
			enumerator.find(media_->getEntityByName("Sensor B"));
		enumerator.setStreaming(sensorA->path, true);
		enumerator.setStreaming(sensorB->path, true);
		enumerator.setStreaming(sensorA->path, false);
		if (enumerator.isStreaming(sensorA->entity) ||
		    !enumerator.isStreaming(sensorB->entity) ||
		    !enumerator.isStreaming(scaler)) {
			cerr << "Wrong streaming state" << endl;
			return TestFail;
		}

		enumerator.setStreaming(sensorB->path, false);
		if (enumerator.isStreaming(scaler)) {
			cerr << "Scaler still streaming" << endl;
			return TestFail;
		}

		/* Ignored sources match whole words from the start of the name. */
		SensorEnumerator filtered;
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

TEST_REGISTER(SensorEnumeratorTest)
