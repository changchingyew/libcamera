/*
 * Copyright (C) 2024 Intel Corporation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "ZslCapture.h"

#include <libcamera/base/log.h>
#include <libcamera/control_ids.h>

namespace libcamera {

LOG_DECLARE_CATEGORY(IPU7)

ZslCapture::ZslCapture() {
    LOG(IPU7, Debug) << "Construct " << __func__;
}

ZslCapture::~ZslCapture() {
    LOG(IPU7, Debug) << "Deconstruct " << __func__;
}

void ZslCapture::updateExposureModes(const ControlList& controls) {
    /* AeEnable sets both modes, unless they are set explicitly */
    const auto& aeEnable = controls.get(controls::AeEnable);
    if (aeEnable) mExposureTimeManual = mAnalogueGainManual = !*aeEnable;

    const auto& etMode = controls.get(controls::ExposureTimeMode);
    if (etMode) mExposureTimeManual = *etMode == controls::ExposureTimeModeManual;

    const auto& agMode = controls.get(controls::AnalogueGainMode);
    if (agMode) mAnalogueGainManual = *agMode == controls::AnalogueGainModeManual;
}

void ZslCapture::registerFrameInfo(unsigned int frameNumber, const ControlList& controls) {
    ZslInfo info;

    MutexLocker locker(mMutex);

    /* Exposure modes persist across requests until changed */
    updateExposureModes(controls);
    info.isManualExposure = mExposureTimeManual || mAnalogueGainManual;

    mZslInfoMap[frameNumber] = info;
}

void ZslCapture::updateTimeStamp(unsigned int frameNumber, uint64_t timestamp) {
    MutexLocker locker(mMutex);

    if (mZslInfoMap.find(frameNumber) != mZslInfoMap.end()) {
        mZslInfoMap[frameNumber].timestamp = timestamp;
    }
}

void ZslCapture::updateSequence(unsigned int frameNumber, int64_t sequence) {
    MutexLocker locker(mMutex);

    if (mZslInfoMap.find(frameNumber) != mZslInfoMap.end()) {
        mZslInfoMap[frameNumber].sequence = sequence;
    }
}

void ZslCapture::update3AStatus(unsigned int frameNumber, const ControlList& metadata) {
    MutexLocker locker(mMutex);

    if (mZslInfoMap.find(frameNumber) != mZslInfoMap.end()) {
        /* Reset it to false */
        mZslInfoMap[frameNumber].isAeStable = false;
        mZslInfoMap[frameNumber].isAfStable = false;
        mZslInfoMap[frameNumber].isAwbStable = false;

        int32_t aeState = metadata.get(controls::AeState).value_or(controls::AeStateIdle);
        if (aeState == controls::AeStateConverged) {
            mZslInfoMap[frameNumber].isAeStable = true;
        }

        int32_t afState = metadata.get(controls::AfState).value_or(controls::AfStateIdle);
        if (afState == controls::AfStateFocused) {
            mZslInfoMap[frameNumber].isAfStable = true;
        }

        int32_t awbState =
            metadata.get(controls::draft::AwbState).value_or(controls::draft::AwbStateInactive);
        if (awbState == controls::draft::AwbStateConverged) {
            mZslInfoMap[frameNumber].isAwbStable = true;
        }
    }

    if (mZslInfoMap.size() > kMaxZslRequest) {
        mZslInfoMap.erase(mZslInfoMap.begin());
    }
}

uint64_t ZslCapture::getCurrentTimestamp() {
    struct timespec t = {};

    clock_gettime(CLOCK_MONOTONIC, &t);

    return static_cast<uint64_t>(t.tv_sec) * 1000000000LL + t.tv_nsec;
}

void ZslCapture::getZslSequenceAndTimestamp(unsigned int frameNumber, uint64_t& timestamp,
                                            int64_t& sequence) {
    MutexLocker locker(mMutex);

    timestamp = 0;
    sequence = -1;

    /* Do not handle manaul cases */
    auto current = mZslInfoMap.find(frameNumber);
    if (current == mZslInfoMap.end() || current->second.isManualExposure) return;

    uint64_t curTimestamp = getCurrentTimestamp();
    int64_t idealTimestamp = curTimestamp - kZslDefaultLookbackNs;

    for (auto it = mZslInfoMap.begin(); it != mZslInfoMap.end(); it++) {
        if (it->second.isManualExposure) continue;

        int diff = it->second.timestamp - idealTimestamp;
        if (diff > kZslLookbackLengthNs) {
            continue;
        } else if (diff < 0) {
            /* Skip too order ones */
            break;
        }

        if (it->second.isAeStable && it->second.isAfStable && it->second.isAwbStable) {
            timestamp = it->second.timestamp;
            sequence = it->second.sequence;
            break;
        }
    }

    LOG(IPU7, Debug) << "ZSL timestamp " << timestamp << " sequence " << sequence;
}

} /* namespace libcamera */
