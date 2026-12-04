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

#include "AWBStateMachine.h"
#include <libcamera/base/utils.h>

#include <libcamera/base/log.h>

namespace libcamera {
LOG_DECLARE_CATEGORY(IPU7MetaData)

AWBStateMachine::AWBStateMachine(int cameraId) : mCameraId(cameraId) {
    LOG(IPU7MetaData, Debug) << "<id " << mCameraId << ">" << __func__;
    mCurrentAwbMode = &mAutoMode;
}

AWBStateMachine::~AWBStateMachine() {
    LOG(IPU7MetaData, Debug) << "<id " << mCameraId << ">" << __func__;
}

int AWBStateMachine::processState(const AwbControls& awbControls) {
    AWBModeBase* mode = awbControls.awbEnable ? static_cast<AWBModeBase*>(&mAutoMode)
                                              : static_cast<AWBModeBase*>(&mOffMode);
    if (mode != mCurrentAwbMode) {
        LOG(IPU7MetaData, Debug) << __func__ << ": Set AWB "
                                 << (awbControls.awbEnable ? "auto" : "off") << " mode";
        mode->resetState();
        mCurrentAwbMode = mode;
    }

    return mCurrentAwbMode->processState(awbControls);
}

int AWBStateMachine::processResult(bool converged, ControlList& controls) {
    return mCurrentAwbMode->processResult(converged, controls);
}

/******************************************************************************
 * AWB MODE   -  BASE
 ******************************************************************************/
AWBModeBase::AWBModeBase() : mCurrentAwbState(controls::draft::AwbStateInactive) {
    mLastAwbControls = {true, controls::AwbModeAuto, false};
}

void AWBModeBase::updateResult(ControlList& controls) {
    LOG(IPU7MetaData, Debug) << __func__ << ": current AWB state is: " << mCurrentAwbState;
    controls.set(controls::AwbLocked, mLastAwbControls.awbLock);
    controls.set(controls::draft::AwbState, mCurrentAwbState);
}

void AWBModeBase::resetState() {
    mCurrentAwbState = controls::draft::AwbStateInactive;
}

/******************************************************************************
 * AWB MODE   -  OFF
 ******************************************************************************/

AWBModeOff::AWBModeOff() : AWBModeBase() {}

int AWBModeOff::processState(const AwbControls& awbControls) {
    LOG(IPU7MetaData, Debug) << __func__;

    mLastAwbControls = awbControls;
    resetState();

    return 0;
}

int AWBModeOff::processResult(bool converged, ControlList& controls) {
    UNUSED(converged);

    mCurrentAwbState = controls::draft::AwbStateInactive;
    updateResult(controls);

    return 0;
}

/******************************************************************************
 * AWB MODE   -  AUTO
 ******************************************************************************/

AWBModeAuto::AWBModeAuto() : AWBModeBase() {}

int AWBModeAuto::processState(const AwbControls& awbControls) {
    if (awbControls.awbLock) {
        mCurrentAwbState = controls::draft::AwbStateLocked;
    } else if (awbControls.awbMode != mLastAwbControls.awbMode) {
        resetState();
    } else {
        switch (mCurrentAwbState) {
            case controls::draft::AwbStateLocked:
                mCurrentAwbState = controls::draft::AwbStateInactive;
                break;
            case controls::draft::AwbStateInactive:
            case controls::draft::AwbStateSearching:
            case controls::draft::AwbStateConverged:
                // do nothing
                break;
            default:
                LOG(IPU7MetaData, Error) << "Invalid AWB state!, State set to INACTIVE";
                mCurrentAwbState = controls::draft::AwbStateInactive;
        }
    }
    mLastAwbControls = awbControls;

    return 0;
}

int AWBModeAuto::processResult(bool converged, ControlList& controls) {
    int32_t awbState = mCurrentAwbState;

    switch (mCurrentAwbState) {
        case controls::draft::AwbStateLocked:
            // do nothing
            break;
        case controls::draft::AwbStateInactive:
        case controls::draft::AwbStateSearching:
        case controls::draft::AwbStateConverged:
            if (converged)
                mCurrentAwbState = controls::draft::AwbStateConverged;
            else
                mCurrentAwbState = controls::draft::AwbStateSearching;
            break;
        default:
            LOG(IPU7MetaData, Error) << "Invalid AWB state!, State set to INACTIVE";
            mCurrentAwbState = controls::draft::AwbStateInactive;
    }

    updateResult(controls);
    if (awbState != mCurrentAwbState) {
        LOG(IPU7MetaData, Debug) << __func__ << " AWB state has changed " << awbState
                                 << " -> " << mCurrentAwbState;
    }
    return 0;
}

}  // namespace libcamera
