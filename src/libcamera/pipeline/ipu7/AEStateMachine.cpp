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


#include "AEStateMachine.h"

#include <libcamera/base/log.h>

#include "Errors.h"
#include "Utils.h"

namespace libcamera {
LOG_DECLARE_CATEGORY(IPU7MetaData)

AEStateMachine::AEStateMachine(int cameraId) : mCameraId(cameraId), mCurrentAeMode(NULL) {
    LOG(IPU7MetaData, Debug) << "id" << mCameraId << " " << __func__;
    mCurrentAeMode = &mAutoMode;
}

AEStateMachine::~AEStateMachine() {
    LOG(IPU7MetaData, Debug) << "id" << mCameraId << " " << __func__;
}

/**
 * Process states in input stage before the AE is run.
 * It is initializing the current state if input
 * parameters have an influence.
 *
 * \param[IN] aeControls: AE settings for the request
 */
int AEStateMachine::processState(const AeControls& aeControls) {
    AEModeBase* mode = aeControls.aeManual ? static_cast<AEModeBase*>(&mOffMode)
                                           : static_cast<AEModeBase*>(&mAutoMode);
    if (mode != mCurrentAeMode) {
        LOG(IPU7MetaData, Debug) << " Set AE " << (aeControls.aeManual ? "off" : "auto")
                                 << " mode";
        mode->resetState();
        mCurrentAeMode = mode;
    }

    return mCurrentAeMode->processState(aeControls);
}

/**
 * Process results and define output state after the AE is run
 *
 * \param[IN] aeConverged: from the ae result
 * \param[IN] results: cameraMetadata to write dynamic tags.
 */
int AEStateMachine::processResult(bool aeConverged, ControlList& metadata) {
    return mCurrentAeMode->processResult(aeConverged, metadata);
}

/******************************************************************************
 * AE MODE   -  BASE
 ******************************************************************************/
AEModeBase::AEModeBase()
        : mEvChanged(false),
          mLastAeConvergedFlag(false),
          mAeRunCount(0),
          mAeConvergedCount(0),
          mCurrentAeState(kAeStateInactive) {
    mLastAeControls = {false, controls::draft::AePrecaptureTriggerIdle, 0};
}

void AEModeBase::updateResult(ControlList& metadata) {
    int32_t aeState;
    switch (mCurrentAeState) {
        case kAeStateConverged:
        case kAeStateLocked:
        case kAeStateFlashRequired:
            aeState = controls::AeStateConverged;
            break;
        case kAeStateSearching:
        case kAeStatePrecapture:
            aeState = controls::AeStateSearching;
            break;
        case kAeStateInactive:
        default:
            /* Idle is reserved for manual exposure, auto mode is searching */
            aeState = mLastAeControls.aeManual ? controls::AeStateIdle
                                               : controls::AeStateSearching;
            break;
    }

    metadata.set(controls::AeState, aeState);
    metadata.set(controls::draft::AePrecaptureTrigger, mLastAeControls.aePreCaptureTrigger);
}

void AEModeBase::resetState() {
    mCurrentAeState = kAeStateInactive;
    mLastAeConvergedFlag = false;
    mAeRunCount = 0;
    mAeConvergedCount = 0;
}

/******************************************************************************
 * AE MODE   -  OFF
 ******************************************************************************/

AEModeOff::AEModeOff() : AEModeBase() {}

int AEModeOff::processState(const AeControls& aeControls) {
    LOG(IPU7MetaData, Debug) << __func__;
    mLastAeControls = aeControls;

    if (aeControls.aeManual) {
        resetState();
    } else {
        LOG(IPU7MetaData, Error) << "AE State machine should not be OFF! - Fix bug";
        return icamera::UNKNOWN_ERROR;
    }

    return icamera::OK;
}

int AEModeOff::processResult(bool aeConverged, ControlList& metadata) {
    UNUSED(aeConverged);
    LOG(IPU7MetaData, Debug) << __func__;
    updateResult(metadata);

    return icamera::OK;
}

/******************************************************************************
 * AE MODE   -  AUTO
 ******************************************************************************/

AEModeAuto::AEModeAuto() : AEModeBase() {}

int AEModeAuto::processState(const AeControls& aeControls) {
    /*
     * If ev compensation changes, we have to let the AE run until
     * convergence.
     */
    if (mLastAeControls.evCompensation != aeControls.evCompensation) mEvChanged = true;

    switch (mCurrentAeState) {
        case kAeStateLocked:
            mCurrentAeState = kAeStateInactive;
            break;
        case kAeStateSearching:
        case kAeStateInactive:
        case kAeStateConverged:
        case kAeStateFlashRequired:
        case kAeStatePrecapture:
            if (aeControls.aePreCaptureTrigger == controls::draft::AePrecaptureTriggerStart)
                mCurrentAeState = kAeStatePrecapture;

            if (aeControls.aePreCaptureTrigger == controls::draft::AePrecaptureTriggerCancel)
                mCurrentAeState = kAeStateInactive;
            break;
        default:
            LOG(IPU7MetaData, Error) << "Invalid AE state!, State set to INACTIVE";
            mCurrentAeState = kAeStateInactive;
            break;
    }
    mLastAeControls = aeControls;

    return icamera::OK;
}

int AEModeAuto::processResult(bool aeConverged, ControlList& metadata) {
    AeInternalState aeState = mCurrentAeState;
    switch (mCurrentAeState) {
        case kAeStateLocked:
            // do nothing
            break;
        case kAeStateSearching:
        case kAeStateInactive:
        case kAeStateConverged:
        case kAeStateFlashRequired:
        case kAeStatePrecapture:
            if (aeConverged) {
                mEvChanged = false;  // converged -> reset
                mCurrentAeState = kAeStateConverged;
            }

            if (mCurrentAeState != kAeStatePrecapture && !aeConverged) {
                mCurrentAeState = kAeStateSearching;
            }
            break;
        default:
            LOG(IPU7MetaData, Error) << "Invalid AE state!, State set to INACTIVE";
            mCurrentAeState = kAeStateInactive;
            break;
    }

    if (aeConverged) {
        if (mLastAeConvergedFlag == true) {
            mAeConvergedCount++;
            LOG(IPU7MetaData, Debug)
                << "AE converged for " << std::to_string(mAeConvergedCount) << " frames";
        } else {
            mAeConvergedCount = 1;
            LOG(IPU7MetaData, Debug) << "AE converging -> converged, after running AE for "
                                     << std::to_string(mAeRunCount) << " times";
        }
    } else {
        if (mLastAeConvergedFlag == true) {
            mAeRunCount = 1;
            mAeConvergedCount = 0;
        } else {
            mAeRunCount++;
            LOG(IPU7MetaData, Debug)
                << "AE converging for " << std::to_string(mAeRunCount) << " frames";
        }
    }

    if (aeState != mCurrentAeState || aeConverged != mLastAeConvergedFlag) {
        LOG(IPU7MetaData, Debug) << "AE state has changed " << aeState << " -> " << mCurrentAeState
                                 << " and ae converged has changed " << mLastAeConvergedFlag
                                 << " -> " << aeConverged;
    }
    mLastAeConvergedFlag = aeConverged;

    updateResult(metadata);

    return icamera::OK;
}

}  // namespace libcamera
