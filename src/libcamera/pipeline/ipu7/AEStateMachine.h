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

#pragma once
#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/property_ids.h>

#include "Utils.h"

namespace libcamera {

/**
 * \struct AeControls
 *
 * AE settings in effect for a request, resolved from the libcamera controls
 *
 */
struct AeControls {
    bool aeManual;               /**< ExposureTimeMode and AnalogueGainMode both Manual */
    int32_t aePreCaptureTrigger; /**< draft::AePrecaptureTrigger, one-shot */
    int32_t evCompensation;      /**< ExposureValue, in EV steps */
};

/**
 * \enum AeInternalState
 *
 * The state machine follows the Android android.control.aeState transitions,
 * which are finer grained than libcamera's AeState. They are mapped to
 * AeState when reported.
 */
enum AeInternalState {
    kAeStateInactive,
    kAeStateSearching,
    kAeStateConverged,
    kAeStateLocked,
    kAeStateFlashRequired,
    kAeStatePrecapture,
};

/**
 * \class AEModeBase
 *
 * Base class for all the Autoexposure modes as defined by the Android
 * camera device V3.x API.
 * Each mode will follow certain state transitions. See documentation for
 * android.control.aeState
 *
 */
class AEModeBase {
 public:
    AEModeBase();
    virtual ~AEModeBase() {}

    virtual int processState(const AeControls& aeControls) = 0;
    virtual int processResult(bool aeConverged, ControlList& controls) = 0;
    void resetState(void);

 protected:
    void updateResult(ControlList& controls);

 protected:
    AeControls mLastAeControls;
    bool mEvChanged; /**< set and kept to true when ev changes until
                          converged */

    bool mLastAeConvergedFlag;
    uint8_t mAeRunCount;
    uint8_t mAeConvergedCount;
    AeInternalState mCurrentAeState;
};

/**
 * \class AEModeAuto
 * Derived class from AEModeBase for Auto mode
 *
 */
class AEModeAuto : public AEModeBase {
 public:
    AEModeAuto();
    virtual int processState(const AeControls& aeControls);
    virtual int processResult(bool aeConverged, ControlList& controls);
};

/**
 * \class AEModeOff
 * Derived class from AEModeBase for OFF mode
 *
 */
class AEModeOff : public AEModeBase {
 public:
    AEModeOff();
    virtual int processState(const AeControls& aeControls);
    virtual int processResult(bool aeConverged, ControlList& controls);
};

/**
 * \class AEStateMachine
 *
 * This class adapts the Android V3 AE triggers and state transitions to
 * the ones implemented by the Intel AIQ algorithm
 * This class is platform independent. Platform specific behaviors should be
 * implemented in derived classes from this one or from the AEModeBase
 *
 */
class AEStateMachine {
 public:
    AEStateMachine(int cameraId);
    virtual ~AEStateMachine();

    int processState(const AeControls& aeControls);
    int processResult(bool aeConverged, ControlList& controls);

 private:
    // prevent copy constructor and assignment operator
    DISALLOW_COPY_AND_ASSIGN(AEStateMachine);

 private: /* members*/
    int mCameraId;
    AEModeBase* mCurrentAeMode;

    AEModeOff mOffMode;
    AEModeAuto mAutoMode;
};

}  // namespace libcamera
