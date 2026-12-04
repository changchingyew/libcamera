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

#include "Camera3AMetadata.h"

#include <libcamera/base/log.h>

#include "Utils.h"
#include "ParameterConverter.h"

namespace libcamera {
LOG_DEFINE_CATEGORY(IPU7MetaData)

Camera3AMetadata::Camera3AMetadata(int cameraId) : mCameraId(cameraId) {
    LOG(IPU7MetaData, Debug) << __func__;

    mAEStateMachine = new AEStateMachine(mCameraId);
    mAFStateMachine = new AFStateMachine(mCameraId);
    mAWBStateMachine = new AWBStateMachine(mCameraId);
}

Camera3AMetadata::~Camera3AMetadata() {
    LOG(IPU7MetaData, Debug) << __func__;

    delete mAEStateMachine;
    delete mAFStateMachine;
    delete mAWBStateMachine;
}

void Camera3AMetadata::process3Astate(const icamera::AiqResult* aiqResult,
                                      const icamera::DataContext* dataContext,
                                      const ControlList& controls, ControlList& metadata) {
    LOG(IPU7MetaData, Debug) << __func__;

    /*
     * Modes come from the data context, which holds the settings in effect
     * for this request. Only the one-shot triggers are read from the request
     * controls.
     */
    const auto& params = dataContext->mAiqParams;

    // process AE
    AeControls aeControls = {};
    aeControls.aeManual = params.aeMode == icamera::AE_MODE_MANUAL &&
                          params.manualExpTimeUs > 0 && params.manualIso > 0;
    aeControls.aePreCaptureTrigger = controls.get(controls::draft::AePrecaptureTrigger)
                                         .value_or(controls::draft::AePrecaptureTriggerIdle);
    aeControls.evCompensation = params.evSetting;
    mAEStateMachine->processState(aeControls);
    mAEStateMachine->processResult(aiqResult->mAeResults.exposures[0].converged, metadata);

    // process AF
    int32_t afMode = ParameterConverter::halAfModeToAfMode(params.afMode);
    int32_t afTrigger = kAfTriggerNone;
    if (params.afTrigger == icamera::AF_TRIGGER_START)
        afTrigger = controls::AfTriggerStart;
    else if (params.afTrigger == icamera::AF_TRIGGER_CANCEL)
        afTrigger = controls::AfTriggerCancel;
    mAFStateMachine->processTriggers(afTrigger, afMode);

    // get AF state
    icamera::camera_af_state_t internalAfState =
        (aiqResult->mAfResults.status == ia_aiq_af_status_local_search)
            ? icamera::AF_STATE_LOCAL_SEARCH
            : (aiqResult->mAfResults.status == ia_aiq_af_status_extended_search)
                  ? icamera::AF_STATE_EXTENDED_SEARCH
                  : ((aiqResult->mAfResults.status == ia_aiq_af_status_success) &&
                     aiqResult->mAfResults.final_lens_position_reached)
                        ? icamera::AF_STATE_SUCCESS
                        : (aiqResult->mAfResults.status == ia_aiq_af_status_fail)
                              ? icamera::AF_STATE_FAIL
                              : icamera::AF_STATE_IDLE;

    mAFStateMachine->processResult(internalAfState, metadata);

    // AWB
    AwbControls awbControls = {};
    awbControls.awbEnable = params.awbMode != icamera::AWB_MODE_MANUAL_COLOR_TRANSFORM;
    awbControls.awbMode = params.awbMode;
    awbControls.awbLock = params.awbForceLock;
    mAWBStateMachine->processState(awbControls);

    // get AWB state
    icamera::camera_awb_state_t awbState =
        (fabs(aiqResult->mAwbResults.distance_from_convergence) < 0.001)
            ? icamera::AWB_STATE_CONVERGED
            : icamera::AWB_STATE_NOT_CONVERGED;
    mAWBStateMachine->processResult(awbState == icamera::AWB_STATE_CONVERGED, metadata);
}

}  // namespace libcamera
