/*
 * Copyright (C) 2024 Intel Corporation.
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

#include <algorithm>
#include <array>
#include <cmath>
#include <span>

#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/property_ids.h>
#include <libcamera/base/log.h>

#include "ParameterConverter.h"
#include "PlatformData.h"
#include "ParamDataType.h"

namespace libcamera {
using namespace icamera;
LOG_DECLARE_CATEGORY(IPU7)

#define FLICKER_50HZ_PERIOD 10000
#define FLICKER_60HZ_PERIOD 8333
#define LENS_FACING_FRONT 0
#define DEFAULT_BASE_ISO 100

template <typename T>
struct ValuePair {
    int ctrlValue;
    T halValue;
};

static const ValuePair<camera_awb_mode_t> awbModeMap[] = {
    {controls::AwbModeAuto, AWB_MODE_AUTO},
    {controls::AwbModeIncandescent, AWB_MODE_INCANDESCENT},
    //{controls::AwbModeTungsten, },
    {controls::AwbModeFluorescent, AWB_MODE_FLUORESCENT},
    //{controls::AwbModeIndoor, },
    {controls::AwbModeDaylight, AWB_MODE_DAYLIGHT},
    {controls::AwbModeCloudy, AWB_MODE_FULL_OVERCAST},
    //{controls::AwbModeCustom, },
};

static const ValuePair<camera_test_pattern_mode_t> testPatternMap[] = {
    {controls::draft::TestPatternModeOff, TEST_PATTERN_OFF},
    {controls::draft::TestPatternModeSolidColor, SOLID_COLOR},
    {controls::draft::TestPatternModeColorBars, COLOR_BARS},
    {controls::draft::TestPatternModeColorBarsFadeToGray, COLOR_BARS_FADE_TO_GRAY},
    {controls::draft::TestPatternModePn9, PN9},
    {controls::draft::TestPatternModeCustom1, TEST_PATTERN_CUSTOM1},
};

static const ValuePair<camera_tonemap_mode_t> tonemapModesTable[] = {
    {controls::ipu7::TonemapModeContrastCurve, TONEMAP_MODE_CONTRAST_CURVE},
    {controls::ipu7::TonemapModeFast, TONEMAP_MODE_FAST},
    {controls::ipu7::TonemapModeHighQuality, TONEMAP_MODE_HIGH_QUALITY},
    {controls::ipu7::TonemapModeGammaValue, TONEMAP_MODE_GAMMA_VALUE},
    {controls::ipu7::TonemapModePresetCurve, TONEMAP_MODE_PRESET_CURVE},
};

static const ValuePair<camera_statistics_face_detect_mode_t> faceDetectModeMap[] = {
    {controls::draft::FaceDetectModeOff, CAMERA_STATISTICS_FACE_DETECT_MODE_OFF},
    {controls::draft::FaceDetectModeSimple, CAMERA_STATISTICS_FACE_DETECT_MODE_SIMPLE},
};

template <typename T>
static bool getCtlValue(T halValue, const ValuePair<T>* table, int tableCount, int* ctrlValue) {
    if (!table || !ctrlValue) return false;

    for (int i = 0; i < tableCount; i++) {
        if (halValue == table[i].halValue) {
            *ctrlValue = table[i].ctrlValue;
            return true;
        }
    }
    return false;
}

template <typename T>
static bool getHalValue(int ctrlValue, const ValuePair<T>* table, int tableCount, T* halValue) {
    if (!table || !halValue) return false;

    for (int i = 0; i < tableCount; i++) {
        if (ctrlValue == table[i].ctrlValue) {
            *halValue = table[i].halValue;
            return true;
        }
    }
    return false;
}

template <typename T, size_t N>
static bool isValueSupported(int32_t value, const std::array<T, N>& array) {
    for (auto &item : array) {
        if (value == item.template get<int32_t>()) return true;
    }
    return false;
}

static bool isAfModeSupported(const std::vector<camera_af_mode_t>& modes, camera_af_mode_t mode) {
    return std::find(modes.begin(), modes.end(), mode) != modes.end();
}

/*
 * The HAL works in ISO, libcamera's AnalogueGain is a multiplier. Use the
 * minimum sensitivity as the ISO for a gain of 1.0.
 */
static int32_t getBaseIso(int cameraId) {
    std::string str = "sensor.info.sensitivityRange";
    auto range = PlatformData::getInt32StaticMetadata(cameraId, str);
    if (range.size() == 2 && range[0] > 0) return range[0];

    return DEFAULT_BASE_ISO;
}

int32_t ParameterConverter::halAfModeToAfMode(camera_af_mode_t afMode) {
    switch (afMode) {
        case AF_MODE_OFF:
            return controls::AfModeManual;
        case AF_MODE_CONTINUOUS_VIDEO:
        case AF_MODE_CONTINUOUS_PICTURE:
            return controls::AfModeContinuous;
        case AF_MODE_AUTO:
        case AF_MODE_MACRO:
        default:
            return controls::AfModeAuto;
    }
}

void ParameterConverter::fillLensStaticMetadata(int cameraId, ControlInfoMap::Map& controls) {
    std::string str = "shading.availableModes";
    auto vSM = PlatformData::getByteStaticMetadata(cameraId, str);
    std::vector<ControlValue> lensSM;
    for (auto mode : vSM) {
        if(isValueSupported(mode, controls::draft::LensShadingMapModeValues))
            lensSM.push_back(static_cast<int32_t>(mode));
    }
    if (!lensSM.empty())
        controls[&controls::draft::LensShadingMapMode] = ControlInfo(lensSM);

    /*
     * LensPosition is in dioptres, as is the Android minimum focus distance.
     * 0 is infinity.
     */
    str = "lens.info.minimumFocusDistance";
    auto vMFD = icamera::PlatformData::getFloatStaticMetadata(cameraId, str);
    float minimumFocusDistance = vMFD.size() > 0 ? vMFD[0] : 10.0f;
    if (minimumFocusDistance > 0.0f)
        controls[&controls::LensPosition] = ControlInfo(0.0f, minimumFocusDistance, 1.0f);
}

void ParameterConverter::initializeCapabilities(int cameraId, const ControlList& properties,
                                                ControlInfoMap::Map& controls) {
    auto metadata = PlatformData::getStaticMetadata(cameraId);

    // AE
    controls[&controls::AeEnable] = ControlInfo(false, true, true);
    controls[&controls::ExposureTimeMode] = ControlInfo(controls::ExposureTimeModeValues);
    controls[&controls::AnalogueGainMode] = ControlInfo(controls::AnalogueGainModeValues);

    // controls::AeMeteringMode
    // controls::AeConstraintMode
    // controls::AeExposureMode

    if (metadata->mEvRange.size() == 2 && metadata->mEvStep.size() == 2 && metadata->mEvStep[1]) {
        float step = static_cast<float>(metadata->mEvStep[0]) / metadata->mEvStep[1];
        float minV = step * metadata->mEvRange[0];
        float maxV = step * metadata->mEvRange[1];
        controls[&controls::ExposureValue] = ControlInfo(minV, maxV, 0.0f);
    }

    std::string str = "sensor.info.exposureTimeRange";
    auto et = PlatformData::getInt64StaticMetadata(cameraId, str);
    if (et.size() == 2) {
        controls[&controls::ExposureTime] = ControlInfo(static_cast<int32_t>(et[0]),
                                                        static_cast<int32_t>(et[1]), 33333);  // us
    }

    str = "sensor.info.sensitivityRange";
    auto range = PlatformData::getInt32StaticMetadata(cameraId, str);
    str = "sensor.maxAnalogSensitivity";
    auto ag = PlatformData::getInt32StaticMetadata(cameraId, str);
    if (range.size() == 2 && range[0] > 0 && ag.size() == 1 && ag[0] > 0) {
        /*
         * The HAL takes a total sensitivity (analogue * digital) in ISO. Expose
         * it as an AnalogueGain multiplier relative to the minimum ISO.
         */
        float baseIso = static_cast<float>(range[0]);
        float gainMax = static_cast<float>(range[1]) / baseIso;
        controls[&controls::AnalogueGain] = ControlInfo(1.0f, gainMax, 1.0f);
        controls[&controls::DigitalGain] =
            ControlInfo(1.0f, static_cast<float>(range[1]) / ag[0], 1.0f);
    }

    bool flicker50 = false, flicker60 = false, flickerAuto = false;
    for (auto mode : metadata->mSupportedAntibandingMode) {
        flicker50 |= mode == ANTIBANDING_MODE_50HZ;
        flicker60 |= mode == ANTIBANDING_MODE_60HZ;
        flickerAuto |= mode == ANTIBANDING_MODE_AUTO;
    }
    std::vector<ControlValue> flickerModes{static_cast<int32_t>(controls::AeFlickerModeOff)};
    if (flicker50 || flicker60) {
        flickerModes.push_back(static_cast<int32_t>(controls::AeFlickerModeManual));
        int32_t minPeriod = flicker60 ? FLICKER_60HZ_PERIOD : FLICKER_50HZ_PERIOD;
        int32_t maxPeriod = flicker50 ? FLICKER_50HZ_PERIOD : FLICKER_60HZ_PERIOD;
        controls[&controls::AeFlickerPeriod] = ControlInfo(minPeriod, maxPeriod, maxPeriod);
    }
    if (flickerAuto) flickerModes.push_back(static_cast<int32_t>(controls::AeFlickerModeAuto));
    if (flickerModes.size() > 1) {
        ControlValue def = flickerAuto ? static_cast<int32_t>(controls::AeFlickerModeAuto)
                                       : static_cast<int32_t>(controls::AeFlickerModeOff);
        controls[&controls::AeFlickerMode] = ControlInfo(flickerModes, def);
    }

    // AWB
    controls[&controls::AwbEnable] = ControlInfo(false, true, true);
    controls[&controls::AwbLocked] = ControlInfo(false, true, false);

    std::vector<ControlValue> awbModes;
    for (auto mode : metadata->mSupportedAwbMode) {
        int32_t ctrlValue = 0;
        if (getCtlValue(mode, awbModeMap, ARRAY_SIZE(awbModeMap), &ctrlValue)) {
            awbModes.push_back(ctrlValue);
        }
    }
    if (!awbModes.empty())
        controls[&controls::AwbMode] = ControlInfo(awbModes);

     controls[&controls::draft::AePrecaptureTrigger] =
        ControlInfo(controls::draft::AePrecaptureTriggerValues);

    // Manual colour, applied when AwbEnable is false
    controls[&controls::ColourGains] = ControlInfo(0.0f, 32.0f);
    controls[&controls::ColourCorrectionMatrix] = ControlInfo(-16.0f, 16.0f);
    // controls::ColourTemperature

    // AF
    const auto& halAfModes = metadata->mSupportedAfMode;
    std::vector<ControlValue> afModes;
    if (isAfModeSupported(halAfModes, AF_MODE_OFF))
        afModes.push_back(static_cast<int32_t>(controls::AfModeManual));
    if (isAfModeSupported(halAfModes, AF_MODE_AUTO) || isAfModeSupported(halAfModes, AF_MODE_MACRO))
        afModes.push_back(static_cast<int32_t>(controls::AfModeAuto));
    if (isAfModeSupported(halAfModes, AF_MODE_CONTINUOUS_PICTURE) ||
        isAfModeSupported(halAfModes, AF_MODE_CONTINUOUS_VIDEO))
        afModes.push_back(static_cast<int32_t>(controls::AfModeContinuous));

    /* A fixed-focus camera only reports AF_MODE_OFF: expose no AF controls */
    bool hasAf = afModes.size() > 1 ||
                 (afModes.size() == 1 &&
                  afModes[0].get<int32_t>() != controls::AfModeManual);
    if (hasAf) {
        ControlValue def = static_cast<int32_t>(isAfModeSupported(halAfModes, AF_MODE_AUTO)
                                                    ? controls::AfModeAuto
                                                    : afModes[0].get<int32_t>());
        controls[&controls::AfMode] = ControlInfo(afModes, def);
        controls[&controls::AfTrigger] = ControlInfo(controls::AfTriggerValues);

        std::vector<ControlValue> afRanges{static_cast<int32_t>(controls::AfRangeNormal)};
        if (isAfModeSupported(halAfModes, AF_MODE_MACRO))
            afRanges.push_back(static_cast<int32_t>(controls::AfRangeMacro));
        controls[&controls::AfRange] = ControlInfo(afRanges);

        str = "control.maxRegions";
        auto regions = PlatformData::getInt32StaticMetadata(cameraId, str);
        std::vector<ControlValue> afMetering;
        afMetering.push_back(static_cast<int32_t>(controls::AfMeteringAuto));
        if (regions.size() == 3 && regions[2] > 0) {
            afMetering.push_back(static_cast<int32_t>(controls::AfMeteringWindows));
            const Rectangle maxCrop =
                properties.get(properties::ScalerCropMaximum).value_or(Rectangle{});
            controls[&controls::AfWindows] = ControlInfo(Rectangle{}, maxCrop, maxCrop);
        }
        controls[&controls::AfMetering] = ControlInfo(afMetering);
        // controls::AfSpeed
        // controls::AfPause
    }

    // Advanced
    // controls::Brightness
    // controls::Contrast
    // controls::Lux
    // controls::Saturation
    // controls::SensorBlackLevels
    // controls::Sharpness
    // controls::FocusFoM

    str = "edge.availableEdgeModes";
    auto vEM = icamera::PlatformData::getByteStaticMetadata(cameraId, str);
    std::vector<ControlValue> edgeModes;
    for (auto mode : vEM) {
        if(isValueSupported(mode, controls::ipu7::EdgeModeValues))
            edgeModes.push_back(static_cast<int32_t>(mode));
    }
    if (!edgeModes.empty())
        controls[&controls::ipu7::EdgeMode] = ControlInfo(edgeModes);

    str = "noiseReduction.availableNoiseReductionModes";
    auto vNRM = icamera::PlatformData::getByteStaticMetadata(cameraId, str);
    std::vector<ControlValue> nrModes;
    for (auto mode : vNRM) {
        if(isValueSupported(mode, controls::draft::NoiseReductionModeValues))
            nrModes.push_back(static_cast<int32_t>(mode));
    }
    if (!nrModes.empty()) {
        controls[&controls::draft::NoiseReductionMode] = ControlInfo(nrModes);
    }

    std::vector<ControlValue> aberrationModes;
    aberrationModes.push_back(
        static_cast<int32_t>(controls::draft::ColorCorrectionAberrationModeOff));
    controls[&controls::draft::ColorCorrectionAberrationMode] = ControlInfo(aberrationModes);

    // tone map control
    str = "tonemap.availableToneMapModes";
    auto vTMM = icamera::PlatformData::getByteStaticMetadata(cameraId, str);
    std::vector<ControlValue> toneMapModes;
    for (auto mode : vTMM) {
        if(isValueSupported(mode, controls::ipu7::TonemapModeValues))
            toneMapModes.push_back(static_cast<int32_t>(mode));
    }
    if (!toneMapModes.empty()) {
        controls[&controls::ipu7::TonemapMode] = ControlInfo(toneMapModes);
        controls[&controls::ipu7::TonemapCurveRed] = ControlInfo(0.0f, 1.0f);
        controls[&controls::ipu7::TonemapCurveGreen] = ControlInfo(0.0f, 1.0f);
        controls[&controls::ipu7::TonemapCurveBlue] = ControlInfo(0.0f, 1.0f);
    }

    // Sensor
    // us, <min, max, default>
    int64_t frameDurations[3];
    frameDurations[0] = 33333;
    frameDurations[1] = 66666;
    frameDurations[2] = 33333;
    // The default of an array control is an array: { default, default }
    const std::array<int64_t, 2> defaultDurations{ frameDurations[2], frameDurations[2] };
    controls[&controls::FrameDurationLimits] =
        ControlInfo(frameDurations[0], frameDurations[1],
                    ControlValue(std::span<const int64_t, 2>(defaultDurations)));

    // controls::SensorTemperature
    // controls::draft::SensorRollingShutterSkew

    // Lens
    fillLensStaticMetadata(cameraId, controls);

    // Others
    str = "request.pipelineMaxDepth";
    auto vPMD = icamera::PlatformData::getByteStaticMetadata(cameraId, str);
    if (vPMD.size() == 1) {
        int32_t depth = vPMD[0];
        controls[&controls::draft::PipelineDepth] = ControlInfo(depth, depth, depth);
    }

    str = "sync.maxLatency";
    auto vL = icamera::PlatformData::getInt32StaticMetadata(cameraId, str);
    if (vL.size() == 1) {
        int32_t maxLatency = vL[0];
        controls[&controls::draft::MaxLatency] = ControlInfo(maxLatency, maxLatency, maxLatency);
    }

    str = "sensor.availableTestPatternModes";
    auto vTSM = icamera::PlatformData::getInt32StaticMetadata(cameraId, str);
    std::vector<ControlValue> testPM;
    for (auto mode : vTSM) {
        int32_t ctrlValue = 0;
        if (getCtlValue(static_cast<camera_test_pattern_mode_t>(mode), testPatternMap,
                        ARRAY_SIZE(testPatternMap), &ctrlValue)) {
            testPM.push_back(ctrlValue);
        }
    }
    if (!testPM.empty()) {
        controls[&controls::draft::TestPatternMode] = ControlInfo(testPM);
    }

    // Fixme, assign max crop to scaler crop
    const Rectangle maxScalerCrop = properties.get(properties::PixelArrayArea).value_or(Rectangle{});
    controls[&controls::ScalerCrop] = ControlInfo(maxScalerCrop, maxScalerCrop, maxScalerCrop);

    str = "statistics.info.availableFaceDetectModes";
    auto vFaceMode = icamera::PlatformData::getByteStaticMetadata(cameraId, str);
    std::vector<ControlValue> faceDetectModes;
    for (auto mode : vFaceMode) {
        int32_t ctrlValue = 0;
        if (getCtlValue(static_cast<camera_statistics_face_detect_mode_t>(mode), faceDetectModeMap,
                        ARRAY_SIZE(faceDetectModeMap), &ctrlValue)) {
            faceDetectModes.push_back(static_cast<int32_t>(ctrlValue));
        }
    }
    if (!faceDetectModes.empty())
        controls[&controls::draft::FaceDetectMode] = ControlInfo(faceDetectModes);
}

void ParameterConverter::initProperties(int cameraId, ControlList& properties) {
    std::string str = "sensor.info.pixelArraySize";
    auto pixel = PlatformData::getInt32StaticMetadata(cameraId, str);
    if (pixel.size() == 2) {
        Size pixelArraySize(pixel[0], pixel[1]);
        Rectangle cropMax(0, 0, pixel[0], pixel[1]);
        properties.set(properties::PixelArrayArea, Rectangle(pixelArraySize));
        properties.set(properties::ScalerCropMaximum, cropMax);
    }

    str = "sensor.info.physicalSize";
    auto phySize = PlatformData::getFloatStaticMetadata(cameraId, str);
    if (phySize.size() == 2 && pixel.size() == 2) {
        Size unitCellSize(phySize[0] * 1e6f / pixel[0], phySize[1] * 1e6f / pixel[1]);  // nm
        properties.set(properties::UnitCellSize, unitCellSize);
    }

    str = "sensor.info.activeArraySize";
    auto active = PlatformData::getInt32StaticMetadata(cameraId, str);
    if (active.size() == 4) {
        Rectangle activeArea(active[0], active[1], active[2], active[3]);
        properties.set(properties::PixelArrayActiveAreas, { activeArea });
    }

    str = "sensor.orientation";
    int32_t rotation = 0;
    auto orientation = icamera::PlatformData::getInt32StaticMetadata(cameraId, str);
    if (orientation.size() == 1) rotation = orientation[0];
    properties.set(properties::Rotation, rotation);

    str = "lens.facing";
    int32_t value = properties::LocationBack;
    auto facing = PlatformData::getByteStaticMetadata(cameraId, str);
    if (facing.size() == 1 && facing[0] == LENS_FACING_FRONT)
        value = properties::LocationFront;
    properties.set(properties::Location, value);

    std::string sensorName = PlatformData::getSensorName(cameraId);
    if (!sensorName.empty()) {
        properties.set(properties::Model, sensorName);
    }

    str = "sensor.info.colorFilterArrangement";
    auto vCFA = icamera::PlatformData::getByteStaticMetadata(cameraId, str);
    if (vCFA.size() == 1) {
        properties.set(properties::draft::ColorFilterArrangement, static_cast<int32_t>(vCFA[0]));
    }
}

void ParameterConverter::convertEdgeControls(const ControlList& controls,
                                             icamera::DataContext* context) {
    if (!context) return;

    /* When in still capture mode , the edgeMode default value should be HQ. In other case,
       the edgeMode default value should be FAST. The default value corresponds to
       EDGE_MODE_LEVEL_2.
       In addition, we use the same level for OFF and ZSL.
    */
    int32_t requestEdgeMode =
        controls.get(controls::ipu7::EdgeMode).value_or(controls::ipu7::EdgeModeFast);
    icamera::camera_edge_mode_t edgeMode = icamera::EDGE_MODE_LEVEL_2;
    if ((requestEdgeMode == controls::ipu7::EdgeModeOff) ||
        (requestEdgeMode == controls::ipu7::EdgeModeZeroShutterLag)) {
        edgeMode = icamera::EDGE_MODE_LEVEL_4;
    } else if (requestEdgeMode == controls::ipu7::EdgeModeFast) {  // todo, only in still capture mode
        edgeMode = icamera::EDGE_MODE_LEVEL_3;
    } else if (requestEdgeMode == controls::ipu7::EdgeModeHighQuality) {  // todo, only in video mode
        edgeMode = icamera::EDGE_MODE_LEVEL_1;
    }

    context->mIspParams.edgeMode = edgeMode;
}
void ParameterConverter::convertNRControls(const ControlList& controls,
                                           icamera::DataContext* context) {
    if (!context) return;

    int32_t mode = controls.get(controls::draft::NoiseReductionMode)
                                .value_or(controls::draft::NoiseReductionModeOff);
    /* When is still capture, the nrMode default value should be HQ. In other case,
       the nrMode default value should be FAST. The default value corresponds to
       NR_MODE_LEVEL_2.
       In addition, we use the same level for OFF and ZSL.
    */
    icamera::camera_nr_mode_t nrMode = icamera::NR_MODE_LEVEL_2;
    if ((mode == controls::draft::NoiseReductionModeOff) ||
        (mode == controls::draft::NoiseReductionModeZSL)) {
        nrMode = icamera::NR_MODE_LEVEL_4;
    } else if (mode == controls::draft::NoiseReductionModeFast &&
        context->mAiqParams.frameUsage == icamera::FRAME_USAGE_STILL) {
        nrMode = icamera::NR_MODE_LEVEL_3;
    } else if (mode == controls::draft::NoiseReductionModeHighQuality &&
        context->mAiqParams.frameUsage != icamera::FRAME_USAGE_STILL) {
        nrMode = icamera::NR_MODE_LEVEL_1;
    }

    context->mIspParams.nrMode = nrMode;
}

void ParameterConverter::convertTonemapControls(const ControlList& controls,
                                                icamera::DataContext* context) {
    if (!context) return;

    const auto& mode = controls.get(controls::ipu7::TonemapMode);
    camera_tonemap_mode_t tonemapMode = TONEMAP_MODE_FAST;
    if (mode) getHalValue(*mode, tonemapModesTable, ARRAY_SIZE(tonemapModesTable), &tonemapMode);
    context->mAiqParams.tonemapMode = tonemapMode;

    context->mAiqParams.tonemapCurves.rSize = 0;
    context->mAiqParams.tonemapCurves.gSize = 0;
    context->mAiqParams.tonemapCurves.bSize = 0;
    if (tonemapMode != TONEMAP_MODE_CONTRAST_CURVE) return;

    icamera::camera_tonemap_curves_t curves = {};
    const auto& redCurve = controls.get(controls::ipu7::TonemapCurveRed);
    if (redCurve) {
        curves.rSize = redCurve->size();
        curves.rCurve = redCurve->data();
    }
    const auto& greenCurve = controls.get(controls::ipu7::TonemapCurveGreen);
    if (greenCurve) {
        curves.gSize = greenCurve->size();
        curves.gCurve = greenCurve->data();
    }
    const auto& blueCurve = controls.get(controls::ipu7::TonemapCurveBlue);
    if (blueCurve) {
        curves.bSize = blueCurve->size();
        curves.bCurve = blueCurve->data();
    }

    if (curves.rSize > 0 && curves.gSize > 0 && curves.bSize > 0) {
        if (curves.rSize > DEFAULT_TONEMAP_CURVE_POINT_NUM ||
            curves.gSize > DEFAULT_TONEMAP_CURVE_POINT_NUM ||
            curves.bSize > DEFAULT_TONEMAP_CURVE_POINT_NUM) {
            LOG(IPU7, Warning) << "user curve size is too big, use default size";
        }

        int curveSize = sizeof(float) * DEFAULT_TONEMAP_CURVE_POINT_NUM;
        MEMCPY_S(&context->mAiqParams.tonemapCurveMem[0], curveSize,
                 curves.rCurve, sizeof(float) * curves.rSize);
        MEMCPY_S(&context->mAiqParams.tonemapCurveMem[DEFAULT_TONEMAP_CURVE_POINT_NUM],
                 curveSize, curves.gCurve, sizeof(float) * curves.gSize);
        MEMCPY_S(&context->mAiqParams.tonemapCurveMem[DEFAULT_TONEMAP_CURVE_POINT_NUM * 2],
                 curveSize, curves.bCurve, sizeof(float) * curves.bSize);
        context->mAiqParams.tonemapCurves.rSize
            = std::min(DEFAULT_TONEMAP_CURVE_POINT_NUM, curves.rSize);
        context->mAiqParams.tonemapCurves.gSize
            = std::min(DEFAULT_TONEMAP_CURVE_POINT_NUM, curves.gSize);
        context->mAiqParams.tonemapCurves.bSize
            = std::min(DEFAULT_TONEMAP_CURVE_POINT_NUM, curves.bSize);
    }
}

void ParameterConverter::convertAeControls(int cameraId, const ControlList& controls,
                                           icamera::DataContext* context) {
    auto metadata = PlatformData::getStaticMetadata(cameraId);

    bool etManual = controls.get(controls::ExposureTimeMode)
                        .value_or(controls::ExposureTimeModeAuto) == controls::ExposureTimeModeManual;
    bool agManual = controls.get(controls::AnalogueGainMode)
                        .value_or(controls::AnalogueGainModeAuto) == controls::AnalogueGainModeManual;

    /*
     * The HAL has a single AE mode. In AE_MODE_MANUAL it applies whichever of
     * the manual exposure time and ISO are set (> 0), and lets the AE compute
     * the other one.
     */
    context->mAiqParams.aeForceLock = false;
    context->mAiqParams.manualExpTimeUs = -1;
    context->mAiqParams.manualGain = -1;
    context->mAiqParams.manualIso = 0;
    context->mAiqParams.aeMode = (etManual || agManual) ? AE_MODE_MANUAL : AE_MODE_AUTO;

    if (etManual) {
        const auto& et = controls.get(controls::ExposureTime);
        if (et && *et > 0) context->mAiqParams.manualExpTimeUs = *et;
    }

    if (agManual) {
        const auto& ag = controls.get(controls::AnalogueGain);
        if (ag && *ag > 0.0f)
            context->mAiqParams.manualIso = std::lround(*ag * getBaseIso(cameraId));
    }

    const auto& ev = controls.get(controls::ExposureValue);
    if (ev && metadata->mEvStep.size() == 2 && metadata->mEvStep[1]) {
        float step = static_cast<float>(metadata->mEvStep[0]) / metadata->mEvStep[1];
        context->mAiqParams.evShift = *ev;
        context->mAiqParams.evSetting = std::lround(*ev / step);
    }

    const auto& flickerMode = controls.get(controls::AeFlickerMode);
    if (flickerMode) {
        switch (*flickerMode) {
            case controls::AeFlickerModeAuto:
                context->mAiqParams.antibandingMode = ANTIBANDING_MODE_AUTO;
                break;
            case controls::AeFlickerModeManual: {
                /* Pick the closest supported mains frequency */
                int32_t period = controls.get(controls::AeFlickerPeriod).value_or(0);
                if (period <= 0)
                    context->mAiqParams.antibandingMode = ANTIBANDING_MODE_OFF;
                else if (period > (FLICKER_50HZ_PERIOD + FLICKER_60HZ_PERIOD) / 2)
                    context->mAiqParams.antibandingMode = ANTIBANDING_MODE_50HZ;
                else
                    context->mAiqParams.antibandingMode = ANTIBANDING_MODE_60HZ;
                break;
            }
            case controls::AeFlickerModeOff:
            default:
                context->mAiqParams.antibandingMode = ANTIBANDING_MODE_OFF;
                break;
        }
    }

    // controls::AeMeteringMode
    // controls::AeConstraintMode
    // controls::AeExposureMode
}

void ParameterConverter::convertAwbControls(const ControlList& controls,
                                            icamera::DataContext* context) {
    bool awbEnable = controls.get(controls::AwbEnable).value_or(true);
    const auto awbMode = controls.get(controls::AwbMode).value_or(controls::AwbModeAuto);
    if (!awbEnable) {
        context->mAiqParams.awbMode = AWB_MODE_MANUAL_COLOR_TRANSFORM;
    } else if (!getHalValue(awbMode, awbModeMap, ARRAY_SIZE(awbModeMap),
                            &context->mAiqParams.awbMode)) {
        context->mAiqParams.awbMode = AWB_MODE_AUTO;
    }

    context->mAiqParams.awbForceLock = controls.get(controls::AwbLocked).value_or(false);

    const float ccMatrixDefault[9] = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
    const auto ccMatrix = controls.get(controls::ColourCorrectionMatrix).value_or(ccMatrixDefault);
    for (size_t i = 0; i < 9; i++) {
        context->mAiqParams.manualColorMatrix.color_transform[i / 3][i % 3] = ccMatrix[i];
    }

    /* ColourGains is (R, B) relative to green */
    const float gainDefaultValues[2] = {1.0f, 1.0f};
    const auto gains = controls.get(controls::ColourGains).value_or(gainDefaultValues);
    context->mAiqParams.manualColorGains.color_gains_rggb[0] = gains[0];
    context->mAiqParams.manualColorGains.color_gains_rggb[1] = 1.0f;
    context->mAiqParams.manualColorGains.color_gains_rggb[2] = 1.0f;
    context->mAiqParams.manualColorGains.color_gains_rggb[3] = gains[1];

    // controls::ColourTemperature
    // controls::draft::ColorCorrectionAberrationMode
}

void ParameterConverter::convertAfControls(int cameraId, const ControlList& controls,
                                           const ControlList& requestControls,
                                           icamera::DataContext* context) {
    auto metadata = PlatformData::getStaticMetadata(cameraId);
    const auto& halAfModes = metadata->mSupportedAfMode;

    const auto afMode = controls.get(controls::AfMode).value_or(controls::AfModeAuto);
    const auto afRange = controls.get(controls::AfRange).value_or(controls::AfRangeNormal);
    switch (afMode) {
        case controls::AfModeManual:
            context->mAiqParams.afMode = AF_MODE_OFF;
            break;
        case controls::AfModeContinuous:
            context->mAiqParams.afMode = isAfModeSupported(halAfModes, AF_MODE_CONTINUOUS_PICTURE)
                                             ? AF_MODE_CONTINUOUS_PICTURE
                                             : AF_MODE_CONTINUOUS_VIDEO;
            break;
        case controls::AfModeAuto:
        default:
            context->mAiqParams.afMode =
                (afRange == controls::AfRangeMacro && isAfModeSupported(halAfModes, AF_MODE_MACRO))
                    ? AF_MODE_MACRO
                    : AF_MODE_AUTO;
            break;
    }

    context->mAiqParams.afRegions.clear();
    const auto afMetering = controls.get(controls::AfMetering).value_or(controls::AfMeteringAuto);
    const auto& afWindows = controls.get(controls::AfWindows);
    if (afMetering == controls::AfMeteringWindows && afWindows) {
        for (auto const& win : *afWindows) {
            if (win.isNull()) continue;
            camera_window_t w;
            w.left = win.x;
            w.top = win.y;
            w.right = win.x + win.width;
            w.bottom = win.y + win.height;
            w.weight = 1;
            context->mAiqParams.afRegions.push_back(w);
        }
    }

    /* AfTrigger is a one-shot control, and only applies in AfModeAuto */
    context->mAiqParams.afTrigger = AF_TRIGGER_IDLE;
    const auto& afTrigger = requestControls.get(controls::AfTrigger);
    if (afTrigger && afMode == controls::AfModeAuto) {
        context->mAiqParams.afTrigger =
            (*afTrigger == controls::AfTriggerStart) ? AF_TRIGGER_START : AF_TRIGGER_CANCEL;
    }

    if (context->mAiqParams.afMode == AF_MODE_OFF) {
        const auto& lensPos = controls.get(controls::LensPosition);
        if (lensPos) {
            context->mAiqParams.focusDistance = *lensPos;
        }
    }

    // controls::AfSpeed
    // controls::AfPause
    // controls::FocusFoM
}

void ParameterConverter::controls2DataContext(int cameraId, const ControlList& controls,
                                              const ControlList& requestControls,
                                              DataContext* context) {
    if (!context) return;

    dumpControls(requestControls);

    convertAeControls(cameraId, controls, context);
    convertAwbControls(controls, context);
    convertAfControls(cameraId, controls, requestControls, context);

    // Advanced
    // controls::Brightness
    // controls::Contrast
    // controls::Lux
    // controls::Saturation
    // controls::Sharpness

    convertNRControls(controls, context);

    // Sensor
    // controls::SensorBlackLevels
    const auto& frameDurationLimits = controls.get(controls::FrameDurationLimits);
    if (frameDurationLimits && (*frameDurationLimits)[0] > 0 && (*frameDurationLimits)[1] > 0) {
        context->mAiqParams.aeFpsRange.min = 1'000'000.0f / (*frameDurationLimits)[1];
        context->mAiqParams.aeFpsRange.max = 1'000'000.0f / (*frameDurationLimits)[0];
    }

    const auto& testM = controls.get(controls::draft::TestPatternMode);
    if (testM) {
        camera_test_pattern_mode_t testMode = TEST_PATTERN_OFF;
        if (getHalValue(*testM, testPatternMap, ARRAY_SIZE(testPatternMap), &testMode)) {
            context->mAiqParams.testPatternMode = testMode;
        }
    }

    // Lens
    const auto& sM = controls.get(controls::draft::LensShadingMapMode);
    if (sM) {
        context->mAiqParams.lensShadingMapMode =
            (*sM == controls::draft::LensShadingMapModeOn) ? LENS_SHADING_MAP_MODE_ON
                                                           : LENS_SHADING_MAP_MODE_OFF;
    }

    // Others
    // controls::ScalerCrop
    // The HAL zoom region holds absolute right/bottom coordinates
    const auto& scalerCrop = controls.get<Rectangle>(controls::ScalerCrop).value_or(Rectangle());
    context->zoomRegion = {scalerCrop.x, scalerCrop.y,
                           scalerCrop.x + static_cast<int32_t>(scalerCrop.width),
                           scalerCrop.y + static_cast<int32_t>(scalerCrop.height),
                           context->zoomRegion.ratio};

    // controls::draft::FaceDetectMode
    auto faceMode = controls.get(controls::draft::FaceDetectMode);
    if (faceMode) {
        camera_statistics_face_detect_mode_t fdMode = CAMERA_STATISTICS_FACE_DETECT_MODE_OFF;
        getHalValue(*faceMode, faceDetectModeMap, ARRAY_SIZE(faceDetectModeMap), &fdMode);
        context->mFaceDetectMode = static_cast<uint8_t>(fdMode);
    }

    convertEdgeControls(controls, context);

    convertTonemapControls(controls, context);

    context->mAiqParams.dump();
}

void ParameterConverter::convertFaceParameters(const FaceDetectionResult* faceResult,
                                               const DataContext* context, ControlList& controls) {
    if (faceResult != nullptr &&
        context->mFaceDetectMode ==
            static_cast<uint8_t>(CAMERA_STATISTICS_FACE_DETECT_MODE_SIMPLE)) {
        std::vector<Rectangle> rectangles;
        std::vector<uint8_t> scores;
        for (int i = 0; i < faceResult->ccaFaceState.num_faces; i++) {
            Rectangle rect(
                faceResult->faceRect[i * RECT_SIZE + 0], faceResult->faceRect[i * RECT_SIZE + 1],
                faceResult->faceRect[i * RECT_SIZE + 2], faceResult->faceRect[i * RECT_SIZE + 3]);
            rectangles.push_back(rect);
            scores.push_back(faceResult->faceScores[i]);
        }

        controls.set(controls::draft::FaceDetectFaceRectangles, rectangles);
        controls.set(controls::draft::FaceDetectFaceScores, scores);
    }
}

void ParameterConverter::convertColorCorrectionParameter(const icamera::AiqResult* aiqResult,
                                                         ControlList& controls) {
    std::array<float, 9> correctionMatrix;
    for (size_t i = 0; i < 3; i++) {
        for (size_t j = 0; j < 3; j++) {
            correctionMatrix[i * 3 + j] = aiqResult->mPaResults.color_conversion_matrix[i][j];
        }
    }
    controls.set(controls::ColourCorrectionMatrix, correctionMatrix);

    /* Report (R, B) gains relative to green */
    const auto& gains = aiqResult->mPaResults.color_gains;
    float green = (gains.gr + gains.gb) / 2.0f;
    if (green > 0.0f) {
        controls.set(controls::ColourGains,
                     std::array<float, 2>{gains.r / green, gains.b / green});
    }

    if (aiqResult->mAwbResults.cct_estimate > 0) {
        controls.set(controls::ColourTemperature,
                     static_cast<int32_t>(aiqResult->mAwbResults.cct_estimate));
    }
}

void ParameterConverter::dataContext2Controls(int cameraId, const DataContext* context,
                                              const FaceDetectionResult* faceResult,
                                              const AiqResult* aiqResult, ControlList& controls) {
    if (!(aiqResult && context)) return;

    const auto& params = context->mAiqParams;

    // AE
    const auto& exposure = aiqResult->mAeResults.exposures[0].exposure[0];
    controls.set(controls::ExposureTime, static_cast<int32_t>(exposure.exposure_time_us));
    if (exposure.iso > 0) {
        controls.set(controls::AnalogueGain,
                     static_cast<float>(exposure.iso) / getBaseIso(cameraId));
    }
    if (exposure.digital_gain > 0.0f) controls.set(controls::DigitalGain, exposure.digital_gain);

    bool aeManual = params.aeMode == AE_MODE_MANUAL;
    controls.set(controls::ExposureTimeMode,
                 static_cast<int32_t>(aeManual && params.manualExpTimeUs > 0
                                          ? controls::ExposureTimeModeManual
                                          : controls::ExposureTimeModeAuto));
    controls.set(controls::AnalogueGainMode,
                 static_cast<int32_t>(aeManual && params.manualIso > 0
                                          ? controls::AnalogueGainModeManual
                                          : controls::AnalogueGainModeAuto));

    switch (params.antibandingMode) {
        case ANTIBANDING_MODE_AUTO:
            controls.set(controls::AeFlickerMode,
                         static_cast<int32_t>(controls::AeFlickerModeAuto));
            break;
        case ANTIBANDING_MODE_50HZ:
            controls.set(controls::AeFlickerMode,
                         static_cast<int32_t>(controls::AeFlickerModeManual));
            controls.set(controls::AeFlickerPeriod, FLICKER_50HZ_PERIOD);
            break;
        case ANTIBANDING_MODE_60HZ:
            controls.set(controls::AeFlickerMode,
                         static_cast<int32_t>(controls::AeFlickerModeManual));
            controls.set(controls::AeFlickerPeriod, FLICKER_60HZ_PERIOD);
            break;
        case ANTIBANDING_MODE_OFF:
        default:
            controls.set(controls::AeFlickerMode,
                         static_cast<int32_t>(controls::AeFlickerModeOff));
            break;
    }
    // controls::AeFlickerDetected

    // AWB
    convertColorCorrectionParameter(aiqResult, controls);

    controls.set(controls::AwbEnable, params.awbMode != AWB_MODE_MANUAL_COLOR_TRANSFORM);
    int32_t awbMode = controls::AwbModeAuto;
    if (getCtlValue(params.awbMode, awbModeMap, ARRAY_SIZE(awbModeMap), &awbMode))
        controls.set(controls::AwbMode, awbMode);

    // AF
    controls.set(controls::AfMode, halAfModeToAfMode(params.afMode));
    if (params.afMode == AF_MODE_OFF)
        controls.set(controls::LensPosition, params.focusDistance);
    // controls::AfPauseState

    // Sensor
    controls.set(controls::FrameDuration, static_cast<int64_t>(aiqResult->mFrameDuration));  // us
    // controls::SensorTimestamp: done in shutterReady()
    controls.set(controls::draft::SensorRollingShutterSkew,
                 static_cast<int64_t>(aiqResult->mRollingShutter) * 1000);  // ns

    // No crop requested: the full pixel array (ScalerCropMaximum) is used
    Rectangle crop = {context->zoomRegion.left, context->zoomRegion.top,
                      static_cast<uint32_t>(context->zoomRegion.right - context->zoomRegion.left),
                      static_cast<uint32_t>(context->zoomRegion.bottom - context->zoomRegion.top)};
    if (crop.isNull()) {
        std::string str = "sensor.info.pixelArraySize";
        auto pixel = PlatformData::getInt32StaticMetadata(cameraId, str);
        if (pixel.size() == 2)
            crop = Rectangle(0, 0, pixel[0], pixel[1]);
    }
    controls.set(controls::ScalerCrop, crop);

    int32_t testPatternMode = controls::draft::TestPatternModeOff;
    getCtlValue(params.testPatternMode, testPatternMap, ARRAY_SIZE(testPatternMap),
                &testPatternMode);
    controls.set(controls::draft::TestPatternMode, testPatternMode);

    convertFaceParameters(faceResult, context, controls);
}

void ParameterConverter::dumpControls(const ControlList& controls) {
    if (LogCategory::defaultCategory().severity() > LogSeverity::LogDebug) return;
    const ControlIdMap* idM = controls.idMap();
    const ControlInfoMap* infoM = controls.infoMap();

    if (idM) dumpControlIdMap(*idM);
    if (infoM) dumpControlInfoMap(*infoM);

    LOG(IPU7, Debug) << "count: " << controls.size();
    for (const auto &ctrl : controls) {
        const ControlValue& val = controls.get(ctrl.first);
        LOG(IPU7, Debug) << "    " << ctrl.first << ": " << val.toString();
    }
}

void ParameterConverter::dumpControlInfoMap(const ControlInfoMap& controls) {
    LOG(IPU7, Debug) << "count: " << controls.size();
    for (auto const& ctl : controls) {
        const ControlId* id = ctl.first;
        const ControlInfo& info = ctl.second;

        const ControlValue& defV = info.def();
        LOG(IPU7, Debug) << "    " << id->id() << ": " << id->name() << ": " << info.toString()
                         << ", def " << defV.toString();
        const std::vector<ControlValue>& vals = info.values();
        for (auto const& val : vals) {
            LOG(IPU7, Debug) << "        val: " << val.toString();
        }
    }
}

void ParameterConverter::dumpControlIdMap(const ControlIdMap& ids) {
    LOG(IPU7, Debug) << "count " << ids.size();
    for (auto const& id : ids) {
        unsigned int index = id.first;
        const ControlId* val = id.second;
        const char* type = val->type() == ControlTypeBool ? "bool"
                         : val->type() == ControlTypeByte ? "byte"
                         : val->type() == ControlTypeInteger32 ? "int32"
                         : val->type() == ControlTypeInteger64 ? "int64"
                         : val->type() == ControlTypeFloat ? "float"
                         : val->type() == ControlTypeString ? "string"
                         : val->type() == ControlTypeRectangle ? "rect"
                         : val->type() == ControlTypeSize ? "size"
                         : "none";
        LOG(IPU7, Debug) << "    " << index << ": " << val->id() << ": " << val->name() << ", type "
                         << type;
    }
}

} /* namespace libcamera */
