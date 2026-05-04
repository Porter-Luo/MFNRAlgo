/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "fsc_hal"

#include "feature/common/fsc/fsc_hal_imp.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>

#include "hal/inc/camera_custom_eis.h"
#include "hal/inc/camera_custom_fsc.h"
#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/feature/fsc/fsc_defs.h"
#include "mtkcam-interfaces/feature/fsc/fsc_ext.h"
#include "mtkcam-interfaces/feature/featurepolicy/db_handler.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/Misc.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/feature/eis/eis_type.h"
#include "mtkcam-core/include/mtkcam-core/hw/imgstream/IImgStreamDef.h"
#include "mtkcam-core/include/mtkcam-core/hw/imgstream/IImgStream.h"
#include "mtkcam-core/aaa/peripheraldriver/lens/vcm_drv.h"
#include "tuning_mapping/cam_idx_struct_ext.h"


using mtk::hal3a::IPeripheralController;


CAM_ULOG_DECLARE_MODULE_ID(_MOD_P1_BASIC);

#define FSC_LOG_LV1 (1 <= mDebugLevel)
#define FSC_LOG_LV2 (2 <= mDebugLevel)
#define FSC_LOG_LV3 (3 <= mDebugLevel)

#define FSC_LOG(lv, fmt, arg...) \
    CAM_ULOGM##lv("[%s][Cam::%d]" fmt, __FUNCTION__, mSensorId, ##arg)

#define FSC_DO(cmd) \
  do {              \
    cmd;            \
  } while (0)

#define MY_LOGD(fmt, arg...) FSC_DO(FSC_LOG(D, fmt, ##arg))
#define MY_LOGI(fmt, arg...) FSC_DO(FSC_LOG(I, fmt, ##arg))
#define MY_LOGW(fmt, arg...) FSC_DO(FSC_LOG(W, fmt, ##arg))
#define MY_LOGE(fmt, arg...) FSC_DO(FSC_LOG(E, fmt, ##arg))

#define MY_LOGD_IF(c, fmt, arg...) FSC_DO(if (c) FSC_LOG(D, fmt, ##arg))
#define MY_LOGI_IF(c, fmt, arg...) FSC_DO(if (c) FSC_LOG(I, fmt, ##arg))
#define MY_LOGW_IF(c, fmt, arg...) FSC_DO(if (c) FSC_LOG(W, fmt, ##arg))
#define MY_LOGE_IF(c, fmt, arg...) FSC_DO(if (c) FSC_LOG(E, fmt, ##arg))

#define MY_LOGD0(fmt, arg...) MY_LOGD(fmt, ##arg)
#define MY_LOGD1(fmt, arg...) MY_LOGD_IF(FSC_LOG_LV1, fmt, ##arg)
#define MY_LOGD2(fmt, arg...) MY_LOGD_IF(FSC_LOG_LV2, fmt, ##arg)
#define MY_LOGD3(fmt, arg...) MY_LOGD_IF(FSC_LOG_LV3, fmt, ##arg)

#define MY_LOGW0(fmt, arg...) MY_LOGD(fmt, ##arg)
#define MY_LOGW1(fmt, arg...) MY_LOGD_IF(FSC_LOG_LV1, fmt, ##arg)

#define MY_TRACE_API_LIFE(cond) \
do { \
      if (cond) { \
      CAM_ULOGM_APILIFE(); \
      } \
} while (0)
#define MY_TRACE_FUNC_LIFE(cond) \
do { \
      if (cond) { \
        CAM_ULOGM_FUNCLIFE(); \
      } \
} while (0)
#define MY_TRACE_TAG_LIFE(cond, name) \
do { \
      if (cond) { \
        CAM_ULOGM_TAGLIFE(name); \
      } \
} while (0)


#define BIN_REVERT(x) (x = (x << 1))
#define P1_PORT_BUF_IDX_NONE \
  (0xFFFFFFFF)  // MUINT32 (4 bytes with P1_FILL_BYTE)
#define FSC_DUMP_FOLDER_PATH "/data/vendor/camera_dump/fsc"
#define FSC_DEFAULT_VERTICAL_NUM  19
/*******************************************************************************
 *
 ********************************************************************************/
static MUINT32 sForceEisOn;

/******************************************************************************
 *  Metadata Access
 ******************************************************************************/
template <typename T>
inline MBOOL tryGetMetadata(const NSCam::IMetadata* pMetadata,
                            MUINT32 const tag,
                            T& rVal) {
  if (pMetadata == nullptr) {
    CAM_ULOGMW("pMetadata == nullptr");
    return MFALSE;
  }
  //
  NSCam::IMetadata::IEntry entry = pMetadata->entryFor(tag);
  if (!entry.isEmpty()) {
    rVal = entry.itemAt(0, NSCam::Type2Type<T>());
    return MTRUE;
  }
  //
  return MFALSE;
}

template <typename T>
inline MBOOL trySetMetadata(NSCam::IMetadata* pMetadata,
                            MUINT32 const tag,
                            const T& val) {
  if (pMetadata == nullptr) {
    CAM_ULOGMW("pMetadata == nullptr");
    return MFALSE;
  }
  //
  NSCam::IMetadata::IEntry entry(tag);
  entry.push_back(val, NSCam::Type2Type<T>());
  if (NSCam::METADATA_OK == pMetadata->update(tag, entry)) {
    return MTRUE;
  }
  //
  return MFALSE;
}

template <typename... Args>
static void mySnprintf(char* buf, size_t n, const char* fmt, Args... args) {
  if (buf && fmt) {
    int ret = snprintf(buf, n, fmt, args...);
    if (ret < 0) {
      CAM_ULOGME("snprintf FAIL");
    }
  }
}

static void mySnprintf(char* buf, size_t n, const char* fmt) {
  if (buf && fmt) {
    int ret = snprintf(buf, n, "%s", fmt);
    if (ret < 0) {
      CAM_ULOGME("snprintf FAIL");
    }
  }
}

/*******************************************************************************
 *
 ********************************************************************************/

namespace NSCam {
namespace FSC {

MINT32 FSCHalImp::mEnableTrace;

std::shared_ptr<FSCHal> FSCHal::CreateInstance(const char* userName,
                                               MUINT32 sensorId) {
  CAM_ULOGMI("%s sensorId %d", userName, sensorId);
  return std::make_shared<FSCHalImp>(sensorId);
}

FSCHal::~FSCHal() {}

/*******************************************************************************
 *
 ********************************************************************************/

FSCHalImp::FSCHalImp(MUINT32 sensorId)
    : FSCHal(),
      mSensorId(sensorId),
      mDebugLevel(0),
      mFirstFrame(MTRUE),
      mlastTargetDAC(0),
      mpFSCInitFp(nullptr),
      mpAFEventFp(nullptr),
      mpFSCQueryFp(nullptr),
      mpWarpResultFp(nullptr),
      mpFSCProvider(nullptr),
      mlastestExpTime(0),
      mlatestReadoutTime(0) {
  mEnableTrace = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.fsc.trace.en", 0);

  MY_TRACE_FUNC_LIFE(mEnableTrace);

  mDebugLevel = FSCCustom::getDebugLevel();
  mpFSCProvider = MTKFSC::createInstance();
  sForceEisOn = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.hal3.eis30", 0);
  m3AHal = mtk::hal3a::IHal3AAssist::createInstance(sensorId);
  mpPeripheralCtrl = mtk::hal3a::IPeripheralController::GetInstance(sensorId);
  memset(&mDacInit, 0x0, sizeof(mDacInit));
  MY_LOGI("sensorId(%d) mDebugLevel(%d)", mSensorId, mDebugLevel);
}

FSCHalImp::~FSCHalImp() {
  MY_TRACE_FUNC_LIFE(mEnableTrace);

  MY_LOGI("sensorId(%d)", mSensorId);

  if (mpFSCProvider != nullptr)
    mpFSCProvider->destroyInstance();

  if (m3AHal != nullptr) {
    m3AHal = nullptr;
  }
}

MINT32 FSCHalImp::Init(MSize sensorSize) {
  MY_TRACE_API_LIFE(mEnableTrace);

  MY_LOGI("sensorId(%d) size(%d,%d)", mSensorId, sensorSize.w, sensorSize.h);

  if (mpFSCProvider == nullptr) {
    MY_LOGE("mpFSCProvider is nullptr!");
    return FSC_HAL_RETURN_NULL_OBJ;
  }

  mSensorSize = sensorSize;
  if (NSCam::Utils::Properties::property_get_int32("vendor.fsc.af.dump", 0)) {
    createDumpFile();
  }

  return FSC_HAL_RETURN_NO_ERROR;
}

MINT32 FSCHalImp::Uninit() {
  MY_TRACE_API_LIFE(mEnableTrace);

  MY_LOGI("sensorId(%d)", mSensorId);

  mpFSCInitFp = nullptr;
  mpAFEventFp = nullptr;
  mpFSCQueryFp = nullptr;
  mpWarpResultFp = nullptr;

  return FSC_HAL_RETURN_NO_ERROR;
}

MINT32 FSCHalImp::getAFInitParams() {
  MY_TRACE_FUNC_LIFE(mEnableTrace);

  if (m3AHal == nullptr) {
    MY_LOGE("m3AHal is nullptr!");
    return FSC_HAL_RETURN_NULL_OBJ;
  } else {
    // TODO(MTK): check AF init timing
    mtk::hal3a::mtk_hal3a_info aaaInit;
    if (m3AHal->get3AInfo(&aaaInit)) {
      MY_LOGE("get3AInfo failed!");
      return FSC_HAL_RETURN_UNKNOWN_ERROR;
    }
    mDacInit = aaaInit.af_info;
    MY_LOGD(
        "M_to_I_R(%d) D_I(%d) D_M(%d) D_T(%d) R_T(%d) iI_D(%d) A_Ta_S(%d) "
        "A_T_E(%d)",
        mDacInit.macro_to_inf_ratio, mDacInit.dac_inf, mDacInit.dac_macro,
        mDacInit.damping_time, mDacInit.readout_time_us, mDacInit.init_dac,
        mDacInit.af_table_start, mDacInit.af_table_end);
  }

  return FSC_HAL_RETURN_NO_ERROR;
}

MINT32 FSCHalImp::processResult(NSCam::MRect crop,  // full sensor size domain
                                const IMetadata& inAPP,
                                const IMetadata& inHal,
                                const IMetadata& outApp,
                                MINT32 const frameNum,
                                MSize const rrzSize,
                                MINT64 timestamp,
                                IMetadata* outHal) {
  MY_TRACE_API_LIFE(mEnableTrace);
  // get AE
  MINT64 exposureTime = 0;
  MINT32 iExpTime = 0;
  if (!tryGetMetadata<MINT64>(&outApp, MTK_SENSOR_EXPOSURE_TIME,
                              exposureTime)) {
    MY_LOGW("no MTK_SENSOR_EXPOSURE_TIME, use latestExpTime(%d)",
            mlastestExpTime);
    iExpTime = mlastestExpTime;
  } else {
    iExpTime = exposureTime / ((MINT64)1000);  // (ns to us) << frame duration
    mlastestExpTime = iExpTime;
  }

  // get EIS on
  MUINT8 eisMode = MTK_CONTROL_VIDEO_STABILIZATION_MODE_OFF;
  if (!tryGetMetadata<MUINT8>(&inAPP, MTK_CONTROL_VIDEO_STABILIZATION_MODE,
                              eisMode)) {
    MY_LOGW1("no MTK_CONTROL_VIDEO_STABILIZATION_MODE");
  }
  MINT32 adveisMode = MTK_EIS_FEATURE_EIS_MODE_OFF;
  if (!tryGetMetadata<MINT32>(&inAPP, MTK_EIS_FEATURE_EIS_MODE, adveisMode)) {
    MY_LOGW1("no MTK_EIS_FEATURE_EIS_MODE");
  }

  // get SOF
  MINT64 sofTimestamp = 0;
  if (!tryGetMetadata<MINT64>(outHal, MTK_P1NODE_FRAME_START_TIMESTAMP_BOOT,
                              sofTimestamp)) {
    MY_LOGW1("no MTK_P1NODE_FRAME_START_TIMESTAMP_BOOT");
  }

  MINT64 rollingShtterTime = 0;
  if (!tryGetMetadata<MINT64>(&outApp, MTK_SENSOR_ROLLING_SHUTTER_SKEW,
                              rollingShtterTime)) {
    MY_LOGW1("no MTK_SENSOR_ROLLING_SHUTTER_SKEW");
  }

  // convert from nanosecond to microsecond
  mlatestReadoutTime = (rollingShtterTime/1000);

  if (mFirstFrame) {
    MY_LOGD("first frame process frame(%d) ET(%d) EIS(%d)",
            frameNum, iExpTime, eisMode);
    getAFInitParams();  // get init_DAC after 1st frame

    if (mpFSCProvider) {
      // AF:must get init_DAC after 1st frame done
      MUINT32 ispVer = 0;
      MINT32 fscSampleNum = 0;
      NSImgStream::IImgStream::queryImgsysInfo(
                                NSImgStream::IMG_SYS_INFO_DIPVERSION,
                                ispVer);

      if ( ispVer == NSImgStream::IMG_DIP_HW_VERSION_6S
          || ispVer == NSImgStream::IMG_DIP_HW_VERSION_70
          || ispVer == NSImgStream::IMG_DIP_HW_VERSION_71) {
        fscSampleNum = FSC_DEFAULT_VERTICAL_NUM;
      } else {
        if ( mDBHandler == NULL ) {
          mDBHandler = NSCam::FeaturePolicy::DBHandler::create();
        }
        parseEisDB(mSensorId, fscSampleNum);
      }

      MY_LOGD("ISP ver:0x%x, sample num:%u", ispVer, fscSampleNum);

      FSC_INIT_STRUCT fsc_init;
      fsc_init.macro_to_inf_ratio = FSC_MACRO_INF_RATIO_UNIT +
                                    mDacInit.macro_to_inf_ratio +
                                    FSCCustom::getMarcoToInfRatioOffset();
      fsc_init.max_cropped_ratio =
          FSCCustom::getMaxCropRatio();   // 10% = 0.1 * 10000
      fsc_init.dac_Inf = mDacInit.dac_inf;
      fsc_init.dac_Macro = mDacInit.dac_macro;
      fsc_init.af_table_start = mDacInit.af_table_start;
      fsc_init.af_table_end = mDacInit.af_table_end;
      fsc_init.readout_time_mus = mlatestReadoutTime;  // us
      fsc_init.af_time_mus =
          mDacInit.damping_time * FSC_DAC_DAMPING_TIME_TO_US +
          FSCCustom::getAfDampTimeOffset();  // us
      fsc_init.num_vertical_samples = fscSampleNum;
      if (mpFSCInitFp) {
        char content[256] = {0};
        mySnprintf(content, sizeof(content), "%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
                   fsc_init.macro_to_inf_ratio, fsc_init.max_cropped_ratio,
                   fsc_init.dac_Inf, fsc_init.dac_Macro,
                   fsc_init.af_table_start, fsc_init.af_table_end,
                   fsc_init.readout_time_mus, fsc_init.af_time_mus,
                   fsc_init.num_vertical_samples);
        mpFSCInitFp->write(&content, sizeof(content));
      }
      {
        MY_TRACE_TAG_LIFE(mEnableTrace, "FSCProvider::FSCInit");
        if (S_FSC_OK != mpFSCProvider->FSCInit(&fsc_init)) {
          MY_LOGW("FSCInit failed!");
        }
      }
    }

    mFirstFrame = MFALSE;
  }

  if (mpFSCProvider) {
    updateAF(frameNum);

    MY_TRACE_TAG_LIFE(mEnableTrace, "FSCProvider::QUERY");
    MSizeF rrzoSizeF;
    MERROR ret = NSCam::METADATA_OK;

    rrzoSizeF = rrzSize;

    if (eisMode == MTK_CONTROL_VIDEO_STABILIZATION_MODE_ON ||
        adveisMode == MTK_EIS_FEATURE_EIS_MODE_ON ||
        sForceEisOn) {
      FSC_QUERY_INFO_STRUCT rrzo_query_input;
      FSC_WARPING_RESULT_INFO_STRUCT query_warp_output;
      rrzo_query_input.request_frame_num = frameNum;
      rrzo_query_input.timestamp_StartOfFrame = sofTimestamp;
      rrzo_query_input.exposureTime_mus = iExpTime;
      rrzo_query_input.readout_time_mus = mlatestReadoutTime;
      rrzo_query_input.w_sensor_out = mSensorSize.w;
      rrzo_query_input.h_sensor_out = mSensorSize.h;
      rrzo_query_input.x_sensor_crop = crop.p.x;
      rrzo_query_input.y_sensor_crop = crop.p.y;
      rrzo_query_input.w_sensor_crop = crop.s.w;
      rrzo_query_input.h_sensor_crop = crop.s.h;
      rrzo_query_input.w_input = rrzoSizeF.w;
      rrzo_query_input.h_input = rrzoSizeF.h;

      if (mpFSCQueryFp) {
        char content[256] = {0};
        mySnprintf(content, sizeof(content), "%d,%llu,%d,%d,%d,%d"
                  ",%d,%d,%d,%d,%d,%d\n",
                  rrzo_query_input.request_frame_num,
                  rrzo_query_input.timestamp_StartOfFrame,
                  rrzo_query_input.exposureTime_mus,
                  rrzo_query_input.readout_time_mus,
                  rrzo_query_input.w_sensor_out,
                  rrzo_query_input.h_sensor_out,
                  rrzo_query_input.x_sensor_crop,
                  rrzo_query_input.y_sensor_crop,
                  rrzo_query_input.w_sensor_crop,
                  rrzo_query_input.h_sensor_crop,
                  rrzo_query_input.w_input,
                  rrzo_query_input.h_input);
        mpFSCQueryFp->write(&content, sizeof(content));
      }
      // get warping result for EIS
      if (S_FSC_OK == mpFSCProvider->FSCFeatureCtrl(
                          FSC_FEATURE_GET_WARPING_RESULT_INFO,
                          &rrzo_query_input, &query_warp_output)) {
        FSC_WARPING_DATA_STRUCT fsc_warp_data;
        fsc_warp_data.fsc_warp_result = query_warp_output;

        if (mpWarpResultFp) {
          char warpData[32] = {0};
          char warpDataContent[1024] = {0};
          int i = 0;
          int dataSize = 0;
          int flag = 0;

          for (i=0; i < FSC_MAX_NUM_VERTICAL_SAMPLES; i++) {
            mySnprintf(warpData, sizeof(warpData), "%d,",
              query_warp_output.scale_list[i]);
            mySnprintf(warpDataContent+flag, (sizeof(warpDataContent)-flag),
            "%s", warpData);
            dataSize = strlen(warpData);
            flag = flag + dataSize;
            memset(warpData, 0x0, 32);
          }
          mpWarpResultFp->write(&warpDataContent, sizeof(warpDataContent));
          MY_LOGD_IF(mDebugLevel, "scale_list(%s)", warpDataContent);

          memset(warpDataContent, 0x0, 1024);
          dataSize = 0;
          flag = 0;

          for (i=0; i < FSC_MAX_NUM_VERTICAL_SAMPLES; i++) {
            mySnprintf(warpData, sizeof(warpData), "%.6f,",
              query_warp_output.NormalizedAfDacList[i]);
            mySnprintf(warpDataContent+flag, (sizeof(warpDataContent)-flag),
            "%s", warpData);
            dataSize = strlen(warpData);
            flag = flag + dataSize;
            memset(warpData, 0x0, 32);
          }
          mpWarpResultFp->write(&warpDataContent, sizeof(warpDataContent));
          MY_LOGD_IF(mDebugLevel, "NormalizedAfDacList(%s)", warpDataContent);

          memset(warpDataContent, 0x0, 1024);
          mySnprintf(warpDataContent, sizeof(warpDataContent),
            "%.6f,%.6f,%.6f,%.6f\n",
            query_warp_output.normalizedAfDac_inf,
            query_warp_output.normalizedAfDac_macro,
            query_warp_output.maxScale,
            query_warp_output.maxScale_Limited);
          mpWarpResultFp->write(&warpDataContent, sizeof(warpDataContent));
        }

        FSC_SENSOR_INFO_STRUCT fsc_sensor_info;
        fsc_sensor_info.w_sensor_out = mSensorSize.w;
        fsc_sensor_info.h_sensor_out = mSensorSize.h;
        fsc_sensor_info.x_sensor_crop = crop.p.x;
        fsc_sensor_info.y_sensor_crop = crop.p.y;
        fsc_sensor_info.w_sensor_crop = crop.s.w;
        fsc_sensor_info.h_sensor_crop = crop.s.h;
        fsc_sensor_info.w_input = rrzoSizeF.w;
        fsc_sensor_info.h_input = rrzoSizeF.h;

        FSC_CROP_RESULT_INFO_STRUCT max_query_crop_output;
        if (S_FSC_OK == mpFSCProvider->FSCFeatureCtrl(
                            FSC_FEATURE_GET_MIN_CROP_INFO, &fsc_sensor_info,
                            &max_query_crop_output)) {
          fsc_warp_data.maxRRZOCropRegion =
              MRect(MPoint(max_query_crop_output.x_input_crop,
                           max_query_crop_output.y_input_crop),
                    MSize(max_query_crop_output.w_input_crop,
                          max_query_crop_output.h_input_crop));
        } else {
          MY_LOGW("EIS: FSC_FEATURE_GET_MIN_CROP_INFO failed!");
        }
        fsc_warp_data.timestamp = timestamp;
        fsc_warp_data.magicNum = frameNum;

        IMetadata::Memory warpData;
        warpData.resize(sizeof(FSC_WARPING_DATA_STRUCT));
        memcpy(warpData.editArray(), &fsc_warp_data,
               sizeof(FSC_WARPING_DATA_STRUCT));

        IMetadata::IEntry warp_entry(MTK_FSC_WARP_DATA);
        warp_entry.push_back(warpData, Type2Type<IMetadata::Memory>());
        ret = outHal->update(warp_entry.tag(), warp_entry);
        if (ret != NSCam::METADATA_OK) {
          MY_LOGW("FSC: push warp data into metadata failed!");
        }
      } else {
        MY_LOGW("EIS: FSC_FEATURE_GET_WARPING_RESULT_INFO failed!");
      }
    }

    MY_LOGD(
        "P frame(%d) dac(%d) ET(%d) RT(%d) EIS(%d), "
        "sensor(%d,%d), RRZO: c(%d,%d,%d,%d) s(%.0f,%.0f)",
        frameNum, mlastTargetDAC, iExpTime, mlatestReadoutTime, eisMode,
        mSensorSize.w, mSensorSize.h, crop.p.x, crop.p.y, crop.s.w,
        crop.s.h, rrzoSizeF.w, rrzoSizeF.h);
  }

  return FSC_HAL_RETURN_NO_ERROR;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID FSCHalImp::updateAF(MINT32 frameNum) {
  MY_TRACE_API_LIFE(mEnableTrace);

  VcmFocusInformation focusInfo;
  mpPeripheralCtrl->NotifyEvent(IPeripheralController::kGetFocusInfo,
                      (intptr_t)(&focusInfo), NULL, NULL, NULL);

  MY_LOGD_IF(
    mDebugLevel,
    "focus info, position(%d->%d), timestamp(%ld,%ld)",
    focusInfo.previous_focus_position,
    focusInfo.focus_position,
    focusInfo.previous_moving_timestamp,
    focusInfo.moving_timestamp);

  if (mlastTargetDAC != focusInfo.focus_position) {
    FSC_AF_EVENT_STRUCT af_event;
    af_event.request_frame_num_that_FSC_lib_receives_this_record = frameNum;
    af_event.timestamp_af_lens_starts_moving =
          static_cast<MUINT64>(focusInfo.moving_timestamp)*1000;
    af_event.target_DAC = focusInfo.focus_position;
    mlastTargetDAC = af_event.target_DAC;

    mpFSCProvider->FSCFeatureCtrl(FSC_FEATURE_SET_AF_EVENT_INFO,
                                      &af_event, NULL);

    if (mpAFEventFp) {
      char content[256] = {0};
      mySnprintf(content, sizeof(content), "%d,%ld,%d\n",
                af_event.request_frame_num_that_FSC_lib_receives_this_record,
                af_event.timestamp_af_lens_starts_moving,
                af_event.target_DAC);
      mpAFEventFp->write(&content, sizeof(content));
    }
  }
}

MVOID FSCHalImp::parseEisDB(MUINT32 sensorId, MINT32& sampleNum) {
  if (mDBHandler != NULL) {
    mpHalSensorList = NSCam::IHalSensorList::get();
    if (mpHalSensorList == NULL) {
      MY_LOGE("mpHalSensorList get fail");
      sampleNum = FSC_DEFAULT_VERTICAL_NUM;
      return;
    }

    const char* sensorName = mpHalSensorList->queryDriverName(sensorId);
    pipeline_db_ParamMap key = pipeline_db_ParamMap {
      .db_CustomIDPipeline = NSIspTuning::ECustom_Custom_00,
      .db_ProjectIDPipeline = NSIspTuning::EProject_Project_00,
      .db_SensorIDPipeline = EISDBData::mapSensorName(sensorName),
      .db_ActionIDPipeline = NSIspTuning::EAction_Preview,
      .db_SensorModeIDPipeline = NSIspTuning::ESensorMode_Preview,
      .db_AppIDPipeline = NSIspTuning::EApp_MTKCam,
      .db_FeatureIDPipeline = NSIspTuning::EFeature_Preview,
      .db_AppSizeIDPipeline = NSIspTuning::EAppSize_SIZE_4K,
      .db_FPSIDPipeline = NSIspTuning::EFPS_FPS_30,
      .db_LatencyIDPipeline = NSIspTuning::ELatency_LATENCY_DEFAULT,
      .db_CameraModuleIDPipeline =
          NSIspTuning::ECameraModule_CameraModule_00,
      .db_CustomFeatureIDPipeline = NSIspTuning::ECustomFeature_OFF,
    };

    EISDBData::EISTuning *eisTuning = NULL;
    eisTuning = reinterpret_cast<EISDBData::EISTuning*>(
      mDBHandler->loadData(key, PIPELINE_DB_QUERY_EISTUNING));

    if (eisTuning != NULL) {
      if (eisTuning->num_vertical_samples > 0) {
        sampleNum = eisTuning->num_vertical_samples;
      } else {
        MY_LOGE("get sample number from EIS DB failed, val:%d",
                              eisTuning->num_vertical_samples);
        sampleNum = FSC_DEFAULT_VERTICAL_NUM;
      }
    } else {
      MY_LOGE("mpHalSensorList get fail");
      sampleNum = FSC_DEFAULT_VERTICAL_NUM;
    }
  } else {
    MY_LOGE("mDBHandler is NULL!!");
    sampleNum = FSC_DEFAULT_VERTICAL_NUM;
  }

  return;
}
void FSCHalImp::createDumpFile() {
  MUINT64 timewithoutSleep =
      std::chrono::time_point_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now())
          .time_since_epoch()
          .count();
  char path[256];
  char content[1024] = {0};
  mySnprintf(path, sizeof(path), "%s", FSC_DUMP_FOLDER_PATH);
  if (NSCam::Utils::makePath(path, 0777) == false) {
    MY_LOGW("makePath(\"%s\") error", path);
    return;
  }
  MY_LOGD("makePath(\"%s\")", FSC_DUMP_FOLDER_PATH);

  // open file
  mySnprintf(path, sizeof(path),
             FSC_DUMP_FOLDER_PATH "/%" PRId64 "_FSC_Init.csv",
             timewithoutSleep);
  mpFSCInitFp = NSCam::IFileCache::open(path);
  if (mpFSCInitFp) {
    memset(content, 0x0, 1024);
    mySnprintf(content, sizeof(content),
               "macro_to_inf_ratio,max_cropped_ratio,dac_Inf,dac_Macro,"
               "af_table_start,af_table_end,readout_time_mus,af_time_mus,"
               "num_vertical_samples\n");
    mpFSCInitFp->write(&content, sizeof(content));
  } else {
    MY_LOGW("Can't open file %s", path);
  }
  mySnprintf(path, sizeof(path),
             FSC_DUMP_FOLDER_PATH "/%" PRId64 "_AF_Event.csv",
             timewithoutSleep);
  mpAFEventFp = NSCam::IFileCache::open(path);
  if (mpAFEventFp) {
    memset(content, 0x0, 1024);
    mySnprintf(content, sizeof(content),
               "request_frame_num_that_FSC_lib_receives_this_record,"
               "timestamp_af_lens_starts_moving,target_DAC\n");
    mpAFEventFp->write(&content, sizeof(content));
  } else {
    MY_LOGW("Can't open file %s", path);
  }

  mySnprintf(path, sizeof(path),
             FSC_DUMP_FOLDER_PATH "/%" PRId64 "_FSC_Query.csv",
             timewithoutSleep);
  mpFSCQueryFp = NSCam::IFileCache::open(path);
  if (mpFSCQueryFp) {
    memset(content, 0x0, 1024);
    mySnprintf(content, sizeof(content),
               "request_frame_num,timestamp_StartOfFrame, exposureTime_mus,"
               "readout_time_mus,w_sensor_out,h_sensor_out,"
               "x_sensor_crop,y_sensor_crop,w_sensor_crop,h_sensor_crop,w_"
               "input,h_input\n");
    mpFSCQueryFp->write(&content, sizeof(content));
  } else {
    MY_LOGW("Can't open file %s", path);
  }

#if 1
  mySnprintf(path, sizeof(path),
             FSC_DUMP_FOLDER_PATH "/%" PRId64 "_FSC_Result_Warping.csv",
             timewithoutSleep);
  mpWarpResultFp = NSCam::IFileCache::open(path);
  if (mpWarpResultFp) {
    char itemName[64] = {0};
    int tagSize = 0;
    int flag = 0;
    int i = 0;
    memset(content, 0x0, 1024);
    for (i = 0; i < FSC_MAX_NUM_VERTICAL_SAMPLES; i++) {
      mySnprintf(itemName, sizeof(itemName), "scale_list[%i],", i);
      mySnprintf(content+flag, (sizeof(content)-flag), "%s", itemName);
      tagSize = strlen(itemName);
      flag = flag + tagSize;
      memset(itemName, 0x0, 64);
    }
    mpWarpResultFp->write(&content, sizeof(content));

    memset(content, 0x0, 1024);
    flag = 0;
    tagSize = 0;
    for (i = 0; i < (FSC_MAX_NUM_VERTICAL_SAMPLES / 2); i++) {
      mySnprintf(itemName, sizeof(itemName), "NormalizedAfDacList[%i],", i);
      mySnprintf(content+flag, (sizeof(content)-flag), "%s", itemName);
      tagSize = strlen(itemName);
      flag = flag + tagSize;
      memset(itemName, 0x0, 64);
    }
    mpWarpResultFp->write(&content, sizeof(content));

    memset(content, 0x0, 1024);
    flag = 0;
    tagSize = 0;
    i = (FSC_MAX_NUM_VERTICAL_SAMPLES / 2);
    for (; i < FSC_MAX_NUM_VERTICAL_SAMPLES; i++) {
      mySnprintf(itemName, sizeof(itemName), "NormalizedAfDacList[%i],", i);
      mySnprintf(content+flag, (sizeof(content)-flag), "%s", itemName);
      tagSize = strlen(itemName);
      flag = flag + tagSize;
      memset(itemName, 0x0, 64);
    }
    mpWarpResultFp->write(&content, sizeof(content));

    memset(content, 0x0, 1024);
    mySnprintf(content, sizeof(content),
               "normalizedAfDac_inf,normalizedAfDac_macro,"
               "maxScale,maxScale_Limited\n");
    mpWarpResultFp->write(&content, sizeof(content));
  } else {
    MY_LOGW("Can't open file %s", path);
  }
#endif
}

};  // namespace FSC
};  // namespace NSCam
