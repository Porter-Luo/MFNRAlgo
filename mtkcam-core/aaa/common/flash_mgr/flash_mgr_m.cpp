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

#define LOG_TAG "FlashMgrM"

/***********************************************************
 * Headers
 **********************************************************/

/* camera headers */
#include <flash_param.h>  // needed by FlashAlg.h

#include <flash_awb_param.h>  // needed by FlashAlg.h

#include <FlashAlg.h>

/* custom headers */
#include <flash_awb_tuning_custom.h>
#include <flash_tuning_custom.h>

/* flash headers */
#include <platform/flash_algo_adapter.h>
#include <platform/flash_custom_adapter.h>
#include <flash_duty.h>
#include <flash_mgr_m.h>
#include <platform/flash_platform_adapter.h>
#include <flash_pline.h>
#include <flash_utils.h>

/* misc */
#include <math.h>

#include <stdio.h>
#include <algorithm>
#include <array>
#include <memory>

/* mtkcam standard */
#include "mtkcam-interfaces/utils/std/StlUtils.h"  // NSCam::vectorFastResize
// systrace header
// #include <mtkcam-interfaces/utils/std/Trace.h>

/***********************************************************
 * Define macros
 **********************************************************/
/* android property */

#define PROP_FLASH_BIN_EN "vendor.flash_bin_en"
#define PROP_FLASH_PF_BMP_EN "vendor.flash_pf_bmp_en"
#define PROP_FLASH_MF_BMP_EN "vendor.flash_mf_bmp_en"

#define PROP_FLASH_CALIBRATION_DUMP_AAO "vendor.flash_calibration_dump_aao"

#define PROP_FLASH_MF_ON "vendor.flash_mf_on"
#define PROP_FLASH_MF_DUTY "vendor.flash_mf_duty"
#define PROP_FLASH_MF_DUTYLT "vendor.flash_mf_dutylt"

#define PROP_FLASH_MF_EXP "vendor.flash_mf_exp"
#define PROP_FLASH_MF_ISO "vendor.flash_mf_iso"
#define PROP_FLASH_MF_AFE "vendor.flash_mf_afe"
#define PROP_FLASH_MF_ISP "vendor.flash_mf_isp"

#define PROP_FLASH_MF_SE_EXP "vendor.flash_mf_se_exp"
#define PROP_FLASH_MF_SE_ISO "vendor.flash_mf_se_iso"
#define PROP_FLASH_MF_NE_EXP "vendor.flash_mf_ne_exp"
#define PROP_FLASH_MF_NE_ISO "vendor.flash_mf_ne_iso"
#define PROP_FLASH_MF_LE_EXP "vendor.flash_mf_le_exp"
#define PROP_FLASH_MF_LE_ISO "vendor.flash_mf_le_iso"

#define PROP_FLASH_USE_STROBE_PLINE "vendor.flash_use_strobe_pline"

#define PROP_FLASH_PF_FOLLOW_PLINE "vendor.flash_pf_follow_pline"
#define PROP_FLASH_PF_AFE_MAX "vendor.flash_pf_afe_max"

#define PROP_FLASH_2 "vendor.hal3a.taskmgr.flash" /* new flow */

#define PROP_FLASH_ALGO_FACE_MODE \
  "vendor.debug.face_flash_algo_mode" /* face flash algorithm mode */
#define PROP_FLASH_SPEED_UP_EV "vendor.debug.flash_ev"

#define PROP_FLASH_SE_EN "vendor.flash_aao_se_en"
#define PROP_FLASH_MAX_EXP "vendor.flash_max_exp"
#define PROP_FLASH_LE_MAX_EXP "vendor.flash_le_max_exp"

/* file path */
#define FLASH_DATA_PATH "/data/vendor/flash/flashdata"
#define FLASH_BMP_DATA_PATH "/data/vendor/flash/flashdata/bmp"

#define FLASH_AAO_DATA_PATH "/data/vendor/flash/flashdata/aao"
#define FLASH_AAO_MEAN_DATA_PATH \
  "/data/vendor/flash/flashdata/aao/mf_rgb_mean.txt"

#define FLASH_FILE_COUNT_PATH "/data/vendor/flash/flash_file_cnt.txt"

#define FLASH_AE_CAPTURE_PLINE_PATH "/data/vendor/flash/ae_capture_pline.txt"
#define FLASH_AE_STROBE_PLINE_PATH "/data/vendor/flash/ae_strobe_pline.txt"
#define FLASH_FLASH_ALGO_CAPTURE_PLINE_PATH \
  "/data/vendor/flash/flash_algo_capture_pline.txt"

/* flash internal state */
#define FLASH_PF_STATE_START 0
#define FLASH_PF_STATE_COOLING 1
#define FLASH_PF_STATE_RUN 2
#define FLASH_PF_STATE_END 3

/* aao resize */
#define FLASH_AAO_Y_DIGITAL_ZOOM_WIDTH 0
#define FLASH_AAO_Y_DIGITAL_ZOOM_HEIGHT 0
#define FLASH_AAO_Y_BITNUM 10
#define FLASH_AAO_Y_NORMALIZE_FACTOR 1

#define PLINE_mAfeGainBase 1024.0
#define PLINE_mIspGainBase 1024.0

#define kFlashStaDataSize 768
#define FLASH_DRV_OFFSET 3600
#define FLASH_DRV_CURRENT 0
#define FLASH_DRV_SLOPE 1

#if 0
static const ae_pline_anchor_table AIFlash_anchor_table = {
  10,
  {
    { 10000000,    187000,   1000,   1000, {}},
    { 10000000,  10000000,   4000,   1000, {}},
    { 20000000,  10000000,   4000,   4000, {}},
    { 20000000,  20000000,   9000,   4000, {}},
    { 30000000,  20000000,   9000,   9000, {}},
    { 30000000,  30000000,  12000,   9000, {}},
    { 90000000,  30000000,  12000,  12000, {}},
    { 90000000,  90000000,  25000,  12000, {}},
    {160000000,  90000000,  25000,  25000, {}},
    {160000000, 160000000, 128000,  25000, {}},
  }
};
#endif
/*
 * The size of flash debug tag is defined in
 * custom/[PLATFORM]/hal/inc/debug_exif/aaa/dbg_flash_param.h
 *
 * #define FLASH_TAG_NUM (FL_T_NUM + 1600)
 *  FL_T_NUM: currently is 32
 *  1600: for algo use only
 *
 * Each tag is defined by (uint32_t key, uint32_t value).
 * So the size is (32 + 1600) * 4 = 6528 (Bytes)
 *
 * The ALG_TAG_SIZE must be less than (1600 * 4)
 */
// #define ALG_TAG_SIZE 6344

/***********************************************************
 * Flash management
 **********************************************************/
int FlashMgrM::mSpMode = e_SpModeNormal;

FlashMgrM::FlashMgrM(int sensorIdx)
    : mSensorDev(0),
      mSensorIdx(sensorIdx),
      mFacingSensor(0),
      mPfFrameCount(0),
      mPfPolicy(0),
      mDebugSceneCnt(0),
      mPropFlashMfOn(-1),
      mPropFlashMfDuty(-1),
      mPropFlashMfDutyLt(-1),
      mMainFlashAAOCnt(0),
      mCalibrationAAOCnt(0),
      mFaceNumber(0),
      mWidth(4000),
      mHeight(3000),
      mIsLowRef(0),
      m_i4EngPreflash(0),
      m_i4EngMainflash(0),
      m_IsMvHDREnable(0),
      mDutyNum(1),
      mDutyNumLT(1),
      mIspGainBase(1024),
      mAfeGainBase(1024),
      mLinearOutputEn(0),
      m_i4Panel_rgb(0),
      mSubFlashCustomization(0),
      mDevMaxGain(8192),
      mDevMiniIso(100),
      mAAOYWidth(120),
      mAAOYHeight(90),
      mAAOYResizeWidth(24),
      mAAOYResizeHeight(18),
      mLVValue(0),
      mStrobeBVTrigger(0),
      mStrobeBVTriggerThreshold(0),
      mFlashOnExp(0),
      mFlashOnAfe(0),
      mFlashOnIsp(0),
      mIsoBase(0),
      mFlashOffExp(0),
      mFlashOffAfe(0),
      mFlashOffIsp(0),
      mFlashOffIsoBase(0),
      mFlashAwbWeight(0),
      mAiFlashDuty(-1),
      mAiFlashAwbWeight(0),
      mResetFlashAwb(0),
      mDumpFlashDuty(-1),
      mDumpFlashAwbWeight(0),
      mSensorMode(0),
      mSensorLineLength(0),
      mSensorLineTime(0),
      mSensorFineIntegLine(0),
      mSensorPixelClk(0),
      mSensorFno(1.8),
      mPreFlash(0) {
  /* set debug */
  // setDebug();

  /* clear data structure */
  memset(&mCapInfo, 0, sizeof(FlashCapInfo));
  memset(&mCapRep, 0, sizeof(FlashCapRep));
  memset(&mAlgoExpPara, '\0', sizeof(FlashAlgExpPara));
  memset(&mAlgoAAOHistogram, 0, sizeof(FlashAlgAAOHistogram));
  memset(mFlashStateStack, 0, sizeof(mFlashStateStack));
  // memset(&m_strTorchAEOutput, 0, sizeof(strAEOutput));
  memset(&m_strEtGainNormal, 0, sizeof(strEvSetting));
  memset(&m_strEtGainTorchAE, 0, sizeof(strEvSetting));
  memset(&m_strEtGainMainFlash, 0, sizeof(strEvSetting));
  memset(&mConvertedFacesPos, 0, sizeof(mConvertedFacesPos));
  for (int i = 0; i < FLASH_FACE_MAX_NUM; i++)
    memset(&mFaceInfo[i], 0, sizeof(FaceInformation));
  memset(&mDriverInfo, 0, sizeof(flash_driver_info));
  memset(&mSensorInfo, 0, sizeof(flash_sensor_info));
  memset(&mDriverSetting, -1, sizeof(flash_driver_setting));
  mDriverSetting.hardwareChannelEn = 0;
  memset(&mExeRep, -1, sizeof(flash_exe_rep));
  memset(&mAeSetting, 0, sizeof(flash_ae_setting));
  memset(&mSensorSetting, 0, sizeof(flash_sensor_setting));
  memset(&mMdlaInfo, 0, sizeof(flash_mdla_info));
  memset(&mCaliInfo, 0, sizeof(flash_cali_info));
  memset(&mAwbSetting, 0, sizeof(flash_awb_setting));

  memset(&mCapAEPlineTable, 0, sizeof(strAETable));
  memset(&m_rCurrentPreviewPlineTable, 0, sizeof(ae_pline_anchor_table));
  memset(&mPreFlashSpeedUpParam, 0, sizeof(PreFlashSpeedUpParameter));
  memset(&mSpeedUpDumpInfo, 0, sizeof(PreFlashSpeedUpDumpInfo));

  memset(&mPreFlashOnGain, 0, sizeof(flash_awb_gain_t));
  memset(&mPreFlashOffGain, 0, sizeof(flash_awb_gain_t));

  memset(&mDumpPreFlashOnGain, 0, sizeof(flash_awb_gain_t));
  memset(&mDumpPreFlashOffGain, 0, sizeof(flash_awb_gain_t));
  memset(&mDumpResultFlashGain, 0, sizeof(flash_awb_gain_t));

  memset(&m_util_list, 0, sizeof(flash_util_ptr));

  /* update flash capture info */
  mCapInfo.digRatio = 1;
  mCapInfo.inCharge = 1;
}

FlashMgrM::~FlashMgrM() {
}

#define MY_INST INST_T<FlashMgrM>
static std::array<MY_INST, FLASH_SENSOR_IDX_MAX> gMultiton;

FlashMgrM* FlashMgrM::getInstance(int sensorIdx) {
  if (sensorIdx >= FLASH_SENSOR_IDX_MAX || sensorIdx < 0) {
//    logE("[%s] Unsupport sensor Index: %d -> %d\n", __FUNCTION__,
//                sensorIdx, FLASH_SENSOR_IDX_MAX - 1);
    sensorIdx = FLASH_SENSOR_IDX_MAX - 1;
  }

  MY_INST& rSingleton = gMultiton[sensorIdx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<FlashMgrM>(sensorIdx);
  });

  return rSingleton.instance.get();
}

int FlashMgrM::Init(const flash_init_info& info) {
  setFlashDriverCapability(info.driverCap);
  mLinearOutputEn = info.awbLinearOutputEn;
  mSensorDev = info.sensorDev;
  mFacingSensor = info.sensorFacing;
  m_util_list = info.funcPtr;

  logD("sensorIdx(%d) facingSensor(%d).", mSensorIdx, mFacingSensor);
  init(info.db_path);
  return 0;
}

int FlashMgrM::Uninit() {
  FlashAlgoAdapter::getInstance(mSensorIdx)->unInit();
  uninit();
  return 0;
}

int FlashMgrM::Start(const flash_start_info& info) {
  mAAOYWidth = info.aaoYWidth;
  mAAOYHeight = info.aaoYHeight;

  if (mAAOYWidth == 120 && mAAOYHeight == 90) {
    mAAOYResizeWidth = 24;
    mAAOYResizeHeight = 18;
  } else if (mAAOYWidth == 128 && mAAOYHeight == 96) {
    mAAOYResizeWidth = 32;
    mAAOYResizeHeight = 24;
  }

  start();
  return 0;
}

int FlashMgrM::Stop() {
  stop();
  return 0;
}

int FlashMgrM::Config(const flash_config_info& info) {
  mWidth = info.tgWidth;
  mHeight = info.tgHeight;
  mSensorMode = info.sensorMode;
  mSensorLineLength = info.sensorLineLength;
  mSensorLineTime = info.sensorLineTime;
  mSensorFineIntegLine = info.sensorFineIntegLine;
  mSensorPixelClk = info.sensorPixelClk;
  mSensorFno = info.sensorFno;
  mConfigInfo = info;
  mSubFlashCustomization = info.subFlashCustomization;
  setTuningMapInfo(info.tuningMapInfo);
  getPreFlashSpeedUpParameter(mPreFlashSpeedUpParam);
  return 0;
}

int FlashMgrM::LightWeightReConfig(const flash_config_info& info) {
  mWidth = info.tgWidth;
  mHeight = info.tgHeight;
  mSensorMode = info.sensorMode;
  mSensorLineLength = info.sensorLineLength;
  mSensorLineTime = info.sensorLineTime;
  mSensorFineIntegLine = info.sensorFineIntegLine;
  mSensorPixelClk = info.sensorPixelClk;
  mSensorFno = info.sensorFno;
  mConfigInfo = info;
  setTuningMapInfo(info.tuningMapInfo);
  return 0;
}

int FlashMgrM::SetParam(const flash_input_info& info) {
  // clearOutput();
  setFlashDriverInfo(info.driverInfo);
  // setSensorInfo(info.sensorInfo);
  setLVValue(info.aeUpdateInfo.i4AOECompLVvalue);
  if (info.capInfo.manualSensitivity != 0) {
    setManualSensitivity(info.capInfo.manualSensitivity);
    setManualExposureTime(-1);
  } else {
    setManualSensitivity(-1);
    setManualExposureTime(-1);
  }

  setDigZoom(info.capInfo.digRatio);
  setEvComp(info.capInfo.evIndex, info.capInfo.evStep);
  setMultiCapture(info.capInfo.isBurst);

  if (info.driverInfo.isOn)
    setFDInfo(info.capInfo.fdInfo);
  // cctToRgb(info.capInfo.awbCCT);
  // setInCharge(info.capInfo.inCharge);

  mDevMaxGain = info.aeUpdateInfo.u4Device_max_gain;
  mDevMiniIso = info.aeUpdateInfo.u4Device_mini_iso;
  m_rCurrentPreviewPlineTable = info.aeUpdateInfo.rPrvAEPlineTable;
  mAEStable = info.aeUpdateInfo.i4DeltaBV;
  mDeltaBV = info.aeUpdateInfo.bAEStable;

  setTuningMapInfo(info.tuningMapInfo);
  return 0;
}

int FlashMgrM::DoPreCalc(const flash_calc_info& info) {
  int exp = info.algoPara.exp;
  int afe = info.algoPara.afe;
  int isp = info.algoPara.isp;
  int iso = 0;

  mIsoBase = info.iso_base;
  gainToIso(afe, isp, &iso);

  if (info.isMainFlash) {
    mAeSetting.updateCaptureParams = 1;
    if (!isExpTableValid(mAeSetting.expTable)) {
      mAeSetting.expTable.cnt = 3;
      setAeExpSetting(&mAeSetting.expTable.table[AE_EXP_MODE_SE_T],
                      exp, iso, mIsoBase, AE_EXP_MODE_SE_T);
      setAeExpSetting(&mAeSetting.expTable.table[AE_EXP_MODE_NE_T],
                      exp, iso, mIsoBase, AE_EXP_MODE_NE_T);
      setAeExpSetting(&mAeSetting.expTable.table[AE_EXP_MODE_LE_T],
                      exp, iso, mIsoBase, AE_EXP_MODE_LE_T);
    }
  }

  if (info.isSlowSyncMainFlash) {
    mAeSetting.updateCaptureParams = 1;
    if (!isExpTableValid(mAeSetting.slowSyncExpTable)) {
      mAeSetting.slowSyncExpTable.cnt = 3;
      setAeExpSetting(&mAeSetting.slowSyncExpTable.table[AE_EXP_MODE_SE_T],
                      exp, iso, mIsoBase, AE_EXP_MODE_SE_T);
      setAeExpSetting(&mAeSetting.slowSyncExpTable.table[AE_EXP_MODE_NE_T],
                      exp, iso, mIsoBase, AE_EXP_MODE_NE_T);
      setAeExpSetting(&mAeSetting.slowSyncExpTable.table[AE_EXP_MODE_LE_T],
                      exp, iso, mIsoBase, AE_EXP_MODE_LE_T);
    }
    memcpy(&mAeSetting.expTable, &mAeSetting.slowSyncExpTable,
           sizeof(ae_exposure_setting_table));
  }

  if (info.isAiMainFlash) {
    mAeSetting.updateCaptureParams = 1;
    if (!isExpTableValid(mAeSetting.aiFlashExpTable)) {
      mAeSetting.aiFlashExpTable.cnt = 3;
      setAeExpSetting(&mAeSetting.aiFlashExpTable.table[AE_EXP_MODE_SE_T],
                      exp, iso, mIsoBase, AE_EXP_MODE_SE_T);
      setAeExpSetting(&mAeSetting.aiFlashExpTable.table[AE_EXP_MODE_NE_T],
                      exp, iso, mIsoBase, AE_EXP_MODE_NE_T);
      setAeExpSetting(&mAeSetting.aiFlashExpTable.table[AE_EXP_MODE_LE_T],
                      exp, iso, mIsoBase, AE_EXP_MODE_LE_T);
    }
    memcpy(&mAeSetting.expTable, &mAeSetting.aiFlashExpTable,
           sizeof(ae_exposure_setting_table));
  }
  return 0;
}

int FlashMgrM::DoCalc(const flash_calc_info& info) {
  flash_exe_para in;
  in.db_path = info.db_path;

  mAeSetting.flash_bv_trigger = (info.bvValue_x10 < mStrobeBVTriggerThreshold);
  logD("bvtrigger (%d/%d)", info.bvValue_x10, mStrobeBVTriggerThreshold);
  setBVTrigger(mAeSetting.flash_bv_trigger);

  if (info.isVideoMode)
    return 0;

  PreFlashSpeedUpInput input;
  PreFlashSpeedUpOutput output;
  input.flash_enable = info.isFlashOn;
  input.distance_cm = (info.diopters != 0)? 100.0 / (info.diopters): 5000;
  input.current_ev = info.currentEV_x1000 / 1000.0;
  input.real_lv_x10 = info.realLV_x10;
  input.request_id = info.request_id;
  input.param = mPreFlashSpeedUpParam;
  output.speedup_ev = mAeSetting.preflashSpeedUpEV_x1000 / 1000;
  calculatePreFlashSpeedUpEv(input, output);
  mAeSetting.preflashSpeedUpEV_x1000 =
    static_cast<int32_t>(output.speedup_ev * 1000);

  /** Calculate padding exposure time and line **/
  uint64_t padding_exposure_time = 45000000;  // unit: nano second
  if (mSensorFineIntegLine > 0) {
    mAeSetting.padding_sensor_line =
      1000 * padding_exposure_time / mSensorLineTime;
  } else {
    mAeSetting.padding_sensor_line =
      padding_exposure_time / mSensorLineTime;
  }
  mAeSetting.padding_sensor_exp = padding_exposure_time;
  logD("padding ae setting (%u/%llu/%u/%u)",
    mAeSetting.padding_sensor_line,
    mAeSetting.padding_sensor_exp,
    mSensorLineTime,
    mSensorFineIntegLine);

  if (info.dumpMainFlashAaoEn) {
    dumpMainFlashAAO(info.exePara.staBuf);
  }

  memcpy(&mAwbSetting.debug_info, &info.exePara.debug_info,
         sizeof(int32_t) * 39);

  switch (info.mainFlashType) {
    case kMainFlash: {
      if (isFlashAWBv2Enabled(mFacingSensor)) {
        calculateFlashAwb();
        mAwbSetting.debug_info[0] = 0;
      }
      return 0;
    } break;
    case kMainFlashEnd: {
      setIsFlashOnCapture(0);
      mAeSetting.updateCaptureParams = 0;
      if (isFlashAWBv2Enabled(mFacingSensor)) {
        calculateFlashAwb();
        mResetFlashAwb = 1;
        mAwbSetting.debug_info[0] = 0;
      }
      return 0;
    } break;
    case kAiMainFlash: {
      mDriverSetting.duty = mAiFlashSetting.duty;
      mDriverSetting.dutyLt = mAiFlashSetting.dutyLt;
      mIsAiFlashOn = 1;
      if (isFlashAWBv2Enabled(mFacingSensor)) {
        calculateAiFlashAwb();
        mAwbSetting.debug_info[0] = 0;
      }
      return 0;
    } break;
    case kAiMainFlashEnd: {
      mIsAiFlashOn = 0;
      setIsFlashOnCapture(0);
      mAeSetting.updateCaptureParams = 0;
      if (isFlashAWBv2Enabled(mFacingSensor)) {
        calculateAiFlashAwb();
        mResetFlashAwb = 1;
       mAwbSetting.debug_info[0] = 0;
      }
      return 0;
    } break;
    case kMainFlashDefault:
      break;
    default:
      logD("Unsupport cmd(%d)", info.mainFlashType);
  }

  if (mResetFlashAwb) {
    resetFlashAwb();
  }

  if (info.isFlashOn == kPreflashOn) {
    logI("flash on exp/afe/isp(%d/%d/%d) gain(%d,%d,%d) lv(%d) cct(%d)",
         info.algoPara.exp, info.algoPara.afe, info.algoPara.isp,
         info.exePara.PreferencePrvAWBGain.i4R,
         info.exePara.PreferencePrvAWBGain.i4G,
         info.exePara.PreferencePrvAWBGain.i4B,
         info.exePara.lv, info.exePara.i4AWBCCT);
    mFlashOnExp = info.algoPara.exp;
    if (info.algoPara.afe < mAfeGainBase)
      mFlashOnAfe = mAfeGainBase;
    else
      mFlashOnAfe = info.algoPara.afe;
    if (info.algoPara.isp < mIspGainBase)
      mFlashOnIsp = mIspGainBase;
    else
      mFlashOnIsp = info.algoPara.isp;
    mIsoBase = info.iso_base;
    allocFlashOnAAOBuffer();
    setFlashOnAAOBuffer(info.exePara.staBuf);

    mPreFlashOnGain.i4R = info.exePara.PreferencePrvAWBGain.i4R;
    mPreFlashOnGain.i4G = info.exePara.PreferencePrvAWBGain.i4G;
    mPreFlashOnGain.i4B = info.exePara.PreferencePrvAWBGain.i4B;

    mAwbSetting.debug_info[0] = 0;
  } else if (info.isFlashOn == kPreflashChangeToOff) {
    logI("flash off exp/afe/isp(%d/%d/%d) gain(%d,%d,%d) lv(%d) cct(%d)",
         info.algoPara.exp, info.algoPara.afe, info.algoPara.isp,
         info.exePara.PreferencePrvAWBGain.i4R,
         info.exePara.PreferencePrvAWBGain.i4G,
         info.exePara.PreferencePrvAWBGain.i4B,
         info.exePara.lv, info.exePara.i4AWBCCT);

    mFlashOffExp = info.algoPara.exp;
    if (info.algoPara.afe < mAfeGainBase)
      mFlashOffAfe = mAfeGainBase;
    else
      mFlashOffAfe = info.algoPara.afe;
    if (info.algoPara.isp < mIspGainBase)
      mFlashOffIsp = mIspGainBase;
    else
      mFlashOffIsp = info.algoPara.isp;
    mFlashOffIsoBase = info.iso_base;

    mPreFlashOffGain.i4R = info.exePara.PreferencePrvAWBGain.i4R;
    mPreFlashOffGain.i4G = info.exePara.PreferencePrvAWBGain.i4G;
    mPreFlashOffGain.i4B = info.exePara.PreferencePrvAWBGain.i4B;

    mAwbSetting.debug_info[0] = 0;
  } else if (mFlashOnExp != 0 && mFlashOnAfe != 0 && mFlashOnIsp != 0) {
    memcpy(&in, &info.exePara, sizeof(flash_exe_para));

    setAlgoExpPara(mFlashOffExp, mFlashOffAfe, mFlashOffIsp,
                   info.isFlashOn);

    mMdlaInfo.pv_exp = mFlashOffExp;
    mMdlaInfo.pv_afe = mFlashOffAfe;
    mMdlaInfo.pv_isp = mFlashOffIsp;

    doPfOneFrame(&in, &mExeRep);

    in.staBuf = reinterpret_cast<void *>(getFlashOnAAOBuffer());
    setAlgoExpPara(mFlashOnExp, mFlashOnAfe, mFlashOnIsp, 1);
    doPfOneFrame(&in, &mExeRep);
    endPrecapture();

    mFlashOnExp = 0;
    mFlashOnAfe = 0;
    mFlashOnIsp = 0;

    freeFlashOnAAOBuffer();
  }

  mPreFlash = info.pre_flash;

  if (info.flash_full_cali_en || info.flash_fast_cali_en) {
    memcpy(&in, &info.exePara, sizeof(flash_exe_para));
    int calibrationDumpAao = 0;
    calibrationDumpAao = PROPERTY_GET(PROP_FLASH_CALIBRATION_DUMP_AAO, 0);
    if (calibrationDumpAao == 1) {
      int ret = 0;
      ret = createDir(FLASH_DATA_PATH);
      if (ret != 0) {
        logE("create dir (%s) failed: %s", FLASH_DATA_PATH, strerror(errno));
      }
      ret = createDir(FLASH_AAO_DATA_PATH);
      if (ret != 0) {
        logE("create dir (%s) failed: %s",
             FLASH_AAO_DATA_PATH, strerror(errno));
      }
      mCalibrationAAOCnt = mCalibrationAAOCnt + 1;
      char aeFileName[256];
      char awbFileName[256];
      ret = snprintf(aeFileName, sizeof(aeFileName),
                     "%s/calibration_%d_ae.bmp",
               FLASH_AAO_DATA_PATH, mCalibrationAAOCnt);
      if (ret < 0) {
        logE("snprintf failed error(%s).", strerror(errno));
      }
      ret = snprintf(awbFileName, sizeof(awbFileName),
                     "%s/calibration_%d_awb.bmp",
               FLASH_AAO_DATA_PATH, mCalibrationAAOCnt);
      if (ret < 0) {
        logE("snprintf failed error(%s).", strerror(errno));
      }
      convertAaSttToYrgbBmp(in.staBuf, in.staX, in.staY,
                            aeFileName, awbFileName, mLinearOutputEn);
      logI("mCalibrationAAOCnt(%d).", mCalibrationAAOCnt);
    }
    if (info.flash_full_cali_en) {
      flashFullCalibration(&in, &mExeRep);
    } else if (info.flash_fast_cali_en) {
      flashFastCalibration(&in, &mExeRep);
    }
  }

  return 0;
}

int FlashMgrM::GetResult(std::vector<uint8_t>* const output) {
  NSCam::vectorFastResize<uint8_t>(sizeof(flash_output_info), *output);
  auto p = reinterpret_cast<flash_output_info*>(output->data());
  memcpy(&(p->exeRep), &mExeRep, sizeof(flash_exe_rep));
  memcpy(&(p->driverSetting), &mDriverSetting, sizeof(flash_driver_setting));
  memcpy(&(p->aiFlashDriverSetting), &mAiFlashSetting,
         sizeof(flash_driver_setting));
  memcpy(&(p->aeSetting), &mAeSetting, sizeof(flash_ae_setting));
  memcpy(&(p->sensorSetting), &mSensorSetting, sizeof(flash_sensor_setting));
  memcpy(&(p->mdla_info), &mMdlaInfo, sizeof(flash_mdla_info));
  memcpy(&(p->tgSetting), &mTgSetting, sizeof(flash_tg_setting));
  memcpy(&(p->dutySetting), &mDutySetting, sizeof(mDutySetting));
  p->capRep.isMainFlash = isFlashOnCapture();
  p->capRep.panelRgb = getPanelRgb();
  p->capRep.inCharge = getInCharge();
  getDebugInfo(&p->exif_debug_info);
  memcpy(&(p->caliInfo), &mCaliInfo, sizeof(flash_cali_info));
  memcpy(&(p->awbSetting), &mAwbSetting, sizeof(flash_awb_setting));
  p->capRep.flashAlgoVersion = getFlashAlgoVersion();
  logD("[%s] needUpdatePvAe:%d needUpdateCapAe:%d "
       "(exp/afe/isp)(%llu/%d/%d) "
       "flashDuty:%d flashAwbweight:%d "
       "caliFlashEn:%d "
       "flashCaliState:%d flashCaliResult:%d "
       "needUpdateCapAwb:%d flashAwbGain(%d/%d/%d)",
     __FUNCTION__,
    p->aeSetting.updatePreviewParams,
    p->aeSetting.updateCaptureParams,
    p->aeSetting.expTable.table[AE_EXP_MODE_NE_T].exposure_ns,
    p->aeSetting.expTable.table[AE_EXP_MODE_NE_T].afe_gain,
    p->aeSetting.expTable.table[AE_EXP_MODE_NE_T].isp_gain,
    p->exeRep.nextDuty,
    p->exeRep.flashAwbWeight,
    p->caliInfo.cali_flash_en,
    p->caliInfo.flash_cali_state,
    p->caliInfo.flash_cali_result,
    p->awbSetting.updateCaptureParams,
    p->awbSetting.flash_awb_gain.i4R,
    p->awbSetting.flash_awb_gain.i4G,
    p->awbSetting.flash_awb_gain.i4B);

  return 0;
}

/***********************************************************
 * Flash life cycle
 **********************************************************/
int FlashMgrM::init(const char *db_Path) {
  logI("init().");

  FlashAlgoAdapter::getInstance(mSensorIdx)->init(m_util_list, db_Path);
  FlashPlatformAdapter::getInstance(mSensorIdx)->init(m_util_list);

  setUtilPtr(m_util_list);

  // init_procedure:
  mSpMode = e_SpModeNormal;
  mPfFrameCount = 0;
  mFaceNumber = 0;

  /* update capture result */
  mCapRep.isMainFlash = 0;
  mCapRep.pfApplyFrm = 0;
  mCapRep.pfState = FLASH_PF_STATE_START;

  int flashType = 0;

  if (cust_isDualFlashSupport(mFacingSensor))
    flashType = FLASH_DUAL;
  else
    flashType = FLASH_SINGLE;

  FlashAlgoAdapter::getInstance(mSensorIdx)->setFlashType(flashType);
  FlashCustomAdapter::getInstance(mSensorIdx)->init(&mDriverCap, mSensorDev,
                                                    mFacingSensor);

  mDutyNum = FlashCustomAdapter::getInstance(mSensorIdx)->getDutyNum();
  mDutyNumLT = FlashCustomAdapter::getInstance(mSensorIdx)->getDutyNumLt();

  mIspGainBase = FlashPlatformAdapter::getIspGainBase();
  mAfeGainBase = FlashPlatformAdapter::getAfeGainBase();

  return 0;
}

int FlashMgrM::uninit() {
  mAeSetting.updateCaptureParams = 0;
  mAwbSetting.updateCaptureParams = 0;
  logD("uninit(): sensorIdx(%d).", mSensorIdx);
  return 0;
}

int FlashMgrM::start() {
  mCapInfo.hasHw = mDriverCap.hasHw;
  mCapInfo.hasPanelFlash = mSubFlashCustomization;
  mCapInfo.useFlashFlow = mCapInfo.hasHw || mCapInfo.hasPanelFlash;

  return 0;
}

int FlashMgrM::stop() {
  return 0;
}

/***********************************************************
 * Flash attributes from API
 **********************************************************/
int FlashMgrM::setDigZoom(int digx100) {
  mCapInfo.digRatio = digx100 / 100.0;
  logD("setDigZoom(): digRatio(%f).", mCapInfo.digRatio);
  return 0;
}

int FlashMgrM::setEvComp(int index, float evStep) {
  mCapInfo.evComp = index * evStep;
  logD("setEvComp(): evComp(%f).", mCapInfo.evComp);
  return 0;
}

int FlashMgrM::setManualExposureTime(int64_t i8ExposureTime) {
  if (i8ExposureTime == -1)
    mCapInfo.manualExposureTime = -1;
  else
    mCapInfo.manualExposureTime = i8ExposureTime / 1000;
  logD("setManualExposureTime(): manualExp(%d).", mCapInfo.manualExposureTime);
  return 0;
}

int FlashMgrM::setManualSensitivity(int32_t i4Sensitivity) {
  mCapInfo.manualSensitivity = i4Sensitivity;
  logD("setManualSensitivity(): ISO(%d)", mCapInfo.manualSensitivity);
  return 0;
}

int FlashMgrM::setTuningMapInfo(const flash_tuning_map_info& tuning_info) {
  flash_ParamMapKey info = {0};
  FlashAEEngLevel engLevel = {0}, engLevelLt = {0};

  info.db_ProjectIDFlash = tuning_info.project;
  info.db_ActionIDFlash = tuning_info.action;
  info.db_SensorIDFlash = tuning_info.sensorDrvId;
  info.db_SensorModeIDFlash = tuning_info.sensorMode;
  info.db_CustomIDFlash = tuning_info.custom_00;
  info.db_AppIDFlash = tuning_info.app;
  info.db_CameraModuleIDFlash = tuning_info.camera_module;
  if (mFacingSensor == 0) {
    if (mDriverCap.partId == 1) {
      info.db_FlashDeviceIDFlash =
          FLASH_TYPE_REAR_CT_0_PART_0;
    } else {
      info.db_FlashDeviceIDFlash =
          FLASH_TYPE_REAR_CT_0_PART_1;
    }
  } else {
    if (mDriverCap.partId == 1) {
      info.db_FlashDeviceIDFlash =
          FLASH_TYPE_FRONT_CT_0_PART_0;
    } else {
      info.db_FlashDeviceIDFlash =
          FLASH_TYPE_FRONT_CT_0_PART_1;
    }
  }
  if (memcmp(&mMapInfo, &info, sizeof(struct flash_ParamMapKey)) != 0) {
    mMapInfo = info;

    FlashAlgoAdapter::getInstance(mSensorIdx)->setMappingInfo(&info);
    FlashAlgoAdapter::getInstance(mSensorIdx)->getFlashAEEngLevel(&engLevel,
                                                                  &engLevelLt);
    FlashAlgoAdapter::getInstance(mSensorIdx)->
      getFlashFlowTuning(&mStrobeBVTriggerThreshold);
    FlashCustomAdapter:: getInstance(mSensorIdx)->setEngLevel(&engLevel,
                                                              &engLevelLt);

    mDutySetting[FLASH_SCENARIO_VIDEO_TORCH].duty = engLevel.torchDuty;
    mDutySetting[FLASH_SCENARIO_AF_LAMP].duty = engLevel.afDuty;
    mDutySetting[FLASH_SCENARIO_PRE_FLASH].duty = engLevel.pfDuty;
    mDutySetting[FLASH_SCENARIO_LOW_POWER].duty = engLevel.pfDutyL;
    mDutySetting[FLASH_SCENARIO_MAIN_FLASH_MAX].duty = engLevel.mfDutyMax;
    mDutySetting[FLASH_SCENARIO_VIDEO_TORCH].dutyLt = engLevelLt.torchDuty;
    mDutySetting[FLASH_SCENARIO_AF_LAMP].dutyLt = engLevelLt.afDuty;
    mDutySetting[FLASH_SCENARIO_PRE_FLASH].dutyLt = engLevelLt.pfDuty;
    mDutySetting[FLASH_SCENARIO_LOW_POWER].dutyLt = engLevelLt.pfDutyL;
    mDutySetting[FLASH_SCENARIO_MAIN_FLASH_MAX].dutyLt = engLevelLt.mfDutyMax;
  }

  return 0;
}

int FlashMgrM::getFlashAlgoVersion() {
  logD("getFlashAlgoVersion(): version(%d)", mCapRep.flashAlgoVersion);
  return mCapRep.flashAlgoVersion;
}

int FlashMgrM::setMultiCapture(int multiCapture) {
  mCapInfo.isBurst = multiCapture;
  logD("setMultiCapture(): (%d).", mCapInfo.isBurst);
  return 0;
}

int FlashMgrM::setInCharge(int inCharge) {
  mCapInfo.inCharge = inCharge;
  logI("setInCharge(): sensorIdx(%d), inCharge(%d).", mSensorIdx,
       mCapInfo.inCharge);
  return 0;
}

int FlashMgrM::getInCharge() {
  return mCapInfo.inCharge;
}

int FlashMgrM::isAvailable() {
  int isAvailable = mCapInfo.inCharge && mCapInfo.useFlashFlow;
  logD("isAvailable(): sensorIdx(%d), isAvailable(%d).", mSensorIdx,
       isAvailable);
  return isAvailable;
}

int FlashMgrM::isFlashOnCapture() {
  if (!isAvailable()) {
    logD("isFlashOnCapture(): sensorIdx(%d) not available.", mSensorIdx);
    return 0;
  }

  logD("isFlashOnCapture(): (%d).", mCapRep.isMainFlash);
  return mCapRep.isMainFlash;
}

int FlashMgrM::setIsFlashOnCapture(int flashOnCapture) {
  if (!isAvailable()) {
    logI("setIsFlashOnCapture(): sensorIdx(%d) not available.", mSensorIdx);
    return -1;
  }

  mCapRep.isMainFlash = flashOnCapture;
  logD("setIsFlashOnCapture(): (%d).", mCapRep.isMainFlash);
  return 0;
}

int FlashMgrM::setFlashDriverCapability(const flash_driver_capability& cap) {
  mDriverCap = cap;
  return 0;
}

int FlashMgrM::setFlashDriverInfo(const flash_driver_info& info) {
  mDriverInfo = info;
  return 0;
}

int FlashMgrM::setSensorInfo(const flash_sensor_info& info) {
  mSensorInfo = info;
  return 0;
}

int FlashMgrM::clearOutput() {
  memset(&mDriverSetting, -1, sizeof(flash_driver_setting));
  mDriverSetting.hardwareChannelEn = 0;
  return 0;
}
#if 0
int FlashMgrM::setAEInfo(AE_UPDATE_INFO_T* pInfo) {
  mDevMaxGain = pInfo->u4Device_max_gain;
  mDevMiniIso = pInfo->u4Device_mini_iso;
  m_rCurrentPreviewPlineTable = pInfo->rPrvAEPlineTable;
  return 0;
}
#endif
int FlashMgrM::setLVValue(int lv) {
  mLVValue = lv;
  return 0;
}

int FlashMgrM::setBVTrigger(int bvTrigger) {
  mStrobeBVTrigger = bvTrigger;
  return 0;
}

void FlashMgrM::addErr(int err) {
  mCapRep.errCnt++;
  mCapRep.err3 = mCapRep.err2;
  mCapRep.err2 = mCapRep.err1;
  mCapRep.err1 = err;

  mCapRep.errTime3 = mCapRep.errTime2;
  mCapRep.errTime2 = mCapRep.errTime1;
  mCapRep.errTime1 = getMs();
}

void FlashMgrM::getFaceInformation(flash_face_metadata* pFaces) {
  int faceIndex;

  /*The position order is left, top, right, bottom.*/
  for (faceIndex = 0; faceIndex < mFaceNumber; faceIndex++) {
    mFaceInfo[faceIndex].x1 = pFaces->faces[faceIndex].rect[0];
    mFaceInfo[faceIndex].y1 = pFaces->faces[faceIndex].rect[1];
    mFaceInfo[faceIndex].x2 = pFaces->faces[faceIndex].rect[2];
    mFaceInfo[faceIndex].y2 = pFaces->faces[faceIndex].rect[3];
    mFaceInfo[faceIndex].weight =
        static_cast<float>((pFaces->faces[faceIndex].rect[2] -
                            pFaces->faces[faceIndex].rect[0]) *
                           (pFaces->faces[faceIndex].rect[3] -
                            pFaces->faces[faceIndex].rect[1]) *
                           100) /
        (mWidth * mHeight);
  }
}

void FlashMgrM::setFaceFlashAlgoInformation(FlashAlgFacePos* pFaceInfo) {
  int faceNumber;
  int faceIndex;

  /*Clamp face number less than 9*/
  faceNumber = mFaceNumber;

  logD("Face Number(%d)", faceNumber);

  if (faceNumber > 9)
    faceNumber = 9;

  pFaceInfo->cnt = faceNumber;

  /*The position order is left, top, right, bottom.*/
  for (faceIndex = 0; faceIndex < mFaceNumber; faceIndex++) {
    mFaceInfo[faceIndex].x1 =
        (mFaceInfo[faceIndex].x1 * mAAOYResizeWidth + (mWidth >> 1)) / mWidth;
    mFaceInfo[faceIndex].y1 =
        (mFaceInfo[faceIndex].y1 * mAAOYResizeHeight + (mHeight >> 1))
        / mHeight;
    mFaceInfo[faceIndex].x2 =
        (mFaceInfo[faceIndex].x2 * mAAOYResizeWidth + (mWidth >> 1)) / mWidth;
    mFaceInfo[faceIndex].y2 =
        (mFaceInfo[faceIndex].y2 * mAAOYResizeHeight + (mHeight >> 1))
        / mHeight;

    /*For avoiding converted coordinate overpass boundary*/
    if (mFaceInfo[faceIndex].x1 < 0)
      mFaceInfo[faceIndex].x1 = 0;
    if (mFaceInfo[faceIndex].y1 < 0)
      mFaceInfo[faceIndex].y1 = 0;
    if (mFaceInfo[faceIndex].x2 > mAAOYResizeWidth)
      mFaceInfo[faceIndex].x2 = mAAOYResizeWidth;
    if (mFaceInfo[faceIndex].y2 > mAAOYResizeHeight)
      mFaceInfo[faceIndex].y2 = mAAOYResizeHeight;

    logD(
        "The converted face information (Oringal and unsorted data) ==> "
        "Face[%d], Position(Left, Top, Right, Bottom) = (%d, %d, %d, %d), "
        "Weighting = %f",
        faceIndex + 1, mFaceInfo[faceIndex].x1, mFaceInfo[faceIndex].y1,
        mFaceInfo[faceIndex].x2, mFaceInfo[faceIndex].y2,
        mFaceInfo[faceIndex].weight);
  }

  /*Sort faces information based on weighting*/
  faceInfoSort();

  /*Assign sorted information to algo struct*/
  for (faceIndex = 0; faceIndex < faceNumber; faceIndex++) {
    pFaceInfo->block[faceIndex].facePosition.x1 = mFaceInfo[faceIndex].x1;
    pFaceInfo->block[faceIndex].facePosition.y1 = mFaceInfo[faceIndex].y1;
    pFaceInfo->block[faceIndex].facePosition.x2 = mFaceInfo[faceIndex].x2;
    pFaceInfo->block[faceIndex].facePosition.y2 = mFaceInfo[faceIndex].y2;
    pFaceInfo->block[faceIndex].weight = mFaceInfo[faceIndex].weight;
    pFaceInfo->block[faceIndex].num = 0;
    pFaceInfo->block[faceIndex].sum = 0;
    pFaceInfo->block[faceIndex].mean = 0;
    pFaceInfo->block[faceIndex].inValid = 0;

    logD(
        "The converted face information (sorted data)==> Face[%d], "
        "Position(Left, Top, Right, Bottom) = (%d, %d, %d, %d), Weighting = %f",
        faceIndex + 1, pFaceInfo->block[faceIndex].facePosition.x1,
        pFaceInfo->block[faceIndex].facePosition.y1,
        pFaceInfo->block[faceIndex].facePosition.x2,
        pFaceInfo->block[faceIndex].facePosition.y2,
        pFaceInfo->block[faceIndex].weight);
  }
}

void FlashMgrM::faceInfoSort() {
  int i, j;
  for (i = 0; i < mFaceNumber; i++) {
    for (j = i + 1; j < mFaceNumber; j++) {
      if (mFaceInfo[i].weight < mFaceInfo[j].weight) {
        FaceInformation temp;
        temp = mFaceInfo[i];
        mFaceInfo[i] = mFaceInfo[j];
        mFaceInfo[j] = temp;
      }
    }
  }
}

void FlashMgrM::coordinateConverter() {
  int faceIndex;

  mConvertedFacesPos[0] = mFaceNumber;
  for (faceIndex = 0; faceIndex < mFaceNumber; faceIndex++) {
    mConvertedFacesPos[4 * faceIndex + 1] =
        (mFaceInfo[faceIndex].x1 * mAAOYWidth) / mWidth;
    mConvertedFacesPos[4 * faceIndex + 2] =
        (mFaceInfo[faceIndex].y1 * mAAOYHeight) / mHeight;
    mConvertedFacesPos[4 * faceIndex + 3] =
        (mFaceInfo[faceIndex].x2 * mAAOYWidth) / mWidth;
    mConvertedFacesPos[4 * faceIndex + 4] =
        (mFaceInfo[faceIndex].y2 * mAAOYHeight) / mHeight;
  }
}

int FlashMgrM::setFDInfo(flash_face_metadata faces) {
  flash_face_metadata* pFaces = &faces;

  if (pFaces->number_of_faces > 0 &&
      pFaces->number_of_faces <= FLASH_FACE_MAX_NUM) {
    mFaceNumber = pFaces->number_of_faces;
    getFaceInformation(pFaces);
    coordinateConverter();

    return 1;
  } else {
    mFaceNumber = 0;
    logD("setFDInfo(): Face Number(%d)", mFaceNumber);
  }

  return 0;
}

/* Need to update debug parser if modify. */
int FlashMgrM::getDebugInfo(FLASH_DEBUG_INFO_T* pDebugInfo) {
  /* verify arguments */
  if (!pDebugInfo) {
    logE("getDebugInfo(): invalid arguments.");
    return -1;
  }

  /* clear flash debug info */
  memset(pDebugInfo, 0, sizeof(FLASH_DEBUG_INFO_T));

  /* get flash hal time info */
  int fault = mDriverInfo.driverFault;

  /* set flash debug info */
  setDebugTag(
      pDebugInfo, FL_T_VERSION,
      (((uint32_t)FLASH_DEBUG_TAG_SUBVERSION << 16) | FLASH_DEBUG_TAG_VERSION));
  setDebugTag(pDebugInfo, FL_T_IS_FLASH_ON, (uint32_t)mCapRep.isMainFlash);
  setDebugTag(pDebugInfo, FL_T_DUTY, (uint32_t)mCapRep.capDuty);
  setDebugTag(pDebugInfo, FL_T_DUTY_LT, (uint32_t)mCapRep.capDutyLT);
  setDebugTag(pDebugInfo, FL_T_EXP_TIME, (uint32_t)mCapRep.capExp);
  setDebugTag(pDebugInfo, FL_T_ISO, (uint32_t)mCapRep.capIso);
  setDebugTag(pDebugInfo, FL_T_AFE_GAIN, (uint32_t)mCapRep.capAfeGain);
  setDebugTag(pDebugInfo, FL_T_ISP_GAIN, (uint32_t)mCapRep.capIspGain);
  if (mIsAiFlashOn) {
    ae_exposure_setting *pExp =
        &mAeSetting.aiFlashExpTable.table[AE_EXP_MODE_SE_T];
    setDebugTag(pDebugInfo, FL_T_IS_FLASH_ON, 2);
    setDebugTag(pDebugInfo, FL_T_DUTY, (uint32_t)mAiFlashSetting.duty);
    setDebugTag(pDebugInfo, FL_T_DUTY_LT, (uint32_t)mAiFlashSetting.dutyLt);
    setDebugTag(pDebugInfo, FL_T_EXP_TIME,
                (uint32_t)(pExp->exposure_ns / 1000));
    setDebugTag(pDebugInfo, FL_T_ISO, (uint32_t)pExp->iso);
    setDebugTag(pDebugInfo, FL_T_AFE_GAIN, (uint32_t)pExp->afe_gain);
    setDebugTag(pDebugInfo, FL_T_ISP_GAIN, (uint32_t)pExp->isp_gain);
  }
  setDebugTag(pDebugInfo, FL_T_DUTY_NUM, (uint32_t)mCapRep.dutyNum);
  setDebugTag(pDebugInfo, FL_T_DUTY_LT_NUM, (uint32_t)mCapRep.dutyNumLT);
  setDebugTag(pDebugInfo, FL_T_FLASH_MODE, (uint32_t)mCapInfo.flashMode);
  setDebugTag(pDebugInfo, FL_T_SCENE_MODE, (uint32_t)mCapInfo.aeScene);
  setDebugTag(pDebugInfo, FL_T_EV_COMP, (uint32_t)mCapInfo.evComp);
  setDebugTag(pDebugInfo, FL_T_DIG_ZOOM_100,
              (uint32_t)(mCapInfo.digRatio * 100 + 0.5));
  setDebugTag(pDebugInfo, FL_T_IS_BURST, (uint32_t)mCapInfo.isBurst);
  setDebugTag(pDebugInfo, FL_T_VBAT, (uint32_t)mCapInfo.vBat);
  setDebugTag(
      pDebugInfo, FL_T_IS_BATLOW_TIMEOUT,
      (uint32_t)mCapInfo.isBatLow * 10000 + mDriverInfo.timeInfo.mfIsTimeout);
  setDebugTag(pDebugInfo, FL_T_PF_START, (uint32_t)mCapRep.pfStartTime);
  setDebugTag(pDebugInfo, FL_T_PF_RUN, (uint32_t)mCapRep.pfRunTime);
  setDebugTag(pDebugInfo, FL_T_PF_END, (uint32_t)mCapRep.pfEndTime);
  setDebugTag(pDebugInfo, FL_T_MF_START,
              (uint32_t)mDriverInfo.timeInfo.mfStartTime);
  setDebugTag(pDebugInfo, FL_T_MF_END,
              (uint32_t)mDriverInfo.timeInfo.mfEndTime);
  setDebugTag(pDebugInfo, FL_T_TIME_OUT,
              (uint32_t)mDriverInfo.timeInfo.mfTimeout);
  setDebugTag(pDebugInfo, FL_T_TIME_OUT_LT,
              (uint32_t)mDriverInfo.timeInfo.mfTimeoutLt);
  setDebugTag(pDebugInfo, FL_T_PF_EPOCH_FRAMES,
              (uint32_t)mCapRep.pfIteration * 10000 + mCapRep.pfRunFrms);
  setDebugTag(pDebugInfo, FL_T_ERR_NUM, (uint32_t)mCapRep.errCnt);
  setDebugTag(pDebugInfo, FL_T_ERR1, (uint32_t)mCapRep.err1);
  setDebugTag(pDebugInfo, FL_T_ERR2, (uint32_t)mCapRep.err2);
  setDebugTag(pDebugInfo, FL_T_ERR3,
              (uint32_t)mCapRep.err3 * 1000 + mDebugSceneCnt);
  setDebugTag(pDebugInfo, FL_T_ERR1_TIME, (uint32_t)mCapRep.errTime1);
  setDebugTag(pDebugInfo, FL_T_ERR2_TIME, (uint32_t)mCapRep.errTime2);
  setDebugTag(pDebugInfo, FL_T_ERR3_TIME, (uint32_t)mCapRep.errTime3);
  setDebugTag(pDebugInfo, FL_T_DRIVER_FAULT, (uint32_t)mDriverInfo.driverFault);

  if (mCapRep.isMainFlash == 1) {
    if (mCapRep.pfAlgoDone) {
      logD("getDbgData(): get algo debug data.");
      if (mIsAiFlashOn == 0) {
        for (int i = 0; i < FLASH_TAG_NUM - FLASH_DEBUG_TAG_ALG_START; i++) {
          setDebugTag(pDebugInfo, i + FLASH_DEBUG_TAG_ALG_START,
                mExifInfo.Tag[i + FLASH_DEBUG_TAG_ALG_START].u4FieldValue);
        }
      } else {
        FlashAlgoAdapter::getInstance(mSensorIdx)->getDbgData(pDebugInfo);
        int fgy, bgy;
        fgy = pDebugInfo->Tag[FL_T_DEBUG_FG_Y].u4FieldValue / 10000;
        bgy = pDebugInfo->Tag[FL_T_DEBUG_FG_Y].u4FieldValue % 10000;
        mMdlaInfo.fg_y[0] = fgy;
        mMdlaInfo.bg_y[0] = bgy;
        mMdlaInfo.fg_y[1] = fgy;
        mMdlaInfo.bg_y[1] = bgy;
        mMdlaInfo.fg_y[2] = fgy * 4;
        mMdlaInfo.bg_y[2] = bgy * 4;
        logD("fgy:%d bgy:%d", fgy, bgy);
      }
    }
  }

  setDebugTag(pDebugInfo, FL_T_INFO_0, (uint32_t)mDumpFlashDuty);

  setDebugTag(pDebugInfo, FL_T_INFO_1, (uint32_t)mDumpFlashAwbWeight);

  setDebugTag(pDebugInfo, FL_T_INFO_2, (uint32_t)mDumpPreFlashOnGain.i4R);
  setDebugTag(pDebugInfo, FL_T_INFO_3, (uint32_t)mDumpPreFlashOnGain.i4G);
  setDebugTag(pDebugInfo, FL_T_INFO_4, (uint32_t)mDumpPreFlashOnGain.i4B);

  setDebugTag(pDebugInfo, FL_T_INFO_5, (uint32_t)mDumpPreFlashOffGain.i4R);
  setDebugTag(pDebugInfo, FL_T_INFO_6, (uint32_t)mDumpPreFlashOffGain.i4G);
  setDebugTag(pDebugInfo, FL_T_INFO_7, (uint32_t)mDumpPreFlashOffGain.i4B);

  setDebugTag(pDebugInfo, FL_T_INFO_8, (uint32_t)mDumpResultFlashGain.i4R);
  setDebugTag(pDebugInfo, FL_T_INFO_9, (uint32_t)mDumpResultFlashGain.i4G);
  setDebugTag(pDebugInfo, FL_T_INFO_10, (uint32_t)mDumpResultFlashGain.i4B);

  return 0;
}

void FlashMgrM::dumpDebugData(const void* buf,
                              int w,
                              int h,
                              int sceneCount,
                              int frameCount) {
  /* dump AAO to bmp */
  int pfBmpEn = 0;
  int ret = 0;
  pfBmpEn = PROPERTY_GET(PROP_FLASH_PF_BMP_EN, 0);
  if (pfBmpEn) {
    char aeFile[128];
    char awbFile[128];

    ret = snprintf(aeFile, sizeof(aeFile), "%s/pf_ae_%03d_%02d.bmp",
             FLASH_BMP_DATA_PATH, sceneCount, frameCount);
    if (ret < 0) {
      logE("snprintf failed error(%s).", strerror(errno));
    }
    ret = snprintf(awbFile, sizeof(awbFile), "%s/pf_awb_%03d_%02d.bmp",
             FLASH_BMP_DATA_PATH, sceneCount, frameCount);
    if (ret < 0) {
      logE("snprintf failed error(%s).", strerror(errno));
    }
    convertAaSttToYrgbBmp(buf, w, h, aeFile, awbFile, mLinearOutputEn);
    int isSE = 0;

    isSE = PROPERTY_GET(PROP_FLASH_SE_EN, 0);
    if (isSE) {
      ret = snprintf(aeFile, sizeof(aeFile), "%s/pf_ae_%03d_%02d_SE.bmp",
            FLASH_BMP_DATA_PATH, sceneCount, frameCount);
      if (ret < 0) {
        logE("snprintf failed error(%s).", strerror(errno));
      }
      convertAaSttToYrgbBmp(buf, w, h, aeFile, awbFile, mLinearOutputEn,
                            isSE);
    }

    if (FlashCustomAdapter::getInstance(mSensorIdx)->getFaceFlashSupport()) {
      if (mFaceNumber > 0 && mFaceNumber <= FLASH_FACE_MAX_NUM) {
        char aeFacePosFile[128];

        ret = snprintf(aeFacePosFile, sizeof(aeFile),
                       "%s/pf_FacePos_%03d_%02d.bmp",
                       FLASH_BMP_DATA_PATH, sceneCount, frameCount);
        if (ret < 0) {
          logE("snprintf failed error(%s).", strerror(errno));
        }
        convertAaSttToYBmp(buf, w, h, aeFacePosFile, mConvertedFacesPos);
        if (isSE) {
          ret = snprintf(aeFacePosFile, sizeof(aeFile),
                         "%s/pf_FacePos_%03d_%02d_SE.bmp",
                         FLASH_BMP_DATA_PATH, sceneCount, frameCount);
          if (ret < 0) {
            logE("snprintf failed error(%s).", strerror(errno));
          }
          convertAaSttToYBmp(buf, w, h, aeFacePosFile, mConvertedFacesPos,
                             isSE);
        }
      }
    }
  }
}

void FlashMgrM::setDebugDataPath() {
  int pfBmpEn = 0;
  int mfBmpEn = 0;
  int binEn = 0;
  int ret;
  pfBmpEn = PROPERTY_GET(PROP_FLASH_PF_BMP_EN, 0);
  mfBmpEn = PROPERTY_GET(PROP_FLASH_MF_BMP_EN, 0);
  binEn = PROPERTY_GET(PROP_FLASH_BIN_EN, 0);
  logD("setDebugDataPath: pfBmpEn(%d), mfBmpEn(%d), binEn(%d)", pfBmpEn,
       mfBmpEn, binEn);

  if (pfBmpEn || mfBmpEn || binEn) {
    getFileCount(FLASH_FILE_COUNT_PATH, &mDebugSceneCnt, 0);
    setFileCount(FLASH_FILE_COUNT_PATH, mDebugSceneCnt + 1);
  }
  if (pfBmpEn || mfBmpEn) {
    ret = createDir(FLASH_DATA_PATH);
    if (ret != 0) {
      logE("create dir (%s) failed: %s", FLASH_DATA_PATH, strerror(errno));
    }
    ret = createDir(FLASH_BMP_DATA_PATH);
    if (ret != 0) {
      logE("create dir (%s) failed: %s", FLASH_AAO_DATA_PATH, strerror(errno));
    }
  }
  if (binEn) {
    char prjName[8];
    FlashAlgoAdapter::getInstance(mSensorIdx)->setIsSaveSimBinFile(1);
    ret = snprintf(prjName, sizeof(prjName), "%03d", mDebugSceneCnt);
    if (ret < 0) {
      logE("snprintf failed error(%s).", strerror(errno));
    }
    FlashAlgoAdapter::getInstance(mSensorIdx)
        ->setDebugDir(FLASH_DATA_PATH, prjName);
  }
}

/***********************************************************
 * Flash algo
 **********************************************************/
void FlashMgrM::hw_setCapPline(FLASH_PROJECT_PARA* pPrjPara) {
  logD("hw_setCapPline(): max capture exposure time (%d us).",
       pPrjPara->maxCapExpTimeUs);
  logD("hw_setCapPline(): flicker mode (%d).", mCapInfo.flickerMode);

  /* convert ae pline to flash algo pline */
  PLine capPline;
  FlashPline fPline(mConfigInfo, m_util_list);
  int propUseStrobePline = 0;
  propUseStrobePline = PROPERTY_GET(PROP_FLASH_USE_STROBE_PLINE, -1);

  fPline.convertAeAnchorTableToPline(&capPline, &m_rCurrentPreviewPlineTable,
                                     pPrjPara->maxCapExpTimeUs,
                                     mCapInfo.flickerMode);

  /* set capture pline and gain ratio to algo */
  FlashAlgoAdapter::getInstance(mSensorIdx)
      ->setCapturePLine(&capPline, mDevMiniIso);
  logI("hw_setCapPline(): u4MiniISOGain(%d).", mDevMiniIso);
}

void FlashMgrM::hw_setPfPline() {
  logD("hw_setPfPline(): flicker mode (%d).", mCapInfo.flickerMode);

  /* convert ae pline to flash algo pline */
  PLine pfPline;
  FlashPline fPline(mConfigInfo, m_util_list);
  fPline.convertAeAnchorTableToPline(&pfPline, &m_rCurrentPreviewPlineTable,
                                     0,
                                     mCapInfo.flickerMode);

  /* set pre-capture pline and gain to algo */
  FlashAlgoAdapter::getInstance(mSensorIdx)
      ->setPreflashPLine(&pfPline, mDevMiniIso);
  logI("hw_setPfPline(): u4MiniISOGain(%d).", mDevMiniIso);
}

void FlashMgrM::hw_setFlashProfile() {
  logD("hw_setFlashProfile().");

  FlashAlgStrobeProfile pf = {};
  FlashAlgDutyInfo dutyInfo = {};

  /* get available duty range */
  int dutyMin;
  int dutyMax;
  int dutyMinLt;
  int dutyMaxLt;
  dutyMin =
    FlashCustomAdapter::getInstance(mSensorIdx)->getMfDutyMin(&mCapInfo);
  dutyMax =
    FlashCustomAdapter::getInstance(mSensorIdx)->getMfDutyMax(&mCapInfo);
  dutyMinLt =
    FlashCustomAdapter::getInstance(mSensorIdx)->getMfDutyMinLt(&mCapInfo);
  dutyMaxLt =
    FlashCustomAdapter::getInstance(mSensorIdx)->getMfDutyMaxLt(&mCapInfo);

  logD("duty min:%d max:%d dutyLt min:%d max:%d",
      dutyMin, dutyMax, dutyMinLt, dutyMaxLt);

  dutyInfo.minDuty = dutyMin;
  dutyInfo.maxDuty = dutyMax;
  dutyInfo.minDutyLt = dutyMinLt;
  dutyInfo.maxDutyLt = dutyMaxLt;
  if (cust_isDualFlashSupport(mFacingSensor)) {
    mPropFlashMfOn = PROPERTY_GET(PROP_FLASH_MF_ON, -1);
    if (mPropFlashMfOn > 0) {
      mPropFlashMfDuty = PROPERTY_GET(PROP_FLASH_MF_DUTY, -1);
      mPropFlashMfDutyLt = PROPERTY_GET(PROP_FLASH_MF_DUTYLT, -1);
      int duty = mPropFlashMfDuty;
      int dutyLt = mPropFlashMfDutyLt;
      if (duty < 0 && duty > mDutyNum - 1) {
        logE("hw_setFlashProfile(): duty(%d) is out of bound.", duty);
      } else if (dutyLt < 0 && dutyLt > mDutyNumLT - 1) {
        logE("hw_setFlashProfile(): dutyLt(%d) is out of bound.", dutyLt);
      } else {
        dutyInfo.minDuty = duty;
        dutyInfo.maxDuty = duty;
        dutyInfo.minDutyLt = dutyLt;
        dutyInfo.maxDutyLt = dutyLt;
        logI("set manual duty(%d:%d)", duty, dutyLt);
      }
    }
  } else {
    mPropFlashMfOn = PROPERTY_GET(PROP_FLASH_MF_ON, -1);
    if (mPropFlashMfOn > 0) {
      mPropFlashMfDuty = PROPERTY_GET(PROP_FLASH_MF_DUTY, -1);
      int duty = mPropFlashMfDuty;
      if (duty < 0 && duty > mDutyNum - 1) {
        logE("hw_setFlashProfile(): duty(%d) is out of bound.", duty);
      } else {
        dutyInfo.minDuty = duty;
        dutyInfo.maxDuty = duty;
        logI("set manual duty(%d)", duty);
      }
    }
  }

  /*
   * Set flashlight profile to algo
   * Note that, the function is NOT efficient because it copy again.
   */
  FlashAlgoAdapter::getInstance(mSensorIdx)->setFlashProfile(&pf, &dutyInfo);
}

void FlashMgrM::hw_setPreference(FLASH_PROJECT_PARA* pPrjPara) {
  /* set preference */
  FlashAlgoAdapter::getInstance(mSensorIdx)->setDefaultPreferences();
  FlashAlgoAdapter::getInstance(mSensorIdx)
      ->setTuningPreferences(&pPrjPara->tuningPara, mLVValue);

  /* set EV compensation */
  int maxEvTar;
  int indexNum;
  float* evIndex;
  float* evComp;
  float* evLevel;
  cust_getEvCompPara(maxEvTar, indexNum, evIndex, evComp, evLevel);

  float evCompRet;
  float evLevelRet;
  evCompRet = interpTable(indexNum, evIndex, evComp, mCapInfo.evComp);
  evLevelRet = interpTable(indexNum, evIndex, evLevel, mCapInfo.evComp);
  FlashAlgoAdapter::getInstance(mSensorIdx)
      ->setEVCompEx(evCompRet, maxEvTar, evLevelRet);

  //    /* set debug data size */
  logD("hw_setPreference(): evIndex(%f), evComp(%f), evLevel(%f).",
       (mCapInfo.evComp * 100), (evCompRet * 100), (evLevelRet * 100));
}

void FlashMgrM::hw_setCapExp(FlashAlgExpPara* expPara) {
  logD("hw_setCapExp(): isFlash(%d), duty index(%d), exp(%d), iso(%d).",
       expPara->isFlash, expPara->duty, expPara->exp, expPara->iso);

  /* get exposure parameters */
  int exp = expPara->exp;
  int iso = expPara->iso;

  if (isManualFlashFlow()) {
    logI("hw_setCapExp(): M+(%d)/(%d).%d/%d", mCapInfo.manualExposureTime,
         mCapInfo.manualSensitivity, exp, iso);
    switchManualExposureSetting(&exp, &iso, mCapInfo.manualExposureTime,
                                mCapInfo.manualSensitivity);
    logI("hw_setCapExp(): M-(%d)/(%d).%d/%d", mCapInfo.manualExposureTime,
         mCapInfo.manualSensitivity, exp, iso);
  }

  mAeSetting.expTable.cnt = 1;
  setAeExpSetting(&mAeSetting.expTable.table[AE_EXP_MODE_NE_T],
                  exp, iso, mIsoBase, AE_EXP_MODE_NE_T);
}

void FlashMgrM::hw_setSlowSyncCapExp(SlowSyncParaOut* pParaOut) {
  logD("hw_setSlowSyncCapExp(): exp(%d), iso(%d)."
       , pParaOut->mfExp, pParaOut->mfIso);

  int exp = pParaOut->mfExp;
  int iso = pParaOut->mfIso;

  mAeSetting.slowSyncExpTable.cnt = 1;
  setAeExpSetting(&mAeSetting.slowSyncExpTable.table[AE_EXP_MODE_NE_T],
                  exp, iso, mIsoBase, AE_EXP_MODE_NE_T);
}

void FlashMgrM::setAeExpSetting(ae_exposure_setting *setting,
                                int exp, int iso, int iso_base, int mode) {
  int afe = 0;
  int isp = 0;
  isoToGain(iso, &afe, &isp);

  /* get exposure parameters from property */
  int propExp = 0;
  int propIso = 0;
  int propAfe = 0;
  int propIsp = 0;
  propExp = PROPERTY_GET(PROP_FLASH_MF_EXP, -1);
  propIso = PROPERTY_GET(PROP_FLASH_MF_ISO, -1);
  propAfe = PROPERTY_GET(PROP_FLASH_MF_AFE, -1);
  propIsp = PROPERTY_GET(PROP_FLASH_MF_ISP, -1);

  if (propExp != -1)
    exp = propExp;
  if (propIso != -1) {
    iso = propIso;
    isoToGain(iso, &afe, &isp);
  }
  if (propAfe != -1)
    afe = propAfe;
  if (propIsp != -1)
    isp = propIsp;

  setting->exposure_ns = (uint64_t)exp * 1000;
  setting->iso = iso;
  setting->afe_gain = afe;
  setting->isp_gain = isp;
  setting->iso_base = iso_base;
  setting->mode = mode;
  setting->ev = getEV(setting->exposure_ns, setting->iso);
  setting->iris = static_cast<uint32_t>(mSensorFno) * 100;

  logI("setAeExpSetting(): mode:%d exp(%llu), iso(%d), afe(%d), isp(%d).",
      mode, setting->exposure_ns, setting->iso, afe, isp);
}

void FlashMgrM::hw_setAiFlashCapExp(FlashAlgExpPara* pExpPara) {
  logD("hw_setAiFlashCapExp(): exp(%d), iso(%d)."
       , pExpPara->exp, pExpPara->iso);

  int exp = pExpPara->exp;
  int iso = pExpPara->iso;
  AIFlashParaIn paraIn = {0};
  AIFlashParaOut paraOut = {0};

  if (isManualFlashFlow()) {
    logI("hw_setAiFlashCapExp(): M+(%d)/(%d).%d/%d",
         mCapInfo.manualExposureTime,
         mCapInfo.manualSensitivity, exp, iso);
    switchManualExposureSetting(&exp, &iso, mCapInfo.manualExposureTime,
                                mCapInfo.manualSensitivity);
    logI("hw_setAiFlashCapExp(): M-(%d)/(%d).%d/%d",
         mCapInfo.manualExposureTime,
         mCapInfo.manualSensitivity, exp, iso);
  }

  paraIn.exp = exp;
  paraIn.iso = iso;

  FlashAlgoAdapter::getInstance(mSensorIdx)
      ->convertMultipleExp(&paraIn, &paraOut);

  mAeSetting.aiFlashExpTable.cnt = 3;
  mPropFlashMfOn = PROPERTY_GET(PROP_FLASH_MF_ON, -1);
  if (mPropFlashMfOn) {
    int seExp = 0, seIso = 0, neExp = 0, neIso = 0, leExp = 0, leIso = 0;
    seExp = PROPERTY_GET(PROP_FLASH_MF_SE_EXP, -1);
    seIso = PROPERTY_GET(PROP_FLASH_MF_SE_ISO, -1);
    neExp = PROPERTY_GET(PROP_FLASH_MF_NE_EXP, -1);
    neIso = PROPERTY_GET(PROP_FLASH_MF_NE_ISO, -1);
    leExp = PROPERTY_GET(PROP_FLASH_MF_LE_EXP, -1);
    leIso = PROPERTY_GET(PROP_FLASH_MF_LE_ISO, -1);
    if (seExp != -1 && seIso != -1) {
      setAeExpSetting(&mAeSetting.aiFlashExpTable.table[AE_EXP_MODE_SE_T],
                  seExp, seIso, mIsoBase, AE_EXP_MODE_SE_T);
    } else {
      setAeExpSetting(&mAeSetting.aiFlashExpTable.table[AE_EXP_MODE_SE_T],
                  paraOut.se_exp, paraOut.se_iso, mIsoBase, AE_EXP_MODE_SE_T);
    }
    if (neExp != -1 && neIso != -1) {
      setAeExpSetting(&mAeSetting.aiFlashExpTable.table[AE_EXP_MODE_NE_T],
                  neExp, neIso, mIsoBase, AE_EXP_MODE_NE_T);
    } else {
      setAeExpSetting(&mAeSetting.aiFlashExpTable.table[AE_EXP_MODE_NE_T],
                  paraOut.ne_exp, paraOut.ne_iso, mIsoBase, AE_EXP_MODE_NE_T);
    }
    if (leExp != -1 && leIso != -1) {
      setAeExpSetting(&mAeSetting.aiFlashExpTable.table[AE_EXP_MODE_LE_T],
                  leExp, leIso, mIsoBase, AE_EXP_MODE_LE_T);
    } else {
      setAeExpSetting(&mAeSetting.aiFlashExpTable.table[AE_EXP_MODE_LE_T],
                  paraOut.le_exp, paraOut.le_iso, mIsoBase, AE_EXP_MODE_LE_T);
    }
  } else {
    setAeExpSetting(&mAeSetting.aiFlashExpTable.table[AE_EXP_MODE_SE_T],
                  paraOut.se_exp, paraOut.se_iso, mIsoBase, AE_EXP_MODE_SE_T);
    setAeExpSetting(&mAeSetting.aiFlashExpTable.table[AE_EXP_MODE_NE_T],
                  paraOut.ne_exp, paraOut.ne_iso, mIsoBase, AE_EXP_MODE_NE_T);
    setAeExpSetting(&mAeSetting.aiFlashExpTable.table[AE_EXP_MODE_LE_T],
                  paraOut.le_exp, paraOut.le_iso, mIsoBase, AE_EXP_MODE_LE_T);
  }
}

int FlashMgrM::hw_convertAaStt(FlashAlgStaData* staData,
                               const void* staBuf,
                               int w,
                               int h,
                               int isSE) {
  /* verify arguments */
  if (!staData || !staBuf || w <= 0 || h <= 0) {
    logE("hw_convertAaStt(): invalid arguments.");
    return -1;
  }

  /* get y table from AAO */
  int16_t* y = new int16_t[w * h];
  if (!y) {
    logE("hw_convertAaStt(): failed to allocate memory.");
    return -1;
  }

  logI("hw_convertAaStt(): w(%d), h(%d)", w, h);

  convertAaSttToY(staBuf, w, h, y, 4, isSE);

  /* resize */
  int rzW = 0;
  int rzH = 0;
  int16_t* pData = staData->data;
  resizeWindow(mCapInfo.digRatio, y, w, h, mAAOYResizeWidth,
               mAAOYResizeHeight, pData, &rzW, &rzH);
  staData->col = rzW;
  staData->row = rzH;
  staData->bit = FLASH_AAO_Y_BITNUM;
  staData->normalizeFactor = FLASH_AAO_Y_NORMALIZE_FACTOR;
  staData->dig_row = FLASH_AAO_Y_DIGITAL_ZOOM_WIDTH;
  staData->dig_col = FLASH_AAO_Y_DIGITAL_ZOOM_HEIGHT;

  logI("hw_convertAaStt(): digRatio(%f), rzW(%d), rzH(%d).", mCapInfo.digRatio,
       rzW, rzH);

  delete[] y;

  return 0;
}

/***********************************************************
 * Preview and pre-Flash
 **********************************************************/
void FlashMgrM::updateCapInfo(flash_exe_para* in) {
  mCapInfo.vBat = mDriverInfo.battVol;

  mCapInfo.flickerMode = in->flickerMode;

  if (mDriverInfo.isLowPower == 2)
    mCapInfo.isBatLow = 2;
  else if (mDriverInfo.isLowPower ||
           FlashCustomAdapter::getInstance(mSensorIdx)->isVBatLow(&mCapInfo))
    mCapInfo.isBatLow = 1;

  mCapInfo.isChargerReady = mDriverInfo.chargerStatus;
}

int FlashMgrM::isNeedFiringFlash() {
  /* set flash
   *   1. main flash on/off
   *   2. pre-flash state machine run or not
   */
  mCapRep.isPreFlash = 0;
  mCapRep.isMainFlash = 0;

  /* no flash hardware */
  if (!mCapInfo.useFlashFlow) {
    logD("isNeedFiringFlash(): has no flash hardware.");
    goto set_data_and_exit;
  }

  /* low power */
  if (mCapInfo.isBatLow == 2) {
    logD("isNeedFiringFlash(): low power.");
    goto set_data_and_exit;
  }

  /* flash mode to pre/main flash decision */
  mCapRep.isMainFlash = 1;
  mCapRep.isPreFlash = 1;

set_data_and_exit:
  logD("isNeedFiringFlash(): main flash(%d), run pre-flash(%d).",
       mCapRep.isMainFlash, mCapRep.isPreFlash);

  return mCapRep.isPreFlash;
}

int FlashMgrM::pfStart(flash_exe_para* in, flash_exe_rep* out) {
  logD("pfStart().");

  /* update pointer of aao histogram data */
  FlashAlgoAdapter::getInstance(mSensorIdx)
      ->setAAOHistogram(&mAlgoAAOHistogram);

  /* set debug count */
  setDebugDataPath();

  /* prepare capture info */
  updateCapInfo(in);

  /* check if firing flash */
  out->isEnd = !isNeedFiringFlash();

  if (out->isEnd)
    return 0;

  /* get flash project parameters */
  FLASH_PROJECT_PARA prjPara;
  prjPara = FlashCustomAdapter::getInstance(mSensorIdx)
                ->getFlashProjectPara(mCapInfo.aeScene, 0);

  /* reset flash algo */
  FlashAlgoAdapter::getInstance(mSensorIdx)->Reset();

  /* clear flash AE iteration */
  mCapRep.pfIteration = 0;

  /* clear flash algo version */
  mCapRep.flashAlgoVersion = 0;
  mDriverSetting.hardwareChannelEn = 0;

  /* init flash AWB algo */
  if (isFlashAWBv2Enabled(mFacingSensor)) {
    logD("pfStart(): init flash AWB.");

    /* init flash AWB algo */
    FLASH_AWB_INIT_T flashAwbInitParam;
    FlashAlgoAdapter::getInstance(mSensorIdx)
        ->Flash_Awb_Init(&flashAwbInitParam);
  }

  /* set flash algo info */
  FlashAlgInputInfoStruct flashAlgoInfo;
  flashAlgoInfo.NonPreferencePrvAWBGain = in->NonPreferencePrvAWBGain;
  flashAlgoInfo.PreferencePrvAWBGain = in->PreferencePrvAWBGain;
  flashAlgoInfo.i4AWBCCT = in->i4AWBCCT;

  flashAlgoInfo.i4RotationMatrixUnit = 256;

  FlashAlgoAdapter::getInstance(mSensorIdx)->setFlashInfo(&flashAlgoInfo);

  /* setup algo */
  hw_setPfPline();
  hw_setCapPline(&prjPara);
  hw_setFlashProfile();
  hw_setPreference(&prjPara);

  /* check algo input para */
  int err = FlashAlgoAdapter::getInstance(mSensorIdx)
                ->checkInputParaError(NULL, NULL);
  if (err) {
    addErr(err);
    logE("pfStart(): invalid algo input parameters.");
    out->isEnd = 1;
    mCapRep.isMainFlash = 0;
    return 0;
  }

  /* set first AE parameters to algo */
  FlashAlgExpPara expPara;
  expPara.exp = mAlgoExpPara.exp;
  expPara.iso = mAlgoExpPara.iso;
  logI("pfStart(): input exp/iso(%d/%d).", expPara.exp, expPara.iso);
  expPara.isFlash = 0;
  FlashAlgoAdapter::getInstance(mSensorIdx)
      ->CalFirstEquAEPara(&expPara, &mAlgoExpPara);

  /* convert 3A statistic data to algo statistic data */
  FlashAlgStaData staData;
  int16_t data[kFlashStaDataSize];

  staData.data = data;
  hw_convertAaStt(&staData, in->staBuf, in->staX, in->staY);

  /* Update histogram data */
  setAAOHistogramData(in->staBuf);

  logD("staData(%p), staBuf(%p), staX(%d), staY(%d)", &staData, in->staBuf,
      in->staX, in->staY);

  if (mAlgoExpPara.isFlash == 1)
    memcpy(mMdlaInfo.pf_map, &data, sizeof(data));
  else
    memcpy(mMdlaInfo.nf_map, &data, sizeof(data));

  /* add statistic data to algo */
  int isNeedNext = 0;
  logD("FlashPolicy(%d)", prjPara.tuningPara.cfgFlashPolicy);
  FlashAlgExpPara algoExpParaNext;
  FlashAlgoAdapter::getInstance(mSensorIdx)
    ->AddStaData10(&staData, &mAlgoExpPara, &isNeedNext, &algoExpParaNext,
        0);
  int isSE = 0;

  isSE = PROPERTY_GET(PROP_FLASH_SE_EN, 0);
  if (isSE) {
    FlashAlgExpPara seExpPara = mAlgoExpPara;

    seExpPara.exp /= 16;
    hw_convertAaStt(&staData, in->staBuf, in->staX, in->staY, isSE);
    logD("staData(%p), staBuf(%p), staX(%d), staY(%d)", &staData, in->staBuf,
        in->staX, in->staY);
    FlashAlgoAdapter::getInstance(mSensorIdx)->AddStaData10(&staData,
        &seExpPara, &isNeedNext, &algoExpParaNext, 0);
  }

  mAlgoExpPara = algoExpParaNext;
  mCapRep.pfIteration++;

  out->isCurFlashOn = mCapRep.isPreFlash;
  out->nextIsFlash = mCapRep.isPreFlash;
  mCapRep.pfFrameCycle = 1;
  if (mCapRep.isPreFlash) {
    /* notify AP the sub flash state change to pre-flash */
    if (mFacingSensor == 1) {
      setSubFlashState(e_preflash);
    }
  }
  logI("pfStart(): New Flow, no run state.");
  return 0;
}

int FlashMgrM::pfRun(flash_exe_para* in, flash_exe_rep* out) {
  logD("pfRun().");

  /* update pointer of aao histogram data */
  FlashAlgoAdapter::getInstance(mSensorIdx)
      ->setAAOHistogram(&mAlgoAAOHistogram);

  /* get flash project para */
  FLASH_PROJECT_PARA prjPara;
  prjPara = FlashCustomAdapter::getInstance(mSensorIdx)
                ->getFlashProjectPara(mCapInfo.aeScene, 0);

  /* convert 3A statistic data to algo statistic data */
  FlashAlgStaData staData;
  int16_t data[kFlashStaDataSize];

  staData.data = data;
  hw_convertAaStt(&staData, in->staBuf, in->staX, in->staY);
  if (mAlgoExpPara.isFlash == 1)
    memcpy(mMdlaInfo.pf_map, &data, sizeof(data));
  else
    memcpy(mMdlaInfo.nf_map, &data, sizeof(data));

  /* Update histogram data */
  setAAOHistogramData(in->staBuf);

  /* add statistic data to algo */
  int isNeedNext = 0;
  logI("FlashPolicy(%d)", prjPara.tuningPara.cfgFlashPolicy);
  FlashAlgExpPara algoExpParaNext;
  FlashAlgoAdapter::getInstance(mSensorIdx)
      ->AddStaData10(&staData, &mAlgoExpPara, &isNeedNext, &algoExpParaNext, 0);
  int isSE = 0;

  isSE = PROPERTY_GET(PROP_FLASH_SE_EN, 0);
  if (isSE) {
    FlashAlgExpPara seExpPara = mAlgoExpPara;
    seExpPara.exp /= 16;
    hw_convertAaStt(&staData, in->staBuf, in->staX, in->staY, isSE);

    if (seExpPara.isFlash == 1) {
      FlashAlgoAdapter::getInstance(mSensorIdx)->AddStaData10(&staData,
          &seExpPara, &isNeedNext, &algoExpParaNext, 1);
    } else {
      FlashAlgoAdapter::getInstance(mSensorIdx)->AddStaData10(&staData,
          &seExpPara, &isNeedNext, &algoExpParaNext, 0);
    }
  }

  mAlgoExpPara = algoExpParaNext;
  mCapRep.pfIteration++;

  /* update and setup */
  int afe = 0;
  int isp = 0;

  if (mCapRep.pfIteration > 10 || !isNeedNext) {
    FlashAlgFacePos pFaceInfo;
    int faceFlashSupport =
        FlashCustomAdapter::getInstance(mSensorIdx)->getFaceFlashSupport();
    memset(&pFaceInfo, 0, sizeof(FlashAlgFacePos));

    if (faceFlashSupport &&
        !(staData.col < mAAOYResizeWidth || staData.row < mAAOYResizeHeight)) {
      /*Enable face flash algo*/
      pFaceInfo.faceFlashSt = PROPERTY_GET(PROP_FLASH_ALGO_FACE_MODE,
                 faceFlashSupport);
      if (pFaceInfo.faceFlashSt) {
        /*deliver converted face postion and weighting information to
         * algorithm*/
        if (mFaceNumber > 0 && mFaceNumber <= FLASH_FACE_MAX_NUM)
          setFaceFlashAlgoInformation(&pFaceInfo);
        else
          pFaceInfo.faceFlashSt = 0;
      }
    }

    logD("pfRun(): sensorInfo Mode(%d), LineLength(%d), Height(%d), Clock(%d)"
         , mSensorMode, mSensorLineLength, mHeight, mSensorPixelClk);

    /* Fill out slow sync parameter */
    SlowSyncParaIn paraIn;
    SlowSyncParaOut paraOut;
    memset(&paraIn, 0, sizeof(paraIn));
    memset(&paraOut, 0, sizeof(paraOut));

    paraIn.sensorDownLoadTime =
      ((static_cast<float>(mSensorLineLength) / mSensorPixelClk)
       * mHeight) * 1000000;
    paraIn.flashDrvRamp = (static_cast<float>(FLASH_DRV_CURRENT)
                           / FLASH_DRV_SLOPE) * 1000;
    paraIn.flashDrvOffset = FLASH_DRV_OFFSET;

    /* estimate (iso,exp,isFlash,duty,step) from flash AE algo */
    logD("pfRun(): algo estimate & refine START.");
    // CAM_TRACE_BEGIN("FlashAEalgo");
    FlashAlgoAdapter::getInstance(mSensorIdx)
        ->Estimate(&mAlgoExpPara, &pFaceInfo, &mIsLowRef, &paraIn, &paraOut);
    // CAM_TRACE_END();
    logI("pfRun(): estimate END. exp(%d), iso(%d), duty(%d).", mAlgoExpPara.exp,
         mAlgoExpPara.iso, mAlgoExpPara.duty);
    refineFlashAEResult();
    logI("pfRun(): refine END. exp(%d), iso(%d), duty(%d).", mAlgoExpPara.exp,
         mAlgoExpPara.iso, mAlgoExpPara.duty);

    /* calculate flash AWB weighting */
    if (isFlashAWBv2Enabled(mFacingSensor)) {
      // CAM_TRACE_BEGIN("FlashAWBalgo");
      FlashAlgoAdapter::getInstance(mSensorIdx)
          ->Flash_Awb_Algo(mAlgoExpPara.exp, mAlgoExpPara.iso,
                           &mFlashAwbWeight);
      // CAM_TRACE_END();
    }

    FlashAlgoAdapter::getInstance(mSensorIdx)->getDbgData(&mExifInfo);

    /* set tg flash information and algo version */
    if (paraOut.isSlowSyncFlow) {
        mCapRep.flashAlgoVersion = FLASH_AE_V30;
        mTgSetting.flashEnable = 1;
        mTgSetting.flashMode = 0;
        // mode 0:single 1:continuous 2:multiple-pulse
        mTgSetting.flashOffset =
          paraIn.sensorDownLoadTime - paraIn.flashDrvOffset;
        mTgSetting.flashHighWidth = (unsigned int)paraOut.pulseWidth;
        mTgSetting.flashlightId = 3;
        // flashlight ID 0:cam_flash_0 1:cam_flash_1 2:cam_flash_2 3:cam_flash_3
        mDriverSetting.hardwareChannelEn = paraOut.isSlowSyncFlow;
        logD("pfRun(): mfExp(%d), mfIso(%d)", paraOut.mfExp, paraOut.mfIso);
    } else {
        mCapRep.flashAlgoVersion = FLASH_AE_V20;
    }

    /* set exposure */
    hw_setCapExp(&mAlgoExpPara);
    hw_setSlowSyncCapExp(&paraOut);

    /* convert ISO to sensor gain and ISP gain */
    isoToGain(mAlgoExpPara.iso, &afe, &isp);

    /* update results */
    out->isEnd = 1;
    out->flashAwbWeight = mFlashAwbWeight;

    /* update capture results */
    mCapRep.capExp = mAlgoExpPara.exp;
    mCapRep.capIso = mAlgoExpPara.iso;
    mCapRep.capAfeGain = afe;
    mCapRep.capIspGain = isp;

    int duty = 0;
    int dutyLt = 0;
    if (cust_isDualFlashSupport(mFacingSensor)) {
      FlashDuty::ind2duty(mAlgoExpPara.duty, &duty, &dutyLt, mDutyNum,
                          mDutyNumLT, 1);
      mCapRep.capDuty = duty;
      mCapRep.capDutyLT = dutyLt;
      mCapRep.dutyNum = mDutyNum;
      mCapRep.dutyNumLT = mDutyNumLT;
    } else {
      FlashDuty::ind2duty(mAlgoExpPara.duty, &duty, &dutyLt, mDutyNum,
                          mDutyNumLT, 0);
      mCapRep.capDuty = duty;
      mCapRep.capDutyLT = -1;
      mCapRep.dutyNum = mDutyNum;
      mCapRep.dutyNumLT = 0;
    }

    /* set flash hal info */
    if (mPropFlashMfOn > 0) {
      mDriverSetting.duty = mPropFlashMfDuty;
      mDriverSetting.dutyLt = mPropFlashMfDutyLt;
    } else {
      mDriverSetting.duty = mCapRep.capDuty;
      mDriverSetting.dutyLt = mCapRep.capDutyLT;
    }
    mDriverSetting.scenario = FLASH_SCENARIO_MAIN_FLASH;
    mDriverSetting.setDuty = 1;

    getAIFlashResult(&pFaceInfo);

    /* reset flash algo */
    FlashAlgoAdapter::getInstance(mSensorIdx)->Reset();
  } else {
    out->isEnd = 0;
    logD("pfRun(): isEnd(%d), CFG_FL_PF_CYC-1", out->isEnd);
    return 0;
  }

  /* update results */
  out->nextExpTime = mAlgoExpPara.exp;
  out->nextIso = mAlgoExpPara.iso;
  out->nextAfeGain = afe;
  out->nextIspGain = isp;
  out->nextIsFlash = mAlgoExpPara.isFlash;
  out->isCurFlashOn = mAlgoExpPara.isFlash;
  out->nextDuty = mAlgoExpPara.duty;

  logD("pfRun(): isEnd(%d).", out->isEnd);
  return 0;
}

int FlashMgrM::doPfOneFrame(flash_exe_para* in, flash_exe_rep* out) {
  /* Change the flash special mode ONLY at the first frame of pre-capture.
   *
   * There are two flash special state:
   *   e_SpModeNormal
   *   e_SpModeUserExp
   */

  /* dispatch pre-flash flow by special mode */
  int err = 0;
  if (!isAvailable()) {
    logI("doPfOneFrame(): sensorIdx(%d) not available, frame count(%d).",
         mSensorIdx, mPfFrameCount);
    out->isEnd = 1;
    err = -1;
  } else if (mSpMode == e_SpModeNormal) {
    err = doPfOneFrameNormal(in, out);
  } else if (mSpMode == e_SpModeUserExp) {
    logD("doPfOneFrame(): userExp, frame count(%d).", mPfFrameCount);
    out->isEnd = 1;
  } else {
    logE("doPfOneFrame(): invalid spMode(%d), frame count(%d).", mSpMode,
         mPfFrameCount);
    err = -1;
  }
  mPfFrameCount++;

  return err;
}

int FlashMgrM::doPfOneFrameNormal(flash_exe_para* in, flash_exe_rep* out) {
  /*
   * Pre-flash state machine. There four pre-flash state:
   *   START
   *   COOLING
   *   RUN
   *   END
   */
  logD("doPfOneFrameNormal(): frame(%d), state(%d).", mPfFrameCount,
       mCapRep.pfState);

  if (mCapRep.pfState == FLASH_PF_STATE_START) {
    logD("doPfOneFrameNormal(): START state.");

    /* first frame in start state */
    mCapRep.pfStartTime = getMs();
    mCapRep.pfPreState = FLASH_PF_STATE_START;
    mCapRep.pfAlgoDone = 0;
    out->isEnd = 0;

    /* get frame cycle */
    int maxDelay;
    maxDelay = std::max(mSensorInfo.shutterDelay, mSensorInfo.sensorGainDelay);
    maxDelay = std::max(maxDelay, mSensorInfo.ispGainDelay);
    mCapRep.pfFrameCycle = maxDelay + 1;
    if (mCapRep.pfFrameCycle < 3)
      mCapRep.pfFrameCycle = 3;

    /* do start */
    pfStart(in, out);
    mCapRep.pfApplyFrm = mPfFrameCount;

    if (out->isEnd) {
      mCapRep.pfState = FLASH_PF_STATE_END;
    } else {
      mCapRep.pfState = FLASH_PF_STATE_RUN;
    }
  }

  if (mCapRep.pfState == FLASH_PF_STATE_RUN) {
    logD("doPfOneFrameNormal(): RUN state.");

    /* first frame in run state */
    if (mCapRep.pfPreState != FLASH_PF_STATE_RUN) {
      mCapRep.pfRunTime = getMs();
      mCapRep.pfRunStartFrm = mPfFrameCount;
      mCapRep.pfPreState = FLASH_PF_STATE_RUN;
    }

    /* each cycle */
    if (mPfFrameCount - mCapRep.pfApplyFrm >= mCapRep.pfFrameCycle) {
      /* run */
      pfRun(in, out);

      mCapRep.pfApplyFrm = mPfFrameCount;
      if (out->isEnd == 1) {
        mCapRep.pfState = FLASH_PF_STATE_END;
        mCapRep.pfAlgoDone = 1;
      }
    }
  }

  if (mCapRep.pfState == FLASH_PF_STATE_END) {
    logD("doPfOneFrameNormal(): END state.");

    /* first frame in end state */
    mCapRep.pfEndTime = getMs();
    mCapRep.pfRunFrms = mPfFrameCount - mCapRep.pfRunStartFrm + 1;
    mCapRep.pfPreState = FLASH_PF_STATE_END;
  }

  /* dump debug data */
  dumpDebugData(reinterpret_cast<const void*>(in->staBuf), in->staX, in->staY,
                mDebugSceneCnt, mPfFrameCount);

  logD("doPfOneFrameNormal(): isEnd(%d).", out->isEnd);
  return 0;
}

int FlashMgrM::endPrecapture() {
  if (!isAvailable()) {
    logI("endPrecapture(): sensorIdx(%d) not available.", mSensorIdx);
    return -1;
  }

  logI("endPrecapture().");

  dumpPreFlashSpeedUpInfo();
  /* clear pre-flash frame count */
  mPfFrameCount = 0;
  mCapRep.pfState = FLASH_PF_STATE_START;

  /* clear SpMode */
  mSpMode = e_SpModeNormal;
  mMainFlashAAOCnt = 0;
  mFaceNumber = 0;

  /* Reset flag of AI flash flow */
  FlashAlgoAdapter::getInstance(mSensorIdx)
      ->setIsAIFlashFlow(0);

  /* prepare flash for main flash */
  if (mCapRep.isMainFlash == 1) {
    mDriverSetting.setPreOn = 1;
    /* notify AP the sub flash state change to main-flash */
    if (mFacingSensor == 1) {
      setSubFlashState(e_mainflash);
    }
  }
  return 0;
}

int FlashMgrM::setAlgoExpPara(int exp, int afe, int isp, int isFlashOn) {
  logD("setAlgoExpPara(): exp(%d), afe(%d), isp(%d)", exp, afe, isp);

  if (isFlashOn) {
    m_strEtGainTorchAE.u4Eposuretime = exp;
    m_strEtGainTorchAE.u4AfeGain = afe;
    m_strEtGainTorchAE.u4IspGain = isp;
  } else {
    m_strEtGainNormal.u4Eposuretime = exp;
    m_strEtGainNormal.u4AfeGain = afe;
    m_strEtGainNormal.u4IspGain = isp;
  }

  int iso = 0;
  gainToIso(afe, isp, &iso);
  mAlgoExpPara.exp = exp;
  mAlgoExpPara.iso = iso;

  return 0;
}

int FlashMgrM::updateAeParams(int exp, int afe, int isp, int isCapture) {
  mAeSetting.expTable.cnt = 1;
  mAeSetting.expTable.table[AE_EXP_MODE_NE_T].exposure_ns =
      (uint64_t)exp * 1000;
  mAeSetting.expTable.table[AE_EXP_MODE_NE_T].afe_gain = afe;
  mAeSetting.expTable.table[AE_EXP_MODE_NE_T].isp_gain = isp;
  int temp_iso;
  gainToIso(afe, isp, &temp_iso);
  mAeSetting.expTable.table[AE_EXP_MODE_NE_T].iso = temp_iso;
  mAeSetting.expTable.table[AE_EXP_MODE_NE_T].iso_base = mIsoBase;
  mAeSetting.expTable.table[AE_EXP_MODE_NE_T].mode = AE_EXP_MODE_NE_T;
  logD("updateAeParams(): exp(%d), afe(%d), isp(%d).", exp, afe, isp);

  return 0;
}

void FlashMgrM::gainToIso(int afe,
                          int isp,
                          int* iso) {
  *iso = mIsoBase * (static_cast<float>(afe) / mAfeGainBase) *
    (static_cast<float>(isp) / mIspGainBase);
}

void FlashMgrM::isoToGain(int iso,
                          int* afe,
                          int* isp) {
  /* get mix gain */
  float mixGain;
  mixGain = static_cast<float>(iso) /
              (mIsoBase);

  /* get sensor gain and isp gain */
  int maxGain = mDevMaxGain;
  if (mixGain < static_cast<float>(maxGain) / mAfeGainBase) {
    *afe = mixGain * mAfeGainBase;
    *isp = mIspGainBase;
  } else {
    *afe = maxGain;
    *isp = (mixGain * mAfeGainBase / maxGain) * mIspGainBase;
  }
}

int FlashMgrM::getEV(uint64_t exp_ns, int iso) {
  double av = 0;
  double tv = 0;
  double sv = 0;
  double bv = 0;

  if (exp_ns == 0 || iso == 0) {
    logD("getEV(): input exp_ns or iso is wrong exp_ns(%llu) iso(%d)",
         exp_ns, iso);
    return 0;
  } else {
    av = log2(static_cast<double>(mSensorFno)) * 2.0;
    tv = log2(1000000000.0 / static_cast<double>(exp_ns));
    sv = log2(static_cast<double>(iso) / 3.125);
    bv = (av + tv - sv);

    logD("getEV():exp_ns(%llu),iso(%d),iris(%f),av(%f),tv(%f),sv(%f),bv(%f)",
         exp_ns, iso, mSensorFno, av, tv, sv, bv);

    return static_cast<int>(round(bv * 1000.0));
  }
}

int FlashMgrM::dumpMainFlashAAO(const void* aao) {
  int pfBmpEn = 0, mfBmpEn = 0;
  pfBmpEn = PROPERTY_GET(PROP_FLASH_PF_BMP_EN, 0);
  mfBmpEn = PROPERTY_GET(PROP_FLASH_MF_BMP_EN, 0);
  if (pfBmpEn == 1 || mfBmpEn == 1) {
    int ret;

    ret = createDir(FLASH_DATA_PATH);
    if (ret != 0) {
      logE("create dir (%s) failed: %s", FLASH_DATA_PATH, strerror(errno));
    }
    ret = createDir(FLASH_AAO_DATA_PATH);
    if (ret != 0) {
      logE("create dir (%s) failed: %s", FLASH_AAO_DATA_PATH, strerror(errno));
    }

    double yrgb[4] = {0.0, 0.0, 0.0, 0.0};
    cal_1_4_yrgb_mean(aao, mAAOYWidth, mAAOYHeight, yrgb,
                      mLinearOutputEn);

    char aeFileName[256];
    char awbFileName[256];

    ret = snprintf(aeFileName, sizeof(aeFileName), "%s/mf_ae_%03d_%02d.bmp",
             FLASH_BMP_DATA_PATH, mDebugSceneCnt, mMainFlashAAOCnt);
    if (ret < 0) {
      logE("snprintf failed error(%s).", strerror(errno));
    }
    ret = snprintf(awbFileName, sizeof(awbFileName), "%s/mf_awb_%03d_%02d.bmp",
             FLASH_BMP_DATA_PATH, mDebugSceneCnt, mMainFlashAAOCnt);
    if (ret < 0) {
      logE("snprintf failed error(%s).", strerror(errno));
    }
    convertAaSttToYrgbBmp(aao, mAAOYWidth, mAAOYHeight,
                          aeFileName, awbFileName,
                          mLinearOutputEn);
    logI("dumpMainFlashAAO(): mDebugSceneCnt(%d), mMainFlashAAOCnt(%d).",
         mDebugSceneCnt, mMainFlashAAOCnt);

    mMainFlashAAOCnt = mMainFlashAAOCnt + 1;
  }

  return 0;
}

int FlashMgrM::refineFlashAEResult() {
  if (isLowConfidence()) {
    decideMainFlashEng();

    if (isWellControl()) {
      /* CWV Control */
      CWVControl();
      logI("CWV Control\n");
    } else {
      /* EtGain Transform */
      EtGainTrans4();
      logI("EtGain Transform\n");
    }
    /* Each case needs to update exposure setting */

    int temp_exp, temp_iso;
    temp_exp = m_strEtGainMainFlash.u4Eposuretime;
    gainToIso(m_strEtGainMainFlash.u4AfeGain,
              m_strEtGainMainFlash.u4IspGain, &temp_iso);
    mAlgoExpPara.exp = temp_exp;
    mAlgoExpPara.iso = temp_iso;
    dumpDeciderInfo();
  } else {
    /* FlashAlgoMap */
    logI("FlashAlgoMap, Use Algo Result\n");
  }
  return 0;
}

void FlashMgrM::getAIFlashResult(FlashAlgFacePos* pFaceInfo) {
  flash_ParamMapKey info = {0};
  FlashAlgExpPara expPara = {0};
  FlashAEEngLevel engLevel = {0}, engLevelLt = {0};
  int isLowRef;
  FLASH_PROJECT_PARA prjPara;
  prjPara = FlashCustomAdapter::getInstance(mSensorIdx)
                ->getFlashProjectPara(mCapInfo.aeScene, 0);

  info = mMapInfo;
  info.db_SensorModeIDFlash = 2;

  FlashAlgoAdapter::getInstance(mSensorIdx)->setMappingInfo(&info);

  Flash_PlineAnchorTable anchorTable = {};
  FlashAlgoAdapter::getInstance(mSensorIdx)->getPlineAnchorTable(&anchorTable);

  m_rCurrentPreviewPlineTable.cnt = anchorTable.cnt;
  for (int i = 0; i < anchorTable.cnt; i++) {
    m_rCurrentPreviewPlineTable.table[i].exp_max_ns =
        anchorTable.table[i].exp_max_us * 1000;
    m_rCurrentPreviewPlineTable.table[i].exp_min_ns =
        anchorTable.table[i].exp_min_us * 1000;
    m_rCurrentPreviewPlineTable.table[i].iso_ratio_max =
        anchorTable.table[i].iso_ratio_max;
    m_rCurrentPreviewPlineTable.table[i].iso_ratio_min =
        anchorTable.table[i].iso_ratio_min;
  }
#if 0
  memcpy(&m_rCurrentPreviewPlineTable, &AIFlash_anchor_table,
      sizeof(ae_pline_anchor_table));
#endif
  hw_setPfPline();
  hw_setCapPline(&prjPara);

  /* Fill out slow sync parameter */
  SlowSyncParaIn paraIn;
  SlowSyncParaOut paraOut;
  memset(&paraIn, 0, sizeof(paraIn));
  memset(&paraOut, 0, sizeof(paraOut));

  paraIn.sensorDownLoadTime =
    ((static_cast<float>(mSensorLineLength) / mSensorPixelClk)
     * mHeight) * 1000000;
  paraIn.flashDrvRamp =
    (static_cast<float>(FLASH_DRV_CURRENT) / FLASH_DRV_SLOPE) * 1000;
  paraIn.flashDrvOffset = FLASH_DRV_OFFSET;
  FlashAlgoAdapter::getInstance(mSensorIdx)->getFlashAEEngLevel(&engLevel,
                                                                &engLevelLt);
  FlashCustomAdapter:: getInstance(mSensorIdx)->setEngLevel(&engLevel,
                                                              &engLevelLt);
  FlashAlgoAdapter::getInstance(mSensorIdx)
      ->setTuningPreferences(NULL, mLVValue);
  hw_setFlashProfile();
  // CAM_TRACE_BEGIN("FlashAEalgo");
  FlashAlgoAdapter::getInstance(mSensorIdx)
      ->setIsAIFlashFlow(1);
  FlashAlgoAdapter::getInstance(mSensorIdx)
      ->Estimate(&expPara, pFaceInfo, &isLowRef, &paraIn, &paraOut);
  logI("aiflash: estimate END. exp(%d), iso(%d), duty(%d).", expPara.exp,
       expPara.iso, expPara.duty);
  // CAM_TRACE_END();

  mAiFlashDuty = expPara.duty;
  /* calculate flash AWB weighting */
  if (isFlashAWBv2Enabled(mFacingSensor)) {
    // CAM_TRACE_BEGIN("FlashAWBalgo");
    FlashAlgoAdapter::getInstance(mSensorIdx)
        ->Flash_Awb_Algo(expPara.exp, expPara.iso,
                         &mAiFlashAwbWeight);
    // CAM_TRACE_END();
  }

  int duty = 0;
  int dutyLt = 0;
  if (cust_isDualFlashSupport(mFacingSensor)) {
    FlashDuty::ind2duty(expPara.duty, &duty, &dutyLt, mDutyNum,
        mDutyNumLT, 1);
    mAiFlashSetting.duty = duty;
    mAiFlashSetting.dutyLt = dutyLt;
  } else {
    FlashDuty::ind2duty(expPara.duty, &duty, &dutyLt, mDutyNum,
        mDutyNumLT, 0);
    mAiFlashSetting.duty = duty;
    mAiFlashSetting.dutyLt = dutyLt;
  }

  hw_setAiFlashCapExp(&expPara);

  FlashAlgoAdapter::getInstance(mSensorIdx)->setMappingInfo(&mMapInfo);
}

void FlashMgrM::setMVHDRMode(int mode) {
  m_IsMvHDREnable = mode;
  logI("m_IsMvHDREnable: %d\n", m_IsMvHDREnable);
}

bool FlashMgrM::isManualFlashFlow() {
  return (isShutterPriorityMode() || isISOPriorityMode());
}

bool FlashMgrM::isShutterPriorityMode() {
  return (mCapInfo.manualExposureTime != -1) &&
         (mCapInfo.manualSensitivity == -1);
}

bool FlashMgrM::isISOPriorityMode() {
  return (mCapInfo.manualExposureTime == -1) &&
         (mCapInfo.manualSensitivity != -1);
}

void FlashMgrM::switchManualExposureSetting(int* exp,
                                            int* iso,
                                            const int mExp,
                                            const int mIso) {
  int expLevel = (*exp) * (*iso);
  if (mExp == -1 && mIso != -1 && mIso != 0) {
    *iso = mIso;
    *exp = expLevel / mIso;
  } else if (mIso == -1 && mExp != -1 && mExp != 0) {
    *exp = mExp;
    *iso = expLevel / mExp;
  }
}

int FlashMgrM::setSubFlashState(int state) {
  if (mCapInfo.subFlashState != state) {
    logI("setSubFlashState(): state(%d).", mCapInfo.subFlashState);
    mCapInfo.subFlashState = state;
  }
  return 0;
}

int FlashMgrM::getSubFlashState() {
  logD("getSubFlashState(): state(%d).", mCapInfo.subFlashState);
  return mCapInfo.subFlashState;
}

int FlashMgrM::cctToRgb(int32_t i4AWBCCT) {
  double tmpcalc = 0;
  unsigned char R, G, B;
  unsigned int cct = (unsigned int)i4AWBCCT;
  R = G = B = 0;
  logI("[%s]cct = %d", __FUNCTION__, cct);
  cct = cct / 100;
  // Calc R
  if (cct <= 66) {
    R = 255;
  } else {
    tmpcalc = cct - 60;
    tmpcalc = 329.698727446 * pow(tmpcalc, -0.1332047592);
    R = (unsigned char)tmpcalc;
    if (R > 255)
      R = 255;
  }
  // Calc G
  if (cct <= 66) {
    tmpcalc = cct;
    tmpcalc = 99.4708025861 * log(tmpcalc) - 161.1195681661;
    G = (unsigned char)tmpcalc;
    if (G > 255)
      G = 255;
  } else {
    tmpcalc = cct - 60;
    tmpcalc = 288.1221695283 * pow(tmpcalc, -0.0755148492);
    G = (unsigned char)tmpcalc;
    if (G > 255)
      G = 255;
  }
  // Calc B
  if (cct >= 66) {
    B = 255;
  } else {
    if (cct <= 19) {
      B = 0;
    } else {
      tmpcalc = cct - 10;
      tmpcalc = 138.5177312231 * log(tmpcalc) - 305.0447927307;
      B = (unsigned char)tmpcalc;
      if (B > 255)
        B = 255;
    }
  }

  m_i4Panel_rgb =
      (0xff) << 24 | (R & 0xff) << 16 | (G & 0xff) << 8 | (B & 0xff);
  logI("[%s] R = %x G = %x B = %x Panel RGB = %x", __FUNCTION__, R, G, B,
       m_i4Panel_rgb);
  return 0;
}

int FlashMgrM::getPanelRgb(void) {
  if ( 0 == m_i4Panel_rgb)
      m_i4Panel_rgb = 0xffffffff;

  logD("[%s] Panel RGB = %x", __FUNCTION__, m_i4Panel_rgb);
  return m_i4Panel_rgb;
}

void FlashMgrM::allocFlashOnAAOBuffer() {
  FlashPlatformAdapter::getInstance(mSensorIdx)->allocateFlashOnAAOBuffer();
}

void FlashMgrM::freeFlashOnAAOBuffer() {
  FlashPlatformAdapter::getInstance(mSensorIdx)->freeFlashOnAAOBuffer();
}

void FlashMgrM::setFlashOnAAOBuffer(const void *buf) {
  FlashPlatformAdapter::getInstance(mSensorIdx)->setFlashOnAAOBuffer(buf);
}

void* FlashMgrM::getFlashOnAAOBuffer() {
  return FlashPlatformAdapter::getInstance(mSensorIdx)->getFlashOnAAOBuffer();
}

void FlashMgrM::getPreFlashSpeedUpParameter(PreFlashSpeedUpParameter& param) {
  param.model[0].distance_cm = 50;
  param.model[0].func.min = -3.71;
  param.model[0].func.max = 0;
  param.model[0].func.slope = 0.0379;
  param.model[0].func.offset = -2.771;
  param.model[1].distance_cm = 100;
  param.model[1].func.min = -2.67;
  param.model[1].func.max = 0;
  param.model[1].func.slope = 0.0298;
  param.model[1].func.offset = -1.853;
  param.model[2].distance_cm = 200;
  param.model[2].func.min = -1.848;
  param.model[2].func.max = 0;
  param.model[2].func.slope = 0.0252;
  param.model[2].func.offset = -1.243;
}

void FlashMgrM::calculatePreFlashSpeedUpEv(const PreFlashSpeedUpInput in,
                                           PreFlashSpeedUpOutput& out) {
  /* Save PreFlashSpeedUpDumpInfo */
  if (!(mSpeedUpDumpInfo.in_last.flash_enable) && in.flash_enable) {
    memcpy(&(mSpeedUpDumpInfo.in_flash_off), &(mSpeedUpDumpInfo.in_last),
           sizeof(PreFlashSpeedUpInput));
  } else if (mSpeedUpDumpInfo.in_last.flash_enable && !(in.flash_enable)) {
    memcpy(&(mSpeedUpDumpInfo.in_flash_on), &(mSpeedUpDumpInfo.in_last),
           sizeof(PreFlashSpeedUpInput));
  }
  memcpy(&(mSpeedUpDumpInfo.in_last), &in, sizeof(PreFlashSpeedUpInput));

  if (in.flash_enable)
    return;

  int delta_ev_x1000 = 0;
  delta_ev_x1000 = PROPERTY_GET(PROP_FLASH_SPEED_UP_EV, 0);

  if (delta_ev_x1000 == 0) {
    ClampedLinearModel model_lower, model_upper;
    float distance_lower, distance_upper;
    float delta_ev_lower, delta_ev_upper;
    float delta_ev_output;

    model_lower =
      (in.distance_cm < in.param.model[1].distance_cm)? in.param.model[0]:
      (in.distance_cm < in.param.model[2].distance_cm)? in.param.model[1]:
      in.param.model[2];
    model_upper =
      (in.distance_cm > in.param.model[1].distance_cm)? in.param.model[2]:
      (in.distance_cm > in.param.model[0].distance_cm)? in.param.model[1]:
      in.param.model[0];
    distance_lower = model_lower.distance_cm;
    distance_upper = model_upper.distance_cm;
    delta_ev_lower = std::clamp(
      in.real_lv_x10 * model_lower.func.slope + model_lower.func.offset,
      model_lower.func.min, model_lower.func.max);
    delta_ev_upper = std::clamp(
      in.real_lv_x10 * model_upper.func.slope + model_upper.func.offset,
      model_upper.func.min, model_upper.func.max);

    if (distance_lower == distance_upper) {
      delta_ev_output = delta_ev_lower;
    } else {
      delta_ev_output = interpLine(distance_lower, delta_ev_lower,
        distance_upper, delta_ev_upper, in.distance_cm);
    }
    out.speedup_ev = in.current_ev - delta_ev_output;
  } else {
    out.speedup_ev = in.current_ev + delta_ev_x1000 / 1000.0;
  }

  logD("[%s] dist/LV(%f/%d), in/out EV(%f/%f)", __FUNCTION__,
       in.distance_cm, in.real_lv_x10, in.current_ev, out.speedup_ev);
  return;
}

#define CANONICAL_FILE_LENGTH 500
void FlashMgrM::dumpPreFlashSpeedUpInfo() {
  int pfBmpEn = 0;
  int ret = 0;
  pfBmpEn = PROPERTY_GET(PROP_FLASH_PF_BMP_EN, 0);
  if (pfBmpEn) {
    FILE *fp;
    char in_filename[CANONICAL_FILE_LENGTH];
    char dumpFile[128];
    ret = snprintf(dumpFile, sizeof(dumpFile), "%s/speedup_info_%03d.txt",
                   FLASH_BMP_DATA_PATH, mDebugSceneCnt);
    if (ret < 0) {
      logE("snprintf failed error(%s).", strerror(errno));
    }

    _get_canonical_filepath(dumpFile, in_filename, CANONICAL_FILE_LENGTH);
    fp = fopen(in_filename, "wb");
    if (!fp) {
      logE("fopen failed error(%s).", strerror(errno));
        return;
    }
    ret = fprintf(fp, "%f, %d, %f, %d, // Flash-Off\n",
                  mSpeedUpDumpInfo.in_flash_off.distance_cm,
                  mSpeedUpDumpInfo.in_flash_off.real_lv_x10,
                  mSpeedUpDumpInfo.in_flash_off.current_ev,
                  mSpeedUpDumpInfo.in_flash_off.request_id);
    if (ret < 0) {
      logE("snprintf failed error(%s).", strerror(errno));
    }
    ret = fprintf(fp, "%f, %d, %f, %d, // Flash-On\n",
                  mSpeedUpDumpInfo.in_flash_on.distance_cm,
                  mSpeedUpDumpInfo.in_flash_on.real_lv_x10,
                  mSpeedUpDumpInfo.in_flash_on.current_ev,
                  mSpeedUpDumpInfo.in_flash_on.request_id);
    if (ret < 0) {
      logE("snprintf failed error(%s).", strerror(errno));
    }
    ret = fclose(fp);
    if (ret == EOF) {
        logE("fclose error(%d).", ret);
    }
  }
  return;
}

void FlashMgrM::setAAOHistogramData(const void *buf) {
  int i = 0;
  aaa_stat_raw_data* aaaStatRawData =
    const_cast<aaa_stat_raw_data*>
    (reinterpret_cast<const aaa_stat_raw_data*>(buf));

  for (i = 0; i < AAHO_MAX_BINS; i++) {
    mAlgoAAOHistogram.histRgbLe[i]      = aaaStatRawData->aaho.hist_rgb_le[i];
    mAlgoAAOHistogram.histYLe[i]        = aaaStatRawData->aaho.hist_y_le[i];
    mAlgoAAOHistogram.histCentralYLe[i] =
      aaaStatRawData->aaho.hist_central_y_le[i];
    mAlgoAAOHistogram.histRgbSe[i]      = aaaStatRawData->aaho.hist_rgb_se[i];
    mAlgoAAOHistogram.histYSe[i]        = aaaStatRawData->aaho.hist_y_se[i];
    mAlgoAAOHistogram.histCentralYSe[i] =
      aaaStatRawData->aaho.hist_central_y_se[i];
  }

  mAlgoAAOHistogram.histCntRgbLe      = aaaStatRawData->aaho.hist_cnt_rgb_le;
  mAlgoAAOHistogram.histCntYLe        = aaaStatRawData->aaho.hist_cnt_y_le;
  mAlgoAAOHistogram.histCntCentralYLe =
    aaaStatRawData->aaho.hist_cnt_central_y_le;
  mAlgoAAOHistogram.histCntRgbSe      = aaaStatRawData->aaho.hist_cnt_rgb_se;
  mAlgoAAOHistogram.histCntYSe        = aaaStatRawData->aaho.hist_cnt_y_se;
  mAlgoAAOHistogram.histCntCentralYSe =
    aaaStatRawData->aaho.hist_cnt_central_y_se;
}

void FlashMgrM::calculateFlashAwb() {
  if (mAlgoExpPara.duty == -1 || mFlashAwbWeight == 0 ||
      mPreFlashOffGain.i4R == 0 ||
      mPreFlashOffGain.i4G == 0 ||
      mPreFlashOffGain.i4B == 0) {
    logE("[%s] flash duty (%d) flash weight(%d) flash off gain(%d,%d,%d)",
         __FUNCTION__, mAlgoExpPara.duty, mFlashAwbWeight,
         mPreFlashOffGain.i4R, mPreFlashOffGain.i4G, mPreFlashOffGain.i4B);
    return;
  }

  FlashCalibrationData claibrationData;
  FlashCaliDBDataType caliDBDataType = FLASHCALI_DB_DATA;
  FlashAlgoAdapter::getInstance(mSensorIdx)->getFlashCaliDB(&caliDBDataType,
    &claibrationData);
  int16_t flashOnRgain = claibrationData.flashWBGain[mAlgoExpPara.duty * 2];
  int16_t flashOnBgain = claibrationData.flashWBGain[mAlgoExpPara.duty * 2 + 1];

  if (flashOnRgain == 0 || flashOnBgain == 0) {
    logE("[%s] flash on gain(%d,%d,%d)",
         __FUNCTION__, flashOnRgain, 512, flashOnBgain);
    return;
  }

  mAwbSetting.flash_awb_gain.i4R =
    (mPreFlashOffGain.i4R * (100 - mFlashAwbWeight) +
    flashOnRgain * mFlashAwbWeight) / 100;
  mAwbSetting.flash_awb_gain.i4G =
    (mPreFlashOffGain.i4G * (100 - mFlashAwbWeight) +
    512 * mFlashAwbWeight) / 100;
  mAwbSetting.flash_awb_gain.i4B =
    (mPreFlashOffGain.i4B * (100 - mFlashAwbWeight) +
    flashOnBgain * mFlashAwbWeight) / 100;
  mAwbSetting.updateCaptureParams = 1;
  mAwbSetting.updatePreviewParams = 0;

  mDumpFlashDuty = mAlgoExpPara.duty;
  mDumpFlashAwbWeight = mFlashAwbWeight;
  mDumpPreFlashOnGain.i4R = flashOnRgain;
  mDumpPreFlashOnGain.i4G = 512;
  mDumpPreFlashOnGain.i4B = flashOnBgain;
  memcpy(&mDumpPreFlashOffGain, &mPreFlashOffGain, sizeof(flash_awb_gain_t));
  memcpy(&mDumpResultFlashGain, &mAwbSetting.flash_awb_gain,
         sizeof(flash_awb_gain_t));

  logI("[%s] "
       "flash off gain(%d,%d,%d) "
       "flash on gain(%d,%d,%d) "
       "flash duty(%d) flash weight(%d) "
       "flash awb gain(%d,%d,%d)",
       __FUNCTION__,
       mPreFlashOffGain.i4R, mPreFlashOffGain.i4G, mPreFlashOffGain.i4B,
       flashOnRgain, 512, flashOnBgain,
       mAlgoExpPara.duty, mFlashAwbWeight,
       mAwbSetting.flash_awb_gain.i4R,
       mAwbSetting.flash_awb_gain.i4G,
       mAwbSetting.flash_awb_gain.i4B);
}

void FlashMgrM::calculateAiFlashAwb() {
  if (mAiFlashDuty == -1 || mAiFlashAwbWeight == 0 ||
      mPreFlashOffGain.i4R == 0 ||
      mPreFlashOffGain.i4G == 0 ||
      mPreFlashOffGain.i4B == 0) {
    logE("[%s] flash duty(%d) flash weight(%d) flash off gain(%d,%d,%d)",
         __FUNCTION__, mAiFlashDuty, mAiFlashAwbWeight,
         mPreFlashOffGain.i4R, mPreFlashOffGain.i4G, mPreFlashOffGain.i4B);
    return;
  }

  FlashCalibrationData claibrationData;
  FlashCaliDBDataType caliDBDataType = FLASHCALI_DB_DATA;
  FlashAlgoAdapter::getInstance(mSensorIdx)->getFlashCaliDB(&caliDBDataType,
    &claibrationData);
  int16_t aiFlashOnRgain = claibrationData.flashWBGain[mAiFlashDuty* 2];
  int16_t aiFlashOnBgain = claibrationData.flashWBGain[mAiFlashDuty * 2 + 1];

  if (aiFlashOnRgain == 0 || aiFlashOnBgain == 0) {
    logE("[%s] flash on gain(%d,%d,%d)",
         __FUNCTION__, aiFlashOnRgain, 512, aiFlashOnBgain);
    return;
  }

  mAwbSetting.ai_flash_awb_gain.i4R =
    (mPreFlashOffGain.i4R * (100 - mAiFlashAwbWeight) +
    aiFlashOnRgain * mAiFlashAwbWeight) / 100;
  mAwbSetting.ai_flash_awb_gain.i4G =
    (mPreFlashOffGain.i4G * (100 - mAiFlashAwbWeight) +
    512 * mAiFlashAwbWeight) / 100;
  mAwbSetting.ai_flash_awb_gain.i4B =
    (mPreFlashOffGain.i4B * (100 - mAiFlashAwbWeight) +
    aiFlashOnBgain * mAiFlashAwbWeight) / 100;
  mAwbSetting.updateAiCaptureParams = 1;
  mAwbSetting.updateAiPreviewParams = 0;

  mDumpFlashDuty = mAiFlashDuty;
  mDumpFlashAwbWeight = mAiFlashAwbWeight;
  mDumpPreFlashOnGain.i4R = aiFlashOnRgain;
  mDumpPreFlashOnGain.i4G = 512;
  mDumpPreFlashOnGain.i4B = aiFlashOnBgain;
  memcpy(&mDumpPreFlashOffGain, &mPreFlashOffGain, sizeof(flash_awb_gain_t));
  memcpy(&mDumpResultFlashGain, &mAwbSetting.ai_flash_awb_gain,
         sizeof(flash_awb_gain_t));

  logI("[%s] "
       "flash off gain(%d,%d,%d) "
       "flash on gain(%d,%d,%d) "
       "flash duty(%d) flash weight(%d) "
       "flash awb gain(%d,%d,%d)",
       __FUNCTION__,
       mPreFlashOffGain.i4R, mPreFlashOffGain.i4G, mPreFlashOffGain.i4B,
       aiFlashOnRgain, 512, aiFlashOnBgain,
       mAiFlashDuty, mAiFlashAwbWeight,
       mAwbSetting.ai_flash_awb_gain.i4R,
       mAwbSetting.ai_flash_awb_gain.i4G,
       mAwbSetting.ai_flash_awb_gain.i4B);
}

void FlashMgrM::resetFlashAwb() {
  memset(&mPreFlashOnGain, 0, sizeof(flash_awb_gain_t));
  memset(&mPreFlashOffGain, 0, sizeof(flash_awb_gain_t));

  mAiFlashDuty = -1;
  mFlashAwbWeight = 0;
  mAiFlashAwbWeight = 0;
  mResetFlashAwb = 0;

  mAwbSetting.updatePreviewParams = 0;
  mAwbSetting.updateCaptureParams = 0;
  mAwbSetting.updateAiPreviewParams = 0;
  mAwbSetting.updateAiCaptureParams = 0;

  logI("[%s]", __FUNCTION__);
}

bool FlashMgrM::isExpTableValid(const ae_exposure_setting_table& table) {
  if (table.cnt == 0) {
    logI("[%s] expTable cnt is 0", __FUNCTION__);
    return false;
  }
  return true;
}

int32_t FlashMgrM::SendFlashCtrl(eFlashCtrl ctrl_enum,
                                 void* ctrl_in, int size_in,
                                 void* ctrl_out, int size_out) {
  flash_Group* group_in = reinterpret_cast<flash_Group*>(ctrl_in);
  flash_Group* group_out = reinterpret_cast<flash_Group*>(ctrl_out);
  switch (ctrl_enum) {
    case FlashCtrl_Init:
      Init(*reinterpret_cast<flash_init_info*>(group_in->units->data));
      break;
    case FlashCtrl_Uninit:
      Uninit();
      break;
    case FlashCtrl_Start:
      Start(*reinterpret_cast<flash_start_info*>(group_in->units->data));
      break;
    case FlashCtrl_Stop:
      Stop();
      break;
    case FlashCtrl_Config:
      Config(*reinterpret_cast<flash_config_info*>(group_in->units->data));
      break;
    case FlashCtrl_LightWeightReConfig:
      LightWeightReConfig(
          *reinterpret_cast<flash_config_info*>(group_in->units->data));
      break;
    case FlashCtrl_SetParam:
      SetParam(*reinterpret_cast<flash_input_info*>(group_in->units->data));
      break;
    case FlashCtrl_DoPreCalc:
      DoPreCalc(*reinterpret_cast<flash_calc_info*>(group_in->units->data));
      break;
    case FlashCtrl_DoCalc:
      DoCalc(*reinterpret_cast<flash_calc_info*>(group_in->units->data));
      break;
    case FlashCtrl_GetResult:
      GetResult(reinterpret_cast<std::vector<uint8_t>*>(group_in->units->data));
      break;
    default:
      break;
  }
  return 0;
}
