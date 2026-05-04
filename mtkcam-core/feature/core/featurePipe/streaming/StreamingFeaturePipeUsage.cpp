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

#include "featurePipe/streaming/StreamingFeaturePipeUsage.h"

// #include <camera_custom_dualzoom.h>
// #include <camera_custom_eis.h>

#include <algorithm>
#include <vector>

#include "mtkcam-interfaces/feature/mcnr/MCNRRule.h"
#include "mtkcam-interfaces/feature/mcnr/MCNRPlatform.h"
#include "mtkcam-interfaces/feature/eis/eis_ext.h"
#include "mtkcam-interfaces/feature/fsc/fsc_defs.h"
#include "mtkcam-interfaces/feature/stereo/StereoCamEnum.h"
#include "mtkcam-interfaces/thirdparty/plugin/TPICustomInfo.h"
#include "mtkcam-interfaces/thirdparty/mtk/mtk_feature_type.h"

#include "StreamingFeaturePipe.h"

// draft, just for offline fov debug

#define PIPE_CLASS_TAG "PipeUsage"
#define PIPE_TRACE TRACE_STREAMING_FEATURE_USAGE
#include "featurePipe/core/include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

typedef IStreamingFeaturePipe::UsageHint UsageHint;
#define P2A_TOTAL_PATH_NUM 3  // general, physical, large
#define MAX_P2S_PENDING_REQ_BUDGET 25
#define MIN_P2A_TUNING_BUF_NUM 4

MCNR::DSMode toDsMode(unsigned mode) {
  switch (mode) {
    case 0:   return MCNR::DSMode::UNKNOWN;
    case 1:   return MCNR::DSMode::D2;
    case 2:   return MCNR::DSMode::D4;
    case 3:   return MCNR::DSMode::D42;
    case 4:   return MCNR::DSMode::OFF;
    default:  return MCNR::DSMode::UNKNOWN;
  }
}

StreamingFeaturePipeUsage::StreamingFeaturePipeUsage() {}

StreamingFeaturePipeUsage::StreamingFeaturePipeUsage(const UsageHint& hint,
                                                     MUINT32 sensorIndex)
    : mUsageHint(hint),
      mStreamingSize(mUsageHint.mStreamingSize),
      mExtStreamingSize(mUsageHint.mExtStreamingSize),
      mDisplaySize(mUsageHint.mOutCfg.mDisplaySize),
      mAISSMode(mUsageHint.mAISSMode),
      mAISegMode(mUsageHint.mAISegMode),
      mProvideStt(mUsageHint.mProvideStt),
      mFSCMode(mUsageHint.mFSCMode),
      mDualMode(mUsageHint.mDualMode),
      mSensorID(sensorIndex),
      mOutCfg(mUsageHint.mOutCfg),
      mNumSensor(mUsageHint.mAllSensorIDs.size()),
      mSecType(hint.mSecType),
      mForceEarlyVSS(hint.mUseEarlyVSS),
      mGroupInMap(mUsageHint.mGroupInMap),
      mUseScenarioRecorder(mUsageHint.mUseScenarioRecorder),
      mSupportStagger(mUsageHint.mSupportStagger) {
  if (mUsageHint.mMode == IStreamingFeaturePipe::USAGE_DEFAULT) {
    mUsageHint.mMode = IStreamingFeaturePipe::USAGE_FULL;
  }

  // remove future
  mUseP2G = getInitP2G();
  mUseGroupSync = getPropertyValue(KEY_FORCE_GROUP_SYNC, VAL_FORCE_GROUP_SYNC);
  mUseHwGroupSync =
      getPropertyValue(KEY_FORCE_HW_GROUP_SYNC, VAL_FORCE_HW_GROUP_SYNC);
  mVendorDebug = getPropertyValue(KEY_DEBUG_TPI, 0);
  mVendorLog = getPropertyValue(KEY_DEBUG_TPI_LOG, VAL_DEBUG_TPI_LOG);
  mFovaDebug = getPropertyValue(KEY_DEBUG_TPI_FOVA, 0);
  mVendorErase = getPropertyValue(KEY_DEBUG_TPI_ERASE, 0);
  mForceMCNRDsMode = getPropertyValue(KEY_FORCE_MCNR_DSMODE, 0);
  mForceMCNRLayer = getPropertyValue(KEY_FORCE_MCNR_LAYER, 0);
  mForceMCNRZoom = getPropertyValue(KEY_FORCE_MCNR_ZOOM, VAL_MCNR_ZOOM);
  mForceMEOnePass = getPropertyValue(KEY_FORCE_MCNR_ME_ONE_PASS, MFALSE);
  mMCNRInkMode = getPropertyValue(KEY_FORCE_MCNR_INKMODE, VAL_MCNR_INKMODE);
  mIsAIInkMode = getPropertyValue(KEY_FORCE_MCNR_AI_INKMODE,
                                  VAL_MCNR_AI_INKMODE);
  mProbeDL = getPropertyValue(KEY_FORCE_MCNR_PROBE_DL, VAL_MCNR_PROBE_DL);
  mForceIMG3O = getPropertyValue(KEY_FORCE_IMG3O, VAL_FORCE_IMG3O);
  mSupportSlaveNR = getPropertyValue(KEY_ENABLE_SLAVENR, VAL_ENABLE_SLAVE_NR);
  mForceWarpP = getPropertyValue(KEY_FORCE_WARP_P, VAL_FORCE_WARP_P);
  mForceWarpR = getPropertyValue(KEY_FORCE_WARP_R, VAL_FORCE_WARP_R);
  mForceVmdpP = getPropertyValue(KEY_FORCE_VMDP_P, VAL_FORCE_VMDP_R);
  mForceVmdpR = getPropertyValue(KEY_FORCE_VMDP_R, VAL_FORCE_VMDP_R);
  mForceBypassVmdp =
      getPropertyValue(KEY_FORCE_BYPASS_VMDP, VAL_FORCE_BYPASS_VMDP);
  mForceEarlyWarpEnq =
      getPropertyValue(KEY_FORCE_EARLY_WARP_ENQ, VAL_FORCE_EARLY_WARP_ENQ);
  mSupportPhysicalNR =
      getPropertyValue(KEY_ENABLE_PHYSICAL_NR, VAL_ENABLE_PHYSICAL_NR);
  mEncodePreviewBuf =
      getPropertyValue(KEY_DEBUG_ENCODE_PREVIEW, VAL_DEBUG_ENCODE_PREVIEW);

  MINT32 forceUFO = getPropertyValue(KEY_FORCE_UFO, NO_FORCE);
  mEnableUFBCYUV = ((forceUFO != FORCE_OFF) &&
                    (mUsageHint.mEnableUFBCYUV || (forceUFO == FORCE_ON)))
                       ? MTRUE
                       : MFALSE;
  mForceUFO_IMG3O = getPropertyValue(KEY_FORCE_UFO_IMG3O, NO_FORCE);
  mForceUFO_IMG3O = getPropertyValue(KEY_FORCE_UFO_IMG3O, NO_FORCE);
  mForceClearF0 = getPropertyValue(KEY_FORCE_CLEAR_F0, VAL_FORCE_CLEAR_F0);
  mForceClearF1 = getPropertyValue(KEY_FORCE_CLEAR_F1, VAL_FORCE_CLEAR_F1);
  mForceClearME = getPropertyValue(KEY_FORCE_CLEAR_ME, VAL_FORCE_CLEAR_ME);
  mForceCost = getPropertyValue(KEY_FORCE_COST, VAL_FORCE_COST_DEFAULT);
  mForceCostLevel =
      getPropertyValue(KEY_FORCE_COST_LEVEL, VAL_FORCE_COST_LEVEL);
  mForceCostThreshold =
      getPropertyValue(KEY_FORCE_COST_THRESHOLD, VAL_FORCE_COST_THRESHOLD);
  mForceCostInterval0 =
      getPropertyValue(KEY_FORCE_COST_INTERVAL0, VAL_FORCE_COST_INTERVAL0);
  mForceCostInterval1 =
      getPropertyValue(KEY_FORCE_COST_INTERVAL1, VAL_FORCE_COST_INTERVAL1);
  mForceCostInterval2 =
      getPropertyValue(KEY_FORCE_COST_INTERVAL2, VAL_FORCE_COST_INTERVAL2);
  mDrawCostWPE =
      getPropertyValue(KEY_DEBUG_DRAW_COST_WPE, VAL_DEBUG_DRAW_COST_WPE);

  switch (mUsageHint.mMode) {
    case IStreamingFeaturePipe::USAGE_P2A_FEATURE:
      mPipeFunc = PIPE_USAGE_EIS | PIPE_USAGE_VENDOR;
      mP2AMode = P2A_MODE_FEATURE;
      break;
    case IStreamingFeaturePipe::USAGE_FULL:
      mPipeFunc = PIPE_USAGE_EIS | PIPE_USAGE_EARLY_DISPLAY | PIPE_USAGE_VENDOR;
      mP2AMode = P2A_MODE_FEATURE;
      break;
    case IStreamingFeaturePipe::USAGE_STEREO_EIS:
      mPipeFunc = PIPE_USAGE_EIS;
      mP2AMode = P2A_MODE_BYPASS;
      break;
    case IStreamingFeaturePipe::USAGE_BATCH_SMVR:
      mPipeFunc = PIPE_USAGE_SMVR;
      mP2AMode = mUseP2G ? P2A_MODE_FEATURE : P2A_MODE_DISABLE;
      break;
    case IStreamingFeaturePipe::USAGE_P2A_PASS_THROUGH:
    default:
      mPipeFunc = PIPE_USAGE_VENDOR;
      mP2AMode = P2A_MODE_NORMAL;
      break;
  }

  for (MUINT32 sensor : mUsageHint.mAllSensorIDs) {
    mAllSensorIDs.emplace_back(SENSOR_ID(sensor));
  }
  updateOutSize(hint.mOutSizeVector);
  calScaledDisp();
}

MVOID StreamingFeaturePipeUsage::config(const TPIMgr* mgr) {
  mTPIUsage.config(mgr);

  checkTPICfg();
  setTPIOEntrySet();
  mSupportSharedInput =
      (!supportTPI(TPIOEntry::YUV) && !supportTPI(TPIOEntry::YUV_R)) ||
      mTPIUsage.use(TPIOEntry::YUV, TPIOUse::SHARED_INPUT) ||
      mTPIUsage.use(TPIOEntry::YUV_R, TPIOUse::SHARED_INPUT);
  MY_LOGI(
      "config usage : mSuppoRtSharedInput(%d), supportSlaveNR(%d), "
      "supportPhysicalNR(%d), mcnr force mode(%d), layer(%d), "
      "ink(%d), AIInk(%d), probeDL(%d), forceEarlyVSS(%d) ",
      mSupportSharedInput, supportSlaveNR(), supportPhysicalNR(),
      mForceMCNRDsMode, mForceMCNRLayer, mMCNRInkMode, mIsAIInkMode, mProbeDL,
      mForceEarlyVSS);
}

MVOID StreamingFeaturePipeUsage::setDivUsage(const DivUsage& divUsage) {
  mDivUsage = divUsage;
  mSupportExtraBufDiv = isScaledDispBuf() || (isDivBeforeP2_PR() && has4K2K());
  MY_LOGI(
      "div usage : mSupportExtraBufDiv(%d), isScaledDispBuf(%d), "
      "isDivBeforeP2_PR(%d), 4k2k(%d)",
      mSupportExtraBufDiv, isScaledDispBuf(), isDivBeforeP2_PR(), has4K2K());
}

MVOID StreamingFeaturePipeUsage::setExtraHint() {
  bool canEarlyWarpEnq = supportWarpNode() &&
                         !(supportTPI(TPIOEntry::YUV) ||
                           supportTPI(TPIOEntry::YUV_R));
  mCanEarlyWarpEnq = (mForceEarlyWarpEnq != -1) ? mForceEarlyWarpEnq :
                                                  canEarlyWarpEnq;
  MY_LOGI("mCanEarlyWarpEnq(%d/force(%d))",
          mCanEarlyWarpEnq, mForceEarlyWarpEnq);
}

MVOID StreamingFeaturePipeUsage::refineTPIUsage() {
  if (isScaledDispBuf() && isDivOnP2()) {
    MY_LOGI("Remove TPI custom change of size!");
    mTPIUsage.removeTPIUse(TPIOEntry::YUV, TPIOUse::INPUT_CROP);
    mTPIUsage.removeTPIUse(TPIOEntry::YUV, TPIOUse::CUSTOM_SIZE);
    mTPIUsage.resetTPICustomSize(TPIOEntry::YUV);
  }
}

MVOID StreamingFeaturePipeUsage::checkTPICfg() {
  MBOOL notUsedTPI_R = (!isVideoMode() ||
                        support3rdVSDoF() || supportNonInlineEIS());
  if (notUsedTPI_R && supportTPI(TPIOEntry::YUV_R)) {
    MY_LOGW("Capture/MultiZoom mode: Don't support TPI record path");
    mTPIUsage.removeTPIEntry(TPIOEntry::YUV_R);
  }
  // MTK_EIS case
  if (supportEISNode()) {
    if (supportTPI_EIS()) {
      MY_LOGW("MTK EIS is running, TPI EIS need shut down.");
      mTPIUsage.removeTPIEntry(TPIOEntry::YUV);
    }
    if (supportMultiTPI_EIS()) {
      MY_LOGW("MTK EIS is running, Multithread TPI EIS Rec need shut down.");
      mTPIUsage.removeTPIEntry(TPIOEntry::YUV_R);
    }
    if (supportQueueTPI()) {
      MY_LOGW("MTK EIS is running, Pre TPI EIS need shut down.");
      mTPIUsage.removeTPIEntry(TPIOEntry::PRE_YUV);
    }
  }
  // 4K60 case
  if (has4K2K() && support60FPS()) {
    if (supportTPI_EIS()) {
      MY_LOGW("4K60 is running, TPI EIS need shut down.");
      mTPIUsage.removeTPIEntry(TPIOEntry::YUV);
    }
  }
  if (supportPreTPINonInlineEIS()) {
    if (supportTPIWarp(TPIOEntry::YUV)) {
      mTPIUsage.removeTPIEntry(TPIOEntry::YUV);
    }
    if (supportTPIWarp(TPIOEntry::YUV_R)) {
      mTPIUsage.removeTPIEntry(TPIOEntry::YUV_R);
    }
    MY_LOGW("PreTPI Noninline can't be existent with PostTPI Warp");
  }
  if (supportBokeh()) {
    MY_LOGW("VSDoF Don't support yuvR");
    mTPIUsage.removeTPIEntry(TPIOEntry::YUV_R);
  }
}

MVOID StreamingFeaturePipeUsage::setTPIOEntrySet() {
  mSupportTPIOEntrySet.clear();
  if (mTPIUsage.useEntry(TPIOEntry::YUV)) {
    mSupportTPIOEntrySet.insert(TPIOEntry::YUV);
  }
  if (mTPIUsage.useEntry(TPIOEntry::PRE_YUV)) {
    mSupportTPIOEntrySet.insert(TPIOEntry::PRE_YUV);
  }
  if (mTPIUsage.useEntry(TPIOEntry::YUV_R)) {
    mSupportTPIOEntrySet.insert(TPIOEntry::YUV_R);
  }
  if (mTPIUsage.useEntry(TPIOEntry::ASYNC)) {
    mSupportTPIOEntrySet.insert(TPIOEntry::ASYNC);
  }
  if (mTPIUsage.useEntry(TPIOEntry::APP_DISP)) {
    mSupportTPIOEntrySet.insert(TPIOEntry::APP_DISP);
  }
  if (mTPIUsage.useEntry(TPIOEntry::APP_REC)) {
    mSupportTPIOEntrySet.insert(TPIOEntry::APP_REC);
  }
}

MBOOL StreamingFeaturePipeUsage::isISP7HW() const {
  return MFALSE;
}

MBOOL StreamingFeaturePipeUsage::supportDepthP2() const {
  return MFALSE;
}

MBOOL StreamingFeaturePipeUsage::supportSMP2() const {
  return !!(mPipeFunc & PIPE_USAGE_SMVR);
}

MBOOL StreamingFeaturePipeUsage::useGroupSync() const {
  return mUseGroupSync;
}

MBOOL StreamingFeaturePipeUsage::useHwGroupSync() const {
  return mUseHwGroupSync;
}

MBOOL StreamingFeaturePipeUsage::supportLargeOut() const {
  return mOutCfg.mHasLarge;
}
MBOOL StreamingFeaturePipeUsage::supportPhysicalOut() const {
  return mOutCfg.mHasPhysical;
}

MBOOL StreamingFeaturePipeUsage::supportIMG3O() const {
#ifdef SUPPORT_IMG3O
  return MTRUE;
#else
  return MFALSE;
#endif
}

MBOOL StreamingFeaturePipeUsage::supportEISNode() const {
  return (mPipeFunc & PIPE_USAGE_EIS) &&
         (EIS_MODE_IS_EIS_30_ENABLED(mUsageHint.mEISInfo.mode) ||
          EIS_MODE_IS_EIS_22_ENABLED(mUsageHint.mEISInfo.mode));
}

MBOOL StreamingFeaturePipeUsage::supportWarpNode(SFN_HINT hint) const {
  MBOOL support = MFALSE;
  // run VMDP and bypass, need warpNode
  MBOOL bypassVMDP_P = supportBypassVMDP(SFN_HINT::PREVIEW);
  MBOOL bypassVMDP_R = supportBypassVMDP(SFN_HINT::RECORD);
  MBOOL preTPIpassWarp = supportPreTPINonInlineEIS();
  switch (hint) {
    case SFN_HINT::PREVIEW:
      support = mForceWarpP &&
                (supportPreviewEIS() || bypassVMDP_P || preTPIpassWarp);
      break;
    case SFN_HINT::RECORD:
      support = bypassVMDP_R ||
          (mForceWarpR && !!(getVideoSize().size()) &&
           supportEISNode() && supportEIS_Q()) ||
          (preTPIpassWarp && getTPIEISQueueSize(TPIOEntry::PRE_YUV) > 0);
      break;
    case SFN_HINT::TWIN:
      support = supportWarpNode(SFN_HINT::PREVIEW) &&
                supportWarpNode(SFN_HINT::RECORD);
      break;
    case SFN_HINT::NONE:
    default:
      support = supportWarpNode(SFN_HINT::PREVIEW) ||
                supportWarpNode(SFN_HINT::RECORD);
      break;
  }
  support = support && (!supportInlineEIS());

  return support;
}

MBOOL StreamingFeaturePipeUsage::supportExtraBufDiv() const {
  return mSupportExtraBufDiv;
}

MBOOL StreamingFeaturePipeUsage::supportEarlyVSS() const {
  return (isForceEarlyVSS() && isScaledDispBuf());
}

MBOOL StreamingFeaturePipeUsage::supportVMDPNode(SFN_HINT hint) const {
  MBOOL support = MFALSE;
  switch (hint) {
    case SFN_HINT::PREVIEW:
      support = mForceVmdpP && supportTPI(TPIOEntry::YUV);
      break;
    case SFN_HINT::RECORD:
      support = (mForceVmdpR && mTPIUsage.use(TPIOEntry::YUV, TPIOUse::DIV)) ||
                supportTPI(TPIOEntry::YUV_R);
      break;
    case SFN_HINT::TWIN:
      support = supportVMDPNode(SFN_HINT::PREVIEW) &&
                supportVMDPNode(SFN_HINT::RECORD);
      break;
    case SFN_HINT::NONE:
    default:
      support = supportVMDPNode(SFN_HINT::PREVIEW) ||
                supportVMDPNode(SFN_HINT::RECORD);
      break;
  }

  return support;
}

MBOOL StreamingFeaturePipeUsage::supportBypassVMDP(SFN_HINT hint) const {
  MBOOL support = MFALSE;
  MBOOL isTPIYuvMatch =
      (!supportTPISizeChange(TPIOEntry::YUV)) &&
      isSupportTPIFmt(TPIOEntry::YUV, NSImgStream::IMG_PORT_WPE_WPEI);
  MBOOL isTPIYuvRMatch =
      (!supportTPISizeChange(TPIOEntry::YUV_R)) &&
      isSupportTPIFmt(TPIOEntry::YUV_R, NSImgStream::IMG_PORT_WPE_WPEI);
  switch (hint) {
    case SFN_HINT::PREVIEW:
      support = supportVMDPNode(SFN_HINT::PREVIEW) && isTPIYuvMatch &&
                (supportTPIWarp(TPIOEntry::YUV) || supportPreTPINonInlineEIS()
                || (supportNonInlineEIS() && supportTPI(TPIOEntry::YUV)));
      break;
    case SFN_HINT::RECORD:
      support = supportVMDPNode(SFN_HINT::RECORD) &&
                ((supportTPI_EIS() && supportTPIWarp(TPIOEntry::YUV)) ||
                  supportPreTPINonInlineEIS() ||
                 (supportTPIWarp(TPIOEntry::YUV_R) && isTPIYuvRMatch));
      break;
    case SFN_HINT::TWIN:
      support = supportBypassVMDP(SFN_HINT::PREVIEW) &&
                supportBypassVMDP(SFN_HINT::RECORD);
      break;
    case SFN_HINT::NONE:
    default:
      support = supportBypassVMDP(SFN_HINT::PREVIEW) ||
                supportBypassVMDP(SFN_HINT::RECORD);
      break;
  }

  return support;
}

MBOOL StreamingFeaturePipeUsage::supportTPIAppNode(SFN_HINT hint) const {
  MBOOL support = MFALSE;
  switch (hint) {
    case SFN_HINT::PREVIEW:
      support = supportTPI(TPIOEntry::APP_DISP);
      break;
    case SFN_HINT::RECORD:
      support = supportTPI(TPIOEntry::APP_REC);
      break;
    case SFN_HINT::TWIN:
      support = supportTPIAppNode(SFN_HINT::PREVIEW) &&
                supportTPIAppNode(SFN_HINT::RECORD);
      break;
    case SFN_HINT::NONE:
    default:
      support = supportTPIAppNode(SFN_HINT::PREVIEW) ||
                supportTPIAppNode(SFN_HINT::RECORD);
      break;
  }

  return support;
}

MBOOL StreamingFeaturePipeUsage::supportAISS() const {
  return mAISSMode;
}

MBOOL StreamingFeaturePipeUsage::supportAISeg() const {
  return mAISegMode;
}

MBOOL StreamingFeaturePipeUsage::supportProvideStt() const {
  return mProvideStt;
}

MBOOL StreamingFeaturePipeUsage::supportTOFNode() const {
  return supportTOF();
}

MBOOL StreamingFeaturePipeUsage::supportP2ALarge() const {
  return mOutCfg.mHasLarge;
}

MBOOL StreamingFeaturePipeUsage::hasFHD() const {
  return isFHD(mStreamingSize) || isFHD(mExtStreamingSize);
}

MBOOL StreamingFeaturePipeUsage::has4K2K() const {
  return is4K2K(mStreamingSize) || is4K2K(mExtStreamingSize);
}

MBOOL StreamingFeaturePipeUsage::has8K4K() const {
  return is8K4K(mStreamingSize) || is8K4K(mExtStreamingSize);
}

MBOOL StreamingFeaturePipeUsage::support4K2K() const {
  return is4K2K(mStreamingSize);
}

MBOOL StreamingFeaturePipeUsage::support8K4K() const {
  return is8K4K(mStreamingSize);
}

MBOOL StreamingFeaturePipeUsage::support60FPS() const {
  return mUsageHint.mInCfg.mReqFPS == 60;
}

MUINT32 StreamingFeaturePipeUsage::getReqFPS() const {
  return mUsageHint.mInCfg.mReqFPS;
}

MUINT32 StreamingFeaturePipeUsage::getPrevFps() const {
  return mUsageHint.mInCfg.mPrevFps;
}

MBOOL StreamingFeaturePipeUsage::supportTimeSharing() const {
  return mP2AMode == P2A_MODE_TIME_SHARING;
}

MBOOL StreamingFeaturePipeUsage::supportP2AFeature() const {
  return mP2AMode == P2A_MODE_FEATURE;
}

MBOOL StreamingFeaturePipeUsage::supportBypassP2A() const {
  return mP2AMode == P2A_MODE_BYPASS;
}

MBOOL StreamingFeaturePipeUsage::supportP1YUVIn() const {
  return mUsageHint.mInCfg.mType == IStreamingFeaturePipe::InConfig::P1YUV_IN;
}

MBOOL StreamingFeaturePipeUsage::encodePreviewEIS() const {
  return mEncodePreviewBuf && supportPreviewEIS();
}

MBOOL StreamingFeaturePipeUsage::supportPreviewEIS() const {
  return mUsageHint.mEISInfo.previewEIS && supportEISNode();
}

MBOOL StreamingFeaturePipeUsage::supportEIS_Q() const {
  return mUsageHint.mEISInfo.supportQ && !encodePreviewEIS();
}

MBOOL StreamingFeaturePipeUsage::supportEIS_TSQ() const {
  return supportEIS_Q() && mUsageHint.mUseTSQ;
}

MBOOL StreamingFeaturePipeUsage::supportEIS_RQQ() const {
  return supportEIS_Q() && !mUsageHint.mUseTSQ;
}

MBOOL StreamingFeaturePipeUsage::supportTPI_TSQ() const {
  return supportTPI(TPIOEntry::YUV) && mUsageHint.mUseTSQ;
}

MBOOL StreamingFeaturePipeUsage::supportTPI_RQQ() const {
  return (supportTPI(TPIOEntry::YUV) || supportTPI(TPIOEntry::PRE_YUV)) &&
         !mUsageHint.mUseTSQ;
}

MBOOL StreamingFeaturePipeUsage::supportTPI_EIS() const {
  return mTPIUsage.use(TPIOEntry::YUV, TPIOUse::DIV);
}

MBOOL StreamingFeaturePipeUsage::supportMultiTPI_EIS() const {
  return supportTPI(TPIOEntry::YUV_R) &&
         mUsageHint.mTPICustomConfig.mPostTPI.mQueueCount > 0;
}

MBOOL StreamingFeaturePipeUsage::supportWPE() const {
  return MTRUE;
}

MBOOL StreamingFeaturePipeUsage::supportWarpCrop() const {
  return supportWPE() ? MTRUE : SUPPORT_GPU_CROP;
}

MBOOL StreamingFeaturePipeUsage::supportPreTPIWarping() const {
  return (mUsageHint.mTPICustomConfig.mPreTPIWarpRule ==
        NSCam::NSPipelinePlugin::ONP2Node) ||
        (mUsageHint.mTPICustomConfig.mPreTPIWarpRule ==
        NSCam::NSPipelinePlugin::ONWarpNode);
}

// Pre/Post plugin force setting
MBOOL StreamingFeaturePipeUsage::supportForceTPIReqInfo() const {
  return mUsageHint.mTPICustomConfig.mForceTPIReqInfo;
}

// PreTPI plugin used
MBOOL StreamingFeaturePipeUsage::supportTPIReqInfo() const {
  return (mUsageHint.mTPICustomConfig.mPreTPIWarpRule ==
        NSCam::NSPipelinePlugin::TOEIS) ||
        (mUsageHint.mTPICustomConfig.mPreTPIWarpRule ==
        NSCam::NSPipelinePlugin::TOPostTPI) ||
        supportForceTPIReqInfo();
}

MBOOL StreamingFeaturePipeUsage::supportInlineEIS() const {
  return mUsageHint.mMCNRProp.mInLine && supportEISNode();
}
// FHD
MBOOL StreamingFeaturePipeUsage::supportPreTPINonInlineEIS() const {
  return mUsageHint.mTPICustomConfig.mPreTPI.mIsRun &&
         mUsageHint.mTPICustomConfig.mPreTPI.mIsNeedWarp &&
         (mUsageHint.mTPICustomConfig.mPreTPIWarpRule ==
          NSCam::NSPipelinePlugin::ONWarpNode);
}

MBOOL StreamingFeaturePipeUsage::supportNonInlineEIS() const {
  return !mUsageHint.mMCNRProp.mInLine && supportEISNode();
}

MBOOL StreamingFeaturePipeUsage::supportQueueTPI() const {
  return mUsageHint.mTPICustomConfig.mPreTPI.mIsRun &&
         mUsageHint.mTPICustomConfig.mPreTPI.mQueueCount;
}

MBOOL StreamingFeaturePipeUsage::supportInlineTPI() const {
  return mUsageHint.mTPICustomConfig.mPreTPI.mIsRun &&
         mUsageHint.mTPICustomConfig.mPreTPI.mIsNeedWarp &&
         (mUsageHint.mTPICustomConfig.mPreTPIWarpRule ==
          NSCam::NSPipelinePlugin::ONP2Node);
}

MBOOL StreamingFeaturePipeUsage::supportDual() const {
  return getNumSensor() >= 2;
}

MBOOL StreamingFeaturePipeUsage::supportDepth() const {
  return supportDPE();
}

MBOOL StreamingFeaturePipeUsage::supportDPE() const {
  return ((mDualMode & v1::Stereo::E_STEREO_FEATURE_VSDOF) ||
          (mDualMode & v1::Stereo::E_STEREO_FEATURE_MTK_DEPTHMAP));
}

MBOOL StreamingFeaturePipeUsage::supportBokeh() const {
  return (mDualMode & v1::Stereo::E_STEREO_FEATURE_VSDOF);
}

MBOOL StreamingFeaturePipeUsage::supportMCNRILBokeh() const {
  return (mDualMode & v1::Stereo::E_STEREO_FEATURE_VSDOF)
        && MCNR::MCNRPlatform::getInstance()->getMCNRSupportILBokeh();
}

MBOOL StreamingFeaturePipeUsage::support3rdVSDoF() const {
  return (mDualMode & v1::Stereo::E_STEREO_FEATURE_THIRD_PARTY)
     && mUsageHint.mTPICustomConfig.mPostTPI.mIsRun;
}

MBOOL StreamingFeaturePipeUsage::supportMultiPhysical() const {
  return supportDual() &&
         (supportPhysicalOut() || support3rdVSDoF()) &&
         !supportDepth();
}

MBOOL StreamingFeaturePipeUsage::supportInlineQueue() const {
  return mUsageHint.mQMode == IStreamingFeaturePipe::Queue_P1Out ||
         mUsageHint.mQMode == IStreamingFeaturePipe::Queue_PTPIOut;
}

MBOOL StreamingFeaturePipeUsage::supportP2GroupB() const {
  return supportInlineQueue() || supportMultiPhysical();
}

MBOOL StreamingFeaturePipeUsage::supportTOF() const {
  // return mDualMode == v1::Stereo::E_STEREO_FEATURE_TOF;
  return MFALSE;
}

MBOOL StreamingFeaturePipeUsage::supportFSC() const {
  return (mUsageHint.mFSCMode & NSCam::FSC::EFSC_MODE_MASK_FSC_EN);
}

MBOOL StreamingFeaturePipeUsage::supportEarlyWarpEnq() const {
  return mCanEarlyWarpEnq;
}

MBOOL StreamingFeaturePipeUsage::supportGraphicBuffer() const {
  return SUPPORT_GRAPHIC_BUFFER;
}

MBOOL StreamingFeaturePipeUsage::supportSlaveNR() const {
  return mSupportSlaveNR && getNumSensor() > 1;
}

MBOOL StreamingFeaturePipeUsage::supportPhysicalNR() const {
  return mSupportPhysicalNR && getNumSensor() > 1;
}

MBOOL StreamingFeaturePipeUsage::supportStagger() const {
  return mSupportStagger;
}

EImageFormat StreamingFeaturePipeUsage::getP1F0Format(GID gid) const {
  return useExtCfg(gid) ? mUsageHint.mInCfg.mP1ExtF0Fmt
                        : mUsageHint.mInCfg.mP1F0Fmt;
}

EImageFormat StreamingFeaturePipeUsage::getP1F1Format() const {
  return mUsageHint.mInCfg.mP1F1Fmt;
}

EImageFormat StreamingFeaturePipeUsage::getDIPF0Format() const {
  EImageFormat img3oFormat = eImgFmt_MTK_YUV_P010;
  if ((supportTPI(TPIOEntry::YUV) && mSupportSharedInput) ||
      (supportBokeh() && !supportMCNRILBokeh() )) {
        img3oFormat = eImgFmt_NV21;
  } else if ((mForceUFO_IMG3O != FORCE_OFF) &&
      (useUFBCYUV() || (mForceUFO_IMG3O == FORCE_ON)) &&
      supportEIS_Q() &&
      supportNonInlineEIS() &&
      supportPreviewEIS()) {
    img3oFormat = eImgFmt_UFBC_YUV_P010;
  }
  return PPUtil::property_get_fmt(KEY_FORCE_IMG3O_FMT, img3oFormat);
}

EImageFormat StreamingFeaturePipeUsage::getPQDIPF0Format() const {
  return eImgFmt_NV21;
}

EImageFormat StreamingFeaturePipeUsage::getWarpF0Format() const {
  return eImgFmt_NV21;
}

EImageFormat StreamingFeaturePipeUsage::getScaledDisplayFormat() const {
  return eImgFmt_NV21;
}

EImageFormat StreamingFeaturePipeUsage::getVssFormat() const {
  return mOutCfg.mVssFmt;
}

mcam::Dataspace StreamingFeaturePipeUsage::getColorSpace() const {
  return mUsageHint.mColorSpace == mcam::Dataspace::UNKNOWN
             ? mcam::Dataspace::V0_JFIF
             : mUsageHint.mColorSpace;
}

MINT32 StreamingFeaturePipeUsage::getDMAConstrain() const {
  return supportFSC() ? NSCam::Feature::P2Util::DMAConstrain::NONE
                      : NSCam::Feature::P2Util::DMAConstrain::NOSUBPIXEL;
}

std::vector<SENSOR_ID> StreamingFeaturePipeUsage::getAllSensorIDs() const {
  return mAllSensorIDs;
}

std::vector<MUINT32> StreamingFeaturePipeUsage::getAllSensorIDs_INT() const {
  return mUsageHint.mAllSensorIDs;
}

CameraInfoMapT StreamingFeaturePipeUsage::getCameraInfos() const {
  return mUsageHint.mCameraInfoMap;
}

MUINT32 StreamingFeaturePipeUsage::getMode() const {
  return mUsageHint.mMode;
}

MUINT32 StreamingFeaturePipeUsage::getEISMode() const {
  return mUsageHint.mEISInfo.mode;
}

NSPipelinePlugin::TPICustomConfig
StreamingFeaturePipeUsage::getTPICustomConfig() const {
  return mUsageHint.mTPICustomConfig;
}

MBOOL StreamingFeaturePipeUsage::useExtCfg(GID gid) const {
  return (gid == GID_B) && supportInlineQueue() && mUsageHint.mIsMultiBundle;
}

MCNR::Property StreamingFeaturePipeUsage::getMCNRProp(
    const MCNR::InSizeMap& inSizes) const {
  MCNR::Property prop;
  prop.mInMode = MCNR::toDefaultInMode(inSizes);
  prop.mOutMode = MCNR::OutMode::MCNR;
  prop.mMayLostMode = mUsageHint.mMCNRProp.mMayLostMode;
  prop.mIsInWarp = mUsageHint.mMCNRProp.mInLine;
  prop.mIsSMVR = supportSMP2();
  prop.mIsEarlyEnque = false;
  prop.mEnDynSize = true;
  prop.mUseZoomFlow = mForceMCNRZoom;
  prop.mZoomReserveMargin = mUsageHint.mMCNRProp.mZoomReserveMargin;
  prop.mForceMEOnePass = mForceMEOnePass;
  prop.mInkMode = mMCNRInkMode;
  prop.mIsAIInkMode = mIsAIInkMode;
  prop.mProbeDL = mProbeDL;
  bool allowCost = !isSecureP2();
  prop.mCostInfo.mNeedCost = (mForceCost != VAL_FORCE_COST_DEFAULT) ?
                             mForceCost : allowCost;
  prop.mCostInfo.mIs4K = MCNR::is4K(inSizes);
  prop.mCostInfo.mIs8K = MCNR::is8K(inSizes);
  prop.mCostInfo.mFps = getReqFPS();
  prop.mCostInfo.mForceLevel = mForceCostLevel;
  prop.mCostInfo.mForceThreshold = mForceCostThreshold;
  prop.mCostInfo.mForceInterval0 = mForceCostInterval0;
  prop.mCostInfo.mForceInterval1 = mForceCostInterval1;
  prop.mCostInfo.mForceInterval2 = mForceCostInterval2;
  prop.mCostInfo.mNeedFillMeta = mDrawCostWPE;
  if (prop.mCostInfo.mNeedFillMeta) {
    MY_LOGI("mNeedFillMeta = 1");
  }
  prop.mIsBokeh = supportMCNRILBokeh();
  return prop;
}

MCNR::ConfigMap StreamingFeaturePipeUsage::getMCNRCfgs(GID gid) const {
  MBOOL useExt = useExtCfg(gid);
  MCNR::ConfigMap out;
  MCNR::DSMode debugMode = toDsMode(mForceMCNRDsMode);
  for (const auto& it : mUsageHint.mMCNRCfgMap) {
    MCNR::Config& outCfg = out[SENSOR_ID(it.first)];
    const auto& inCfg = it.second;
    outCfg.mDSMode = useExt ? inCfg.mExtDsMode : inCfg.mDsMode;
    outCfg.mLayer = useExt ? inCfg.mExtLayer : inCfg.mLayer;
    outCfg.mUsePFT = useExt ? inCfg.mExtUsePFT : inCfg.mUsePFT;
    outCfg.mUseHWMM = useExt ? inCfg.mExtUseHWMM : inCfg.mUseHWMM;
    outCfg.mIsoThreshold = useExt ? inCfg.mExtIsoThreshold :
                                    inCfg.mIsoThreshold;
    outCfg.mIsoOffset = useExt ? inCfg.mExtIsoOffset : inCfg.mIsoOffset;
    outCfg.mUseAIColor = useExt ? inCfg.mExtUseAIColor : inCfg.mUseAIColor;
    outCfg.mUseAISeg = useExt ? inCfg.mExtUseAISeg : inCfg.mUseAISeg;
    outCfg.mPreviousTNC = useExt ? inCfg.mExtPreviousTNC : inCfg.mPreviousTNC;
    outCfg.mDSMode =
        debugMode != MCNR::DSMode::UNKNOWN ? debugMode : outCfg.mDSMode;
    outCfg.mLayer = mForceMCNRLayer ? mForceMCNRLayer : outCfg.mLayer;
    outCfg.mUseHWMM;
    outCfg.mUsePFT = ((getReqFPS() <= 30) && outCfg.mUsePFT);
  }
  return out;
}

MCNR::InSizeMap StreamingFeaturePipeUsage::getMCNRInSizes(GID gid) const {
  MBOOL useExt = useExtCfg(gid);
  MCNR::InSizeMap out;
  for (const auto& it : mUsageHint.mGroupInMap) {
    MCNR::InSize& inSize = out[SENSOR_ID(it.first)];
    const auto& inInfo = it.second;
    bool useExtP1 = useExt && !!inInfo.mP1ExtF0;
    bool useExtP2 = useExt && !!inInfo.mP2ExtF0;
    inSize.mP1F0 =
        mForceClearF0 ? MSize() : (useExtP1) ? inInfo.mP1ExtF0 : inInfo.mP1F0;
    inSize.mP1F1 =
        mForceClearF1 ? MSize() : (useExtP1) ? inInfo.mP1ExtF1 : inInfo.mP1F1;
    inSize.mP1ME = (mForceClearME)
                       ? MSize()
                       : useExt ? inInfo.mP1ExtME0 : inInfo.mP1ME0;
    inSize.mP2F0 =
        mForceClearF0 ? MSize() : (useExtP2) ? inInfo.mP2ExtF0 : inInfo.mP2F0;
    inSize.mP2F1 =
        mForceClearF1 ? MSize() : (useExtP2) ? inInfo.mP2ExtF1 : inInfo.mP2F1;
    inSize.mP2ME = (mForceClearME)
                       ? MSize()
                       : useExt ? inInfo.mP2ExtME0 : inInfo.mP2ME0;
    inSize.mWMP = MSize(EIS_WARPMAP_WIDTH, EIS_WARPMAP_HEIGHT);

    const auto& TPICfg = getTPICustomConfig();
    const auto& preTPI = TPICfg.mPreTPI;
    if (preTPI.mIsRun && preTPI.mIsNeedWarp &&
        TPICfg.mPreTPIWarpRule == NSCam::NSPipelinePlugin::ONP2Node) {
      inSize.mWMP = MSize(preTPI.mWarpWidth, preTPI.mWarpHeight);
      TRACE_FUNC("use preTPI warpmap size(%zu,%zu)", inSize.mWMP.w,
                 inSize.mWMP.h);
    }
  }
  return out;
}

IStreamingFeaturePipe::GroupInSize StreamingFeaturePipeUsage::getGroupInSize(
    const MUINT32 sesnorId) const {
  IStreamingFeaturePipe::GroupInSize groupInSize;
  if (mGroupInMap.count(sesnorId)) {
    groupInSize = mGroupInMap.at(sesnorId);
  } else {
    MY_LOGE("Cannot find sesnorId[%d] in mGroupInMap", sesnorId);
  }
  return groupInSize;
}

MBOOL StreamingFeaturePipeUsage::useInXtrF0() const {
  return false;  // pretpi only allow WPE YUV420 format
}

MBOOL StreamingFeaturePipeUsage::useUFBCYUV() const {
  return mEnableUFBCYUV;
}

MUINT32 StreamingFeaturePipeUsage::getEISFactor() const {
  return mUsageHint.mEISInfo.factor ? mUsageHint.mEISInfo.factor : 100;
}

MUINT32 StreamingFeaturePipeUsage::getPreTPIMargin() const {
  return mUsageHint.mTPICustomConfig.mPreTPI.mMargin;
}

MSizeF StreamingFeaturePipeUsage::getEISWarpoutRatio() const {
  return mUsageHint.mWarpoutRatio;
}

MUINT32 StreamingFeaturePipeUsage::getSensorModule() const {
  return mUsageHint.mSensorModule;
}

MUINT32 StreamingFeaturePipeUsage::getVhdrExposureBase() const {
  return mUsageHint.mVhdrExposureBase;
}

MBOOL StreamingFeaturePipeUsage::useScenarioRecorder() const {
  return mUseScenarioRecorder;
}

MUINT32 StreamingFeaturePipeUsage::getDualMode() const {
  return mDualMode;
}

MUINT32 StreamingFeaturePipeUsage::getAISSMode() const {
  return mAISSMode;
}

MUINT32 StreamingFeaturePipeUsage::getFSCMode() const {
  return mFSCMode;
}

MUINT32 StreamingFeaturePipeUsage::getP1Batch() const {
  return mUsageHint.mInCfg.mP1Batch;
}

MUINT32 StreamingFeaturePipeUsage::getSMVRSpeed() const {
  return mUsageHint.mSMVRSpeed;
}

MFLOAT StreamingFeaturePipeUsage::getFSCFSCMaxMarginRatio() const {
  return mUsageHint.mFSCMaxMarginRatio;
}

TP_MASK_T StreamingFeaturePipeUsage::getTPMask() const {
  return mUsageHint.mTP;
}

MBOOL StreamingFeaturePipeUsage::getTPMaskHasMtkSat() const {
  return (mUsageHint.mTP & NSPipelinePlugin::MTK_FEATURE_MTKSAT);
}

MFLOAT StreamingFeaturePipeUsage::getTPMarginRatio() const {
  return mUsageHint.mTPMarginRatio;
}

IMetadata StreamingFeaturePipeUsage::getAppSessionMeta() const {
  return mUsageHint.mAppSessionMeta;
}

SensorMap<IMetadata> StreamingFeaturePipeUsage::getHalMetadataMap() const {
  return mUsageHint.mHalMetadataMap;
}

MUINT32 StreamingFeaturePipeUsage::getDisplayDataSpace() const {
  return mUsageHint.mImgDataSpace.displayDataSpace;
}

MUINT32 StreamingFeaturePipeUsage::getRecordDataSpace() const {
  return mUsageHint.mImgDataSpace.recordDataSpace;
}

MSize StreamingFeaturePipeUsage::getDisplaySize() const {
  return mDisplaySize;
}

MSize StreamingFeaturePipeUsage::getScaledDisplaySize() const {
  return mScaledDisplaySize;
}

MSize StreamingFeaturePipeUsage::getStreamingSize(GID gid) const {
  return useExtCfg(gid) ? mExtStreamingSize : mStreamingSize;
}

MSize StreamingFeaturePipeUsage::getTPIDisplaySize() const {
  return is4K2K(mStreamingSize) && !supportP2GroupB() && isVideoMode()
             ? mDisplaySize
             : MSize(0, 0);
}

MSize StreamingFeaturePipeUsage::getFDSize() const {
  return mOutCfg.mFDSize;
}

MSize StreamingFeaturePipeUsage::getMaxOutSize() const {
  return mMaxOutArea;
}

MSize StreamingFeaturePipeUsage::getVideoSize() const {
  return mOutCfg.mVideoSize;
}

MSize StreamingFeaturePipeUsage::getVssSize() const {
  return mOutCfg.mVssSize;
}

MSize StreamingFeaturePipeUsage::getMaxThumbnailSize() const {
  return mOutCfg.mMaxThumbnailSize;
}

MUINT32 StreamingFeaturePipeUsage::getNumSensor() const {
  return mNumSensor;
}

MUINT32 StreamingFeaturePipeUsage::getNumScene() const {
  MUINT32 numScene = 1;
  if (mOutCfg.mHasLarge)
    ++numScene;
  if (mOutCfg.mHasPhysical)
    ++numScene;
  numScene *= mNumSensor;
  return numScene;
}

MUINT32 StreamingFeaturePipeUsage::getNumP2GMaxOut() const {
  return mOutCfg.mMaxOutNum;
}

MUINT32 StreamingFeaturePipeUsage::getNumP2GExtImg() const {
  MUINT32 num = ((mOutCfg.mMaxOutNum > 2) || mForceIMG3O) ? 3 : 0;
  num = std::max(num, getVendorBufferNum().mBasic);
  return num;
}

MUINT32 StreamingFeaturePipeUsage::getNumP2GExtPQ() const {
  MUINT32 num = 0;
  num += mTPIUsage.getTPILength(TPIOEntry::YUV);
  num += supportTPI(TPIOEntry::ASYNC) ? 3 : 0;
  num += supportEISNode() ? 2 + getEISQueueSize() : 0;
  return num;
}

MUINT32 StreamingFeaturePipeUsage::getP2GLength() const {
  MUINT32 num = 1;
  return num;
}
MUINT32 StreamingFeaturePipeUsage::getPostProcLength() const {
  MUINT32 num = 0;
  num += supportBokeh() ? 1 : 0;
  num += mTPIUsage.getTPILength(TPIOEntry::YUV) + 1;
  num += supportWarpNode() ? 1 : 0;
  return num;
}

MUINT32 StreamingFeaturePipeUsage::getDispPostProcLength() const {
    MUINT32 num = 0;
    num += supportBokeh() ? 1 : 0;
    // skip div queue count
    num += mTPIUsage.getTPILength(TPIOEntry::YUV, true) + 1;
    num += supportWarpNode() ? 1 : 0;
    return num;
}

MUINT32 StreamingFeaturePipeUsage::getNumP2ABuffer() const {
  MUINT32 num = ((mOutCfg.mMaxOutNum > 2) || mForceIMG3O) ? 3 : 0;
  num = std::max(num, getVendorBufferNum().mBasic);
  return num;
}

MUINT32 StreamingFeaturePipeUsage::getNumDepthImgBuffer() const {
  // TODO(MTK) : consider DepthPipe buffer depth
  return 3;
}

MUINT32 StreamingFeaturePipeUsage::getNumBokehOutBuffer() const {
  // TODO(MTK) : need confirm by VSDOF owner
  return 3;
}

MUINT32 StreamingFeaturePipeUsage::getNumP2ATuning() const {
  MUINT32 num = MIN_P2A_TUNING_BUF_NUM;
  if (mOutCfg.mHasPhysical) {
    num *= 2;
  }
  if (supportP2ALarge()) {
    num *= 2;
  }
  num = std::max(num, getNumP2ABuffer());
  if (supportDual()) {
    num *= 2;
  }

  return num;
}

MUINT32 StreamingFeaturePipeUsage::getNumP2ASyncTuning() const {
  MUINT32 num = MIN_P2A_TUNING_BUF_NUM;
  return num;
}

MUINT32 StreamingFeaturePipeUsage::getNumWarpInBuffer() const {
  MUINT32 num = 0;
  num = std::max({ num,
                   getEISBufferNum().mBasic,
                   getNonInlineTPIBufferNum().mBasic,
                   ((supportTPI_EIS() || supportMultiTPI_EIS())? 0 :
                   getVendorBufferNum().mBasic) },
                   [] (MUINT32 left, MUINT32 right) {
                     return (left < right);
                   });
  return num;
}

MUINT32 StreamingFeaturePipeUsage::getNumExtraWarpInBuffer() const {
  MUINT32 num = 0;
  num = std::max(num, getEISBufferNum().mExtra);
  num += getNonInlineTPIBufferNum().mExtra;
  num += getVendorBufferNum().mExtra;
  return num;
}

MUINT32 StreamingFeaturePipeUsage::getNumWarpOutBuffer() const {
  return supportWarpNode() ? 3 : 0;
}

MUINT32 StreamingFeaturePipeUsage::getNumTCCSOBuffer() const {
  MUINT32 num = 15;
  num += supportEIS_Q() ? getEISQueueSize()
                        : (supportTPI_EIS() || supportMultiTPI_EIS() ||
                           supportQueueTPI())
                        ? getTPIEISQueueSize() : 0;
  return num;
}

MUINT32 StreamingFeaturePipeUsage::getNumVssBuffer() const {
  return 2;
}

MUINT32 StreamingFeaturePipeUsage::getMaxP2EnqueDepth() const {
  return 3;
}

MVOID StreamingFeaturePipeUsage::updateOutSize(const std::vector<MSize>& out) {
  mOutSizeVector = out;
  std::sort(mOutSizeVector.begin(), mOutSizeVector.end(),
            [](const MSize& lhs, const MSize& rhs) {
              return lhs.w * lhs.h > rhs.w * rhs.h;
            });

  for (const MSize& size : mOutSizeVector) {
    if (size.w > mStreamingSize.w || size.h > mStreamingSize.h) {
      MY_LOGI("large out size detected(%dx%d)", size.w, size.h);
      continue;
    }
    if (size.w > mMaxOutArea.w) {
      mMaxOutArea.w = size.w;
    }
    if (size.h > mMaxOutArea.h) {
      mMaxOutArea.h = size.h;
    }
  }

  if (supportVendorDebug()) {
    for (const MSize& s : out) {
      MY_LOGI("Out size=(%dx%d)", s.w, s.h);
    }
    for (const MSize& s : mOutSizeVector) {
      MY_LOGI("Out size=(%dx%d)", s.w, s.h);
    }
    MY_LOGI("mMaxOutArea=(%dx%d)", mMaxOutArea.w, mMaxOutArea.h);
  }
}

MVOID StreamingFeaturePipeUsage::calScaledDisp() {
  auto doAlign = [] (const MSize& size, MUINT32 bits) {
    MUINT32 mask = (0x01 << bits) - 1;
    return MSize((size.w + mask) & (~mask), (size.h + mask) & (~mask));
  };
  mScaledDisplaySize = MSize(
        static_cast<float>(mDisplaySize.w) / mUsageHint.mWarpoutRatio.w,
        static_cast<float>(mDisplaySize.h) / mUsageHint.mWarpoutRatio.h);
  if (mUsageHint.mTPICustomConfig.mPreTPI.mMargin) {
    float marginRatio = static_cast<float>(
        100 + mUsageHint.mTPICustomConfig.mPreTPI.mMargin) / 100.0f;
    mScaledDisplaySize.w *= marginRatio;
    mScaledDisplaySize.h *= marginRatio;
    MY_LOGI("ScaledDispSize=(%dx%d),pre marginRatio=%f",
                                    mScaledDisplaySize.w,
                                    mScaledDisplaySize.h,
                                    marginRatio);
  }
  if (mUsageHint.mTPICustomConfig.mPostTPI.mMargin) {
    float marginRatio = static_cast<float>(
        100 + mUsageHint.mTPICustomConfig.mPostTPI.mMargin) / 100.0f;
    mScaledDisplaySize.w *= marginRatio;
    mScaledDisplaySize.h *= marginRatio;
    MY_LOGI("ScaledDispSize=(%dx%d),post marginRatio=%f",
                                    mScaledDisplaySize.w,
                                    mScaledDisplaySize.h,
                                    marginRatio);
  }
  mScaledDisplaySize = doAlign(mScaledDisplaySize, 1);
  mScaledDisplaySize = MSize(std::min(mScaledDisplaySize.w, mStreamingSize.w),
                            std::min(mScaledDisplaySize.h, mStreamingSize.h));
  MY_LOGI("ScaledDispSize=(%dx%d)", mScaledDisplaySize.w,
                                    mScaledDisplaySize.h);
}

StreamingFeaturePipeUsage::BufferNumInfo
StreamingFeaturePipeUsage::getNonInlineTPIBufferNum() const {
  MUINT32 basic = 0, extra = 0;
  if (supportPreTPINonInlineEIS()) {
    basic = 5;
    extra = mUsageHint.mTPICustomConfig.mPreTPI.mQueueCount;
  }
  return BufferNumInfo(basic, extra);
}

StreamingFeaturePipeUsage::BufferNumInfo
StreamingFeaturePipeUsage::getEISBufferNum() const {
  MUINT32 basic = 0, extra = 0;
  if (supportEISNode()) {
    basic = 5;
    if (supportEIS_Q()) {
      extra = getEISQueueSize();
    }
  }
  return BufferNumInfo(basic, extra);
}

StreamingFeaturePipeUsage::BufferNumInfo
StreamingFeaturePipeUsage::getVendorBufferNum() const {
  return supportTPI(TPIOEntry::YUV) ? BufferNumInfo(3 + 1) : BufferNumInfo(0);
}

SENSOR_ID StreamingFeaturePipeUsage::getSensorID() const {
  return mSensorID;
}

MUINT32 StreamingFeaturePipeUsage::getEISQueueSize() const {
  return mUsageHint.mEISInfo.queueSize;
}

MUINT32 StreamingFeaturePipeUsage::getTPIEISQueueSize(TPIOEntry entry) const {
  switch (entry) {
    case TPIOEntry::YUV:
      return mUsageHint.mTPICustomConfig.mPostTPI.mQueueCount;
    case TPIOEntry::PRE_YUV:
      return mUsageHint.mTPICustomConfig.mPreTPI.mQueueCount;
    default:
      return mUsageHint.mTPICustomConfig.mPostTPI.mQueueCount +
             mUsageHint.mTPICustomConfig.mPreTPI.mQueueCount;
  }
}

MUINT32 StreamingFeaturePipeUsage::getDataQueueDepth() const {
  // Calculate the maximum req num that can be in P2S at the same time
  MUINT32 num = MAX_P2S_PENDING_REQ_BUDGET;
  num += supportEIS_Q() ? getEISQueueSize() : 0;
  num += getTPIEISQueueSize();
  return num;
}

MUINT32 StreamingFeaturePipeUsage::getEISVideoConfig() const {
  return mUsageHint.mEISInfo.videoConfig;
}

MUINT32 StreamingFeaturePipeUsage::getWarpPrecision() const {
  return supportWPE() ? 5 : WARP_MAP_PRECISION_BIT;
}

SFPConfig StreamingFeaturePipeUsage::getSFPCfg() const {
  return mUsageHint.mSFPCfg;
}

TPIUsage StreamingFeaturePipeUsage::getTPIUsage() const {
  return mTPIUsage;
}

MUINT32 StreamingFeaturePipeUsage::getTPINodeCount(TPIOEntry entry) const {
  return mTPIUsage.getNodeCount(entry);
}

TPIOEntrySet StreamingFeaturePipeUsage::getTPIOEntrySet() const {
  return mSupportTPIOEntrySet;
}

MBOOL StreamingFeaturePipeUsage::supportTPI(TPIOEntry entry) const {
  return mTPIUsage.useEntry(entry);
}

MBOOL StreamingFeaturePipeUsage::supportTPI(TPIOEntry entry,
                                            TPIOUse use) const {
  return mTPIUsage.use(entry, use);
}

MBOOL StreamingFeaturePipeUsage::supportTPISizeChange(TPIOEntry entry) const {
  return supportTPI(entry, TPIOUse::CUSTOM_SIZE);
}

MBOOL StreamingFeaturePipeUsage::supportTPIWarp(TPIOEntry entry) const {
  return supportTPI(entry, TPIOUse::OUT_WARP);
}

MBOOL StreamingFeaturePipeUsage::supportVendorDebug() const {
  return mVendorDebug;
}

MBOOL StreamingFeaturePipeUsage::supportVendorLog() const {
  return mVendorLog;
}

MBOOL StreamingFeaturePipeUsage::supportVendorErase() const {
  return mVendorErase;
}

MBOOL StreamingFeaturePipeUsage::supportSharedInput() const {
  return mSupportSharedInput;
}

MBOOL StreamingFeaturePipeUsage::isSecureP2() const {
  return (mSecType != NSCam::SecType::mem_normal);
}

MBOOL StreamingFeaturePipeUsage::isForceP2Zoom() const {
  return FORCE_ZOOM_BEFORE_TPI && (mUsageHint.mAllSensorIDs.size() == 1);
}

MBOOL StreamingFeaturePipeUsage::isForceEarlyVSS() const {
  return mForceEarlyVSS;
}

MBOOL StreamingFeaturePipeUsage::isForceIMG3O() const {
  return mForceIMG3O;
}

MBOOL StreamingFeaturePipeUsage::isVideoMode() const {
  return !!(getVideoSize().size());
}

MBOOL StreamingFeaturePipeUsage::isSupportTPIFmt(TPIOEntry entry,
                                                 IMG_PORT port) const {
  EImageFormat fmt = mTPIUsage.getCustomFormat(entry, getPQDIPF0Format());
  return IImgStream::queryPortFmtSupport(port, fmt);
}

MBOOL StreamingFeaturePipeUsage::isFormatSupportByPort(IMG_PORT PortIdx,
                                        EImageFormat fmt) const {
  return IImgStream::queryPortFmtSupport(PortIdx, fmt);
}

MBOOL StreamingFeaturePipeUsage::isScaledDispBuf() const {
  // Add PostTPI queuecount for multithread recq case
  bool queue = mUsageHint.mTPICustomConfig.mPreTPI.mQueueCount > 0
              || mUsageHint.mTPICustomConfig.mPostTPI.mQueueCount > 0
              || supportEIS_Q();
  return (support8K4K() || support4K2K()) && queue && !supportInlineQueue();
}

MBOOL StreamingFeaturePipeUsage::isDivBeforeP2_PR() const {
  return mDivUsage.isBeforeP2_PR();
}

MBOOL StreamingFeaturePipeUsage::isDivOnP2() const {
  return mDivUsage.isAfterP2();
}

MBOOL StreamingFeaturePipeUsage::isDivOnTPI() const {
  return mDivUsage.isAfterTPI();
}

MBOOL StreamingFeaturePipeUsage::isDivOnVMDP() const {
  return mDivUsage.isAfterVMDP();
}

MBOOL StreamingFeaturePipeUsage::isDivOnWarp() const {
  return mDivUsage.isAfterWarp();
}

MBOOL StreamingFeaturePipeUsage::isPRSplit() const {
  return mDivUsage.isDiv();
}

MBOOL StreamingFeaturePipeUsage::isAsyncImgFromP2G() const {
  return mUsageHint.mTPICustomConfig.mPostTPI.mAsyncImgFromP2G;
}

MBOOL StreamingFeaturePipeUsage::is8KLMV() const {
  return getPropertyValue(KEY_FORCE_MCNR_8K_LMV, 0);
}

MBOOL StreamingFeaturePipeUsage::isTkEIS() const {
  return mUsageHint.mEISInfo.tkEIS;
}

MBOOL StreamingFeaturePipeUsage::isEisEffectOn() const {
  return mUsageHint.mEISInfo.eisEffect;
}

MBOOL StreamingFeaturePipeUsage::isJpegR() const {
  return getVssFormat() == eImgFmt_YUV_P010;
}

NSCam::SecType StreamingFeaturePipeUsage::getSecureType() const {
  return mSecType;
}

MBOOL StreamingFeaturePipeUsage::getInitP2G() const {
  return MTRUE;
}

MBOOL StreamingFeaturePipeUsage::supportHdr10() const {
  return mUsageHint.mIsHdr10;
}

MBOOL StreamingFeaturePipeUsage::supportVssToneMapping() const {
  return supportHdr10() && !isJpegR() && !isForceEarlyVSS();
}

MUINT32 StreamingFeaturePipeUsage::getP2RBMask() const {
  return mUsageHint.mP2RBMask;
}

MBOOL StreamingFeaturePipeUsage::isEarlyDispatch() const {
  return mUsageHint.mEarlyDispatch;
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
