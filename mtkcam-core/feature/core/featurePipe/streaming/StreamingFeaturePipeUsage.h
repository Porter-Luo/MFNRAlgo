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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATUREPIPEUSAGE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATUREPIPEUSAGE_H_

#include <map>
#include <vector>

// #include "MtkHeader.h"
#include "mtkcam-interfaces/def/CameraInfo.h"
#include "mtkcam-core/feature/featurePipe/IStreamingFeaturePipe.h"
#include "TPIUsage.h"
#include "tpi/inc/tpi_type.h"
#include "P2Group_type.h"
#include "DivUsage.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

using PPUtil::SENSOR_ID;

enum class SFN_HINT {
  NONE = 0,
  PREVIEW,
  RECORD,
  TWIN,
};

class StreamingFeaturePipeUsage {
 public:
  enum eUsageMask {
    PIPE_USAGE_NONE = 0,
    PIPE_USAGE_EIS = 1 << 0,
    PIPE_USAGE_VENDOR = 1 << 2,
    PIPE_USAGE_EARLY_DISPLAY = 1 << 3,
    PIPE_USAGE_SMVR = 1 << 4,
  };

 public:
  StreamingFeaturePipeUsage();
  StreamingFeaturePipeUsage(const IStreamingFeaturePipe::UsageHint& hint,
                            MUINT32 sensorIndex);

  MVOID config(const TPIMgr* mgr);
  MVOID setDivUsage(const DivUsage& divUsage);
  MVOID setExtraHint();
  MVOID refineTPIUsage();
  MBOOL isISP7HW() const;
  MBOOL supportDepthP2() const;
  MBOOL supportSMP2() const;

  MBOOL useGroupSync() const;
  MBOOL useHwGroupSync() const;

  MBOOL supportLargeOut() const;
  MBOOL supportPhysicalOut() const;
  MBOOL supportIMG3O() const;

  MBOOL supportEISNode() const;
  MBOOL supportWarpNode(SFN_HINT hint = SFN_HINT::NONE) const;
  MBOOL supportVMDPNode(SFN_HINT hint = SFN_HINT::NONE) const;
  MBOOL supportBypassVMDP(SFN_HINT hint = SFN_HINT::NONE) const;
  MBOOL supportTPIAppNode(SFN_HINT hint = SFN_HINT::NONE) const;
  MBOOL supportAISS() const;
  MBOOL supportAISeg() const;
  MBOOL supportProvideStt() const;
  MBOOL supportTOFNode() const;
  MBOOL supportP2ALarge() const;

  MBOOL hasFHD() const;
  MBOOL has4K2K() const;
  MBOOL has8K4K() const;
  MBOOL support4K2K() const;
  MBOOL support8K4K() const;
  MBOOL support60FPS() const;
  MUINT32 getReqFPS() const;
  MUINT32 getPrevFps() const;

  MBOOL supportTimeSharing() const;
  MBOOL supportP2AFeature() const;
  MBOOL supportBypassP2A() const;
  MBOOL supportP1YUVIn() const;

  MBOOL encodePreviewEIS() const;
  MBOOL supportPreviewEIS() const;
  MBOOL supportEIS_Q() const;
  MBOOL supportEIS_TSQ() const;
  MBOOL supportEIS_RQQ() const;
  MBOOL supportTPI_TSQ() const;
  MBOOL supportTPI_RQQ() const;
  MBOOL supportTPI_EIS() const;
  MBOOL supportMultiTPI_EIS() const;
  MBOOL supportWPE() const;
  MBOOL supportWarpCrop() const;
  MBOOL supportForceTPIReqInfo() const;
  MBOOL supportPreTPIWarping() const;
  MBOOL supportTPIReqInfo() const;
  MBOOL supportInlineEIS() const;
  MBOOL supportNonInlineEIS() const;
  MBOOL supportPreTPINonInlineEIS() const;
  MBOOL supportInlineTPI() const;
  MBOOL supportQueueTPI() const;

  MBOOL supportDual() const;
  MBOOL supportDepth() const;
  MBOOL supportDPE() const;
  MBOOL supportBokeh() const;
  MBOOL supportMCNRILBokeh() const;
  MBOOL support3rdVSDoF() const;
  MBOOL supportMultiPhysical() const;
  MBOOL supportTOF() const;
  MBOOL supportInlineQueue() const;
  MBOOL supportP2GroupB() const;

  MBOOL supportFSC() const;

  MBOOL supportEarlyWarpEnq() const;

  MBOOL supportGraphicBuffer() const;
  MBOOL supportSlaveNR() const;
  MBOOL supportPhysicalNR() const;
  MBOOL supportStagger() const;
  EImageFormat getP1F0Format(GID gid) const;
  EImageFormat getP1F1Format() const;
  EImageFormat getDIPF0Format() const;
  EImageFormat getPQDIPF0Format() const;
  EImageFormat getWarpF0Format() const;
  EImageFormat getScaledDisplayFormat() const;
  EImageFormat getVssFormat() const;
  mcam::Dataspace getColorSpace() const;
  MINT32 getDMAConstrain() const;

  std::vector<SENSOR_ID> getAllSensorIDs() const;
  std::vector<MUINT32> getAllSensorIDs_INT() const;
  CameraInfoMapT getCameraInfos() const;
  MUINT32 getMode() const;
  MUINT32 getEISMode() const;
  MUINT32 getTPIEISQueueSize(TPIOEntry entry = TPIOEntry::UNKNOWN) const;
  MUINT32 getDualMode() const;
  MUINT32 getAISSMode() const;
  MUINT32 getFSCMode() const;
  MUINT32 getP1Batch() const;
  MUINT32 getSMVRSpeed() const;
  MFLOAT getFSCFSCMaxMarginRatio() const;
  MUINT32 getFSCMaxFactor() const;
  TP_MASK_T getTPMask() const;
  MBOOL getTPMaskHasMtkSat() const;
  MFLOAT getTPMarginRatio() const;
  IMetadata getAppSessionMeta() const;
  SensorMap<IMetadata> getHalMetadataMap() const;
  MUINT32 getDisplayDataSpace() const;
  MUINT32 getRecordDataSpace() const;
  MSize getDisplaySize() const;
  MSize getScaledDisplaySize() const;
  MSize getStreamingSize(GID gid) const;
  MSize getRecordSize() const;
  MSize getTPIDisplaySize() const;
  MSize getFDSize() const;
  MSize getMaxOutSize() const;
  MSize getVideoSize() const;
  MSize getVssSize() const;
  MSize getMaxThumbnailSize() const;
  MUINT32 getNumSensor() const;
  MUINT32 getNumScene() const;

  MUINT32 getNumP2GMaxOut() const;
  MUINT32 getNumP2GExtImg() const;
  MUINT32 getNumP2GExtPQ() const;
  MUINT32 getP2GLength() const;
  MUINT32 getPostProcLength() const;
  MUINT32 getDispPostProcLength() const;

  MUINT32 getNumP2ABuffer() const;
  MUINT32 getNumDepthImgBuffer() const;
  MUINT32 getNumBokehOutBuffer() const;
  MUINT32 getNumP2ATuning() const;
  MUINT32 getNumP2ASyncTuning() const;
  MUINT32 getNumWarpInBuffer() const;
  MUINT32 getNumExtraWarpInBuffer() const;
  MUINT32 getNumWarpOutBuffer() const;
  MUINT32 getNumTCCSOBuffer() const;
  MUINT32 getNumVssBuffer() const;
  MUINT32 getMaxP2EnqueDepth() const;
  SENSOR_ID getSensorID() const;
  MUINT32 getDualSensorIndex_Wide() const;
  MUINT32 getDualSensorIndex_Tele() const;
  MUINT32 getEISFactor() const;
  MUINT32 getPreTPIMargin() const;
  NSCam::MSizeF getEISWarpoutRatio() const;
  MUINT32 getEISQueueSize() const;
  MUINT32 getDataQueueDepth() const;
  MUINT32 getEISVideoConfig() const;
  MUINT32 getWarpPrecision() const;
  MUINT32 getSensorModule() const;
  MUINT32 getVhdrExposureBase() const;
  MBOOL useScenarioRecorder() const;
  NSPipelinePlugin::TPICustomConfig getTPICustomConfig() const;

  MCNR::Property getMCNRProp(const MCNR::InSizeMap& inSizes) const;
  MCNR::ConfigMap getMCNRCfgs(GID gid) const;
  MCNR::InSizeMap getMCNRInSizes(GID gid) const;
  IStreamingFeaturePipe::GroupInSize getGroupInSize(
    const MUINT32 sesnorId) const;
  MBOOL useInXtrF0() const;
  MBOOL useUFBCYUV() const;

  SFPConfig getSFPCfg() const;
  TPIUsage getTPIUsage() const;
  MUINT32 getTPINodeCount(TPIOEntry entry) const;
  TPIOEntrySet getTPIOEntrySet() const;
  MBOOL supportTPI(TPIOEntry entry) const;
  MBOOL supportTPI(TPIOEntry entry, TPIOUse use) const;
  MBOOL supportTPISizeChange(TPIOEntry entry) const;
  MBOOL supportTPIWarp(TPIOEntry entry) const;
  MBOOL supportVendorDebug() const;
  MBOOL supportVendorLog() const;
  MBOOL supportVendorErase() const;
  MBOOL supportSharedInput() const;
  MBOOL supportExtraBufDiv() const;
  MBOOL supportEarlyVSS() const;

  MBOOL isSecureP2() const;
  MBOOL isForceP2Zoom() const;
  MBOOL isForceEarlyVSS() const;
  MBOOL isForceIMG3O() const;
  MBOOL isVideoMode() const;
  MBOOL isSupportTPIFmt(TPIOEntry entry, IMG_PORT PortIdx) const;
  MBOOL isFormatSupportByPort(IMG_PORT PortIdx, EImageFormat fmt) const;
  MBOOL isScaledDispBuf() const;
  MBOOL isDivBeforeP2_PR() const;
  MBOOL isDivOnP2() const;
  MBOOL isDivOnTPI() const;
  MBOOL isDivOnVMDP() const;
  MBOOL isDivOnWarp() const;
  MBOOL isPRSplit() const;
  MBOOL isAsyncImgFromP2G() const;
  MBOOL is8KLMV() const;
  MBOOL isTkEIS() const;
  MBOOL isEisEffectOn() const;
  MBOOL isJpegR() const;
  NSCam::SecType getSecureType() const;

  MBOOL supportHdr10() const;
  MBOOL supportVssToneMapping() const;
  MUINT32 getP2RBMask() const;
  MBOOL isEarlyDispatch() const;

 private:
  MBOOL getInitP2G() const;
  MBOOL useExtCfg(GID gid) const;
  MVOID checkTPICfg();
  MVOID setTPIOEntrySet();

 private:
  enum P2A_MODE_ENUM {
    P2A_MODE_DISABLE,
    P2A_MODE_NORMAL,
    P2A_MODE_TIME_SHARING,
    P2A_MODE_FEATURE,
    P2A_MODE_BYPASS,
  };

  class BufferNumInfo {
   public:
    BufferNumInfo() : mBasic(0), mExtra(0) {}

    explicit BufferNumInfo(MUINT32 basic, MUINT32 extra = 0)
        : mBasic(basic), mExtra(extra) {}

    ~BufferNumInfo() {}

   public:
    MUINT32 mBasic;
    MUINT32 mExtra;
  };

  MVOID updateOutSize(const std::vector<MSize>& out);
  MVOID calScaledDisp();
  BufferNumInfo getEISBufferNum() const;
  BufferNumInfo getNonInlineTPIBufferNum() const;
  BufferNumInfo getVendorBufferNum() const;

  IStreamingFeaturePipe::UsageHint mUsageHint;
  TPIUsage mTPIUsage;
  DivUsage mDivUsage;
  TPIOEntrySet mSupportTPIOEntrySet;
  MUINT32 mPipeFunc = 0;
  MUINT32 mP2AMode = 0;

  MSize mStreamingSize;
  MSize mExtStreamingSize;
  MSize mDisplaySize;
  MSize mScaledDisplaySize;  // for 8k/4k noninline
  MSize mVssSize;
  MSize mMaxThumbnailSize;
  std::vector<MSize> mOutSizeVector;
  MSize mMaxOutArea;
  MBOOL mVendorDebug = MFALSE;
  MBOOL mVendorLog = MFALSE;
  MBOOL mFovaDebug = MFALSE;
  MBOOL mVendorErase = MFALSE;
  MUINT32 mAISSMode = 0;
  MUINT32 mAISegMode = 0;
  MBOOL mProvideStt = MFALSE;
  MUINT32 mFSCMode = 0;
  MUINT32 mDualMode = 0;
  SENSOR_ID mSensorID;
  std::vector<SENSOR_ID> mAllSensorIDs;
  IStreamingFeaturePipe::OutConfig mOutCfg;
  MUINT32 mNumSensor = 0;
  MBOOL mForceIMG3O = MFALSE;
  NSCam::SecType mSecType = NSCam::SecType::mem_normal;
  std::map<MUINT32, IStreamingFeaturePipe::GroupInSize> mGroupInMap;
  MBOOL mUseP2G = MFALSE;
  MBOOL mSupportSharedInput = MFALSE;
  MBOOL mSupportSlaveNR = MFALSE;
  MBOOL mSupportPhysicalNR = MFALSE;
  MBOOL mSupportExtraBufDiv = MFALSE;
  MBOOL mForceWarpP = MFALSE;
  MBOOL mForceWarpR = MFALSE;
  MBOOL mForceVmdpP = MFALSE;
  MBOOL mForceVmdpR = MFALSE;
  MBOOL mForceBypassVmdp = MFALSE;
  MBOOL mForceTpiEisTsq = MFALSE;
  MBOOL mForceEarlyWarpEnq = MFALSE;
  MBOOL mEncodePreviewBuf = MFALSE;
  MBOOL mUseScenarioRecorder = MFALSE;
  MBOOL mUseGroupSync = MFALSE;
  MBOOL mUseHwGroupSync = MFALSE;
  MBOOL mSupportStagger = MFALSE;

  MUINT32 mForceMCNRDsMode = 0;
  MUINT32 mForceMCNRLayer = 0;
  MINT32 mMCNRInkMode = -1;
  MBOOL mIsAIInkMode = MFALSE;
  MBOOL mProbeDL = MFALSE;
  MBOOL mForceMCNRZoom = MFALSE;
  MBOOL mForceMEOnePass = MFALSE;
  MBOOL mEnableUFBCYUV = MFALSE;
  MUINT32 mForceUFO_IMG3O = 0;
  MBOOL mForceClearF0 = MFALSE;
  MBOOL mForceClearF1 = MFALSE;
  MBOOL mForceClearME = MFALSE;
  MBOOL mForceEarlyVSS = MFALSE;
  MINT32 mForceCost = -1;
  MINT32 mForceCostLevel = -1;
  MINT32 mForceCostThreshold = -1;
  MINT32 mForceCostInterval0 = -1;
  MINT32 mForceCostInterval1 = -1;
  MINT32 mForceCostInterval2 = -1;
  MBOOL mDrawCostWPE = MFALSE;
  MBOOL mCanEarlyWarpEnq = MFALSE;
  mcam::Dataspace mColorSpace = mcam::Dataspace::V0_JFIF;
};

using SFPUsage = StreamingFeaturePipeUsage;

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATUREPIPEUSAGE_H_
