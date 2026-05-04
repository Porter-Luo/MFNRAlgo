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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_WRAPPER_TYPE_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_WRAPPER_TYPE_H_

#include <mtkcam-core/feature/fwmvp/IFWMVPAdapter.h>
#include <mtkcam-interfaces/def/common.h>
#include <p2g/wrapper/ImgStream_log.h>
#include <p2g/wrapper/ISPHal_log.h>
#include <p2g/wrapper/FWMVP_log.h>
#include <p2g/wrapper/Gyro_log.h>

#include <memory>
#include <vector>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

#ifndef P2G_TO_STR
#define P2G_TO_STR
inline const char* toStr(const char* str) {
  return str ? str : "";
}
#endif  // P2G_TO_STR

using mtk::isphal::kISPExtBuf;

inline const char* toName(const kISPExtBuf index) {
  switch (index) {
  case kISPExtBuf::kISPExtBif_IN_HWME_STAT_0: return "ME_IN_HWME_A_STT";
  case kISPExtBuf::kISPExtBif_IN_HWME_STAT_FST_MD0:
                                        return "ME_IN_HWME_STAT_FST_MD0";
  case kISPExtBuf::kISPExtBif_IN_HWME_STAT_FMB_MD0:
                                        return "ME_IN_HWME_STAT_FMB_MD0 ";
  case kISPExtBuf::kISPExtBif_IN_HWME_STAT_1: return "ME_IN_HWME_B_STT";
  case kISPExtBuf::kISPExtBif_IN_HWME_STAT_FST_MD1:
                                        return "ME_IN_HWME_STAT_FST_MD1";
  case kISPExtBuf::kISPExtBif_IN_HWME_MODE_0_TUN_BUF: return "ME_IN_HWME_A_TUN";
  case kISPExtBuf::kISPExtBif_IN_FWME_FST: return "ME_IN_FWME_FST";
  case kISPExtBuf::kISPExtBif_IN_MEMM_MMG_FST: return "ME_IN_MMG_FST";
  case kISPExtBuf::kISPExtBif_IN_WPE_BW_INFO: return "ME_IN_WPE_BW_INFO";
  case kISPExtBuf::kISPExtBif_IN_GYRO_MV: return "ME_IN_GYRO_MV";
  case kISPExtBuf::kISPExtBif_IN_EIS_MV: return "ME_IN_EIS_MV";
  case kISPExtBuf::kISPExtBif_OUT_FWME_FST: return "ME_OUT_FWME_FST";
  case kISPExtBuf::kISPExtBif_OUT_FWMM_MIL: return "ME_OUT_FWMM_MIL";
  case kISPExtBuf::kISPExtBif_OUT_MEMM_MMG_FST: return "ME_OUT_MM_MIL";
  case kISPExtBuf::kISPExtBif_IN_WARP_MAP_X: return "IN_WARP_MAP_X";
  case kISPExtBuf::kISPExtBif_IN_WARP_MAP_Y: return "IN_WARP_MAP_Y";
  case kISPExtBuf::kISPExtBif_IN_AI_STREAMING_INFO:
                                        return "IN_AI_STREAMING_INFO";
  case kISPExtBuf::kISPExtBif_IN_STREAMING_CSMCSO: return "IN_STREAMING_CSMCSO";
  case kISPExtBuf::kISPExtBif_IN_P2_PRECISE_FD_INFO:
                                        return "IN_P2_PRECISE_FD_INFO";
  // FWME ICGyro
  case kISPExtBuf::kISPExtBif_IN_EIS_WPE_MAP_X: return "IN_EIS_WPE_MAP_X";
  case kISPExtBuf::kISPExtBif_IN_EIS_WPE_MAP_Y: return "IN_EIS_WPE_MAP_Y";
  case kISPExtBuf::kISPExtBif_IN_EIS_WPE_MAP_X_P: return "IN_EIS_WPE_MAP_X_P";
  case kISPExtBuf::kISPExtBif_IN_EIS_WPE_MAP_Y_P: return "IN_EIS_WPE_MAP_Y_P";
  case kISPExtBuf::kISPExtBif_INOUT_ICGYRO_MV: return "INOUT_ICGYRO_MV";
  case kISPExtBuf::kISPExtBif_OUT_ICGYRO_MIL: return "OUT_ICGYRO_MIL";
  case kISPExtBuf::kISPExtBif_OUT_ICGYRO_MMG_FST: return "OUT_ICGYRO_MMG_FST";
  case kISPExtBuf::kISPExtBif_OUT_ICGYRO_FST: return "OUT_ICGYRO_FST";
  default: return "UNKNOWN_BUF";
  }
}

struct MappingInfo_ISP;

struct ISPParam {
  using AiStreamingInfo = mtk::isphal::AiStreamingInfo;

  PEU_Stage mStage = PEU_Stage::UNKNOWN;
  std::shared_ptr<IMetadata> mP2HalInMetaObj;
  std::shared_ptr<AiStreamingInfo> mAiStrmInfoObj;
  mtk_halisp_metaset mInMeta;
  mtk_halisp_metaset mP2InMeta;
  mtk_halisp_metaset mOutMeta;
  mtk::isphal::IspTuningStatisticsP2 mInStt;
  mtk::isphal::IspTuningControl mControl;
  mtk::isphal::IspTuningBufferP2 mOutTun;
  MappingInfo_ISP* mMappingInfo = nullptr;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    log.print("%s stage(%d)/peu_stage(%s) action(%d) "
              "is_cache_ctrl(%d) is_bs(%d)",
              toStr(prefix), mControl.stage, toName(mStage), mControl.action,
              mControl.is_cache_ctrl, mControl.is_bs);
    P2G::print(log, mInMeta, "inMeta");
    P2G::print(log, mOutMeta, " outMeta");
    log.print("\n");
    P2G::print(log, mInStt.camsys_statistics, "p1_stt");
    P2G::print(log, mInStt.imgsys_statistics, "p2_stt");
    P2G::print(log, mInStt.imgsys_hist_buffer, "hist");
    P2G::print(log, mOutTun.p2_meta_buffer, "tun");
    P2G::print(log, mOutTun.in_image.first, "inBuf");
    for (unsigned i = 0, n = mOutTun.pq_info.size(); i < n; ++i) {
      log.print("PQ[%d] ", i);
      P2G::print(log, mOutTun.pq_info[i]);
    }
    for (unsigned i = 0, n = mOutTun.wpe_info.size(); i < n; ++i) {
      log.print("WPE[%d] ", i);
      P2G::print(log, mOutTun.wpe_info[i]);
    }
    P2G::print(log, mOutTun.p2In_p1Src_CropRzinfo, "p1Info");

    log.print("\n");
    for (const auto& buf : mInStt.reserved) {
        log.print("%s(%d) ", toName(buf.first), buf.first);
        P2G::print(log, buf.second, "ME_Reserved:");
    }
    log.print("\n");
  }
};

struct ISPParams {
  std::vector<ISPParam> mParams;
  std::shared_ptr<mtk::isphal::P2ISPFrameMetadataInfo> mFrameMetaInfo;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL, bool force = false) const {
    if (force || mParams.size()) {
      log.print("%sISPParams[%zu]=", toStr(prefix), mParams.size());
        log.print("\n");
      for (unsigned i = 0, n = mParams.size(); i < n; ++i) {
        log.print("\tISP[%d]: ", i);
        mParams[i].print(log);
        log.print("\n");
      }
      if (mFrameMetaInfo) {
        P2G::print(log, *(mFrameMetaInfo.get()), "P2ISPFrameMetaInfo");
      }
    }
  }
};

struct WarpMapInfo {
  mcam::IImageBuffer* mMap = NULL;  // out warpMap
  mcam::IImageBuffer* srcMap = NULL;  // src warpMap
  MSize mRefInSize;       // ex: inF0
  MRectF mRefOut;         // ex: outF0
  MSize mDomainSize;      // ex: inF1
  MRectF mDomainOut;      // ex: outF1, currently no used

  template <typename Log>
  void print(Log& log, const char* prefix = NULL, bool force = false) const {
    if (force || mMap) {
      MSize mapSize = mMap ? mMap->getImgSize() : MSize();
      log.print("%s map=%p mapSize=(%dx%d) imgDomain=(%dx%d)"
               "mRefInSize=(%dx%d) mRefOut=(%f,%f%fx%f)"
               "mDomainOut=(%f,%f,%fx%f)\n",
               toStr(prefix), mMap, mapSize.w, mapSize.h,
               mDomainSize.w, mDomainSize.h, mRefInSize.w,
               mRefInSize.h, mRefOut.p.x, mRefOut.p.y, mRefOut.s.w, mRefOut.s.h,
               mDomainOut.p.x, mDomainOut.p.y, mDomainOut.s.w, mDomainOut.s.h);
    }
  }
};

struct FWMVPParam {
  PEU_Stage mStage = UNKNOWN;
  FWMVP::IFWMVPAdapter::ProcessParam mIO;
  PPUtil::SENSOR_ID mSensorID;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL, bool force = false) const {
    if (force || mIO.mOut.size()) {
      log.print("%s sid(%u) stage(%s) In: ",
                toStr(prefix), mSensorID.u32(), toName(mStage));
      MSize mapSize = mIO.mIn ? mIO.mIn->getImgSize() : MSize();
      log.print("%s map=%p mapSize=(%dx%d) imgDomain=(%dx%d)\n",
                toStr(prefix), mIO.mIn, mapSize.w, mapSize.h,
                mIO.mDomainSize.w, mIO.mDomainSize.h);

      for (unsigned i = 0, n = mIO.mOut.size(); i < n; ++i) {
        log.print("Out[%d]:", i);
        MSize mapSize = mIO.mOut[i] ? mIO.mOut[i]->getImgSize() : MSize();
        log.print("%s map=%p mapSize=(%dx%d) imgDomain=(%dx%d)\n",
                  toStr(prefix), mIO.mOut[i], mapSize.w, mapSize.h,
                  mIO.mDomainSize.w, mIO.mDomainSize.h);
      }
    }
  }
};

struct FWMVPParams {
  std::vector<FWMVPParam> mParams;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    (void)prefix;
    for (const FWMVPParam& param : mParams) {
      param.print(log);
    }
  }
};

struct WMRParams {
  PEU_Stage mStage = UNKNOWN;
  WarpMapInfo mInfo;
  MCNR::DSRatio mRatio = MCNR::DSRatio::ANY;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL, bool force = false) const {
    if (force) {
      log.print("%s stage(%s) ratio(%s) In: ", toStr(prefix), toName(mStage),
                MCNR::toName(mRatio));
      mInfo.print(log);
    }
  }
};

struct GyroParam {
  mcam::IImageBuffer* mGyro = nullptr;
  std::shared_ptr<GyroInfo> mGyroInfo = nullptr;

  GyroParam(mcam::IImageBuffer* gyro, const std::shared_ptr<GyroInfo>& gyroInfo)
    : mGyro(gyro), mGyroInfo(gyroInfo) {}
};

struct GyroParams {
  PEU_Stage mStage = UNKNOWN;
  PPUtil::SENSOR_ID mSensorID;
  int mP1F0Width = 0;  // rrzWidth
  std::vector<GyroParam> mParams;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    log.print("%s stage(%s) sid=%d rrzWidth=%d #Gyros=%d ", toStr(prefix),
      toName(mStage), mSensorID.i32(), mP1F0Width, mParams.size());
    for (size_t i = 0; i < mParams.size(); ++i) {
      log.print("buf[%d]=%p ", i, mParams[i].mGyro);

      if (mParams[i].mGyroInfo)
        log.print("(%ux%u) ts=%" PRIu64 " ",
                  mParams[i].mGyroInfo->mSize.w,
                  mParams[i].mGyroInfo->mSize.h,
                  mParams[i].mGyroInfo->mTimestamp);
    }
  }
};

struct UtilResult {
  int mCostLevel = 0;
  int mPrevCostLevel = 0;
  bool mUseVeciCostDS = false;
  bool mUseVeciCostZero = false;
  bool mUseVeciTnrCostDS = false;
  bool mUseVeciTnrCostZero = false;
  bool mUseICGyroBuf = false;
};

struct MappingInfo_FP {
  struct TokenInfo {
    LazyHwFence* mpFence = nullptr;
    MUINT32* mpFpToken = nullptr;
  };

  struct BufferInfo {
    LazyImg* mpImg = nullptr;
    std::shared_ptr<mcam::IImageBuffer>* mpFpBuffer = nullptr;
    NSImgStream::IMG_PORT mPortIdx;
    bool mbNeedSyncCache = false;
  };
  // remove mParam after cluster support fp
  NSImgStream::FrameParams* mParam = nullptr;
  std::vector<BufferInfo> mBufferInfos;
  std::vector<BufferInfo> mTccsoBufferInfos;
  std::vector<TokenInfo> mTokenInfos;

  template <typename Log>
  void printBufferInfos(Log& log, const std::vector<BufferInfo>& infos,
                      const char* prefix = NULL) const {
    log.print("[MappingInfo_FP] %s\n", prefix ? prefix : "");
    for (auto& info : infos) {
      auto& pImg = info.mpImg;
      auto& pFPImg = info.mpFpBuffer;
      log.print("[MappingInfo_FP] pImg @%p -> pFPImg @%p "
                "(port: %s, needSyncCache : %d)\n", pImg, pFPImg,
                toName(info.mPortIdx), info.mbNeedSyncCache);
    }
  }

  template <typename Log>
  void print(Log& log) const {
    log.print("\n[MappingInfo_FP] stage (%s)\n",
              mParam ? toName(static_cast<PEU_Stage>((*mParam).mStage)) : "");
    printBufferInfos(log, mBufferInfos, "BufferInfos");
    printBufferInfos(log, mTccsoBufferInfos, "TccsoBufferInfos");

    log.print("[MappingInfo_FP] TokenInfos\n");
    for (auto& info : mTokenInfos) {
      auto& pFence = info.mpFence;
      auto& pFpToken = info.mpFpToken;
      log.print("[MappingInfo_FP] pFence @%p -> pToken @%p\n",
                pFence, pFpToken);
    }
  }
};

struct MappingInfos_FP {
  std::vector<MappingInfo_FP> mvMappingInfos;

  template <typename Log>
  void print(Log& log) const {
    for (const auto& info : mvMappingInfos) {
      info.print(log);
    }
  }
};

struct FrameParamPack {
  NSImgStream::FrameParams* mpFrame = nullptr;
  MappingInfo_FP* mpMappingInfo = nullptr;
};

struct MappingInfo_ISP {
  struct BufferInfo {
    LazyImg* mpImg = nullptr;
    mtk::isphal::Buffer* mpISPImg = nullptr;
    MUINT32 mIdx;
    MSize mSize;
    bool mbNeedSyncCache = false;
    mtk::isphal::kISPExtBuf mKey;
  };
  ISPParam* mParam = nullptr;
  std::vector<BufferInfo> mBufferInfos;

  template <typename Log>
  void print(Log& log) const {
    log.print("\n[MappingInfo_ISP] stage (%s)\n",
              mParam ? toName((*mParam).mStage) : "");
    for (auto& info : mBufferInfos) {
      log.print("[MappingInfo_ISP] pImg @%p --> pISPImg @%p "
               "(rsv: %s, needCache : %d)\n",
                info.mpImg, info.mpISPImg,
                toName(info.mKey), info.mbNeedSyncCache);
    }
  }
};

struct MappingInfos_ISP {
  std::vector<MappingInfo_ISP> mvMappingInfos;

  template <typename Log>
  void print(Log& log) const {
    for (const auto& info : mvMappingInfos) {
      info.print(log);
    }
  }
};

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_WRAPPER_TYPE_H_
