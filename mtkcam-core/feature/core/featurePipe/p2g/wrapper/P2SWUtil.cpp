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
#include <mtkcam-core/feature/utils/p2/P2Trace.h>
#include <p2g/p2gMgr/SkipMgr.h>
#include <p2g/wrapper/MetaUtil.h>
#include <p2g/wrapper/StageUtil.h>
#include <p2g/wrapper/Wrapper.h>

#include <list>
#include <memory>
#include <unordered_map>
#include <vector>
#include <algorithm>
#include <utility>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "P2SWUtil"
#define PIPE_TRACE TRACE_P2SW_UTIL
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

#define ISP7_SW_STAGE_READY 1

#define ISP_IN_HWME_A_STT mtk::isphal::kISPExtBif_IN_HWME_STAT_0
#define ISP_IN_HWME_A_FST mtk::isphal::kISPExtBif_IN_HWME_STAT_FST_MD0
#define ISP_IN_HWME_A_FMB0 mtk::isphal::kISPExtBif_IN_HWME_STAT_FMB_MD0
#define ISP_IN_HWME_B_STT mtk::isphal::kISPExtBif_IN_HWME_STAT_1
#define ISP_IN_HWME_B_FST mtk::isphal::kISPExtBif_IN_HWME_STAT_FST_MD1
#define ISP_IN_HWME_A_TUN mtk::isphal::kISPExtBif_IN_HWME_MODE_0_TUN_BUF
#define ISP_IN_FWME_A_FST mtk::isphal::kISPExtBif_IN_FWME_FST
#define ISP_IN_MEMM_FST mtk::isphal::kISPExtBif_IN_MEMM_MMG_FST
#define ISP_IN_WPE_BW_INFO mtk::isphal::kISPExtBif_IN_WPE_BW_INFO
#define ISP_IN_GYRO_MV mtk::isphal::kISPExtBif_IN_GYRO_MV
#define ISP_IN_EIS_MV mtk::isphal::kISPExtBif_IN_EIS_MV
#define ISP_OUT_FWME_A_FST mtk::isphal::kISPExtBif_OUT_FWME_FST
#define ISP_OUT_FWMM_MIL mtk::isphal::kISPExtBif_OUT_FWMM_MIL
#define ISP_OUT_MEMM_FST mtk::isphal::kISPExtBif_OUT_MEMM_MMG_FST
#define ISP_IN_WARP_MAP_X mtk::isphal::kISPExtBif_IN_WARP_MAP_X
#define ISP_IN_WARP_MAP_Y mtk::isphal::kISPExtBif_IN_WARP_MAP_Y
#define ISP_IN_AI_STREAMING_INFO \
              mtk::isphal::kISPExtBif_IN_AI_STREAMING_INFO
#define ISP_IN_STREAMING_CSMCSO mtk::isphal::kISPExtBif_IN_STREAMING_CSMCSO
#define ISP_PRECISE_FD mtk::isphal::kISPExtBif_IN_P2_PRECISE_FD_INFO
// FWME ICGyro
#define ISP_IN_EIS_WPE_MAP_X mtk::isphal::kISPExtBif_IN_EIS_WPE_MAP_X
#define ISP_IN_EIS_WPE_MAP_Y mtk::isphal::kISPExtBif_IN_EIS_WPE_MAP_Y
#define ISP_IN_EIS_WPE_MAP_X_P mtk::isphal::kISPExtBif_IN_EIS_WPE_MAP_X_P
#define ISP_IN_EIS_WPE_MAP_Y_P mtk::isphal::kISPExtBif_IN_EIS_WPE_MAP_Y_P
#define ISP_INOUT_ICGYRO_MV mtk::isphal::kISPExtBif_INOUT_ICGYRO_MV
#define ISP_OUT_ICGYRO_MIL mtk::isphal::kISPExtBif_OUT_ICGYRO_MIL
#define ISP_OUT_ICGYRO_MMG_FST mtk::isphal::kISPExtBif_OUT_ICGYRO_MMG_FST
#define ISP_OUT_ICGYRO_FST mtk::isphal::kISPExtBif_OUT_ICGYRO_FST

using mtk::isphal::Buffer;
using mtk::isphal::kISPExtBuf;
using mtk::isphal::kIspWPEType;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

using mtk::isphal::IspTuningControl;
using mtk::isphal::msyuv_dsMode;
using mtk::isphal::WarpingParam;
using mtk::isphal::CropRzInfo;
using mtk::isphal::AiStreamingInfo;
using BufferInfo = MappingInfo_ISP::BufferInfo;

bool acquireTunBuffer(ISPParam& param,
                      const FrameSetting& setting,
                      const PEU& peu) {
  TRACE_FUNC_ENTER();
  (void)param;
  bool ret = true;
  if (!peu.mSWOut.mTuning || !setting.mPassData) {
    MY_LOGE("invalid config: stage(%s), tuning(%p) passData(%p)",
            toName(peu.mStage), peu.mSWOut.mTuning.get().get(),
            setting.mPassData.get());
    ret = false;
  } else {
    peu.mSWOut.mTuning.get()->acquire();
    if (setting.mPassData->mForceErase) {
      peu.mSWOut.mTuning.get()->erase();
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

mtk::isphal::Buffer toISPHalBuffer(const LazyImg& img, MUINT32 index,
                                   const MSize& size) {
  TRACE_FUNC_ENTER();
  mtk::isphal::Buffer buffer;
  mcam::IImageBuffer* ptr = img ? img->getBufferPtr() : NULL;
  if (ptr) {
    MY_LOGF_IF(ptr->getPlaneCount() <= index,
                "!!err: ISP buf plane count <= index(%d)", index);
    buffer = mtk::isphal::Buffer(ptr->getBufVA(index), ptr->getFD(),
                                 ptr->getPlaneOffsetInBytes(index),
                                 ptr->getBufSizeInBytes(index),
                                 static_cast<NSCam::EImageFormat>(
                                   ptr->getImgFormat()),
                                 size.w, size.h,
                                 ptr->getBufStridesInBytes(index));
  }
  TRACE_FUNC_EXIT();
  return buffer;
}

mtk::isphal::Buffer toISPHalBuffer(const LazyImg& img, MUINT32 index = 0) {
  return toISPHalBuffer(img, index, MSize(0, 0));
}

kIspWPEType toIspWpeHwType(const WPEInfo::WPE_HW hwType) {
  switch (hwType) {
    case WPEInfo::WPE_EIS:  return kIspWPEType::kWPE_EIS;
    case WPEInfo::WPE_TNR:  return kIspWPEType::kWPE_TNR;
    case WPEInfo::WPE_LITE: return kIspWPEType::kWPE_LITE;
    default: MY_LOGE("invalid type(%u)", hwType); return kIspWPEType::kWPE_EIS;
  }
}

bool isMotionMap(const WPEInfo::WPE_TYPE wpeType) {
  switch (wpeType) {
    case WPEInfo::WPE_WARPMAP:    return false;
    case WPEInfo::WPE_MOTIONMAP:  return true;
    default: MY_LOGE("invalid wpe type(%u)", wpeType); return false;
  }
}

mtk::isphal::WPEInfo toIspWpeInfo(const WPEInfo &info) {
  TRACE_FUNC_ENTER();
  mtk::isphal::WPEInfo wpeInfo;
  wpeInfo.buf_id = toIspWpeHwType(info.mHw);
  wpeInfo.is_motion = isMotionMap(info.mType);
  TRACE_FUNC_EXIT();
  return wpeInfo;
}

static void updateP1ClipInfo(CropRzInfo& out, const FrameSetting& setting) {
  MRect crp = setting.mPassData->mP1F0Desc.mTGClip.toMRect();
  out.crop_ofst.width = crp.p.x;
  out.crop_ofst.height = crp.p.y;
  out.crop_size.width = crp.s.w;
  out.crop_size.height = crp.s.h;
  out.out_size.width = setting.mPassData->mP1F0Desc.mTGClipOut.w;
  out.out_size.height = setting.mPassData->mP1F0Desc.mTGClipOut.h;
  out.isFullSize = false;
}

using ISPBufferMap = std::unordered_map<kISPExtBuf, Buffer>;

void push_mappingInfo_buffer(std::vector<BufferInfo>& mapping_infos,
                             const BPDstImg& src,
                             mtk::isphal::Buffer& dst,
                             const MUINT32& idx,
                             const MSize& size,
                             const kISPExtBuf& key,
                             bool needSyncCache = false) {
    mapping_infos.emplace_back();
    auto& mapping_info = mapping_infos.back();
    mapping_info.mpImg = const_cast<LazyImg*>(&src.get());
    mapping_info.mpISPImg = &(dst);
    mapping_info.mIdx = idx;
    mapping_info.mSize = size;
    mapping_info.mKey = key;
    mapping_info.mbNeedSyncCache = needSyncCache;
}

static void push_reserved(ISPParam& param, ISPBufferMap& rsvMap,
                          kISPExtBuf key, const BPDstImg& bp_buf,
                          MUINT32 idx = 0, bool needSyncCache = false) {
  const LazyImg& buf = bp_buf.get();
  const auto& stage = param.mStage;
  auto& buffer_infos = (*param.mMappingInfo).mBufferInfos;

  MSize size;

  if (buf) {
    buf->acquire();
    size = buf->getImgSize();
    rsvMap[key] = toISPHalBuffer(buf, idx, size);
    push_mappingInfo_buffer(buffer_infos, bp_buf, rsvMap[key],
                            idx, size, key, needSyncCache);
  }

  MY_LOGD_IF(0, "me: stage(%s), rsv[%s](%p) size(%dx%d)",
             toName(stage), toName(key), buf.get(), size.w, size.h);
}

static void push_reserved(ISPParam& param, ISPBufferMap& rsvMap,
                          kISPExtBuf key, const BPDstImg& bp_buf,
                          MUINT32 idx, const MSize& size,
                          bool needSyncCache = false) {
  const LazyImg& buf = bp_buf.get();
  const auto& stage = param.mStage;
  auto& buffer_infos = (*param.mMappingInfo).mBufferInfos;

  if (buf) {
    buf->acquire();
    rsvMap[key] = toISPHalBuffer(buf, idx, size);
    push_mappingInfo_buffer(buffer_infos, bp_buf, rsvMap[key],
                            idx, size, key, needSyncCache);
  }

  MY_LOGD_IF(0, "me: stage(%s), rsv[%s](%p) size(%dx%d)",
             toName(stage), toName(key), buf.get(), size.w, size.h);
}

static void push_reserved(ISPParam& param, ISPBufferMap& rsvMap,
                          kISPExtBuf key, const BPDstImg& bp_buf,
                          const MSize& size) {
  push_reserved(param, rsvMap, key, bp_buf, 0, size, false);
}

static void addInImage(ISPParam& param, const FrameSetting& setting,
                      const PEU& peu) {
  TRACE_FUNC_ENTER();
  if (peu.mRealInSize.w && peu.mRealInSize.h) {
    mtk::isphal::ImageBuffer img(peu.mRealInSize.w, peu.mRealInSize.h, 10,
                                 mtk::isphal::kImageDomainYUV,
                                 peu.mSWIn.mColorSpace);
    param.mOutTun.in_image.first = img;
  } else if (peu.mStage ==  SW_ME_MM) {
    auto& staticPass = setting.mPassData->mStaticPassValue;
    const auto& f0Size = staticPass->mF0DipInSize;
    mtk::isphal::ImageBuffer img(f0Size.w, f0Size.h, 10,
                                 mtk::isphal::kImageDomainYUV,
                                 peu.mSWIn.mColorSpace);
    param.mOutTun.in_image.first = img;
  }
  TRACE_FUNC_EXIT();
}

static void updateISPCacheBuffer(const PEU& peu,
                                 MappingInfo_ISP& pInfo) {
  for (auto& info : pInfo.mBufferInfos) {
    const auto& buf = *(info.mpImg);
    auto& isp_buffer = *(info.mpISPImg);
    const auto& idx = info.mIdx;
    const auto& size = info.mSize;
    const auto& key = info.mKey;
    if (info.mbNeedSyncCache) {
      syncCache(buf, mcam::eCACHECTRL_INVALID);
    }
    if (buf) {
      buf->acquire();
      isp_buffer = toISPHalBuffer(buf, idx, size);
    } else {
      MY_LOGF("buf is invalid for skip flow (stage(%s), rsv[%s] "
              "), bp addr : @%p)",  toName(peu.mStage), toName(key),
              info.mpImg);
    }
  }
}

static void configParam_ME_3PASS_MODE_0(ISPParam& param,
                                        const FrameSetting& setting,
                                        const PEU& peu) {
  TRACE_FUNC_ENTER();
  auto& staticPass = setting.mPassData->mStaticPassValue;
  std::unordered_map<kISPExtBuf, Buffer>& sttRsv = param.mInStt.reserved;
  // [FWME0/in]
  //   FWTCY_FST       <-- isphal
  //   FWME0_nvram     <-- isphal
  //   iso             <-- isphal?
  push_reserved(param, sttRsv, ISP_IN_FWME_A_FST, peu.mSWIn.mFWME_A_FST_P);
  push_reserved(param, sttRsv, ISP_IN_MEMM_FST, peu.mSWIn.mMM_FST_P);

  syncCache(peu.mSWIn.mME_A_FST_P.get(), mcam::eCACHECTRL_INVALID);
  push_reserved(param, sttRsv, ISP_IN_HWME_A_FST,
                peu.mSWIn.mME_A_FST_P, 0, true);
  syncCache(peu.mSWIn.mME_B_FST_P.get(), mcam::eCACHECTRL_INVALID);
  push_reserved(param, sttRsv, ISP_IN_HWME_B_FST,
                peu.mSWIn.mME_B_FST_P, 0, true);

  // [ICGyro/in]
  const auto& gyroInfo = peu.mSWIn.mME_GYRO_INFO.get();
  const MSize& size = gyroInfo && !!(gyroInfo->mSize) ?
    gyroInfo->mSize : staticPass->mGyroMVSize;
  push_reserved(param, sttRsv, ISP_INOUT_ICGYRO_MV, peu.mSWIn.mME_GYRO, size);

  const BPDstImg& curr = peu.mSWIn.mEIS_WPE_MAP;
  if (curr) {
    push_reserved(param, sttRsv, ISP_IN_EIS_WPE_MAP_X, curr, 0);
    push_reserved(param, sttRsv, ISP_IN_EIS_WPE_MAP_Y, curr, 1);
  }

  const BPDstImg& prev = peu.mSWIn.mEIS_WPE_MAP_P;
  if (prev) {
    push_reserved(param, sttRsv, ISP_IN_EIS_WPE_MAP_X_P, prev, 0);
    push_reserved(param, sttRsv, ISP_IN_EIS_WPE_MAP_Y_P, prev, 1);
  }

  // [FWME0/out]
  //   FWME0_FST       <-- PEU
  push_reserved(param, sttRsv, ISP_OUT_FWME_A_FST, peu.mSWOut.mFWME_A_FST);

  // [ICGyro/out]
  push_reserved(param, sttRsv, ISP_OUT_ICGYRO_FST, peu.mSWOut.mICGYRO_FST);

  // [FWCFG0/in]
  //   FWTCY_FST       <-- isphal
  //   FWCFG0_nvram    <-- isphal
  //   FWCFG0_shade    <-- isphal/p2drv

  // [FWCFG0/out]
  //   FWCFG0_HWREG    <-- PEU_SWOut::mTuning from acquireTunBuffer(..)

  TRACE_FUNC_EXIT();
}

static void configParam_ME_MM(ISPParam& param,
                              const FrameSetting& setting,
                              const PEU& peu) {
  TRACE_FUNC_ENTER();
  auto& staticPass = setting.mPassData->mStaticPassValue;

  std::unordered_map<kISPExtBuf, Buffer>& sttRsv = param.mInStt.reserved;

  // [FWMM/in]
  syncCache(peu.mSWIn.mME_A_FST.get(), mcam::eCACHECTRL_INVALID);
  push_reserved(param, sttRsv, ISP_IN_HWME_A_FST,
                peu.mSWIn.mME_A_FST, 0, true);
  syncCache(peu.mSWIn.mME_A_FMB0.get(), mcam::eCACHECTRL_INVALID);
  push_reserved(param, sttRsv, ISP_IN_HWME_A_FMB0,
                peu.mSWIn.mME_A_FMB0, 0, true);
  const auto& gyroInfo = peu.mSWIn.mME_GYRO_INFO.get();
  push_reserved(param, sttRsv, ISP_IN_GYRO_MV,
                peu.mSWIn.mME_GYRO, gyroInfo && !!(gyroInfo->mSize) ?
                gyroInfo->mSize : staticPass->mGyroMVSize);
  push_reserved(param, sttRsv, ISP_IN_EIS_MV,
                peu.mSWIn.mME_EIS_MV, setting.mPassData->mEISMVSize);
  //   nvram                    <-- isphal
  //   P1 out w/h               <-- isphal

  // [FWMM/out]
  push_reserved(param, sttRsv, ISP_OUT_FWMM_MIL, peu.mSWOut.mFWMM_MIL);
  push_reserved(param, sttRsv, ISP_OUT_MEMM_FST, peu.mSWOut.mFWMM_FST);

  TRACE_FUNC_EXIT();
}

static void configParam_ME_1PASS(ISPParam& param,
                                 const FrameSetting& setting,
                                 const PEU& peu) {
  TRACE_FUNC_ENTER();
  (void)setting;
  IspTuningControl& tunCtrl = param.mControl;
  tunCtrl.stage = SW_ME_1PASS;

  std::unordered_map<kISPExtBuf, Buffer>& sttRsv = param.mInStt.reserved;
  // [FWME0/in]
  //   FWTCY_FST       <-- isphal
  //   FWME0_nvram     <-- isphal
  //   iso             <-- isphal?
  syncCache(peu.mSWIn.mME_A_FST_P.get(), mcam::eCACHECTRL_INVALID);
  push_reserved(param, sttRsv, ISP_IN_HWME_A_FST,
                peu.mSWIn.mME_A_FST_P, 0, true);
  push_reserved(param, sttRsv, ISP_IN_HWME_B_FST, peu.mSWIn.mME_A_FST_P);
  push_reserved(param, sttRsv, ISP_IN_FWME_A_FST, peu.mSWIn.mFWME_A_FST_P);

  // [FWME0/out]
  //   FWME0_FST       <-- PEU
  push_reserved(param, sttRsv, ISP_OUT_FWME_A_FST, peu.mSWOut.mFWME_A_FST);

  // [FWCFG0/in]
  //   FWTCY_FST       <-- isphal
  //   FWME0_FST       <-- FWME0
  //   FWCFG0_nvram    <-- isphal
  //   FWCFG0_shade    <-- isphal/p2drv

  // [FWCFG0/out]
  //   FWCFG0_HWREG    <-- PEU::mSWOut.mTuning, done in acquireTunBuffer(..)

  TRACE_FUNC_EXIT();
}

static void configParam_ME_1PASS_MODE_3(ISPParam& param,
                                 const FrameSetting& setting,
                                 const PEU& peu) {
  TRACE_FUNC_ENTER();
  IspTuningControl& tunCtrl = param.mControl;
  tunCtrl.stage = SW_ME_1PASS_MODE_3;

  std::unordered_map<kISPExtBuf, Buffer>& sttRsv = param.mInStt.reserved;

  auto& staticPass = setting.mPassData->mStaticPassValue;

  // [FWME0/in]
  //   FWTCY_FST       <-- isphal
  //   FWME0_nvram     <-- isphal
  //   iso             <-- isphal?
  syncCache(peu.mSWIn.mME_A_FST_P.get(), mcam::eCACHECTRL_INVALID);
  push_reserved(param, sttRsv, ISP_IN_HWME_A_FST,
                peu.mSWIn.mME_A_FST_P, 0, true);
  push_reserved(param, sttRsv, ISP_IN_HWME_B_FST, peu.mSWIn.mME_A_FST_P);
  push_reserved(param, sttRsv, ISP_IN_FWME_A_FST, peu.mSWIn.mFWME_A_FST_P);

  // [ICGyro/in]
  const auto& gyroInfo = peu.mSWIn.mME_GYRO_INFO.get();
  const MSize& size = gyroInfo && !!(gyroInfo->mSize) ?
    gyroInfo->mSize : staticPass->mGyroMVSize;
  push_reserved(param, sttRsv, ISP_INOUT_ICGYRO_MV, peu.mSWIn.mME_GYRO, size);

  const BPDstImg& curr = peu.mSWIn.mEIS_WPE_MAP;
  if (curr) {
    push_reserved(param, sttRsv, ISP_IN_EIS_WPE_MAP_X, curr, 0);
    push_reserved(param, sttRsv, ISP_IN_EIS_WPE_MAP_Y, curr, 1);
  }

  const BPDstImg& prev = peu.mSWIn.mEIS_WPE_MAP_P;
  if (prev) {
    push_reserved(param, sttRsv, ISP_IN_EIS_WPE_MAP_X_P, prev, 0);
    push_reserved(param, sttRsv, ISP_IN_EIS_WPE_MAP_Y_P, prev, 1);
  }

  syncCache(peu.mSWIn.mMM_FST_P.get(), mcam::eCACHECTRL_INVALID);
  push_reserved(param, sttRsv, ISP_IN_MEMM_FST,
                peu.mSWIn.mMM_FST_P, 0, true);

  // [FWME0/out]
  //   FWME0_FST       <-- PEU
  push_reserved(param, sttRsv, ISP_OUT_FWME_A_FST, peu.mSWOut.mFWME_A_FST);

  // [ICGyro/out]
  push_reserved(param, sttRsv, ISP_OUT_ICGYRO_MIL,
                peu.mSWOut.mICGYRO_MIL,
                peu.mSWOut.mICGYRO_MIL.get()->getImgSize());
  push_reserved(param, sttRsv, ISP_OUT_ICGYRO_MMG_FST,
                peu.mSWOut.mICGYRO_MM_FST);
  push_reserved(param, sttRsv, ISP_OUT_ICGYRO_FST, peu.mSWOut.mICGYRO_FST);

  // [FWCFG0/in]
  //   FWTCY_FST       <-- isphal
  //   FWME0_FST       <-- FWME0
  //   FWCFG0_nvram    <-- isphal
  //   FWCFG0_shade    <-- isphal/p2drv

  // [FWCFG0/out]
  //   FWCFG0_HWREG    <-- PEU::mSWOut.mTuning, done in acquireTunBuffer(..)

  TRACE_FUNC_EXIT();
}

static void configParam_ME_BATCH(ISPParam& param,
                                 const FrameSetting& setting,
                                 const PEU& peu) {
  TRACE_FUNC_ENTER();
  configParam_ME_1PASS(param, setting, peu);
  TRACE_FUNC_EXIT();
}

static void configParam_ME_BATCH_MODE_3(ISPParam& param,
                                        const FrameSetting& setting,
                                        const PEU& peu) {
  TRACE_FUNC_ENTER();
  configParam_ME_1PASS_MODE_3(param, setting, peu);
  TRACE_FUNC_EXIT();
}

static void configParam_ME(ISPParam& param,
                           const FrameSetting& setting,
                           const PEU& peu) {
  TRACE_FUNC_ENTER();
  switch (peu.mStage) {
    case SW_ME_3PASS_MODE_0:
      configParam_ME_3PASS_MODE_0(param, setting, peu);
      break;
    case SW_ME_MM:
      configParam_ME_MM(param, setting, peu);
      break;
    case SW_ME_1PASS:
      configParam_ME_1PASS(param, setting, peu);
      break;
    case SW_ME_1PASS_MODE_3:
      configParam_ME_1PASS_MODE_3(param, setting, peu);
      break;
    case SW_ME_BATCH:
      configParam_ME_BATCH(param, setting, peu);
      break;
    case SW_ME_BATCH_MODE_3:
      configParam_ME_BATCH_MODE_3(param, setting, peu);
      break;
    default:
      break;
  }

  TRACE_FUNC_EXIT();
}

static bool extractAIStrmInfo(std::shared_ptr<AiStreamingInfo>& info,
                              const FrameSetting& setting,
                              const LazyImg& img) {
  mcam::IImageBuffer* ptr = img ? img->getBufferPtr() : NULL;

  bool ret = false;
  if (ptr) {
    const auto& aiSegInfo = setting.mPassData->mAisegInfo;
    info->frameId = aiSegInfo->mReqNo;
    info->width = aiSegInfo->mWidth;
    info->height = aiSegInfo->mHeight;
    info->isAiSegMapValid = aiSegInfo->mAISegMapValid;
    info->sematic_class_ver = aiSegInfo->mSemanticClassVer;
    info->mapAddress = reinterpret_cast<MUINT8*>(ptr->getBufVA(0));
    info->cvmapOffset = aiSegInfo->mCvOffset;
    info->labelmapOffset = aiSegInfo->mLabelOffset;
    info->pPDInfo = aiSegInfo->mpAISegDetectInfo;
    ret = true;
  }
  return ret;
}

static void configParam_DIP(ISPParam& param,
                           const FrameSetting& setting,
                           const PEU& peu) {
  push_reserved(param, param.mInStt.reserved,
        ISP_IN_FWME_A_FST, peu.mSWIn.mFWME_A_FST);

  if (setting.mAISegEnable || setting.mAIColorEnable) {
    // AISeg(AiTNC): stage F0 / AIColor: stage F1
    syncCache(peu.mSWIn.mCSMCSI_FW.get(), mcam::eCACHECTRL_INVALID);
    bool ret = extractAIStrmInfo(param.mAiStrmInfoObj, setting,
                                 peu.mSWIn.mCSMCSI_FW.get());
    if (ret) {
      param.mInStt.reserved[ISP_IN_AI_STREAMING_INFO]
          = mtk::isphal::Buffer(
              reinterpret_cast<intptr_t>(param.mAiStrmInfoObj.get()),
              0, 0, sizeof(ISP_IN_AI_STREAMING_INFO));
    }
  }
  if (setting.mAIColorEnable) {
    // AIColor: stage F0
    syncCache(peu.mSWIn.mCSMCSO_FW.get(), mcam::eCACHECTRL_INVALID);
    push_reserved(param, param.mInStt.reserved,
        ISP_IN_STREAMING_CSMCSO, peu.mSWIn.mCSMCSO_FW,
        0, true);  // input of FW_AIColor
  }
}

static void configPQInfo(ISPParam& param, const PEU& peu) {
  TRACE_FUNC_ENTER();
  unsigned idx = 0;
  for (const auto& outAttr : peu.mSWIn.mOutAttrArray) {
    if (outAttr.isCropValid()) {
      mtk::isphal::PQInfo pqinfo;

      pqinfo.CropSize.width = outAttr.mCrop.s.w;
      pqinfo.CropSize.height = outAttr.mCrop.s.h;

      pqinfo.OutSize.width = outAttr.mScale.w;
      pqinfo.OutSize.height = outAttr.mScale.h;

      pqinfo.serial_id = idx+1;  // FIXME: base > 0
      pqinfo.ctrl = (outAttr.isPQ() ? mtk::isphal::kIspPQControlModeAuto
                                    : mtk::isphal::kIspPQControlModeOff);
      pqinfo.active_tcc = outAttr.isPQ() ? true : false;
      param.mOutTun.pq_info.push_back(pqinfo);
    }
    idx++;
  }
  TRACE_FUNC_EXIT();
}

static void configWPEInfo(ISPParam& param, const PEU& peu) {
  for (auto& info : peu.mHwInfo.mWPEInfos) {
    param.mOutTun.wpe_info.emplace_back(toIspWpeInfo(info));
  }
}

static void configStageInMetaInfo(ISPParam& param,
                                  const PEU& peu,
                                  const FrameSetting& setting) {
  auto& stageMetaInfo = param.mOutTun.stageMetaInfo;

  if (peu.mType == PEU_Type::SW_DIP
      && MCNR::hasMCNR(setting.mPassData->mStaticPassValue->mDSMode)) {
    if (!stageMetaInfo) {
      stageMetaInfo = std::make_shared<mtk::isphal::P2ISPStageMetadataInfo>();
    }
    stageMetaInfo->tnr_scale_index = (int32_t)peu.mDSInfo.mIndex;
    if (peu.hasAttr(PEU::Attr::USE_INK)) {
      stageMetaInfo->tnr_ink_mode = 1;
    }
  } else if (peu.mType == PEU_Type::SW_ME) {
    if (!stageMetaInfo) {
      stageMetaInfo = std::make_shared<mtk::isphal::P2ISPStageMetadataInfo>();
    }
    if (peu.mSWIn.mME_GYRO_INFO) {
      stageMetaInfo->gyro_timestamp = peu.mSWIn.mME_GYRO_INFO.get()->mTimestamp;
      stageMetaInfo->wpe_timestamp = setting.mPassData->mP1FrameStartTS;
    }
  }
}

static void configParam(ISPParam& param,
                        const FrameSetting& setting,
                        const PEU& peu) {
  TRACE_FUNC_ENTER();
  const LazyImg& p1stt = peu.mSWIn.mP1_STT.get();
  const LazyImg& p2stt = peu.mSWIn.mTR_STT.get();  // now only use TR STT
  const LazyImg& tun = peu.mSWOut.mTuning.get();
  const LazyImg& hist = peu.mSWIn.mSW_HIST.get();
  IMetadata* appIn = peu.mSWIn.mAppInMeta.get();
  IMetadata* halIn = peu.mSWIn.mHalInMeta.get();
  IMetadata* appOut = peu.mSWOut.mAppOutMeta.get();
  IMetadata* halOut = peu.mSWOut.mHalOutMeta.get();

  syncCache(p2stt, mcam::eCACHECTRL_INVALID);

  param.mStage = peu.mStage;
  param.mInStt.camsys_statistics = toISPHalBuffer(p1stt);
  param.mInStt.imgsys_statistics = toISPHalBuffer(p2stt);
  param.mInStt.imgsys_hist_buffer = toISPHalBuffer(hist);
  param.mP2HalInMetaObj = std::make_shared<IMetadata>();
  param.mAiStrmInfoObj = setting.mAISegEnable ?
                            std::make_shared<AiStreamingInfo>() : nullptr;
  param.mP2InMeta.halMeta = param.mP2HalInMetaObj.get();
  param.mInMeta.appMeta = appIn;
  param.mInMeta.halMeta = halIn;
  param.mOutMeta.appMeta = appOut;
  param.mOutMeta.halMeta = halOut;

  if (peu.mType == PEU_Type::SW_ME) {
    configParam_ME(param, setting, peu);
  }

  if (peu.mType == PEU_Type::SW_DIP) {
    configParam_DIP(param, setting, peu);
  }

  if (peu.mSWIn.mISP_WPE_MAP) {
    const LazyImg& wmap = peu.mSWIn.mISP_WPE_MAP.get();
    MSize imgSize = wmap->getImgSize();
    param.mInStt.reserved[ISP_IN_WARP_MAP_X] =
      toISPHalBuffer(wmap, 0, imgSize);
    param.mInStt.reserved[ISP_IN_WARP_MAP_Y] =
      toISPHalBuffer(wmap, 1, imgSize);
  }

  addInImage(param, setting, peu);

  uint32_t ispStage = StageUtil::toISPStage(peu.mStage, peu.mHwInfo);
  MY_LOGF_IF(ISP7_SW_STAGE_READY && !StageUtil::isValid(ispStage),
             "map stage(%d)(%s) failed !!", peu.mStage, toName(peu.mStage));
  param.mControl.stage = ispStage;
  param.mControl.action = setting.mPassData->mTuningAction;
  param.mControl.is_cache_ctrl = setting.mIsCtrlCache;
  if (param.mControl.is_cache_ctrl) {
    param.mControl.is_bs = StageUtil::isBS(peu.mStage);
  }
  param.mOutTun.p2_meta_buffer = toISPHalBuffer(tun);

  configPQInfo(param, peu);
  configWPEInfo(param, peu);
  configStageInMetaInfo(param, peu, setting);

  if (peu.hasAttr(PEU::Attr::USE_FD_DATA)
        && setting.mPassData->mNewFD.valid()) {
    param.mInStt.reserved[ISP_PRECISE_FD] = mtk::isphal::Buffer(
             setting.mPassData->mNewFD.getFaceMetaPtr(),
                     0, 0, setting.mPassData->mNewFD.mSize);
  }
  if (peu.hasAttr(PEU::Attr::USE_F0_TG_CLIP)) {
    updateP1ClipInfo(param.mOutTun.p2In_p1Src_CropRzinfo, setting);
  }

  TRACE_FUNC_EXIT();
}

static void configParam_Skip(ISPParam& param,
                             const FrameSetting& setting,
                             const PEU& peu,
                             MappingInfo_ISP& mapping_info) {
  TRACE_FUNC_ENTER();
  const LazyImg& p1stt = peu.mSWIn.mP1_STT.get();
  const LazyImg& p2stt = peu.mSWIn.mTR_STT.get();  // now only use TR STT
  const LazyImg& tun = peu.mSWOut.mTuning.get();
  const LazyImg& hist = peu.mSWIn.mSW_HIST.get();
  IMetadata* appIn = peu.mSWIn.mAppInMeta.get();
  IMetadata* halIn = peu.mSWIn.mHalInMeta.get();
  IMetadata* appOut = peu.mSWOut.mAppOutMeta.get();
  IMetadata* halOut = peu.mSWOut.mHalOutMeta.get();

  syncCache(p2stt, mcam::eCACHECTRL_INVALID);
  param.mInStt.camsys_statistics = toISPHalBuffer(p1stt);
  param.mInStt.imgsys_statistics = toISPHalBuffer(p2stt);
  param.mInStt.imgsys_hist_buffer = toISPHalBuffer(hist);
  param.mInMeta.appMeta = appIn;
  param.mInMeta.halMeta = halIn;
  param.mOutMeta.appMeta = appOut;
  param.mOutMeta.halMeta = halOut;

  updateISPCacheBuffer(peu, mapping_info);

  if (peu.mType == PEU_Type::SW_DIP) {
    if (setting.mAISegEnable || setting.mAIColorEnable) {
      // AIColor
      syncCache(peu.mSWIn.mCSMCSI_FW.get(), mcam::eCACHECTRL_INVALID);
      bool ret = extractAIStrmInfo(param.mAiStrmInfoObj, setting,
                                  peu.mSWIn.mCSMCSI_FW.get());
      if (ret) {
        param.mInStt.reserved[ISP_IN_AI_STREAMING_INFO]
            = mtk::isphal::Buffer(
                reinterpret_cast<intptr_t>(param.mAiStrmInfoObj.get()),
                0, 0, sizeof(ISP_IN_AI_STREAMING_INFO));
      }
    }
  }

  if (peu.mSWIn.mISP_WPE_MAP) {
    const LazyImg& wmap = peu.mSWIn.mISP_WPE_MAP.get();
    MSize imgSize = wmap->getImgSize();
    param.mInStt.reserved[ISP_IN_WARP_MAP_X] =
      toISPHalBuffer(wmap, 0, imgSize);
    param.mInStt.reserved[ISP_IN_WARP_MAP_Y] =
      toISPHalBuffer(wmap, 1, imgSize);
  }

  param.mControl.action = setting.mPassData->mTuningAction;
  param.mOutTun.p2_meta_buffer = toISPHalBuffer(tun);
  param.mControl.is_cache_ctrl = setting.mIsCtrlCache;
  if (param.mControl.is_cache_ctrl)
    param.mControl.is_bs = StageUtil::isBS(peu.mStage);

  if (peu.hasAttr(PEU::Attr::USE_FD_DATA)
        && setting.mPassData->mNewFD.valid()) {
    param.mInStt.reserved[ISP_PRECISE_FD] = mtk::isphal::Buffer(
             setting.mPassData->mNewFD.getFaceMetaPtr(),
                     0, 0, setting.mPassData->mNewFD.mSize);
  }

  configStageInMetaInfo(param, peu, setting);

  TRACE_FUNC_EXIT();
}

void toISPParam(const FrameSetting& setting, const PEU& peu, ISPParam& param) {
  TRACE_FUNC_ENTER();
  if (acquireTunBuffer(param, setting, peu)) {
    configParam(param, setting, peu);
  }
  TRACE_FUNC_EXIT();
}

void updateISPParam(const FrameSetting& setting, const PEU& peu,
                    MappingInfo_ISP& mapping_info) {
  TRACE_FUNC_ENTER();
  auto& param = *(mapping_info.mParam);
  if (acquireTunBuffer(param, setting, peu)) {
    configParam_Skip(param, setting, peu, mapping_info);
  }
  TRACE_FUNC_EXIT();
}

void fillP2SW(const FrameSetting& setting,
              const std::list<PEU*>& p2sw,
              ISPParams& params,
              MappingInfos_ISP& mapping_infos) {
  TRACE_FUNC_ENTER();
  MY_LOGF_IF(!setting.mPassData, "missing frame pass data");
  params.mParams.reserve(p2sw.size());
  mapping_infos.mvMappingInfos.reserve(p2sw.size());
  params.mFrameMetaInfo = setting.mPassData->mISPFrameMetaInfo;
  CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_P2G_P2GMGR,
                            "Acquire Buffer timeout", 3000, 3000,
                            "P2SWUtil");
  int info_idx = 0;
  for (const PEU* peu : p2sw) {
    if (setting.mIsRepeating) {
      updateISPParam(setting, *peu,
                     mapping_infos.mvMappingInfos.at(info_idx++));
    } else {
      params.mParams.emplace_back();
      mapping_infos.mvMappingInfos.emplace_back();
      ISPParam& param = params.mParams.back();
      MappingInfo_ISP& mapping_info = mapping_infos.mvMappingInfos.back();
      mapping_info.mParam = &param;
      param.mMappingInfo = &mapping_info;
      toISPParam(setting, *peu, param);
    }
  }
  TRACE_FUNC_EXIT();
}

void fillP2SW(const FrameSetting& setting,
              const PEU& p2sw,
              ISPParams& params,
              MappingInfos_ISP& mapping_infos) {
  TRACE_FUNC_ENTER();
  MY_LOGF_IF(!setting.mPassData, "missing frame pass data");
  params.mParams.emplace_back();
  mapping_infos.mvMappingInfos.emplace_back();
  ISPParam& param = params.mParams.back();
  MappingInfo_ISP& mapping_info = mapping_infos.mvMappingInfos.back();
  mapping_info.mParam = &param;
  param.mMappingInfo = &mapping_info;
  toISPParam(setting, p2sw, param);
  TRACE_FUNC_EXIT();
}

bool callISPHal(const std::shared_ptr<mtk::ispcf::IHalISPAdapter>& ispHal,
  const ISPParam& param) {
  TRACE_FUNC_ENTER();
  bool ret = false;
  mtk_halisp_metaset outmeta = param.mOutMeta;

  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "getMetaTuning");
  CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_P2G_P2GMGR,
                             "getMetaTuning timeout", 2400, 2400,
                             "getMetaTuning");
  if (ispHal) {
    mtk::isphal::IspTuningBufferP2 _mOutTun = param.mOutTun;
    ret = ispHal->getImgSysMetaTuning(param.mInMeta,
                                      param.mP2InMeta,
                                      param.mControl,
                                      param.mInStt,
                                      _mOutTun,
                                      &outmeta);
  }
  if (!ret) {
    MY_LOGW("getImgSysMetaTuning FAIL!, ispHal(%p)", ispHal.get());
  }
  if (outmeta.halMeta && param.mInMeta.halMeta) {
    *outmeta.halMeta += *param.mInMeta.halMeta;
  }
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  TRACE_FUNC_EXIT();
  return ret;
}

bool callISPHal(const std::shared_ptr<mtk::ispcf::IHalISPAdapter>& ispHal,
  const ISPParams& params) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  for (const ISPParam& param : params.mParams) {
    ret = callISPHal(ispHal, param) && ret;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool callISPHalBatch(const std::shared_ptr<mtk::ispcf::IHalISPAdapter>& ispHal,
  const ISPParams& params) {
  TRACE_FUNC_ENTER();
  bool ret = false;
  std::vector<mtk_imgsys_halisp_config> tuningConfigSet;
  tuningConfigSet.reserve(params.mParams.size());
  mtk_halisp_metaset outmeta;
  for (const ISPParam& param : params.mParams) {
    mtk_imgsys_halisp_config tmpConfig;
    // *** control_imgsys is not necessary ***
    // For the case MW call ISPHAL w/ batch, the carrier of data from MW to
    // ISPHAL is replaced from meta to struct. And the obejct of the struct
    // is handled by ImgStreamCtrlMetaUtil.
    // tmpConfig.control_imgsys = param.mP2InMeta;
    tmpConfig.tuning_control = param.mControl;
    tmpConfig.tuning_statistics = param.mInStt;
    tmpConfig.tuning_data = param.mOutTun;
    tuningConfigSet.push_back(tmpConfig);
    if (param.mOutMeta.halMeta) {
      outmeta = param.mOutMeta;
      if (params.mParams.at(0).mInMeta.halMeta) {
        *outmeta.halMeta += *params.mParams.at(0).mInMeta.halMeta;
      }
    }
  }

  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "getMetaTuningBatch");
  CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_P2G_P2GMGR,
                             "getMetaTuning timeout", 2000, 2000,
                             "getMetaTuning");
  if (ispHal && !params.mParams.empty()) {
    ret = ispHal->batchImgSysMetaTuning(params.mParams.at(0).mInMeta,
                                        tuningConfigSet,
                                        &outmeta,
                                        params.mFrameMetaInfo);
  }
  if (!ret) {
    MY_LOGW("batchImgSysMetaTuning FAIL!, ispHal(%p) ISPParams size(%zu)",
             ispHal.get(), params.mParams.size());
  }
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  TRACE_FUNC_EXIT();
  return ret;
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
