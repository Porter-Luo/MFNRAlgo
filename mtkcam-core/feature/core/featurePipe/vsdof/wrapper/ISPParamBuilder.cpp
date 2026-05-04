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

#define LOG_TAG "DepthMapPipe/ISPParamBuilder"

#include "feature/core/featurePipe/vsdof/wrapper/ISPParamBuilder.h"

#include <utility>

#include "mtkcam-interfaces/utils/TuningUtils/CommonRule.h"
#include "feature/core/featurePipe/vsdof/wrapper/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

ISPParamBuilder::ISPParamBuilder(const char* name) : mUser(name) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

ISPParamBuilder::~ISPParamBuilder() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MBOOL ISPParamBuilder::buildISPParam(
                             NSImgStream::FrameParams& frame,
                             const SensorContextPtr& pContext,
                             const MUINT32& stageID,
                             const MUINT32& actionID,
                             IMetadata* const pHalIn,
                             IMetadata* const pHalOut,
                             IMetadata* const pAppIn,
                             IMetadata* const pAppOut,
                             mcam::IImageBuffer* const pTunBuf) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  // build ISP parameter
  mtk_halisp_metaset __inMetaSet;
  mtk_halisp_metaset __outMetaSet;
  mtk::isphal::IspTuningControl __control;
  mtk::isphal::IspTuningBufferP2 __outTun;
  mtk::isphal::IspTuningStatisticsP2 __inStt;
  // 1. MetaSet
  __inMetaSet.appMeta = pAppIn;
  __inMetaSet.halMeta = pHalIn;
  __outMetaSet.appMeta = pAppOut;
  __outMetaSet.halMeta = pHalOut;
  // 2. Control
  __control.stage = stageID;
  __control.action = actionID;
  __control.update_mode = mtk::isphal::kIspUpdateModeAuto;
  // 2.2 P2 meta tuning buffer
  __outTun.p2_meta_buffer = this->toIspHalBuffer(pTunBuf, true);
  // input image descripor
  auto SetInImgDes = [&](NSImgStream::IMG_PORT port) {
    for (auto& portInfo : frame.mvIn) {
      if (portInfo.mPortIdx == port && portInfo.mBuffer != nullptr) {
        __outTun.in_image =
            std::make_pair(toIspHalImageBuffer(portInfo.mBuffer.get()), 0);
        break;
      }
    }
  };
  // output image descripor
  auto SetOutImgDes = [&](NSImgStream::IMG_PORT port) {
    for (auto& portInfo : frame.mvOut) {
      if (portInfo.mPortIdx == port) {
        if (portInfo.mBuffer != nullptr) {
          __outTun.out_image.emplace_back(
              std::make_pair(toIspHalImageBuffer(portInfo.mBuffer.get()), 0));
        }
        break;
      }
    }
  };
  // fill PQInfo when PQ-DIP
  auto SetPQInfo = [&](NSImgStream::IMG_PORT port, const MUINT32 sID) {
    for (auto& portInfo : frame.mvOut) {
      if (portInfo.mPortIdx == port && portInfo.mBuffer != nullptr) {
        mtk::isphal::PQInfo info = {
            .CropSize = this->toIspHalSize(portInfo.mSrcCrop),
            .OutSize = this->toIspHalSize(portInfo.mBuffer->getImgSize()),
            .serial_id = sID,
            .ctrl = mtk::isphal::kIspPQControlModeAuto};
        __outTun.pq_info.emplace_back(info);
        break;
      }
    }
  };
  // 2.3 PQInfo
  SetInImgDes(NSImgStream::IMG_PORT_PIMGI);     // PQ-DIP
  SetInImgDes(NSImgStream::IMG_PORT_TIMGI);     // TRAW
  SetInImgDes(NSImgStream::IMG_PORT_WPE_WPEI);  // WPE-TRAW
  SetInImgDes(NSImgStream::IMG_PORT_RFEOI);     // DIP
  SetInImgDes(NSImgStream::IMG_PORT_LFEOI);     // DIP

  SetOutImgDes(NSImgStream::IMG_PORT_WDMAO);
  SetOutImgDes(NSImgStream::IMG_PORT_WROTO);
  SetOutImgDes(NSImgStream::IMG_PORT_TYUV2O);
  SetOutImgDes(NSImgStream::IMG_PORT_TYUV5O);
  SetOutImgDes(NSImgStream::IMG_PORT_WPE_WPEO);
  SetOutImgDes(NSImgStream::IMG_PORT_FMO);

  SetPQInfo(NSImgStream::IMG_PORT_WROTO, 1);
  SetPQInfo(NSImgStream::IMG_PORT_WDMAO, 0);
  // 3. Statistics (NULL)
  {}
  // 4. Query meta tuning from ISPHal
  ret = pContext->mISPHal->getImgSysMetaTuning(
                                __inMetaSet, __inMetaSet,
                                __control, __inStt,
                                __outTun, &__outMetaSet);
  // 5. Fill tuning port and tuning buffer into ImgStream frameParam
  NSImgStream::PortInfo input;
  input.mPortIdx = NSImgStream::IMG_PORT_METAI;
  input.mBuffer = pTunBuf->getPtr();
  frame.mvIn.emplace_back(input);
  DEBUG_LOGD("getImgSysMetaTuning(%d), stage(%u), action(%u), "
             "pContext(%p), pTunBuf(%p)", ret, stageID, actionID,
              static_cast<void*>(pContext.get()),
              static_cast<void*>(pTunBuf));
  TRACE_FUNC_EXIT();
  return ret;
}

mtk::isphal::size ISPParamBuilder::toIspHalSize(
    const MSize size) {
  mtk::isphal::size s = {.width = static_cast<uint32_t>(size.w),
                         .height = static_cast<uint32_t>(size.h)};
  return s;
}

mtk::isphal::size ISPParamBuilder::toIspHalSize(
    const NSImgStream::CropInfo cropInfo) {
  mtk::isphal::size s = {.width = static_cast<uint32_t>(cropInfo.CropW),
                         .height = static_cast<uint32_t>(cropInfo.CropH)};
  return s;
}

mtk::isphal::Buffer ISPParamBuilder::toIspHalBuffer(
    const mcam::IImageBuffer* pImgBuf,
    const bool needVA) {
  intptr_t va = needVA ? pImgBuf->getBufVA(0) : 0;
  return pImgBuf ? mtk::isphal::Buffer(va, pImgBuf->getPlaneFD(0),
                                       pImgBuf->getBufOffsetInBytes(0),
                                       pImgBuf->getBufSizeInBytes(0),
                                       static_cast<NSCam::EImageFormat>(
                                         pImgBuf->getImgFormat()))
                 : mtk::isphal::Buffer();
}

mtk::isphal::ImageBuffer ISPParamBuilder::toIspHalImageBuffer(
  const mcam::IImageBuffer* pImgBuf) {
  if (pImgBuf == nullptr) {
    CAM_ULOGME("pImgBuf is null");
    return mtk::isphal::ImageBuffer();
  }
  auto GetBitDepth = [&](EImageFormat fmt) -> size_t {
    return std::atoi(IMAGE_FORMAT_TO_BITS(fmt));
  };
  EImageFormat fmt = static_cast<EImageFormat>(pImgBuf->getImgFormat());
  MBOOL isRaw = isHalRawFormat(fmt);
  mtk::isphal::Buffer buf = this->toIspHalBuffer(pImgBuf, false);
  MSize size = pImgBuf->getImgSize();
  return mtk::isphal::ImageBuffer(
                     size.w, size.h, GetBitDepth(fmt),
                     isRaw ? mtk::isphal::kImageDomainBayer
                           : mtk::isphal::kImageDomainYUV,
                     buf,
                     static_cast<mcam::Dataspace>(pImgBuf->getColorSpace()));
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

