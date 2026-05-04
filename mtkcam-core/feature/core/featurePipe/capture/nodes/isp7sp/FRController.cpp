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
 * MediaTek Inc. (C) 2022. All rights reserved.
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
#define LOG_TAG "FRCtrler"

#include <stdio.h>
#include <unistd.h>
#include <memory>

#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#include "featurePipe/capture/nodes/isp7sp/FRController.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_FR);

#define MyLogV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

using mcam::IImageBufferAllocator;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

#define USAGE (mcam::eBUFFER_USAGE_SW_MASK | \
               mcam::eBUFFER_USAGE_HW_CAMERA_MASK)

#define PIMGI_ALIGN 16

FRController::FRController(std::shared_ptr<FR::IFaceRelight> fr,
                           mcam::Dataspace colorspace) {
  fr_processor_ = fr;
  MSize img2o_size = fr->lsm_yuv_size();
  MSize img3o_size = fr->full_yuv_size();

  {
    mcam::IImageBufferAllocator::ImgParam img_param(
            eImgFmt_YUV_P012, img2o_size, USAGE);
    if (colorspace != mcam::Dataspace::UNKNOWN) {
      img_param.colorspace = colorspace;
    }
    dip_img2o_ = IImageBufferAllocator::alloc(
            "FR", "img2o", img_param);
    if (dip_img2o_ == nullptr ||
        dip_img2o_->lockBuf(LOG_TAG, USAGE) == MFALSE) {
      MyLogF("fail to alloc dip_img2o for FR");
    }
  }

  {
    mcam::IImageBufferAllocator::ImgParam img_param(
            eImgFmt_YUV_P010, img3o_size, USAGE);
    img_param.strideAlignInByte = PIMGI_ALIGN;
    if (colorspace != mcam::Dataspace::UNKNOWN) {
      img_param.colorspace = colorspace;
    }
    pq_dip_imgi_ = IImageBufferAllocator::alloc(
            "FR", "pimgi", img_param);
    if (pq_dip_imgi_ == nullptr ||
        pq_dip_imgi_->lockBuf(LOG_TAG, USAGE) == MFALSE) {
      MyLogF("fail to alloc pq_dip_imgi for FR");
    }
  }
}

void FRController::relight() {
  struct FR::IFaceRelight::relightPack pack = {
    .lsm_yuv = dip_img2o_.get(),
    .input_yuv = pq_dip_imgi_.get(),
    .output_yuv = pq_dip_imgi_.get(),
  };
  fr_processor_->relight(pack);
}

std::shared_ptr<mcam::IImageBuffer>
FRController::dipImg3oBuf() {
  return pq_dip_imgi_;
}

std::shared_ptr<mcam::IImageBuffer>
FRController:: dipImg2oBuf() {
  return dip_img2o_;
}

std::shared_ptr<mcam::IImageBuffer>
FRController::pqDipImgiBuf() {
  return pq_dip_imgi_;
}

FRController::~FRController() {
  dip_img2o_->unlockBuf("FR");
  pq_dip_imgi_->unlockBuf("FR");
}

std::shared_ptr<FRController>
FRController::createInstance(IMetadata *meta, mcam::Dataspace colorspace) {
  IMetadata::Memory info;
  if (!IMetadata::getEntry<IMetadata::Memory>(meta,
              MTK_FEATURE_CAPTURE_FACE_RELIGHT_INFO, info)) {
    return nullptr;
  }

  std::shared_ptr<FR::IFaceRelight> fr_processor;
  auto info_ptr = reinterpret_cast<const FR::FaceRelightInfo*>(info.array());
  FR::IFaceRelightContainer::pop(info_ptr->key, fr_processor);

  if (fr_processor == nullptr) {
    return nullptr;
  } else {
    return std::make_shared<FRController>(fr_processor, colorspace);
  }
}
}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
