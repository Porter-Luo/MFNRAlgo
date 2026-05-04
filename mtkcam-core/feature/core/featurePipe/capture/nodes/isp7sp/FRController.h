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
#ifndef FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_ISP7SP_FRCONTROLLER_H_
#define FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_ISP7SP_FRCONTROLLER_H_
#include <memory>

#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-halif/utils/metadata/1.x/IMetadata.h"
#include "mtkcam-core/feature/FaceRelight/IFaceRelight.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {
class FRController {
 public:
  static std::shared_ptr<FRController> createInstance(
    IMetadata *meta, mcam::Dataspace colorspace = mcam::Dataspace::UNKNOWN);

  // constructor
  explicit FRController(std::shared_ptr<FR::IFaceRelight> fr,
                        mcam::Dataspace colorspace = mcam::Dataspace::UNKNOWN);

  // function
  void relight();

  // accessor
  std::shared_ptr<mcam::IImageBuffer> dipImg3oBuf();
  std::shared_ptr<mcam::IImageBuffer> dipImg2oBuf();
  std::shared_ptr<mcam::IImageBuffer> pqDipImgiBuf();

  // destructor
  ~FRController();

 private:
  std::shared_ptr<mcam::IImageBuffer> dip_img2o_ = nullptr;
  std::shared_ptr<mcam::IImageBuffer> pq_dip_imgi_ = nullptr;
  std::shared_ptr<FR::IFaceRelight> fr_processor_ = nullptr;
};  // class FRController
}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
#endif  // FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_ISP7SP_FRCONTROLLER_H_
