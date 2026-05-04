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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#define LOG_TAG "DepthMapPipe/NodeImageSizeMgr"

#include "6.0/imageSizeMgr/NodeImageSizeMgr.h"

#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"

#include "6.0/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

NodeImageSizeMgr::NodeImageSizeMgr(const SCENARIO_T scenario)
    : __SCENARIO(scenario) {
  CAM_ULOGM_TAGLIFE("NodeImageSizeMgr::ctor");
  VSDOF_LOGI("ctor, this(%p) scenario(%s)", this,
              toStereoScenarioStr(__SCENARIO).c_str());
}

NodeImageSizeMgr::AREA_T NodeImageSizeMgr::getRunTimeImageSize(
    const ENUM_BUFFER_NAME name,
    const bool isSlant,
    const float pvCropRatio) const {
  //============================================================================
  // 1. Consider cache result here, since it happened in Request-Level
  // 2. Consider cannot query, then use maximum buffer size
  //============================================================================
  AREA_T result;
  const auto pSize = IStereoSizeProvider::getInstance();
  if (pSize) {
    const float basePvRatio =
      StereoSettingProvider::getBasePreviewCropRatio(pvCropRatio);
    result = pSize->getBufferSize(
      name, __SCENARIO, isSlant, basePvRatio);
    VSDOF_LOGI("RunTime Size{.stage=%s .slant=%d .baseRatio=%f rtRatio=%f "
               ".size=%dx%d .padding=%dx%d .startPt=%dx%d}",
               STEREO_BUFFER_NAMES[name], isSlant,
               basePvRatio, pvCropRatio,
               result.size.w, result.size.h,
               result.padding.w, result.padding.h,
               result.startPt.x, result.startPt.y);
  }
  return result;
}

void NodeImageSizeMgr::getRunTimeImageSize(const ImageSizeQueryParam_T& param,
                                           NSCam::MRect& outP2Crop,
                                           NSCam::MSize& outSize) const {
  const auto pSize = IStereoSizeProvider::getInstance();
  if (pSize) {
    uint32_t junkStride;
    bool ret = pSize->getPass1Size(
        {param.isMain ? StereoHAL::eSTEREO_SENSOR_MAIN1 :
                        StereoHAL::eSTEREO_SENSOR_MAIN2,
         param.format, param.dmaPort, param.scenario,
         param.previewCropRatio, {param.p1Crop_M, param.p1OutSize_M},
                                 {param.p1Crop_S, param.p1OutSize_S}},
         outP2Crop, outSize, junkStride);
    if (STEREO_DMA_PORT::RZ_TRAW == param.dmaPort) {
      // if usage_w and usage_h are zero which means no crop needed
      if (outP2Crop.s.w == 0 || outP2Crop.s.h == 0) {
        outP2Crop.p.x = 0;
        outP2Crop.p.y = 0;
        outP2Crop.s.w = param.inSize.w;
        outP2Crop.s.h = param.inSize.h;
      }
      // error handling when crop greater than input image size
      if (outP2Crop.p.x < 0) {  // p.x should not be negative
        outP2Crop.p.x = 0;
      }
      if (outP2Crop.p.y < 0) {  // p.y should not be negative
        outP2Crop.p.y = 0;
      }
      if (outP2Crop.p.x > param.inSize.w) {
        outP2Crop.p.x = 0;
      }
      if (outP2Crop.p.y > param.inSize.h) {
        outP2Crop.p.y = 0;
      }
      if (outP2Crop.s.w > param.inSize.w) {
        outP2Crop.s.w = param.inSize.w;
      }
      if (outP2Crop.s.h > param.inSize.h) {
        outP2Crop.s.h = param.inSize.h;
      }
      if (outP2Crop.p.x * 2 + outP2Crop.s.w > param.inSize.w) {
        outP2Crop.p.x = 0;
        outP2Crop.s.w = param.inSize.w;
      }
      if (outP2Crop.p.y * 2 + outP2Crop.s.h > param.inSize.h) {
        outP2Crop.p.y = 0;
        outP2Crop.s.h = param.inSize.h;
      }
      // error handling when crop less than output image size (Traw limit)
      if (outSize.w > param.outSize.w) {
        outSize.w = param.outSize.w;
      }
      if (outSize.h > param.outSize.h) {
        outSize.h = param.outSize.h;
      }
      if (outP2Crop.s.w < outSize.w) {
        outP2Crop.s.w = outSize.w;
      }
      if (outP2Crop.s.h < outSize.h) {
        outP2Crop.s.h = outSize.h;
      }
    }
    VSDOF_LOGI(".ImageSizeQueryParam_T={%s} "
               ".outP2Crop={%d %d %d %d} .outSize={%d %d}",
               param.toStr().c_str(),
               outP2Crop.p.x, outP2Crop.p.y, outP2Crop.s.w, outP2Crop.s.h,
               outSize.w, outSize.h);
  }
  return;
}

NodeImageSizeMgr::~NodeImageSizeMgr() {
  CAM_ULOGM_TAGLIFE("NodeImageSizeMgr::dtor");
  VSDOF_LOGI("dtor, this(%p) scenario(%s)", this,
              toStereoScenarioStr(__SCENARIO).c_str());
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
