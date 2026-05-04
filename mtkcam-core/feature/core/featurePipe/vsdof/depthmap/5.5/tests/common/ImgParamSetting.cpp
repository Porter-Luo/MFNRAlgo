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

#define LOG_TAG "DepthMapPipe/test/ImgParamSetting"

#include "5.5/tests/common/ImgParamSetting.h"

#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"

#include "5.5/utils/Log.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

// global singleton of StereoSizeProvider
StereoSizeProvider* gpSizePrvder = StereoSizeProvider::getInstance();

ImgParam getImgParam_FEMain1(StereoHAL::ENUM_STEREO_SCENARIO scenario) {
  MSize FE_SIZE;
  MUINT32 FE_STRIDE;
  MRect rect;
  gpSizePrvder->getPass1Size(
      { StereoHAL::eSTEREO_SENSOR_MAIN1, NSCam::eImgFmt_Y8,
        STEREO_DMA_PORT::FE, scenario },
        rect, FE_SIZE, FE_STRIDE);
  const MUINT usage = (mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
                       mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                       mcam::eBUFFER_USAGE_SW_WRITE_RARELY);

  ImgParam imgParam(NSCam::eImgFmt_Y8, FE_SIZE, usage);

  return imgParam;
}

ImgParam getImgParam_FEMain2(StereoHAL::ENUM_STEREO_SCENARIO scenario) {
  MSize FE_SIZE;
  MUINT32 FE_STRIDE;
  MRect rect;
  gpSizePrvder->getPass1Size(
      { StereoHAL::eSTEREO_SENSOR_MAIN2, NSCam::eImgFmt_Y8,
        STEREO_DMA_PORT::FE, scenario },
        rect, FE_SIZE, FE_STRIDE);
  const MUINT usage = (mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
                       mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                       mcam::eBUFFER_USAGE_SW_WRITE_RARELY);

  ImgParam imgParam(NSCam::eImgFmt_Y8, FE_SIZE, usage);

  return imgParam;
}

ImgParam getImgParam_DepthMain1(StereoHAL::ENUM_STEREO_SCENARIO scenario) {
  MSize DEPTH_SIZE;
  MUINT32 DEPTH_STRIDE;
  MRect rect;
  gpSizePrvder->getPass1Size(
      { StereoHAL::eSTEREO_SENSOR_MAIN1, NSCam::eImgFmt_Y8,
        STEREO_DMA_PORT::DEPTH, scenario },
        rect, DEPTH_SIZE, DEPTH_STRIDE);
  const MUINT usage = (mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
                       mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                       mcam::eBUFFER_USAGE_SW_WRITE_RARELY);

  ImgParam imgParam(NSCam::eImgFmt_Y8, DEPTH_SIZE, usage);

  return imgParam;
}

ImgParam getImgParam_DepthMain2(StereoHAL::ENUM_STEREO_SCENARIO scenario) {
  MSize DEPTH_SIZE;
  MUINT32 DEPTH_STRIDE;
  MRect rect;
  gpSizePrvder->getPass1Size(
      { StereoHAL::eSTEREO_SENSOR_MAIN2, NSCam::eImgFmt_Y8,
        STEREO_DMA_PORT::DEPTH, scenario },
        rect, DEPTH_SIZE, DEPTH_STRIDE);
  const MUINT usage = (mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
                       mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                       mcam::eBUFFER_USAGE_SW_WRITE_RARELY);

  ImgParam imgParam(NSCam::eImgFmt_Y8, DEPTH_SIZE, usage);

  return imgParam;
}

ImgParam getImgParam_AIStreamMain1(StereoHAL::ENUM_STEREO_SCENARIO scenario) {
  MSize AISTREAM_SIZE;
  MUINT32 AISTREAM_STRIDE;
  MRect rect;
  gpSizePrvder->getPass1Size(
      { StereoHAL::eSTEREO_SENSOR_MAIN1, NSCam::eImgFmt_NV12,
        STEREO_DMA_PORT::DEPTH, scenario },
        rect, AISTREAM_SIZE, AISTREAM_STRIDE);
  const MUINT usage = (mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
                       mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                       mcam::eBUFFER_USAGE_SW_WRITE_RARELY);

  ImgParam imgParam(NSCam::eImgFmt_NV12, AISTREAM_SIZE, usage);

  return imgParam;
}

ImgParam getImgParam_DMBG() {
  MSize DMBG_SIZE =
    gpSizePrvder->getBufferSize(E_DMBG, StereoHAL::eSTEREO_SCENARIO_PREVIEW);
  MUINT32 DMBG_STRIDES[3] = {(MUINT32)DMBG_SIZE.w, 0, 0};
  const MUINT usage = (mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                       mcam::eBUFFER_USAGE_SW_WRITE_OFTEN);

  ImgParam imgParam(NSCam::eImgFmt_Y8, DMBG_SIZE, usage);
  for (MUINT32 i = 0; i < 3; i++)
    imgParam.strideInByte[i] = DMBG_STRIDES[i];

  return imgParam;
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
