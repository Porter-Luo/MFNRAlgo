/* Copyright Statement:
 *  Copyright [2020] <MediaTek>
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

#define LOG_TAG "MtkCam/FDWarpConvert"

#include <mtkcam-core/feature/FaceDetection/fd_warp_convert.h>
#include "mtkcam-interfaces/utils/hw/HwTransform.h"

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
CAM_ULOG_DECLARE_MODULE_ID(MOD_FD_NODE);

using NSCam::MPoint;
using NSCamHW::HwTransHelper;
using NSCamHW::HwMatrix;

namespace NSCam {
namespace FDUtil {

void convertResultToTargetMode(
  MtkCameraFaceMetadata* result,
  int sensorId,
  uint sensorMode
) {
  if (result == nullptr) {
    MY_LOGW("result is nullptr!");
    return;
  }

  // if sensor mode is the same, no need to convert
  if (result->sensorMode == sensorMode) return;

  HwTransHelper transHelper(sensorId);
  HwMatrix sensorToActive, activeToSensor;

  if (!transHelper.getMatrixToActive(result->sensorMode,
                                     sensorToActive)) {
    MY_LOGE("Get sensor to active matrix fail!");
    return;
  }
  if (!transHelper.getMatrixFromActive(sensorMode,
                                       activeToSensor)) {
    MY_LOGE("Get active to sensor matrix fail!");
    return;
  }

  auto trans = [&](MPoint& point) {
    MPoint temp;
    MY_LOGD("Before trans to active (%d, %d)",
      point.x, point.y);
    // trans from result mode to active
    sensorToActive.transform(point, temp);
    MY_LOGD("Point at active (%d, %d)",
      temp.x, temp.y);
    // trans from active to target mode
    activeToSensor.transform(temp, point);
    MY_LOGD("Point at target mode (%d, %d)",
      point.x, point.y);
  };

  for (int i = 0; i < result->number_of_faces; i++) {
      MPoint faceTopLeft(result->faces[i].rect[0], result->faces[i].rect[1]);
      trans(faceTopLeft);
      result->faces[i].rect[0] = faceTopLeft.x;
      result->faces[i].rect[1] = faceTopLeft.y;
      //
      MPoint faceBottomRight(result->faces[i].rect[2],
                             result->faces[i].rect[3]);
      trans(faceBottomRight);
      result->faces[i].rect[2] = faceBottomRight.x;
      result->faces[i].rect[3] = faceBottomRight.y;
      //
      MPoint leftEyeP1(result->leyex0[i], result->leyey0[i]);
      trans(leftEyeP1);
      result->leyex0[i] = leftEyeP1.x;
      result->leyey0[i] = leftEyeP1.y;
      //
      MPoint leftEyeP2(result->leyex1[i], result->leyey1[i]);
      trans(leftEyeP2);
      result->leyex1[i] = leftEyeP2.x;
      result->leyey1[i] = leftEyeP2.y;
      //
      MPoint rightEyeP1(result->reyex0[i], result->reyey0[i]);
      trans(rightEyeP1);
      result->reyex0[i] = rightEyeP1.x;
      result->reyey0[i] = rightEyeP1.y;
      //
      MPoint rightEyeP2(result->reyex1[i], result->reyey1[i]);
      trans(rightEyeP2);
      result->reyex1[i] = rightEyeP2.x;
      result->reyey1[i] = rightEyeP2.y;
      //
      MPoint mouthP1(result->mouthx0[i], result->mouthy0[i]);
      trans(mouthP1);
      result->mouthx0[i] = mouthP1.x;
      result->mouthy0[i] = mouthP1.y;
      //
      MPoint mouthP2(result->mouthx1[i], result->mouthy1[i]);
      trans(mouthP2);
      result->mouthx1[i] = mouthP2.x;
      result->mouthy1[i] = mouthP2.y;
      //
      MPoint nose(result->nosex[i], result->nosey[i]);
      trans(nose);
      result->nosex[i] = nose.x;
      result->nosey[i] = nose.y;
      //
      MPoint leftEyeU(result->leyeux[i], result->leyeuy[i]);
      trans(leftEyeU);
      result->leyeux[i] = leftEyeU.x;
      result->leyeuy[i] = leftEyeU.y;
      //
      MPoint leftEyeD(result->leyedx[i], result->leyedy[i]);
      trans(leftEyeD);
      result->leyedx[i] = leftEyeD.x;
      result->leyedy[i] = leftEyeD.y;
      //
      MPoint rightEyeU(result->reyeux[i], result->reyeuy[i]);
      trans(rightEyeU);
      result->reyeux[i] = rightEyeU.x;
      result->reyeuy[i] = rightEyeU.y;
      //
      MPoint rightEyeD(result->reyedx[i], result->reyedy[i]);
      trans(rightEyeD);
      result->reyedx[i] = rightEyeD.x;
      result->reyedy[i] = rightEyeD.y;
  }
  result->sensorMode = sensorMode;
}

}  // namespace FDUtil
}  // namespace NSCam
