/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "MtkCam/fdResultHandler"

#include <stdlib.h>
#include <faces.h>
#include <vector>
#include "mtkcam-interfaces/feature/faceresult/IFaceResultHandler.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h"
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"
#include "mtkcam-interfaces/utils/hw/IFDContainer.h"
#include "mtkcam-interfaces/utils/hw/HwTransform.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

using NSCam::IFDContainer;
using NSCam::IMetadata;
using NSCam::MRect;
using NSCam::Type2Type;
using NSCam::faceresult::IFaceResultHandler;
using NSCamHW::HwTransHelper;
using NSCamHW::HwMatrix;

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
CAM_ULOG_DECLARE_MODULE_ID(MOD_FD_NODE);


auto IFaceResultHandler::calculateMotion(
    MtkCameraFaceMetadata* prvResult,
    MtkCameraFaceMetadata* curResult
) -> void {
  if (prvResult == nullptr || curResult == nullptr) {
    if (prvResult == nullptr) MY_LOGW("prvResult is nullptr");
    if (curResult == nullptr) MY_LOGW("curResult is nullptr");
    return;
  }

  int numFaces =
    (prvResult->number_of_faces > curResult->number_of_faces) ?
    curResult->number_of_faces :
    prvResult->number_of_faces;

  for (int i = 0; i < numFaces; ++i) {
    int prvCenterX =  // (left + right) / 2
      (prvResult->faces[i].rect[0] + prvResult->faces[i].rect[2]) / 2;
    int prvCenterY =  // (top + bottom) / 2
      (prvResult->faces[i].rect[1] + prvResult->faces[i].rect[3]) / 2;
    int curCenterX =
      (curResult->faces[i].rect[0] + curResult->faces[i].rect[2]) / 2;
    int curCenterY =
      (curResult->faces[i].rect[1] + curResult->faces[i].rect[3]) / 2;

    curResult->motion[i][0] = curCenterX - prvCenterX;
    curResult->motion[i][1] = curCenterY - prvCenterY;
  }
}

auto IFaceResultHandler::convertResultToTGDomain(
    const int64_t sensorId,
    const uint32_t sensorMode,
    MtkCameraFaceMetadata* inResult,
    MtkCameraFaceMetadata* outResult
) -> void {
  if (inResult == nullptr) {
    MY_LOGE("Input face result should not be nullptr!");
    return;
  }

  if (outResult == nullptr) {
    // use same pointer
    outResult = inResult;
  }

  HwTransHelper trans(sensorId);
  HwMatrix mActive2Sensor;

  if (!trans.getMatrixFromActive(sensorMode, mActive2Sensor)) {
    MY_LOGE("Get active to sensor matrix fail!");
    return;
  }

  // Set output number of faces
  outResult->number_of_faces = inResult->number_of_faces;

  for (int i = 0; i < inResult->number_of_faces; i++) {
    // transform face rect
    MRect in(MPoint(inResult->faces[i].rect[0],
                    inResult->faces[i].rect[1]),
             MPoint(inResult->faces[i].rect[2],
                    inResult->faces[i].rect[3]));
    MRect out;
    mActive2Sensor.transform(in, out);
    outResult->faces[i].rect[0] = out.leftTop().x;
    outResult->faces[i].rect[1] = out.leftTop().y;
    outResult->faces[i].rect[2] = out.rightBottom().x;
    outResult->faces[i].rect[3] = out.rightBottom().y;
    outResult->faces[i].score = inResult->faces[i].score;
    outResult->faces[i].id = inResult->faces[i].id;
    outResult->faces_type[i] = inResult->faces_type[i];

    // transform face rect origin
    MRect in_origin(MPoint(inResult->faces_origin[i].rect[0],
                    inResult->faces_origin[i].rect[1]),
             MPoint(inResult->faces_origin[i].rect[2],
                    inResult->faces_origin[i].rect[3]));
    mActive2Sensor.transform(in_origin, out);
    outResult->faces_origin[i].rect[0] = out.leftTop().x;
    outResult->faces_origin[i].rect[1] = out.leftTop().y;
    outResult->faces_origin[i].rect[2] = out.rightBottom().x;
    outResult->faces_origin[i].rect[3] = out.rightBottom().y;
    outResult->faces_origin[i].score = inResult->faces_origin[i].score;
    outResult->faces_origin[i].id = inResult->faces_origin[i].id;

    // transform left eye
    MPoint pin, pout;
    pin.x = inResult->leyex0[i];
    pin.y = inResult->leyey0[i];
    mActive2Sensor.transform(pin, pout);
    outResult->leyex0[i] = pout.x;
    outResult->leyey0[i] = pout.y;

    pin.x = inResult->leyex1[i];
    pin.y = inResult->leyey1[i];
    mActive2Sensor.transform(pin, pout);
    outResult->leyex1[i] = pout.x;
    outResult->leyey1[i] = pout.y;

    pin.x = inResult->leyeux[i];
    pin.y = inResult->leyeuy[i];
    mActive2Sensor.transform(pin, pout);
    outResult->leyeux[i] = pout.x;
    outResult->leyeuy[i] = pout.y;

    pin.x = inResult->leyedx[i];
    pin.y = inResult->leyedy[i];
    mActive2Sensor.transform(pin, pout);
    outResult->leyedx[i] = pout.x;
    outResult->leyedy[i] = pout.y;

    // transforma right eye
    pin.x = inResult->reyex0[i];
    pin.y = inResult->reyey0[i];
    mActive2Sensor.transform(pin, pout);
    outResult->reyex0[i] = pout.x;
    outResult->reyey0[i] = pout.y;

    pin.x = inResult->reyex1[i];
    pin.y = inResult->reyey1[i];
    mActive2Sensor.transform(pin, pout);
    outResult->reyex1[i] = pout.x;
    outResult->reyey1[i] = pout.y;

    pin.x = inResult->reyeux[i];
    pin.y = inResult->reyeuy[i];
    mActive2Sensor.transform(pin, pout);
    outResult->reyeux[i] = pout.x;
    outResult->reyeuy[i] = pout.y;

    pin.x = inResult->reyedx[i];
    pin.y = inResult->reyedy[i];
    mActive2Sensor.transform(pin, pout);
    outResult->reyedx[i] = pout.x;
    outResult->reyedy[i] = pout.y;

    // trans mouth
    pin.x = inResult->mouthx0[i];
    pin.y = inResult->mouthy0[i];
    mActive2Sensor.transform(pin, pout);
    outResult->mouthx0[i] = pout.x;
    outResult->mouthy0[i] = pout.y;

    pin.x = inResult->mouthx1[i];
    pin.y = inResult->mouthy1[i];
    mActive2Sensor.transform(pin, pout);
    outResult->mouthx1[i] = pout.x;
    outResult->mouthy1[i] = pout.y;

    // trans nose
    pin.x = inResult->nosex[i];
    pin.y = inResult->nosey[i];
    mActive2Sensor.transform(pin, pout);
    outResult->nosex[i] = pout.x;
    outResult->nosey[i] = pout.y;

    outResult->fa_cv[i] = inResult->fa_cv[i];
  }
}


auto IFaceResultHandler::handleFaceResult(
    const SensorMap<uint32_t>& sensorModeMap,
    const IMetadata* pAppMeta,
    const uint32_t sensorId
) -> int {
  int numFaces = -1;
  int fdSensorId = -1;
  int result = const_cast<IMetadata*>(pAppMeta)->burstRead(
    [&](const IMetadata::BurstEntry &entry) {
    int err = 0;

    std::vector<int64_t> faceInfo;
    err |=
      entry.readEntries<int64_t>(MTK_FACE_FEATURE_3RD_PARTY_FACE_INFORMATION,
                                 faceInfo);
    if (err != 0) return err;

    mpAAResult.reset(new MtkCameraFaceMetadata);
    mpTGResult.reset(new MtkCameraFaceMetadata);
    memset(mpAAResult.get(), 0, sizeof(MtkCameraFaceMetadata));
    memset(mpTGResult.get(), 0, sizeof(MtkCameraFaceMetadata));

    fdSensorId = sensorId;
    mpAAResult->timestamp = mpTGResult->timestamp = faceInfo.at(1);

    std::vector<MRect> faceRects;
    err |=
      entry.readEntries<MRect>(MTK_FACE_FEATURE_3RD_PARTY_FACE_RECTANGLES,
                               faceRects);
    if (err != 0) {
      numFaces = 0;
    } else {
      numFaces = faceRects.size();
    }
    mpAAResult->number_of_faces = numFaces;
    mpTGResult->number_of_faces = numFaces;
    // face rectangles
    for (int i = 0; i < numFaces; ++i) {
      auto& faceRect = faceRects.at(i);
      mpAAResult->faces[i].rect[0] = faceRect.p.x;
      mpAAResult->faces[i].rect[1] = faceRect.p.y;
      mpAAResult->faces[i].rect[2] =
        faceRect.p.x + faceRect.s.w;
      mpAAResult->faces[i].rect[3] =
        faceRect.p.y + faceRect.s.h;
      mpAAResult->faces[i].score = 100;
      mpAAResult->faces[i].id = i;
      mpAAResult->faces_type[i] = 0;
    }
    // face rip, rop, landmarks
    std::vector<MINT32> faceAddResult;
    if (entry.readEntries<MINT32>(MTK_FACE_FEATURE_FACE_ADDITIONAL_RESULT,
                                faceAddResult) == 0) {
      int landmarkCount = faceAddResult.size() / 25;
      for (int i = 0; i < landmarkCount; ++i) {
        mpAAResult->fld_rop[i] = faceAddResult[i * 25];
        mpAAResult->fld_rip[i] = faceAddResult[i * 25 + 1];
        mpAAResult->leyex0[i] = faceAddResult[i * 25 + 2];
        mpAAResult->leyey0[i] = faceAddResult[i * 25 + 3];
        mpAAResult->leyex1[i] = faceAddResult[i * 25 + 4];
        mpAAResult->leyey1[i] = faceAddResult[i * 25 + 5];
        mpAAResult->reyex0[i] = faceAddResult[i * 25 + 6];
        mpAAResult->reyey0[i] = faceAddResult[i * 25 + 7];
        mpAAResult->reyex1[i] = faceAddResult[i * 25 + 8];
        mpAAResult->reyey1[i] = faceAddResult[i * 25 + 9];
        mpAAResult->mouthx0[i] = faceAddResult[i * 25 + 10];
        mpAAResult->mouthy0[i] = faceAddResult[i * 25 + 11];
        mpAAResult->mouthx1[i] = faceAddResult[i * 25 + 12];
        mpAAResult->mouthy1[i] = faceAddResult[i * 25 + 13];
        mpAAResult->nosex[i] = faceAddResult[i * 25 + 14];
        mpAAResult->nosey[i] = faceAddResult[i * 25 + 15];

        mpAAResult->leyeux[i] = faceAddResult[i * 25 + 16];
        mpAAResult->leyeuy[i] = faceAddResult[i * 25 + 17];
        mpAAResult->leyedx[i] = faceAddResult[i * 25 + 18];
        mpAAResult->leyedy[i] = faceAddResult[i * 25 + 19];
        mpAAResult->reyeux[i] = faceAddResult[i * 25 + 20];
        mpAAResult->reyeuy[i] = faceAddResult[i * 25 + 21];
        mpAAResult->reyedx[i] = faceAddResult[i * 25 + 22];
        mpAAResult->reyedy[i] = faceAddResult[i * 25 + 23];

        mpAAResult->fa_cv[i] = faceAddResult[i * 25 + 24];
      }
    }
    // face YUVsts
    std::vector<MINT32> YUVsts;
    if (entry.readEntries<MINT32>(MTK_FACE_FEATURE_3RD_PARTY_YUVSTS,
                                YUVsts) == 0) {
      for (int i = 0; i < numFaces; ++i) {
        mpAAResult->YUVsts[i][0] = YUVsts[i * 5];
        mpAAResult->YUVsts[i][1] = YUVsts[i * 5 + 1];
        mpAAResult->YUVsts[i][2] = YUVsts[i * 5 + 2];
        mpAAResult->YUVsts[i][3] = YUVsts[i * 5 + 3];
        mpAAResult->YUVsts[i][4] = YUVsts[i * 5 + 4];

        mpTGResult->YUVsts[i][0] = YUVsts[i * 5];
        mpTGResult->YUVsts[i][1] = YUVsts[i * 5 + 1];
        mpTGResult->YUVsts[i][2] = YUVsts[i * 5 + 2];
        mpTGResult->YUVsts[i][3] = YUVsts[i * 5 + 3];
        mpTGResult->YUVsts[i][4] = YUVsts[i * 5 + 4];
      }
    }
    // race & gender label
    std::vector<MUINT8> rgLabels;
    if (entry.readEntries<MUINT8>(MTK_FACE_FEATURE_3RD_PARTY_RACE_GENDER_LABEL,
                                  rgLabels) == 0) {
      int raceGenderCount = rgLabels.size() / 2;
      mpAAResult->genderNum = raceGenderCount;
      mpTGResult->genderNum = raceGenderCount;
      for (int i = 0; i < raceGenderCount; ++i) {
        mpAAResult->RaceLabel[i] = rgLabels[i * 2];
        mpAAResult->GenderLabel[i] = rgLabels[i * 2 + 1];
        mpAAResult->oGenderLabel[i] = rgLabels[i * 2 + 1];
        mpAAResult->GenderCV[i] = 100;

        mpTGResult->RaceLabel[i] = rgLabels[i * 2];
        mpTGResult->GenderLabel[i] = rgLabels[i * 2 + 1];
        mpTGResult->oGenderLabel[i] = rgLabels[i * 2 + 1];
        mpTGResult->GenderCV[i] = 100;
      }
    }
    return 0;
  });
  if (result != 0) {
    // This indicates that MTK_FACE_FEATURE_3RD_PARTY_FACE_INFORMATION
    // is empty, no need to send result to 3A/ISp
    return numFaces;
  }

  // calculate motion between previous result and current result
  calculateMotion(mpPrvAAResult.get(), mpAAResult.get());

  // set hal 3A
  auto mp3AHal = mtk::hal3a::IHal3AAssist::createInstance(fdSensorId);
  auto mpIspHal = mtk::ispcf::IHalISPAdapter::createInstance(fdSensorId,
                    CAMSYS_USER_ID);

  // copy fd info to fd container
  auto fdWriter = IFDContainer::createInstance(
      LOG_TAG, IFDContainer::eFDContainer_Opt_Write);
  auto fddata = fdWriter->editLock(mpAAResult->timestamp);
  MY_LOGD("store 3rd party result to fd container");
  // clock_gettime(CLOCK_MONOTONIC, &gUpdateTime);
  if (fddata != NULL) {
    memcpy(&(fddata->facedata),
           mpAAResult.get(),
           sizeof(MtkCameraFaceMetadata));
    fddata->sensorId = fdSensorId;
    fdWriter->editUnlock(fddata);
  } else {
    MY_LOGW("get container FD buffer null");
  }
  mpPrvAAResult = mpAAResult;

  // convert result from active domain to tg domain
  uint32_t sensorMode = sensorModeMap.at(fdSensorId);
  convertResultToTGDomain(fdSensorId, sensorMode,
                          mpAAResult.get(), mpTGResult.get());
  calculateMotion(mpPrvTGResult.get(), mpTGResult.get());
  if (mp3AHal) {
    MY_LOGD("set 3rd party 3A fd info");
    mp3AHal->setFDInfo(mpTGResult.get(), mtk::hal3a::kForceEnable);
  }
  if (mpIspHal) {
    MY_LOGD("set 3rd party ISP fd info");
    mpIspHal->setFDInfo(mpTGResult.get(), true /* enable FD */);
  }
  mpPrvTGResult = mpTGResult;

  return numFaces;
}
