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

#define LOG_TAG "MtkCam/TrackingAFUtil"
#define CLASS_TAG "TrackingAFUtil"

#include <memory>

#include "pipeline/hwnode/DetectNode/processor/TrackingAF/utils/TrackingAFUtil.h"
#include "pipeline/hwnode/DetectNode/processor/TrackingAF/utils/TrackingAFLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FD_NODE);

namespace NSCam {
namespace v3 {
namespace pipeline {

MetaPack::MetaPack(IMetadata* inAppMetadata,
                   IMetadata* inHalMetadata,
                   IMetadata* outAppMetadata) {
  inHalMeta = inHalMetadata;
  outAppMeta = outAppMetadata;

  auto setMetaPackItemUsingBurstEntry = [&](const MINT64& tag,
                                            const IMetadata::BurstEntry& entry,
                                            auto& item) {
    using T = typename decltype(item.type)::OriginalType;
    bool isValid = false;

    isValid = (entry.readEntry<T>(tag, item.val) == 0);
    item.isValid = isValid;
  };
  // app meta
  inAppMetadata->burstRead([&](const IMetadata::BurstEntry &entry) {
    setMetaPackItemUsingBurstEntry(
      MTK_CONTROL_AF_TRIGGER, entry, AFTrigger);
    setMetaPackItemUsingBurstEntry(
      MTK_TRACKINGAF_REGION, entry, TrackingAFRegion);
    setMetaPackItemUsingBurstEntry(
      MTK_TRACKINGAF_CANCEL, entry, TrackingAFCancel);
    setMetaPackItemUsingBurstEntry(
      MTK_MDPTZ_PICKUP_ROI, entry, MDPTZPickupROI);
    setMetaPackItemUsingBurstEntry(
      MTK_MDPTZ_RESET_TRACKING, entry, MDPTZResetTracking);
    setMetaPackItemUsingBurstEntry(
      MTK_SCALER_CROP_REGION, entry, scalerCropRegion);
    return 0;
  });

  // hal meta
  inHalMetadata->burstRead([&](const IMetadata::BurstEntry &entry) {
    setMetaPackItemUsingBurstEntry(
      MTK_P1NODE_YUV_RESIZER1_CROP_REGION, entry, p1ResizeCropRegion);
    setMetaPackItemUsingBurstEntry(
      MTK_P1NODE_SENSOR_CROP_REGION, entry, p1Crop);
    setMetaPackItemUsingBurstEntry(
      MTK_P1NODE_SENSOR_MODE, entry, sensorMode);
    setMetaPackItemUsingBurstEntry(
      MTK_P1NODE_FRAME_START_TIMESTAMP, entry, timeStamp);
    setMetaPackItemUsingBurstEntry(
      MTK_HAL_REQUEST_SENSOR_SIZE, entry, sensorSize);
    return 0;
  });

  {
    IMetadata::IEntry AFRegionEntry = inAppMetadata->entryFor(
                                                        MTK_CONTROL_AF_REGIONS);
    if (!AFRegionEntry.isEmpty()) {
      AFRegion.val.p.x = AFRegionEntry.itemAt(0, Type2Type< int >());
      AFRegion.val.p.y = AFRegionEntry.itemAt(1, Type2Type< int >());
      AFRegion.val.s.w = AFRegionEntry.itemAt(2, Type2Type< int >());
      AFRegion.val.s.h = AFRegionEntry.itemAt(3, Type2Type< int >());
      AFRegion.isValid = true;
    }
  }
}

void MetaPack::printVal() {
  MY_LOGD("AFTrigger(%d): %u, "
    "AFRegion(%d): %d, %d, %d, %d, "
    "TrackingAFRegion(%d): %d, %d, %d, %d, "
    "TrackingAFCancel(%d): %d, "
    "MDPTZPickupROI(%d): %d, %d, %d, %d, "
    "MDPTZResetTracking(%d): %d, "
    "scalerCropRegion(%d): %d, %d, %d, %d, "
    "p1ResizeCropRegion(%d): %d, %d, %d, %d, "
    "sensorMode(%d): %d, "
    "timeStamp(%d): %ld",
    AFTrigger.isValid, AFTrigger.val,
    AFRegion.isValid,
    AFRegion.val.p.x, AFRegion.val.p.y,
    AFRegion.val.s.w, AFRegion.val.s.h,
    TrackingAFRegion.isValid,
    TrackingAFRegion.val.p.x, TrackingAFRegion.val.p.y,
    TrackingAFRegion.val.s.w, TrackingAFRegion.val.s.h,
    TrackingAFCancel.isValid, TrackingAFCancel.val,
    MDPTZPickupROI.isValid,
    MDPTZPickupROI.val.p.x, MDPTZPickupROI.val.p.y,
    MDPTZPickupROI.val.s.w, MDPTZPickupROI.val.s.h,
    MDPTZResetTracking.isValid, MDPTZResetTracking.val,
    scalerCropRegion.isValid,
    scalerCropRegion.val.p.x, scalerCropRegion.val.p.y,
    scalerCropRegion.val.s.w, scalerCropRegion.val.s.h,
    p1ResizeCropRegion.isValid,
    p1ResizeCropRegion.val.p.x, p1ResizeCropRegion.val.p.y,
    p1ResizeCropRegion.val.s.w, p1ResizeCropRegion.val.s.h,
    sensorMode.isValid, sensorMode.val,
    timeStamp.isValid, timeStamp.val);
}

FDContainerWrapper::FDContainerWrapper(
    const NSCamHW::HwMatrix& active2SensorMatrix,
    std::shared_ptr<IFDContainer>& fdReader)
    : mActive2TGMatrix(active2SensorMatrix), mFDReader(fdReader) {
  MY_LOGD("ctor:%p", this);
}

FDContainerWrapper::~FDContainerWrapper() {
  MY_LOGD("dtor:%p", this);
}

FDContainerWrapper::Ptr FDContainerWrapper::createInstancePtr(MINT32 sensorMode,
                                                           MINT32 sensorIndex) {
  NSCamHW::HwTransHelper hwTransHelper(sensorIndex);
  NSCamHW::HwMatrix active2TGMatrix;
  if (!hwTransHelper.getMatrixFromActive(sensorMode, active2TGMatrix)) {
    MY_LOGW(
      "failed to create instance, can not get active2TGMatrix, sensorMode:%d",
      sensorMode);
    return nullptr;
  }
  //
  std::shared_ptr<IFDContainer> fdReader = IFDContainer::createInstance(
    CLASS_TAG, IFDContainer::eFDContainer_Opt_Read);
  if (fdReader == nullptr) {
    MY_LOGW("failed to create instance, can not get fdContainer");
    return nullptr;
  }

  return Ptr(new FDContainerWrapper(active2TGMatrix, fdReader),
                                       [](FDContainerWrapper* p) { delete p; });
}

FDContainerWrapper::FaceDataPtr FDContainerWrapper::getFacePtr(MINT64 ts) {
  FaceData* pFaceData = new FaceData();
  MINT64 tsTh = 600000000;  // 600ms
  (*pFaceData) = mFDReader->queryLock(ts - tsTh, ts);
  return FaceDataPtr(pFaceData, [& fdReader = mFDReader](FaceData* p) {
                     fdReader->queryUnlock(*p);
                     delete p;
                     });
}

bool FDContainerWrapper::trans2TGDomain(FD_DATATYPE* fdData) {
  if (fdData == nullptr) {
    MY_LOGW("fdData null");
    return false;
  }
  MtkCameraFaceMetadata* pDetectedFaces = &fdData->facedata;
  for (int i = 0; i < pDetectedFaces->number_of_faces; i++) {
    MtkCameraFace& faces = pDetectedFaces->faces[i];
    int32_t* rect = faces.rect;
    const MPoint leftTop(rect[0], rect[1]);
    const MPoint rightBottom(rect[2], rect[3]);
    MPoint tgLeftTop;
    MPoint tgRightBottom;
    mActive2TGMatrix.transform(leftTop, tgLeftTop);
    mActive2TGMatrix.transform(rightBottom, tgRightBottom);
    rect[0] = tgLeftTop.x;
    rect[1] = tgLeftTop.y;
    rect[2] = tgRightBottom.x;
    rect[3] = tgRightBottom.y;
  }
  return true;
}

uint32_t determineOTRectOuttype(const MRect& aaROI, const MRect& cropRegion) {
  uint32_t outsideType = OT_ALL_INSIDE;
  if (aaROI.p.x < cropRegion.p.x || aaROI.s.w < cropRegion.p.x)
    outsideType |= OT_LEFT_OUT;
  if (aaROI.p.x > cropRegion.p.x + cropRegion.s.w ||
      aaROI.s.w > cropRegion.p.x + cropRegion.s.w)
    outsideType |= OT_RIGHT_OUT;
  if (aaROI.p.y < cropRegion.p.y || aaROI.s.h < cropRegion.p.y)
    outsideType |= OT_UP_OUT;
  if (aaROI.p.y > cropRegion.p.y + cropRegion.s.h ||
      aaROI.s.h > cropRegion.p.y + cropRegion.s.h)
    outsideType |= OT_DOWN_OUT;

  if (outsideType != OT_ALL_INSIDE) {
    if (aaROI.s.w < cropRegion.p.x ||
        aaROI.p.x > (cropRegion.p.x + cropRegion.s.w) ||
        aaROI.s.h < cropRegion.p.y ||
        aaROI.p.y > (cropRegion.p.y + cropRegion.s.h))
      outsideType = OT_ALL_OUTSIDE;
  }

  return outsideType;
}

}  // namespace pipeline
}  // namespace v3
}  // namespace NSCam
