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

#define SUPPORT_LMV_MV_API 0

#include "pipeline/hwnode/p2/P2_Cropper.h"

#include <algorithm>

#include "P2_Common.h"

#include "P2_DebugControl.h"
#define P2_CLASS_TAG Cropper
#define P2_TRACE TRACE_CROPPER
#include "P2_LogHeader.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_PROC_COMMON);

#define TRACE_S_CROP(log, name, p, s) \
  TRACE_S_FUNC(log, name " = (%dx%d)@(%d,%d)", s.w, s.h, p.x, p.y)
#define TRACE_S_CROPF(log, name, p, s) \
  TRACE_S_FUNC(log, name " = (%fx%f)@(%f,%f)", s.w, s.h, p.x, p.y)

#define DUMP_CROP(name) \
  name.s.w, name.s.h, name.p.x, name.p.y

#define USE_SENSOR_DOMAIN_VIEW_ANGLE 1

// Assume 4 integer & 3 decimal digit will always be valid for float type
#define FLOAT_VALID_DIGIT 0.001f

namespace P2 {
P2Cropper::CropData P2::P2Cropper::dummyData;

MBOOL isValidCrop(const MRect& crop) {
  return (crop.s.w > 0 && crop.s.h > 0);
}

MBOOL isValidCrop(const MRectF& crop) {
  return (crop.s.w > 0 && crop.s.h > 0);
}

P2Cropper::P2Cropper() {}

P2Cropper::P2Cropper(const ILog& log,
                     const P2SensorInfo* sensorInfo,
                     const P2SensorData* sensorData)
    : mLog(log),
      mSensorID(sensorInfo ? sensorInfo->mSensorID : INVALID_SENSOR_ID) {
  TRACE_S_FUNC_ENTER_2(mLog);
  if (sensorInfo && sensorData) {
    mActiveSize = sensorInfo->mActiveArray.s;
    mIsValid =
        initAppInfo(sensorData) && initHalInfo(sensorData) && initTransform();
    if (TRACE_CROPPER || mLog.getLogLevel() >= 1 || needCropperDump()) {
      this->dump(mLog);
    }
  }
  TRACE_S_FUNC_EXIT_2(mLog);
}

P2Cropper::~P2Cropper() {
  TRACE_S_FUNC_ENTER_2(mLog);
  TRACE_S_FUNC_EXIT_2(mLog);
}

MBOOL P2Cropper::isValid() const {
  TRACE_S_FUNC_ENTER_2(mLog);
  TRACE_S_FUNC_EXIT_2(mLog);
  return mIsValid;
}

MSize P2Cropper::getSensorSize() const {
  TRACE_S_FUNC_ENTER_2(mLog);
  TRACE_S_FUNC_EXIT_2(mLog);
  return mSensorSize;
}

MRectF P2Cropper::getSensorCrop(ID_IMG mirrorInID) const {
  TRACE_S_FUNC_ENTER_2(mLog);
  TRACE_S_FUNC_EXIT_2(mLog);
  return mP2InMap.count(mirrorInID) ? mCropDataMap.at(mirrorInID).mSensorCrop :
                                      MRectF();
}

MRectF P2Cropper::getResizedCrop(ID_IMG mirrorInID) const {
  TRACE_S_FUNC_ENTER_2(mLog);
  TRACE_S_FUNC_EXIT_2(mLog);
  return mP2InMap.count(mirrorInID) ? mCropDataMap.at(mirrorInID).mResizedCrop :
                                      MRectF();
}

MRectF P2Cropper::getP1Crop(ID_IMG mirrorInID) const {
  TRACE_S_FUNC_ENTER_2(mLog);
  TRACE_S_FUNC_EXIT_2(mLog);
  return mP2InMap.count(mirrorInID) ?
          mP2InMap.at(mirrorInID).mP1Crop : MRectF();
}

MSize P2Cropper::getP1OutSize(ID_IMG mirrorInID) const {
  TRACE_S_FUNC_ENTER_2(mLog);
  TRACE_S_FUNC_EXIT_2(mLog);
  return mP2InMap.count(mirrorInID) ? mP2InMap.at(mirrorInID).mP1OutSize
                                    : MSize();
}

MRectF P2Cropper::calcViewAngleF(const ILog& log,
                                 const MSize& size,
                                 MUINT32 cropFlag,
                                 const float widthCropRatio,
                                 const float heightCropRatio,
                                 const MUINT32 dmaConstrain,
                                 ID_IMG mirrorInID) const {
  TRACE_S_FUNC_ENTER_2(log);
  MBOOL useFullCrop = !!(cropFlag & Cropper::USE_FULL_CROP);
  MBOOL useResize = !!(cropFlag & Cropper::USE_RESIZED);
  MBOOL useCropRatio = !!(cropFlag & Cropper::USE_CROP_RATIO) && !useFullCrop;
  MBOOL usePhysical = !!(cropFlag & Cropper::USE_PHYSICAL)
                      && isValidCrop(mPhysicalAppCrop);
  MBOOL useFDSensorCrop = !!(cropFlag & Cropper::USE_FD_SENSOR_CROP)
                      && isValidCrop(mFDOutputCrop);
  MBOOL useRrzoDomainView = useResize && !USE_SENSOR_DOMAIN_VIEW_ANGLE;
  MBOOL needSensorToRrzo = useResize && !useRrzoDomainView;
  TRACE_S_FUNC(
      log,
      "size=%dx%d flag=0x%x useFull=%d useResize=%d useCropRatio=%d(%f,%f), "
      "usePhysical = %d, useFDSensorCrop(%d), dmaConstrain(%d), "
      "validCropper=%d, useRrzoDomainView=%d, id(%d/%s)",
      size.w, size.h, cropFlag, useFullCrop, useResize, useCropRatio,
      widthCropRatio, heightCropRatio, usePhysical, useFDSensorCrop,
      dmaConstrain, mIsValid, useRrzoDomainView,
      mirrorInID, mirrorToName(mirrorInID));

  MRectF view(size.w, size.h);
  if (mIsValid && mCropDataMap.count(mirrorInID) &&
      mP2InMap.count(mirrorInID)) {
    const CropData& data = mCropDataMap.at(mirrorInID);
    const P2InInfo& inInfo = mP2InMap.at(mirrorInID);

    const MRect &activeCrop = usePhysical ? mPhysicalAppCrop : mActiveCrop;
    const MRectF &sensorCrop = usePhysical ? data.mPhySensorCrop
                              : useFullCrop ? inInfo.mP1Crop
                              : useFDSensorCrop ? mFDOutputCrop
                                          : data.mSensorCrop;
    const MRectF &resizedCrop = usePhysical ? data.mPhyResizedCrop
                                           : data.mResizedCrop;

    TRACE_S_CROP(log, "activeCrop", activeCrop.p, mActiveCrop.s);
    TRACE_S_CROPF(log, "sensorCrop", sensorCrop.p, data.mSensorCrop.s);
    TRACE_S_CROPF(log, "resizedCrop", resizedCrop.p, data.mResizedCrop.s);

    view = useRrzoDomainView ? resizedCrop : sensorCrop;
    TRACE_S_CROPF(log, "original", view.p, view.s);
    if (useCropRatio) {
      view = applyCropRatio(log, view, widthCropRatio, heightCropRatio);
    }
    view = applyViewRatio(log, view, size);
    if (needSensorToRrzo) {
      view = transform(data.mSensor2Resized, view);
      TRACE_S_CROPF(log, "with sensor2Resized", view.p, view.s);
    }
    MSizeF boundary(useResize ? inInfo.mP1OutSize : mSensorSize);
    if (refineBoundaryF(log, boundary, view)) {
      this->dump(log);
    }
    if (useFullCrop) {
      bool refine = false;
      if (view.s.w < size.w) {
        view.s.w = static_cast<float>(size.w);
        view.p.x = (inInfo.mP1OutSize.w - view.s.w) / 2.0f;
        refine = true;
      }
      if (view.s.h < size.h) {
        view.s.h = static_cast<float>(size.h);
        view.p.y = (inInfo.mP1OutSize.h - view.s.h) / 2.0f;
        refine = true;
      }
      TRACE_S_FUNC(log, "useFullCrop true, do crop refine = %d", refine);
    }
    if ((dmaConstrain & DMAConstrain::NOSUBPIXEL) ||
        (dmaConstrain & DMAConstrain::ALIGN2BYTE)) {
      view.p.x += 0.5;
      view.p.y += 0.5;
      view.p = MPoint(view.p.x, view.p.y);
      MSize viewSizeI(view.s.w, view.s.h);
      if (dmaConstrain & DMAConstrain::ALIGN2BYTE) {
        viewSizeI.w &= ~(0x01);
        viewSizeI.h &= ~(0x01);
      }
      view.s = viewSizeI;
    }

    TRACE_S_CROPF(log, "result", view.p, view.s);
  }
  TRACE_S_FUNC_EXIT_2(log);
  return view;
}

MBOOL P2Cropper::refineBoundaryF(const ILog& log,
                                 const MSizeF& size,
                                 MRectF& crop) const {
  MBOOL isRefined = MFALSE;
  if (mIsValid) {
    MRectF refined = crop;
    if (crop.p.x < 0) {
      refined.p.x = 0;
      isRefined = MTRUE;
    }
    if (crop.p.y < 0) {
      refined.p.y = 0;
      isRefined = MTRUE;
    }
    if ((static_cast<double>(refined.p.x) + static_cast<double>(crop.s.w)) >
        static_cast<double>(size.w)) {
      refined.s.w = size.w - refined.p.x - FLOAT_VALID_DIGIT;
      isRefined = MTRUE;
    }
    if ((static_cast<double>(refined.p.y) + static_cast<double>(crop.s.h)) >
        static_cast<double>(size.h)) {
      refined.s.h = size.h - refined.p.y - FLOAT_VALID_DIGIT;
      isRefined = MTRUE;
    }
    if (isRefined) {
      MY_S_LOGW(log,
                "apply refine: boundary(%.0fx%.0f), crop:(%f,%f,%f,%f) -> "
                "crop:(%f,%f,%f,%f)",
                size.w, size.h, crop.p.x, crop.p.y, crop.s.w, crop.s.h,
                refined.p.x, refined.p.y, refined.s.w, refined.s.h);
      crop = refined;
    }
  }
  return isRefined;
}

MRect P2Cropper::getActiveCrop() const {
  return mActiveCrop;
}

MRect P2Cropper::toActive(const MRectF& cropF,
                          ID_IMG mirrorInID,
                          MBOOL resize) const {
  MRectF s_crop, a_crop;
  const CropData& data =
      mCropDataMap.count(mirrorInID) ? mCropDataMap.at(mirrorInID) : dummyData;
  if (resize) {
    s_crop.p = inv_transform(data.mSensor2Resized, cropF.p);
    s_crop.s = inv_transform(data.mSensor2Resized, cropF.s);
  } else {
    s_crop.p = cropF.p;
    s_crop.s = cropF.s;
  }

  mSensor2Active.transform(s_crop, a_crop);
  TRACE_S_CROPF(mLog, "ViewCrop", cropF.p, cropF.s);
  TRACE_S_CROPF(mLog, "sensorViewCrop", s_crop.p, s_crop.s);
  TRACE_S_CROPF(mLog, "activeViewCrop", a_crop.p, a_crop.s);
  return a_crop.toMRect();
}

MRect P2Cropper::toActive(const MRect& crop,
                          ID_IMG mirrorInID,
                          MBOOL resize) const {
  MRect s_crop, a_crop;
  const CropData& data =
      mCropDataMap.count(mirrorInID) ? mCropDataMap.at(mirrorInID) : dummyData;
  if (resize) {
    s_crop.p = inv_transform(data.mSensor2Resized, crop.p);
    s_crop.s = inv_transform(data.mSensor2Resized, crop.s);
  } else {
    s_crop.p = crop.p;
    s_crop.s = crop.s;
  }

  mSensor2Active.transform(s_crop, a_crop);
  TRACE_S_CROP(mLog, "ViewCrop", crop.p, crop.s);
  TRACE_S_CROP(mLog, "sensorViewCrop", s_crop.p, s_crop.s);
  TRACE_S_CROP(mLog, "activeViewCrop", a_crop.p, a_crop.s);
  return a_crop;
}

MRect P2Cropper::toSensor(const MRectF& cropF,
                          ID_IMG mirrorInID) const {
  MRectF s_crop;
  const CropData& data =
      mCropDataMap.count(mirrorInID) ? mCropDataMap.at(mirrorInID) : dummyData;
  s_crop.p = inv_transform(data.mSensor2Resized, cropF.p);
  s_crop.s = inv_transform(data.mSensor2Resized, cropF.s);

  TRACE_S_CROPF(mLog, "ViewCrop", cropF.p, cropF.s);
  TRACE_S_CROPF(mLog, "sensorViewCrop", s_crop.p, s_crop.s);
  return s_crop.toMRect();
}

MRect P2Cropper::toSensor(const MRect& crop,
                          ID_IMG mirrorInID) const {
  MRect s_crop;
  const CropData& data =
      mCropDataMap.count(mirrorInID) ? mCropDataMap.at(mirrorInID) : dummyData;
  s_crop.p = inv_transform(data.mSensor2Resized, crop.p);
  s_crop.s = inv_transform(data.mSensor2Resized, crop.s);

  TRACE_S_CROP(mLog, "ViewCrop", crop.p, crop.s);
  TRACE_S_CROP(mLog, "sensorViewCrop", s_crop.p, s_crop.s);

  return s_crop;
}

MVOID P2Cropper::dump(const ILog& log) const {
  TRACE_S_FUNC_ENTER_2(log);
  MY_S_LOGI(log, "sensorID=%d isValid=%d sensorMode=%d", mSensorID, mIsValid,
            mSensorMode);
  MY_S_LOGI(log, "activearraySize(%dx%d)", mActiveSize.w, mActiveSize.h);
  MY_S_LOGI(log, "sensorSize(%dx%d)", mSensorSize.w, mSensorSize.h);
  for (const auto& it : mP2InMap) {
    const P2InInfo& in = it.second;
    const CropData& data =
        mCropDataMap.count(it.first) ? mCropDataMap.at(it.first) : dummyData;
    MY_S_LOGI(log, "id(%d/%s) p1 crop(%fx%f)@(%f,%f) p1 out size(%dx%d)",
              it.first, P2::mirrorToName(it.first), in.mP1Crop.s.w,
              in.mP1Crop.s.h, in.mP1Crop.p.x, in.mP1Crop.p.y, in.mP1OutSize.w,
              in.mP1OutSize.h);
    MY_S_LOGI(log, "sensor to resized (%d,%d) size(%dx%d)->(%dx%d)"
              "PhySensorCrop(%fx%f)@(%f,%f), PhyResizeCrop(%fx%f)@(%f,%f)",
              data.mSensor2Resized.tarOrigin.x,
              data.mSensor2Resized.tarOrigin.y, data.mSensor2Resized.oldScale.w,
              data.mSensor2Resized.oldScale.h, data.mSensor2Resized.newScale.w,
              data.mSensor2Resized.newScale.h,
              data.mPhySensorCrop.s.w, data.mPhySensorCrop.s.h,
              data.mPhySensorCrop.p.x, data.mPhySensorCrop.p.y,
              data.mPhyResizedCrop.s.w, data.mPhyResizedCrop.s.h,
              data.mPhyResizedCrop.p.x, data.mPhyResizedCrop.p.y);
  }

  MY_S_LOGI(log,
            "Active crop (%dx%d)@(%d,%d), AppCrop(%dx%d)@(%d,%d), "
            "ForceSensorCrop(%fx%f)@(%f,%f), TargetSensorCrop(%fx%f)@(%f,%f)"
            ", PhysicalAppCrop(%dx%d)@(%d,%d) mFDOutputCrop(%fx%f)@(%f,%f)",
            DUMP_CROP(mActiveCrop), DUMP_CROP(mAppCrop),
            DUMP_CROP(mForceSensorCrop), DUMP_CROP(mTargetSensorCrop),
            DUMP_CROP(mPhysicalAppCrop), DUMP_CROP(mFDOutputCrop));
  TRACE_S_FUNC_EXIT_2(log);
}

MBOOL P2Cropper::needCropperDump() {
  static MBOOL sEnableDump =
      (NSP2Util::property_get_int32(KEY_CROPPER_DUMP, 0) > 0);
  return sEnableDump;
}

MBOOL P2Cropper::initAppInfo(const P2SensorData* data) {
  TRACE_S_FUNC_ENTER_2(mLog);
  MBOOL ret = MFALSE;
  if (data) {
    mAppCrop = data->mAppCrop;
    mActiveCrop = mAppCrop;
    mPhysicalAppCrop = data->mPhysicalAppCrop;
    mFDOutputCrop = data->mFDOutputCrop;
    ret = MTRUE;
  }
  TRACE_S_FUNC_EXIT_2(mLog);
  return ret;
}

MBOOL P2Cropper::initHalInfo(const P2SensorData* data) {
  TRACE_S_FUNC_ENTER_2(mLog);
  MBOOL ret = MFALSE;
  if (data) {
    mSensorMode = data->mSensorMode;
    mSensorSize = data->mSensorSize;
    mP2InMap = data->mP2InMap;
    mForceSensorCrop = data->mForceSensorCrop;
    ret = MTRUE;
  }
  TRACE_S_FUNC_EXIT_2(mLog);
  return ret;
}

MBOOL P2Cropper::initTransform() {
  TRACE_S_FUNC_ENTER_2(mLog);
  MBOOL ret = MTRUE;
  HwTransHelper trans(mSensorID);
  if (!trans.getMatrixToActive(mSensorMode, mSensor2Active) ||
      !trans.getMatrixFromActive(mSensorMode, mActive2Sensor)) {
    MY_S_LOGW(mLog, "cannot get active matrix");
    ret = MFALSE;
  } else {
    if ( isValidCrop(mForceSensorCrop) ) {
      mTargetSensorCrop = mForceSensorCrop;
    } else {
      mActive2Sensor.transform(mActiveCrop, mTargetSensorCrop);
    }

    for (const auto& it : mP2InMap) {
      CropData& data = mCropDataMap[it.first];
      data.mSensor2Resized = simpleTransform(
          it.second.mP1Crop.p.toMPoint(),
          it.second.mP1Crop.s.toMSize(),
          it.second.mP1OutSize);
      data.mSensorCrop = clip(mTargetSensorCrop, it.second.mP1Crop);
      data.mResizedCrop = transform(data.mSensor2Resized, data.mSensorCrop);

      if ( isValidCrop(mForceSensorCrop) ) {
          data.mPhySensorCrop = data.mSensorCrop;
          data.mPhyResizedCrop = data.mResizedCrop;
      } else if ( isValidCrop(mPhysicalAppCrop) ) {
          mActive2Sensor.transform(mPhysicalAppCrop, data.mPhySensorCrop);
          data.mPhySensorCrop = clip(data.mPhySensorCrop, it.second.mP1Crop);
          data.mPhyResizedCrop
            = transform(data.mSensor2Resized, data.mPhySensorCrop);
      }
    }
  }
  TRACE_S_FUNC_EXIT_2(mLog);
  return ret;
}

MRect P2Cropper::clip(const MRect& src, const MRect& box) const {
  TRACE_S_FUNC_ENTER_2(mLog);
  MRect result = src;
  if (src.p.x < box.p.x) {
    result.p.x = box.p.x;
  }
  if (src.p.y < box.p.y) {
    result.p.y = box.p.y;
  }
  MINT32 maxW = box.p.x + box.s.w - result.p.x;
  if (maxW && (result.s.w > maxW)) {
    result.s.w = maxW;
  }
  MINT32 maxH = box.p.y + box.s.h - result.p.y;
  if (maxH && (result.s.h > maxH)) {
    result.s.h = maxH;
  }
  TRACE_S_FUNC_EXIT_2(mLog);
  return result;
}

MRectF P2Cropper::clip(const MRectF& src, const MRect& box) const {
  TRACE_S_FUNC_ENTER_2(mLog);
  MRectF result = src;
  if (src.p.x < box.p.x) {
    result.p.x = box.p.x;
  }
  if (src.p.y < box.p.y) {
    result.p.y = box.p.y;
  }
  float maxW = box.p.x + box.s.w - result.p.x;
  if (maxW && (result.s.w > maxW)) {
    result.s.w = maxW;
  }
  float maxH = box.p.y + box.s.h - result.p.y;
  if (maxH && (result.s.h > maxH)) {
    result.s.h = maxH;
  }
  TRACE_S_FUNC_EXIT_2(mLog);
  return result;
}

MRectF P2Cropper::clip(const MRectF& src, const MRectF& box) const {
  TRACE_S_FUNC_ENTER_2(mLog);
  MRectF result = src;
  if (src.p.x < box.p.x) {
    result.p.x = box.p.x;
  }
  if (src.p.y < box.p.y) {
    result.p.y = box.p.y;
  }
  float maxW = box.p.x + box.s.w - result.p.x;
  if (maxW && (result.s.w > maxW)) {
    result.s.w = maxW;
  }
  float maxH = box.p.y + box.s.h - result.p.y;
  if (maxH && (result.s.h > maxH)) {
    result.s.h = maxH;
  }
  TRACE_S_FUNC_EXIT_2(mLog);
  return result;
}

MRectF P2Cropper::applyCropRatio(const ILog& log,
                                 const MRectF& src,
                                 const float widthRatio,
                                 const float heightRatio) const {
  MRectF view = src;
  if (widthRatio > 1.0f || heightRatio > 1.0f) {
    MY_S_LOGW(log, "skip invalid ratio(%f,%f) for view(%fx%f)", widthRatio,
              heightRatio, src.s.w, src.s.h);
  } else {
    view.p.x += (view.s.w * (1.0f - widthRatio) / 2);
    view.p.y += (view.s.h * (1.0f - heightRatio) / 2);
    view.s.w = (view.s.w * widthRatio);
    view.s.h = (view.s.h * heightRatio);
  }
  TRACE_S_FUNC(log, "applyCropRatio: src(%fx%f) ratio(%f,%f)", src.s.w, src.s.h,
               widthRatio, heightRatio);
  TRACE_S_CROPF(log, "with crop ratio", view.p, view.s);
  return view;
}

MRectF P2Cropper::applyViewRatio(const ILog& log,
                                 const MRectF& src,
                                 const MSize& size) const {
  MRectF view = src;
  if (src.s.w * size.h > size.w * src.s.h) {
    view.s.w = (src.s.h * size.w / size.h);
    view.p.x += (src.s.w - view.s.w) / 2;
  } else {
    view.s.h = (src.s.w * size.h / size.w);
    view.p.y += (src.s.h - view.s.h) / 2;
  }
  TRACE_S_CROPF(log, "with aspect ratio", view.p, view.s);
  return view;
}

}  // namespace P2
