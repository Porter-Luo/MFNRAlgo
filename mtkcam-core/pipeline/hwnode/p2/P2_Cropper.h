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

#ifndef PIPELINE_HWNODE_P2_P2_CROPPER_H_
#define PIPELINE_HWNODE_P2_P2_CROPPER_H_

#include <map>
#include "P2_Header.h"
// #include "P2_Param.h"

namespace P2 {

class P2Cropper : public Cropper {
 public:
  P2Cropper();
  P2Cropper(const ILog& log,
            const P2SensorInfo* sensorInfo,
            const P2SensorData* sensorData);
  virtual ~P2Cropper();

  MBOOL isValid() const;
  MSize getSensorSize() const;
  MRectF getSensorCrop(ID_IMG mirrorInID) const;
  MRectF getResizedCrop(ID_IMG mirrorInID) const;
  virtual MRectF getP1Crop(P2::ID_IMG mirrorInID) const;
  virtual MSize getP1OutSize(P2::ID_IMG mirrorInID) const;
  MRectF calcViewAngleF(const ILog& log,
                        const MSize& size,
                        MUINT32 cropFlag,
                        const float widthCropRatio,
                        const float heightCropRatio,
                        const MUINT32 dmaConstrain,
                        P2::ID_IMG mirrorInID) const;
  MBOOL refineBoundaryF(const ILog& log,
                        const MSizeF& imgSize,
                        MRectF& crop) const;
  // MRect getCropRegion() const;
  MRect getActiveCrop() const;
  MRect toActive(const MRectF& cropF,
                 P2::ID_IMG mirrorInID,
                 MBOOL resize) const;
  MRect toActive(const MRect& crop, P2::ID_IMG mirrorInID, MBOOL resize) const;
  MRect toSensor(const MRectF& cropF,
                 P2::ID_IMG mirrorInID) const;
  MRect toSensor(const MRect& crop, P2::ID_IMG mirrorInID) const;
  MVOID dump(const ILog& log) const override;

 private:
  static MBOOL needCropperDump();
  MBOOL initAppInfo(const P2SensorData* data);
  MBOOL initHalInfo(const P2SensorData* data);
  MBOOL initTransform();
  // MBOOL initLMV();
  // MVOID prepareLMV();
  MRect clip(const MRect& src, const MRect& box) const;
  MRectF clip(const MRectF& src, const MRect& box) const;
  MRectF clip(const MRectF& src, const MRectF& box) const;
  // MRectF applyEIS12(const ILog& og, const MRectF& src, MBOOL useResize)
  // const;
  MRectF applyCropRatio(const ILog& log,
                        const MRectF& src,
                        const float widthRatio,
                        const float heightRatio) const;
  MRectF applyViewRatio(const ILog& log,
                        const MRectF& src,
                        const MSize& size) const;

 private:
  struct CropData {
    simpleTransform mSensor2Resized;
    MRectF mSensorCrop;
    MRectF mResizedCrop;
    MRectF mPhySensorCrop;
    MRectF mPhyResizedCrop;
  };
  ILog mLog;
  MUINT32 mSensorID = INVALID_SENSOR_ID;
  // LMVInfo mLMVInfo;

  MBOOL mIsValid = MFALSE;
  MINT32 mSensorMode = 0;

  MSize mSensorSize;
  MSize mActiveSize;
  MRect mAppCrop;
  MRectF mForceSensorCrop;
  MRect mActiveCrop;
  MRectF mTargetSensorCrop;

  std::map<P2::ID_IMG /*Mirror ID*/, P2InInfo> mP2InMap;
  std::map<P2::ID_IMG /*Mirror ID*/, CropData> mCropDataMap;
  static CropData dummyData;
#if 0
  MRectF mP1Crop;
  MRect mP1DMA;
  MSize mP1OutSize;
  MRect mP1BinCrop;
  MSize mP1BinSize;
#endif

  // Physical Output Used
  MRect mPhysicalAppCrop;
  // FD Output
  MRectF mFDOutputCrop;

  HwMatrix mActive2Sensor;
  HwMatrix mSensor2Active;
  // simpleTransform mSensor2Resized;

#if 0
  vector_f mActiveLMV;
  vector_f mSensorLMV;
  vector_f mResizedLMV;
#endif
};

}  // namespace P2

#endif  // PIPELINE_HWNODE_P2_P2_CROPPER_H_
