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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_FEATUREPIPE_CAPTURENDDPROVIDER_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_FEATUREPIPE_CAPTURENDDPROVIDER_H_

#include <string>
#include <unordered_map>

#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"

#include "tuning_mapping/cam_idx_struct_ext.h"

using NSCam::TuningUtils::eCategory;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::NddData;
using NSIspTuning::EStage_T;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

struct DumpData {
  eModule mPort;
  EStage_T mStage;
  int mSensorId;
  bool mIsMainImg;
  int mRawCell;
  std::string mDebugStr;
  MINT32 mSensorExp;
  int mLayer;

  DumpData()
      : mPort(eModule::kDEBUGPORT)
      , mStage(NSIspTuning::EStage_Default)
      , mSensorId(0)
      , mIsMainImg(false)
      , mRawCell(-1)
      , mDebugStr("")
      , mSensorExp(-1)
      , mLayer(-1) {}

  DumpData(eModule port, EStage_T stage, int sensorId)
      : mPort(port)
      , mStage(stage)
      , mSensorId(sensorId)
      , mIsMainImg(false)
      , mRawCell(-1)
      , mDebugStr("")
      , mSensorExp(-1)
      , mLayer(-1) {}
};

struct CAPTURE_SW_DUMP_DATA {
  bool isReadSuccess = false;
  MRect eisCrop {};
  bool isAIColorEnable = false;
  bool isCsNrEnable = false;
  bool isCsEeEnable = false;
};

class CaptureNddProvider {
 public:
  static MBOOL prepareNDDData(
      const IMetadata& inHalMeta,
      const DumpData& dumpData,
      eCategory& category,
      NddData& nddData);

 public:
  static MVOID dump(
    const char* log,
    const IMetadata& inHalMeta,
    const void* pBuf,
    int size,
    DumpData& dumpData);

 private:
  static MVOID dumpNDD(
      const char* log,
      eCategory& category,
      eModule& port,
      NddData& data,
      const void* pBuf,
      int size);

 public:
  static MVOID dump(
      const char* log,
      const IMetadata& inHalMeta,
      mcam::IImageBuffer* pImgBuf,
      DumpData& dumpData);

 private:
  static MVOID dumpNDD(
      const char* log,
      eCategory& category,
      eModule& port,
      NddData& data,
      mcam::IImageBuffer* pImgBuf);

 public:
  static MBOOL checkDumpEnable(
      const char* log,
      const IMetadata& inHalMeta,
      DumpData& dumpData);

 public:
  static CAPTURE_SW_DUMP_DATA readSwData(const MUINT32& sensorId,
    const EStage_T& stage, const IMetadata* inHalMeta);

 public:
  static MVOID checkValue(const char* log, mcam::IImageBuffer* pImgBuf);
};
}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_FEATUREPIPE_CAPTURENDDPROVIDER_H_
