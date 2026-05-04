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
 * MediaTek Inc. (C) 2019. All rights reserved.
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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_PQINFO_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_PQINFO_H_
// #define LOG_TAG "PQInfo"

#include <memory>
#include <string>

#include "mtkcam-interfaces/def/common.h"
// #include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"

namespace NSCam {
namespace PPUtil {

class PQInfo {
 public:
  PQInfo() : mIsValid(false) {}
  PQInfo(const MUINT32 sensorID,
         IMetadata* const& halMeta,
         IMetadata* const& appMeta) {
    mIsValid = true;
    mSensorID = sensorID;
    if (halMeta != nullptr)
      mHalMeta = halMeta;
    if (appMeta != nullptr)
      mAppMeta = appMeta;
    // CAM_ULOGV(NSCam::Utils::ULog::MOD_STREAMING_MDP, "create %s",
    //           toString().c_str());
  }

 public:
  bool isValid() const { return mIsValid; }
  MUINT32 getSensorID() const { return mSensorID; }

  void setHalMetaPtr(IMetadata* const& src) { mHalMeta = src; }
  IMetadata getHalMeta() const { return *mHalMeta; }

  void setAppMetaPtr(IMetadata* const& src) { mAppMeta = src; }
  IMetadata getAppMeta() const { return *mAppMeta; }

  std::string toString() const {
    char buf[128];
    int s = snprintf(buf, sizeof(buf),
             "PQInfo %p, mSensorID %d, halMeta(%p, %d), appMeta(%p, %d)",
             this, mSensorID,
             mHalMeta, mHalMeta ? mHalMeta->count() : -1,
             mAppMeta, mAppMeta ? mAppMeta->count() : -1);
    return s >= 0 ? std::string(buf) : std::string("err");
  }

  static std::string toString(const PQInfo* pqInfo) {
    if (pqInfo)
      return pqInfo->toString();
    else
      return std::string("PQInfo nullptr");
  }

  bool mIsValid;
  MUINT32 mSensorID = -1;
  IMetadata* mHalMeta = nullptr;
  IMetadata* mAppMeta = nullptr;
};
using IPQInfo_const = std::shared_ptr<const PQInfo>;

class PQDIPTccso {
 public:
  PQDIPTccso() {}
  virtual ~PQDIPTccso() {}

 public:
  virtual mcam::IImageBuffer* getTccsoImgPtr() const = 0;
  virtual void setTccsoBufName(const char* name) = 0;

  char mName[10] = "";
};
using PQTccsoPtr = std::shared_ptr<PQDIPTccso>;

}  // namespace PPUtil
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_PQINFO_H_
