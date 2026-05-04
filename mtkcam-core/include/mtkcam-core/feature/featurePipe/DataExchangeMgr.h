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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_FEATUREPIPE_DATAEXCHANGEMGR_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_FEATUREPIPE_DATAEXCHANGEMGR_H_


#include <algorithm>
#include <memory>
#include <vector>
#include <mutex>

#include "mtkcam-interfaces/utils/hw/HwTransform.h"
#include "mtkcam-interfaces/feature/objcetTracking/IObjTrackingInfo.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

template <typename Role1Type, typename Role2Type>
class IDataExchangeMgr {
 public:
  IDataExchangeMgr() {
    mRole2ToRole1.reserve(mRole2ToRole1MaxSize);
    mRole1ToRole2.reserve(mRole1ToRole2MaxSize);
  }

  virtual ~IDataExchangeMgr() {
    std::lock_guard<std::mutex> _l1(mRole1ToRole2Lock);
    std::lock_guard<std::mutex> _l2(mRole2ToRole1Lock);
    mRole2ToRole1.clear();
    mRole1ToRole2.clear();
  }

  virtual bool tryPopFront(Role1Type& dataOut) {
    std::lock_guard<std::mutex> _l(mRole2ToRole1Lock);
    if (mRole2ToRole1.size()) {
      dataOut = *(mRole2ToRole1.begin());
      mRole2ToRole1.erase(mRole2ToRole1.begin());
      return true;
    }
    return false;
  }

  virtual bool tryPopFront(Role2Type& dataOut) {
    std::lock_guard<std::mutex> _l(mRole1ToRole2Lock);
    if (mRole1ToRole2.size()) {
      dataOut = *(mRole1ToRole2.begin());
      mRole1ToRole2.erase(mRole1ToRole2.begin());
      return true;
    }
    return false;
  }

  virtual void pushData(const Role1Type& dataIn) {
    std::lock_guard<std::mutex> _l(mRole2ToRole1Lock);
    while (mRole2ToRole1.size() >= mRole2ToRole1MaxSize &&
           mRole2ToRole1.size() > 0) {
      mRole2ToRole1.erase(mRole2ToRole1.begin());
    }
    mRole2ToRole1.push_back(dataIn);
  }

  virtual void pushData(const Role2Type& dataIn) {
    std::lock_guard<std::mutex> _l(mRole1ToRole2Lock);
    while (mRole1ToRole2.size() >= mRole1ToRole2MaxSize &&
           mRole1ToRole2.size() > 0) {
      mRole1ToRole2.erase(mRole1ToRole2.begin());
    }
    mRole1ToRole2.push_back(dataIn);
  }

  virtual void setRole1ToRole2MaxSize(const int& size) {
    std::lock_guard<std::mutex> _l(mRole1ToRole2Lock);
    if (size > 0) {
      mRole1ToRole2MaxSize = size;
      mRole1ToRole2.reserve(mRole1ToRole2MaxSize);
    }
  }

  virtual void setRole2ToRole1MaxSize(const int& size) {
    std::lock_guard<std::mutex> _l(mRole2ToRole1Lock);
    if (size > 0) {
      mRole2ToRole1MaxSize = size;
      mRole2ToRole1.reserve(mRole2ToRole1MaxSize);
    }
  }

 protected:
  std::vector<Role1Type> mRole2ToRole1;
  std::vector<Role2Type> mRole1ToRole2;
  mutable std::mutex mRole2ToRole1Lock;
  mutable std::mutex mRole1ToRole2Lock;
  int mRole2ToRole1MaxSize = 1;
  int mRole1ToRole2MaxSize = 1;
};


/******************************************************************************
 * TrackingNode & DepthNode
 ******************************************************************************/
struct DepthToTracking {
  uint32_t reqNo = -1;
  // Decide trigger tracking or not
  bool trigger = false;
  // Domain: Active Array
  // Data: [(left, top), (right, bottom)]
  MRect triggerRegion;
};

typedef ObjectTrackingInfo TrackingToDepth;

class TrackingDepthDataExMgr
       : public IDataExchangeMgr<TrackingToDepth, DepthToTracking> {
 public:
  void setTrackingContainerSize(const int& size) {
    setRole2ToRole1MaxSize(size);
  }

  void setDepthContainerSize(const int& size) {
    setRole1ToRole2MaxSize(size);
  }
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_FEATUREPIPE_DATAEXCHANGEMGR_H_
