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

#ifndef PIPELINE_HWNODE_DETECTNODE_PROCESSOR_TRACKINGAF_UTILS_TRACKINGAFUTIL_H_
#define PIPELINE_HWNODE_DETECTNODE_PROCESSOR_TRACKINGAF_UTILS_TRACKINGAFUTIL_H_

#include <algorithm>
#include <memory>
#include <vector>

#include "mtkcam-interfaces/utils/hw/IFDContainer.h"
#include "mtkcam-interfaces/utils/hw/HwTransform.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-halif/utils/metadata/1.x/IMetadata.h"

namespace NSCam {
namespace v3 {
namespace pipeline {

#define KEY_DEBUGLOG "vendor.debug.TrackingNodeLog"
#define KEY_DEBUGTOUCH "vendor.debug.TrackingNode.enableDebugTouch"

inline MRect toMRect(const MRectF& rectf) {
  MRect rect;
  rect.p.x = rectf.p.x;
  rect.p.y = rectf.p.y;
  rect.s.w = rectf.s.w;
  rect.s.h = rectf.s.h;

  return rect;
}

inline MRectF toMRectF(const MRect& rect) {
  MRectF rectf;
  rectf.p.x = rect.p.x;
  rectf.p.y = rect.p.y;
  rectf.s.w = rect.s.w;
  rectf.s.h = rect.s.h;

  return rectf;
}

inline MRectF divMRectF(const MRectF& rectNomin, const MSizeF& sizeDeNomin) {
  MRectF result;
  result.p.x = rectNomin.p.x / sizeDeNomin.w;
  result.p.y = rectNomin.p.y / sizeDeNomin.h;
  result.s.w = rectNomin.s.w / sizeDeNomin.w;
  result.s.h = rectNomin.s.h / sizeDeNomin.h;

  return result;
}

inline MUINT32 toU32(int sensorID) {
  return sensorID >= 0 ?
    static_cast<MUINT32>(sensorID) :
    static_cast<MUINT32>(-1);
}

enum OTRectOutsideType : uint32_t {
  OT_ALL_INSIDE = 0,
  OT_LEFT_OUT   = 1 << 0,
  OT_RIGHT_OUT  = 1 << 1,
  OT_UP_OUT     = 1 << 2,
  OT_DOWN_OUT   = 1 << 3,
  OT_ALL_OUTSIDE = 1 << 4
};

struct MetaPack {
  template <typename T>
  struct Item {
    bool isValid = false;
    T val = T();
    Type2Type<T> type = Type2Type<T>();
    Item() {}
    explicit Item(T _init): val(_init) {}
  };

  // APP meta
  Item<MUINT8> AFTrigger = Item<MUINT8>(0);
  Item<MRect> AFRegion;
  Item<MRect> TrackingAFRegion;
  Item<int> TrackingAFCancel = Item<int>(0);
  Item<MRect> MDPTZPickupROI;
  Item<int> MDPTZResetTracking = Item<int>(0);
  Item<MRect> scalerCropRegion;

  // Hal meta
  Item<MRect> p1ResizeCropRegion;
  Item<MRect> p1Crop;
  Item<int> sensorMode = Item<int>(0);
  Item<MINT64> timeStamp;
  Item<MSize> sensorSize;

  IMetadata* inHalMeta = nullptr;
  IMetadata* outAppMeta = nullptr;

  void printVal();
  explicit MetaPack(IMetadata* inAppMetadata,
                    IMetadata* inHalMetadata,
                    IMetadata* outAppMetadata);
};

class FDContainerWrapper{
 public:
  using Ptr = std::unique_ptr<FDContainerWrapper,
                                     std::function<MVOID(FDContainerWrapper*)>>;
  using FaceData = vector<FD_DATATYPE*>;
  using FaceDataPtr =
        std::unique_ptr<FaceData, std::function<MVOID(FaceData*)>>;
  static Ptr createInstancePtr(MINT32 sensorMode, MINT32 sensorIndex);
  FaceDataPtr getFacePtr(MINT64 ts);
  bool trans2TGDomain(FD_DATATYPE* fdData);


 private:
  FDContainerWrapper(const NSCamHW::HwMatrix& active2SensorMatrix,
                                       std::shared_ptr<IFDContainer>& fdReader);
  ~FDContainerWrapper();

 private:
  NSCamHW::HwMatrix mActive2TGMatrix;
  std::shared_ptr<IFDContainer> mFDReader;
};

uint32_t determineOTRectOuttype(const MRect& aaROI, const MRect& cropRegion);

};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

#endif  // PIPELINE_HWNODE_DETECTNODE_PROCESSOR_TRACKINGAF_UTILS_TRACKINGAFUTIL_H_
