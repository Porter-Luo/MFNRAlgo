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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_NEXTIO_DEMAND_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_NEXTIO_DEMAND_H_

#include <fpipe/BufferPool.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>

#include <list>
#include <memory>

#include "NextIO_StreamSet.h"
#include "NextIO_Type.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class NextIO_DemandHint {
 private:
  using StreamSet_T = NextIO_StreamSet;

 public:
  NextIO_DemandHint();
  NextIO_DemandHint(const StreamSet_T& pathSet, const StreamSet_T& outSet);
  bool onPath() const;

 private:
  StreamSet_T mPathSet;
  StreamSet_T mOutSet;
};

class NextIO_Demand {
 public:
  using Stream_T = NextIO_Stream;

 public:
  class Entry {
   public:
    Entry();
    Entry(const NextIO& nextIO, const std::shared_ptr<IBufferPool>& pool);
    template <typename Log>
    void print(Log& log) const {
      mNextIO.print(log);
      log.print(" pool=%d", !!mPool);
    }

   public:
    Stream_T mStream;
    NextIO mNextIO;
    std::shared_ptr<IBufferPool> mPool;
  };

 public:
  NextIO_Demand();
  explicit NextIO_Demand(bool run);
  void setRun(bool run);
  void add(const NextIO& nextIO, const std::shared_ptr<IBufferPool>& pool);

 public:
  bool queryRun() const;
  std::list<Entry> queryIO() const;

 public:
  template <typename Log>
  void print(Log& log) const {
    log.print("run=%d #demand=%zu", mRun, mList.size());
    int i = 0;
    for (const auto& entry : mList) {
      log.print("\n  demand[%d]: ", i++);
      entry.print(log);
    }
    log.print("\n");
  }

 private:
  bool mRun = false;
  std::list<Entry> mList;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_NEXTIO_DEMAND_H_
