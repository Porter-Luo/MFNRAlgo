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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_NEXTIO_REQUEST_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_NEXTIO_REQUEST_H_

#include "NextIO_Type.h"
#include "NextIO_StreamSet.h"
#include <memory>
#include "SFPDataID.h"

#include <list>
#include <map>
#include <utility>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class StreamingFeatureNode;
extern const char* toName(const StreamingFeatureNode*);

class NextIO_Request {
 public:
  using Node_T = StreamingFeatureNode;
  using Stream_T = NextIO_Stream;
  using StreamSet_T = NextIO_StreamSet;
  using DataID_T = DataID;
  using NextIDList = std::list<std::pair<DataID_T, bool>>;

 public:
  NextIO_Request();
  NextIO_Request(const Node_T* mNode, const StreamSet_T& outStreams,
                 const NextIOList& out, const NextIOList& next,
                 const NextIDList& nextID);

 public:
  bool hasApp(const Stream_T& stream) const;
  NextIOList popDisplay();
  NextIOList popRecord();
  NextIOList popExtra();
  NextIOList popPhysical();
  NextIOList popFD();
  NextIOList popImg3o();
  NextIOList popAppDepth();
  NextIO popOneNext();
  NextIOList popNext();
  NextIOList popAll();
  NextIDList popNextID();
  bool checkAllDone() const;

  template <typename Log>
  void print(Log& log, const NextIOList& list, const char* prefix) const {
    int i = 0;
    log.print(" #%s=%zu\n", prefix, list.size());
    for (const auto& io : list) {
      log.print("  %s[%d] ", prefix, i++);
      io.print(log);
      log.print("\n");
    }
  }

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    if (prefix) {
      log.print("%s", prefix);
    }
    if (mData) {
      mData->mOutStreams.print(log);
      print(log, mData->mOutList, "out");
      print(log, mData->mNextList, "next");
    }
  }

 private:
  static NextIOList pop(NextIOList& list, const Stream_T& target);
  static NextIOList pop(NextIOList& list, const StreamSet_T& target);

 private:
  class Data {
   public:
    Data(const Node_T* node, const StreamSet_T& streams,
         const NextIOList& out, const NextIOList& next,
         const NextIDList& nextID);
    ~Data();
    bool checkAllDone(bool log = false) const;

   public:
    const Node_T* mNode = NULL;
    StreamSet_T mOutStreams;
    NextIOList mOutList;
    NextIOList mNextList;
    NextIDList mNextIDList;
  };

 private:
  std::shared_ptr<Data> mData;
};

class NextIO_RequestMap {
 public:
  using Node_T = StreamingFeatureNode;
  using NextIOList = std::list<NextIO>;
  using Stream_T = NextIO_Stream;
  using StreamSet_T = NextIO_StreamSet;
  using DataID_T = DataID;
  using NextIDList = std::list<std::pair<DataID_T, bool>>;

 public:
  void add(const Node_T* node, const StreamSet_T& outStreams,
           const NextIOList& out, const NextIOList& next,
           const NextIDList& nextID);
  void fillAsyncImg(const Node_T* node, const NextIOList& async,
                    bool mIsValid);
  NextIO_Request pop(const Node_T* node);
  NextIOList popAsyncImg(const Node_T* node);
  bool checkAllDone() const;
  void print() const;

 public:
  class Entry {
   public:
    Entry();
    Entry(const Node_T* node, const StreamSet_T& outStreams,
          const NextIOList& out, const NextIOList& next,
          const NextIDList& nextID);

   public:
    bool mUsed = false;
    NextIO_Request mReq;
  };

  class AsyncImg {
   public:
    const Node_T* mSrcNode = NULL;
    const Node_T* mUser = NULL;
    bool mUsed = false;
    bool mIsValid = false;
    NextIOList mAsync;
  };

 public:
  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    if (prefix) {
      log.print("%s", prefix);
    }
    for (const auto& pair : mNodeEntryMap) {
      const Node_T* node = pair.first;
      auto& entry = pair.second;
      log.print("%s: used(%d) out=", toName(node), entry.mUsed);
      entry.mReq.print(log);
    }
    if (mAsyncImg.mSrcNode) {
      log.print("%s: used(%d)/Async(%d/1)", toName(mAsyncImg.mSrcNode),
                                      mAsyncImg.mUsed,
                                      mAsyncImg.mAsync.size());
    }
  }

 private:
  std::map<const Node_T*, Entry> mNodeEntryMap;
  AsyncImg mAsyncImg;
};

using NextIDList = std::list<std::pair<DataID, bool>>;

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_NEXTIO_REQUEST_H_
