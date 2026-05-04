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
 * MediaTek Inc. (C) 2017. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_IOUTIL_T_H_
#define FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_IOUTIL_T_H_

#include <functional>
#include <initializer_list>
#include <list>
#include <map>
#include <set>
#include <utility>

#pragma push_macro("_implicit")
#pragma push_macro("DECL_RANGE_EXPR_API")
#pragma push_macro("DECL_USING_POLICY_TYPE")

#define _implicit

// BEGIN RANGE EXPR API define
#define DECL_RANGE_EXPR_API(var)                \
  size_t size() const { return var.size(); }    \
  auto begin() { return var.begin(); }          \
  auto begin() const { return var.begin(); }    \
  auto end() { return var.end(); }              \
  auto end() const { return var.end(); }        \
  auto rbegin() { return var.rbegin(); }        \
  auto rbegin() const { return var.rbegin(); }  \
  auto rend() { return var.rend(); }            \
  auto rend() const { return var.rend(); }      \
// END RANGE EXPR API define

// BEGIN policy type define
#define DECL_USING_POLICY_TYPE(Policy)                    \
  using Buffer_T = typename Policy::Buffer_T;             \
  using DataID_T = typename Policy::DataID_T;             \
  using Demand_T = typename Policy::Demand_T;             \
  using DemandHint_T = typename Policy::DemandHint_T;     \
  using NextIO_T = typename Policy::NextIO_T;             \
  using Node_T = typename Policy::Node_T;                 \
  using Pool_T = typename Policy::Pool_T;                 \
  using BufHolder_T = typename Policy::BufHolder_T;       \
  using ReqInfo_T = typename Policy::ReqInfo_T;           \
  using RequestMap_T = typename Policy::RequestMap_T;     \
  using Stream_T = typename Policy::Stream_T;             \
  using StreamOutMap_T = typename Policy::StreamOutMap_T; \
  using StreamSet_T = typename Policy::StreamSet_T;       \
  using NodeList = typename std::list<Node_T*>;           \
  using NextIDList = typename std::list<std::pair<DataID_T, bool>>;\
// END policy type define

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

// ==================== IOC namespace BEGINs here ====================
namespace IOC {

template <typename Policy>
class Path {
 public:
  DECL_USING_POLICY_TYPE(Policy);

 public:
  Path();
  _implicit Path(const std::initializer_list<Node_T*>& nodes);
  template <typename List_T>
  explicit Path(const List_T& nodes);

  void push_back(Node_T* node);
  DECL_RANGE_EXPR_API(mNodes);

  template <typename Log>
  void print(Log& log) const;

 private:
  NodeList mNodes;
};

template <typename Policy>
class PoolIO {
 public:
  DECL_USING_POLICY_TYPE(Policy);

 public:
  PoolIO();
  PoolIO(const Node_T* user, const Stream_T& stream,
         const NextIO_T& nextIO, const Pool_T& pool);

  template <typename Log>
  void print(Log& log) const {
    log.print("stream(%s)", Policy::toName(mStream));
  }

 public:
  Stream_T mStream;
  NextIO_T mNextIO;
  Pool_T mPool;
  DataID_T mNextID;
};

template <typename Policy>
class TransTable {
 public:
  DECL_USING_POLICY_TYPE(Policy);

  using NextIOList = std::list<NextIO_T>;
  using Path_T = Path<Policy>;
  using PoolIO_T = PoolIO<Policy>;
  using PoolIOList = std::list<PoolIO_T>;
  using StreamPathMap = std::map<Stream_T, Path_T>;
  using NextIDSet = std::set<DataID_T>;

 public:
  class Entry {
   public:
    void pushNextIO(const Stream_T& stream, const PoolIOList& ioList,
                    const DataID_T& dataID, bool hasNextID);
    void pushAsyncIO(const Stream_T& stream, const PoolIOList& ioList);
    void pushOutIO(const Stream_T& stream, const NextIOList& ioList);
    void addToNextIDList(const DataID_T& dataID,
                            const Stream_T& stream, bool isHelperID);
    PoolIOList popInIO(const Stream_T& stream);

   public:
    bool mRun = false;
    bool mIsAsync = false;
    StreamSet_T mOutSet;
    Demand_T mDemand;
    PoolIOList mIns;
    PoolIOList mNexts;
    PoolIOList mAsyncs;
    NextIOList mOuts;
    NextIDList mNextIDs;
    NextIDSet mNextIDSet;
   public:
    Node_T* mNode = NULL;
    StreamSet_T mPathSet;
  };
  using NodeEntryMap = std::map<const Node_T*, Entry>;

 public:
  TransTable();
  typename NodeEntryMap::iterator find(const Node_T*);
  typename NodeEntryMap::const_iterator find(const Node_T*) const;
  Entry& operator[](const Node_T*);
  const Entry& operator[](const Node_T*) const;

  RequestMap_T toRequestMap();

  DECL_RANGE_EXPR_API(mMap);

 private:
  static BufHolder_T findShare(const NextIO_T& io, const NextIOList& list);
  static void share(const NextIO_T& io, NextIOList& list);

 private:
  NodeEntryMap mMap;
};

}  // namespace IOC
// ==================== IOC namespace ENDs here ====================

template <typename Policy>
class IOControl {
 public:
  DECL_USING_POLICY_TYPE(Policy);

 public:
  using Path_T = IOC::Path<Policy>;
  using Dispatch_T = std::function<Stream_T(const ReqInfo_T&,
                                            const StreamSet_T&,
                                            const Stream_T&)>;
  // dst-->srcId
  using NextIDMap = std::map<const Node_T*, DataID_T>;
  using ToHelperIDMap = NextIDMap;

 private:
  using TransTable_T = IOC::TransTable<Policy>;
  using PoolIO_T = typename TransTable_T::PoolIO_T;
  using PoolIOList = typename TransTable_T::PoolIOList;
  using StreamPathMap = typename TransTable_T::StreamPathMap;

 private:
  struct Config {
    Node_T* mRoot = NULL;
    NextIDMap mNextIDMap;
    ToHelperIDMap mToHelperIDMap;
    StreamPathMap mStreamPathMap;
    StreamSet_T mStreamPathSet;
    Dispatch_T mDispatch;
  };

 public:
  bool configRoot(Node_T* root);
  bool configDispatch(const Dispatch_T& dispatch);
  bool configStreamPath(const Stream_T& stream, const Path_T& path);
  template<typename List_To>
  bool configStreamPath(const Stream_T& stream, const List_To& list);

  bool init();
  void configNextIDMap(const Node_T* dst, const DataID_T srcID);
  void configHelperIDMap(const Node_T* node, const DataID_T srcID);
  void uninit();

  RequestMap_T prepareReqMap(const ReqInfo_T& info,
                             const StreamOutMap_T& outStreamMap) const;

  template <typename Log>
  void print(Log& log) const;
  void print() const;

 private:
  bool initBaseTable();
  bool initStreamPath();

 private:
  template<typename Map>
  static StreamSet_T toStreamSet(const Map& streamMap);
  static void queryIODemand(TransTable_T& table,
                            const ReqInfo_T& reqInfo,
                            const StreamSet_T& outSet);
  static void processOutStream(TransTable_T& table,
                               const Config& config,
                               const ReqInfo_T& reqInfo,
                               const StreamOutMap_T& streamOutMap);
  static void processDemand(TransTable_T& table,
                            const Config& config);
  static RequestMap_T prepare(const Config& config,
                              const TransTable_T& base,
                              const ReqInfo_T& reqInfo,
                              const StreamOutMap_T& outStreamMap);

 private:
  enum class State { IDLE, READY, FAILED, };

 private:
  State mState = State::IDLE;
  Config mConfig;
  TransTable_T mBaseTable;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#pragma pop_macro("DECL_USING_POLICY_TYPE")
#pragma pop_macro("DECL_RANGE_EXPR_API")
#pragma pop_macro("_implicit")

#endif  // FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_IOUTIL_T_H_
