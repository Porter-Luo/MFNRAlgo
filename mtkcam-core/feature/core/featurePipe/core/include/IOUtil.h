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

#ifndef FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_IOUTIL_H_
#define FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_IOUTIL_H_

#include <mtkcam-core/feature/pputil/AutoLog.h>
#include <mtkcam-core/feature/pputil/LogString.h>

#include <list>
#include <utility>

#include "IOUtil_t.h"

#include "DebugControl.h"
#include "PipeLogHeaderBegin.h"
#define PIPE_TRACE TRACE_IOUTIL
#define PIPE_CLASS_TAG "IOUTIL"
#define PIPE_ULOG_TAG NSCam::Utils::ULog::MOD_FPIPE_COMMON
#include "PipeLog.h"


namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

// ==================== IOC namespace BEGINs here ====================
namespace IOC {

inline void IOUtilPrint(const char* str) {
  MY_LOGD("%s", str);
}

template <typename Policy>
Path<Policy>::Path() {
}

template <typename Policy>
Path<Policy>::Path(const std::initializer_list<Node_T*>& nodes) {
  for (Node_T* node : nodes) {
    mNodes.push_back(node);
  }
}

template <typename Policy>
template <typename List_T>
Path<Policy>::Path(const List_T& nodes) {
  for (Node_T* node : nodes) {
    mNodes.push_back(node);
  }
}

template <typename Policy>
void Path<Policy>::push_back(Node_T* node) {
  mNodes.push_back(node);
}

template <typename Policy>
template <typename Log>
void Path<Policy>::print(Log& log) const {
  log.print("(size=%zu){", mNodes.size());
  int i = 0;
  for (const Node_T* node : mNodes) {
    log.print("%s%s", i++ ? ", " : "", Policy::toName(node));
  }
  log.print("}");
}

template <typename Policy>
PoolIO<Policy>::PoolIO() {
}

template <typename Policy>
PoolIO<Policy>::PoolIO(const Node_T* user, const Stream_T& stream,
                       const NextIO_T& nextIO, const Pool_T& pool)
  : mStream(stream)
  , mNextIO(nextIO)
  , mPool(pool)
  , mNextID(DataID_T::ID_INVALID) {
  mNextIO.mUser = user;
}

template <typename Policy>
void TransTable<Policy>::Entry::pushNextIO(const Stream_T& stream,
                                           const PoolIOList& ioList,
                                           const DataID_T& nextID,
                                           bool hasNextID) {
  for (auto poolIO : ioList) {
    if (!poolIO.mStream) {
      poolIO.mStream = stream;
    }
    if (hasNextID) {
      poolIO.mNextID = nextID;
    }
    mNexts.push_back(poolIO);
  }
}

template <typename Policy>
void TransTable<Policy>::Entry::pushAsyncIO(const Stream_T& stream,
                                           const PoolIOList& ioList) {
  mIsAsync = true;
  for (auto poolIO : ioList) {
    if (!poolIO.mStream) {
      poolIO.mStream = stream;
    }
    mAsyncs.push_back(poolIO);
  }
}

template <typename Policy>
void TransTable<Policy>::Entry::pushOutIO(const Stream_T& stream,
                                          const NextIOList& ioList) {
  mOutSet.insert(stream);
  mOuts.insert(mOuts.end(), ioList.begin(), ioList.end());
}

template <typename Policy>
void TransTable<Policy>::Entry::addToNextIDList(const DataID_T& dataID,
                                          const Stream_T& stream,
                                          bool isHelperID) {
  // NextID Only can be found in p/r stream currently
  bool isStream_PR = (stream.isPreview() || stream.isRecord());
  if (isStream_PR && (mNextIDSet.find(dataID) == mNextIDSet.end())) {
    mNextIDs.push_back(std::make_pair(dataID, isHelperID));
    mNextIDSet.insert(dataID);
  }
}

template <typename Policy>
typename TransTable<Policy>::PoolIOList
TransTable<Policy>::Entry::popInIO(const Stream_T& stream) {
  PoolIOList ioList;
  auto it = mIns.begin();
  while (it != mIns.end()) {
    // Put NextIO with stream type "default" in first stream
    bool match = (!it->mStream) || (it->mStream == stream);
    if (PIPE_TRACE) {
      MY_LOGD("node(%s) stream(%s) path(%s) match=%d",
              Policy::toName(mNode), Policy::toName(it->mStream),
              Policy::toName(stream), match);
    }
    if (match) {
      auto target = it++;
      ioList.splice(ioList.end(), mIns, target);
    } else {
      ++it;
    }
  }
  return ioList;
}

template <typename Policy>
TransTable<Policy>::TransTable() {
}

template <typename Policy>
typename TransTable<Policy>::NodeEntryMap::iterator
TransTable<Policy>::find(const Node_T* node) {
  return mMap.find(node);
}

template <typename Policy>
typename TransTable<Policy>::NodeEntryMap::const_iterator
TransTable<Policy>::find(const Node_T* node) const {
  return mMap.find(node);
}

template <typename Policy>
typename TransTable<Policy>::Entry&
TransTable<Policy>::operator[](const Node_T* node) {
  return mMap[node];
}

template <typename Policy>
const typename TransTable<Policy>::Entry&
TransTable<Policy>::operator[](const Node_T* node) const {
  return mMap[node];
}

template <typename Policy>
typename Policy::RequestMap_T TransTable<Policy>::toRequestMap() {
  RequestMap_T reqMap;

  for (auto& pair : mMap) {
    const Node_T* node = pair.first;
    auto& entry = pair.second;
    std::list<NextIO_T> async;
    for (auto& io : entry.mAsyncs) {
      NextIO_T nextIO = io.mNextIO;
      nextIO.mStream = io.mStream;
      if (io.mPool) {
        nextIO.mBuffer = Policy::acquire(io.mPool);
      }
      async.push_back(nextIO);
    }
    if (entry.mIsAsync) {
      // no need to be added into reqMap
      reqMap.fillAsyncImg(node, async, async.size() ? true : false);
      continue;
    }
    for (auto& io : entry.mOuts) {
      io.mIsValid = true;
      io.mIsAppOut = true;
    }
    std::list<NextIO_T> nexts;
    for (const auto& io : entry.mNexts) {
      NextIO_T nextIO = io.mNextIO;
      nextIO.mStream = io.mStream;
      nextIO.mNextID = io.mNextID;
      if (io.mPool) {
        nextIO.mFormat = io.mPool->getImageFormat();
      }
      BufHolder_T bufHolder = findShare(nextIO, nexts);
      if (bufHolder) {
        nextIO.mNextBufHolder = bufHolder;
      } else if (io.mPool) {
        nextIO.mNextBufHolder = Policy::createBufHolder(io.mPool);
        share(nextIO, nexts);
      }
      nexts.push_back(nextIO);
    }
    reqMap.add(node, entry.mOutSet, entry.mOuts, nexts, entry.mNextIDs);
  }

  if (PIPE_TRACE) {
    PPUtil::AutoLog log(IOC::IOUtilPrint);
    reqMap.print(log, "IORequestMap: ");
  }

  return reqMap;
}

template <typename Policy>
typename Policy::BufHolder_T
TransTable<Policy>::findShare(const NextIO_T& io, const NextIOList& list) {
  BufHolder_T bufHolder;
  if (!Policy::isHighPriority(io)) {
    for (const auto& old : list) {
      if (Policy::isShareable(io, old)) {
        bufHolder = old.mNextBufHolder;
        break;
      }
    }
  }
  return bufHolder;
}

template <typename Policy>
void TransTable<Policy>::share(const NextIO_T& io, NextIOList& list) {
  BufHolder_T bufHolder = io.mNextBufHolder;
  if (bufHolder) {
    for (auto& old : list) {
      if (Policy::isShareable(io, old)) {
        if (Policy::isHighPriority(io) && old.mNextBufHolder) {
          old.mNextBufHolder = bufHolder;
        } else if (old.mNextBufHolder) {
          MY_LOGE("something wrong with share, overwrite it");
          old.mNextBufHolder = bufHolder;
        }
      }
    }
  }
}

}  // namespace IOC
// ==================== IOC namespace ENDs here ====================

// ==================== IOControl BEGINs here ====================
template <typename Policy>
bool IOControl<Policy>::configRoot(Node_T* root) {
  bool ret = false;
  if (mState == State::IDLE) {
    mConfig.mRoot = root;
    ret = true;
  }
  return ret;
}

template <typename Policy>
bool IOControl<Policy>::configDispatch(const Dispatch_T& dispatch) {
  bool ret = false;
  if (mState == State::IDLE) {
    mConfig.mDispatch = dispatch;
    ret = true;
  }
  return ret;
}

template <typename Policy>
bool IOControl<Policy>::configStreamPath(const Stream_T& stream,
                                         const Path_T& path) {
  bool ret = false;
  if (mState == State::IDLE) {
    if (mConfig.mStreamPathMap.count(stream)) {
      MY_LOGW("StreamPath[%s] redefined", Policy::toName(stream));
    }
    mConfig.mStreamPathMap[stream] = path;
    ret = true;
  }
  return ret;
}

template<typename Policy>
template<typename List_To>
bool IOControl<Policy>::configStreamPath(const Stream_T& stream,
                                         const List_To& list) {
  return configStreamPath(stream, Path_T(list));
}

template<typename Policy>
void IOControl<Policy>::configNextIDMap(const Node_T* dst,
                                        const DataID_T srcID) {
  auto nodeIt = mConfig.mNextIDMap.find(dst);
  if (nodeIt == mConfig.mNextIDMap.end()) {
    mConfig.mNextIDMap[dst] = srcID;
  }
}

template<typename Policy>
void IOControl<Policy>::configHelperIDMap(const Node_T* node,
                                        const DataID_T srcID) {
  auto nodeIt = mConfig.mToHelperIDMap.find(node);
  if (nodeIt == mConfig.mToHelperIDMap.end()) {
    mConfig.mToHelperIDMap[node] = srcID;
  }
}

template <typename Policy>
bool IOControl<Policy>::init() {
  bool ret = false;
  if (mState == State::IDLE) {
    ret = initStreamPath() && initBaseTable();
    mState = ret ? State::READY : State::FAILED;
    if (!ret) {
      MY_LOGE("IOControl init failed: root=%p pathMap=%zu streamSet=%zu",
              mConfig.mRoot, mConfig.mStreamPathMap.size(),
              mConfig.mStreamPathSet.size());
    }
  }
  return ret;
}

template <typename Policy>
void IOControl<Policy>::uninit() {
  mState = State::IDLE;
}

template <typename Policy>
typename IOControl<Policy>::RequestMap_T
IOControl<Policy>::prepareReqMap(const ReqInfo_T& reqInfo,
                                 const StreamOutMap_T& streamOutMap) const {
  if (mState == State::READY) {
    return prepare(mConfig, mBaseTable, reqInfo, streamOutMap);
  }
  return RequestMap_T();
}

template <typename Policy>
template <typename Map>
typename IOControl<Policy>::StreamSet_T
IOControl<Policy>::toStreamSet(const Map& streamMap) {
  StreamSet_T streamSet;
  for (const auto& pair : streamMap) {
    const auto& stream = pair.first;
    streamSet.insert(stream);
  }
  return streamSet;
}

template <typename Policy>
void IOControl<Policy>::queryIODemand(TransTable_T& table,
                                      const ReqInfo_T& reqInfo,
                                      const StreamSet_T& outSet) {
  for (auto& pair : table) {
    auto& entry = pair.second;
    Node_T* node = entry.mNode;
    if (node) {
      DemandHint_T reqHint(entry.mPathSet, outSet);
      entry.mDemand = node->queryIODemand(reqInfo, reqHint);
      if (PIPE_TRACE) {
        PPUtil::AutoLog log(IOC::IOUtilPrint);
        log.print("Node(%s) Demand\n", Policy::toName(node));
        entry.mDemand.print(log);
      }
      entry.mRun = entry.mDemand.queryRun();
      if (entry.mRun) {
        for (const auto& io : entry.mDemand.queryIO()) {
          const auto& stream = io.mStream;
          const auto& nextIO = io.mNextIO;
          const auto& pool = io.mPool;
          if (stream && !entry.mPathSet.count(stream)) {
            NSCam::PPUtil::LogString log;
            entry.mPathSet.print(log);
            MY_LOGW("node(%s): found stream(%s) not on node path %s",
                    Policy::toName(node), stream.c_str(), log.c_str());
          }
          entry.mIns.emplace_back(node, stream, nextIO, pool);
        }
      }
    }
  }
}

template <typename Policy>
void IOControl<Policy>::processOutStream(TransTable_T& table,
                                         const Config& cfg,
                                         const ReqInfo_T& reqInfo,
                                         const StreamOutMap_T& streamOutMap) {
  if (PIPE_TRACE) {
    PPUtil::AutoLog log(IOC::IOUtilPrint);
    reqInfo.print(log, "ReqInfo: ");
    streamOutMap.print(log, "StreamOutMap: ");
  }

  for (const auto& pair : streamOutMap) {
    bool userMap = false;
    auto outStream = pair.first;
    const auto& outIO = pair.second;
    if (!cfg.mStreamPathSet.count(outStream) && cfg.mDispatch) {
      outStream = cfg.mDispatch(reqInfo, cfg.mStreamPathSet, outStream);
      userMap = true;
    }
    auto pathIt = cfg.mStreamPathMap.find(outStream);
    if (pathIt == cfg.mStreamPathMap.end()) {
      PPUtil::LogString log;
      cfg.mStreamPathSet.print(log);
      MY_LOGE("no valid path: ori(%s) userMap(%d)=>(%s) available:%s",
              Policy::toName(pair.first), userMap, Policy::toName(outStream),
              log.c_str());
    } else {
      const auto& path = pathIt->second;
      for (auto it = path.rbegin(), end = path.rend(); it != end; ++it) {
        const Node_T* node = *it;
        auto entryIt = table.find(node);
        if (entryIt != table.end() && node->queryHasHWAbility()) {
          auto& entry = entryIt->second;
          if (entry.mRun) {
            entry.pushOutIO(outStream, outIO);
            break;
          }
        }
      }
    }
  }
}

template <typename Policy>
void IOControl<Policy>::processDemand(TransTable_T& table,
                                      const Config& cfg) {
  for (const auto& pair : cfg.mStreamPathMap) {
    const auto& stream = pair.first;
    const auto& path = pair.second;
    PoolIOList ioList;
    DataID_T nextID;
    bool hasNextID = false;
    bool isHelperID = false;
    for (auto it = path.rbegin(), end = path.rend(); it != end; ++it) {
      const Node_T* node = *it;
      auto entryIt = table.find(node);
      if (entryIt == table.end()) {
        MY_LOGA(PIPE_ULOG_TAG, false,
            "This node is not valid in the BaseTable!!");
      }
      auto& entry = entryIt->second;
      if (entry.mRun) {
        entry.pushNextIO(stream, ioList, nextID, hasNextID);
        ioList = entry.popInIO(stream);
      }
      if (stream.isAsync()) {
        entry.pushAsyncIO(stream, ioList);
        break;
      }
      if (it == path.rbegin()) {
        // To deal with last node with helperID
        auto dataIDIt = cfg.mToHelperIDMap.find(node);
        if (dataIDIt != cfg.mToHelperIDMap.end()) {
          nextID = dataIDIt->second;
          hasNextID = true;
          isHelperID = true;
        }
      }
      if (hasNextID) {
        entry.addToNextIDList(nextID, stream, isHelperID);
      }

      auto NextIDIt = cfg.mNextIDMap.find(node);
      if (NextIDIt != cfg.mNextIDMap.end()) {
        nextID = NextIDIt->second;
        hasNextID = true;
        isHelperID = false;
      } else {
        isHelperID = false;
        hasNextID = false;
      }
    }
  }
  for (const auto& pair : table) {
    const auto& entry = pair.second;
    if (!entry.mIns.empty()) {
      PPUtil::AutoLog log(IOC::IOUtilPrint);
      log.print("Node(%s) have %zu io not processed\n",
                Policy::toName(entry.mNode), entry.mIns.size());
      int i = 0;
      for (const auto& io : entry.mIns) {
        log.print("  unused[%d]: ", i++);
        io.print(log);
        log.print("\n");
      }
    }
  }
}

template <typename Policy>
typename IOControl<Policy>::RequestMap_T
IOControl<Policy>::prepare(const Config& cfg,
                           const TransTable_T& baseTable,
                           const ReqInfo_T& reqInfo,
                           const StreamOutMap_T& streamOutMap) {
  TransTable_T table = baseTable;
  StreamSet_T outSet = toStreamSet(streamOutMap);

  queryIODemand(table, reqInfo, outSet);
  processOutStream(table, cfg, reqInfo, streamOutMap);
  processDemand(table, cfg);

  return table.toRequestMap();
}

template <typename Policy>
template <typename Log>
void IOControl<Policy>::print(Log& log) const {
  for (const auto& streamPath : mConfig.mStreamPathMap) {
    const auto& stream = streamPath.first;
    const auto& path = streamPath.second;
    log.print("stream[%s]: ", Policy::toName(stream));
    path.print(log);
    log.print("\n");
  }
  for (const auto& pair : mConfig.mNextIDMap) {
    log.print("NextIDMap: Node(%s), ID(%s/%d)\n",
                        Policy::toName(pair.first),
                        Policy::toName(pair.second), pair.second);
  }
  for (const auto& pair : mConfig.mToHelperIDMap) {
    log.print("HelperIDMap: Node(%s), ID(%s/%d)\n",
                        Policy::toName(pair.first),
                        Policy::toName(pair.second), pair.second);
  }
  for (const auto& pair : mBaseTable) {
    const Node_T* node = pair.first;
    log.print("%s = %p\n", Policy::toName(node), node);
  }
}

template <typename Policy>
void IOControl<Policy>::print() const {
  NSCam::PPUtil::LogString log;
  print(log);
  MY_LOGD("%s", log.c_str());
}

template <typename Policy>
bool IOControl<Policy>::initStreamPath() {
  mConfig.mStreamPathSet = toStreamSet(mConfig.mStreamPathMap);
  return !mConfig.mStreamPathSet.empty();
}

template <typename Policy>
bool IOControl<Policy>::initBaseTable() {
  bool ret = true;
  for (const auto& pair : mConfig.mStreamPathMap) {
    const auto& stream = pair.first;
    const auto& path = pair.second;
    for (Node_T* node : path) {
      auto& entry = mBaseTable[node];
      entry.mNode = node;
      entry.mPathSet.insert(stream);
    }
  }
  return ret;
}



// ==================== IOControl ENDs here ====================

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#include "PipeLogHeaderEnd.h"
#endif  // FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_IOUTIL_H_
