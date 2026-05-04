/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "imgstream-FrameSyncTokenMgr"

#include "hw/imgstream/src/main/1.0/FrameSyncTokenMgr.h"

#include <atomic>
#include <list>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/debug/IPrinter.h"

#include "ImgS-Aee.h"
#include "ImgS-Compiler.h"
#include "ImgS-Logs.h"
#include "ImgS-LogTool.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Properties.h"
#include "ImgS-swconfigs.h"
#include "ImgS-Trace.h"
#include "ObjectPool.h"

/******************************************************************************
 *
 ******************************************************************************/
#define WAIT_STATE_READY(_atomic_, _value_)   \
    while (_value_ != _atomic_.load(std::memory_order_acquire)) {}

#define CHANGE_STATE(_atomic_, _value_)       \
    _atomic_.store(_value_, std::memory_order_release)

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {
namespace NSFrameSyncTokenMgr {

/******************************************************************************
 *
 ******************************************************************************/
struct TokenData {
  /**
   * @var state     The state.
   */
  enum {
    RELEASED_UPDATED_DONE = 0,
    ACQUIRED_UPDATED_DONE,
  };
  std::atomic_int32_t   state{RELEASED_UPDATED_DONE};

  /**
   * Resources
   *
   * @var token     A constant sync token.
   * @var tokenList tokenList = std::list<uint32_t>{token};
   *                Allocate this std::list on initialization to avoid
   *                per-request malloc or free operations to std::list.
   * @var tokenListSize tokenList.size()
   */
  uint32_t              token = 0;
  std::list<uint32_t>   tokenList;
  std::atomic_int32_t   tokenListSize{0};

  /**
   * Users who are done.
   */
  enum { USER_NOTIFY = 0, USER_WAIT = 1, USER_NUM };
  struct {
    uint64_t            userInstance;
    EIGHTCC             userId;
    int                 requestFd;
  } users[USER_NUM];
};

static inline std::string toString(const TokenData& o) {
  std::ostringstream oss;
  oss << '{';
  oss << " .state=" << o.state.load(std::memory_order_relaxed);
  oss << " .token=" << o.token;
  oss << " .list=#" << o.tokenListSize.load(std::memory_order_relaxed);
  oss << " DONE=";
  for (uint32_t i = 0; i < TokenData::USER_NUM; i++) {
    const auto& user = o.users[i];
      oss << '{';
      if (user.userId.isValid()) {
        oss << ' ' << user.userId.c_str();
        if (user.userInstance)
          oss << "(0x" << std::hex << user.userInstance << std::dec << ')';
        oss << " .requestFd=" << user.requestFd;
      }
      oss << " }";
  }
  oss << " }";
  return oss.str();
}


/******************************************************************************
 *
 ******************************************************************************/
using ObjectPool = Lockfree::ObjectPool;
using ObjectData = Lockfree::ObjectData;

static inline TokenData* mapToTokenData(const ObjectData* obj) {
  return reinterpret_cast<TokenData*>(obj->data.get());
}

static inline uint32_t mapTokenToIndex(uint32_t token) {
  return token == 0 ? -1 : (token - 1);
}


/******************************************************************************
 *
 ******************************************************************************/
class FrameSyncTokenMgrImpl : public IFrameSyncTokenMgr {
  friend class IFrameSyncTokenMgr;
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Data Members.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  /**
   * property:
   *   "persist.vendor.camera.imgstream.IFrameSyncTokenMgr.loglevel"
   */
  int                         mLogLevel = 0;

 private:
  /**
   * This field indicates how many resources to allocate.
   */
  const size_t                mInitPoolSize;

 private:
  mutable std::mutex          mInitLock;
  int                         mInitCount = 0;
  std::shared_ptr<ObjectPool> mObjPool;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
                FrameSyncTokenMgrImpl();

 private:
  auto          acquireOne() -> TokenData*;
  void          releaseTokens(
                    std::list<uint32_t>& tokens,
                    uint32_t userEnum,
                    int requestFd,
                    uint64_t userInst,
                    const EIGHTCC& userId);

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IFrameSyncTokenMgr Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  virtual void  dumpState(NSCam::IPrinter* printer) const;
  virtual void  init();
  virtual void  deinit();

 public:
  virtual void  clearUserTokens(const EIGHTCC& userId, uint64_t userInst);

  virtual void  releaseNotifySyncTokens(
                    std::list<uint32_t>& tokenList,
                    int requestFd,
                    uint64_t userInst,
                    const EIGHTCC& userId);
  virtual void  releaseWaitSyncTokens(
                    std::list<uint32_t>& tokenList,
                    int requestFd,
                    uint64_t userInst,
                    const EIGHTCC& userId);
  virtual auto  acquireSyncTokens(uint32_t count) -> std::list<uint32_t>;
  virtual auto  acquireOneSyncToken() -> uint32_t;
};

/******************************************************************************
 *
 ******************************************************************************/
void
FrameSyncTokenMgrImpl::
dumpState(NSCam::IPrinter* printer) const {
  printer->printFormatLine(
      "<<IFrameSyncTokenMgr>> InitPoolSize=%zu",
      mInitPoolSize);

  auto pool = [this] {
    std::lock_guard<std::mutex> _InitLock(mInitLock);
    return mObjPool;
  }();
  if (pool) {
    int freePoolCount = pool->getFreeCount();
    auto nextTryIndex = pool->getNextTryIndex();
    printer->printFormatLine(
        "nextTryIndex=%u(%u) InUse Pool[%d=%d-%d]=",
        nextTryIndex, pool->mapToPoolIndex(nextTryIndex),
        pool->getInuseCount(), pool->getTotalCount(), pool->getFreeCount());
    for (uint32_t i = 0; i < pool->getTotalCount(); i++) {
      const auto* data = pool->at(i);
      if (0 == data->useCount.load(std::memory_order_relaxed))
        continue;
      printer->printFormatLine("%s %s",
          toString(*data).c_str(),
          toString(*mapToTokenData(data)).c_str());
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
FrameSyncTokenMgrImpl::
FrameSyncTokenMgrImpl() :
    mLogLevel(imgs_property_get_int32(
        "persist.vendor.camera.imgstream.IFrameSyncTokenMgr.loglevel", 0)),
    mInitPoolSize(getSWConfigs().FRAME_SYNC_TOKEN_NUM) {
  // Validate it's a power of 2.
  MY_LOGF_IF((mInitPoolSize & (mInitPoolSize - 1)) != 0,
            "mInitPoolSize:%zu != a power of 2", mInitPoolSize);
}

/******************************************************************************
 *
 ******************************************************************************/
void
FrameSyncTokenMgrImpl::
init() {
  IMGS_TRACE_NAME(I_INIT, "FrameSyncTokenMgr::init");
  MY_LOGK("+");
  CpuTimeProfiler ctpf;
  {
    std::lock_guard<std::mutex> _InitLock(mInitLock);
    if (mInitCount++ > 0) {
      goto lbExit;
    }

    mObjPool = std::make_shared<ObjectPool>(mInitPoolSize);
    MY_LOGF_IF(!mObjPool, "Bad Pool");
    for (uint32_t i = 0; i < mInitPoolSize; i++) {
      auto data = std::make_shared<TokenData>();
      MY_LOGF_IF(!data, "Bad TokenData");
      {
        data->state.store(TokenData::RELEASED_UPDATED_DONE,
                        std::memory_order_relaxed);
        data->token = i + 1;              // valid from 1
        data->tokenList = {data->token};  // malloc std::list
        data->tokenListSize.store(1, std::memory_order_relaxed);
        memset(data->users, 0, sizeof(data->users));
      }
      mObjPool->at(i)->data = data;
    }
  }
lbExit:
  MY_LOGK("- (cputime %s ns)",
          std::to_string(ctpf.elapsedTime()).c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
FrameSyncTokenMgrImpl::
deinit() {
  IMGS_TRACE_NAME(I_INIT, "FrameSyncTokenMgr::deinit");
  MY_LOGK("+");

  CpuTimeProfiler ctpf;
  {
    std::lock_guard<std::mutex> _InitLock(mInitLock);
    MY_LOGF_IF(mInitCount == 0, "init and deinit are not paired");

    mInitCount--;
    if (mInitCount > 0) {
      goto lbExit;
    }

    mObjPool.reset();
  }
lbExit:
  MY_LOGK("- (cputime %s ns)",
          std::to_string(ctpf.elapsedTime()).c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
FrameSyncTokenMgrImpl::
clearUserTokens(const EIGHTCC& userId, uint64_t userInst) {
  IMGS_TRACE_NAME(I_INIT, "FrameSyncTokenMgr::clearUserTokens");

  auto pool = [this] {
    std::lock_guard<std::mutex> _InitLock(mInitLock);
    return mObjPool;
  }();
  if (pool) {
    std::ostringstream oss;
    CpuTimeProfiler ctpf;

    int inuseCountBefore = pool->getInuseCount();
    if (inuseCountBefore > 0) {
      for (size_t i = 0; i < mInitPoolSize; i++) {
        auto* obj = pool->at(i);
        auto* data = mapToTokenData(obj);
        if (0 == obj->useCount.load(std::memory_order_relaxed))
          continue;
        const auto& notifyUser = data->users[TokenData::USER_NOTIFY];
        if (notifyUser.userId == userId &&
            notifyUser.userInstance == userInst) {
          oss << "\n" << toString(*obj) << toString(*data);
          pool->releaseObject(obj,
              [&data](){
                memset(data->users, 0, sizeof(data->users));
                CHANGE_STATE(data->state, TokenData::RELEASED_UPDATED_DONE);
              });

          if (pool->getInuseCount() == 0)
            break;
        }
      }
    }
    int inuseCountAfter = pool->getInuseCount();

    MY_LOGK("%s (cputime %s ns) #inuse=(%d->%d)%s",
            userId.c_str(),
            std::to_string(ctpf.elapsedTime()).c_str(),
            inuseCountBefore, inuseCountAfter,
            oss.str().c_str());
    if (mLogLevel >= 1) {
      auto logPrinter = LogPrinterI("[clearUserTokens] ");
      dumpState(&logPrinter);
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
FrameSyncTokenMgrImpl::
releaseTokens(
    std::list<uint32_t>& tokens,
    uint32_t userEnum,
    int requestFd,
    uint64_t userInst,
    const EIGHTCC& userId) {
  const auto& pool = mObjPool;

  for (auto it = tokens.begin(); it != tokens.end();) {
    auto current = it++;
    const auto token = *current;
    auto* obj = pool->at(mapTokenToIndex(token));
    auto* data = mapToTokenData(obj);
    if (cc_unlikely(!data)) {
      MY_LOGW("Invalid notify-token:%u", token);
      continue;
    }
    {
      // [Order] Ensure data are acquired and updated done.
      WAIT_STATE_READY(data->state, TokenData::ACQUIRED_UPDATED_DONE);

      int32_t tokenListSize = 0;
      if (data->tokenListSize.compare_exchange_strong(
            tokenListSize, 1,
            std::memory_order_relaxed, std::memory_order_relaxed)) {
        // 0 -> 1
        // Recycle std::list to avoid per-request alloc/free memory.
        data->tokenList.splice(data->tokenList.end(), tokens, current);
      }

      // Update the user who has released done.
      {
        auto& user = data->users[userEnum];
        user.requestFd = requestFd;
        user.userInstance = userInst;
        user.userId = userId;
      }
    }

    int32_t oldUserCount = pool->decrementUse(obj,
        [&data](){
          memset(data->users, 0, sizeof(data->users));
          CHANGE_STATE(data->state, TokenData::RELEASED_UPDATED_DONE);
        });
    if (oldUserCount == 1) {
      MY_LOGI_IF(mLogLevel >= 2,
          "Recycle sync token:%u by user:%s via %s. "
          "requestFd=%d freePoolCount=%d",
          token, userId.c_str(),
          (userEnum == TokenData::USER_NOTIFY ? "NOTIFY" : "WAIT"),
          requestFd, pool->getFreeCount());
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
FrameSyncTokenMgrImpl::
releaseNotifySyncTokens(
    std::list<uint32_t>& tokenList,
    int requestFd __unused,
    uint64_t userInst __unused,
    const EIGHTCC& userId __unused) {
  releaseTokens(tokenList, TokenData::USER_NOTIFY, requestFd, userInst, userId);
}

void
FrameSyncTokenMgrImpl::
releaseWaitSyncTokens(
    std::list<uint32_t>& tokenList,
    int requestFd __unused,
    uint64_t userInst __unused,
    const EIGHTCC& userId __unused) {
  releaseTokens(tokenList, TokenData::USER_WAIT, requestFd, userInst, userId);
}

/******************************************************************************
 *
 ******************************************************************************/
TokenData*
FrameSyncTokenMgrImpl::
acquireOne() {
  auto* obj = mObjPool->acquireObject(TokenData::USER_NUM);
  return mapToTokenData(obj);
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameSyncTokenMgrImpl::
acquireSyncTokens(uint32_t count) -> std::list<uint32_t> {
  std::list<uint32_t> tokenList;
  for (uint32_t i = 0; i < count; i++) {
    auto* data = acquireOne();
    // [Order] Ensure data are released done.
    WAIT_STATE_READY(data->state, TokenData::RELEASED_UPDATED_DONE);
    {
      int32_t expect = 1;
      if (cc_likely(data->tokenListSize.compare_exchange_strong(expect, 0,
                    std::memory_order_relaxed, std::memory_order_relaxed))) {
        tokenList.splice(tokenList.end(), data->tokenList);
      } else {
        // Shouldn't happen.
        tokenList.push_back(data->token);
      }
    }
    memset(data->users, 0, sizeof(data->users));
    CHANGE_STATE(data->state, TokenData::ACQUIRED_UPDATED_DONE);
  }
  return tokenList;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
FrameSyncTokenMgrImpl::
acquireOneSyncToken() -> uint32_t {
  uint32_t token;
  {
    auto* data = acquireOne();
    // [Order] Ensure data are released done.
    WAIT_STATE_READY(data->state, TokenData::RELEASED_UPDATED_DONE);
    token = data->token;
    memset(data->users, 0, sizeof(data->users));
    CHANGE_STATE(data->state, TokenData::ACQUIRED_UPDATED_DONE);
  }
  return token;
}


};  // namespace NSFrameSyncTokenMgr
};  // namespace NSImgStream
};  // namespace NSCam


/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {
auto IFrameSyncTokenMgr::get() -> IFrameSyncTokenMgr& {
  static NSFrameSyncTokenMgr::FrameSyncTokenMgrImpl inst;
  return inst;
}
};  // namespace NSImgStream
};  // namespace NSCam

