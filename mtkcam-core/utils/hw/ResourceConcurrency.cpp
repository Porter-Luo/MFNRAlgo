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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#define LOG_TAG "MtkCam/HwUtils/ResourceConcurrency"
//
#include <errno.h>
//
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
//
#include <mtkcam-interfaces/utils/hw/IResourceConcurrency.h>
//
#include <condition_variable>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>

CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY);

// using namespace std;
using NSCam::IResourceConcurrency;
using CLIENT_HANDLER = NSCam::IResourceConcurrency::CLIENT_HANDLER;

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Interface of Resource Concurrency
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class ResourceConcurrency : public virtual IResourceConcurrency {
#ifdef RES_CON_MS_TO_NS
#undef RES_CON_MS_TO_NS
#endif
#define RES_CON_MS_TO_NS(ms) ((MINT64)((ms) * (1000000LL)))

 private:
  enum STATE {
    STATE_NONE = 0,
    STATE_HELD_IDLE,
    STATE_HELD_RES_ACQUIRING,
    STATE_HELD_RES_OCCUPIED,
    STATE_HELD_RES_RELEASING
  };

  class Control {
   public:
    Control(const char* name, MINT64 timeout_ns)
        : mStrName(name != nullptr ? name : ""),
          mTimeoutNs(timeout_ns),
          mLock(),
          mCond(),
          mIsWaiting(MFALSE),
          mIsExiting(MFALSE),
          mUsingId(CLIENT_HANDLER_NULL) {}
    virtual ~Control() {}
    //
    MERROR acquire(CLIENT_HANDLER id);
    MERROR release(CLIENT_HANDLER id);
    MVOID setTimeout(MINT64 timeout_ns);
    //
    MVOID settle();

   public:
    std::string mStrName;
    MINT64 mTimeoutNs;

   private:
    CLIENT_HANDLER getUser() const { return mUsingId; }
    MVOID setUser(CLIENT_HANDLER id) { mUsingId = id; }

   private:
    mutable std::mutex mLock;
    std::condition_variable mCond;
    MBOOL mIsWaiting;
    MBOOL mIsExiting;
    CLIENT_HANDLER mUsingId;
  };

  class Client {
   public:
    Client(CLIENT_HANDLER id, Control* ctrl)
        : mId(id), mOpLock(), mStateLock(), mState(STATE_NONE), mpCtrl(ctrl) {}
    virtual ~Client() {}
    //
    CLIENT_HANDLER id() const { return mId; }
    //
    CLIENT_HANDLER obtain();  // obtain this client
    MERROR cancel();          // cancel this client
    //
    MERROR acquire();  // acquire the resource
    MERROR release();  // release the resource
    //
    MBOOL isApplied() const;

   private:
    STATE getState() const {
      std::lock_guard<std::mutex> _l(mStateLock);
      return mState;
    }
    MVOID setState(STATE state) {
      std::lock_guard<std::mutex> _l(mStateLock);
      mState = state;
    }

   private:
    CLIENT_HANDLER mId;
    mutable std::mutex mOpLock;
    mutable std::mutex mStateLock;
    STATE mState;
    Control* mpCtrl;
  };

 public:
  ResourceConcurrency(const char* name, MINT64 timeout_ms)
      : mLock(),
        mControl(name, RES_CON_MS_TO_NS(timeout_ms)),
        mClient0(CLIENT_HANDLER_0, &mControl),
        mClient1(CLIENT_HANDLER_1, &mControl) {
    MY_LOGI("name[%s] timeout(%" PRId64 "ns)", mControl.mStrName.c_str(),
            mControl.mTimeoutNs);
  }
  virtual ~ResourceConcurrency() {
    mControl.settle();
    if (mClient0.isApplied()) {
      MY_LOGE("name[%s] Client0 is in use", mControl.mStrName.c_str());
    }
    if (mClient1.isApplied()) {
      MY_LOGE("name[%s] Client1 is in use", mControl.mStrName.c_str());
    }
    MY_LOGI("name[%s] timeout(%" PRId64 "ns)", mControl.mStrName.c_str(),
            mControl.mTimeoutNs);
  }
  //
  virtual CLIENT_HANDLER requestClient();
  virtual MERROR returnClient(CLIENT_HANDLER id);
  //
  virtual MERROR acquireResource(CLIENT_HANDLER id);
  virtual MERROR releaseResource(CLIENT_HANDLER id);
  virtual MVOID setTimeout(MINT64 timeout_ms);

 private:
  ResourceConcurrency::Client* getClient(CLIENT_HANDLER id);

 private:
  mutable std::mutex mLock;
  Control mControl;
  Client mClient0;
  Client mClient1;
};

}  // namespace NSCam

/******************************************************************************
 *
 ******************************************************************************/
NSCam::ResourceConcurrency::Client* NSCam::ResourceConcurrency::getClient(
    CLIENT_HANDLER id) {
  if (id == CLIENT_HANDLER_0) {
    return &mClient0;
  }
  if (id == CLIENT_HANDLER_1) {
    return &mClient1;
  }
  return (ResourceConcurrency::Client*)(NULL);
}

/******************************************************************************
 *
 ******************************************************************************/
IResourceConcurrency::CLIENT_HANDLER
NSCam::ResourceConcurrency::requestClient() {
  std::unique_lock<std::mutex> _l(mLock);
  IResourceConcurrency::CLIENT_HANDLER client = CLIENT_HANDLER_NULL;
  client = mClient0.obtain();
  if (client != CLIENT_HANDLER_NULL) {
    return client;
  }
  client = mClient1.obtain();
  if (client != CLIENT_HANDLER_NULL) {
    return client;
  }
  return CLIENT_HANDLER_NULL;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::MERROR
NSCam::ResourceConcurrency::returnClient(CLIENT_HANDLER id) {
  std::unique_lock<std::mutex> _l(mLock);
  Client* pClient = getClient(id);
  if (pClient == NULL) {
    return -EINVAL;
  }
  return pClient->cancel();
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::MERROR
NSCam::ResourceConcurrency::acquireResource(CLIENT_HANDLER id) {
  Client* pClient = getClient(id);
  if (pClient == NULL) {
    return -EINVAL;
  }
  return pClient->acquire();
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::MERROR
NSCam::ResourceConcurrency::releaseResource(CLIENT_HANDLER id) {
  Client* pClient = getClient(id);
  if (pClient == NULL) {
    return -EINVAL;
  }
  return pClient->release();
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
NSCam::ResourceConcurrency::setTimeout(MINT64 timeout_ms) {
  return mControl.setTimeout(RES_CON_MS_TO_NS(timeout_ms));
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL
NSCam::ResourceConcurrency::Client::isApplied() const {
  return (getState() != STATE_NONE);
}

/******************************************************************************
 *
 ******************************************************************************/
IResourceConcurrency::CLIENT_HANDLER
NSCam::ResourceConcurrency::Client::obtain() {
  if (mpCtrl == NULL) {
    return CLIENT_HANDLER_NULL;
  }
  //
  if (getState() == STATE_NONE) {
    setState(STATE_HELD_IDLE);
    MY_LOGI("[%s][Client-%d] client-requested , state(%d)",
            mpCtrl->mStrName.c_str(), id(), getState());
    return id();
  }
  return CLIENT_HANDLER_NULL;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::MERROR
NSCam::ResourceConcurrency::Client::cancel() {
  if (mpCtrl == NULL) {
    return -EINVAL;
  }
  //
  if (getState() == STATE_HELD_IDLE) {
    setState(STATE_NONE);
    MY_LOGI("[%s][Client-%d] client-returned , state(%d)",
            mpCtrl->mStrName.c_str(), id(), getState());
    return 0;
  }
  MY_LOGW("[%s][Client-%d] incorrect , state(%d)", mpCtrl->mStrName.c_str(),
          id(), getState());
  return -ENOSYS;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::MERROR
NSCam::ResourceConcurrency::Client::acquire() {
  if (mpCtrl == NULL) {
    return -EINVAL;
  }
  //
  std::lock_guard<std::mutex> _l(mOpLock);
  if (getState() != STATE_HELD_IDLE) {
    MY_LOGW("[%s][Client-%d] incorrect , state(%d)", mpCtrl->mStrName.c_str(),
            id(), getState());
    return -ENOSYS;
  }
  //
  MERROR res = 0;
  setState(STATE_HELD_RES_ACQUIRING);
  //
  res = mpCtrl->acquire(id());
  //
  if (res == 0) {
    setState(STATE_HELD_RES_OCCUPIED);
  } else {
    setState(STATE_HELD_IDLE);
  }
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::MERROR
NSCam::ResourceConcurrency::Client::release() {
  if (mpCtrl == NULL) {
    return -EINVAL;
  }
  //
  std::lock_guard<std::mutex> _l(mOpLock);
  if (getState() != STATE_HELD_RES_OCCUPIED) {
    MY_LOGW("[%s][Client-%d] incorrect , state(%d)", mpCtrl->mStrName.c_str(),
            id(), getState());
    return -ENOSYS;
  }
  //
  MERROR res = 0;
  setState(STATE_HELD_RES_RELEASING);
  //
  res = mpCtrl->release(id());
  //
  setState(STATE_HELD_IDLE);
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::MERROR
NSCam::ResourceConcurrency::Control::acquire(CLIENT_HANDLER id) {
  MERROR res = 0;
  if (id >= CLIENT_HANDLER_NULL) {
    return -ENOSYS;
  } else {
    std::unique_lock<std::mutex> _l(mLock);
    if (mIsExiting) {
      MY_LOGE("[%s][Client-%d] acquire but exiting (%" PRId64 "ns)",
              mStrName.c_str(), id, mTimeoutNs);
      return -ENOSYS;
    }
    if (getUser() == CLIENT_HANDLER_NULL) {
      MY_LOGI("[%s][Client-%d] acquire resource directly", mStrName.c_str(),
              id);
      setUser(id);
      res = 0;
    } else if (getUser() != id) {
      MY_LOGI("[%s][Client-%d] wait resource (%" PRId64 "ns)", mStrName.c_str(),
              id, mTimeoutNs);
      mIsWaiting = MTRUE;
      auto status = mCond.wait_for(_l, std::chrono::nanoseconds(mTimeoutNs));
      mIsWaiting = MFALSE;
      if (status == std::cv_status::timeout) {
        // timeout
        res = -ENOSYS;
        MY_LOGW("[%s][Client-%d] wait timeout (%" PRId64 "ns) ",
                mStrName.c_str(), id, mTimeoutNs);
      } else {
        setUser(id);
        res = 0;
        MY_LOGI("[%s][Client-%d] got resource (%" PRId64 "ns)",
                mStrName.c_str(), id, mTimeoutNs);
      }
    } else {
      MY_LOGW("[%s][Client-%d] has this resource already", mStrName.c_str(),
              id);
      res = -ENOSYS;
    }
  }
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::MERROR
NSCam::ResourceConcurrency::Control::release(CLIENT_HANDLER id) {
  MERROR res = 0;
  if (id >= CLIENT_HANDLER_NULL) {
    return -ENOSYS;
  } else {
    std::unique_lock<std::mutex> _l(mLock);
    if (mIsExiting) {
      MY_LOGE("[%s][Client-%d] release but exiting (%" PRId64 "ns)",
              mStrName.c_str(), id, mTimeoutNs);
      return -ENOSYS;
    }
    if (getUser() == id) {
      MY_LOGI("[%s][Client-%d] free resource (%" PRId64 "ns)", mStrName.c_str(),
              id, mTimeoutNs);
      setUser(CLIENT_HANDLER_NULL);
      mCond.notify_all();
    } else {
      MY_LOGW("[%s][Client-%d] NOT has this resource", mStrName.c_str(), id);
      res = -ENOSYS;
    }
  }
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
NSCam::ResourceConcurrency::Control::settle() {
  {
    std::unique_lock<std::mutex> _l(mLock);
    mIsExiting = MTRUE;
    if (mIsWaiting) {
      MY_LOGE("[%s][Client-%d] waiting as exiting", mStrName.c_str(),
              getUser());
      mCond.notify_all();
    }
  }
  MY_LOGD("[%s][Client-%d] settle done", mStrName.c_str(), getUser());
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
NSCam::ResourceConcurrency::Control::setTimeout(MINT64 timeout_ns) {
  std::unique_lock<std::mutex> _l(mLock);
  mTimeoutNs = timeout_ns;
  MY_LOGD("[%s] modifyTimeout to (%" PRId64 "ns)", mStrName.c_str(),
          timeout_ns);
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<IResourceConcurrency> IResourceConcurrency::createInstance(
    const char* name,
    MINT64 timeout_ms) {
  return std::make_shared<NSCam::ResourceConcurrency>(name, timeout_ms);
}
