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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#ifndef HW_CAMSYS_CAM_CTRL_EQUIPUTILITY_STORAGEBUFFER_H_
#define HW_CAMSYS_CAM_CTRL_EQUIPUTILITY_STORAGEBUFFER_H_

#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include <mutex>
#include <utility>

#include "../../../../hw/camsys/cam_ctrl/EquipUtility/Utilities.h"
#include "../Including/Unitization.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
using NSCam::TuningUtils::INddCloneListener;

namespace NSCam {
namespace camsys {
namespace camctrl {
class StreamJob;
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class StorageBuffer : public std::enable_shared_from_this<StorageBuffer>,
                      public AlterableThread::Execution {
 public:
  class FmtCfg {
   public:
    FmtCfg(uint32_t const& rFormat,
           uint64_t const& rUsage,
           uint32_t const& rW,
           uint32_t const& rH)
        : mFormat(rFormat),
          mUsage(rUsage),
          mW(rW),
          mH(rH),
          mS0(0),
          mS1(0),
          mS2(0),
          mColorArrangement(0) {}
    FmtCfg()
        : mFormat((uint32_t)(eImgFmt_UNKNOWN)),
          mUsage(0),
          mW(0),
          mH(0),
          mS0(0),
          mS1(0),
          mS2(0),
          mColorArrangement(0) {}
    virtual ~FmtCfg() = default;

   public:
    uint32_t mFormat = (uint32_t)(eImgFmt_UNKNOWN);
    uint64_t mUsage = 0;
    uint32_t mW = 0;   // Image-Width
    uint32_t mH = 0;   // Image-Height
    uint32_t mS0 = 0;  // Image-Stride0
    uint32_t mS1 = 0;  // Image-Stride1
    uint32_t mS2 = 0;  // Image-Stride2
    uint32_t mColorArrangement = 0;
  };

 public:
  class ChannelInfo {  // params varying with channel id
   public:
    ChannelInfo(uint32_t const& rChannelId,
                uint32_t const& rFeatInfo,
                uint32_t const& rAmount,
                uint32_t const& rLength)
        : mChannelId(rChannelId),
          mFeatureInfo(rFeatInfo),
          mAmount(rAmount),
          mLength(rLength) {}
    ChannelInfo() = default;
    ~ChannelInfo() = default;

   public:
    uint32_t mChannelId;
    uint32_t mFeatureInfo;
    uint32_t mAmount = 0;
    uint32_t mLength = 0;              // per-buffer-length
    StorageBuffer::FmtCfg mBufFmtCfg;  // if mLength is 0,
                                       // use mBufFmtCfg for allocating
   public:
    inline void toStr(std::string& str) const {
      char buf[128] = {0};
      U_if(0 > snprintf(buf, sizeof(buf),
               " ChanlId[%d]_FtInfo[%d]_Amount[%d]_Length[%d]_"
               "FmtCfg[Fx%x,Ux%" PRIx64 ",%dx%d,%d|%d|%d] ",
               mChannelId, mFeatureInfo, mAmount, mLength, mBufFmtCfg.mFormat,
               mBufFmtCfg.mUsage, mBufFmtCfg.mW, mBufFmtCfg.mH, mBufFmtCfg.mS0,
               mBufFmtCfg.mS1, mBufFmtCfg.mS2)) {
          MY_LOGW("snprintf failed");
      }
      str.append(buf);
    }
  };

 public:
  class SubStorage {
   public:
    intptr_t getAddr(uint32_t index) {
      intptr_t addr = 0x0;
      auto size = mvSub.size();
      if (size > index) {
        addr = (intptr_t)mvSub[index].second->getBufVA(0);
      } else {
        MY_LOGE("mvSub index out of range: index(%d) size(%zu)", index, size);
      }
      return addr;
    }
    int32_t getFd(uint32_t index) {
      int32_t fd = -1;
      auto size = mvSub.size();
      if (size > index) {
        fd = mvSub[index].second->getFD(0);
      } else {
        MY_LOGE("mvSub index out of range: index(%d) size(%zu)", index, size);
      }
      return fd;
    }
    int32_t getOffset(uint32_t index) {
      int32_t offset = 0;
      auto size = mvSub.size();
      if (size > index) {
        offset = mvSub[index].second->getBufOffsetInBytes(0);
      } else {
        MY_LOGE("mvSub index out of range: index(%d) size(%zu)", index, size);
      }
      return offset;
    }
    uint32_t getSize(void) { return mvSub.size(); }
    std::shared_ptr<CamImgBuf> getImgBuf(uint32_t index) {
      std::shared_ptr<CamImgBuf> imgBuf = nullptr;
      auto size = mvSub.size();
      if (size > index) {
        imgBuf = mvSub[index].second;
      } else {
        MY_LOGE("mvSub index out of range: index(%d) size(%zu)", index, size);
      }
      return imgBuf;
    }
    void push_back(std::shared_ptr<CamImgBuf> imgBuf) {
      mvSub.push_back({false, imgBuf});
    }

    inline jobid_t const& getStreamJobId(void)
        { return mJobId;}

    inline void setStreamJobId(jobid_t const& JobId) {
      mJobId = JobId;
    }
    inline uint32_t getBufStage(void) { return mBufStage;}

    inline void setBufStage(uint32_t const& stage) {
      mBufStage = stage;
    }

    inline bool getBufUsed(uint32_t const& index) {
      bool ret = false;
      auto size = mvSub.size();
      if (size > index)
        ret = mvSub[index].first;
      else
        MY_LOGE("mvSub index out of range: index(%d) size(%zu)", index, size);
      return ret;
    }

    inline void setBufUsed(uint32_t const& index, bool const& used) {
      auto size = mvSub.size();
      if (size > index)
        mvSub[index].first = used;
      else
        MY_LOGE("mvSub index out of range: index(%d) size(%zu)", index, size);
    }

   private:
    // first: enqueued or not, second: imgbuf
    std::vector<std::pair<bool, std::shared_ptr<CamImgBuf>>> mvSub;
    std::weak_ptr<StreamJob> mwpStreamJob;
    jobid_t mJobId = JOB_ID_UNDEF;
    uint32_t mBufStage = CAM_BUF_CAMCTRL;
  };

 public:
  class Subscriber {
   public:
    Subscriber(std::shared_ptr<StorageBuffer> const& rspStorageBuf,
               size_t const& rSizeOfType);
    Subscriber() = delete;
    virtual ~Subscriber();

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Function Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   public:
    inline bool ok(void) { return (mFirstAddr != 0x0); }
    inline intptr_t key(void) { return (mFirstAddr); }
    inline intptr_t getAddr(uint32_t index = 0) {
      if (index == 0) {
        return mFirstAddr;
      } else {
        return mSub->getAddr(index);
      }
    }
    inline int32_t getFd(uint32_t index = 0) {
      if (index == 0) {
        return mFirstFd;
      } else {
        return mSub->getFd(index);
      }
    }
    inline int32_t getOffset(uint32_t index = 0) {
      if (index == 0) {
        return mFirstOffset;
      } else {
        return mSub->getOffset(index);
      }
    }
    inline size_t getSize(void) { return mSizeOfBuf; }
    inline uint32_t getSubSize(void) { return mSub->getSize(); }
    inline std::shared_ptr<CamImgBuf> getImgBuf(uint32_t index) {
      return mSub->getImgBuf(index);
    }
    inline uint32_t getChannelId(uint32_t index) {
      return mspStorageBuf->getChannelId(index);
    }
    inline uint32_t getFeatureType(uint32_t index) {
      return mspStorageBuf->getFeatureType(index);
    }
    inline uint32_t getBufId(void) { return mBufId; }
    inline void push_back(std::shared_ptr<CamImgBuf> imgBuf) {
      mSub->push_back(imgBuf);
    }
    inline void timerOn(uint64_t const& rNum,
                        uint64_t const& rAttr,
                        uint64_t const& rInfo = 0) {
      U_if(mTimerEn) doTimerOn(rNum, rAttr, rInfo);
    }
    inline void timerOff(void) { U_if(mTimerEn) doTimerOff(); }
    inline bool hasTimerWithAttr(uint64_t const& rAttr) {
      std::lock_guard lock(mTimerMtx);
      U_if(mTimerEn && mspTimer) return mspTimer->hasAttribute(rAttr);
      return false;
    }
    inline size_t getBufSize(uint32_t index) {
      auto imgBuf = getImgBuf(index);
      return imgBuf != nullptr ? imgBuf->getBufSizeInBytes(0) : 0;
    }

    inline void storeStreamJobId(jobid_t const& id) {
      std::lock_guard<std::mutex> _l(mSubStorageLock);
      mSub->setStreamJobId(id);
    }

    inline void updateBufState(uint32_t const& stage, uint32_t const& t,
          jobid_t const& id) {
      std::lock_guard<std::mutex> _l(mSubStorageLock);
      LL3("%s:[" JID_STR "]:%s", ENUM_BUF_STR[t],
          JID_NUM(id), ENUM_STATE_STR[stage]);
      mSub->setBufStage(stage);
    }

    inline bool getBufUsed(uint32_t const& index) {
      return mSub->getBufUsed(index);
    }

    inline void setBufUsed(uint32_t const& index, bool const& used) {
      mSub->setBufUsed(index, used);
    }

   public:
    friend class StorageBuffer::SubStorage;

   private:
    void setup(void);
    void doTimerOn(uint64_t const& rNum,
                   uint64_t const& rAttr,
                   uint64_t const& rInfo);
    void doTimerOff(void);

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Data Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   private:
    LogInfo mLog;
    uint32_t mBufId = CAM_BUF_NUM;
    intptr_t mFirstAddr = 0x0;  // as KEY
    int32_t mFirstFd = -1;
    int32_t mFirstOffset = 0;
    size_t mSizeOfBuf = 0;
    size_t mSizeOfType = 0;
    mutable std::mutex mSubStorageLock;
    std::shared_ptr<SubStorage> mSub = nullptr;
    std::shared_ptr<StorageBuffer> mspStorageBuf = nullptr;
    //
    bool mTimerEn = false;
    std::mutex mTimerMtx;
    std::shared_ptr<ExeTimer> mspTimer = nullptr;
  };

 public:
  enum STATE : uint32_t {  // the state of StorageBuffer
    STATE_INVAILD = 0,     // before create and after destroy
    STATE_ACTIVE,          // after create and before destroy
    STATE_INACTIVE         // destory is running and waiting for recycle done
  };

 public:
  friend class StorageBuffer::Subscriber;

 public:
  StorageBuffer(LogInfo const& rLog,
                uint32_t const& rBufId,
                uint32_t const& rSecType,
                uint32_t const& rChunkSize = 1,
                uint32_t const& rHeapSize = 1,
                camcoordinator::ExposureBufferType const& rExpBufType =
                  camcoordinator::ExposureBufferType::NOT_SETTING);
  StorageBuffer() = delete;
  virtual ~StorageBuffer();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  // void setCreationThread(std::shared_ptr<AlterableThread> const&
  // rspCreationThread);
  int32_t create(
      int32_t const& amount,
      std::shared_ptr<AlterableThread> const& rspCreationThread = nullptr);
  int32_t destroy(void);
  inline int32_t amount(void) { return (mAmount); }
  inline int32_t typeSize(void) { return (mSizeOfType); }
  inline std::shared_ptr<StorageBuffer::Subscriber> subscribe(void) {
    return std::make_shared<StorageBuffer::Subscriber>(StorageBuffer::getPtr(),
                                                       mSizeOfType);
  }
  inline size_t getUsedSize(void) {
    std::lock_guard<std::mutex> _l(mStorageBufLock);
    return mvUsedBuf.size();
  }
  inline size_t getFreeSize(void) {
    std::lock_guard<std::mutex> _l(mStorageBufLock);
    return mvFreeBuf.size();
  }
  virtual uint32_t getChannelId(uint32_t index __attribute__((unused))) {
    return 0;
  }
  virtual uint32_t getFeatureType(uint32_t index __attribute__((unused))) {
    return 0;
  }
  void dumpUsedBufInfo(uint32_t const& t);

 protected:
  bool execution(void) override;  // AlterableThread::Execution

 protected:
  virtual void configure(void) = 0;

 protected:
  inline std::shared_ptr<StorageBuffer> getPtr(void) {
    return std::static_pointer_cast<StorageBuffer>(shared_from_this());
  }
  bool acquireBuf(std::shared_ptr<SubStorage>& sub);
  bool releaseBuf(intptr_t const& key);

 private:
  void handleBuild(void);
  virtual void build(void);
  bool waitForAvailable(void);
  bool waitForRecycling(void);
  bool waiting(char const* caller,
               uint32_t enTimerCnt,    // enable timer as (Cnt*kWaitInv), 0:off
               uint32_t genTimeoutMs,  // enable a general timeout in ms, 0:off
               std::function<bool(void)> predication);
  bool setupTimeout(char const* caller);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  std::shared_ptr<ExeMonitor> mspMonitor = nullptr;

 protected:
  LogInfo mLog;
  uint32_t mBufId = CAM_BUF_NUM;
  uint32_t mSecType = (uint32_t)(SecType::mem_normal);
  int32_t mSizeOfType = 0;           // per-buffer-length
  StorageBuffer::FmtCfg mCfgOfType;  // if mSizeOfType is 0, use for allocating

 protected:
  int32_t mAmount = 0;
  mutable std::mutex mStorageBufLock;
  std::condition_variable mStorageCond;
  //
  std::vector<std::shared_ptr<SubStorage>> mvFreeBuf;

 private:
  uint32_t const kWaitInv = 10;            // in ms
  uint32_t const kWaitTimeoutCnt = 60000;  // kWaitTimeoutCnt * kWaitInv = 10min
  mutable std::mutex mDestroyLock;
  mutable std::mutex mStateLock;
  uint32_t mState = (uint32_t)(StorageBuffer::STATE_INVAILD);
  //
  std::map<intptr_t, std::shared_ptr<SubStorage>> mvUsedBuf;
  //
  mutable std::mutex mAcquiringLock;
  mutable std::mutex mReleasingLock;
  std::shared_ptr<AlterableThread> mspCreationThread = nullptr;
  uint32_t mChunkSize = 1;
  uint32_t mHeapSize = 1;
  std::atomic<bool> mIsBuilt = false;
  camcoordinator::ExposureBufferType mExpBufType =
    camcoordinator::ExposureBufferType::NOT_SETTING;
  //
  uint32_t mTaskType;
  std::shared_ptr<CTM::TaskQueue> mpCtmQueue;
};

/******************************************************************************
 *
 ******************************************************************************/
template <class Buf_T>
class StorageBufferT : public virtual StorageBuffer {
 public:
  StorageBufferT(LogInfo const& rLog,
                 uint32_t const& rBufId,
                 uint32_t const& rSecType)
      : StorageBuffer(rLog, rBufId, rSecType) {}
  StorageBufferT() = delete;
  virtual ~StorageBufferT() = default;  // ~StorageBuffer() call destroy()

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  void configure(void) override {
    StorageBuffer::mSizeOfType = sizeof(Buf_T);
    LL_0(StorageBuffer::mLog.Lv, StorageBuffer::mLog.Id,
         "[CamBuf] mSizeOfType(%d) sizeof(Buf_T)[%zu]", mSizeOfType,
         sizeof(Buf_T));
  };
};

/******************************************************************************
 *
 ******************************************************************************/
class StorageBuffer_Unity : public virtual StorageBuffer {
 public:
  StorageBuffer_Unity(LogInfo const& rLog,
                      uint32_t const& rBufId,
                      uint32_t const& rSecType,
                      uint32_t const& rUnitSize,
                      uint32_t const& rChanlId,
                      uint32_t const& rFeatInfo)
      : StorageBuffer(rLog, rBufId, rSecType),
        mUnitSize(rUnitSize),
        mChannelId(rChanlId),
        mFeatureInfo(rFeatInfo) {}
  StorageBuffer_Unity() = delete;
  virtual ~StorageBuffer_Unity() = default;  // ~StorageBuffer() call destroy()

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  uint32_t getChannelId(uint32_t index) override {
    if (index >= 1)
      LL0("get invalid index %d", index);
    return mChannelId;
  }
  uint32_t getFeatureType(uint32_t index) override {
    if (index >= 1)
      LL0("get invalid index %d", index);
    return mFeatureInfo;
  }

 protected:
  void configure(void) override {
    StorageBuffer::mSizeOfType = mUnitSize;
    LL_0(StorageBuffer::mLog.Lv, StorageBuffer::mLog.Id,
         "[CamBuf] mSizeOfType(%d) mUnitSize(%d)", mSizeOfType, mUnitSize);
  };

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  uint32_t mUnitSize = 0;
  uint32_t mChannelId;
  uint32_t mFeatureInfo;
};

/******************************************************************************
 *
 ******************************************************************************/
class StorageBuffer_Image : public virtual StorageBuffer {
 public:
  StorageBuffer_Image(LogInfo const& rLog,
                      uint32_t const& rBufId,
                      uint32_t const& rSecType,
                      StorageBuffer::FmtCfg const& rFmtCfg,
                      uint32_t const& rChunkSize,
                      uint32_t const& rHeapSize,
                      camcoordinator::ExposureBufferType const& rExpBufType =
                        camcoordinator::ExposureBufferType::NOT_SETTING)
      : StorageBuffer(rLog, rBufId, rSecType, rChunkSize, rHeapSize,
                      rExpBufType),
        mFmtCfg(rFmtCfg) {}
  StorageBuffer_Image() = delete;
  virtual ~StorageBuffer_Image() = default;  // ~StorageBuffer() call destroy()

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  void configure(void) override {
    StorageBuffer::mSizeOfType = 0;
    StorageBuffer::mCfgOfType = mFmtCfg;
    LL_0(StorageBuffer::mLog.Lv, StorageBuffer::mLog.Id,
         "[CamBuf] mSizeOfType(%d) mCfgOfType(0x%x,%" PRIx64 ",%dx%d,%d|%d|%d)",
         mSizeOfType, mCfgOfType.mFormat, mCfgOfType.mUsage, mCfgOfType.mW,
         mCfgOfType.mH, mCfgOfType.mS0, mCfgOfType.mS1, mCfgOfType.mS2);
  };

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  StorageBuffer::FmtCfg mFmtCfg;
};

/******************************************************************************
 *
 ******************************************************************************/
class StorageBuffer_Mixture : public virtual StorageBuffer {
 public:
  StorageBuffer_Mixture(LogInfo const& rLog,
                        uint32_t const& rBufId,
                        uint32_t const& rSecType,
                        std::vector<StorageBuffer::ChannelInfo> const& rInfo)
      : StorageBuffer(rLog, rBufId, rSecType), mChannelInfo(rInfo) {}
  StorageBuffer_Mixture() = delete;
  virtual ~StorageBuffer_Mixture() = default;  // ~StorageBuffer() call destroy

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  uint32_t getChannelId(uint32_t index) override {
    if (index >= mChannelInfo.size())
      LL0("get invalid index %d", index);
    return (index < mChannelInfo.size()) ? mChannelInfo[index].mChannelId : 0;
  }
  uint32_t getFeatureType(uint32_t index) override {
    if (index >= mChannelInfo.size())
      LL0("get invalid index %d", index);
    return (index < mChannelInfo.size()) ? mChannelInfo[index].mFeatureInfo : 0;
  }

 protected:
  void configure(void) override {
    StorageBuffer::mSizeOfType = mChannelInfo[0].mLength;  // use first size
    LL_0(StorageBuffer::mLog.Lv, StorageBuffer::mLog.Id,
         "[CamBuf] mSizeOfType(%d) FirstChannelLength(%d)", mSizeOfType,
         mChannelInfo[0].mLength);
  };

 private:
  void build(void) override;
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  std::vector<StorageBuffer::ChannelInfo> mChannelInfo;
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class SubBufExport : public INddCloneListener{
 public:
  SubBufExport() = default;
  virtual ~SubBufExport() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  inline void note(LogInfo const& rLog, char const* name) {
    mLog = rLog;
    mName = name ? name : "";
  }
  inline size_t size(void) {
    std::lock_guard<std::mutex> _l(mStorageLock);
    return mvStorage.size();
  }
  inline bool empty(void) {
    std::lock_guard<std::mutex> _l(mStorageLock);
    return mvStorage.empty();
  }
  void enroll(jobid_t const& idx, uint32_t const& mBufId,
              std::shared_ptr<StorageBuffer::Subscriber> const& rspSubscriber);
  jobid_t remove(jobid_t const& idx = JOB_ID_UNDEF, bool const& isNdd = false);

  //
  inline size_t retrieverSize(void) {
    std::lock_guard<std::mutex> _l(mRetrieverLock);
    return mvRetriever.size();
  }
  inline bool retrieverEmpty(void) {
    std::lock_guard<std::mutex> _l(mRetrieverLock);
    return mvRetriever.empty();
  }
  void retrieverPushBack(jobid_t const& idx);
  jobid_t retrieverPopFront(void);
  size_t getRetrieverAddr(std::vector<intptr_t>& vAddr);
  //
  void removeWithRetriever(void);
  void clearAll(void);
  //
  void dump(void);

  // INddCloneListener
  void setNddJobId(jobid_t const& idx) {
    std::lock_guard<std::mutex> _l(mNddImgoLock);
    mNddImgoInfo.emplace(idx, 0);
  }
  void notifyNoUsedBuf(int32_t const frameNo) {
    std::lock_guard<std::mutex> _ln(mNddImgoLock);
    for (auto & [jobId, count] : mNddImgoInfo) {
      if (JOB2REQ(jobId) == frameNo) {
        auto it_s = mvStorage.find(jobId);
        if (it_s != mvStorage.end() && count != it_s->second->getSubSize()-1) {
          count++;
          return;
        }
        retrieverPushBack(jobId);
        remove(retrieverPopFront(), true);
        auto it = mNddImgoInfo.find(jobId);
        mNddImgoInfo.erase(it);
        return;
      }
    }
  }
  void notify(eModule module, NddData& data, void* buffer) override {
    std::lock_guard<std::mutex> _ln(mNddImgoLock);
    for (auto & [jobId, count] : mNddImgoInfo) {
      if (JOB2REQ(jobId) == data.frameNo) {
        auto it_s = mvStorage.find(jobId);
        if (it_s != mvStorage.end() && count != it_s->second->getSubSize()-1) {
          count++;
          return;
        }
        retrieverPushBack(jobId);
        remove(retrieverPopFront(), true);
        auto it = mNddImgoInfo.find(jobId);
        mNddImgoInfo.erase(it);
        return;
      }
    }
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  LogInfo mLog;
  std::string mName;
  //
  mutable std::mutex mStorageLock;
  mutable std::mutex mNddImgoLock;
  std::map<jobid_t, std::shared_ptr<StorageBuffer::Subscriber>> mvStorage;
  //
  mutable std::mutex mRetrieverLock;
  std::deque<jobid_t> mvRetriever;
  std::map<jobid_t, int32_t> mNddImgoInfo;
};

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_EQUIPUTILITY_STORAGEBUFFER_H_
