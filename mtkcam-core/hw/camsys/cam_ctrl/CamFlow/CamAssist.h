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

#ifndef HW_CAMSYS_CAM_CTRL_CAMFLOW_CAMASSIST_H_
#define HW_CAMSYS_CAM_CTRL_CAMFLOW_CAMASSIST_H_

#include <optional>
#include <future>
#include <algorithm>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "../CamFlow/CamOperation.h"
#include "../CamFlow/CamResponse.h"
#include "../DataContext/ExecutionContext.h"
#include "../DataContext/StreamJob.h"
#include "../Including/Unitization.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class CamAssist {
 public:
  explicit CamAssist(std::shared_ptr<ExecutionContext> rspExeCtx)
      : mspExeCtx(rspExeCtx) {
    L_if(mspExeCtx) mLog = mspExeCtx->mLog;
  }
  CamAssist() = default;
  virtual ~CamAssist() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  inline void config(std::shared_ptr<ExecutionContext> rspExeCtx) {
    mspExeCtx = rspExeCtx;
    L_if(mspExeCtx) mLog = mspExeCtx->mLog;
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  LogInfo mLog;
  std::shared_ptr<ExecutionContext> mspExeCtx;
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class CamAssist_Configurer : public CamAssist {
 public:
  explicit CamAssist_Configurer(std::shared_ptr<ExecutionContext> rspExeCtx)
      : CamAssist(rspExeCtx) {
    L_if(mspExeCtx) mLog = mspExeCtx->mLog;
  }
  CamAssist_Configurer() = default;
  virtual ~CamAssist_Configurer() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void operator()(void);
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class CamAssist_JobHelper : public CamAssist {
 public:
  explicit CamAssist_JobHelper(std::shared_ptr<ExecutionContext> rspExeCtx)
      : CamAssist(rspExeCtx) {
    L_if(mspExeCtx) mLog = mspExeCtx->mLog;
  }
  CamAssist_JobHelper() = default;
  virtual ~CamAssist_JobHelper() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  inline void configure(std::shared_ptr<ExecutionContext> rspExeCtx,
                        std::shared_ptr<JobNumMgr> rspNumMgr) {
    CamAssist::config(rspExeCtx);
    mspNumMgr = rspNumMgr;
    SHOW_LOG_INFO;
  }
  //
  jobid_t genPadJobId(int32_t manualPrefix = REQ_ID_UNDEF);
  void padJobCreate(SpJob& rSpJob, bool initial, jobid_t pendingJid,
      jobid_t jobId = JOB_ID_UNDEF, int32_t manualPrefix = REQ_ID_UNDEF);
  void padJobDestroy(SpJob& rSpJob);
  //
  bool reqJobReceiving(SpJob& rSpJob,
                       std::shared_ptr<ICamCtrlJobber>& spJobber,
                       int32_t manualPrefix = REQ_ID_UNDEF);
  bool reqJobReleasing(SpJob& rSpJob,
                       std::shared_ptr<ICamCtrlJobber>& spJobber);
  void jobStoreBufInit(SpJob& rSpJob);
  void jobStoreBufUninit(SpJob& rSpJob);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  std::shared_ptr<JobNumMgr> mspNumMgr;
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class CamAssist_BufMapper : public CamAssist {
 public:
  class Cfg {
   public:
    Cfg() = default;
    virtual ~Cfg() = default;

   public:
    int32_t mNodeID = CAM_PIPE_NODE_ID_UNDEF;   // pipemgr::NodeId
    int32_t mDmaID = CAM_PRIVATE_DMA_ID_UNDEF;  // camcoordinator::PrivateDma
    uint32_t mAttrib = (uint32_t)(BufAtt::Off);
    uint32_t mSecType = (uint32_t)(SecType::mem_normal);
    std::string mStrExport = "";
    // key:sensorMode value:std::vector<StorageBuffer::ChannelInfo>
    std::unordered_map<int32_t, std::vector<StorageBuffer::ChannelInfo>>
      mChannelInfoMap;
  };

 public:
  class Info {
   public:
    Info(uint32_t const& rFmt,
         uint32_t const& rDepth,
         uint32_t const& rStride,
         uint32_t const& rNodeId,
         uint32_t const& rChannelId,
         uint32_t const& rFeatInfo,
         uint32_t const& rOverrideSize,
         uint32_t const& rColorArrangement,
         MSize const& rSize)
        : mFormat(rFmt),
          mDepth(rDepth),
          mStride(rStride),
          mNodeId(rNodeId),
          mChannelId(rChannelId),
          mFeatureInfo(rFeatInfo),
          mOverrideSize(rOverrideSize),
          mColorArrangement(rColorArrangement),
          mSize(rSize) {}
    Info()
        : mFormat((uint32_t)(eImgFmt_UNKNOWN)),
          mDepth(0),
          mStride(0),
          mSize() {}
    virtual ~Info() = default;

   public:
    uint32_t mFormat = (uint32_t)(eImgFmt_UNKNOWN);
    uint32_t mDepth = 0;
    uint32_t mStride = 0;
    uint32_t mNodeId = 0;  // pipemgr::NodeId
    uint32_t mChannelId = 0;
    uint32_t mFeatureInfo = 0;
    uint32_t mOverrideSize = 0;  // size with header
    uint32_t mColorArrangement = 0;
    MSize mSize;

   public:
    inline void toStr(std::string& str) const {
      char buf[128] = {0};
      U_if(0 > snprintf(buf, sizeof(buf),
               " Fmt[x%X] Sz[%dx%d] Stride[%d] Depth[%d] NodeId[%d] "
               "ChanlId[%d] FtInfo[%d] OverrideSize[%d] ColorArrangement[%d]|",
               mFormat, mSize.w, mSize.h, mStride, mDepth, mNodeId, mChannelId,
               mFeatureInfo, mOverrideSize, mColorArrangement)) {
        MY_LOGW("snprintf failed");
      }
      str.append(buf);
    }
  };

 public:
  explicit CamAssist_BufMapper(std::shared_ptr<ExecutionContext> rspExeCtx)
      : CamAssist(rspExeCtx) {
    U_if(!mspExeCtx) return;
    mLog = mspExeCtx->mLog;
    mNeedCreationThread = ((NSCam::Utils::Properties::property_get_int32(
                               CC_CMD_STR_DISABLE_BUFFER_CREATION_THREAD,
                               CC_CMD_VAL_DISABLE_BUFFER_CREATION_THREAD))
                               ? false
                               : true);
    uint32_t uRsvNumFromCmd = NSCam::Utils::Properties::property_get_int32(
        CC_CMD_STR_RESERVED_BUFFER_CREATION_THREAD_NUM,
        CC_CMD_VAR_RESERVED_BUFFER_CREATION_THREAD_NUM);
    if (mNeedCreationThread && (uRsvNumFromCmd > 0) &&
        mspExeCtx->mInitWithParallel.load(std::memory_order_acquire)) {
      uint32_t reserve_num = std::min(uRsvNumFromCmd, (uint32_t)CAM_BUF_NUM);
      mvBufCreationThread.reserve(reserve_num);
      for (uint32_t i = 0; i < reserve_num; i++) {
        char name[32] = {0};
        U_if(0 > snprintf(name, sizeof(name), "CamCtrl_BufAt%02d", i)) {
          MY_LOGW("snprintf failed");
        }
        auto sp =
            std::make_shared<AlterableThread>(mLog, name, CAM_NV_BUF_CREATION);
        L_if(sp) mvBufCreationThread.emplace_back(std::move(sp));
      }
    }
  }
  CamAssist_BufMapper() = default;
  virtual ~CamAssist_BufMapper() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  inline void appendCreationThread(
      std::vector<std::weak_ptr<ProcedureThread>>& rTable) {  // append the data
    for (auto const& rSp : mvBufCreationThread)  // not clear the table first
      rTable.emplace_back(std::static_pointer_cast<ProcedureThread>(rSp));
  }

 public:
  void operator()(uint16_t);
  void applyConfiguration(uint16_t);

 private:
  void editConfiguration(void);
  void prepareConfiguration(void);
  void query(int32_t const& rID,
    std::unordered_map<int32_t, std::vector<CamAssist_BufMapper::Info>>& rInfo);
  //
  void dump(char const* str,
            uint32_t const& rType,
            CamAssist_BufMapper::Cfg const& rCfg);
  inline void dump(uint32_t const& rType,
                   CamAssist_BufMapper::Cfg const& rCfg) {
    dump("CAM_BUF", rType, rCfg);
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  std::vector<std::shared_ptr<AlterableThread>> mvBufCreationThread;

 private:
  bool mNeedCreationThread = true;
  std::array<Cfg, CAM_BUF_NUM> mvBufCfg;
  int32_t mDefBufDepth = NSCam::Utils::Properties::property_get_int32(
      CC_CMD_STR_CAM_BUF_DEF_DEPTH,
      CC_CMD_VAR_CAM_BUF_DEF_DEPTH);
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class CamAssist_Launcher : public CamAssist, public ProcedureThread {
 public:
  explicit CamAssist_Launcher(std::shared_ptr<ExecutionContext> rspExeCtx)
      : CamAssist(rspExeCtx),
        ProcedureThread(((mspExeCtx) ? (mspExeCtx->mLog) : (mLog)),
                        "CamCtrl_Launch") {
    L_if(mspExeCtx) {
      mLog = mspExeCtx->mLog;
      mSensorID = mspExeCtx->mSensorID;
    }
    reset();
  }
  CamAssist_Launcher() = default;
  virtual ~CamAssist_Launcher() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  inline void configure(std::shared_ptr<ExecutionContext> rspExeCtx) {
    CamAssist::config(rspExeCtx);
    L_if(mspExeCtx) {
      mLog = mspExeCtx->mLog;
      mSensorID = mspExeCtx->mSensorID;
    }
    reset();
    SHOW_LOG_INFO;
  }
  inline void reset(void) {
    std::lock_guard<std::mutex> _l(mLock);
    mbIsInParallel.store(false, std::memory_order_release);
    mbIsLaunched.store(false, std::memory_order_release);
    mspReqRegCfgCtrl.reset();
    mvParallelCreatingThread.clear();
    mspHandleIsp.reset();
    mspHandleAaa.reset();
    mspHandleAiseg.reset();
  }
  inline void setup(bool const& rbInParallel,
                    std::shared_ptr<ReqRegCfg> const& rspReqRegCfgCtrl,
                    std::vector<std::weak_ptr<ProcedureThread>> const*
                        pvParallelCreatingThread = nullptr) {
    std::lock_guard<std::mutex> _l(mLock);
    mbIsInParallel.store(rbInParallel, std::memory_order_release);
    mspReqRegCfgCtrl = rspReqRegCfgCtrl;
    if (pvParallelCreatingThread)
      mvParallelCreatingThread = *(pvParallelCreatingThread);
  }
  inline void setup(std::shared_ptr<HandleIsp_T>& rspIsp,
                    std::shared_ptr<HandleAaa_T> rspAaa,
                    std::shared_ptr<HandleAiseg_T> rspAiseg) {
    std::lock_guard<std::mutex> _l(mLock);
    mspHandleIsp = rspIsp;
    mspHandleAaa = rspAaa;
    mspHandleAiseg = rspAiseg;
  }
  inline bool isInParallel(void) {
    return mbIsInParallel.load(std::memory_order_acquire);
  }
  inline void trigger(void) {
    if (isInParallel()) {
      CAM_TRACE_F_BEGIN(LOG_LV1, "CamAssist_Launcher::trigger", mSensorID);
      start();  // call start() directly without enter() first
      CAM_TRACE_F_END();
    }  // else no-op
  }
  inline void terminate(void) {  // for Exception-Handling only
    if (isInParallel()) {
      CAM_TRACE_F_BEGIN(LOG_LV1, "CamAssist_Launcher::terminate", mSensorID);
      if (mFuture.valid()) {
        CAM_TRACE_F_BEGIN(LOG_LV1, "future get", mSensorID);
        mFuture.get();
        CAM_TRACE_F_END();
      } else {
        exit();  // launchEnd // call exit() directly without stop() first
      }
      U_if(!mbIsLaunched.load(std::memory_order_acquire)) {
        CAM_TRACE_F_BEGIN(LOG_LV1, "CamAssist_Launcher::launch", mSensorID);
        launch();
        CAM_TRACE_F_END();
      }
      launchExceptionRecovery();
      CAM_TRACE_F_END();
    }  // else no-op
  }
  inline void finish(void) {  // for normal-ending
    if (isInParallel()) {
      CAM_TRACE_F_BEGIN(LOG_LV1, "CamAssist_Launcher::finish", mSensorID);
      if (mFuture.valid()) {
        CAM_TRACE_F_BEGIN(LOG_LV1, "future get", mSensorID);
        mFuture.get();
        CAM_TRACE_F_END();
      } else {
        exit();  // launchEnd // call exit() directly without stop() first
      }
      U_if(!mbIsLaunched.load(std::memory_order_acquire)) {
        CAM_TRACE_F_BEGIN(LOG_LV1, "CamAssist_Launcher::launch", mSensorID);
        launch();
        CAM_TRACE_F_END();
      }
      CAM_TRACE_F_END();
    } else {
      CAM_TRACE_F_BEGIN(LOG_LV1, "CamAssist_Launcher::launch", mSensorID);
      launch();
      CAM_TRACE_F_END();
    }
  }
  void setupPromise() {
    mFuture = mOptPromise.emplace().get_future();
  }

 protected:
  bool execution(void) override;  // ProcedureThread

 private:
  void launch(void);
  void launchExceptionRecovery(void);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  LogInfo mLog;  // for log macro, not use CamAssist::mLog/ProcedureThread::mLog
  int32_t mSensorID = -1;
  mutable std::mutex mLock;
  std::atomic<bool> mbIsInParallel = false;
  std::atomic<bool> mbIsLaunched = false;
  std::shared_ptr<ReqRegCfg> mspReqRegCfgCtrl = nullptr;
  std::vector<std::weak_ptr<ProcedureThread>> mvParallelCreatingThread;
  std::shared_ptr<HandleIsp_T> mspHandleIsp = nullptr;
  std::shared_ptr<HandleAaa_T> mspHandleAaa = nullptr;
  std::shared_ptr<HandleAiseg_T> mspHandleAiseg = nullptr;
  std::optional<std::promise<void>> mOptPromise;
  std::future<void> mFuture;
};

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_CAMFLOW_CAMASSIST_H_
