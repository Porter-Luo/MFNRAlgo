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

#ifndef HW_CAMSYS_CAM_CTRL_CAMFLOW_CAMOPERATION_H_
#define HW_CAMSYS_CAM_CTRL_CAMFLOW_CAMOPERATION_H_

#include <memory>

#include "../DataContext/ExecutionContext.h"
#include "../DataContext/StreamJob.h"
#include "../EquipUtility/EventLoop.h"
#include "../HandleModule/HandleAaa.h"
#include "../HandleModule/HandleIsp.h"
#include "../HandleModule/HandlePipeDrv.h"
#include "../HandleModule/HandleAiseg.h"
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
class JobOperation;
class SubOperation;
class CamOperation;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class JobOperation {
  friend class SubOperation;
  friend class CamOperation;

 public:
  class Cfg {
   public:
    explicit Cfg(QueType getAtQ, jobid_t iJobId = JOB_ID_UNDEF)
        : mGetAtQ(getAtQ), mPopToQ(QueType::Unknown), mJobId(iJobId) {}
    explicit Cfg(QueType getAtQ, QueType popToQ, jobid_t iJobId = JOB_ID_UNDEF)
        : mGetAtQ(getAtQ), mPopToQ(popToQ), mJobId(iJobId) {}
    Cfg() = default;
    virtual ~Cfg() = default;

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Data Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   public:
    QueType mGetAtQ = QueType::Unknown;
    QueType mPopToQ = QueType::Unknown;
    jobid_t mJobId = JOB_ID_UNDEF;
  };

 public:
  explicit JobOperation(std::shared_ptr<ExecutionContext>& spExeCtx) {
    mspExeCtx = spExeCtx;
    L_if(mspExeCtx) mLog = mspExeCtx->mLog;
    // SHOW_LOG_INFO;
    // LL("ExeCtx:%p", mspExeCtx.get());
  }
  JobOperation(std::shared_ptr<ExecutionContext>& spExeCtx,
               const JobOperation::Cfg cfg) {
    mspExeCtx = spExeCtx;
    L_if(mspExeCtx) mLog = mspExeCtx->mLog;
    mount(cfg);  // GotJob->lock();
    // LL("ExeCtx:%p", mspExeCtx.get());
  }
  JobOperation() = delete;
  virtual ~JobOperation() {
    if (mGotJob)
      mGotJob->unlock(); /* unlock Job while JobOp releasing */
                         /*LL("DTOR");*/
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  JobOperation API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  inline QueType type(void) { return mType; }
  inline SpJob& job(void) { return (mGotJob); }
  inline jobid_t jobID(void) {
    if (mGotJob)
      return mGotJob->id();
    return JOB_ID_UNDEF;
  }
  inline void set(std::shared_ptr<ExecutionContext> spExeCtx) {
    if (mspExeCtx.get() == nullptr)
      mspExeCtx = spExeCtx;
    LL3("ExeCtx:%p", mspExeCtx.get());
  }
  inline void revoke(void) {
    LL2("cancel/terminate" JID_STR, JID_NUM(jobID()));
    reset();
  }
  inline bool ready(void) {
    L_if(mGotJob &&
         mspExeCtx) return mGotJob->ready(mspExeCtx->mJobCondReadyToQueue);
    return false;
  }
  inline bool isReadyToInform(void) {
    L_if(mGotJob &&
         mspExeCtx) return mGotJob->ready(mspExeCtx->mJobCondReadyToInform);
    return false;
  }
  inline bool isFilterOn(void) {
    return (mLog.opt && (mLog.opt->StreamCtrl != CC_CMD_VAR_AVAILABLE_STREAMS));
  }
  void filter(void);
  bool isDrop() {
    return mDrop;
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  LogInfo mLog;
  std::shared_ptr<ExecutionContext> mspExeCtx;
  //
  JobOperation::Cfg mCfg;
  //
  mutable std::mutex mGotLock;
  SpJob mGotJob;
  //
  QueType mType = QueType::Unknown;
  bool mDrop = false;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  bool remount(const JobOperation::Cfg cfg);

 private:
  inline void reset(void) {
    if (mGotJob)
      mGotJob->unlock();
    mGotJob.reset();
  }
  bool mount(const JobOperation::Cfg cfg);
};

/******************************************************************************
 *
 ******************************************************************************/
class SubOperation {
  friend class CamOperation;

 public:
  enum ID {
    ID_UNKNOWN = 0,
    //
    ID_COMMON,
    ID_ISP,
    ID_AAA,
    //
    ID_MAX
  };

 public:
  SubOperation(SubOperation::ID id, JobOperation& jobOp)
      : mID(id), mJobOp(jobOp) {
    mspExeCtx.reset();
    mspExeCtx = mJobOp.mspExeCtx;
    L_if(mspExeCtx) mLog = mspExeCtx->mLog;
    // SHOW_LOG_INFO;
    // LL1("(JO:%p) ExeCtx:%p", spJobOp.get(), mspExeCtx.get());
  }
  SubOperation() = delete;
  virtual ~SubOperation() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  SubOperation API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  SubOperation::ID id(void) const { return mID; }
  void reset(void) {  mJobOp.reset(); }
  bool remount(JobOperation::Cfg cfg) {
    return mJobOp.remount(cfg);
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  SubOperation::ID mID = SubOperation::ID_UNKNOWN;
  LogInfo mLog;
  std::shared_ptr<ExecutionContext> mspExeCtx;
  JobOperation& mJobOp;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};

/******************************************************************************
 *
 ******************************************************************************/
class SubOperation_Common : public virtual SubOperation {
 public:
  explicit SubOperation_Common(JobOperation& jobOp)
      : SubOperation(SubOperation::ID_COMMON, jobOp) {
    LL3("mEC:%p rJop:%p", mspExeCtx.get(), &jobOp);
  }
  SubOperation_Common() = delete;
  virtual ~SubOperation_Common() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  SubOperation_Common API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void updateFrameResult(void);
  void askNextRequest(void);
  void acquireBufInfo(void);
  void informBufResult(void);
  void tryInformJobReady(void);
  bool doEnQ(void);
  void doDeQ(const PipeJob_T& pipeJob);

 private:
  void getP1CropSetting(PipeJobData_T& rData);
  void validateExpFusNum(const SpJob& spJob);
  pipemgr::isp7::FrameSyncSwitch getFrameSyncSwitchType(
      const SpJob& spJob, const std::shared_ptr<CamCtrlJob>& spCtrlJob);
};

/******************************************************************************
 *
 ******************************************************************************/
class SubOperation_Isp : public virtual SubOperation {
 public:
  explicit SubOperation_Isp(JobOperation& jobOp)
      : SubOperation(SubOperation::ID_ISP, jobOp) {
    LL3("mEC:%p rJop:%p", mspExeCtx.get(), &jobOp);
  }
  SubOperation_Isp() = delete;
  virtual ~SubOperation_Isp() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  SubOperation_Isp API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  // protected:
  std::shared_ptr<HandleIsp_T> mspHandleIsp = nullptr;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void setHandleIsp(std::shared_ptr<HandleIsp_T> const& rspHandleIsp) {
    mspHandleIsp = rspHandleIsp;
  }
  //
  void createInitTuning(void) {
    if (mspHandleIsp)
      return mspHandleIsp->createInitTuning();
  }
  //
  void getTuning(void);
  void getTuningResult(void);
  void reConfig(void);
  void generateColorSpace(SpJob& spJob, mtk::isphal::IspTuningBufferP1& data);
  void generateImgoOutImage(SpJob& spJob, mtk::isphal::IspTuningBufferP1& data);
};

/******************************************************************************
 *
 ******************************************************************************/
class SubOperation_Aaa : public virtual SubOperation {
 public:
  explicit SubOperation_Aaa(JobOperation& jobOp)
      : SubOperation(SubOperation::ID_AAA, jobOp) {
    LL3("mEC:%p rJop:%p", mspExeCtx.get(), &jobOp);
  }
  SubOperation_Aaa() = delete;
  virtual ~SubOperation_Aaa() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  SubOperation_Aaa API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  // protected:
  std::shared_ptr<HandleAaa_T> mspHandleAaa = nullptr;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void setHandleAaa(std::shared_ptr<HandleAaa_T> const& rspHandleAaa) {
    mspHandleAaa = rspHandleAaa;
  }
  //
  void notifyStartOfFrame(void);
  //
  void setControl(void);
  void getSetting(void);
  void getSettingResult(void);
  //
  void passSttBuffer(void);
  void recycleSttBuffer(void);
  //
  void setNotifyDone(void);
  //
  bool available(void);
};

/******************************************************************************
 *
 ******************************************************************************/
class SubOperation_Aiseg : public virtual SubOperation {
 public:
  explicit SubOperation_Aiseg(JobOperation& jobOp)
      : SubOperation(SubOperation::ID_ISP, jobOp) {
    LL3("mEC:%p rJop:%p", mspExeCtx.get(), &jobOp);
  }
  SubOperation_Aiseg() = delete;
  virtual ~SubOperation_Aiseg() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  SubOperation_Aiseg API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  // protected:
  std::shared_ptr<HandleAiseg_T> mspHandleAiseg = nullptr;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void setHandleAiseg(std::shared_ptr<HandleAiseg_T> const& rspHandleAiseg) {
    mspHandleAiseg = rspHandleAiseg;
  }
  //
  void passAi3aoBuffer(void);
  void queryAi3aoCrop(void);
  void reConfig(void);
};

/******************************************************************************
 *
 ******************************************************************************/
class CamOperation {
 public:
  enum ID {
    ID_UNKNOWN = 0,
    //
    ID_SIMPLE,
    ID_TRIVIAL,
    ID_OFFLINE,
    ID_NORMAL,
    //
    ID_MAX
  };

 public:
  CamOperation(CamOperation::ID id, std::shared_ptr<ExecutionContext> spExeCtx)
      : mID(id), mspExeCtx(spExeCtx) {
    L_if(mspExeCtx) {
      mLog = mspExeCtx->mLog;
    }
    // SHOW_LOG_INFO;
    LL_AS((!mspExeCtx || mLog.Lv > LOG_LV2), mLog.Id,
          "rEC:%p mEC:%p ID:%d JobOp(%p) SubOpCommon(%p)", spExeCtx.get(),
          mspExeCtx.get(), mID, &mJobOp, &mSubOpCommon);
  }
  CamOperation(CamOperation::ID id,
               std::shared_ptr<ExecutionContext> spExeCtx,
               const JobOperation::Cfg cfg)
      : mID(id), mspExeCtx(spExeCtx), mJobOp(mspExeCtx, cfg) {
    // LL("(EC:%p) ExeCtx:%p ID:%d", spExeCtx.get(), mspExeCtx.get(), mID);
    L_if(mspExeCtx) {
      mLog = mspExeCtx->mLog;
    }
    // SHOW_LOG_INFO;
    LL_AS((!mspExeCtx || mLog.Lv > LOG_LV2), mLog.Id,
          "rEC:%p mEC:%p ID:%d JobOp(%p) SubOpCommon(%p)", spExeCtx.get(),
          mspExeCtx.get(), mID, &mJobOp, &mSubOpCommon);
  }
  CamOperation() = delete;
  virtual ~CamOperation() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  CamOperation API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  CamOperation::ID id(void) const { return mID; }
  void reset(void) { return mJobOp.reset(); }
  bool remount(JobOperation::Cfg cfg) {
    return mJobOp.remount(cfg);
  }

  //
  virtual void onEnQ(void);
  virtual bool onDeQ(const PipeJob_T& pipeJob);
  virtual void onPostResult(void) {}
  virtual void onDirectlyProcess(void) {}
  virtual void onHandlePostResult(void) {}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  virtual void inDeQ(void) {}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  CamOperation::ID mID = CamOperation::ID_UNKNOWN;
  LogInfo mLog;
  std::shared_ptr<ExecutionContext> mspExeCtx;

 public:
  JobOperation mJobOp{mspExeCtx};
  SubOperation_Common mSubOpCommon{mJobOp};
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};

/******************************************************************************
 *
 ******************************************************************************/
class CamOperation_Simple : public virtual CamOperation {
 public:
  explicit CamOperation_Simple(std::shared_ptr<ExecutionContext> spExeCtx)
      : CamOperation(CamOperation::ID_SIMPLE, spExeCtx) {
    LL3("rEC:%p mEC:%p ID:%d", spExeCtx.get(), mspExeCtx.get(), mID);
  }
  CamOperation_Simple(std::shared_ptr<ExecutionContext> spExeCtx,
                      const JobOperation::Cfg cfg)
      : CamOperation(CamOperation::ID_SIMPLE, spExeCtx, cfg) {
    LL3("rEC:%p mEC:%p ID:%d", spExeCtx.get(), mspExeCtx.get(), mID);
  }
  CamOperation_Simple(const CamOperation_Simple& other)
      : CamOperation_Simple(other.mspExeCtx) {}
  CamOperation_Simple(const CamOperation_Simple& other,
                      const JobOperation::Cfg cfg)
      : CamOperation_Simple(other.mspExeCtx, cfg) {}
  CamOperation_Simple() = delete;
  virtual ~CamOperation_Simple() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  CamOperation API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  void onPostResult(void) override;
  void onDirectlyProcess(void) override;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  CamOperation_Simple API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  void onFrameStart(void);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  void askRequest(void);
};

/******************************************************************************
 *
 ******************************************************************************/
class CamOperation_Trivial : public virtual CamOperation_Simple {
 public:
  explicit CamOperation_Trivial(
      std::shared_ptr<ExecutionContext> spExeCtx,
      std::shared_ptr<HandleAaa_T> const& rspHandleAaa)
      : CamOperation(CamOperation::ID_TRIVIAL, spExeCtx),
        CamOperation_Simple(spExeCtx) {
    LL3("rEC:%p mEC:%p ID:%d", spExeCtx.get(), mspExeCtx.get(), mID);
    mSubOpAaa.setHandleAaa(rspHandleAaa);
  }
  CamOperation_Trivial(std::shared_ptr<ExecutionContext> spExeCtx,
                       std::shared_ptr<HandleAaa_T> const& rspHandleAaa,
                       const JobOperation::Cfg cfg)
      : CamOperation(CamOperation::ID_TRIVIAL, spExeCtx, cfg),
        CamOperation_Simple(spExeCtx) {
    LL3("rEC:%p mEC:%p ID:%d", spExeCtx.get(), mspExeCtx.get(), mID);
    mSubOpAaa.setHandleAaa(rspHandleAaa);
  }
  CamOperation_Trivial(const CamOperation_Trivial& other)
      : CamOperation_Trivial(other.mspExeCtx, other.mSubOpAaa.mspHandleAaa) {
  }
  CamOperation_Trivial(const CamOperation_Trivial& other,
                       const JobOperation::Cfg cfg)
      : CamOperation_Trivial(other.mspExeCtx,
                             other.mSubOpAaa.mspHandleAaa,
                             cfg) {}
  CamOperation_Trivial() = delete;
  virtual ~CamOperation_Trivial() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  CamOperation API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  void onEnQ(void) override;  // reuse CamOperation.onEnQ()
  void onPostResult(void) override;
  void onDirectlyProcess(void) override;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  CamOperation_Trivial API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  SubOperation_Aaa mSubOpAaa{mJobOp};

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};

/******************************************************************************
 *
 ******************************************************************************/
class CamOperation_Offline : public virtual CamOperation {
 public:
  explicit CamOperation_Offline(
      std::shared_ptr<ExecutionContext> spExeCtx,
      std::shared_ptr<HandleIsp_T> const& rspHandleIsp)
      : CamOperation(CamOperation::ID_OFFLINE, spExeCtx) {
    LL3("rEC:%p mEC:%p ID:%d", spExeCtx.get(), mspExeCtx.get(), mID);
    mSubOpIsp.setHandleIsp(rspHandleIsp);
  }
  CamOperation_Offline(std::shared_ptr<ExecutionContext> spExeCtx,
                       std::shared_ptr<HandleIsp_T> const& rspHandleIsp,
                       const JobOperation::Cfg cfg)
      : CamOperation(CamOperation::ID_OFFLINE, spExeCtx, cfg) {
    LL3("rEC:%p mEC:%p ID:%d", spExeCtx.get(), mspExeCtx.get(), mID);
    mSubOpIsp.setHandleIsp(rspHandleIsp);
  }
  CamOperation_Offline(const CamOperation_Offline& other)
      : CamOperation_Offline(other.mspExeCtx, other.mSubOpIsp.mspHandleIsp) {
  }
  CamOperation_Offline(const CamOperation_Offline& other,
                       const JobOperation::Cfg cfg)
      : CamOperation_Offline(other.mspExeCtx,
                             other.mSubOpIsp.mspHandleIsp,
                             cfg) {}
  CamOperation_Offline() = delete;
  virtual ~CamOperation_Offline() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  CamOperation API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  void onDirectlyProcess(void) override;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  CamOperation_Offline API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  SubOperation_Isp mSubOpIsp{mJobOp};

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};

/******************************************************************************
 *
 ******************************************************************************/
class CamOperation_Normal : public virtual CamOperation {
 public:
  CamOperation_Normal(std::shared_ptr<ExecutionContext> spExeCtx,
                      std::shared_ptr<HandleIsp_T> const& rspHandleIsp,
                      std::shared_ptr<HandleAaa_T> const& rspHandleAaa,
                      std::shared_ptr<HandleAiseg_T> const& rspHandleAiseg)
      : CamOperation(CamOperation::ID_NORMAL, spExeCtx) {
    LL3("rEC:%p mEC:%p ID:%d", spExeCtx.get(), mspExeCtx.get(), mID);
    mSubOpIsp.setHandleIsp(rspHandleIsp);
    mSubOpAaa.setHandleAaa(rspHandleAaa);
    mSubOpAiseg.setHandleAiseg(rspHandleAiseg);
  }
  CamOperation_Normal(std::shared_ptr<ExecutionContext> spExeCtx,
                      std::shared_ptr<HandleIsp_T> const& rspHandleIsp,
                      std::shared_ptr<HandleAaa_T> const& rspHandleAaa,
                      std::shared_ptr<HandleAiseg_T> const& rspHandleAiseg,
                      const JobOperation::Cfg cfg)
      : CamOperation(CamOperation::ID_NORMAL, spExeCtx, cfg) {
    LL3("rEC:%p mEC:%p ID:%d", spExeCtx.get(), mspExeCtx.get(), mID);
    mSubOpIsp.setHandleIsp(rspHandleIsp);
    mSubOpAaa.setHandleAaa(rspHandleAaa);
    mSubOpAiseg.setHandleAiseg(rspHandleAiseg);
  }
  CamOperation_Normal(const CamOperation_Normal& other)
      : CamOperation_Normal(other.mspExeCtx,
                            other.mSubOpIsp.mspHandleIsp,
                            other.mSubOpAaa.mspHandleAaa,
                            other.mSubOpAiseg.mspHandleAiseg) {
    // LL3("(O EC:%p) ExeCtx:%p", other.mspExeCtx.get(),
    // mspExeCtx.get());
  }
  CamOperation_Normal(const CamOperation_Normal& other,
                      const JobOperation::Cfg cfg)
      : CamOperation_Normal(other.mspExeCtx,
                            other.mSubOpIsp.mspHandleIsp,
                            other.mSubOpAaa.mspHandleAaa,
                            other.mSubOpAiseg.mspHandleAiseg,
                            cfg) {
    // LL3("(O EC:%p) ExeCtx:%p", other.mspExeCtx.get(),
    // mspExeCtx.get());
  }
  CamOperation_Normal() = delete;
  virtual ~CamOperation_Normal() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  CamOperation API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  void onEnQ(void) override;  // override CamOperation.onEnQ()
  void onPostResult(void) override;
  void onDirectlyProcess(void) override;
  void onHandlePostResult(void) override;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  CamOperation_Normal API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  void onFrameStart(void);
  void onControlSet(void);
  void onSettingReady(void);
  void onSttReturn(void);
  void onPassiveReady(void);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  virtual void inDeQ(void);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  SubOperation_Isp mSubOpIsp{mJobOp};
  SubOperation_Aaa mSubOpAaa{mJobOp};
  SubOperation_Aiseg mSubOpAiseg{mJobOp};

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  void askRequest(void);
};

/******************************************************************************
 *
 ******************************************************************************/
template <class _CamOp_>
class ICamObjFactory {
 public:
  virtual ~ICamObjFactory() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  ICamObjFactory API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  virtual _CamOp_* create(void) = 0;
  virtual void destroy(_CamOp_* rPtr) = 0;
};

/******************************************************************************
 *
 ******************************************************************************/
template <class _CamOp_, class _CamOpImp_>
class CamObjImpFactory : public virtual ICamObjFactory<_CamOp_> {
 public:
  explicit CamObjImpFactory(const _CamOpImp_& CamOpImp) : mCamOpImp(CamOpImp) {}
  CamObjImpFactory() = delete;
  virtual ~CamObjImpFactory() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  ICamObjFactory API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  _CamOp_* create(void) override {
    return static_cast<_CamOp_*>(new _CamOpImp_(mCamOpImp));
  };
  void destroy(_CamOp_* pCamOp) override {
    if (pCamOp != nullptr)
      delete pCamOp;
    pCamOp = nullptr;
  };

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  CamObjImpFactory API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  _CamOpImp_& get(void) {
    std::lock_guard<std::mutex> _l(mLock);
    mCamOpImp.reset();
    return (mCamOpImp);
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  mutable std::mutex mLock;
  _CamOpImp_ mCamOpImp;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};

using CamOpFactory = ICamObjFactory<CamOperation>;

template <class _CamOpImp_>
using CamOpImpFactory = CamObjImpFactory<CamOperation, _CamOpImp_>;

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_CAMFLOW_CAMOPERATION_H_
