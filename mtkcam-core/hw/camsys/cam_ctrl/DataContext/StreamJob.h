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

#ifndef HW_CAMSYS_CAM_CTRL_DATACONTEXT_STREAMJOB_H_
#define HW_CAMSYS_CAM_CTRL_DATACONTEXT_STREAMJOB_H_

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
#include <utility>

#include "../EquipUtility/StorageBuffer.h"
#include "../HandleModule/HandlePipeDrv.h"
#include "../Including/Unitization.h"

using NSCam::v3::pipeline::NSP1Node::NDDUtil;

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
enum class CamJobDumpOption : uint32_t {
  info_ready_state = (1 << 0),
  ctrl_info_set = (1 << 1),
  pipe_node_data = (1 << 2),
  drv_duration = (1 << 3),
  private_node_data = (1 << 4),
  //...
  all = (0xFFFFFFFF)
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class StreamJob {
 public:
  template <typename T>
  StreamJob(LogInfo const& rLog, std::in_place_type_t<T> t)
  : mLog(rLog), mPipeJob(t) {
    std::shared_ptr<StorageBuffer::Subscriber> spNull = nullptr;
    mvSubBuf.fill(spNull);
  }
  virtual ~StreamJob() { LL3("StreamJob-END " JID_STR, JID_NUM(id())); }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  LogInfo mLog;
  std::timed_mutex mLock;
  int32_t mTid = 0;
  const int32_t mLockTryTimeMs = 30;
  //
  std::shared_ptr<ICamCtrlJobber> mspJobber;
  std::shared_ptr<CamCtrlJob> mspCtrlJob;     // assigned by acquireJobLock()
  std::unique_ptr<mtk_hal3a_metaset> mupPadMetaSet = nullptr;  // for pad-job
  bool mbTrivialAaaSetting = false;
  bool mbHintOnReady = true;  // default must be true, might be updated by hint
  //
  jobid_t mJobId = JOB_ID_UNDEF;
  int32_t mFrmId = REQ_ID_UNDEF;
  //
  std::vector<jobid_t> mFrameNumSet;
  //
  std::atomic<bool> mbReceiveDone = false;
  std::atomic<bool> mbBufInfoReady = false;
  std::atomic<bool> mbTuningReady = false;
  std::atomic<bool> mbSettingReady = false;
  std::atomic<bool> mbBufResultDone = false;
  std::atomic<bool> mbTuningResultDone = false;
  std::atomic<bool> mbSettingResultDone = false;
  std::atomic<bool> mbSettingNotifyDone = false;
  std::atomic<bool> mbMeta1Sent = false;
  //
  std::atomic<int32_t> meQueType = (int32_t)(QueType::Unknown);
  std::atomic<uint32_t> meReadoutState = (uint32_t)(CamBufOutState::undefined);
  std::atomic<uint32_t> mePassBufState = (uint32_t)(CamBufOutState::undefined);
  //
  bool mIs3aNeedPad = false;
  jobid_t mPadJobId = JOB_ID_UNDEF;
  PipeDrvJob mPipeJob;
  //
  std::array<uint32_t, CAM_BUF_NUM> mvJobBufAtt;  // uint32_t for BufAtt
  std::array<std::shared_ptr<StorageBuffer::Subscriber>, CAM_BUF_NUM> mvSubBuf;
  std::mutex mBufMtx;
  //
  struct timeval mTvEnQ = {0, 0};
  struct timeval mTvDeQ = {0, 0};
  //
  MRect mAi3aoCrop;
  uint64_t m3aFrmId = (uint64_t)(JOB_ID_UNDEF);
  //
  bool mbVhdrFusEnable = true;
  bool mbDolFusEnable = true;
  //
  std::unordered_map<mtk::isphal::kISPStatus, uint32_t> mIspStatus;
  ///
  bool mDirectEnQ = false;
  bool mbEarlyDispatch = false;
  //
  bool mbUseInitSetting = false;
  bool mbRawSwitchLastDeq = false;
  // true: prolong, false: disable
  std::optional<bool> mopProlongFrameLength = std::nullopt;
  //
  int32_t mPreDummyCount = 0;
  // true: prolong, false: no action
  bool mbPreDummyProlongFrameLength = false;
  jobid_t mPreDummySettingId = JOB_ID_UNDEF;
  //
  bool mbNeedVhdrTimestamp = false;
  //
  std::vector<mtk_hal3a_setting> mvpSetting;
  //
  std::optional<uint16_t> mopSensorMode = std::nullopt;
  bool mbSensorModeChanged = false;
  int32_t mDebounceCnt = 0;
  std::shared_ptr<SubBufExport> spExp;


  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  inline jobid_t id(void) const {
    return mJobId;
  }  // valid after mspCtrlJob assigned
  inline bool ready(uint32_t condition) const {
    if (condition == (uint32_t)(JobReadyCondition::Non)) {
      LL3("res=1 condition[0x%x]", condition);
      return true;
    }
    bool res = true;
    if (condition & (uint32_t)(JobReadyCondition::Buf))
      res &= mbBufInfoReady.load(std::memory_order_acquire);
    if (condition & (uint32_t)(JobReadyCondition::Isp))
      res &= mbTuningReady.load(std::memory_order_acquire);
    if (condition & (uint32_t)(JobReadyCondition::Aaa))
      res &= mbSettingReady.load(std::memory_order_acquire);
    if (condition & (uint32_t)(JobReadyCondition::Aaa_Notify))
      res &= mbSettingNotifyDone.load(std::memory_order_acquire);
    LL3("res=%d condition[0x%x] Buf:%d Tuning:%d Setting:%d Notify:%d" JID_STR,
        res, condition, mbBufInfoReady.load(std::memory_order_acquire),
        mbTuningReady.load(std::memory_order_acquire),
        mbSettingReady.load(std::memory_order_acquire),
        mbSettingNotifyDone.load(std::memory_order_acquire), JID_NUM(id()));
    return res;
  }
  inline void lock(void) {
    int32_t try_cnt = 0;
    while (false ==
           mLock.try_lock_for(std::chrono::milliseconds(mLockTryTimeMs))) {
      try_cnt++;
      LL0("[JobTryLock] LastLocker-Tid(%d)-Try(%d*%dms)" JID_STR, mTid, try_cnt,
          mLockTryTimeMs, JID_NUM(id()));
    }
    LL_AS(try_cnt > 0, mLog.Id, "[JobTryLock] Done-Try(%d*%dms)" JID_STR,
          try_cnt, mLockTryTimeMs, JID_NUM(id()));
    mTid = (int32_t)(gettid());  // [TODO] consideration in user-load
  }
  inline void unlock(void) {
    mTid = 0;  // reset Tid
    mLock.unlock();
  }
  inline bool isHeld(const char* caller = nullptr) {
    int32_t cTid = (int32_t)(gettid());  // while BUILD_USR
    LL3("[%s] HeldTid(%d) ThisTid(%d)" JID_STR, caller, mTid, cTid,
        JID_NUM(id()));
    LL_AS((mTid != cTid), mLog.Id,
          "[X-Lock] [%s] HeldTid(%d) ThisTid(%d)" JID_STR, caller, mTid, cTid,
          JID_NUM(id()));
    return (mTid == cTid);
  }
  inline void setBufInfoReady(bool const& ready) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(RET_VOID);
    mbBufInfoReady.store(ready, std::memory_order_release);
    LL3("ready(%d)" JID_STR, ready, JID_NUM(id()));
  }
  inline void setTuningReady(bool const& ready) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(RET_VOID);
    mbTuningReady.store(ready, std::memory_order_release);
    LL3("ready(%d)" JID_STR, ready, JID_NUM(id()));
  }
  inline void setSettingReady(bool const& ready) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(RET_VOID);
    mbSettingReady.store(ready, std::memory_order_release);
    LL3("ready(%d)" JID_STR, ready, JID_NUM(id()));
  }
  inline bool getBufInfoReady(void) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(false);
    return mbBufInfoReady.load(std::memory_order_acquire);
  }
  inline bool getTuningReady(void) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(false);
    return mbTuningReady.load(std::memory_order_acquire);
  }
  inline bool getSettingReady(void) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(false);
    return mbSettingReady.load(std::memory_order_acquire);
  }
  //
  inline void setReceiveDone(bool const& done) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(RET_VOID);
    mbReceiveDone.store(done, std::memory_order_release);
  }
  inline bool getReceiveDone(void) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(false);
    return mbReceiveDone.load(std::memory_order_acquire);
  }
  //
  inline void setSettingNotifyDone(bool const& done) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(RET_VOID);
    mbSettingNotifyDone.store(done, std::memory_order_release);
    LL3("done(%d)" JID_STR, done, JID_NUM(id()));
  }
  inline bool getSettingNotifyDone(void) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(false);
    return mbSettingNotifyDone.load(std::memory_order_acquire);
  }
  //
  inline void setTuningResultDone(bool const& done) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(RET_VOID);
    mbTuningResultDone.store(done, std::memory_order_release);
    LL3("done(%d)" JID_STR, done, JID_NUM(id()));
  }
  inline bool getTuningResultDone(void) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(false);
    return mbTuningResultDone.load(std::memory_order_acquire);
  }
  inline void setSettingResultDone(bool const& done) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(RET_VOID);
    mbSettingResultDone.store(done, std::memory_order_release);
    LL3("done(%d)" JID_STR, done, JID_NUM(id()));
  }
  inline bool getSettingResultDone(void) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(false);
    return mbSettingResultDone.load(std::memory_order_acquire);
  }
  inline void setBufResultDone(bool const& done) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(RET_VOID);
    mbBufResultDone.store(done, std::memory_order_release);
    LL3("done(%d)" JID_STR, done, JID_NUM(id()));
  }
  inline bool getBufResultDone(void) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(false);
    return mbBufResultDone.load(std::memory_order_acquire);
  }
  //
  inline void setQueType(int32_t const& type) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(RET_VOID);
    meQueType.store(type, std::memory_order_release);
  }
  inline int32_t getQueType(void) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__))
        FTL_RET((int32_t)(QueType::Unknown));
    return meQueType.load(std::memory_order_acquire);
  }
  //
  inline void setReadoutState(uint32_t const& state) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(RET_VOID);
    meReadoutState.store(state, std::memory_order_release);
  }
  inline uint32_t getReadoutState(void) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__))
        FTL_RET((uint32_t)(CamBufOutState::find_fail));
    return meReadoutState.load(std::memory_order_acquire);
  }
  //
  inline void setPassBufState(uint32_t const& state) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__)) FTL_RET(RET_VOID);
    mePassBufState.store(state, std::memory_order_release);
  }
  inline uint32_t getPassBufState(void) {
    U_if(BUILD_DEV && !isHeld(__FUNCTION__))
        FTL_RET((uint32_t)(CamBufOutState::buf_field));
    return mePassBufState.load(std::memory_order_acquire);
  }
  //
  inline int32_t isBufOn(uint32_t const& type) {
    return (mvJobBufAtt[type] & (uint32_t)(BufAtt::On)) ? true : false;
  }
  inline int32_t isBufAttrib(uint32_t const& type, BufAtt const& attrib) {
    return (mvJobBufAtt[type] & (uint32_t)(attrib)) ? true : false;
  }
  //
  inline void updateControlResult(void) {
    if (mspCtrlJob) {
      PipeJobData_T& rData = mPipeJob.data();
      // update in a efficient way
      std::vector<pipemgr::isp7::DataInfo>::iterator src =
          mspCtrlJob->mInfoSet.begin();
      std::vector<pipemgr::isp7::DataInfo>::const_iterator res = rData.begin();
      while (res != rData.end() && src != mspCtrlJob->mInfoSet.end()) {
        if ((*src).id == (*res).id) {
          if (src->img_buf)
            *src = *res;
          ++src;
        }
        ++res;
      }
      // if above way cannot update all to P1Node
      // do again by nested loop
      if (src != mspCtrlJob->mInfoSet.end()) {
        MY_LOGW("mInfoSet did not loop to end, update again by nested loop");
        uint32_t dump_option = (uint32_t)(CamJobDumpOption::pipe_node_data) |
                               (uint32_t)(CamJobDumpOption::ctrl_info_set);
        dump(LOG_TAG_DEQ, nullptr, dump_option);
        std::vector<bool> checkList(rData.size(), false);
        for (auto& i : mspCtrlJob->mInfoSet) {
          for (int j = 0; j < rData.size(); ++j) {
            if (i.id == rData[j].id && !checkList[j]) {
              i = rData[j];
              checkList[j] = true;
              break;
            }
          }
        }
      }
      // update timestamp for VHDR
      if (mbNeedVhdrTimestamp) {
        mspCtrlJob->mHdrTimestamp = mPipeJob.senPipeJob().hdrTimeStamp;
      }
    }
  }
  //
  void setup(jobid_t jobId);
  void getDataString(pipemgr::isp7::DataInfo const& rData, std::string& rStr);
  void dump(char const* sCaller,
            char const* sInfo,
            uint32_t eOption,
            bool autoCompress = true);

  // EStage_T::EStage_P1_RGBWM and EStage_T::EStage_P1_W are declared in
  // ParameterDB.mt6985_intermediates\tuning_mapping
  // So we use SFINAE as workaround for cross-platform running
  template <typename T = EStage_T, typename U, typename V>
  static auto eStageParam_RGBWM(const U& param, const V listener)
  -> decltype(T::EStage_P1_RGBWM, bool()) {
    return NDDUtil::processNDD(param, T::EStage_P1_RGBWM, listener);
  }
  template <typename... Args>
  static bool eStageParam_RGBWM(Args...) {
    static_assert(sizeof...(Args) == 2);
    MY_LOGW("EStage_P1_RGBWM is not declared");
    return false;
  }
  template <typename T = EStage_T, typename U, typename V>
  static auto eStageParam_W(const U& param, const V listener)
  -> decltype(T::EStage_P1_W, bool()) {
    return NDDUtil::processNDD(param, T::EStage_P1_W, listener);
  }
  template <typename... Args>
  static bool eStageParam_W(Args...) {
    static_assert(sizeof...(Args) == 2);
    MY_LOGW("EStage_P1_W is not declared");
    return false;
  }

  void dumpBuffer(uint32_t const& type, int32_t nodeId,
      TuningUtils::INddCloneListener* listener) {
    for (auto& subscriber : mvSubBuf) {
      if (subscriber && subscriber->getBufId() == type) {
        for (int i = 0; i < subscriber->getSubSize(); i++) {
          if (spExp && !subscriber->getBufUsed(i)) {
            spExp->notifyNoUsedBuf(mspCtrlJob->mQid);
            continue;
          }
          uint16_t dma;
          if (NDDUtil::queryIsNDDEnable() &&
              NDDUtil::queryDmaByNodeID(nodeId, dma) && mspCtrlJob) {
            NDDUtil::NDDparam param = {
              .sensorId = mspCtrlJob->mESensorId,
              .buf = subscriber->getImgBuf(i).get(),
              .meta = &(mspCtrlJob->mMetaSet[0]->halMeta),
              .vhdrType = mspCtrlJob->mVhdrType,
              .vecExp = mspCtrlJob->mvExp,
              .vecBufferIdx = mspCtrlJob->mvBufferIdx,
              .validNum = mspCtrlJob->mbVhdrFusEnable ?
                          mspCtrlJob->mValidExpNum : 1,
              .maxExp = mspCtrlJob->mMaxVhdrExpNum,
              .sub_idx = i,
              .dma = dma,
              .cell = mspCtrlJob->mCellNum,
              .IsImgo = true,
              .sensorMode = mopSensorMode.has_value() ?
                  static_cast<int>(*mopSensorMode) : 0};
            [[maybe_unused]] bool submitted = false;
            if (mspCtrlJob->mIsRgbwDual) {
              // for VHDR + RGBW dual = NE/NE/SE/SE (0/0/1/1)
              param.sub_idx = i / 2;
              if (i % 2 == 0) {
                submitted = eStageParam_RGBWM(param, listener);
              } else if (i % 2 == 1) {
                submitted = eStageParam_W(param, listener);
              }
            } else {
              submitted = NDDUtil::processNDD(param, NDDUtil::getDumpStage(),
                                               listener);
            }
          } else if (NSCam::Utils::Properties::property_get_int32(
                CC_CMD_STR_ENABLE_INTERNAL_BUF_DUMP,
                CC_CMD_VAL_ENABLE_INTERNAL_BUF_DUMP)) {
            std::stringstream filename;
            auto imgbuf = subscriber->getImgBuf(i);
            if (imgbuf) {
              filename << "/data/vendor/raw/camctrl_f#" << mFrmId
                      << "_" << ENUM_BUF_STR[subscriber->getBufId()]
                      << "_node#" << nodeId
                      << "_index#" << i << "_"
                      << imgbuf->getImgSize().w << "x" << imgbuf->getImgSize().h
                      << "_s#" << imgbuf->getBufStridesInBytes(0)
                      << "_fmt#" << imgbuf->getImgFormat()
                      << "_col-arg#" << imgbuf->getColorArrangement()
                      << "_col-space#" << imgbuf->getColorSpace();
              imgbuf->saveToFile(filename.str().c_str());
            }
          }
        }
        return;
      }
    }
  }
  void swapSetting(StreamJob& job);
  inline bool isPreDummyFrame(void) {
    return mPreDummySettingId != JOB_ID_UNDEF;
  }
};

/******************************************************************************
 *
 ******************************************************************************/
class PadParam {
 public:
  PadParam() = default;
  virtual ~PadParam() = default;

 public:
  bool mbForInitial = false;
  bool mbOnReady = true;
  bool mbRestreaming = false;
  int64_t mPendingJid = ((int64_t)(-1));
  StreamJob* pReqJob = nullptr;
};

/******************************************************************************
 *
 ******************************************************************************/
class JobScopeLock {
 public:
  explicit JobScopeLock(std::shared_ptr<StreamJob>& rspJob) : mspJob(rspJob) {
    if (mspJob) {
      LL_3(mspJob->mLog.Lv, mspJob->mLog.Id, "lock+" JID_STR,
           JID_NUM(mspJob->id()));
      mspJob->lock();
      LL_3(mspJob->mLog.Lv, mspJob->mLog.Id, "lock-" JID_STR,
           JID_NUM(mspJob->id()));
    }
  }
  virtual ~JobScopeLock() {
    if (mspJob) {
      LL_3(mspJob->mLog.Lv, mspJob->mLog.Id, "unlock+" JID_STR,
           JID_NUM(mspJob->id()));
      mspJob->unlock();
      LL_3(mspJob->mLog.Lv, mspJob->mLog.Id, "unlock-" JID_STR,
           JID_NUM(mspJob->id()));
    }
  }

 private:
  std::shared_ptr<StreamJob> mspJob = nullptr;
};

typedef std::shared_ptr<StreamJob> SpJob;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// JobNumMgr
//
// manage/maintain StreamJob related numbers
//
// StreamJob is in two-types: [Req-Job] and [Pad-Job]
//  - [Req-Job] : the Job is from user requested/applied
//  - [Pad-Job] : the Job is internally generated for padding (not from user)
//
// JobId in 64bit = ( PFX-ID | REQ-ID )
//
//  PFX-ID in 32bit : Prefix-ID, value is from SOF-IDX or ALT-IDX
//      SOF-IDX in 32bit :
//          - reference the last provided sequence number of SOF message
//          - the major value source of PFX-ID
//          - a Req-Job and a Pad-Job might use the same SOF-IDX
//          - in each Req-Job, the SOF-IDX must be different
//          - in each Pad-Job, the SOF-IDX must be different
//      ALT-IDX in 32bit :
//          - alternatively be generated as serial negative numbers
//          - only be used while
//              - SOF-IDX is not available
//              - the Last SOF-IDX was used in Req-Job or Pad-Job individually
//
//  REQ-ID in 32bit : Request-ID, the value is from QUE-ID or PAD-ID
//      QUE-ID in 32bit :
//          - used for Req-Job of CamCtrlJob
//          - the value from mQid of CamCtrlJob
//          - for Burst-Mode, it can use mFrameSet of CamCtrlJob for description
//      PAD-ID in 32bit :
//          - used for Pad-Job of CamCtrlJob
//          - the value is REQ_ID_UNDEF
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class JobNumMgr {
 public:
  class Presetor {  // for the PFX-ID of PadJob only
   public:
    explicit Presetor(std::shared_ptr<JobNumMgr> const& rspCamJobNumMgr)
        : mspCamJobNumMgr(rspCamJobNumMgr) {
      L_if(mspCamJobNumMgr) mJobId = mspCamJobNumMgr->presetJobId();
    }
    Presetor() = delete;
    virtual ~Presetor() {
      std::lock_guard<std::mutex> _l(mLock);
      if (mspCamJobNumMgr && (!mIsReplied))
        mspCamJobNumMgr->presetJobIdReply(mJobId);
    }

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Function Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   public:
    inline jobid_t getJobId(void) { return mJobId; }
    inline void reply(bool applied) {
      std::lock_guard<std::mutex> _l(mLock);
      mIsReplied = true;
      mIsApplied = applied;
      mspCamJobNumMgr->presetJobIdReply(mJobId, mIsApplied);
    }

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Data Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   private:
    mutable std::mutex mLock;
    std::shared_ptr<JobNumMgr> mspCamJobNumMgr;
    jobid_t mJobId = JOB_ID_UNDEF;
    bool mIsReplied = false;
    bool mIsApplied = false;
  };

 public:
  friend class JobNumMgr::Presetor;

 public:
  explicit JobNumMgr(LogInfo const& rLog) : mLog(rLog) {  // SHOW_LOG_INFO;
  }
  JobNumMgr() = delete;
  virtual ~JobNumMgr() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  inline jobid_t genJobId(int32_t pfxId, int32_t reqId) {
    return (PFX2JOB(pfxId) | REQ2JOB(reqId));
  }
  //
  inline bool isPadJob(jobid_t jobId) {
    if (jobId == JOB_ID_UNDEF)
      return false;
    return (JOB2REQ(jobId & REQ_NUM_BIT) == (PAD_NUM_VALUE));
  }
  inline bool isReqJob(jobid_t jobId) {
    if (jobId == JOB_ID_UNDEF)
      return false;
    return (JOB2REQ(jobId & REQ_NUM_BIT) != (PAD_NUM_VALUE));
  }
  inline bool isReqId(int32_t reqId) { return (reqId != (PAD_NUM_VALUE)); }
  //
  void reset(void);
  jobid_t acquireJobId(int32_t sofSn, int32_t reqId = (PAD_NUM_VALUE));

 protected:
  inline jobid_t presetJobId(void) {  // only be used for PadJob
    std::lock_guard<std::mutex> _l(mLock);
    return genJobId(reserveAltIdx(), PAD_NUM_VALUE);
  }
  inline void presetJobIdReply(jobid_t jobId, bool bApplied = false) {
    std::lock_guard<std::mutex> _l(mLock);
    reserveAltIdxReply(JOB2PFX(jobId), bApplied);
  }

 private:
  inline void setLastSofIdx(int32_t sof) {
    mLastSofIdx.store(sof, std::memory_order_release);
  }
  inline int32_t getLastSofIdx(void) {
    return mLastSofIdx.load(std::memory_order_acquire);
  }
  //
  inline void setLastAssignedAltIdx(int32_t alt) {
    mLastAssignedAltIdx.store(alt, std::memory_order_release);
  }
  inline int32_t getLastAssignedAltIdx(void) {
    return mLastAssignedAltIdx.load(std::memory_order_acquire);
  }
  inline int32_t updateWithNextOnLastAssignedAltIdx(void) {
    return --mLastAssignedAltIdx;
  }
  //
  inline int32_t getLastAltIdx(void) {  // based on the mLock has locked
    if (mCandidacyAltIdxCount == 0)
      return updateWithNextOnLastAssignedAltIdx();
    return reserveAltIdxReply(reserveAltIdx(), true);
  }
  int32_t reserveAltIdx(void);
  int32_t reserveAltIdxReply(int32_t altIdx, bool bApplied = false);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  LogInfo mLog;
  mutable std::mutex mLock;
  std::atomic<int32_t> mLastSofIdx = (SOF_IDX_UNDEF);
  std::atomic<int32_t> mLastAssignedAltIdx =
      (ALT_IDX_UNDEF);  // store the smallest value of Assigned-Alt-Idx
  int32_t mAssignedSofIdxOnReqJob = (SOF_IDX_UNDEF);
  int32_t mAssignedSofIdxOnPadJob = (SOF_IDX_UNDEF);
  //
  // the Last/Min number of all kept-in--user-side Candidacy-Alt-Idx
  int32_t mCandidacyAltIdxValue = (ALT_IDX_UNDEF);
  //
  // the count of Candidacy-Alt-Idx which is
  // published/predicted/reserved/pre-allocated/preset and not
  // confirmed/replied/reported/recycled yet (kept-in--user-side)
  int32_t mCandidacyAltIdxCount = 0;
};

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_DATACONTEXT_STREAMJOB_H_
