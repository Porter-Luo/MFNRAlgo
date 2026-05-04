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

#define LOG_TAG "MtkCam/CamCtrl"

#include "../../../../hw/camsys/cam_ctrl/DataContext/StreamJob.h"

#include <memory>
#include <string>
#include <utility>
#include <vector>

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// StreamJob
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void StreamJob::setup(jobid_t jobId) {
  if (jobId == JOB_ID_UNDEF || mJobId != JOB_ID_UNDEF) {
    MY_LOGE("invalid - JobId" P64_STR " mJobId:" JID_STR, P64_NUM(jobId),
            JID_NUM(mJobId));
    return;
  }
  mJobId = jobId;
  jobid_t prefix = (PFX_NUM_BIT & mJobId);
  if (mspCtrlJob) {
    mFrmId = mspCtrlJob->mFrameSet[0];
    for (auto it = mspCtrlJob->mFrameSet.begin();
         it != mspCtrlJob->mFrameSet.end(); it++) {
      mFrameNumSet.push_back((jobid_t)(prefix | (*it)));
      LL3("[Job-PfxReq] JobID:" JID_STR " FrameNumSet(0x%" PRIx64 ")",
          JID_NUM(mJobId), ((jobid_t)(prefix | (*it))));
    }
  } else {
    mFrameNumSet.push_back(mJobId);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void StreamJob::getDataString(pipemgr::isp7::DataInfo const& rData,
                              std::string& rStr) {
  char buf[256] = {0};
  if (rData.img_buf) {
    mcam::IImageBuffer* img_buf = rData.img_buf;
    U_if(0 > snprintf(
        buf, sizeof(buf), "FD:%d_Fmt:x%X_Pln:%zu_(%dx%d-st%zu-sz%zu)",
        img_buf->getFD(0), img_buf->getImgFormat(), img_buf->getPlaneCount(),
        img_buf->getImgSize().w, img_buf->getImgSize().h,
        img_buf->getBufStridesInBytes(0), img_buf->getBufSizeInBytes(0))) {
      MY_LOGW("snprintf failed");
    }
  } else {
    U_if(0 > snprintf(buf, sizeof(buf), "%s", "NULL")) {
      MY_LOGW("snprintf failed");
    }
  }
  //
  char str[512] = {0};
  U_if(0 > snprintf(
      str, sizeof(str),
      "|Node(%d)=ChanId(%d)=ImgBuf{%s}=Crop{%d,%d-%dx%d_%dx%d}=TS(B%" PRId64
      ",M%" PRId64 ")|",
      rData.id, rData.channelId, buf, rData.crop_region.p.x,
      rData.crop_region.p.y, rData.crop_region.s.w, rData.crop_region.s.h,
      rData.dst_size.w, rData.dst_size.h, rData.timestamp_boot,
      rData.timestamp_mono)) {
    MY_LOGW("snprintf failed");
  }
  //
  rStr.append(str);
  // LL3("[CamJobDump][TEMP_Log] rStr.length(%zu)", rStr.length());
}

/******************************************************************************
 *
 ******************************************************************************/
void StreamJob::dump(char const* sCaller,
                     char const* sInfo,
                     uint32_t eOption,
                     bool autoCompress) {
  if (!mLog.opt || !mLog.opt->log_deckey_en || sCaller == nullptr)
    return;
  char job[256] = {0};
  U_if(0 > snprintf(job, sizeof(job), JID_STR, JID_NUM(mJobId))) {
    MY_LOGW("snprintf failed");
  }
  char opt[256] = {0};
  std::vector<std::string> set;
  int32_t job_info_cnt = 0;
  auto add_title = [&](void) -> void {
    std::string title;
    if (0 == job_info_cnt++)
      title.append(job);
    if (sInfo)
      title.append(sInfo);
    title.append(opt);
    set.emplace_back(std::move(title));
  };
  if (eOption & (uint32_t)CamJobDumpOption::info_ready_state) {
    memset(opt, 0, sizeof(opt));
    U_if(0 > snprintf(opt, sizeof(opt),
            "ReadyState:BufInfo(%d)Tuning(%d)Setting(%d) ",
            mbBufInfoReady.load(std::memory_order_acquire),
            mbTuningReady.load(std::memory_order_acquire),
            mbSettingReady.load(std::memory_order_acquire))) {
      MY_LOGW("snprintf failed");
    }
    add_title();
  }
  if (eOption & (uint32_t)CamJobDumpOption::drv_duration) {
    memset(opt, 0, sizeof(opt));
    int64_t diff = CAM_DIFF_US(mTvEnQ, mTvDeQ);
    int64_t ms = (int64_t)(diff / 1000);
    int32_t us = (int32_t)(diff % 1000);
    U_if(0 > snprintf(opt, sizeof(opt), "DrvDuration(%" PRId64 ".%03dms) ",
        ms, us)) {
      MY_LOGW("snprintf failed");
    }
    add_title();
  }
  if (eOption & (uint32_t)CamJobDumpOption::ctrl_info_set) {
    memset(opt, 0, sizeof(opt));
    if (mspCtrlJob) {
      U_if(0 > snprintf(opt, sizeof(opt), "InfoSet[%zu] ",
          mspCtrlJob->mInfoSet.size())) {
        MY_LOGW("snprintf failed");
      }
      add_title();
      pipemgr::isp7::NodeId prevId = pipemgr::isp7::NODE_ID_UNKNOWN;
      for (auto const& data : mspCtrlJob->mInfoSet) {
        if (prevId == data.id && !mLog.opt->batchLogEn) {
          continue;
        }
        prevId = data.id;
        std::string str;
        getDataString(data, str);
        set.emplace_back(std::move(str));
      }
    } else {
      U_if(0 > snprintf(opt, sizeof(opt), "mspCtrlJob(NULL)[from:%s] ",
          sCaller)) {
        MY_LOGW("snprintf failed");
      }
      add_title();
    }
  }
  if (eOption & (uint32_t)CamJobDumpOption::pipe_node_data) {
    memset(opt, 0, sizeof(opt));
    PipeJobData_T& rData = mPipeJob.data();
    U_if(0 > snprintf(opt, sizeof(opt), "PipeJob[%zu] ", rData.size())) {
      MY_LOGW("snprintf failed");
    }
    add_title();
    pipemgr::isp7::NodeId prevId = pipemgr::isp7::NODE_ID_UNKNOWN;
    for (auto const& data : rData) {
      if (prevId == data.id && !mLog.opt->batchLogEn) {
        continue;
      }
      prevId = data.id;
      std::string str;
      getDataString(data, str);
      set.emplace_back(std::move(str));
    }
  }
  if (eOption & (uint32_t)CamJobDumpOption::private_node_data) {
    memset(opt, 0, sizeof(opt));
    U_if(0 > snprintf(opt, sizeof(opt), "PrivateNode(ID/buf/fd/used) ")) {
      MY_LOGW("snprintf failed");
    }
    add_title();
    for (uint32_t t = CAM_BUF_1ST; t < CAM_BUF_NUM; t++) {
      auto& sub = mvSubBuf[t];
      if (sub) {
        for (int i = 0; i < sub->getSubSize(); i++) {
          std::string str;
          char buf[256] = {0};
          U_if(0 > snprintf(
              buf, sizeof(buf), "(%d/%d/%d/%d) ",
              sub->getBufId(), sub->getImgBuf(i) != nullptr,
              sub->getImgBuf(i) ? sub->getFd(i) : 0,
              sub->getBufUsed(i)))
            MY_LOGW("snprintf failed");
          str.append(buf);
          set.emplace_back(std::move(str));
        }
      }
    }
  }
  if (autoCompress && mLog.Lv <= LOG_LV1) {  // compressed-printing
    int32_t const num_line = 900;
    std::string msg;
    int32_t total = set.size();
    {
      int32_t len = 0;
      int32_t count = 0;
      bool appendable = false;
      auto it = set.begin();
      while (it != set.end() && count < total) {
        appendable = true;
        len = msg.length();
        if ((len + it->length()) < num_line) {
          msg += (*it);
          count++;
          it++;
        } else {
          appendable = false;
        }
        if (!appendable || count == total) {
          MY_LOG_DECKEY(CC_FMT "[CamJobDump][%s] %s",
              mLog.Id, sCaller, msg.c_str());
          // print on the same line
          msg.clear();
        }
      }
    }
  } else {
    for (auto const& sub : set)
      MY_LOG_DECKEY(CC_FMT "[CamJobDump][%s] %s",
          mLog.Id, sCaller, sub.c_str());
  }
}


/******************************************************************************
 *
 ******************************************************************************/
void StreamJob::swapSetting(StreamJob& job) {
  std::swap(mIs3aNeedPad, job.mIs3aNeedPad);
  std::swap(mvJobBufAtt, job.mvJobBufAtt);
  std::swap(mvSubBuf, job.mvSubBuf);
  std::swap(mPipeJob.setting(), job.mPipeJob.setting());
  std::swap(mAi3aoCrop, job.mAi3aoCrop);
  std::swap(m3aFrmId, job.m3aFrmId);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// JobNumMgr
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void JobNumMgr::reset(void) {
  std::lock_guard<std::mutex> _l(mLock);
  setLastSofIdx(SOF_IDX_UNDEF);
  setLastAssignedAltIdx(ALT_IDX_UNDEF);
  mAssignedSofIdxOnReqJob = SOF_IDX_UNDEF;
  mAssignedSofIdxOnPadJob = SOF_IDX_UNDEF;
  mCandidacyAltIdxValue = ALT_IDX_UNDEF;
  mCandidacyAltIdxCount = 0;
}

/******************************************************************************
 *
 ******************************************************************************/
jobid_t JobNumMgr::acquireJobId(int32_t sofSn, int32_t reqId) {
  std::lock_guard<std::mutex> _l(mLock);
  if (sofSn > getLastSofIdx())
    setLastSofIdx(sofSn);
  int32_t& rAssignedSofIdx =
      (isReqId(reqId)) ? mAssignedSofIdxOnReqJob : mAssignedSofIdxOnPadJob;
  int32_t prefix = getLastSofIdx();
  if ((prefix ==
       ((int32_t)SOF_IDX_UNDEF))       // SOF-IDX not be updated yet, or ...
      || (prefix == rAssignedSofIdx))  // LastSofIdx is used on ReqJob/PadJob
    prefix = getLastAltIdx();          // because user call this function,
                                       // the AltIdx is confirmed and applied,
  // therefore udated with the next value directly
  else
    rAssignedSofIdx = prefix;  // prefix not from Alt
  LL2("[JobNum] sofSn(%d) reqId(%d) => (SOF:%d_F:%d_S:%d) (Alt:%d_v:%d_c:%d) "
      "=> JobId(%d,%d)(x%X,x%X) return:(" JID_STR ")",
      sofSn, reqId, getLastSofIdx(), mAssignedSofIdxOnReqJob,
      mAssignedSofIdxOnPadJob, getLastAssignedAltIdx(), mCandidacyAltIdxValue,
      mCandidacyAltIdxCount, prefix, reqId, prefix, reqId,
      JID_NUM(genJobId(prefix, reqId)));
  return genJobId(prefix, reqId);
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t JobNumMgr::reserveAltIdx(void) {  // based on the mLock has locked
  // all provided Candidacy-Alt-Idx was recycled
  if (mCandidacyAltIdxCount == 0)
    mCandidacyAltIdxValue = getLastAssignedAltIdx() - 1;
  // re-new the CandidacyAltIdxValue from LastAssignedAltIdx
  else
    mCandidacyAltIdxValue--;
  // update with the next value, since some Candidacy-Alt-Idx not recycled,
  // therefore update from itself
  mCandidacyAltIdxCount++;  // increase the amount of provided Candidacy-Alt-Idx
  return mCandidacyAltIdxValue;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t JobNumMgr::reserveAltIdxReply(
    int32_t altIdx,
    bool bApplied) {  // based on the mLock has locked
  LL2("[JobNum] altIdx:%d bApplied:%d", altIdx, bApplied);
  mCandidacyAltIdxCount--;  // decrease the amount of provided Candidacy-Alt-Idx
  // the assigned/applied Candidacy-Alt-Idx smaller than current
  // LastAssignedAltIdx
  if (bApplied && (altIdx < getLastAssignedAltIdx()))
    setLastAssignedAltIdx(altIdx);
  return altIdx;
}

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam
