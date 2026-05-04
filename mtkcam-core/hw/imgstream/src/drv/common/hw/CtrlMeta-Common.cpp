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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#define LOG_TAG "imgstream-ModuleFunc"

#include <ctrl_meta.h>

#include <memory>

#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Properties.h"
#include "ImgS-Trace.h"
#include "ModuleFunc.h"

DECLARE_LOG_VARIABLES(imgstream-ModuleFunc);

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {


/******************************************************************************
 *
 ******************************************************************************/
#if 0
static bool handleCtrlMeta_kfence(const EIGHTCC& kuserid,
                                  unsigned int kfrm,
                                  const FrameParams& kFrmParam,
                                  struct ctrl_meta_t* kCtrlMeta,
                                  RequestInfo* kReqInfo) {
  std::shared_ptr<const NSCam::NSImgStream::ImgParams> kParams =
      kReqInfo->pParams;
  unsigned int kernel_fence_notifytoken_size = 0;
  unsigned int kernel_fence_waittoken_size = 0;
  unsigned int Kernel_fence_tokenidx = 0;

  kernel_fence_notifytoken_size = kFrmParam.mKernelFenceNotifyList.size();
  kernel_fence_waittoken_size = kFrmParam.mKernelFenceWaitList.size();
  auto& common = kCtrlMeta->common;
  if ((kernel_fence_notifytoken_size > 0) ||
      (kernel_fence_waittoken_size > 0)) {
    common.kfence_en = 1;
    common.kfence_num = kernel_fence_notifytoken_size +
                                   kernel_fence_waittoken_size;

    if (common.kfence_num > KFENCE_LISTLEN) {
      MY_LOGE(
         "%s stoken_num(%d) is bigger than STOKEN_LISTLEN, please check the "
         "setting!! notifytoken_size:%d, waittoken_size:%d\n",
         __func__, common.kfence_num, kernel_fence_notifytoken_size,
         kernel_fence_waittoken_size);

      return false;
    }
    for (auto const notify : kFrmParam.mKernelFenceNotifyList) {
      common.kfence[Kernel_fence_tokenidx].type = fence_notify;
      common.kfence[Kernel_fence_tokenidx].fence_fd = notify;
      Kernel_fence_tokenidx++;
    }

    for (auto const wait : kFrmParam.mKernelFenceWaitList) {
      common.kfence[Kernel_fence_tokenidx].type = fence_wait;
      common.kfence[Kernel_fence_tokenidx].fence_fd = wait;
      Kernel_fence_tokenidx++;
    }
  } else {
    common.kfence_en = 0;
    common.kfence_num = 0;
  }

  MY_LOGI3(
      "kernel fence frm:%d RequestFD:%d request_no:%d, "
      "frame_no:%d, username(%s), "
      "userid(%" PRIx64 "), notifytoken_size:%d, waittoken_size:%d \n"
      "type:%d token_key:%d \n"
      "type:%d token_key:%d \n"
      "type:%d token_key:%d \n",
      kfrm, kReqInfo->request->getRequestFD(), kParams->mRequestNo,
      kParams->mFrameNo, kuserid.c_str(), kuserid.u64(),
      kernel_fence_notifytoken_size, kernel_fence_waittoken_size,
      common.kfence[0].type, common.kfence[0].fence_fd,
      common.kfence[1].type, common.kfence[1].fence_fd,
      common.kfence[2].type, common.kfence[2].fence_fd);
  return true;
}
#endif


/******************************************************************************
 *
 ******************************************************************************/
bool
handleCtrlMeta_common(const HandleCtrlMetaParams& args) {
  auto pCtrlMeta = reinterpret_cast<struct ctrl_meta_t*>(args.pCtrlMeta);
  auto& common = pCtrlMeta->common;
  const auto  pUserParam = args.pUserParam;
  const auto  pReqInfo = args.pReqInfo;
  const auto& pParams = pReqInfo->pParams;
  const auto& pFrmParam = args.frameParams;

  //----------------------------------------------------------------------------
  // from args

  common.imgstm_inst = args.imgstm_inst_value;

  //----------------------------------------------------------------------------
  // from struct ImgInitParam

  common.priority = TaskPriorityMapping(pUserParam->mPriority);
  common.is_capture = pUserParam->mIsCapture;
  common.is_lowlatency = pUserParam->mLowLatency;

  //----------------------------------------------------------------------------
  // from struct RequestInfo

  common.request_fd = pReqInfo->request->getRequestFD();
  common.enquetime = pReqInfo->enque_time;

  //----------------------------------------------------------------------------
  // from struct ImgParams

  common.is_timeshared = (pReqInfo->pParams->mHWSharing) ? 1 : 0;
  common.frame_no = pParams->mFrameNo;
  common.unique_key = pParams->mRequestNo;
  if (pUserParam->mMaxFps == 0) {
    common.fps = pUserParam->mMaxFps;
  } else {
    if (cc_unlikely(pReqInfo->pParams->mFps > pUserParam->mMaxFps)) {
      MY_LOGE("mImgParams.mFps:%d is bigger than pUserParam.mMaxFps(%d)!!",
              pReqInfo->pParams->mFps, pUserParam->mMaxFps);
    }
    common.fps = pReqInfo->pParams->mFps;
  }

  //----------------------------------------------------------------------------
  // from struct FrameParams

  common.needDump = updateNddDumpIfEnabled(
                        common.nddfp,
                        pFrmParam.mCategory,
                        pFrmParam.mNddData);
  common.timestamp = pFrmParam.mTimestamp;
  common.stage = pFrmParam.mStage;
  common.is_secureFrm = pFrmParam.mSecureFra;
  common.is_early_cb = (pFrmParam.mpfnCallback != NULL);
  if (pFrmParam.mFrameOwner.isValid()) {
    common.frm_owner = pFrmParam.mFrameOwner.u64();
  } else {
    common.frm_owner = args.userid.u64();
  }

  //----------------------------------------------------------------------------
  // Sync Token

  common.syncid = pParams->mSyncID;
  uint32_t notifytoken_size = pFrmParam.mSyncTokenNotifyList.size();
  uint32_t waittoken_size = pFrmParam.mSyncTokenWaitList.size();

  if ((notifytoken_size > 0) || (waittoken_size > 0)) {
    uint32_t tokenidx = 0;
    common.stoken_en = true;
    common.stoken_num = notifytoken_size + waittoken_size;
    if (common.stoken_num > STOKEN_LISTLEN) {
      MY_LOGE(
          "%s stoken_num(%d) is bigger than STOKEN_LISTLEN, please check the "
          "setting!! notifytoken_size:%d, waittoken_size:%d\n",
          __func__, common.stoken_num, notifytoken_size,
          waittoken_size);

      return false;
    }
    for (auto const& Notify : pFrmParam.mSyncTokenNotifyList) {
      common.stoken[tokenidx].type = token_set;
      common.stoken[tokenidx].token_key = Notify;
      tokenidx++;
    }
    for (auto const& Wait : pFrmParam.mSyncTokenWaitList) {
      common.stoken[tokenidx].type = token_wait;
      common.stoken[tokenidx].token_key = Wait;
      tokenidx++;
    }
    MY_LOGI3(
        "frm:%u RequestFD:%d request_no:%d, frame_no:%d, username(%s), "
        "userid(%" PRIx64 "), "
        "notifytoken_size:%d waittoken_size:%d "
        "common.stoken_num:%d "
        "mtoken:%" PRIx64 "\n"
        "type:%d token_key:%d type:%d token_key:%d type:%d token_key:%d "
        "type:%d token_key:%d\n"
        "type:%d token_key:%d type:%d token_key:%d type:%d token_key:%d "
        "type:%d token_key:%d\n"
        "type:%d token_key:%d type:%d token_key:%d type:%d token_key:%d "
        "type:%d token_key:%d\n"
        "type:%d token_key:%d type:%d token_key:%d type:%d token_key:%d "
        "type:%d token_key:%d\n",
        args.frameIndex,
        pReqInfo->request->getRequestFD(),
        pParams->mRequestNo, pParams->mFrameNo,
        args.userid.c_str(), args.userid.u64(),
        notifytoken_size, waittoken_size,
        common.stoken_num, pFrmParam.mDCinfo.mtoken,
        common.stoken[0].type, common.stoken[0].token_key,
        common.stoken[1].type, common.stoken[1].token_key,
        common.stoken[2].type, common.stoken[2].token_key,
        common.stoken[3].type, common.stoken[3].token_key,
        common.stoken[4].type, common.stoken[4].token_key,
        common.stoken[5].type, common.stoken[5].token_key,
        common.stoken[6].type, common.stoken[6].token_key,
        common.stoken[7].type, common.stoken[7].token_key,
        common.stoken[8].type, common.stoken[8].token_key,
        common.stoken[9].type, common.stoken[9].token_key,
        common.stoken[10].type, common.stoken[10].token_key,
        common.stoken[11].type, common.stoken[11].token_key,
        common.stoken[12].type, common.stoken[12].token_key,
        common.stoken[13].type, common.stoken[13].token_key,
        common.stoken[14].type, common.stoken[14].token_key,
        common.stoken[15].type, common.stoken[15].token_key);
  } else {
    common.stoken_en = false;
    common.stoken_num = 0;
  }

#if 1
  common.kfence_en = 0;
  common.kfence_num = 0;
#else
  handleCtrlMeta_kfence(args.userid, args.frameIndex,
                        pFrmParam, pCtrlMeta, pReqInfo);
#endif

  return true;
}


};  // namespace NSImgStream
};  // namespace NSCam
