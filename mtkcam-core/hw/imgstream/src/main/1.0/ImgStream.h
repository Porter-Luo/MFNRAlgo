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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef HW_IMGSTREAM_SRC_MAIN_1_0_IMGSTREAM_H_
#define HW_IMGSTREAM_SRC_MAIN_1_0_IMGSTREAM_H_

#include <time.h>

#include <condition_variable>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <vector>

#include "mtkcam-core/hw/imgstream/IImgStream.h"
#include "mtkcam-interfaces/utils/debug/IPrinter.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/std/common.h"
#include "mtkcam-interfaces/utils/std/Trace.h"

#include "kernel/DescBuf.h"

#include "IEpollMonitor.h"
#include "ImgStreamMgr.h"
#include "RequestInfoMgr.h"
#include "ThreadLoop.h"
#include "TimeGuard.h"

#define DUMP_DIPPREFIX "/data/vendor/camera_dump"
#define DUMP_PATH_SIZE 1024
struct GetPortDumpPathParams {
    char* pathBuf;
    size_t pathBufSize;
    const char* szInOrOut;        // "Out" or "In"
    uint32_t portIdx;
    mcam::IImageBuffer* imgbuf;
    int requestNo;
    int frameNo;
    int requestFd;
    size_t frameIdx;
};
static inline bool getPortDumpPath(const GetPortDumpPathParams& arg) {
  int err = snprintf(arg.pathBuf, arg.pathBufSize,
      DUMP_DIPPREFIX "/"
      "Imgsys_ReqNo_%d_FrmNo_%d_ReqFd_%d_%s_"
      "PortIdx_%d-PW_%d_PH_%d_Fmt_%d_FrmIdx_%zu",
      arg.requestNo, arg.frameNo, arg.requestFd, arg.szInOrOut, arg.portIdx,
      arg.imgbuf->getImgSize().w, arg.imgbuf->getImgSize().h,
      arg.imgbuf->getImgFormat(), arg.frameIdx);
  return (err >= 0 && err < arg.pathBufSize);
}

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {


class ImgStream : public IImgStream
                , public std::enable_shared_from_this<ImgStream> {
  friend class IImgStream;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IImgStream Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  explicit      ImgStream(const EIGHTCC& UserId);
                ~ImgStream() = default;
  void          onLastStrongRef();
  virtual MBOOL init(const ImgInitParam& rUserParam);
  virtual MBOOL uninit();
  virtual MBOOL enque(const std::shared_ptr<const ImgParams>& pParams);

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void  dumpState(NSCam::IPrinter* printer);

 private:
  bool  initResource();
  void  deinitResource();
  void  initRequestInfo(RequestInfo& reqInfo);

 private:
  template <uint64_t userid>
  bool  enqueRequest(const std::shared_ptr<const ImgParams>& pParams);
  bool  enqueRequestWithoutInit(const std::shared_ptr<const ImgParams>&);
  bool  validateUserImgParams(const std::shared_ptr<const ImgParams>& params);
  void  prepareRequestInfo_CtrlMetaBuf(
            RequestInfo* reqInfo, size_t frameNum) const;
  void  prepareRequestInfo_VNDescBuf_SingleDev(
            RequestInfo* reqInfo, size_t frameNum, IRequest* request) const;

 public:
  static void handleIRequestDone(IRequest* request);

 private:
  void  handleRequestDone(RequestInfo* requestInfo, int status);
  void  handleRequestSuccess(RequestInfo* requestInfo);
  void  onTimeout();
  void  dumpImgPortBufsOnTimeout(const RequestInfo* requestInfo);
  void  dumpImgStreamImgPortBufs(const RequestInfo* requestInfo);

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Data Members.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

//------------------------------------------------------------------------------
// constructor
 protected:
  const EIGHTCC           mUserId;
  const int               mCreationTid;
  struct timespec         mCreationTS;

 private:
  ImgStreamMgr*           mpImgStreamMgr = nullptr;
  const uint64_t          mThisValue;
  const int               mV4L2Mode = 0;

 private:
  int                     mDumpDmaPortEn = 0;
  int                     mDumpSpecificPortIdx = 0;
  bool                    mDumpImgPortBufsEnabled = false;

//------------------------------------------------------------------------------
// init
 protected:
  mutable std::mutex      mInitOpsLock;
  enum class InitState { kUninit, kInit, kUninitInProgress, };
  std::atomic<InitState>  mInitState{InitState::kUninit};
  ImgInitParam            mUserParam;
  MEMORY_MODE             mMemMode = MEMORY_MODE_NORMAL;
  size_t                  mMaxFrameNumPerRequest = 0;
  uint32_t                mMaxRequestInfoNum = 1;
  std::shared_ptr<IHeaderDescBufOps>
                          mHeaderDescBufOps;
  std::shared_ptr<ISinglenodeDescBufOps>
                          mSinglenodeDescBufOps;

 private:
  using EnqueParams0 = ImgStreamMgr::EnqueParams0;
  EnqueParams0            mEnqueParams0;

 private:
  std::function<bool(const std::shared_ptr<const ImgParams>&)>
                          mEnqueRequest =
                              std::bind(&ImgStream::enqueRequestWithoutInit,
                                        this, std::placeholders::_1);

 private:
  std::shared_ptr<IRequestTimeGuard>  mTimeGuard;
  std::shared_ptr<IEpollMonitor>      mEventMonitor;
  std::shared_ptr<ThreadLoopHandler>  mThreadHandler;

 private:
  std::shared_ptr<IRequestInfoMgr>    mRequestInfoMgr;

//------------------------------------------------------------------------------
// request
 private:
  mutable std::mutex      mEnqueOpsLock;

  mutable std::mutex      mReqInfoListLock;
  std::list<RequestInfo*> mReqInfoList;

  std::atomic_int32_t     mInsideRequestCallback{-1};
};

/******************************************************************************
 *
 ******************************************************************************/

};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_SRC_MAIN_1_0_IMGSTREAM_H_
