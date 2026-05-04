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

#define LOG_TAG "MtkCam/BaseNode"

#include <signal.h>
#include <unistd.h>

#include <string>
#include <memory>

#if (MTKCAM_HAVE_AEE_FEATURE == 1)
#include "mtkcam-interfaces/utils/std/Aee.h"
#include "mtkcam-interfaces/utils/std/Trace.h"
#endif
//
#include "pipeline/hwnode/BaseNode.h"

#include "mtkcam-interfaces/pipeline/hwnode/NodeId.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"  // NSCam::Utils::Properties::property_get
#include "mtkcam-interfaces/utils/std/CallStackLogger.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_BASE_NODE);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

/******************************************************************************
 *
 ******************************************************************************/
#define FUNCTION_IN                                                \
  MY_LOGD_IF(1 <= mLogLevel, "%d:%#" PRIxPTR ":%s +", getOpenId(), \
             getNodeId(), getNodeName());
#define FUNCTION_OUT                                               \
  MY_LOGD_IF(1 <= mLogLevel, "%d:%#" PRIxPTR ":%s -", getOpenId(), \
             getNodeId(), getNodeName());

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace pipeline {

/******************************************************************************
 *
 ******************************************************************************/
BaseNode::BaseNode() : mOpenId(-1L), mNodeId(NodeId_T(-1)), mNodeName() {
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.log", 0);
  if (0 == mLogLevel) {
    mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.log.basenode", 0);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
MINT32
BaseNode::getOpenId() const {
  return mOpenId;
}

/******************************************************************************
 *
 ******************************************************************************/
IPipelineNode::NodeId_T BaseNode::getNodeId() const {
  return mNodeId;
}

/******************************************************************************
 *
 ******************************************************************************/
char const* BaseNode::getNodeName() const {
  return mNodeName.c_str();
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
BaseNode::ensureMetaBufferAvailable_(
    MUINT32 const frameNo,
    StreamId_T const streamId,
    IStreamBufferSet& rStreamBufferSet,
    std::shared_ptr<IMetaStreamBuffer>& rpStreamBuffer,
    MBOOL acquire) {
  FUNCTION_IN

  //  Ensure this buffer really comes with the request.
  //  A buffer may not exist due to partial requests.
  rpStreamBuffer = rStreamBufferSet.getMetaBuffer(streamId, getNodeId());
  if (rpStreamBuffer == 0) {
    MY_LOGD("[frame:%u node:%#" PRIxPTR "], streamID(%#" PRIx64 ")", frameNo,
            getNodeId(), streamId);
    return -ENOENT;
  }
  //
  if (acquire) {
    //
    //  Mark this buffer as ACQUIRED by this user.
    rStreamBufferSet.markUserStatus(streamId, getNodeId(),
                                    IUsersManager::UserStatus::ACQUIRE);
  }
  //
  //  Check buffer status.
  if (rpStreamBuffer->hasStatus(STREAM_BUFFER_STATUS::ERROR)) {
    MY_LOGE("[frame:%u node:%#" PRIxPTR "][stream buffer:%s] bad status:%d",
            frameNo, getNodeId(), rpStreamBuffer->getName(),
            rpStreamBuffer->getStatus());
    rpStreamBuffer = 0;
    return -EINVAL;
  }

  //
  FUNCTION_OUT

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
BaseNode::ensureImageBufferAvailable_(
    MUINT32 const frameNo,
    StreamId_T const streamId,
    IStreamBufferSet& rStreamBufferSet,
    std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
    MBOOL acquire) {
  FUNCTION_IN

  //  Ensure this buffer really comes with the request.
  //  A buffer may not exist due to partial requests.
  rpStreamBuffer = rStreamBufferSet.getImageBuffer(streamId, getNodeId());
  if (rpStreamBuffer == 0) {
    MY_LOGD("[frame:%d node:%#" PRIxPTR "], streamID(%#" PRIx64 ")", frameNo,
            getNodeId(), streamId);
    return -ENOENT;
  }
  //
  if (acquire) {
    //
    //  Mark this buffer as ACQUIRED by this user.
    rStreamBufferSet.markUserStatus(streamId, getNodeId(),
                                    IUsersManager::UserStatus::ACQUIRE);
  }
  //
  //  Check buffer status.
  if (rpStreamBuffer->hasStatus(STREAM_BUFFER_STATUS::ERROR)) {
    //  The producer ahead of this user may fail to render this buffer's
    //  content.
    MY_LOGE("[frame:%u node:%#" PRIxPTR "][stream buffer:%s] bad status:%d",
            frameNo, getNodeId(), rpStreamBuffer->getName(),
            rpStreamBuffer->getStatus());
    rpStreamBuffer = 0;
    return -EINVAL;
  }

  FUNCTION_OUT
  //
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
BaseNode::onDispatchFrame(std::shared_ptr<IPipelineFrame> const& pFrame) {
  FUNCTION_IN

  auto cb = pFrame->getPipelineNodeCallback();
  if (cb != nullptr) {
    cb->onDispatchFrame(pFrame, getNodeId());
  }

  FUNCTION_OUT
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
BaseNode::setNodeCallBack(
    std::shared_ptr<INodeCallbackToPipeline> /*pCallback*/) {
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
BaseNode::kick() {
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
std::string BaseNode::getStatus() {
  return std::string();
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
BaseNode::triggerdb(TriggerDB const& arg) {
  MY_LOGE("err:%d(%s) msg:%s", arg.err, ::strerror(-arg.err), arg.msg);
#if (MTKCAM_HAVE_AEE_FEATURE == 1)
  CAM_TRACE_PAUSE();
#endif

  if (arg.needDumpCallstack) {
    NSCam::Utils::CallStackLogger csl;
    csl.logProcess(__ULOG_MODULE_ID, LOG_TAG);
  }

#if (MTKCAM_HAVE_AEE_FEATURE == 1)
  NSCam::Utils::Aee::triggerAeeException(LOG_TAG, NULL, arg.msg);
#endif

  if (arg.needTerminateCurrentProcess) {
    MY_LOGE("commit suicide - raise(SIGTERM)");
    if (0 != ::raise(SIGTERM)) {
      MY_LOGW("raise failed");
    }
    ::sleep(5);
    MY_LOGE("commit suicide - raise(SIGKILL)");
    if (0 != ::raise(SIGKILL)) {
      MY_LOGW("raise failed");
    }
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
BaseNode::flush(std::shared_ptr<IPipelineFrame> const& pFrame) {
  FUNCTION_IN;
  //
  MERROR err = 0;

  ////////////////////////////////////////////////////////////////////////////
  //
  ////////////////////////////////////////////////////////////////////////////
  //
  //  Note:
  //  1. Don't mark ACQUIRE if never waiting on its acquire fence.
  //  2. Don't mark IN_FLIGHT (so we know the producer has not touched the
  //  buffer, and its content is ERROR).
  //  3. (Producer) users Needn't set its buffer status to ERROR.

  ////////////////////////////////////////////////////////////////////////////
  //  Mark buffers as RELEASE.
  ////////////////////////////////////////////////////////////////////////////

  StreamIdSets iStreams, oStreams;
  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();
  //
  err = pFrame->queryNodeIOStreams(getNodeId(), &iStreams, &oStreams);
  if (err != 0) {
    MY_LOGE("nodeId:%#" PRIxPTR " frameNo:%d queryNodeIOStreams", getNodeId(),
            pFrame->getFrameNo());
  }
  //
  {{// I:Meta
    for (auto streamId
         : iStreams.meta){
        //  Mark this buffer as RELEASE by this user.
        std::shared_ptr<IStreamBuffer> pStreamBuffer =
            rStreamBufferSet.getMetaBuffer(streamId, getNodeId());
  if (pStreamBuffer != 0) {
    pStreamBuffer->markUserStatus(getNodeId(),
                                  IUsersManager::UserStatus::RELEASE);
  }
}
}
{  // I:Image
  for (auto streamId : iStreams.image) {
    //  Mark this buffer as RELEASE by this user.
    std::shared_ptr<IStreamBuffer> pStreamBuffer =
        rStreamBufferSet.getImageBuffer(streamId, getNodeId());
    if (pStreamBuffer != 0) {
      pStreamBuffer->markUserStatus(getNodeId(),
                                    IUsersManager::UserStatus::RELEASE);
    }
  }
}
}
//
{
  {  // O:Meta
    for (auto streamId : oStreams.meta) {
      //  Mark this buffer as RELEASE by this user.
      std::shared_ptr<IStreamBuffer> pStreamBuffer =
          rStreamBufferSet.getMetaBuffer(streamId, getNodeId());
      if (pStreamBuffer != 0) {
        pStreamBuffer->markUserStatus(getNodeId(),
                                      IUsersManager::UserStatus::RELEASE);
      }
    }
  }
  {  // O:Image
    for (auto streamId : oStreams.image) {
      //  Mark this buffer as RELEASE by this user.
      std::shared_ptr<IStreamBuffer> pStreamBuffer =
          rStreamBufferSet.getImageBuffer(streamId, getNodeId());
      if (pStreamBuffer != 0) {
        pStreamBuffer->markUserStatus(getNodeId(),
                                      IUsersManager::UserStatus::RELEASE);
      }
    }
  }
}

////////////////////////////////////////////////////////////////////////////
//  Apply buffers to release.
////////////////////////////////////////////////////////////////////////////
rStreamBufferSet.applyRelease(getNodeId());

////////////////////////////////////////////////////////////////////////////
//  Dispatch
////////////////////////////////////////////////////////////////////////////
onDispatchFrame(pFrame);
//
FUNCTION_OUT;
return 0;
}

};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
