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

#include "featurePipe/streaming/TPI_APPNode.h"
#include <ui/gralloc_extra.h>
#include <map>
#include <memory>
#include "tpi/TPIMgr_Util.h"
#include "featurePipe/streaming/StreamingFeatureType.h"
// #include <mtkcam-android/utils/imgbuf/IGraphicImageBufferHeap.h>

#define PIPE_CLASS_TAG "TPIAPPNode"
#define PIPE_TRACE TRACE_TPI_APP_NODE
#include "featurePipe/core/include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_STREAMING_TPI_APP);

#define CHECK_NULL_ASSERT(variable, fmt, arg...)                            \
  CAM_ULOGM_ASSERT(!!(variable),                                            \
      "[%s](Check): Var (%s) is NULL, message{" fmt "}",                    \
      __FUNCTION__, (#variable), ##arg)

#define BUFFER_CLIENT_NAME "tpi_app"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

TPI_APPNode::TPI_APPNode(const char* name, SFN_HINT typeHint)
  : StreamingFeatureNode(name)
  , mSFNHint(typeHint) {
  TRACE_FUNC_ENTER();
  mTimerIndex = (typeHint == SFN_HINT::PREVIEW) ? 0 : 1;
  TRACE_FUNC_EXIT();
}

TPI_APPNode::~TPI_APPNode() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MVOID TPI_APPNode::setTPIMgr(TPIMgr *tpiMgr) {
  TRACE_FUNC_ENTER();
  mTPIMgr = tpiMgr;
  TRACE_FUNC_EXIT();
}

MVOID TPI_APPNode::addRequestMsg(const RequestPtr &request,
                                 FeaturePipeParam::MSG_TYPE msg) {
  std::lock_guard<std::mutex> lock(mMutex);
  mRequestMsgMap[request->mRequestNo] = msg;
}

FeaturePipeParam::MSG_TYPE TPI_APPNode::popRequestMsg(
  const RequestPtr &request) {
  std::lock_guard<std::mutex> lock(mMutex);
  auto msg = mRequestMsgMap[request->mRequestNo];
  mRequestMsgMap.erase(request->mRequestNo);
  return msg;
}

MBOOL TPI_APPNode::onDataRec(DataID id, const TPIAPPData &data) {
  if (mEnable && data.mRequest->hasRecordOutput()) {
      mRequestsQueue.enque(data, data.getID());
  } else {
      handleData(ID_APP_TO_HELPER,
                  HelperData(HelpReq(FeaturePipeParam::MSG_FRAME_DONE),
                            data.mRequest));
  }
  return MTRUE;
}

MBOOL TPI_APPNode::onDataDisp(DataID id, const TPIAPPData &data) {
  if (mEnable) {
      mRequestsQueue.enque(data, data.getID());
  } else {
      handleData(ID_APP_TO_HELPER,
                 HelperData(HelpReq(FeaturePipeParam::MSG_DISPLAY_DONE),
                            data.mRequest));
  }
  return MTRUE;
}

MBOOL TPI_APPNode::onData(DataID id, const TPIAPPData &data) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC("Frame %d: %s arrived",
              data.mRequest->mRequestNo, ID2Name(id));
  MY_LOGD("%s: Frame %d: %s arrived, hasDisp=%d hasRec=%d",
          getName(), data.mRequest->mRequestNo, ID2Name(id)
          , data.mRequest->hasDisplayOutput()
          , data.mRequest->hasRecordOutput());
  MBOOL ret = MFALSE;
  if (mSFNHint == SFN_HINT::PREVIEW)
      ret = this->onDataDisp(id, data);
  else
      ret = this->onDataRec(id, data);
  TRACE_FUNC_EXIT();
  return ret;
}

IODemand TPI_APPNode::queryIODemand(const IOReqInfo& reqInfo,
                                    const IODemandHint& hint) {
  IODemand demand;
  (void)hint;
  demand.setRun(false);

  return demand;
}

MBOOL TPI_APPNode::onInit() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  StreamingFeatureNode::onInit();
  this->addDataQueue(&mRequestsQueue);
  auto tpioEntry = (mSFNHint == SFN_HINT::PREVIEW) ?
                    TPIOEntry::APP_DISP : TPIOEntry::APP_REC;
  mEnable = mTPIMgr && mPipeUsage.supportTPI(tpioEntry);
  mSupportVssToneMapping = mPipeUsage.supportVssToneMapping();

  if ( mEnable ) {
    mTPIUsage = mPipeUsage.getTPIUsage();
    mTPINodeIO = mTPIUsage.getTPIO(tpioEntry, 0);
    bool pluginInplace = !!(mTPINodeIO.mNodeInfo.mNodeOption
                            & TPI_NODE_OPT_INPLACE);
    if (!pluginInplace) {
      MY_LOGW("%s only support inplace plugin", getName());
      ret = MFALSE;
    } else {
      ret = MTRUE;
    }
  }
  MY_LOGI("%s: initNode enable=%d mgr=%p ret=%d",
           getName(), mEnable, mTPIMgr, ret);

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL TPI_APPNode::onUninit() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  auto tpioEntry = (mSFNHint == SFN_HINT::PREVIEW) ?
                    TPIOEntry::APP_DISP : TPIOEntry::APP_REC;
  MBOOL support = mPipeUsage.supportTPI(tpioEntry);
  if ( support && mTPIMgr ) {
    ret = mTPIMgr->uninitNode(mTPINodeIO.mNodeID);
  }
  MY_LOGI("uninitNode support=%d mgr=%p ret=%d", support, mTPIMgr, ret);
  mTPIMgr = NULL;
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL TPI_APPNode::onNodeStart() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  ret = initPlugin();
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL TPI_APPNode::onNodeStop() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  ret = uninitPlugin();
  TRACE_FUNC_EXIT();
  return ret;
}

void TPI_APPNode::processEnque(uint32_t index) {
  CTM_NODE_SERIAL_POST(_processEnque, index);
}

void TPI_APPNode::_processEnque(uint32_t index) {
  TRACE_FUNC("Waitloop");
  TPIAPPData data = mRequestsQueue[index];
  RequestPtr& request = data.mRequest;
  TRACE_FUNC_ENTER();
  P2_CAM_TRACE_REQ(TRACE_DEFAULT, request);
  CHECK_NULL_ASSERT(request, "%s:sensor(%u)", getName(), mSensorIndex);
  request->mTimer.startTPIAPP(mTimerIndex);
  markNodeEnter(request);
  TRACE_FUNC("Frame %d in APPNode(%s)", request->mRequestNo, getName());
  MBOOL needBypass = request->needTPIBypass();

  MY_LOGD("%s: sensor(%d) Frame %d process start bypass:%d",
          getName(), mSensorIndex, request->mRequestNo, needBypass);
  MBOOL result = process(request, data);
  MY_LOGD("%s: sensor(%d) Frame %d process done in %d ms, result:%d bypass:%d",
          getName(), mSensorIndex, request->mRequestNo,
          request->mTimer.getElapsedEnqueTPIAPP(mTimerIndex),
          result, needBypass);

  markNodeExit(request);
  request->mTimer.stopTPIAPP(mTimerIndex);

  if (mSFNHint == SFN_HINT::PREVIEW) {
    handleData(ID_APP_TO_HELPER,
               HelperData(HelpReq(FeaturePipeParam::MSG_DISPLAY_DONE),
               request));
  } else {
    handleData(ID_APP_TO_HELPER,
               HelperData(HelpReq(FeaturePipeParam::MSG_FRAME_DONE),
                          request));
  }

  freeDataQueue(index);
  TRACE_FUNC_EXIT();
}

MBOOL TPI_APPNode::initPlugin() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  std::string traceName = std::string(getName()) + " initPlugin";
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, traceName.c_str());
  if ( mTPIMgr ) {
    TPI_ConfigInfo config;
    ret = mTPIMgr->initNode(mTPINodeIO.mNodeInfo.mNodeID, config);
  }
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL TPI_APPNode::uninitPlugin() {
    TRACE_FUNC_ENTER();
    MBOOL ret = MFALSE;
    std::string traceName = std::string(getName()) + " uninitPlugin";
    P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, traceName.c_str());
    if ( mTPIMgr ) {
        ret = mTPIMgr->uninitNode(mTPINodeIO.mNodeID);
    }
    P2_CAM_TRACE_END(TRACE_DEFAULT);
    TRACE_FUNC_EXIT();
    return ret;
}

MBOOL TPI_APPNode::process(const RequestPtr &request,
                           const TPIAPPData &data) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  BasicImg mainImg = (mSFNHint == SFN_HINT::PREVIEW)? data.mData.displayImg :
                                                      data.mData.recordImg;
  if (!mainImg.isValid()) {
    MY_LOGD("%s img is invalid",
    (mSFNHint == SFN_HINT::PREVIEW)? "preview" : "record");
    return false;
  }
  int64_t dynamicRangeProfile = mainImg.mStreamInfo.mDynamicRangeProfile;
  IImageBuffer* pMainBuf = mainImg.getBufPtr();
  BasicImg mainTccso;
  IImageBuffer* pMainTccsoBuf = (mainImg.getTccso())?
                                 mainImg.getTccso()->getTccsoImgPtr():
                                 nullptr;

  mainTccso.mBuffer = makeIIBuffer(pMainTccsoBuf);

  if (!pMainBuf || !pMainTccsoBuf) {
    MY_LOGD("no img buffer(%d), or mainTccso buffer(%d)",
             !!pMainBuf, !!pMainTccsoBuf);
    return false;
  }

  BasicImg vssImg = data.mData.vssImg;
  IImageBuffer* pVssBuf = vssImg.getBufPtr();

  BasicImg thumbnailImg = data.mData.thumbnailImg;
  IImageBuffer* pThumbnailBuf = thumbnailImg.getBufPtr();

  auto mainBufferID = (mSFNHint == SFN_HINT::PREVIEW) ?
                          TPI_BUFFER_ID_MTK_OUT_DISPLAY :
                          TPI_BUFFER_ID_MTK_OUT_RECORD;
  auto mainTccsoID = TPI_BUFFER_ID_MTK_TCCSO_1;
  auto vssBufferID = TPI_BUFFER_ID_MTK_OUT_VSS;
  auto thumbnailBufferID = TPI_BUFFER_ID_MTK_OUT_THUMBNAIL;

  TPIRes res;
  PPUtil::IPQInfo_const pqInfo;
  request->getTPIMeta(res);
  res.setTP(mainBufferID, mainImg, pqInfo);
  res.setTP(mainTccsoID, mainTccso, pqInfo);
  res.setTP(vssBufferID, vssImg, pqInfo);
  res.setTP(thumbnailBufferID, thumbnailImg, pqInfo);

  if (mSupportVssToneMapping) {
    BasicImg vssSrcImg = data.mData.dummyVssImg;
    IImageBuffer* pVssSrcBuf = vssSrcImg.getBufPtr();
    BasicImg vssTccso;
    IImageBuffer* pVssTccsoBuf = (vssSrcImg.getTccso())?
                                  vssSrcImg.getTccso()->getTccsoImgPtr():
                                  nullptr;
    vssTccso.mBuffer = makeIIBuffer(pVssTccsoBuf);
    BasicImg thumbnailSrcImg = data.mData.dummyThumbnailImg;
    IImageBuffer* pThumbnailSrcBuf = thumbnailSrcImg.getBufPtr();
    BasicImg thumbnailTccso;
    IImageBuffer* pThumbnailTccsoBuf =
        (thumbnailSrcImg.getTccso())?
        thumbnailSrcImg.getTccso()->getTccsoImgPtr():
        nullptr;
    thumbnailTccso.mBuffer = makeIIBuffer(pThumbnailTccsoBuf);

    MY_LOGD("%s: main buffer=%p (%dx%d), vss src=%p, vss=%p, "
            "thumbnail src=%p, thumbnail=%p, dataspace: %d, tccso: %p, "
            "hdrProfile: %" PRId64,
            getName(), pMainBuf,
            pMainBuf->getImgSize().w, pMainBuf->getImgSize().h,
            pVssSrcBuf, pVssBuf, pThumbnailSrcBuf, pThumbnailBuf,
            pMainBuf->getColorSpace(), pMainTccsoBuf, dynamicRangeProfile);

    auto vssSrcBufferID = TPI_BUFFER_ID_MTK_YUV;
    auto vssTccsoID = TPI_BUFFER_ID_MTK_TCCSO_2;
    auto thumbnailSrcBufferID = TPI_BUFFER_ID_MTK_YUV_2;
    auto thumbnailTccsoID = TPI_BUFFER_ID_MTK_TCCSO_3;

    res.setTP(vssSrcBufferID, vssSrcImg, pqInfo);
    res.setTP(vssTccsoID, vssTccso, pqInfo);
    res.setTP(thumbnailSrcBufferID, thumbnailSrcImg, pqInfo);
    res.setTP(thumbnailTccsoID, thumbnailTccso, pqInfo);
  } else {
    MY_LOGD("%s: main buffer=%p (%dx%d), vss=%p, "
            "thumbnail=%p, dataspace: %d, tccso: %p, "
            "hdrProfile: %" PRId64,
            getName(), pMainBuf,
            pMainBuf->getImgSize().w, pMainBuf->getImgSize().h,
            pVssBuf, pThumbnailBuf,
            pMainBuf->getColorSpace(), pMainTccsoBuf, dynamicRangeProfile);
  }

  TPI_Meta meta[32];
  TPI_Image img[32];
  TPI_EnqueInfo enqueInfo;
  unsigned metaCount = res.getMetaArray(meta, 32);
  unsigned imgCount = res.getImgArray(img, 32);
  dumpLog(request, meta, metaCount, img, imgCount);

  if ( request->needTPIDump() ) {
      dumpData(request, mainImg, "tpi.%s.in", getName());
  }

  request->mTimer.startEnqueTPIAPP(mTimerIndex);
  std::string traceName = (mSFNHint == SFN_HINT::PREVIEW) ?
                           "TPI_APP_P" : "TPI_APP_R";
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, traceName.c_str());
  if ( !request->needTPIBypass(mTPINodeIO.mNodeInfo.mNodeID) ) {
      TPI_Data tpiData;
      enqueInfo.frame = request->mRequestNo;
      enqueInfo.masterID = request->getMasterID().i32();
      enqueInfo.mDynamicRangeProfile = dynamicRangeProfile;
      ret = mTPIMgr->enqueNode(mTPINodeIO.mNodeInfo.mNodeID,
              enqueInfo,
              meta, metaCount, img, imgCount, tpiData);
  }

  P2_CAM_TRACE_END(TRACE_DEFAULT);
  request->mTimer.stopEnqueTPIAPP(mTimerIndex);

  TRACE_FUNC_EXIT();
  return ret;
}


MVOID TPI_APPNode::dumpLog(const RequestPtr &request,
                           TPI_Meta meta[],
                           unsigned metaCount,
                           TPI_Image img[],
                           unsigned imgCount) {
  if ( request->needTPILog() ) {
    MY_LOGD("APP=0x%x imgCount = %d, metaCount = %d",
             mTPINodeIO.mNodeInfo.mNodeID, imgCount, metaCount);
    for ( unsigned i = 0; i < imgCount; ++i ) {
      unsigned stride = 0, bytes = 0;
      MSize size(0, 0);
      IImageBuffer *ptr = img[i].mBufferPtr;
      EImageFormat fmt = eImgFmt_UNKNOWN;
      if ( ptr ) {
        stride = ptr->getBufStridesInBytes(0);
        bytes = ptr->getBufSizeInBytes(0);
        size = ptr->getImgSize();
        fmt = (EImageFormat)ptr->getImgFormat();
      }
      MY_LOGD("img[%d] id:0x%x buffer:%p (%dx%d) fmt=%d(%s) stride=%d bytes=%d",
               i, img[i].mBufferID, ptr, size.w, size.h, fmt, toName(fmt),
               stride, bytes);
    }
    for ( unsigned i = 0; i < metaCount; ++i ) {
      MY_LOGD("meta[%d] id:0x%x meta:%p",
               i, meta[i].mMetaID, meta[i].mMetaPtr);
    }
  }
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
