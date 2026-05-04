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

#include "featurePipe/capture/nodes/MDPNode.h"
//
#include <algorithm>
#include <iomanip>
#include <ios>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>
//
#include "isp_tuning/isp_tuning.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileReadRule.h"
#include "mtkcam-interfaces/utils/exif/DebugExifUtils.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"
#include "mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h"
#include "tuning_mapping/cam_idx_struct_ext.h"
//
#define PIPE_CLASS_TAG "MDPNode"
#define PIPE_TRACE TRACE_MDP_NODE
#include "featurePipe/core/include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_FPIPE);

#if MTK_CAM_NEW_NVRAM_SUPPORT
// #include "mtkcam-core/utils/mapping_mgr/cam_idx_mgr.h"
#endif

using NSCam::TuningUtils::DUMP_FEATURE_CAPTURE;
using NSCam::TuningUtils::DUMP_FEATURE_OFF;
using IImageTransform = NSCam::NSSImager::IImageTransform;

using NSCam::TuningUtils::scenariorecorder::ExecResultInput;

#define FD_TOLERENCE (600000000)
#define DUMP_FILE_NAME_SIZE 1024
namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

MDPNode::MDPNode(NodeID_T nid, const char* name, MINT32 policy, MINT32 priority)
    : CamNodeULogHandler(Utils::ULog::MOD_P2_CAPTURE_FPIPE),
      CaptureFeatureNode(nid, name, 0, policy, priority),
      mImgStream(nullptr) {
  TRACE_FUNC_ENTER();
  this->addWaitQueue(&mRequestPacks);
  mDebugDump = NSCam::Utils::Properties::property_get_int32(
                   "vendor.debug.camera.p2.dump", 0) > 0;
  mDebugDumpFilter = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.p2.dump.filter", 0xFFFF);

#if MTKCAM_TARGET_BUILD_VARIANT != 'u'
  mDebugDumpMDP = MTRUE;
#else
  mDebugDumpMDP = NSCam::Utils::Properties::property_get_int32(
                      "vendor.debug.camera.mdp.dump", 0) > 0;
#endif

  TRACE_FUNC_EXIT();
}

MDPNode::~MDPNode() {
  TRACE_FUNC_ENTER();
  MY_LOGI("(%p) dtor", this);
  TRACE_FUNC_EXIT();
}

MBOOL MDPNode::onData(DataID id, const RequestPtr& pRequest) {
  TRACE_FUNC_ENTER();
  MY_LOGD_IF(mLogLevel, "R/F/S: %d/%d/%d %s arrived", pRequest->getRequestNo(),
             pRequest->getFrameNo(), pRequest->getMainSensorIndex(),
             PathID2Name(id));

  NodeID_T srcNodeId;
  NodeID_T dstNodeId;
  MBOOL ret = GetPath(id, srcNodeId, dstNodeId);

  if (!ret) {
    MY_LOGD("Can not find the path: %d", id);
    return ret;
  }

  if (dstNodeId != NID_MDP && dstNodeId != NID_MDP_B &&
      dstNodeId != NID_MDP_C) {
    MY_LOGE("Unexpected dstNode node: %s", NodeID2Name(dstNodeId));
    return MFALSE;
  }

  if (pRequest->isReadyFor(dstNodeId)) {
    RequestPack pack = {.mNodeId = dstNodeId, .mpRequest = pRequest};
    mRequestPacks.enque(pack);
  }

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID MDPNode::setBufferPool(const std::shared_ptr<CaptureBufferPool>& pool) {
  TRACE_FUNC_ENTER();
  mpBufferPool = pool;
  TRACE_FUNC_EXIT();
}

MBOOL MDPNode::onInit() {
  TRACE_FUNC_ENTER();
  CaptureFeatureNode::onInit();

  for (size_t i = 0; i < mSensorList.size(); i++) {
    MINT32 sensorId = mSensorList[i];
    // create ispHal
    mIspHal[sensorId] = IHalISPAdapter::createInstance(sensorId,
                          CAPTURE_USER_ID);
  }
  // query tuning buffer size
  if (!ISPHalUtility::isTuningSizeConfig()) {
    mtk_isp_buf_info info;
    mIspHal[mSensorList[0]]->queryISPBufferInfo(&info);
    ISPHalUtility::configTuningSize(info);
  }

  mImgStream = IImgStream::createInstance(EIGHTCC("CFP_MDP"));
  if (mImgStream == nullptr) {
    MY_LOGE("create ImgStream failed");
    return MFALSE;
  }
  NSCam::NSImgStream::ImgInitParam imgInitParam;
  imgInitParam.mMaxNumOfInflightRequests = 3;
  imgInitParam.mIsCapture = true;
  if (!mImgStream->init(imgInitParam)) {
    MY_LOGE("init ImgStream failed");
    return MFALSE;
  }

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL MDPNode::onUninit() {
  TRACE_FUNC_ENTER();
  MY_LOGI("(%p) uniqueKey:%d", this, mUsageHint.mPluginUniqueKey);

  if (mImgStream != nullptr) {
    mImgStream->uninit();
    mImgStream = nullptr;
  }

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL MDPNode::onThreadStart() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL MDPNode::onThreadStop() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL MDPNode::onThreadLoop() {
  TRACE_FUNC("Waitloop");
  RequestPack pack;

  if (!waitAllQueue()) {
    return MFALSE;
  }

  if (!mRequestPacks.deque(pack)) {
    MY_LOGE("Request deque out of sync");
    return MFALSE;
  } else if (pack.mpRequest == NULL) {
    MY_LOGE("Request out of sync");
    return MFALSE;
  }

  RequestPtr pRequest = pack.mpRequest;

  TRACE_FUNC_ENTER();

  incExtThreadDependency();
  TRACE_FUNC("Frame %d in MDP", pRequest->getRequestNo());

  if (!pRequest->isCancelled()) {
    onRequestProcess(pack.mNodeId, pRequest);
  } else {
    MY_LOGD("Cancel, R/F/S Num: %d/%d/%d", pRequest->getRequestNo(),
            pRequest->getFrameNo(), pRequest->getMainSensorIndex());
  }

  onRequestFinish(pack.mNodeId, pRequest);
  decExtThreadDependency();
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID MDPNode::onP2SuccessCallback(
  const std::shared_ptr<const ImgParams> rParams) {
  EnquePackage* pPackage = static_cast<EnquePackage*>(rParams->mpCookie);
  pPackage->mTimer.stop();

  MY_LOGI("P2SuccessCallback timeconsuming: %dms",
          pPackage->mTimer.getElapsed());
  sem_post(pPackage->mWait.get());
}

MVOID MDPNode::updateSensorCropRegion(RequestPtr& pRequest, MRect cropRegion) {
  const MINT32 requestNo = pRequest->getRequestNo();
  const MINT32 frameNo = pRequest->getFrameNo();
  const MINT32 sensorId = pRequest->getMainSensorIndex();
  MetadataID_T metaId = MID_MAN_OUT_APP;
  std::shared_ptr<MetadataHandle> metaPtr = pRequest->getMetadata(metaId);
  IMetadata* pMetaPtr = (metaPtr != nullptr) ? metaPtr->native() : nullptr;
  if (pMetaPtr == nullptr) {
    MY_LOGW("failed to get meta, R/F/S Num: %d/%d/%d, metaId:%d", requestNo,
            frameNo, sensorId, metaId);
    return;
  }

  auto updateCropRegion = [&](IMetadata::IEntry& entry, IMetadata* meta) {
    entry.push_back(cropRegion.p.x, Type2Type<MINT32>());
    entry.push_back(cropRegion.p.y, Type2Type<MINT32>());
    entry.push_back(cropRegion.s.w, Type2Type<MINT32>());
    entry.push_back(cropRegion.s.h, Type2Type<MINT32>());
    meta->update(entry.tag(), entry);
  };

  IMetadata::IEntry sensorCropRegionEntry(MTK_MULTI_CAM_SENSOR_CROP_REGION);
  updateCropRegion(sensorCropRegionEntry, pMetaPtr);
  MY_LOGD(
      "update sensor crop region, R/F Num: %d/%d, sensorIndex:%d, metaId:%d, "
      "region:(%d, %d)x(%d, %d)",
      requestNo, frameNo, sensorId, metaId, cropRegion.p.x, cropRegion.p.y,
      cropRegion.s.w, cropRegion.s.h);
}

MBOOL MDPNode::getImgSys(const size_t index,
                         const mcam::IImageBuffer* srcBuf,
                         RequestPtr& pRequest,
                         std::shared_ptr<CaptureFeatureNodeRequest>& pNodeReq,
                         std::shared_ptr<IIBuffer>& tuningBufP2) {
  // Construct tuning statistics + setP2Isp
  {
    mtk::isphal::IspTuningStatisticsP2 tuningStat;
    // [in] P1 statistics buffer
    {}

    // [in] P2 statistics buffer
    {}

    // [out] P2 meta tuning buffer
    mtk::isphal::IspTuningBufferP2 tuningOut;
    {
      MSize imgSysMetaSize =
          MSize(ISPHalUtility::getTuningSize(ISPHalUtility::Imgsys_Meta), 1);
      tuningBufP2 =
        mpBufferPool->getImageBuffer(imgSysMetaSize, eImgFmt_ISP_TUNING);
      mcam::IImageBuffer* bufTuningP2 = tuningBufP2->getBufPtr();
      tuningOut.p2_meta_buffer = ISPHalUtility::toIspHalBuffer(bufTuningP2);
    }

    {
      tuningOut.in_image =
          std::make_pair(ISPHalUtility::toIspHalImageBuffer(srcBuf), 0);

      // set cropinfo according to p1 processing
      tuningOut.p2In_p1Src_CropRzinfo.isFullSize  = true;

      auto SetPQInfo = [&](BufferItem& o, const uint32_t sID,
                           const char* port = "") {
        if (o.mpImageBuffer != nullptr) {
          mtk::isphal::PQInfo info = {
              .CropSize = ISPHalUtility::toIspHalSize(o.mCrop.s),
              .OutSize =
                  ISPHalUtility::toIspHalSize(o.mpImageBuffer->getImgSize()),
              .serial_id = sID,
              .ctrl = mtk::isphal::kIspPQControlModeAuto};
          tuningOut.pq_info.push_back(info);
          MY_LOGD("set %s PQInfo id(%d) crop(%dx%d) out(%dx%d)", port,
                  info.serial_id, info.CropSize.width, info.CropSize.height,
                  info.OutSize.width, info.OutSize.height);
        }
      };

      MBOOL hasSecond = ((index % 2) == 1);
      size_t base = hasSecond ? (index - 1) : index;

      if (mBufferItems[base].mpImageBuffer != nullptr) {
        tuningOut.out_image.push_back(
          std::make_pair(
            ISPHalUtility::toIspHalImageBuffer(
              mBufferItems[base].mpImageBuffer),
          0));
        SetPQInfo(mBufferItems[base], WDMAO_SID, "WDMAO");
      }

      if (hasSecond) {
        if (mBufferItems[base + 1].mpImageBuffer != nullptr) {
          tuningOut.out_image.push_back(
              std::make_pair(ISPHalUtility::toIspHalImageBuffer(
                  mBufferItems[base + 1].mpImageBuffer), 0));
          SetPQInfo(mBufferItems[base + 1], WROTO_SID, "WROTO");
        }
      }
    }

    // meta used to send to setP2ISP
    IMetadata* pIHalMeta = pNodeReq->acquireMetadata(MID_MAN_IN_HAL);
    IMetadata* pIAppMeta = pNodeReq->acquireMetadata(MID_MAN_IN_APP);
    IMetadata* pOHalMeta = pNodeReq->acquireMetadata(MID_MAN_OUT_HAL);
    IMetadata* pOAppMeta = pNodeReq->acquireMetadata(MID_MAN_OUT_APP);

    // camsys meta
    mtk_halisp_metaset camsysIMetaSet(pIAppMeta, pIHalMeta);

    // imgsys meta
    IMetadata appMeta, halMeta;
    mtk_halisp_metaset imgsysIMetaSet(&appMeta, &halMeta);
    trySetMetadata<MUINT8>(imgsysIMetaSet.halMeta, MTK_ISPHAL_IMGO, 0);

    {
      // set swcrop from thirdparty
      IMetadata::IEntry cropEntry = camsysIMetaSet.appMeta->entryFor(
        MTK_POSTPROCDEV_PROCESSED_CROP_INFO);
      MRect swCrop;
      if (cropEntry.count() == 4) {
        swCrop.p.x = cropEntry.itemAt(0, Type2Type<MINT32>());
        swCrop.p.y = cropEntry.itemAt(1, Type2Type<MINT32>());
        swCrop.s.w = cropEntry.itemAt(2, Type2Type<MINT32>());
        swCrop.s.h = cropEntry.itemAt(3, Type2Type<MINT32>());
        MY_LOGI("input sw crop (%d, %d, %dx%d)", swCrop.p.x, swCrop.p.y,
                swCrop.s.w, swCrop.s.h);
        trySetMetadata<MRect>(imgsysIMetaSet.halMeta,
                              MTK_3A_ISP_P2IN_SW_CROP_REGION, swCrop);
      } else if (!cropEntry.isEmpty()) {
        MY_LOGW("get incorrect size of sw crop!(%d)", cropEntry.count());
      }
    }
    mtk_halisp_metaset outMetaSet(pOAppMeta, pOHalMeta);
    mtk_halisp_metaset* outMetaPtr = &outMetaSet;

    bool ret = true;
    {
      CAM_TRACE_BEGIN("p2a:setIsp");
      // SetP2Isp
      mtk::isphal::IspTuningControl tuningControl = {
          .stage = NSIspTuning::EStage_Pure_PQDIP,
          .action = NSIspTuning::EAction_Capture,
          .update_mode = mtk::isphal::kIspUpdateModeAuto};
      const MBOOL isReproc = (pRequest->hasParameter(PID_REPROCESSING)
                              ? (pRequest->getParameter(PID_REPROCESSING) > 0)
                              : MFALSE);
      if (isReproc) {
        tuningControl.update_mode = mtk::isphal::kIspUpdateModeWithoutHistory;
      }
      const MINT32 sensorId = pRequest->getMainSensorIndex();
      MY_LOGD("getImgSysMetaTuning +");
      ret = mIspHal[sensorId]->getImgSysMetaTuning(
          camsysIMetaSet, imgsysIMetaSet, tuningControl, tuningStat, tuningOut,
          outMetaPtr);
      MY_LOGD("getImgSysMetaTuning -");
      CAM_TRACE_END();
    }
    if (!ret) {
      MY_LOGE("fail to set ISP");
      return MFALSE;
    }
  }
  return MTRUE;
}

MBOOL MDPNode::onRequestProcess(NodeID_T nodeId, RequestPtr& pRequest) {
  MINT32 requestNo = pRequest->getRequestNo();
  MINT32 frameNo = pRequest->getFrameNo();
  MINT32 sensorId = pRequest->getMainSensorIndex();
  CAM_TRACE_FMT_BEGIN("mdp:process|r%df%ds%d", requestNo, frameNo, sensorId);
  MY_LOGI("(%d) +, R/F/S Num: %d/%d/%d", nodeId, requestNo, frameNo, sensorId);
  const MBOOL isReproc = (pRequest->hasParameter(PID_REPROCESSING)
                              ? (pRequest->getParameter(PID_REPROCESSING) > 0)
                              : MFALSE);
  const MBOOL isIgnoreCrop =
      (pRequest->hasParameter(PID_IGNORE_CROP)
           ? (pRequest->getParameter(PID_IGNORE_CROP) > 0)
           : MFALSE);
  const MBOOL isCroppedFSYUV =
      (pRequest->hasParameter(PID_CROPPED_FSYUV)
           ? (pRequest->getParameter(PID_CROPPED_FSYUV) > 0)
           : MFALSE);
  const MBOOL disableCrop = (isIgnoreCrop || isCroppedFSYUV);

  MBOOL ret = MTRUE;
  MINT32 iMagicNo = 0;

  mBufferItems.clear();

  std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq =
      pRequest->getNodeRequest(nodeId);

  if (pNodeReq == NULL)
    return MFALSE;

  IMetadata* pInHalMeta = pNodeReq->acquireMetadata(MID_MAN_IN_HAL);
  IMetadata* pInAppMeta = pNodeReq->acquireMetadata(MID_MAN_IN_APP);
  IMetadata* pInDynamicMeta = pNodeReq->acquireMetadata(MID_MAN_IN_P1_DYNAMIC);

  if (pInHalMeta != NULL) {
    tryGetMetadata<MINT32>(pInHalMeta, MTK_P1NODE_PROCESSOR_MAGICNUM, iMagicNo);
  }

  // use IImageTransform to handle image cropping
  std::unique_ptr<IImageTransform, std::function<void(IImageTransform*)>>
      transform(
          IImageTransform::createInstance(PIPE_CLASS_TAG, sensorId,
                                          IImageTransform::OPMode_DisableWPE),
          [](IImageTransform* p) {
            if (p)
              p->destroyInstance();
          });

  if (transform.get() == NULL) {
    MY_LOGE("IImageTransform is NULL, cannot generate output");
    return MFALSE;
  }

  // Input
  BufferID_T uIBufFull = pNodeReq->mapBufferID(TID_MAN_FULL_YUV, INPUT);
  mcam::IImageBuffer* pSrcBuffer = pNodeReq->acquireBuffer(uIBufFull);
  if (pSrcBuffer == NULL) {
    MY_LOGE("no source image!");
    return CAP_BAD_VALUE;
  }

  // to prevent last node using CPU to write this buffer don't flush cache
  pSrcBuffer->syncCache(mcam::eCACHECTRL_FLUSH);

  // Output
  std::ostringstream oss;
  oss << "Resized(0) ignoreCrop(" << isIgnoreCrop << ") CroppedFSYUV("
      << isCroppedFSYUV << ") masterId(" << sensorId
      << ") R/F/M:" << pRequest->getRequestNo() << "/" << pRequest->getFrameNo()
      << "/" << iMagicNo;

  std::shared_ptr<CropCalculator::Factor> pFactor =
      mpCropCalculator->getFactor(pInAppMeta, pInHalMeta, sensorId);

  // the larger size has higher priority
  const TypeID_T typeIds[] = {
      TID_JPEG,     TID_MAN_CROP1_YUV, TID_MAN_CROP2_YUV, TID_MAN_CROP3_YUV,
      TID_POSTVIEW, TID_THUMBNAIL,     TID_MAN_CLEAN,     TID_MAN_BOKEH,
  };

  MINT32 index = 0;
  MSize bufOriSize = MSize(0, 0);
  std::vector<std::unique_ptr<IHolder>> mpHolders;

  for (TypeID_T typeId : typeIds) {
    BufferID_T bufId = pNodeReq->mapBufferID(typeId, OUTPUT);
    if (bufId == NULL_BUFFER)
      continue;

    mcam::IImageBuffer* pDstBuffer = pNodeReq->acquireBuffer(bufId);
    if (pDstBuffer == NULL)
      continue;

    BufferItem rItem;
    if ((typeId == TID_JPEG) || (typeId == TID_MAN_CROP1_YUV)) {
      rItem.mIsMainImage = MTRUE;
    }
    rItem.mpImageBuffer = pDstBuffer;
    rItem.mTransform = pNodeReq->getImageTransform(bufId);
    rItem.mTypeId = typeId;

    MSize dstSize = pDstBuffer->getImgSize();
    if (rItem.mTransform & eTransform_ROT_90)
      dstSize = MSize(dstSize.h, dstSize.w);

    MRect& crop = rItem.mCrop;
    MRect srcCropRegion(MPoint(0, 0), MSize(0, 0));
    bool isSourceCropped = false;
    if (pInAppMeta != NULL) {
      IMetadata::IEntry entry =
        pInAppMeta->entryFor(MTK_CONTROL_CAPTURE_REPROCESS_CROP);

      if (!entry.isEmpty()) {
        srcCropRegion.p.x = entry.itemAt(0, Type2Type<int32_t>());
        srcCropRegion.p.y = entry.itemAt(1, Type2Type<int32_t>());
        srcCropRegion.s.w = entry.itemAt(2, Type2Type<int32_t>());
        srcCropRegion.s.h = entry.itemAt(3, Type2Type<int32_t>());
        isSourceCropped = true;
        MY_LOGD_IF(mLogLevel, "set cropRegion from srcCrop tag");
      }
    }
    if (disableCrop) {  // disable cropping
      CropCalculator::evaluate(pSrcBuffer->getImgSize(), dstSize, crop);
    } else if (isReproc || isSourceCropped) {  // reproc with cropping
      MSize inFullSize = pSrcBuffer->getImgSize();
      srcCropRegion =
          isSourceCropped ? srcCropRegion : MRect(inFullSize.w, inFullSize.h);
      CropCalculator::evaluate(pSrcBuffer->getImgSize(), dstSize,
                               srcCropRegion, crop);
    } else {
      mpCropCalculator->evaluate(pFactor, dstSize, crop);
    }

    rItem.mRound = index / 2;

#if MTKCAM_EARLY_FLIP_SUPPORT == 1
    // Do the un-flip in MDP
    auto doUnflipInMDP = [&](MUINT32& trans, MINT32 dvOri) -> MVOID {
      if (dvOri == 270) {
        MY_LOGD("dvOri %d, Capture vertical", dvOri);
        trans |= eTransform_FLIP_V;
      } else if (dvOri == 90) {
        MY_LOGD("dvOri %d, Capture vertical", dvOri);
        trans &= ~eTransform_FLIP_V;
      } else if (dvOri == 180) {
        MY_LOGD("dvOri %d, Capture horizontal", dvOri);
        trans |= eTransform_FLIP_H;
      } else if (dvOri == 0) {
        MY_LOGD("dvOri %d, Capture horizontal", dvOri);
        trans &= ~eTransform_FLIP_H;
      }
    };
    MBOOL bFullByImg3o = (pRequest->hasFeature(FID_NR) &&
                          (pRequest->getActiveFrameCount() == 1)) ||
                         (pRequest->hasFeature(FID_MFNR) &&
                          (pRequest->getActiveFrameCount() > 1));
    if (!bFullByImg3o &&
        ((typeId == TID_JPEG || typeId == TID_MAN_CROP1_YUV ||
          typeId == TID_MAN_CROP2_YUV || typeId == TID_MAN_CROP3_YUV))) {
      MINT32 jpegFlipProp = Utils::Properties::property_get_int32(
          "vendor.debug.camera.Jpeg.flip", 0);
      MINT32 jpegFlip = 0;
      if (!tryGetMetadata<MINT32>(pInAppMeta,
                                  MTK_CONTROL_CAPTURE_JPEG_FLIP_MODE, jpegFlip))
        MY_LOGD("cannot get MTK_CONTROL_CAPTURE_JPEG_FLIP_MODE");
      if (jpegFlip || jpegFlipProp) {
        MINT32 jpegOri = 0;
        tryGetMetadata<MINT32>(pInAppMeta, MTK_JPEG_ORIENTATION, jpegOri);
        MY_LOGD("before trans 0x%u", rItem.mTransform);
        doUnflipInMDP(rItem.mTransform, jpegOri);
        MY_LOGD("after trans 0x%u", rItem.mTransform);
      }
    }
#endif

    oss << ", Type(" << TypeID2Name(typeId) << ") Rot(" << rItem.mTransform
        << ") Crop(" << crop.p.x << "," << crop.p.y << ")(" << crop.s.w << "x"
        << crop.s.h << ") Size(" << pDstBuffer->getImgSize().w << "x"
        << pDstBuffer->getImgSize().h << ") Cap(" << rItem.mIsMainImage << ")";

    // Second-round(1) mdp might use the first-round(0) output
    if (rItem.mRound > 0) {
      for (MINT32 i = index - 1; i >= 0; i--) {
        const BufferItem& rCandidate = mBufferItems[i];
        if (rItem.mRound <= rCandidate.mRound)
          continue;

        if (rCandidate.mTransform != 0)
          continue;

        auto fmt = rCandidate.mpImageBuffer->getImgFormat();
        if (isHalAfbcFormat(static_cast<EImageFormat>(fmt)))
          continue;

        const MSize& srcSize = rCandidate.mpImageBuffer->getImgSize();
        if (srcSize.w < dstSize.w || srcSize.h < dstSize.h)
          continue;

        rItem.mpSourceBuffer = rCandidate.mpImageBuffer;
        MY_LOGD("Copy candidate: Index(%d) Ptr(%p)", index,
                rItem.mpSourceBuffer);
        break;
      }

      // Use output buffer by privous round only if they have the same source
      // buffer
      if (index % 2 == 1) {
        BufferItem& rFirst = mBufferItems[index - 1];

        MY_LOGD("Copy candidate: Index(%d) Ptr(%p), Index(%d) Ptr(%p)",
                index - 1, rFirst.mpImageBuffer, index, rItem.mpImageBuffer);

        if (rFirst.mpSourceBuffer == NULL || rItem.mpSourceBuffer == NULL ||
            rFirst.mpSourceBuffer != rItem.mpSourceBuffer) {
          rFirst.mpSourceBuffer = NULL;
          rItem.mpSourceBuffer = NULL;
        }
      }
    }

    // output buffer no need to fulfill
    const MBOOL isForceMargin =
        (NSCam::Utils::Properties::property_get_int32(
             "vendor.debug.camera.p2capture.forceMargin", 0) > 0);
    MBOOL isSetNoMargin = MTRUE;
    if (pInAppMeta != NULL) {
      tryGetMetadata<MINT32>(pInAppMeta, MTK_CONTROL_CAPTURE_YUV_NO_MARGIN,
                             isSetNoMargin);
    }
    if ((!isSetNoMargin || isForceMargin) && pRequest->isTargetBuffer(bufId)) {
      MY_LOGD(
          "buffer Id(%d) is target buffer, setNoMargin(%d), forceMargin(%d)",
          bufId, isSetNoMargin, isForceMargin);
      MSize cropSize = crop.s;
      if (rItem.mTransform & eTransform_ROT_90) {
        std::swap(cropSize.w, cropSize.h);
      }
      mpHolders.push_back(
          IHolder::createResizerInstance(rItem.mpImageBuffer, cropSize));
      updateSensorCropRegion(pRequest, crop);
    }
    mBufferItems.emplace_back(std::move(rItem));
    index++;
  }

  MY_LOGD("%s", oss.str().c_str());

  if (pSrcBuffer == NULL || mBufferItems.size() == 0) {
    MY_LOGE("wrong mdp in/out: src %p, dst count %zu", pSrcBuffer,
            mBufferItems.size());
    return CAP_BAD_VALUE;
  }

  if (mpFdReader == NULL)
    mpFdReader = IFDContainer::createInstance(
        LOG_TAG, mUsageHint.mIsHidlIsp ? IFDContainer::eFDContainer_ISP_Opt_Read
                                       : IFDContainer::eFDContainer_Opt_Read);

  MINT64 p1timestamp = 0;
  if (!tryGetMetadata<MINT64>(pInHalMeta, MTK_P1NODE_FRAME_START_TIMESTAMP,
                              p1timestamp))
    MY_LOGD("Can't get p1timestamp meta");

  // Lock FD Data
  vector<FD_DATATYPE*> vFdData =
      mpFdReader->queryLock(p1timestamp - FD_TOLERENCE, p1timestamp);
  {
    FD_DATATYPE* pFdData = NULL;
    FD_DATATYPE fdData;

    if (vFdData.empty()) {
      MY_LOGD("There is no face at ts:%" PRId64 "", p1timestamp);
      if (mLogLevel)
        mpFdReader->dumpInfo();
    } else {
      pFdData = vFdData.back();
      auto& activeArray = mpCropCalculator->getActiveArray(sensorId);
      if (pFactor->mSensorSize != activeArray.s) {
        MY_LOGD("Active Array(%d,%d)(%dx%d) Sensor Size(%dx%d)",
                activeArray.p.x, activeArray.p.y, activeArray.s.w,
                activeArray.s.h, pFactor->mSensorSize.w,
                pFactor->mSensorSize.h);

        // clone
        MtkCameraFaceMetadata* pDetectedFaces = &pFdData->facedata;
        MtkCameraFaceMetadata* pCloneDetectedFaces = &fdData.facedata;

        // copy to clone fdData
        pCloneDetectedFaces->number_of_faces = pDetectedFaces->number_of_faces;
        MY_LOGD("number_of_faces %d", pCloneDetectedFaces->number_of_faces);
        for (size_t i = 0; i < pCloneDetectedFaces->number_of_faces; i++) {
          pCloneDetectedFaces->faces[i].rect[0] =
              pDetectedFaces->faces[i].rect[0] << 1;
          pCloneDetectedFaces->faces[i].rect[1] =
              pDetectedFaces->faces[i].rect[1] << 1;
          pCloneDetectedFaces->faces[i].rect[2] =
              pDetectedFaces->faces[i].rect[2] << 1;
          pCloneDetectedFaces->faces[i].rect[3] =
              pDetectedFaces->faces[i].rect[3] << 1;
        }
        // pointer to clone fdData
        pFdData = &fdData;
      }
    }

    MINT32 iTimestamp = 0;
    MINT32 iRealLv = 0;
    MINT32 iIsoValue = 0;
    if (pInHalMeta) {
      tryGetMetadata<MINT32>(pInHalMeta, MTK_PIPELINE_UNIQUE_KEY, iTimestamp);
      tryGetMetadata<MINT32>(pInHalMeta, MTK_REAL_LV, iRealLv);
      tryGetMetadata<MINT32>(pInDynamicMeta, MTK_SENSOR_SENSITIVITY, iIsoValue);
    }

    for (size_t i = 0, n = mBufferItems.size(); i < n; i++) {
      oss.str("");
      BufferItem& item = mBufferItems[i];

      MBOOL hasSource = item.mpSourceBuffer != NULL;
      if (hasSource) {
        CropCalculator::evaluate(item.mpSourceBuffer->getImgSize(),
                                 item.mpImageBuffer->getImgSize(), item.mCrop);
      }

      if (oss.str().length() > 0)
        MY_LOGD("%s", oss.str().c_str());
      //
      MBOOL bNeedDump = this->needToDump(pRequest);
      if (i % 2 == 1 || i + 1 == n) {
        MBOOL hasSecond = i % 2 == 1;
        size_t base = hasSecond ? i - 1 : i;
        mcam::IImageBuffer* srcBuf =
            hasSource ? mBufferItems[base].mpSourceBuffer : pSrcBuffer;

        std::shared_ptr<IIBuffer> tuningBuf;
        auto ret = getImgSys(i, srcBuf, pRequest, pNodeReq, tuningBuf);
        if (!ret) {
          MY_LOGF("R/F/S Num: %d/%d/%d, getImgsys failed!",
                  pRequest->getRequestNo(), pRequest->getFrameNo(),
                  pRequest->getMainSensorIndex());
          return CAP_BAD_VALUE;
        }

        // ImgParams generate
        ImgParamsGenerator imgParamsGen =
            ImgParamsGenerator(NSImgStream::IMG_SCENARIO_NORMAL);

        // add inputs
        imgParamsGen.addInput(NSImgStream::IMG_PORT_PIMGI, srcBuf);
        imgParamsGen.addInput(NSImgStream::IMG_PORT_METAI,
                              tuningBuf->getBufPtr());

        // add outputs
        auto AddOutput = [&](NSImgStream::IMG_PORT port, BufferItem& o) {
          if (o.mpImageBuffer != nullptr)
            imgParamsGen.addOutput(port, o.mpImageBuffer, o.mCrop,
                                   o.mTransform);
        };

        AddOutput(NSImgStream::IMG_PORT_WDMAO, mBufferItems[base]);
        if (hasSecond) {
          AddOutput(NSImgStream::IMG_PORT_WROTO, mBufferItems[base + 1]);
        }
        imgParamsGen.addExtraParam(
          NSImgStream::IMG_EXTRA_PARAM_ID_PQ_PORT_INFO,
          ExtraParamStruct{
              .mPQPortInfo.mWdmaoPQIdx = static_cast<MUINT32>(WDMAO_SID),
              .mPQPortInfo.mWdmaoUserString =
                (mBufferItems[base].mIsMainImage) ? EIGHTCC("MainImg").u64()
                                                  : 0,
              .mPQPortInfo.mWrotoPQIdx = static_cast<MUINT32>(WROTO_SID),
              .mPQPortInfo.mWrotoUserString = hasSecond ?
                ((mBufferItems[base + 1].mIsMainImage) ?
                  EIGHTCC("MainImg").u64() : 0) : 0});

        ImgParamsGenerator::FrameInfo info = {
          .SensorId = sensorId,
          .Stage = NSIspTuning::EStage_Pure_PQDIP,
          .HalMeta = pInHalMeta };
        auto dumpFlag = bNeedDump ? DUMP_FEATURE_CAPTURE : DUMP_FEATURE_OFF;
        imgParamsGen.setInfo(info, dumpFlag);
        std::shared_ptr<ImgParams> imgParams = std::make_shared<ImgParams>();
        ret = imgParamsGen.generate(imgParams);
        if (!ret) {
          MY_LOGF("R/F/S Num: %d/%d/%d, create ImgParams failed!",
                  pRequest->getRequestNo(), pRequest->getFrameNo(),
                  pRequest->getMainSensorIndex());
          return CAP_BAD_VALUE;
        }
        // callbacks
        EnquePackage* pPackage = new EnquePackage();
        pPackage->mWait = std::make_shared<sem_t>();
        sem_init(pPackage->mWait.get(), 0, 0);
        imgParams->mHWSharing = true;
        imgParams->mpfnCB = onP2SuccessCallback;
        imgParams->mpCookie = reinterpret_cast<MVOID*>(pPackage);
        imgParams->mFps = 0;
        dumpImgParams(imgParams);
        // enque
        pPackage->mTimer.start();
        CAM_TRACE_BEGIN("PQ_DIP:execute");
        {
          MY_LOGD("enque imgStream +");
          ret = mImgStream->enque(imgParams);
          MY_LOGD("enque imgStream -");
          if (!ret) {
            MY_LOGF("R/F/S Num: %d/%d/%d, enque ImgParams failed!",
                    pRequest->getRequestNo(), pRequest->getFrameNo(),
                    pRequest->getMainSensorIndex());
            if (pPackage != NULL)
              delete pPackage;
            return CAP_BAD_VALUE;
          }
        }
        sem_wait(pPackage->mWait.get());
        CAM_TRACE_END();

        if (bNeedDump) {
          // dump source
          if (mBufferItems[base].mRound == 0) {
            DumpData dumpData = DumpData(eModule::kDEBUGPORT,
                                         NSIspTuning::EStage_Pure_PQDIP,
                                         sensorId);
            dumpData.mDebugStr = std::string("MDP_IN_TID_MAN_FULL_YUV");
            CaptureNddProvider::dump(PIPE_CLASS_TAG, *pInHalMeta, pSrcBuffer,
                                     dumpData);
          }
        }

        delete pPackage;
      }
    }
  }
  mpFdReader->queryUnlock(vFdData);

  MY_LOGI("(%d) -, R/F/S Num: %d/%d/%d", nodeId, requestNo, frameNo, sensorId);

  if (nodeId == NID_MDP) {
    for (size_t i = 0; i < mBufferItems.size(); i++) {
      const BufferItem& item = mBufferItems[i];
      mcam::IImageBuffer* pImgBuf = item.mpImageBuffer;

      DumpData dumpData =
          DumpData((i % 2 == 0) ? eModule::kWDMAO : eModule::kWROTO,
                   NSIspTuning::EStage_Pure_PQDIP, sensorId);
      dumpData.mIsMainImg = item.mIsMainImage;
      CaptureNddProvider::dump(PIPE_CLASS_TAG, *pInHalMeta, pImgBuf, dumpData);

      // Legacy Standard case dump
      if (mDebugDump) {
        MINT32 iUniqueKey = 0;
        tryGetMetadata<MINT32>(pInHalMeta, MTK_PIPELINE_UNIQUE_KEY, iUniqueKey);
        TuningUtils::FILE_DUMP_NAMING_HINT hint;
        hint.UniqueKey = iUniqueKey;
        hint.RequestNo = pRequest->getRequestNo();
        hint.FrameNo = pRequest->getFrameNo();

        extract_by_SensorOpenId(&hint, sensorId);
        std::string str;

        if (i > 1) {
            if (str.length() != 0)
                str += "-";

            str += std::to_string((i / 2));
        }

        const char* pStr = str.c_str();
        TuningUtils::YUV_PORT port = (i % 2 == 0) ?
            TuningUtils::YUV_PORT_DP0 : TuningUtils::YUV_PORT_DP1;
        LegacyDump::DumpYuvBuffer(pImgBuf, port, hint, pStr);
      }

      if (dumpData.mIsMainImg) {
        ExecResultInput resultParam = {};
        resultParam.staticInfo.sensorId = sensorId;
        resultParam.staticInfo.moduleId =
          NSCam::Utils::ULog::MOD_P2_CAPTURE_FPIPE;
        resultParam.stageId = NSIspTuning::EStage_Pure_PQDIP;
        resultParam.decisionType =
          NSCam::TuningUtils::scenariorecorder::DECISION_NORMAL_DATA_DUMP;
        resultParam.writeToHeadline = false;
        resultParam.isCapture = true;
        WRITE_EXECUTION_LOG_INTO_FILE(pInHalMeta, resultParam,
          "Output(%s) crop region (%d, %d, %dx%d)",
          TypeID2Name(item.mTypeId),
          item.mCrop.p.x, item.mCrop.p.y,
          item.mCrop.s.w, item.mCrop.s.h);
      }
    }
  }

  CAM_TRACE_FMT_END();
  return ret;
}

MVOID MDPNode::onRequestFinish(NodeID_T nodeId, RequestPtr& pRequest) {
  pRequest->decNodeReference(nodeId);

  if (nodeId == NID_MDP &&
      pRequest->getParameter(PID_ENABLE_NEXT_CAPTURE) > 0) {
    if (pRequest->getParameter(PID_THUMBNAIL_TIMING) ==
        NSPipelinePlugin::eTiming_MDP) {
      if (pRequest->mpCallback != NULL) {
        MY_LOGD("Notify next capture");
        pRequest->mpCallback->onContinue(pRequest);
      } else {
        MY_LOGW("have no request callback instance!");
      }
    }
  }

  dispatch(pRequest, nodeId);
}

MERROR MDPNode::evaluate(NodeID_T nodeId, CaptureFeatureInferenceData& rInfer) {
  auto& srcData = rInfer.getSharedSrcData();
  auto& dstData = rInfer.getSharedDstData();
  auto& features = rInfer.getSharedFeatures();
  auto& metadatas = rInfer.getSharedMetadatas();

  MERROR status = CAP_OK;
  if (nodeId == NID_MDP) {
    CaptureFeatureInferenceData::SrcData src_0;
    src_0.mTypeId = TID_MAN_FULL_YUV;
    src_0.mSizeId = SID_FULL;
    src_0.mSize = rInfer.getSize(TID_MAN_FULL_YUV);
    src_0.setFormat(rInfer.getFormat(TID_MAN_FULL_YUV));
    src_0.setAllFmtSupport(MTRUE);
    srcData.emplace_back(std::move(src_0));

    // THUMBNAIL might have no any MDP feature
    {
      CaptureFeatureInferenceData::DstData dst_1;
      dst_1.mTypeId = TID_THUMBNAIL;
      dstData.emplace_back(std::move(dst_1));

      if (!rInfer.addNodeIO(nodeId, srcData, dstData, metadatas, features))
        status = CAP_BAD_VALUE;
      dstData.clear();
    }

    bool mDebugMDPNode = NSCam::Utils::Properties::property_get_int32(
                             "vendor.debug.camera.debug.mpdnode", 0) > 0;
    if (mDebugMDPNode)
      features.push_back(FID_DRE);

    // CROP1/CROP2 might have DRE feature
    {
      CaptureFeatureInferenceData::DstData dst_2;
      dst_2.mTypeId = TID_MAN_CROP1_YUV;
      dstData.emplace_back(std::move(dst_2));

      CaptureFeatureInferenceData::DstData dst_3;
      dst_3.mTypeId = TID_MAN_CROP2_YUV;
      dstData.emplace_back(std::move(dst_3));

      CaptureFeatureInferenceData::DstData dst_4;
      dst_4.mTypeId = TID_MAN_CROP3_YUV;
      dstData.emplace_back(std::move(dst_4));

      if (!rInfer.addNodeIO(nodeId, srcData, dstData, metadatas, features))
        status = CAP_BAD_VALUE;
      dstData.clear();
    }

    CaptureFeatureInferenceData::DstData dst_5;
    dst_5.mTypeId = TID_JPEG;
    dstData.emplace_back(std::move(dst_5));

    if (rInfer.mThumbnailTiming.test(NSPipelinePlugin::eTiming_MDP)) {
      CaptureFeatureInferenceData::DstData dst_6;
      dst_6.mTypeId = TID_POSTVIEW;
      dstData.emplace_back(std::move(dst_6));
    }

  } else if (nodeId == NID_MDP_B) {
    CaptureFeatureInferenceData::SrcData src_0;
    src_0.mTypeId = TID_MAN_FULL_YUV;
    src_0.mSizeId = SID_FULL;
    src_0.mSize = rInfer.getSize(TID_MAN_FULL_YUV);
    src_0.setFormat(rInfer.getFormat(TID_MAN_FULL_YUV));
    src_0.setAllFmtSupport(MTRUE);
    srcData.emplace_back(std::move(src_0));

    CaptureFeatureInferenceData::DstData dst_1;
    dst_1.mTypeId = TID_MAN_BOKEH;
    dstData.emplace_back(std::move(dst_1));

  } else if (nodeId == NID_MDP_C) {
    CaptureFeatureInferenceData::SrcData src_0;
    src_0.mTypeId = TID_MAN_FULL_YUV;
    src_0.mSizeId = SID_FULL;
    src_0.mSize = rInfer.getSize(TID_MAN_FULL_YUV);
    src_0.setFormat(rInfer.getFormat(TID_MAN_FULL_YUV));
    src_0.setAllFmtSupport(MTRUE);
    srcData.emplace_back(std::move(src_0));

    CaptureFeatureInferenceData::DstData dst_1;
    dst_1.mTypeId = TID_MAN_CLEAN;
    dstData.emplace_back(std::move(dst_1));

  } else {
    MY_LOGE("Unknow id:%d for MDPNode", nodeId);
    return CAP_BAD_VALUE;
  }

  metadatas.push_back(MID_MAN_IN_P1_DYNAMIC);
  metadatas.push_back(MID_MAN_IN_APP);
  metadatas.push_back(MID_MAN_IN_HAL);
  metadatas.push_back(MID_MAN_OUT_APP);
  metadatas.push_back(MID_MAN_OUT_HAL);

  if (!rInfer.addNodeIO(nodeId, srcData, dstData, metadatas, features))
    status = CAP_BAD_VALUE;

  return status;
}
}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
