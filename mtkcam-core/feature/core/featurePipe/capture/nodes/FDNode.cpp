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

#include "featurePipe/capture/nodes/FDNode.h"
//
#include <memory>
#include <utility>
//
#include "mtkcam-core/utils/SImager/IImageTransform.h"
#include "mtkcam-interfaces/utils/hw/HwTransform.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
//
#define PIPE_CLASS_TAG "FDNode"
#define PIPE_TRACE TRACE_FD_NODE
#include "featurePipe/core/include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_FPIPE);

#define FD_FACE_NUM (15)
#define FD_WORKING_BUF_SIZE (1024 * 1024 * 4)
#define FD_PURE_Y_BUF_SIZE (640 * 480 * 3 / 2)

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

FDNode::FDNode(NodeID_T nid, const char* name, MINT32 policy, MINT32 priority)
    : CamNodeULogHandler(Utils::ULog::MOD_P2_CAPTURE_FPIPE),
      CaptureFeatureNode(nid, name, 0, policy, priority),
      mpFDHalObj(NULL),
      mpFDWorkingBuffer(NULL),
      mpPureYBuffer(NULL),
      mpDetectedFaces(NULL) {
  TRACE_FUNC_ENTER();
  this->addWaitQueue(&mRequests);
  TRACE_FUNC_EXIT();
}

FDNode::~FDNode() {
  TRACE_FUNC_ENTER();
  MY_LOGI("(%p) dtor", this);
  TRACE_FUNC_EXIT();
}

MBOOL FDNode::onData(DataID id, const RequestPtr& pRequest) {
  TRACE_FUNC_ENTER();
  MY_LOGD_IF(mLogLevel, "Frame %d: %s arrived", pRequest->getRequestNo(),
             PathID2Name(id));

  MBOOL ret = MTRUE;
  mRequests.enque(pRequest);

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL FDNode::onInit() {
  TRACE_FUNC_ENTER();
  CaptureFeatureNode::onInit();

  mpDetectedFaces = new MtkCameraFaceMetadata();
  if (NULL != mpDetectedFaces) {
    mpDetectedFaces->number_of_faces = 0;
  } else {
    MY_LOGE("fail to allocate face metadata!");
    return CAP_UNKNOWN_ERROR;
  }

  MINT32 bNeedEarlyAlloc = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.fdnode.early.alloc", 0);
  if (bNeedEarlyAlloc) {
    mpFDWorkingBuffer = new unsigned char[FD_WORKING_BUF_SIZE];
    mpPureYBuffer = new unsigned char[FD_PURE_Y_BUF_SIZE];
    if (mpFDWorkingBuffer == NULL || mpPureYBuffer == NULL) {
      MY_LOGE("fail to allocate working buffer!");
      return CAP_UNKNOWN_ERROR;
    }
  }

  mpFDHalObj = halFDBase::createInstance(HAL_FD_OBJ_FDFT_SW);
  if (mpFDHalObj == NULL) {
    MY_LOGE("fail to create FD instance!");
    return CAP_UNKNOWN_ERROR;
  }

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL FDNode::onUninit() {
  TRACE_FUNC_ENTER();
  MY_LOGI("(%p) uniqueKey:%d", this, mUsageHint.mPluginUniqueKey);

  if (mpFDHalObj != NULL) {
    mpFDHalObj->destroyInstance();
    mpFDHalObj = NULL;
  }

  if (mpFDWorkingBuffer != NULL) {
    delete mpFDWorkingBuffer;
    mpFDWorkingBuffer = NULL;
  }

  if (mpPureYBuffer != NULL) {
    delete mpPureYBuffer;
    mpPureYBuffer = NULL;
  }

  if (mpDetectedFaces != NULL) {
    delete mpDetectedFaces;
    mpDetectedFaces = NULL;
  }

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL FDNode::onThreadStart() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL FDNode::onThreadStop() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL FDNode::onThreadLoop() {
  TRACE_FUNC_ENTER();
  if (!waitAllQueue()) {
    TRACE_FUNC("Wait all queue exit");
    return MFALSE;
  }

  RequestPtr pRequest;
  if (!mRequests.deque(pRequest)) {
    MY_LOGE("Request deque out of sync");
    return MFALSE;
  } else if (pRequest == NULL) {
    MY_LOGE("Request out of sync");
    return MFALSE;
  }

  { onRequestProcess(pRequest); }
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL FDNode::onRequestProcess(RequestPtr& pRequest) {
  MINT32 requestNo = pRequest->getRequestNo();
  MINT32 frameNo = pRequest->getFrameNo();
  MINT32 sensorId = pRequest->getMainSensorIndex();
  CAM_TRACE_FMT_BEGIN("fd:process|r%df%ds%d", requestNo, frameNo, sensorId);
  MY_LOGD("+, R/F/S Num: %d/%d/%d", requestNo, frameNo, sensorId);
  //
  if (pRequest->isCancelled()) {
    MY_LOGD("Cancel, R/F/S Num: %d/%d/%d", requestNo, frameNo, sensorId);
    pRequest->decNodeReference(getNodeID());
    dispatch(pRequest);
    return MTRUE;
  }
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq =
      pRequest->getNodeRequest(NID_FD);
  if (pNodeReq == NULL) {
    MY_LOGE("should not be here if no node request");
    return MFALSE;
  }

  // [1] acquire the FD buffer whose width must be not more than 640
  mcam::IImageBuffer* pInBuffer = NULL;
  BufferID_T uFDBuffer = pNodeReq->mapBufferID(TID_MAN_FD_YUV, INPUT);
  if (uFDBuffer != NULL_BUFFER)
    pInBuffer = pNodeReq->acquireBuffer(uFDBuffer);
  if (pInBuffer == NULL) {
    MY_LOGE("cannot acquire FD buffer!");
    return MFALSE;
  }

  IMetadata* pAppMeta = pNodeReq->acquireMetadata(MID_MAN_IN_APP);
  MINT32 jpegOrientation;
  if (!tryGetMetadata<MINT32>(pAppMeta, MTK_JPEG_ORIENTATION,
                              jpegOrientation)) {
    MY_LOGE("cannot find MTK_JPEG_ORIENTATION in APP metadata, pAppMeta:%p",
            pAppMeta);
    return MFALSE;
  }

  IMetadata* pHalMeta = pNodeReq->acquireMetadata(MID_MAN_IN_HAL);
  MINT32 sensorMode;
  if (!tryGetMetadata<MINT32>(pHalMeta, MTK_P1NODE_SENSOR_MODE, sensorMode)) {
    MY_LOGE("cannot find MTK_P1NODE_SENSOR_MODE in HAL metadata, pHalMeta:%p",
            pHalMeta);
    return MFALSE;
  }

  NSCamHW::HwTransHelper hwTransHelper(sensorId);
  NSCamHW::HwMatrix active2TGMatrix;
  if (!hwTransHelper.getMatrixFromActive(sensorMode, active2TGMatrix)) {
    MY_LOGW(
        "failed to create instance, can not get active2TGMatrix, sensorMode:%d",
        sensorMode);
    return MFALSE;
  }

  MSize fdSize = pInBuffer->getImgSize();
  if (fdSize.w > 640) {
    MY_LOGE("can not support the buffer size(%dx%d)", fdSize.w, fdSize.h);
    return MFALSE;
  }

  // [2] FD init
  if (mpFDWorkingBuffer == NULL) {
    mpFDWorkingBuffer = new unsigned char[FD_WORKING_BUF_SIZE];
    MY_LOGD("Allocate FD working buffer!");
  }
  int ret = mpFDHalObj->halFDInit(fdSize.w, fdSize.h, mpFDWorkingBuffer,
                                  FD_WORKING_BUF_SIZE, 1, HAL_FD_MODE_MANUAL);

  if (ret) {
    MY_LOGE("fail to init FD object!");
    return MFALSE;
  }

  // [3] extract pure Y buffer
  if (mpPureYBuffer == NULL) {
    mpPureYBuffer = new unsigned char[FD_PURE_Y_BUF_SIZE];
    MY_LOGD("Allocate PureY working buffer!");
  }
  mpFDHalObj->halFDYUYV2ExtractY(mpPureYBuffer,
    reinterpret_cast<MUINT8*>(pInBuffer->getBufVA(0)), fdSize.w, fdSize.h);

  struct FD_Frame_Parameters param;
  param.pScaleImages = NULL;
  // on FD HW Version above 4.2
  param.pRGB565Image = reinterpret_cast<MUINT8*>(pInBuffer->getBufVA(0));
  param.pPureYImage = mpPureYBuffer;
  param.pImageBufferVirtual = reinterpret_cast<MUINT8*>(pInBuffer->getBufVA(0));
  param.pImageBufferPhyP0 = NULL;
  param.pImageBufferPhyP1 = NULL;
  param.pImageBufferPhyP2 = NULL;
  param.pImageBufferY = reinterpret_cast<MUINT8*>(pInBuffer->getBufVA(0));
  param.pImageBufferUV20 = reinterpret_cast<MUINT8*>(pInBuffer->getBufVA(1));
  param.Rotation_Info = jpegOrientation;
  param.SDEnable = 0;
  param.AEStable = 0;
  param.padding_w = 0;
  param.padding_h = 0;
  param.FD_Y = pInBuffer->getPlaneFD(0);
  param.FD_UV = pInBuffer->getPlaneFD(1);

  // [4] do face detection
  ret = mpFDHalObj->halFDDo(param);
  if (ret) {
    MY_LOGW("fail to do face dection. ret=%d", ret);
    return CAP_UNKNOWN_ERROR;
  }

  MINT32 numFace = mpFDHalObj->halFDGetFaceResult(mpDetectedFaces);

  // [5] FD uninit
  ret = mpFDHalObj->halFDUninit();
  if (ret) {
    MY_LOGE("fail to uninit FD object!");
    return CAP_UNKNOWN_ERROR;
  }

  MY_LOGD("fd result: orientation=%d,face num=%d", jpegOrientation, numFace);

  // [6] update into app metadata
  // TODO(MTK): only support full size coordinate for now
  // MRect cropRegion = mpCropCalculator->getActiveArray(sensorId);
  const MBOOL isIgnoreCrop = pRequest->hasParameter(PID_IGNORE_CROP);
  const MBOOL isReproc = pRequest->hasParameter(PID_REPROCESSING);
  const MRect atRegion = mpCropCalculator->getActiveArray(sensorId);

  std::shared_ptr<CropCalculator::Factor> pFactor =
      mpCropCalculator->getFactor(pAppMeta, pHalMeta, sensorId);
  MRect cropRegion(MPoint(0, 0), MSize(0, 0));
  MRect srcCropRegion(MPoint(0, 0), MSize(0, 0));
  bool isSourceCropped = false;
  if (pAppMeta != NULL) {
    IMetadata::IEntry entry =
      pAppMeta->entryFor(MTK_CONTROL_CAPTURE_REPROCESS_CROP);

    if (!entry.isEmpty()) {
      srcCropRegion.p.x = entry.itemAt(0, Type2Type<int32_t>());
      srcCropRegion.p.y = entry.itemAt(1, Type2Type<int32_t>());
      srcCropRegion.s.w = entry.itemAt(2, Type2Type<int32_t>());
      srcCropRegion.s.h = entry.itemAt(3, Type2Type<int32_t>());
      isSourceCropped = true;
      MY_LOGD_IF(mLogLevel, "set cropRegion from srcCrop tag");
    }
  }
  if (isIgnoreCrop) {  // disable cropping
    cropRegion = atRegion;
  } else if (isReproc || isSourceCropped) {
    bool ret = false;
    std::shared_ptr<CaptureFeatureNodeRequest> pP2ANodeReq =
      pRequest->getNodeRequest(NID_P2A);
    BufferID_T bufId = pP2ANodeReq->mapBufferID(TID_MAN_FULL_YUV, OUTPUT);
    if (bufId != NULL_BUFFER) {
      mcam::IImageBuffer* pFullOBuf = NULL;
      pFullOBuf = pP2ANodeReq->acquireBuffer(bufId);
      if (pFullOBuf != NULL) {
        MSize fullSize = pFullOBuf->getImgSize();
        srcCropRegion =
            isSourceCropped ? srcCropRegion : MRect(fullSize.w, fullSize.h);
        CropCalculator::evaluate(fullSize, fdSize, srcCropRegion, cropRegion);
        ret = true;
      }
    }
    if (!ret) {
      MY_LOGW("cannot acquire P2ANode full output buffer!");
      CropCalculator::evaluate(
        atRegion.s, fdSize, pFactor->mActiveCrop, cropRegion);
    }
  } else {
    MRect sensorCropRegion(MPoint(0, 0), MSize(0, 0));
    mpCropCalculator->evaluate(pFactor, fdSize, sensorCropRegion);
    // fd crop region transform back to active domain
    pFactor->mSensor2Active.transform(sensorCropRegion, cropRegion);

    MY_LOGD("sensor crop region(%d,%d)(%dx%d) active crop region(%d,%d)(%dx%d)",
          sensorCropRegion.p.x, sensorCropRegion.p.y,
          sensorCropRegion.s.w, sensorCropRegion.s.h,
          cropRegion.p.x, cropRegion.p.y, cropRegion.s.w, cropRegion.s.h);
  }

  // Map to FD's coordinate
  int aspect = cropRegion.s.w * fdSize.h - cropRegion.s.h * fdSize.w;
  // Pillar
  if (aspect > 0) {
    int newCropW = div_round(cropRegion.s.h * fdSize.w, fdSize.h);
    cropRegion.p.x += (cropRegion.s.w - newCropW) >> 1;
    cropRegion.s.w = newCropW;
    // Letter
  } else if (aspect < 0) {
    int newCropH = div_round(cropRegion.s.w * fdSize.h, fdSize.w);
    cropRegion.p.y += (cropRegion.s.h - newCropH) >> 1;
    cropRegion.s.h = newCropH;
  }

  MRect faceRect;
  MRect faceRectInTG;

  IMetadata::IEntry entryFaceRects(MTK_STATISTICS_FACE_RECTANGLES);
  IMetadata::IEntry entryFaceLandmarks(MTK_STATISTICS_FACE_LANDMARKS);
  IMetadata::IEntry entryFaceId(MTK_STATISTICS_FACE_IDS);
  IMetadata::IEntry entryFaceScores(MTK_STATISTICS_FACE_SCORES);
  IMetadata::IEntry entryPoseOriens(MTK_FACE_FEATURE_POSE_ORIENTATIONS);

  const size_t faceCount = mpDetectedFaces->number_of_faces;

  IMetadata::Memory fdInfoGroupMem;
  fdInfoGroupMem.resize(sizeof(struct FDInfoGroup));
  struct FDInfoGroup *fdInfoGroup =
      reinterpret_cast<struct FDInfoGroup*>(fdInfoGroupMem.editArray());
  fdInfoGroup->fd_cnt =
      ((faceCount < FD_INFO_GROUP_SIZE) ? faceCount : FD_INFO_GROUP_SIZE);
  fdInfoGroup->fd_ts = mpDetectedFaces->timestamp;
  if (!tryGetMetadata<MINT64>(pHalMeta, MTK_P1NODE_FRAME_START_TIMESTAMP,
                              fdInfoGroup->frame_ts)) {
    MY_LOGW("failed to get p1 node frame start timestamp");
  }

  for (size_t i = 0; i < faceCount; i++) {
    MtkCameraFace& face = mpDetectedFaces->faces[i];

    // APP Face Rectangle
    faceRect.p.x = ((face.rect[0] + 1000) * cropRegion.s.w / 2000) +
                   cropRegion.p.x;  // left
    faceRect.p.y = ((face.rect[1] + 1000) * cropRegion.s.h / 2000) +
                   cropRegion.p.y;  // top
    faceRect.s.w = ((face.rect[2] + 1000) * cropRegion.s.w / 2000) +
                   cropRegion.p.x;  // right
    faceRect.s.h = ((face.rect[3] + 1000) * cropRegion.s.h / 2000) +
                   cropRegion.p.y;  // bottom
    entryFaceRects.push_back(faceRect, Type2Type<MRect>());

    // APP Face Landmark
    entryFaceLandmarks.push_back(face.left_eye[0],
                                 Type2Type<MINT32>());  // left eye X
    entryFaceLandmarks.push_back(face.left_eye[1],
                                 Type2Type<MINT32>());  // left eye Y
    entryFaceLandmarks.push_back(face.right_eye[0],
                                 Type2Type<MINT32>());  // right eye X
    entryFaceLandmarks.push_back(face.right_eye[1],
                                 Type2Type<MINT32>());  // right eye Y
    entryFaceLandmarks.push_back(face.mouth[0],
                                 Type2Type<MINT32>());  // mouth X
    entryFaceLandmarks.push_back(face.mouth[1],
                                 Type2Type<MINT32>());  // mouth Y

    // APP Face ID
    entryFaceId.push_back(face.id, Type2Type<MINT32>());

    // APP Face Score
    if (face.score > 100)
      face.score = 100;
    entryFaceScores.push_back(face.score, Type2Type<MUINT8>());

    // APP Face Pose
    const MINT32 poseX = 0;
    const MINT32 poseY = mpDetectedFaces->fld_rop[i];
    const MINT32 poseZ = mpDetectedFaces->fld_rip[i];
    entryPoseOriens.push_back(poseX, Type2Type<MINT32>());  // pose X asix
    entryPoseOriens.push_back(poseY, Type2Type<MINT32>());  // pose Y asix
    entryPoseOriens.push_back(poseZ, Type2Type<MINT32>());  // pose Z asix

    // HAL Face Rectangle
    // active to tg domain
    MPoint tgLeftTop;
    MPoint tgRightBottom;
    active2TGMatrix.transform(faceRect.p, tgLeftTop);
    active2TGMatrix.transform(MPoint(faceRect.s.w, faceRect.s.h),
                              tgRightBottom);
    // tg to pipe domain
    MPoint pipeLeftTop;
    MPoint pipeRightBottom;

    if (!mpFOVCalculator->getIsEnable() ||
        !mpFOVCalculator->transform(sensorId, tgLeftTop, tgRightBottom,
                                    pipeLeftTop, pipeRightBottom)) {
      pipeLeftTop = tgLeftTop;
      pipeRightBottom = tgRightBottom;
    }


    MY_LOGD("detected face rectangle, faceNum:%zu/%zu, "
       "act:(%d,%d)x(%d,%d), tg:(%d,%d)x(%d,%d), pipe:(%d,%d)x(%d,%d)"
       "pos:(%d, %d,%d)",
        i, faceCount, faceRect.p.x, faceRect.p.y, faceRect.s.w, faceRect.s.h,
        tgLeftTop.x, tgLeftTop.y, tgRightBottom.x, tgRightBottom.y,
        pipeLeftTop.x, pipeLeftTop.y, pipeRightBottom.x, pipeRightBottom.y,
        poseX, poseY, poseZ);

    // update fdInfoGroup
    if (i < FD_INFO_GROUP_SIZE) {
      auto &info = fdInfoGroup->fd[i];
      info.rect_in_tg = MRect(MPoint(tgLeftTop),
                        MSize(tgRightBottom.x - tgLeftTop.x,
                              tgRightBottom.y - tgLeftTop.y));
      info.rect_in_pipe = MRect(MPoint(pipeLeftTop),
                          MSize(pipeRightBottom.x - pipeLeftTop.x,
                                pipeRightBottom.y - pipeLeftTop.y));
      info.pos_x = poseX;
      info.pos_y = poseY;
      info.pos_z = poseZ;
    }
  }

  pAppMeta->update(MTK_STATISTICS_FACE_RECTANGLES, entryFaceRects);
  pAppMeta->update(MTK_STATISTICS_FACE_LANDMARKS, entryFaceLandmarks);
  pAppMeta->update(MTK_STATISTICS_FACE_IDS, entryFaceId);
  pAppMeta->update(MTK_STATISTICS_FACE_SCORES, entryFaceScores);
  pAppMeta->update(MTK_FACE_FEATURE_POSE_ORIENTATIONS, entryPoseOriens);

  IMetadata::setEntry<IMetadata::Memory>(pHalMeta,
          MTK_FEATURE_CAPTURE_FACE_INFO, fdInfoGroupMem);

  IMetadata* pOAppMeta = pNodeReq->acquireMetadata(MID_MAN_OUT_APP);
  if (pOAppMeta != nullptr)
    pOAppMeta->update(MTK_STATISTICS_FACE_RECTANGLES, entryFaceRects);

  // Release
  pRequest->decNodeReference(NID_FD);

  dispatch(pRequest);

  MY_LOGD("-, R/F/S Num: %d/%d/%d", requestNo, frameNo, sensorId);
  CAM_TRACE_FMT_END();
  return ret;
}

MERROR FDNode::evaluate(NodeID_T nodeId, CaptureFeatureInferenceData& rInfer) {
  (void)nodeId;
  auto& srcData = rInfer.getSharedSrcData();
  auto& dstData = rInfer.getSharedDstData();
  auto& features = rInfer.getSharedFeatures();
  auto& metadatas = rInfer.getSharedMetadatas();

  MERROR status = CAP_OK;
  if (rInfer.hasType(TID_MAN_FD_YUV)) {
    MSize srcSize;
    if (rInfer.hasType(TID_MAN_FULL_RAW))
      srcSize = rInfer.getSize(TID_MAN_FULL_RAW);
    else if (rInfer.hasType(TID_MAN_RSZ_RAW))
      srcSize = rInfer.getSize(TID_MAN_RSZ_RAW);
    else
      return CAP_OK;

    // FD requires a buffer whose size is less than 640P
    MSize fdSize;
    if (srcSize.w > 640) {
      fdSize.w = 640;
      fdSize.h = align(div_round(srcSize.h * 640, srcSize.w), 1);
    } else {
      fdSize = srcSize;
    }

    if (rInfer.hasType(TID_MAN_FD_YUV)) {
      CaptureFeatureInferenceData::SrcData src_0;
      src_0.mTypeId = TID_MAN_FD_YUV;
      src_0.mSizeId = SID_SPECIFIED;
      src_0.mSize = fdSize;
      src_0.setFormat(eImgFmt_NV12);
      srcData.emplace_back(std::move(src_0));

      CaptureFeatureInferenceData::DstData dst_0;
      dst_0.mTypeId = TID_MAN_FD;
      dst_0.mSizeId = NULL_SIZE;
      dstData.emplace_back(std::move(dst_0));

      metadatas.push_back(MID_MAN_IN_HAL);
      metadatas.push_back(MID_MAN_IN_APP);

      metadatas.push_back(MID_MAN_OUT_APP);

      if (!rInfer.addNodeIO(NID_FD, srcData, dstData, metadatas, features))
        status = CAP_BAD_VALUE;
    }
  }

  return status;
}

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
