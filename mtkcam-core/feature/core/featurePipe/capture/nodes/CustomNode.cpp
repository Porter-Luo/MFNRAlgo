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

#include "feature/core/featurePipe/capture/nodes/CustomNode.h"

#define PIPE_CLASS_TAG "CustomNode"
#define PIPE_TRACE TRACE_RAW_NODE
#include <featurePipe/core/include/PipeLog.h>
#include <sstream>
#include <memory>
#include <string>
#include "../CaptureFeaturePlugin.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_FPIPE);

using NSCam::NSPipelinePlugin::MTK_FEATURE_NR;
using NSCam::NSPipelinePlugin::MTK_FEATURE_CZ;
using NSCam::NSPipelinePlugin::MTK_FEATURE_HFG;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

CustomNode::CustomNode(NodeID_T nid, const char* name,
    MINT32 policy, MINT32 priority)
    : CamNodeULogHandler(Utils::ULog::MOD_P2_CAPTURE_FPIPE)
    , CaptureFeatureNode(nid, name, 0, policy, priority) {
    TRACE_FUNC_ENTER();
    MY_LOGI("(%p) ctor", this);
    this->addWaitQueue(&mRequests);
    TRACE_FUNC_EXIT();
}

CustomNode::~CustomNode() {
    TRACE_FUNC_ENTER();
    MY_LOGI("(%p) dtor", this);
    TRACE_FUNC_EXIT();
}

MVOID CustomNode::setBufferPool(
    const std::shared_ptr<CaptureBufferPool> &pool) {
    TRACE_FUNC_ENTER();
    mpBufferPool = pool;
    TRACE_FUNC_EXIT();
}

MBOOL CustomNode::onData(DataID id, const RequestPtr& pRequest) {
    TRACE_FUNC_ENTER();
    MY_LOGD_IF(mLogLevel, "Frame %d: %s arrived",
        pRequest->getRequestNo(), PathID2Name(id));
    MBOOL ret = MTRUE;

    if (pRequest->isReadyFor(mNodeId)) {
        mRequests.enque(pRequest);
    }

    TRACE_FUNC_EXIT();
    return ret;
}

MBOOL CustomNode::onAbort(RequestPtr& pRequest) {
    TRACE_FUNC_ENTER();
    MBOOL ret = MTRUE;
    MY_LOGD("abort requestNo: %d, frameNo: %d",
        pRequest->getRequestNo(), pRequest->getFrameNo());
    // abort all requests
    // customer needs to add code here!
    TRACE_FUNC_EXIT();
    return ret;
}
MBOOL CustomNode::onInit() {
    TRACE_FUNC_ENTER();
    CaptureFeatureNode::onInit();
    MY_LOGI("(%p) uniqueKey:%d", this, mUsageHint.mPluginUniqueKey);

    TRACE_FUNC_EXIT();
    return MTRUE;
}

MBOOL CustomNode::onUninit() {
    TRACE_FUNC_ENTER();
    MY_LOGI("(%p) uniqueKey:%d", this, mUsageHint.mPluginUniqueKey);

    TRACE_FUNC_EXIT();
    return MTRUE;
}

MBOOL CustomNode::onThreadStart() {
    TRACE_FUNC_ENTER();
    MBOOL ret = MTRUE;
    TRACE_FUNC_EXIT();
    return ret;
}

MBOOL CustomNode::onThreadStop() {
    TRACE_FUNC_ENTER();
    TRACE_FUNC_EXIT();
    return MTRUE;
}


MBOOL CustomNode::onThreadLoop() {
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

    MBOOL ret = onRequestProcess(pRequest);
    if (ret == MFALSE) {
        pRequest->addParameter(PID_FAILURE, 1);
    }

    // Default timing of next capture is P2 start
    if (pRequest->getParameter(PID_ENABLE_NEXT_CAPTURE) > 0) {
        const MBOOL isTimingNotFound =
                    !pRequest->hasParameter(PID_THUMBNAIL_TIMING);
        const MBOOL isP2BeginTiming =
                    (pRequest->getParameter(PID_THUMBNAIL_TIMING) ==
                        NSPipelinePlugin::eTiming_P2_Begin);
        const MBOOL isNotCShot = !pRequest->hasParameter(PID_CSHOT_REQUEST);
        if ((isTimingNotFound || isP2BeginTiming) && isNotCShot) {
            const MINT32 frameCount = pRequest->getActiveFrameCount();
            const MINT32 frameIndex = pRequest->getActiveFrameIndex();

            if ((pRequest->isSingleFrame() && pRequest->isActiveFirstFrame()) ||
                pRequest->isActiveLastFrame()) {
                if (pRequest->mpCallback != NULL) {
                    MY_LOGI("Notify next capture at P2 beginning(%d|%d), "
                        "isTimingNotFound:%d, isP2BeginTiming:%d, "
                        "isNotCShot:%d",
                        frameIndex, frameCount, isTimingNotFound,
                        isP2BeginTiming, isNotCShot);
                    pRequest->mpCallback->onContinue(pRequest);
                } else {
                    MY_LOGW("have no request callback instance!, "
                        "isTimingNotFound:%d, isP2BeginTiming:%d, "
                        "isNotCShot:%d",
                        isTimingNotFound, isP2BeginTiming, isNotCShot);
                }
            }
        }
    }
    TRACE_FUNC_EXIT();
    return MTRUE;
}

MBOOL CustomNode::onRequestProcess(RequestPtr& pRequest) {
    MINT32 requestNo = pRequest->getRequestNo();
    MINT32 frameNo = pRequest->getFrameNo();
    MINT32 sensorId = pRequest->getMainSensorIndex();
    CAM_TRACE_FMT_BEGIN("custom:process|r%df%ds%d",
                        requestNo, frameNo, sensorId);
    MY_LOGI("(%p)+, R/F/S Num: %d/%d/%d", this, requestNo, frameNo, sensorId);

    this->incExtThreadDependency();

    std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq =
        pRequest->getNodeRequest(mNodeId);
    if (pNodeReq == NULL) {
        MY_LOGE("should not be here if no node request");
        return MFALSE;
    }

    if (pNodeReq->acquireMetadata(MID_MAN_IN_P1_DYNAMIC) != NULL) {
       MY_LOGD("MID_MAN_IN_P1_DYNAMIC");
    }
    if (pNodeReq->acquireMetadata(MID_MAN_IN_APP) != NULL) {
       MY_LOGD("MID_MAN_IN_APP");
    }
    if (pNodeReq->acquireMetadata(MID_MAN_IN_HAL) != NULL) {
       MY_LOGD("MID_MAN_IN_HAL");
    }
    if (pNodeReq->acquireMetadata(MID_MAN_OUT_APP) != NULL) {
       MY_LOGD("MID_MAN_OUT_APP");
    }
    if (pNodeReq->acquireMetadata(MID_MAN_OUT_HAL) != NULL) {
       MY_LOGD("MID_MAN_OUT_HAL");
    }

    BufferID_T bufId;
    bufId = pNodeReq->mapBufferID(TID_MAN_FULL_RAW, INPUT);
    if (bufId != NULL_BUFFER && pNodeReq->acquireBuffer(bufId) != NULL) {
        MY_LOGD("TID_MAN_FULL_RAW");
    }

    bufId = pNodeReq->mapBufferID(TID_MAN_RSZ_RAW, INPUT);
    if (bufId != NULL_BUFFER && pNodeReq->acquireBuffer(bufId) != NULL) {
        MY_LOGD("TID_MAN_RSZ_RAW");
    }

    bufId = pNodeReq->mapBufferID(TID_MAN_CAP_YUV, INPUT);
    if (bufId != NULL_BUFFER && pNodeReq->acquireBuffer(bufId) != NULL) {
        MY_LOGD("TID_MAN_CAP_YUV");
    }

    bufId = pNodeReq->mapBufferID(TID_POSTVIEW, OUTPUT);
    if (bufId != NULL_BUFFER && pNodeReq->acquireBuffer(bufId) != NULL) {
        MY_LOGD("TID_POSTVIEW");
    }

    bufId = pNodeReq->mapBufferID(TID_THUMBNAIL, OUTPUT);
    if (bufId != NULL_BUFFER && pNodeReq->acquireBuffer(bufId) != NULL) {
        MY_LOGD("TID_THUMBNAIL");
    }

    bufId = pNodeReq->mapBufferID(TID_JPEG, OUTPUT);
    if (bufId != NULL_BUFFER && pNodeReq->acquireBuffer(bufId) != NULL) {
        MY_LOGD("TID_JPEG");
    }

    bufId = pNodeReq->mapBufferID(TID_AISEG_MAP_YUV, OUTPUT);
    if (bufId != NULL_BUFFER && pNodeReq->acquireBuffer(bufId) != NULL) {
        MY_LOGD("TID_AISEG_MAP_YUV");
    }

    IImageBuffer* pBuf;
    bufId = pNodeReq->mapBufferID(TID_MAN_CROP1_YUV, OUTPUT);
    if (bufId != NULL_BUFFER &&
        (pBuf = pNodeReq->acquireBuffer(bufId)) != NULL) {
        MY_LOGD("TID_MAN_CROP1_YUV");
        if (mcam::isBT601(pBuf->getColorSpace()) &&
            mcam::isFull(pBuf->getColorSpace())) {
            MY_LOGD("TID_MAN_CROP1_YUV is display buffer");
        }
    }

    bufId = pNodeReq->mapBufferID(TID_MAN_CROP2_YUV, OUTPUT);
    if (bufId != NULL_BUFFER &&
        (pBuf = pNodeReq->acquireBuffer(bufId)) != NULL) {
        MY_LOGD("TID_MAN_CROP2_YUV");
        if (mcam::isBT601(pBuf->getColorSpace()) &&
            mcam::isFull(pBuf->getColorSpace())) {
            MY_LOGD("TID_MAN_CROP2_YUV is display buffer");
        }
    }

    bufId = pNodeReq->mapBufferID(TID_MAN_CROP3_YUV, OUTPUT);
    if (bufId != NULL_BUFFER &&
        (pBuf = pNodeReq->acquireBuffer(bufId)) != NULL) {
        MY_LOGD("TID_MAN_CROP3_YUV");
        if (mcam::isBT601(pBuf->getColorSpace()) &&
            mcam::isFull(pBuf->getColorSpace())) {
            MY_LOGD("TID_MAN_CROP3_YUV is display buffer");
        }
    }

    MY_LOGI("(%p)-, R/F/S Num: %d/%d/%d", this, requestNo, frameNo, sensorId);

    onRequestFinish(pRequest);

    CAM_TRACE_FMT_END();
    return MTRUE;
}

MBOOL CustomNode::onRequestFinish(RequestPtr& pRequest) {
    MINT32 requestNo = pRequest->getRequestNo();
    MINT32 frameNo = pRequest->getFrameNo();
    MINT32 sensorId = pRequest->getMainSensorIndex();
    CAM_TRACE_FMT_BEGIN("raw:finish|r%df%ds%d", requestNo, frameNo, sensorId);
    MY_LOGI("(%p)+, R/F/S Num: %d/%d/%d", this, requestNo, frameNo, sensorId);

    pRequest->decNodeReference(getNodeID());
    dispatch(pRequest);

    decExtThreadDependency();
    CAM_TRACE_FMT_END();
    MY_LOGI("(%p)-, R/F/S Num: %d/%d/%d", this, requestNo, frameNo, sensorId);
    return MTRUE;
}

MERROR CustomNode::evaluate(NodeID_T nodeId,
                            CaptureFeatureInferenceData& rInfer) {
    (void) nodeId;
    MERROR status = CAP_OK;

    return status;
}

std::string CustomNode::getStatus(std::string& strDispatch) {
    std::ostringstream oss;
    return oss.str();
}
}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
