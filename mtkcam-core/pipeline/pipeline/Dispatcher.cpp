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

#define LOG_TAG "MtkCam/ppl_context"
//
#include <inttypes.h>
#include <stdint.h>
//
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
//
#include "pipeline/pipeline/Dispatcher.h"
#include "pipeline/pipeline/MyUtils.h"
//
CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_CONTEXT);

namespace ULog = NSCam::Utils::ULog;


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
#define MY_LOGV_IF(cond, ...) do { if (cond) { MY_LOGV(__VA_ARGS__); } }while(0)
#define MY_LOGD_IF(cond, ...) do { if (cond) { MY_LOGD(__VA_ARGS__); } }while(0)
#define MY_LOGI_IF(cond, ...) do { if (cond) { MY_LOGI(__VA_ARGS__); } }while(0)
#define MY_LOGW_IF(cond, ...) do { if (cond) { MY_LOGW(__VA_ARGS__); } }while(0)
#define MY_LOGE_IF(cond, ...) do { if (cond) { MY_LOGE(__VA_ARGS__); } }while(0)
#define MY_LOGF_IF(cond, ...) do { if (cond) { MY_LOGF(__VA_ARGS__); } }while(0)


namespace NSCam {
namespace v3 {
namespace pipeline {


/******************************************************************************
 *
 ******************************************************************************/
static ULog::ModuleId getULogModuleId(Pipeline_NodeId_T nodeId) {
    return NSCam::v3::pipeline::NodeIdUtils::getULogMOD(nodeId);
}

/******************************************************************************
 *
 ******************************************************************************/
auto
DispatcherBase::
onResultMetadataAvailable(
  ResultMetadataAvailable&& arg) -> void {
    {
        auto pDataCallback = mpDataCallback.lock();
        if ( pDataCallback != nullptr ) {
            pDataCallback->onResultMetadataAvailable(std::move(arg));
        }
    }
}


/******************************************************************************
 *
 ******************************************************************************/
auto
DispatcherBase::
onNextCapture(NextCapture&& arg __unused) -> void {
    auto pDataCallback = mpDataCallback.lock();
    if ( pDataCallback != nullptr ) {
        pDataCallback->onNextCapture(std::move(arg));
    }
}


/******************************************************************************
 *
 ******************************************************************************/
auto
DispatcherBase::
onSensorResult(SensorResult&& arg) -> void {
    auto pDataCallback = mpDataCallback.lock();
    if ( pDataCallback != nullptr ) {
        pDataCallback->onSensorResult(std::move(arg));
    }
}

/******************************************************************************
 *
 ******************************************************************************/
auto
DispatcherBase::
onEnterCpuScene(std::shared_ptr<IPipelineFrame> const& pFrame,
                CPU_SCENE_TYPE const& type) -> void {
    auto pDataCallback = mpDataCallback.lock();
    if ( pDataCallback != nullptr ) {
        pDataCallback->onEnterCpuScene(pFrame->getFrameNo(), type);
    }
}

/******************************************************************************
 *
 ******************************************************************************/
DefaultDispatcher::DefaultDispatcher()
: mTraceLevel(NSCam::Utils::Properties::property_get_int32(
          "vendor.systrace.camera.Dispatcher",
          0)) {}

/******************************************************************************
 *
 ******************************************************************************/
auto
DefaultDispatcher::
onDispatchFrame(std::shared_ptr<IPipelineFrame>const& pFrame, NodeId_T nodeId)
  -> void {
    if (mTraceLevel) {
        CAM_TRACE_NAME(!CAM_TRACE_ENABLED()?"":(
            std::string("onDispatchFrame|") +
            "requestNo:" + std::to_string(pFrame->getRequestNo()) +
            " frameNo:" + std::to_string(pFrame->getFrameNo()) +
            " nodeId:" + std::to_string(nodeId)).c_str());
    }
    CAM_ULOG_EXIT(getULogModuleId(nodeId),
        ULog::REQ_PIPELINE_FRAME, pFrame->getFrameNo());
    //
    auto pFrameControl = IPipelineBufferSetFrameControl::castFrom(pFrame.get());
    MY_LOGF_IF(pFrameControl == nullptr, "Bad IPipelineBufferSetFrameControl");
    //
    auto const nextNodes = pFrame->getPipelineDAG().getOutAdjacentNodes(nodeId);
    if  ( nextNodes.empty() ) {
        logDispatch(pFrameControl, nodeId, eNODEID_UNKNOWN);
        return;
    }
    for (auto const& nextNodeId : nextNodes) {
        auto pNextNode = pFrame->tryGetPipelineNode(nextNodeId);
        MY_LOGF_IF(pNextNode == nullptr, "Bad IPipelineNode");

        size_t enqueue_count = 0;

        auto toTitleMsg = [&]() {
            std::ostringstream oss;
            oss << "r" << pFrame->getRequestNo()
                << " frameNo:" << pFrame->getFrameNo()
                << std::showbase << std::hex << ' '
                << nodeId << " -> " << nextNodeId;
            return oss.str();
        };

        // get Input Adjacent nodes of next node
        auto const inAdjacentNodes =
            pFrame->getPipelineDAG().getInAdjacentNodes(nextNodeId);
        if (inAdjacentNodes.empty()) {
            MY_LOGE("Get InAdjacentNodes of next node error");
            return;
        }
        {
            std::lock_guard<std::mutex> _l(mLock);
            // get In request counter of next node
            pFrameControl->updateDispatch(nodeId, nextNodeId);
            enqueue_count =
                pFrameControl->getCountOfNodesDispatchedTo(nextNodeId);
        }
        // after next node receive all of requests, enqueue to next node
        if (enqueue_count >= inAdjacentNodes.size()) {
            auto text = [&]() {
              auto str = toTitleMsg() +
                " READY:" + std::to_string(enqueue_count) +
                "/" + std::to_string(inAdjacentNodes.size());
              return str;
            };
            CAM_ULOG_ENTER(getULogModuleId(nextNodeId),
                ULog::REQ_PIPELINE_FRAME, pFrame->getFrameNo());
            pNextNode->lockNode();
            if ( mInFlush.load() || pFrame->isAborted() ) {
                pNextNode->unlockNode();
                MY_LOGD("%s flush", text().c_str());
                {
                    AutoLogDispatch(pFrameControl, nodeId, nextNodeId, "flush");
                    pNextNode->flush(pFrame);
                }
            } else {
                MY_LOGD("%s", text().c_str());
                {
                    AutoLogDispatch(pFrameControl, nodeId, nextNodeId);
                    pNextNode->queue(pFrame);
                }
                pNextNode->unlockNode();
            }
        } else {
            auto text = [&]() {
              auto str = toTitleMsg() +
                " NOT READY:" + std::to_string(enqueue_count) +
                "/" + std::to_string(inAdjacentNodes.size());
              return str;
            };
            MY_LOGD("%s", text().c_str());
        }
    }
}


/******************************************************************************
 *
 ******************************************************************************/
auto makeDefaultDispatcher() -> std::shared_ptr<IDispatcher> {
  return DefaultDispatcher::create();
}


};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

