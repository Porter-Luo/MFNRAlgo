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

#define LOG_TAG "mtkcam-InFlightRequest"
//
#include "InFlightRequest.h"
#include "MyUtils.h"
//
#include <errno.h>
//
#include <chrono>
#include <list>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_CONTEXT);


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

#define MY_LOGD1(...)   MY_LOGD_IF(1 <= mLogLevel, __VA_ARGS__)


/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace pipeline {


/******************************************************************************
 *
 ******************************************************************************/
InFlightRequest::
InFlightRequest()
    : IPipelineFrameListener() {
    mLogLevel = NSCam::Utils::Properties::property_get_int32(
                    "vendor.debug.camera.log", 0);
    if ( 0 == mLogLevel ) {
        mLogLevel = NSCam::Utils::Properties::property_get_int32(
                        "vendor.debug.camera.log.inflightrequest", 0);
    }
}


/******************************************************************************
 *
 ******************************************************************************/
static
auto
freeIPipelineFrameHolder(
    std::vector<std::shared_ptr<IPipelineFrame>>&& holder) -> void {
    MY_LOGD("#holder=%zu", holder.size());
    holder.clear();
}


/******************************************************************************
 *
 ******************************************************************************/
void
InFlightRequest::
dumpState(IPrinter& printer, const std::vector<std::string>& options) const {
    printer.printLine("*In-flight frames*");
    // PrefixPrinter prefixPrinter(printer, " ");
    auto& prefixPrinter(printer);

    if (mLock.try_lock_for(std::chrono::milliseconds(100))) {
        std::vector<std::shared_ptr<IPipelineFrame>> holder;
        for (auto const& v : mRequest) {
            auto pFrame = v.second.lock();
            if ( pFrame != nullptr ) {
                pFrame->dumpState(&prefixPrinter, options);
                holder.push_back(pFrame);
            }
        }

        mLock.unlock();

        // Since IPipelineFrame::onLastStrongRef will perform callbacks,
        // it's better to call IPipelineFrame's decStrong in another thread
        // to avoid dead lock.
        if ( !holder.empty() ) {
            std::thread t(freeIPipelineFrameHolder, std::move(holder));
            t.detach();
        }

    } else {
        prefixPrinter.printLine("timedLock");
    }
}


/******************************************************************************
 *
 ******************************************************************************/
void
InFlightRequest::
registerRequest(std::shared_ptr<IPipelineFrame> const&pFrame) {
    MY_LOGD1("+");
    std::lock_guard<std::timed_mutex> _l(mLock);
    // add request
    mRequest.push_back(std::make_pair(pFrame->getFrameNo(), pFrame));

    // add node
    auto const& nodes = pFrame->getPipelineDAG().getToposort();
    for (auto const& v : nodes) {
        NodeId_T node = v;
        StreamIdSets in, out;
        if (0 != pFrame->queryNodeIOStreams(node, &in, &out)) {
            MY_LOGE("queryNodeIOStreams failed");
            break;
        }
        //
        if ( out.image.size() > 0 || out.meta.size() > 0 ) {
            {
                auto& frameL = mRequestMap_image[node];
                frameL.push_back(pFrame->getFrameNo());
            }
            {
                auto& frameL = mRequestMap_meta[node];
                frameL.push_back(pFrame->getFrameNo());
            }
        }
    }
    // register
    pFrame->attachListener(shared_from_this(), NULL);
    MY_LOGD1("-");
}


/******************************************************************************
 *
 ******************************************************************************/
void
InFlightRequest::
waitUntilDrained() {
    CAM_TRACE_CALL();

    MY_LOGI_IF(1, "+");
    std::lock_guard<std::timed_mutex> _l(mLock);
    while (!mRequest.empty()) {
        MY_LOGI_IF(1, "frameNo:%u in the front", (*(mRequest.begin())).first);
        mRequestCond.wait(mLock);
    }
    MY_LOGI_IF(1, "-");
}


/******************************************************************************
 *
 ******************************************************************************/
void
InFlightRequest::
waitUntilNodeDrained(NodeId_T id) {
    CAM_TRACE_CALL();

    waitUntilNodeMetaDrained(id);
    waitUntilNodeImageDrained(id);
}


/******************************************************************************
 *
 ******************************************************************************/
void
InFlightRequest::
waitUntilNodeMetaDrained(NodeId_T id) {
    std::lock_guard<std::timed_mutex> _l(mLock);
    do {
        auto it = mRequestMap_meta.find(id);
        if (it == mRequestMap_meta.end() || it->second.empty()) {
            break;
        }

        MY_LOGD_IF(1,
            "Node:%#" PRIxPTR " has frameNo:%d in the front of meta list",
            id, it->second.front());
        mRequestCond.wait(mLock);
    } while (1);
}


/******************************************************************************
 *
 ******************************************************************************/
void
InFlightRequest::
waitUntilNodeImageDrained(NodeId_T id) {
    std::lock_guard<std::timed_mutex> _l(mLock);
    do {
        auto it = mRequestMap_image.find(id);
        if (it == mRequestMap_image.end() || it->second.empty()) {
            break;
        }

        MY_LOGD_IF(1,
            "Node:%#" PRIxPTR " has frameNo:%d in the front of image list",
           id, it->second.front());
        mRequestCond.wait(mLock);
    } while (1);
}


/******************************************************************************
 *
 ******************************************************************************/
void
InFlightRequest::
abort() {
    MY_LOGI("+");

    std::list<std::shared_ptr<IPipelineFrame>> abortFrames;
    std::string abortLog;
    size_t inFlightCount = 0;

    {
        std::lock_guard<std::timed_mutex> _l(mLock);

        // a reverse order
        for (auto it = mRequest.crbegin(); it != mRequest.crend(); it++) {
            inFlightCount++;

            auto pFrame = (*it).second.lock();
            if ( pFrame != nullptr ) {
                auto pPipelineBufferSetFrameControl =
                        IPipelineBufferSetFrameControl::castFrom(pFrame.get());
                if ( pPipelineBufferSetFrameControl != nullptr ) {
                    pPipelineBufferSetFrameControl->abort();

                    abortFrames.push_front(pFrame);
                    abortLog += std::to_string(pFrame->getFrameNo()) + " ";
                }
            }
        }
    }

    abortFrames.clear();  // free sp outside locking

    MY_LOGI("- frames:{ %s} being aborted (#%zu in-flight frames)",
        abortLog.c_str(), inFlightCount);
}


/******************************************************************************
 *
 ******************************************************************************/
void
InFlightRequest::
onPipelineFrame(
    uint32_t const frameNo,
    uint32_t const message,
    void*const pCookie __unused) {
    MY_LOGD1("frameNo:%d message:%d", frameNo, message);

    if (message == eMSG_FRAME_RELEASED) {
        bool hit = false;
        std::lock_guard<std::timed_mutex> _l(mLock);
        for (auto it = mRequest.begin(); it != mRequest.end(); it++) {
            if ((*it).first == frameNo) {
                hit = true;
                mRequest.erase(it);
                mRequestCond.notify_all();
                break;
            }
        }
        if (!hit) {
            std::string list;
            for (auto it = mRequest.begin(); it != mRequest.end(); it++) {
                list += std::to_string((*it).first);
                list += " ";
            }
            MY_LOGW("frameNo:%d is not in { %s }", frameNo, list.c_str());
        }
    }
}


/******************************************************************************
 *
 ******************************************************************************/
void
InFlightRequest::
onPipelineFrame(
    uint32_t const frameNo,
    NodeId_T const nodeId,
    uint32_t const message,
    void*const pCookie __unused) {
    MY_LOGD1("frameNo:%d nodeId:%#" PRIxPTR " message:%d",
        frameNo, nodeId, message);

    std::lock_guard<std::timed_mutex> _l(mLock);

    switch (message) {
    case eMSG_ALL_OUT_META_BUFFERS_RELEASED: {
        auto i = mRequestMap_meta.find(nodeId);
        if (i == mRequestMap_meta.end()) {
            MY_LOGE("eMSG_ALL_OUT_META_BUFFERS_RELEASED: "
                    "no nodeId:%#" PRIxPTR " in meta mapper", nodeId);
            break;
        }

        RequestList& list = i->second;
        for (auto it = list.begin(); it != list.end(); it++) {
            if (*it == frameNo) {
                list.erase(it);
                break;
            }
        }
        mRequestCond.notify_all();
        }break;

    case eMSG_ALL_OUT_IMAGE_BUFFERS_RELEASED: {
        auto i = mRequestMap_image.find(nodeId);
        if (i == mRequestMap_image.end()) {
            MY_LOGE("eMSG_ALL_OUT_IMAGE_BUFFERS_RELEASED: "
                    "no nodeId:%#" PRIxPTR " in image mapper", nodeId);
            break;
        }

        RequestList& list = i->second;
        for (auto it = list.begin(); it != list.end(); it++) {
            if (*it == frameNo) {
                list.erase(it);
                break;
            }
        }
        mRequestCond.notify_all();
        }break;

    default:
        break;
    }
}


};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

