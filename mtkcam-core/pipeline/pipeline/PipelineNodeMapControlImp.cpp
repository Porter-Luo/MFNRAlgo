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

#define LOG_TAG "MtkCam/pipeline"
//
#include <errno.h>
//
#include <iomanip>
#include <ios>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <utility>

#include "MyUtils.h"
#include "IPipelineNodeMapControl.h"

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


namespace NSCam {
namespace v3 {
namespace pipeline {


/******************************************************************************
 *
 ******************************************************************************/
auto
ContextNode::
dumpState(IPrinter& printer) -> void {
    auto toString = [](std::set<StreamId_T> const& o){
        std::ostringstream oss;
        oss << std::hex << std::showbase;
        oss << "{ ";
        for (auto&& streamId : o) {
            oss << streamId << ' ';
        }
        oss << '}';
        return oss.str();
    };

    printer.printFormatLine("<%s>", mpNodeActor->toString().c_str());
    printer.printFormatLine("    In: .Image=%s .Meta=%s",
        toString(mIImageStreams).c_str(),
        toString(mIMetaStreams).c_str());
    printer.printFormatLine("   Out: .Image=%s .Meta=%s",
        toString(mOImageStreams).c_str(),
        toString(mOMetaStreams).c_str());
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ContextNode::
setNodeActor(std::shared_ptr<INodeActor>const& pNodeActor) -> void {
    MY_LOGF_IF(pNodeActor == nullptr, "Bad INodeActor");

    mNodeId = pNodeActor->getNodeId();
    mpNodeActor = pNodeActor;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ContextNode::
setImageUsage(StreamId_T streamId, uint64_t usage) -> void {
    mUsages[streamId] = usage;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ContextNode::
getImageUsage(StreamId_T streamId) const -> uint64_t {
    auto it = mUsages.find(streamId);
    if (it == mUsages.end()) {
        MY_LOGW("cannot find usage: NodeId:%#" PRIxPTR " streamId:%#" PRIx64 "",
            mNodeId, streamId);
        return 0;
    }
    return it->second;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ContextNode::
setIMetaStreams(std::set<StreamId_T>&& streams) -> void {
    mIMetaStreams = std::move(streams);
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ContextNode::
setIImageStreams(std::set<StreamId_T>&& streams) -> void {
    mIImageStreams = std::move(streams);
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ContextNode::
setOMetaStreams(std::set<StreamId_T>&& streams) -> void {
    mOMetaStreams = std::move(streams);
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ContextNode::
setOImageStreams(std::set<StreamId_T>&& streams) -> void {
    mOImageStreams = std::move(streams);
}


};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

