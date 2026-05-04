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

#ifndef PIPELINE_PIPELINE_DISPATCHER_H_
#define PIPELINE_PIPELINE_DISPATCHER_H_
//
#include <inttypes.h>
#include <stdint.h>
//
#include <atomic>
#include <chrono>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
//
#include "mtkcam-interfaces/pipeline/pipeline/IPipelineBufferSetFrameControl.h"
#include "mtkcam-interfaces/pipeline/pipeline/IPipelineContext.h"
#include "mtkcam-interfaces/pipeline/hwnode/NodeId.h"


/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace pipeline {


/******************************************************************************
 *
 ******************************************************************************/
class DispatcherBase
    : public IDispatcher {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Data Members.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
    std::weak_ptr<IPipelineCallback>    mpDataCallback;

 protected:
    std::atomic_bool                    mInFlush{false};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IDispatcher Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:    // Operations
    auto    setPipelineCallback(std::weak_ptr<IPipelineCallback> cb)
              -> int override {
                mpDataCallback = cb;
                return 0;
            }

    auto    beginFlush() -> void override {
                mInFlush = true;
            }

    auto    endFlush() -> void override {
                mInFlush = false;
            }

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IPipelineNodeCallback Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:    // Operations
    auto    onResultMetadataAvailable(
              ResultMetadataAvailable&& arg) -> void override;

    auto    onNextCapture(
              NextCapture&& arg) -> void override;

    auto    onSensorResult(
              SensorResult&& arg) -> void override;

    auto    onEnterCpuScene(
              std::shared_ptr<IPipelineFrame> const& pFrame,
              CPU_SCENE_TYPE const& type = CPU_DEFAULT_SCENE) -> void override;

    auto    isNeedToFlush() -> bool override {
                return mInFlush.load()? true: false;
    }
};


/******************************************************************************
 *
 ******************************************************************************/
class DefaultDispatcher
    : public DispatcherBase {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Data Members.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
    mutable std::mutex  mLock;
    int32_t mTraceLevel = 0;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:            // Operations
    static  auto    create() -> std::shared_ptr<DefaultDispatcher> {
                        return std::make_shared<DefaultDispatcher>();
                    }
    DefaultDispatcher();

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IPipelineNodeCallback Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:            // Operations
    virtual auto    onDispatchFrame(
                        std::shared_ptr<IPipelineFrame> const& pFrame,
                        NodeId_T nodeId) -> void;
};


/******************************************************************************
 *
 ******************************************************************************/
static inline auto makeDispatchString(
    NodeId_T from,
    NodeId_T to,
    const char* postfix)
  -> std::ostringstream {
    std::ostringstream oss;

    if ( eNODEID_UNKNOWN != from ) {
        oss << "0x" << std::setbase(16) << from;
    } else {
        oss << "(X)";
    }

    oss << " -> ";

    if ( eNODEID_UNKNOWN != to ) {
        oss << "0x" << std::setbase(16) << to;
    } else {
        oss << "(X)";
    }

    if ( postfix ) {
        oss << " " << postfix;
    }

    return oss;
}


/******************************************************************************
 *
 ******************************************************************************/
static inline auto logDispatch(
    IPipelineBufferSetFrameControl* pFrame,
    NodeId_T from,
    NodeId_T to,
    const char* postfix = nullptr) -> void {
    if (pFrame != nullptr) {
        pFrame->logDebugInfo(makeDispatchString(from, to, postfix).str());
    }
}


/******************************************************************************
 *
 ******************************************************************************/
struct AutoLogDispatch {
    std::chrono::steady_clock::time_point const mStartTime;
    IPipelineBufferSetFrameControl* mpFrame;
    std::ostringstream              mOss;

    AutoLogDispatch(
        IPipelineBufferSetFrameControl* pFrame,
        NodeId_T from,
        NodeId_T to,
        const char* postfix = nullptr)
        : mStartTime(std::chrono::steady_clock::now())
        , mpFrame(pFrame) {
        if (mpFrame != nullptr) {
            mOss = makeDispatchString(from, to, postfix);
            mpFrame->logDebugInfo(mOss.str() + " +");
        }
    }

    ~AutoLogDispatch() {
        if (mpFrame != nullptr) {
            auto const endTime = std::chrono::steady_clock::now();
            auto const elapsedTime = std::chrono::duration_cast<
                        std::chrono::microseconds>(endTime - mStartTime);
            mpFrame->logDebugInfo(mOss.str() + " - "
                        + std::to_string(elapsedTime.count()) + "us");
        }
    }
};


/******************************************************************************
*
******************************************************************************/
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
#endif  // PIPELINE_PIPELINE_DISPATCHER_H_

