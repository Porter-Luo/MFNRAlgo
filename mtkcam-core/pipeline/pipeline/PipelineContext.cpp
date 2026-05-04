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
#include "pipeline/pipeline/PipelineContext.h"
//
#include <ios>
#include <list>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
//
#include "mtkcam-interfaces/utils/debug/debug.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "MyUtils.h"
#include "PipelineContextImpl.h"

#define ULOG_MOD NSCam::Utils::ULog::MOD_PIPELINE_CONTEXT
CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_CONTEXT);

using ULogPrinter = NSCam::Utils::ULog::ULogPrinter;
using DetailsType = NSCam::Utils::ULog::DetailsType;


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
namespace {
class PipelineContextManager
    : public IPipelineContextManager
    , public IDebuggee {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Definitions.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    struct  ContextInfo {
        std::weak_ptr<PipelineContext>  pPipelineContext;
        PipelineContext*                pRawPipelineContext;
        struct timespec                 timestampCreated;
        std::string                     name;
    };
    using ContextInfoListT = std::list<std::shared_ptr<ContextInfo>>;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Data Members.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
    static const char                   mDebuggeeName[];
    std::shared_ptr<IDebuggeeCookie>    mDebuggeeCookie = nullptr;

    std::timed_mutex                    mContextInfoListLock;
    ContextInfoListT                    mContextInfoList;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
            PipelineContextManager() = default;
            ~PipelineContextManager();

 protected:
    auto    print(
                IPrinter* printer,
                const std::vector<std::string>& options,
                int32_t level = 0) -> void;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IPipelineContextManager Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    auto    create(const std::string& name)
              -> std::shared_ptr<IPipelineContext> override;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IDebuggee Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    auto    debuggeeName() const -> std::string override {
                return mDebuggeeName;
            }
    auto    debug(
                IPrinter* printer,
                const std::vector<std::string>& options) -> void override;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    static auto get() -> std::shared_ptr<PipelineContextManager>;
    auto    attach(std::shared_ptr<PipelineContext> pPipelineContext) -> void;
    auto    detach(PipelineContext const* pPipelineContext) -> void;
};
};  // namespace
const char PipelineContextManager::mDebuggeeName[] = {
    "NSCam::v3::IPipelineContextManager"};


/******************************************************************************
 *
 ******************************************************************************/
auto
IPipelineContextManager::get() -> std::shared_ptr<IPipelineContextManager> {
    return PipelineContextManager::get();
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextManager::get() -> std::shared_ptr<PipelineContextManager> {
    static auto singleton = []() {
        /**
         * Make sure IDebuggeeManager singleton is fully constructed before
         * this singleton. So that it's safe to access IDebuggeeManager instance
         * from this singleton's destructor.
         */
        auto pDbgMgr = IDebuggeeManager::get();
        auto inst = std::make_shared<PipelineContextManager>();
        MY_LOGF_IF(inst == nullptr,
            "Fail on std::make_shared<PipelineContextManager>()");
        if ( pDbgMgr != nullptr ) {
            inst->mDebuggeeCookie = pDbgMgr->attach(inst, 0);
        }
        return inst;
    }();
    return singleton;
}


/******************************************************************************
 *
 ******************************************************************************/
PipelineContextManager::
~PipelineContextManager() {
    MY_LOGI("+ mDebuggeeCookie:%p", mDebuggeeCookie.get());
    if (auto pDbgMgr = IDebuggeeManager::get()) {
        pDbgMgr->detach(mDebuggeeCookie);
    }
    mDebuggeeCookie = nullptr;
    MY_LOGI("-");
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextManager::
create(const std::string& name) -> std::shared_ptr<IPipelineContext> {
    auto pPipelineContext = PipelineContextImpl::make(name);
    attach(pPipelineContext);
    return pPipelineContext;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextManager::
attach(std::shared_ptr<PipelineContext> pPipelineContext) -> void {
    auto pContextInfo = std::make_shared<ContextInfo>();
    if ( pContextInfo == nullptr ) {
        MY_LOGW("Fail on make_shared<ContextInfo>() - %s (%p)",
            pPipelineContext->getName().c_str(), pPipelineContext.get());
        return;
    }
    pContextInfo->pPipelineContext = pPipelineContext;
    pContextInfo->pRawPipelineContext = pPipelineContext.get();
    pContextInfo->name = pPipelineContext->getName();
    if ( auto pLogTool = NSCam::Utils::LogTool::get() ) {
        pLogTool->getCurrentLogTime(&pContextInfo->timestampCreated);
    }

    {
        std::lock_guard<std::timed_mutex> _l(mContextInfoListLock);
        mContextInfoList.push_back(pContextInfo);
    }
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextManager::
detach(PipelineContext const* pPipelineContext) -> void {
    bool needDump = false;
    {
        std::lock_guard<std::timed_mutex> _l(mContextInfoListLock);
        for (auto it = mContextInfoList.cbegin();
            it != mContextInfoList.cend(); it++) {
            if ( pPipelineContext == (*it)->pRawPipelineContext ) {
                mContextInfoList.erase(it);
                needDump = !mContextInfoList.empty();  // need dump if not empty
                break;
            }
        }
    }
    if ( needDump ) {
        ULogPrinter logPrinter(ULOG_MOD, LOG_TAG,
                        DetailsType::DETAILS_WARNING, "[detach] ");
        print(&logPrinter, {});
    }
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextManager::
debug(
    IPrinter* printer,
    const std::vector<std::string>& options)
  -> void {
    print(printer, options, 2);
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContextManager::
print(
    IPrinter* printer,
    const std::vector<std::string>& options,
    int32_t level)
  -> void {
    if (printer == nullptr)
        return;

    ContextInfoListT list;
    if ( mContextInfoListLock.try_lock_for(std::chrono::milliseconds(100)) ) {
        list = mContextInfoList;
        mContextInfoListLock.unlock();
    }

    if ( !list.empty() ) {
        auto pLogTool = NSCam::Utils::LogTool::get();
        MY_LOGE_IF(pLogTool == nullptr, "NSCam::Utils::LogTool::get()");

        for (auto const& v : list) {
            std::ostringstream oss;
            oss << pLogTool->convertToFormattedLogTime(&v->timestampCreated)
                << ' ';
            auto pPipelineContext = v->pPipelineContext.lock();
            if ( pPipelineContext != nullptr ) {
                oss << "#strong:" << pPipelineContext.use_count() << "-1";
            } else {
                oss << "not exist";
            }
            oss << " <" << v->name << ">";
            oss << " (" << v->pRawPipelineContext << ")";
            printer->printLine("");
            printer->printLine(oss.str().c_str());
        }

        if ( level >= 2 ) {
            printer->printLine("");
            for (auto const& v : list) {
                auto pPipelineContext = v->pPipelineContext.lock();
                if ( pPipelineContext != nullptr ) {
                    pPipelineContext->dumpState(printer, options);
                }
            }
        }
    }
}


/******************************************************************************
 *
 ******************************************************************************/
PipelineContext::
PipelineContext(const std::string& name)
    : mName(name) {
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContext::
onLastStrongRef(const void* /*id*/) -> void {
    std::string name(getName());
    MY_LOGI("+ <%s> (%p)", name.c_str(), this);
    PipelineContextManager::get()->detach(this);
    MY_LOGI("- <%s>", name.c_str());
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContext::
queue(std::shared_ptr<IPipelineFrame>const& frame,
        const std::vector<NodeId_T>* rootsOrder) -> int {
    return submitFrame({frame}, rootsOrder);
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContext::
queue(std::vector<std::shared_ptr<IPipelineFrame>> const& frames,
  const std::vector<NodeId_T>* rootsOrder) -> int {
    return submitFrame(frames, rootsOrder);
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContext::
dump() -> void {
    ULogPrinter logPrinter(ULOG_MOD, LOG_TAG,
                    DetailsType::DETAILS_INFO, "[dump] ");
    dumpState(&logPrinter, {});
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContext::
setSessionLifeHolder(std::shared_ptr<ISessionLifeHolder> const& mgr) -> void {
    mpSessionLifeHolder = mgr;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineContext::
getSessionLifeHolder() const -> std::shared_ptr<ISessionLifeHolder> {
    return mpSessionLifeHolder;
}


};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

