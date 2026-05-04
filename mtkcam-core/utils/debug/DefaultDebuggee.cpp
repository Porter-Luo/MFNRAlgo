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

#define LOG_TAG "mtkcam-debug"
//
#include <mtkcam-interfaces/utils/debug/debug.h>
//
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
//
#include "mtkcam-interfaces/utils/debug/Backtrace.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
//
CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY);
//
using NSCam::IDebuggeeManager;
using NSCam::IDebuggeeCookie;
using NSCam::IDebuggee;
//
#define ThisNamespace   DefaultDebuggee

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)


/******************************************************************************
 *
 ******************************************************************************/
namespace {
class ThisNamespace : public IDebuggee {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    using IPrinterT = NSCam::IPrinter;

    std::unordered_map<std::string, std::function<void(IPrinterT* printer)>>
                                        mCommands;

    const std::string                   mDebuggeeName;
    std::shared_ptr<IDebuggeeCookie>    mDebuggeeCookie = nullptr;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:    ////            IDebuggee
    virtual auto            debuggeeName() const
                             -> std::string { return mDebuggeeName; }

    virtual auto            debug(
                                IPrinterT* printer,
                                const std::vector<std::string>& options)
                             -> void;

                            ThisNamespace();

    static  auto            get() -> std::shared_ptr<ThisNamespace>;
};
};  // namespace


/******************************************************************************
 *
 ******************************************************************************/
auto initializeDefaultDebuggee(NSCam::IDebuggeeManager* pDbgMgr) -> bool {
    try {
        if  ( pDbgMgr ) {
            pDbgMgr->init();
            auto pDebuggee = ThisNamespace::get();
            if  ( pDebuggee != nullptr ) {
                pDebuggee->mDebuggeeCookie = pDbgMgr->attach(pDebuggee, -1);
                return true;
            }
        }
    }
    catch (std::exception&) {
        MY_LOGW("initializeDefaultDebuggee() throws exception");
    }

    return false;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::get() -> std::shared_ptr<ThisNamespace> {
    static auto instance = std::make_shared<ThisNamespace>();
    return instance;
}


/******************************************************************************
 *
 ******************************************************************************/
ThisNamespace::ThisNamespace()
    : IDebuggee()
    , mDebuggeeName("debug") {
    /**
        "--module debug [--backtrace --unreachable] \n"
        "       --backtrace: dump the currnet backtrace of this process.\n"
        "       --unreachable: dump the unreachable memory of this process.\n"
     */

    mCommands.emplace("--backtrace",
        [&](IPrinterT* printer __unused) {
            std::vector<std::string> bt;
            NSCam::Utils::Backtrace::unwindCurProcessBT_Vector(&bt);
            for (auto const& s : bt) {
                printer->printLine(s.c_str());
            }
        });

#if 0
    // libmemunreachable.so is not vendor available.
    mCommands.emplace("--unreachable",
        [](IPrinterT* printer) {
            UnreachableMemoryInfo info;
            bool success = GetUnreachableMemory(info, /*limit*/ 10000);
            if ( success ) {
                printer->printLine("\n== Dumping unreachable memory: ==");
                std::string s = info.ToString(/*log_contents*/ false);
                printer->printLine(s.c_str());
            }
        });
#endif
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
debug(
    IPrinterT* printer __unused,
    const std::vector<std::string>& options __unused
) -> void {
    if (printer == nullptr)
        return;

    std::string procName{""};
    std::string aeeExceptionClass{""};
    bool done = false;
    for (size_t i = 0; i < options.size();) {
        if ( options[i] == "--pname" && i+1 < options.size() ) {
            procName = options[i+1];
            i += 2;
            continue;
        }
        if ( options[i] == "--aee" && i+1 < options.size() ) {
            aeeExceptionClass = options[i+1];
            i += 2;
            continue;
        }

        auto search = mCommands.find(options[i]);
        if ( search != mCommands.end() ) {
            search->second(printer);
            done = true;
        }

        ++i;
    }

    if  ( !done ) {
        for (auto const& c : mCommands) {
#if 0
            if  ( c.first == "--unreachable" ) {
                continue;
            }
#endif

            /**
             * dump the backtrace only if:
             *  - ANR exception (AE_ANR) or System API Dump (AE_MANUAL), and
             *  - the AEE process(s) is interesting
             */
            if  ( c.first == "--backtrace" ) {
                if (   aeeExceptionClass == "AE_MANUAL"
                    || aeeExceptionClass == "AE_ANR"
                   ) {
                    auto const& filterProcNames =
                        NSCam::IDebuggeeManager::get()->getDebugProcessNames();
                    auto it = filterProcNames.find(procName);
                    if ( it != filterProcNames.end() ) {
                        c.second(printer);
                    }
                }
                continue;
            }

            c.second(printer);
        }
    }
}

