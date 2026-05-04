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

#define LOG_TAG "imgstream"

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <future>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/debug/Backtrace.h"

#include "ImgS-Compiler.h"
#include "ImgS-Dumpstate.h"
#include "ImgS-File.h"
#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Printer.h"
#include "ImgS-Properties.h"

namespace NSCam {
namespace NSImgStream {


/******************************************************************************
 *
 ******************************************************************************/
static void imgs_dump_backtrace_of_process(IPrinter* printer) {
  std::vector<std::string> bt;
  NSCam::Utils::Backtrace::unwindCurProcessBT_Vector(&bt);
  for (auto const& s : bt) {
    printer->printLine(s.c_str());
  }
}


/******************************************************************************
 *
 ******************************************************************************/
static std::atomic<ImgsDumpstateCallbackT> gDumpstateFunc{nullptr};
void imgs_dumpstate_set_dumpstate_callback(ImgsDumpstateCallbackT f) {
  MY_LOGK("%p", f);
  gDumpstateFunc.store(f);
}

static void imgs_dumpstate_call_dumpstate(IPrinter* printer) {
  auto func = gDumpstateFunc.load();
  if (!func)
    return;

  func(printer);
}


/******************************************************************************
 *
 ******************************************************************************/
static void imgs_dumpstate_to_log(const imgs_dumpstate_params& args) {
  {
    const auto logtagStr = std::string(args.logtag ? args.logtag : LOG_TAG);
    const auto titleStr = std::string(args.title ? args.title : "[Unknown]")
                        + ' ';
    auto logPrinter = LogPrinterI(titleStr.c_str(), logtagStr.c_str());
    imgs_dumpstate_call_dumpstate(&logPrinter);

    if (args.backtrace & 0x2) {
      imgs_dump_backtrace_of_process(&logPrinter);
    }
  }
}


/******************************************************************************
 *
 ******************************************************************************/
static bool imgs_dumpstate_to_file(const imgs_dumpstate_params& args) {
  // (1) Get file path and reserve space to dump.
  const std::string filepath = getDumpFilepathAndReserveSpace();
  if (filepath.empty())
    return false;

  // (2) Open new file
  auto fp = openNewFile(filepath.c_str());
  if (!fp)
    return false;

  // (3) Dump to file
  {
    const auto titleStr = std::string(args.title ? args.title : "[Unknown]")
                        + ' ';
    auto printer = makeFilePrinter(fp.get(), 0, titleStr.c_str());
    if (!printer)
      return false;
    imgs_dumpstate_call_dumpstate(printer.get());
    MY_LOGW_IF(fflush(fp.get()), "fflush after dumpstate");

    if (args.backtrace & 0x1) {
      printer->printLine("dump process backtrace begin");
      imgs_dump_backtrace_of_process(printer.get());
      MY_LOGW_IF(fflush(fp.get()), "fflush after bt");
      printer->printLine("dump process backtrace end");
    }
  }
  return true;
}


/******************************************************************************
 *
 ******************************************************************************/
static void imgs_dumpstate_internal(const imgs_dumpstate_params& args) {
  int where = args.where;
  if (where == 0) {   // auto
    where = imgs_property_get_int32(
                "persist.vendor.camera.imgstream.dumpImgStreamMgr",
                -1);  // all (file -> log)
  }
  switch (where) {
  case -2:
    imgs_dumpstate_to_log(args);
    imgs_dumpstate_to_file(args);
    break;
  case -1:
    imgs_dumpstate_to_file(args);
    imgs_dumpstate_to_log(args);
    break;
  case 2:
    imgs_dumpstate_to_log(args);
    break;
  case 1:
    imgs_dumpstate_to_file(args);
    break;
  case 0:
  default:
    if (!imgs_dumpstate_to_file(args))
      imgs_dumpstate_to_log(args);
    break;
  }
}


/******************************************************************************
 *
 ******************************************************************************/
extern "C" void
imgs_dumpstate(const imgs_dumpstate_params& args) {
  // sync. call without timeout
  if (args.timeoutMS < 0) {
    imgs_dumpstate_internal(args);
    return;
  }

  // async. call with timeout
  {
    std::packaged_task<void()> task(
      [=, logtag_s = std::string(args.logtag ? args.logtag : LOG_TAG),
          title_s = std::string(args.title ? args.title : "")]() {
      auto clonedArgs = args;
      clonedArgs.logtag = logtag_s.c_str();
      clonedArgs.title = title_s.c_str();
      imgs_dumpstate_internal(clonedArgs);
    });

    std::future<void> f = task.get_future();
    {
      std::thread t(std::move(task));
      t.detach();
    }
    auto fstatus = f.wait_for(std::chrono::milliseconds(args.timeoutMS));
    MY_LOGW_IF(std::future_status::timeout == fstatus,
              "Not finished in %d ms", args.timeoutMS);
    return;
  }
}


};  // namespace NSImgStream
};  // namespace NSCam
