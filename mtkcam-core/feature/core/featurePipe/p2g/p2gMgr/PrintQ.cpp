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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#include <mtkcam-core/feature/pputil/ImgUtil.h>
#include <mtkcam-core/feature/pputil/AutoLog.h>
#include <p2g/p2gMgr/PrintQ.h>

#include <vector>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "PrintQ"
#define PIPE_TRACE TRACE_P2G_PRINTQ
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

using PPUtil::AutoLog;

static void printQ(const char* str) {
  MY_LOGD("%s", str);
}
static void (*sPrinter)(const char*) = printQ;
void (*PrintQ::QPrinter)(const char*) = printQ;

void printQ(const ILog& log,
            const ImgParamsSP& params) {
  AutoLog printer(sPrinter, log.getLogStr());
  print(printer, params);
}

void printQ(const ILog& log,
            const const_ImgParamsSP& params) {
  AutoLog printer(sPrinter, log.getLogStr());
  print(printer, params);
}

void printQ(const ILog& log,
            const NSImgStream::ImgParams& params) {
  AutoLog printer(sPrinter, log.getLogStr());
  print(printer, params);
}

void printQ(const ILog& log,
            const ISPParams& params) {
  AutoLog printer(sPrinter, log.getLogStr());
  params.print(printer);
}

void printQ(const ILog& log,
            const FWMVPParams& params) {
  AutoLog printer(sPrinter, log.getLogStr());
  params.print(printer);
}

void printQ(const ILog& log,
            const WMRParams& params) {
  AutoLog printer(sPrinter, log.getLogStr());
  params.print(printer);
}

void printQ(const ILog& log,
            const MappingInfos_FP& infos) {
  AutoLog printer(sPrinter, log.getLogStr());
  infos.print(printer);
}

void printQ(const ILog& log,
            const MappingInfos_ISP& infos) {
  AutoLog printer(sPrinter, log.getLogStr());
  infos.print(printer);
}

void printQ(const ILog& log,
            const RunInfo& runInfo) {
  AutoLog printer(sPrinter, log.getLogStr());
  runInfo.print(printer);
}

void printQ(const ILog& log,
            const IO& io) {
  AutoLog printer(sPrinter, log.getLogStr());
  io.print(printer, "IO: ");
}

void printQ(const ILog& log,
            const std::vector<IO>& ioList) {
  AutoLog printer(sPrinter, log.getLogStr());
  printer.print("IOList[%d]={");
  for (unsigned i = 0, n = ioList.size(); i < n; ++i) {
    printer.print("\nIO[%d] ", i);
    ioList[i].print(printer);
  }
  printer.print("}\n");
}

void printQ(const ILog& log,
            const Path& path) {
  AutoLog printer(sPrinter, log.getLogStr());
  path.print(printer);
}

void printQ(const ILog& log,
            const PathTable& pathTable) {
  AutoLog printer(sPrinter, log.getLogStr());
  pathTable.print(printer);
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

