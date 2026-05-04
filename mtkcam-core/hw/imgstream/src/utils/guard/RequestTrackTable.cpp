/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "imgstream-TimeGuard"

#include "hw/imgstream/inc/utils/guard/RequestTrackTable.h"

#include <signal.h>
#include <time.h>

#include <algorithm>
#include <atomic>
#include <ctime>
#include <memory>
#include <regex>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "hw/imgstream/inc/utils/guard/ImgstreamRequestTrack.h"
#include "hw/imgstream/src/utils/guard/mtk_imgsys-requesttrack.h"

#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Timespec.h"

namespace NSCam {
namespace NSImgStream {
namespace reqtrack {

/******************************************************************************
 * Main Flow Table
 ******************************************************************************/
static const char kMainModuleName_User[]      = "User";
static const char kMainModuleName_Imgstream[] = "Imgstream";
static const char kMainModuleName_Kernel[]    = "ImgsysKernel";
static const char kMainModuleName_Daemon[]    = "ImgsysDaemon";

static struct {
  const char* from;
  const char* to;
} REQUEST_MAIN_FLOW_TABLE[] = {
#define _ITEM_(_main_, _from_, _to_) \
    [_main_] = {kMainModuleName_##_from_, kMainModuleName_##_to_}
  _ITEM_(REQUEST_FROM_USER_TO_IMGSTREAM,        User,       Imgstream),
  _ITEM_(REQUEST_FROM_IMGSTREAM_TO_KERNEL,      Imgstream,  Kernel),
  _ITEM_(REQUEST_FROM_KERNEL_TO_IMGSTREAM,      Kernel,     Imgstream),
  _ITEM_(REQUEST_FROM_IMGSTREAM_TO_DAEMON,      Imgstream,  Daemon),
  _ITEM_(REQUEST_FROM_DAEMON_TO_KERNEL,         Daemon,     Kernel),
  _ITEM_(REQUEST_DONE_FROM_KERNEL_TO_IMGSTREAM, Kernel,     Imgstream),
  _ITEM_(REQUEST_DONE_FROM_IMGSTREAM_TO_USER,   Imgstream,  User),
  _ITEM_(REQUEST_DONE_FROM_USER_TO_IMGSTREAM,   User,       Imgstream),
#undef _ITEM_
};

constexpr size_t kRequestMainFlowTableSize =
    sizeof(REQUEST_MAIN_FLOW_TABLE) /
    sizeof(REQUEST_MAIN_FLOW_TABLE[0]);

/******************************************************************************
 * Sub Flow Table (ImgStream)
 ******************************************************************************/
static struct {
  const char* name;
} REQUEST_SUB_FLOW_IMGSTREAM_TABLE[] = {
#define _ITEM_(_main_, _name_) [_main_] = {_name_}
  _ITEM_(kReqTrack_Subflow_ImgStream,           "ImgStream"),
  _ITEM_(kReqTrack_Subflow_ImgStreamMgr,        "ImgStreamMgr"),
  _ITEM_(kReqTrack_Subflow_Scene,               "Scene"),
  _ITEM_(kReqTrack_Subflow_MediaDevice,         "MediaDevice"),
  _ITEM_(kReqTrack_Subflow_IRequest,            "IRequest"),
#undef _ITEM_
};

constexpr size_t kRequestSubFlowImgStreamTableSize =
    sizeof(REQUEST_SUB_FLOW_IMGSTREAM_TABLE) /
    sizeof(REQUEST_SUB_FLOW_IMGSTREAM_TABLE[0]);

static const char* getSubModuleNameOfImgStream(uint8_t subflow) {
  return (subflow < kRequestSubFlowImgStreamTableSize)
    ? REQUEST_SUB_FLOW_IMGSTREAM_TABLE[subflow].name
    : "";
}

/******************************************************************************
 * Sub Flow Table (Kernel)
 ******************************************************************************/
static const char* getSubModuleNameOfKernel(uint8_t subflow) {
  (void)subflow;
  return "";
}

/******************************************************************************
 * Sub Flow Table (Daemon)
 ******************************************************************************/
static const char* getSubModuleNameOfDaemon(uint8_t subflow) {
  (void)subflow;
  return "";
}

/******************************************************************************
 *
 ******************************************************************************/
static constexpr std::pair<std::string_view, std::string_view>
CRDISPATCH_KEY_TABLE[] = {
  // <MainModule><SubModule>                  <CRDISPATCH_KEY> (max. 50 char)
  // -------------------- Main Flow: Imgstream --------------------
  {"Imgstream<>",                               "Imgstream"},
  {"Imgstream<ImgStream>",                      "Imgstream"},
  {"Imgstream<ImgStreamMgr>",                   "Imgstream"},
  {"Imgstream<Scene>",                          "Imgstream<V4L2>"},
  {"Imgstream<MediaDevice>",                    "Imgstream<V4L2>"},
  // -------------------- Main Flow: ImgsysKernel --------------------
  {"ImgsysKernel<>",                            "ImgsysKernel"},
  // -------------------- Main Flow: ImgsysDaemon --------------------
  {"ImgsysDaemon<>",                            "ImgsysDaemon"},
  // -------------------- Main Flow: User ----------------------------
  {"User<S_DS.*>",                              "S_DS"},
  {"User<S_ME.*>",                              "S_ME"},
  {"User<S_DIP.*>",                             "S_DIP"},
  {"User<S_P2A.*>",                             "S_P2A"},
  {"User<S_P2SM.*>",                            "S_P2SM"},
  {"User<S-PMDP.*>",                            "S_P2A_MDP"},
  {"User<warp_.*>",                             "S_EISWarp"},
  {"User<CFP_MDP.*>",                           "C_MDP"},
  {"User<CFPP2A.*>",                            "C_P2A"},
  {"User<AIClr.*>",                             "AIColor"},
  {"User<vrp.*_.*>",                            "VRP"},
  {"User<MFNR.*>",                              "mfnr"},
  {"User<ImgTrsf>",                             "CaptureFeaturePipe"},
  {"User<BOKEH.*>",                             "S_Bokeh"},
  {"User<wpepq.*>",                             "PostProcWPE"},
};

constexpr size_t CRDISPATCH_KEY_MAX_CHAR = 50;
constexpr size_t CRDISPATCH_KEY_TABLE_SIZE =
    sizeof(CRDISPATCH_KEY_TABLE) / sizeof(CRDISPATCH_KEY_TABLE[0]);

template <int index>
struct CRDISPATCH_KEY_TABLE_CHECKER {
  static constexpr bool isValidLength =
        CRDISPATCH_KEY_TABLE[index].second.length() <= CRDISPATCH_KEY_MAX_CHAR
    &&  CRDISPATCH_KEY_TABLE_CHECKER<index - 1>::isValidLength;
};

template <>
struct CRDISPATCH_KEY_TABLE_CHECKER<-1> {
  static constexpr bool isValidLength = true;
};

static_assert(
    CRDISPATCH_KEY_TABLE_CHECKER<CRDISPATCH_KEY_TABLE_SIZE - 1>::isValidLength,
    "CRDISPATCH_KEY is too long (> 50 char).");

/******************************************************************************
 *
 ******************************************************************************/
static std::string determineCRDispatchKey(
    const std::string& mainModule,
    const std::string& subModule) {
  const std::string target = mainModule + '<' + subModule + '>';
  auto it = std::find_if(
                (CRDISPATCH_KEY_TABLE),
                (CRDISPATCH_KEY_TABLE + CRDISPATCH_KEY_TABLE_SIZE),
                [&](const auto& item) {
              return std::regex_match(target, std::regex(item.first.data()));
            });
  if (it != (CRDISPATCH_KEY_TABLE + CRDISPATCH_KEY_TABLE_SIZE))
    return std::string(it->second);

  if (mainModule == kMainModuleName_User)
    return subModule;

  return mainModule;
}

/******************************************************************************
 *
 ******************************************************************************/
static std::string determineMainModuleName(
    const request_track& rt) {
  const char* from = getMainFlowNameOfTo(rt.mainflow_from);
  const char*   to = getMainFlowNameOfTo(rt.mainflow_to);
  std::string mainModule;
  if (rt.mainflow_from == rt.mainflow_to) {
    mainModule = (from ? from : "");
  } else {
    mainModule = (from ? from : "");
    // mainModule = to + std::string("->") + from;
  }
  return mainModule;
}

static std::string determineSubModuleName(
    const request_track& rt,
    const std::string& mainModule) {
  if (mainModule == kMainModuleName_Imgstream) {
    return getSubModuleNameOfImgStream(rt.subflow_imgstream);
  } else if (mainModule == kMainModuleName_Kernel) {
    return getSubModuleNameOfKernel(rt.subflow_kernel);
  } else if (mainModule == kMainModuleName_Daemon) {
    return getSubModuleNameOfDaemon(rt.subflow_daemon);
  } else if (mainModule == kMainModuleName_User) {
    return kMainModuleName_User;  // Shouldn't happen
  }
  return "";
}

/******************************************************************************
 *
 ******************************************************************************/
uint64_t createInvalidTrackValue() {
  return request_track{ .valid = 0x0 }.u64;
}

const char* getMainFlowNameOfFrom(uint8_t main) {
  if (main >= kRequestMainFlowTableSize)
    return "";
  return REQUEST_MAIN_FLOW_TABLE[main].from;
}

const char* getMainFlowNameOfTo(uint8_t main) {
  if (main >= kRequestMainFlowTableSize)
    return "";
  return REQUEST_MAIN_FLOW_TABLE[main].to;
}

std::string getSuspectName(
    std::string& mainModule,
    std::string& subModule,
    std::string& additionalMessage,
    int timeoutMs,
    uint64_t track,
    const char* userId,
    const RequestDebugInfo* reqDebugInfo) {
  const auto& rt = *reinterpret_cast<request_track*>(&track);
  if (rt.valid != 1)
    return "unknown";

  mainModule = determineMainModuleName(rt);
  subModule = determineSubModuleName(rt, mainModule);

  if (mainModule == kMainModuleName_User) {
    if (userId) {
      additionalMessage = std::string("{")
                        + "May block on callback to " + userId + '}';
      subModule = userId;
    }
  }

  // Try to find which main module takes the longest time.
  if (reqDebugInfo) {
    const auto& ts = reqDebugInfo->ts;
    if (mainModule != kMainModuleName_Kernel) {
      int elapsedMs_Kernel = 0;
      int elapsedMs_Kernel1 = difftimeInMs(
          ts[RequestDebugInfo::TS_ENQUE_REQUEST_TO_KERNEL_END],
          ts[RequestDebugInfo::TS_ENQUE_REQUEST_TO_KERNEL_START]);
      if (0 < elapsedMs_Kernel1)
        elapsedMs_Kernel += elapsedMs_Kernel1;
      int elapsedMs_Kernel2 = difftimeInMs(
          ts[RequestDebugInfo::TS_REQUEST_DONE_FROM_KERNEL],
          ts[RequestDebugInfo::TS_ENQUE_REQUEST_TO_DAEMON_END]);
      if (0 < elapsedMs_Kernel2)
        elapsedMs_Kernel += elapsedMs_Kernel2;
      if (elapsedMs_Kernel >= timeoutMs / 2) {
        additionalMessage = std::string("{")
                          + std::to_string(elapsedMs_Kernel)
                          + "ms in ImgsysKernel}";
        mainModule = kMainModuleName_Kernel;
        subModule = "";
      }
    }
  }

  std::string crDispatchKey = determineCRDispatchKey(mainModule, subModule);
  return crDispatchKey;
}

}   // namespace reqtrack
}   // namespace NSImgStream
}   // namespace NSCam
