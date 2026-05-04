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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#define LOG_TAG "CaptureAIColor"

#include "feature/AIColor/default/CaptureAIColor.h"

#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/Time.h>
#include <mtkcam-interfaces/utils/std/StlUtils.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h>
#include <mtkcam-halif/utils/metadata/1.x/IMetadata.h>

#include <vector>
#include <string>
#include <memory>
#include <unordered_map>

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_AICOLOR);

#define MyLogV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

#define PRINTER_BUFFER_SIZE 100
#define AEE_ASSERT(fmt, arg...)                                     \
  do {                                                              \
    std::string str;                                                \
    char buffer[PRINTER_BUFFER_SIZE];                               \
    int ret = ::snprintf(buffer, sizeof(buffer), fmt, ##arg);       \
    buffer[sizeof(buffer) - 1] = '\0';                              \
    if (ret > 0)                                                    \
      str += std::string(buffer);                                   \
    CAM_ULOGME("ASSERT(%s) fail", str.c_str());                     \
    CAM_ULOGM_FATAL("Capture AI Color", str.c_str());               \
    int res = raise(SIGKILL);                                       \
  } while (0)

#define USAGE (mcam::eBUFFER_USAGE_SW_READ_OFTEN |       \
               mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |      \
               mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE)

using mtk::hal3a::mtk_hal3a_ae_info;
using mcam::IImageBufferAllocator;
using mcam::IImageBuffer;
using mcam::IImageBufferHeap;
using mcam::IImageBufferHeapFactory;
using NSCam::MSize;

namespace NSCam {
namespace CaptureAIColor {

std::shared_ptr<ICaptureAIColor> ICaptureAIColor::
createInstance(const InitParam &init) {
  MyLogE("CaptureAIColor didn't supports before ISP7S.");
  return nullptr;
}

ICaptureAIColor::ProposeOutParam CaptureAIColor::propose() {
  // force off
  ICaptureAIColor::ProposeOutParam proposeResult = {
    .enable = false,
  };
  return proposeResult;
}

bool CaptureAIColor::init() {
  return true;
}

ICaptureAIColor::ProcessStatus CaptureAIColor::isProcessed() {
  return mStatus;
}

MVOID CaptureAIColor::process(const ICaptureAIColor::ProcessInParam &in) {
  return;
}

MVOID CaptureAIColor::getResult(std::shared_ptr<IImageBuffer> &label_map,
  mtk::isphal::AiCaptureInfo &out) {
  return;
}

std::unique_ptr<ICaptureAIColor::AIColorCookie>
  ICaptureAIColor::initAIColor() {
  return nullptr;
}

};  // namespace CaptureAIColor
};  // namespace NSCam
