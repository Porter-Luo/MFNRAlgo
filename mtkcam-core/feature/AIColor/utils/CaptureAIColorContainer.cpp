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
 * MediaTek Inc. (C) 2023. All rights reserved.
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

#include <mtkcam-core/feature/AIColor/ICaptureAIColor.h>

#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/Time.h>
#include <mtkcam-interfaces/utils/std/StlUtils.h>  // SpinLock
#include <mtkcam-interfaces/utils/debug/Properties.h>

#include <mutex>
#include <memory>
#include <unordered_map>

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_AICOLOR);

#define MyLogV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

namespace NSCam {
namespace CaptureAIColor {

// Implement of IAIColorContainer
std::unordered_map<MINT32, std::shared_ptr<ICaptureAIColor>> ai_color_map;
NSCam::SpinLock ai_color_map_lock;
#define CONTAINER_MAX_SIZE 10

MINT32 ICaptureAIColorContainer::push(
  std::shared_ptr<ICaptureAIColor> ai_color) {
  MINT32 key = 0;

  if (ai_color == nullptr) {
    MyLogF("the input is nullptr");
    return 0;
  }

  {
    std::lock_guard<NSCam::SpinLock> lock(ai_color_map_lock);
    auto ts = ai_color->getTimeStamp();

    // check if already in ai_color_map
    auto it = ai_color_map.find(ts);
    if (it !=  ai_color_map.end()) {
      MyLogE("already exist: %d", ts);
    } else if (ai_color_map.size() > CONTAINER_MAX_SIZE) {
      MyLogE("size of ai_color_map exceeds 10");
    } else {
      ai_color_map.emplace(ts, ai_color);
      key = ts;
      MyLogD("success push ai_color with key: %d", key);
    }
  }

  if (key == 0) {
    MyLogF("fail to inset into the container");
  }

  return key;
}

MVOID ICaptureAIColorContainer::pop(MINT32 key,
  std::shared_ptr<ICaptureAIColor> &ai_color) {
  ai_color = nullptr;

  {
    std::lock_guard<NSCam::SpinLock> lock(ai_color_map_lock);
    // check if already in ai_color_map
    auto it = ai_color_map.find(key);
    if (it !=  ai_color_map.end()) {
      ai_color = it->second;
      ai_color_map.erase(it);
      MyLogD("success pop ai_color with key: %d", key);
    }
  }

  if (ai_color == nullptr) {
    MyLogF("fail to pop ai_color with key: %d", key);
  }
}

};  // namespace CaptureAIColor
};  // namespace NSCam
