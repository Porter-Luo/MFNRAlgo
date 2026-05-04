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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_BUFFERRELEASEHANDLER_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_BUFFERRELEASEHANDLER_H_

#ifdef _LOCAL_HOST_UT_
#error "should not include for HOST UT"
#endif  // _LOCAL_HOST_UT_


#include <mtkcam-interfaces/utils/std/ULogDef.h>
#include <mtkcam-core/feature/pputil/LogString.h>

#include <memory>
#include <thread>
#include <utility>
#include <list>
#include <type_traits>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

// ================ BufferReleaseHandler BEGIN ================
template <typename T>
class BufferReleaseHandler {
 private:
  std::mutex mFreeBufLock;
  std::mutex mInitLock;
  std::condition_variable mFreeCond;
  std::list<T> mFreeBufList;
  std::thread mFreeThread;
  bool mExit = false;

 public:
  void freeBufferThreadLoop() {
    #define LOG_TAG "BufferReleaseHandler"
    CAM_ULOGI(Utils::ULog::MOD_P2G_P2GMGR,
            "thread +");
    while (!mExit) {
      std::list<T> locallist;
      {
        std::unique_lock<std::mutex> _l(mFreeBufLock);
        if (mFreeBufList.size() == 0) {
            CAM_ULOGI(Utils::ULog::MOD_P2G_P2GMGR,
                "wait +");
          mFreeCond.wait(_l);
            CAM_ULOGI(Utils::ULog::MOD_P2G_P2GMGR,
                "wait -");
        }
        locallist = mFreeBufList;
        mFreeBufList.clear();
      }
      CAM_ULOGI(Utils::ULog::MOD_P2G_P2GMGR,
                "free buffer +");
      if (std::is_same<T, BufferPoolCtrl>::value) {
        CAM_ULOGI(Utils::ULog::MOD_P2G_P2GMGR,
                "free buffer: Type BufferCtrl +");
        for (auto& item : locallist) {
          item.destroy();
        }
      }
      locallist.clear();
      CAM_ULOGI(Utils::ULog::MOD_P2G_P2GMGR,
                "free buffer -");
    }
    CAM_ULOGI(Utils::ULog::MOD_P2G_P2GMGR,
            "thread -");
    #undef LOG_TAG
  }
  BufferReleaseHandler() {
    #define LOG_TAG "BufferReleaseHandler"
    CAM_ULOGI(Utils::ULog::MOD_P2G_P2GMGR,
            "Create BufferReleaseHandler instance +");
    #undef LOG_TAG
  }
  ~BufferReleaseHandler() {
    mExit = true;
    mFreeCond.notify_all();
    if (mFreeThread.joinable()) {
      mFreeThread.join();
    }
  }
  void init() {
    #define LOG_TAG "BufferReleaseHandler"
    std::unique_lock<std::mutex> _l(mInitLock);
    if (mFreeThread.joinable()) {
      return;
    }
    CAM_ULOGI(Utils::ULog::MOD_P2G_P2GMGR,
            "BufferReleaseHandler INIT +");
    mFreeBufList.clear();
    mFreeThread = std::thread(
      &BufferReleaseHandler::freeBufferThreadLoop, this);
    CAM_ULOGI(Utils::ULog::MOD_P2G_P2GMGR,
            "BufferReleaseHandler INIT -");
    #undef LOG_TAG
  }
  void freeBufferList(std::list<T>& list) {
    // MY_LOGI("Free Buffer from user(%s)", name);
    std::unique_lock<std::mutex> _l(mFreeBufLock);
    mFreeBufList.merge(list);
    list.clear();
    mFreeCond.notify_all();
  }
};
// ================ BufferReleaseHandler END ================

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_BUFFERRELEASEHANDLER_H_
