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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#define LOG_TAG "IImgStream"

#include <mtkcam-core/hw/imgstream/IImgStream.h>

#include <functional>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "hw/ImgS-ModuleQuery.h"

#include "FrameSyncTokenMgr.h"
#include "ImgS-Aee.h"
#include "ImgS-Compiler.h"
#include "ImgS-LogTool.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Properties.h"
#include "ImgS-Trace.h"
#include "ImgStream.h"
#include "ImgStreamMgr.h"

DECLARE_LOG_VARIABLES(IImgStream);


namespace NSCam {
namespace NSImgStream {


/******************************************************************************
 *
 ******************************************************************************/
static int mockEn = imgs_property_get_int32(
    "vendor.camera.ImgStreamMockModeEn",
    0);

/******************************************************************************
 *
 ******************************************************************************/
static ImgStreamMgr* gpImgStreamMgr = ImgStreamMgr::getInstance();
static ImgStreamMgr& gImgStreamMgr = *gpImgStreamMgr;
static IFrameSyncTokenMgr& gFrameSyncTokenMgr = IFrameSyncTokenMgr::get();

/******************************************************************************
 *
 ******************************************************************************/
static bool gLaunchOnce = []() {
  int sleep = imgs_property_get_int32(
      "persist.vendor.ImgStream.RegFdFuncCB", 3000);
  if (sleep >= 0) {
    std::thread([=]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(sleep));

      mcam::EarlyMapCbs EarlyMap;
      EarlyMap.registerImgFd = IImgStream::registerImgFd;
      EarlyMap.unRegisterImgFd = IImgStream::unRegisterImgFd;
      mcam::hookEarlyMapCbs(mcam::SysToEarlyMap::eImgsysEarlyMap, EarlyMap);
    }).detach();  // launch on a thread
  }
  return true;
}();


/******************************************************************************
 *
 ******************************************************************************/
class MockImgStream : public ImgStream {
 public:
  explicit      MockImgStream(const EIGHTCC& userId) : ImgStream(userId) {}

//------------------------------------------------------------------------------
// IImgStream Interfaces.
 public:
  virtual MBOOL init(const ImgInitParam& rUserParam) {
    std::lock_guard<std::mutex> _l(mInitOpsLock);
    SCOPED_CALLBACK([&, this](char where) {
      IMGS_LOGI(
          "[MockImgStream::init] %c userid=%" PRIx64 "(%s) %s",
          where, mUserId.u64(), mUserId.c_str(), toString(rUserParam).c_str());
    });

    mUserParam = rUserParam;
    mInitState = InitState::kInit;
    return true;
  }

  virtual MBOOL uninit() {
    std::lock_guard<std::mutex> _l(mInitOpsLock);
    SCOPED_CALLBACK([&, this](char where) {
      IMGS_LOGI(
          "[MockImgStream::uninit] %c userid=%" PRIx64 "(%s)",
          where, mUserId.u64(), mUserId.c_str());
    });

    if (cc_unlikely(mInitState == InitState::kUninit)) {
      MY_LOGE("mInitState == InitState::kUninit");
      return false;
    }

    mInitState = InitState::kUninit;
    return true;
  }

  virtual MBOOL enque(const std::shared_ptr<const ImgParams>& pParams) {
    MY_LOGF_IF(!pParams, "pParams == nullptr");
    if (cc_unlikely(mInitState != InitState::kInit)) {
      MY_LOGE("mInitState != InitState::kInit");
      return false;
    }

    MY_LOGK("[K]enq+\n");
    {
      for (size_t i = 0; i < pParams->mvFrameParams.size(); i++) {
        const auto& frame = pParams->mvFrameParams[i];
        if (frame.mpfnCallback != NULL) {
          MY_LOGK("[K]do FCB+(%zu)\n", i);
          frame.mpfnCallback(frame.mpCookie);
          MY_LOGK("[K]do FCB-(%zu)\n", i);
        }
      }
      MY_LOGK("[K]do PCB+\n");
      pParams->mpfnCB(pParams);
      MY_LOGK("[K]do PCB-\n");
    }
    MY_LOGK("[K]enq-\n");
    return true;
  }
};


/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<IImgStream>
IImgStream::createInstance(const EIGHTCC& userId) {
  auto deleter = [](auto* p) {
    if (p) {
      p->onLastStrongRef();
      delete p;
    }
  };
  if (cc_unlikely(mockEn != 0)) {
    return std::shared_ptr<MockImgStream>(new MockImgStream(userId), deleter);
  }
  return std::shared_ptr<ImgStream>(new ImgStream(userId), deleter);
}


/******************************************************************************
 *
 ******************************************************************************/
int NotifyImgConfigure(ImgNotify params) {
  return IImgStream::NotifyImgConfigure(params);
}

int IImgStream::NotifyImgConfigure(ImgNotify params) {
  IMGS_TRACE_NAME(I_INIT, "IImgStream::NotifyImgConfigure");
  if (cc_unlikely(mockEn != 0)) {
    MY_LOGI("[mock]");
    return 1;
  }

  if (params.Smvr_En &&
      gImgStreamMgr.getStreamingInitCount(MEMORY_MODE_NORMAL) != 0) {
    return 0;
  }
  {
    gImgStreamMgr.setMemoryMode(
        (params.Smvr_En) ? MEMORY_MODE_SMVR : MEMORY_MODE_NORMAL);
  }
  if (params.Sec_En != 0) {
    gImgStreamMgr.setSecurityMode(1);
  }
  return 1;
}


/******************************************************************************
 *
 ******************************************************************************/
void IImgStream::registerImgFd(int fd) {
  if (cc_unlikely(mockEn != 0)) {
    MY_LOGI("[mock]");
    return;
  }
  gImgStreamMgr.registerIovaFd(fd);
}

void IImgStream::unRegisterImgFd(int fd) {
  if (cc_unlikely(mockEn != 0)) {
    MY_LOGI("[mock]");
    return;
  }
  gImgStreamMgr.deregisterIovaFd(fd);
}

/******************************************************************************
 *
 ******************************************************************************/
void IImgStream::registerImgBuf(const mcam::IImageBuffer* Img) {
  if (cc_unlikely(Img == nullptr)) {
    MY_LOGE("Bad IImageBuffer");
    return;
  }
  {
    std::unordered_set<int> fds;
    for (size_t k = 0; k < Img->getPlaneCount(); k++) {
      int fd = Img->getPlaneFD(k);
      fds.insert(fd);
    }
    for (int fd : fds) {
      IImgStream::registerImgFd(fd);
    }
  }
  return;
}

void IImgStream::unRegisterImgBuf(const mcam::IImageBuffer* Img) {
  if (cc_unlikely(Img == nullptr)) {
    MY_LOGE("Bad IImageBuffer");
    return;
  }
  {
    std::unordered_set<int> fds;
    for (size_t k = 0; k < Img->getPlaneCount(); k++) {
      int fd = Img->getPlaneFD(k);
      fds.insert(fd);
    }
    for (int fd : fds) {
      IImgStream::unRegisterImgFd(fd);
    }
  }
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void IImgStream::registerImgBufVec(
    const std::vector<mcam::IImageBuffer*>& vec) {
  for (auto buf : vec) {
    IImgStream::registerImgBuf(buf);
  }
}

void IImgStream::unRegisterImgBufVec(
    const std::vector<mcam::IImageBuffer*>& vec) {
  for (auto buf : vec) {
    IImgStream::unRegisterImgBuf(buf);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t IImgStream::getFrameSyncToken() {
  if (cc_unlikely(mockEn != 0)) {
    MY_LOGI("[mock]");
    return 1;
  }

  return gFrameSyncTokenMgr.acquireOneSyncToken();
}

std::list<uint32_t> IImgStream::getFrameSyncToken(uint32_t num) {
  if (cc_unlikely(mockEn != 0)) {
    MY_LOGI("[mock] %u", num);
    std::list<uint32_t> TokenList;
    for (int i = 1; i <= num; i++) {
      TokenList.push_back(i);
    }
    return TokenList;
  }

  return gFrameSyncTokenMgr.acquireSyncTokens(num);
}

/******************************************************************************
 *
 ******************************************************************************/
std::map<IMG_SYS_INFO_ENUM, MUINT32> queryImgsysInfo() {
  return IImgStream::queryImgsysInfo();
}

std::map<IMG_SYS_INFO_ENUM, MUINT32> IImgStream::queryImgsysInfo() {
  return (*NSCam::NSImgStream::getImgsysInfo());
}

/******************************************************************************
 *
 ******************************************************************************/
bool queryImgsysInfo(IMG_SYS_INFO_ENUM which, MUINT32& value) {
  return IImgStream::queryImgsysInfo(which, value);
}

MBOOL
IImgStream::queryImgsysInfo(const IMG_SYS_INFO_ENUM which, MUINT32& value) {
  auto map = NSCam::NSImgStream::getImgsysInfo();
  auto it = map->find(which);
  if (cc_likely(it != map->end())) {
    value = it->second;
    return MTRUE;
  }
  MY_LOGE("Can't find IMG_SYS_INFO_ENUM:%d", which);
  return MFALSE;
}

/******************************************************************************
 *
 ******************************************************************************/
std::map<IMG_PORT, PortCaps> IImgStream::queryPortInfo() {
  return (*NSCam::NSImgStream::getPortInfo());
}

PortCaps
IImgStream::queryPortInfo(IMG_PORT portIndex) {
  auto map = NSCam::NSImgStream::getPortInfo();
  auto it = map->find(portIndex);
  if (cc_likely(it != map->end()))
    return it->second;

  MY_LOGE("Can't find the the Port(%d) of PortCaps", portIndex);
  return PortCaps();
}

/******************************************************************************
 *
 ******************************************************************************/
PortAlignment
IImgStream::queryPortFmtAlignment(
    IMG_PORT portIndex,
    NSCam::EImageFormat format,
    MUINT32 width,
    MUINT32 height) {
  return NSCam::NSImgStream::getPortAlign(portIndex, format, width, height);
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL
IImgStream::queryPortFmtSupport(
    IMG_PORT portIndex,
    NSCam::EImageFormat format) {
  return NSCam::NSImgStream::IsPortFmtSupport(portIndex, format);
}

/******************************************************************************
 *
 ******************************************************************************/
MUINT32
IImgStream::querySttPortByteSize(IMG_PORT portIndex) {
  return NSCam::NSImgStream::queryPortByteSize(portIndex);
}


};  // namespace NSImgStream
};  // namespace NSCam
