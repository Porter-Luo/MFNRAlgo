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

#define LOG_TAG "imgstream-ImagePipe"

#include "hw/imgstream/src/drv/common/default/ImagePipe.h"

#include <algorithm>
#include <functional>
#include <memory>
#include <string>
#include <utility>

#include "IDeviceEnumerator.h"
#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Trace.h"
#include "PipeFactory.h"

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
void
ImagePipe_::dumpState(NSCam::IPrinter* printer) const {
  if (auto desc = mPipeDesc) {
    auto const& d = *desc;
    {
      std::ostringstream oss;
      oss << '{';
      if (d.scene_count && d.pipe_scenes) {
        oss << " .pipe_scenes[" << d.scene_count << "]";
      }
      oss << " }";
      printer->printFormatLine("<<PipeDesc>> %s", oss.str().c_str());
    }
    if (d.scene_count && d.pipe_scenes) {
      for (int i = 0; i < d.scene_count; i++) {
        auto const& scene = d.pipe_scenes[i];
        printer->printFormatLine("%s", toString(scene).c_str());
      }
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
int
ImagePipe_::init() {
  IMGS_TRACE_NAME(I_INIT, "ImagePipe::init");
  auto logPrinter = LogPrinterI("[ImagePipe::init] ");

  std::lock_guard<std::mutex> _l(mLock);
  auto const& pipedesc = *mPipeDesc;
  mMediaDev = IDeviceEnumerator::instance().makeDefaultMediaDevice();
  if (mMediaDev == nullptr) {
    MY_LOGE("Failed to get media device");
    return -1;
  }

  int ret = mMediaDev->acquire();
  if (ret) {
    MY_LOGE("Failed on acquire MediaDevice");
    return ret;
  }
  mMediaDev->dumpState(&logPrinter, 'I');

  for (int index = 0; index < pipedesc.scene_count; index++) {
    auto const& scenedesc = pipedesc.pipe_scenes[index];

    auto scene = std::make_shared<Scene>(
        getDebugInfo(scenedesc.scene_name), scenedesc, mMediaDev);
    MY_LOGF_IF(!scene, "std::make_shared<Scene>");

    ret = scene->init();
    if (ret) {
      return ret;
    }

    addScene(scenedesc.scene_name, scene);
    mScenes[scenedesc.scene_name] = scene;
  }

  MY_LOGK("ImagePipe::init -");
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
void
ImagePipe_::uninit() {
  IMGS_TRACE_NAME(I_INIT, "ImagePipe::uninit");

  std::lock_guard<std::mutex> _l(mLock);
  MY_LOGK("ImagePipe::uninit +");

  for (auto& scene : mScenes) {
    delScene(scene.first);
    scene.second->uninit();
  }
  mScenes.clear();

  if (mMediaDev) {
    mMediaDev->release();
    mMediaDev.reset();
  }

  MY_LOGK("ImagePipe::uninit -");
}

/******************************************************************************
 *
 ******************************************************************************/
void registerPipeDesc(const char* name, const PipeDesc* pipeDesc) {
  PipeFactory::Instance().Register(name,
    [pipeDesc](SceneManager& manager) -> std::shared_ptr<PipeBase> {
      return std::make_shared<ImagePipe_>(pipeDesc, manager);
    });
}

};  // namespace NSImgStream
};  // namespace NSCam
