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

#ifndef HW_IMGSTREAM_INC_UTILS_V4L2_SCENEMANAGER_H_
#define HW_IMGSTREAM_INC_UTILS_V4L2_SCENEMANAGER_H_

#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "DebugInfo.h"
#include "mtkcam-interfaces/utils/debug/IPrinter.h"

namespace NSCam {
namespace NSImgStream {

class IDeviceEnumerator;
class IScene;
class IMediaDevice;
class PipeBase;

class SceneManager {
//------------------------------------------------------------------------------
// Setup at constructor
 private:
  IDeviceEnumerator&                  mEnumerator;

//------------------------------------------------------------------------------
// Setup at init/uninit
 private:
  mutable std::mutex                  mPipeMapLock;
  std::unordered_map<std::string, std::shared_ptr<PipeBase>>
                                      mPipeMap;

 private:
  mutable std::mutex                  mScenesLock;
  std::unordered_map<std::string, std::shared_ptr<IScene>>
                                      mScenes;

 private:
  mutable std::mutex                  mSceneDebugInfoLock;
  std::unordered_map<std::string, std::shared_ptr<SceneDebugInfo>>
                                      mSceneDebugInfo;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
                SceneManager();

 public:
          auto  getDebugInfo(const std::string& name)
                    -> std::shared_ptr<SceneDebugInfo>;

          auto  getDevice(const std::string& name)
                    -> std::shared_ptr<IMediaDevice>;
          auto  getDevice(const std::vector<std::string>& entities)
                    -> std::shared_ptr<IMediaDevice>;

          int   addScene(const std::string& name,
                         std::shared_ptr<IScene> scene);
          int   delScene(const std::string& name);

 public:
          void  dumpState(NSCam::IPrinter* printer) const;
          int   init();
          void  uninit();
          auto  getScene(const std::string& name) const
                    -> std::shared_ptr<IScene>;
};

};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_INC_UTILS_V4L2_SCENEMANAGER_H_
