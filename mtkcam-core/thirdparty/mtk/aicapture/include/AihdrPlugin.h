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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef THIRDPARTY_MTK_AICAPTURE_INCLUDE_AIHDRPLUGIN_H_
#define THIRDPARTY_MTK_AICAPTURE_INCLUDE_AIHDRPLUGIN_H_

#include <mtkcam-interfaces/thirdparty/plugin/PipelinePlugin.h>
#include <mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h>
#include <mtkcam-interfaces/utils/std/JobQueue.h>

#include <memory>
#include <vector>
#include <unordered_map>

#include "include/AihdrCtrler.h"

class AihdrPlugin :
    public NSCam::NSPipelinePlugin::MultiFramePlugin::IProvider {
// alias
using AihdrCtrler = NSCam::aicapture::AihdrCtrler;
using Property   = NSCam::NSPipelinePlugin::MultiFramePlugin::Property;
using Selection  = NSCam::NSPipelinePlugin::MultiFramePlugin::Selection;
using RequestPtr = NSCam::NSPipelinePlugin::MultiFramePlugin::Request::Ptr;
using RequestCallbackPtr =
    NSCam::NSPipelinePlugin::MultiFramePlugin::RequestCallback::Ptr;
using RecommendedParam =
    NSCam::NSPipelinePlugin::MultiFramePlugin::RecommendedParam;

 public:  // IProvider interfaces
  const Property& property();
  bool negotiate(Selection& sel);
  bool negotiateUpdate(Selection& sel);
  void init() {}
  void uninit() {}
  bool process(RequestPtr pRequest, RequestCallbackPtr pCallback);
  void abort(std::vector<RequestPtr>& pRequests __attribute__((unused)));
  bool queryRecommendedFrameSetting(RecommendedParam&);

 private:
  bool negotiateHal(Selection& sel);
  bool negotiateIspHidlCamera(Selection& sel);
  bool negotiateIspHidlHal(Selection& sel);
  void configInOutSel(Selection& sel, MINT32 frame_idx);
  enum NSCam::aicapture::AinrMode updateMfbMode(
          NSCam::IMetadata* meta, MBOOL zsl, MBOOL flash);
  enum NSCam::aicapture::Algo parseIspHidlAlgo(NSCam::IMetadata* meta);

 private:  // AihdrCtrler
  MBOOL addCtrler(std::shared_ptr<AihdrCtrler> ctrl);
  MBOOL removeCtrler(MUINT32 unique_key);
  std::shared_ptr<AihdrCtrler> getCtrler(MUINT32 unique_key);
  std::shared_ptr<AihdrCtrler> getLastCtrler();

 private:  // AihdrCtrler
  std::mutex ctrler_lock_;
  std::shared_ptr<AihdrCtrler> last_ctrler_;
  std::unordered_map<MUINT32, std::shared_ptr<AihdrCtrler>> ctrlers_;

 private:  // JobQueue
  void acquireJobQueue();

 private:  // JobQueue
  std::mutex job_queue_lock_;
  std::shared_ptr<NSCam::JobQueue<void()>> job_queue_;

 private:
  RequestCallbackPtr plugin_cb_;
};  // class AihdrPlugin

#endif  // THIRDPARTY_MTK_AICAPTURE_INCLUDE_AIHDRPLUGIN_H_
