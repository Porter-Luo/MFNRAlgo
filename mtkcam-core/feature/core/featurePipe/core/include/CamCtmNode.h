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

#ifndef FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_CAMCTMNODE_H_
#define FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_CAMCTMNODE_H_

#include "CamCtmNode_t.h"

#include "DebugControl.h"
#include "PipeLogHeaderBegin.h"
#define PIPE_TRACE TRACE_CAM_CTM_NODE
#define PIPE_CLASS_TAG "CamCtmNode"
#define PIPE_ULOG_TAG NSCam::Utils::ULog::MOD_FPIPE_COMMON
#include "PipeLog.h"

#include <memory>

#define MIN_DATAQUEUE_DEPTH 50

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

template <typename Handler_T>
CamCtmNode<Handler_T>::CamCtmNode(const char *name)
  : CamNode<Handler_T>(name)
  , DataQueueHub(name, MIN_DATAQUEUE_DEPTH) {
  // mConcurrentQ = CTM::CentralTaskMgr::createQueue(
  //        CTM::CentralTaskMgr::QueueParam(name));
  mSerialQ = CTM::CentralTaskMgr::createQueue(
          CTM::CentralTaskMgr::QueueParam(name,
          CTM::kGlobalSerial));
}

template <typename Handler_T>
CamCtmNode<Handler_T>::~CamCtmNode() {
}

template <typename Handler_T>
MVOID CamCtmNode<Handler_T>::registerSyncCB(
        const std::shared_ptr<CountDownLatch>& cb) {
  TRACE_N_FUNC_ENTER(CamNode<Handler_T>::getName());
  std::shared_ptr<CtmNodeSyncCB> syncCB;
  if (cb) {
    syncCB = std::make_shared<CtmNodeSyncCB>(
            CamNode<Handler_T>::getName(), cb);
  }
  DataQueueHub::registerSyncCB(syncCB);
  TRACE_N_FUNC_EXIT(CamNode<Handler_T>::getName());
}

template <typename Handler_T>
CamCtmNode<Handler_T>::CtmNodeSyncCB::CtmNodeSyncCB(const char* name,
          const std::shared_ptr<CountDownLatch>& cb) {
  mName = name ? name : "";
  mCB = cb;
  mSync = 0;
}

template <typename Handler_T>
MBOOL CamCtmNode<Handler_T>::CtmNodeSyncCB::onUpdate(int sync) {
  TRACE_N_FUNC_ENTER(mName.c_str());
  std::lock_guard<std::mutex> lock(mMutex);
  if (sync && mSync == 0) {
    mCB->countDown();
  } else if (sync == 0 && mSync) {
    mCB->countBackUp();
  }
  mSync = sync;
  TRACE_N_FUNC_EXIT(mName.c_str());
  return MTRUE;
}

template <typename Handler_T>
MINT32 CamCtmNode<Handler_T>::CtmNodeSyncCB::getStatus() {
  std::lock_guard<std::mutex> lock(mMutex);
  return mSync;
}

template <typename Handler_T>
MBOOL CamCtmNode<Handler_T>::onStart() {
  TRACE_FUNC_ENTER();
  CTM_NODE_SERIAL_POST(onNodeStart);
  TRACE_FUNC_EXIT();
  return MTRUE;
}

template <typename Handler_T>
MBOOL CamCtmNode<Handler_T>::onStop() {
  TRACE_FUNC_ENTER();
  CTM_NODE_SERIAL_POST_BLOCKING(onNodeStop);
  TRACE_FUNC_EXIT();
  return MTRUE;
}

};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam

#include "PipeLogHeaderEnd.h"
#endif  // FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_CAMCTMNODE_H_
