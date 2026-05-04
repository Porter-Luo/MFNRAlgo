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

#ifndef FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_DATAQUEUE_H_
#define FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_DATAQUEUE_H_

#include <mtkcam-core/utils/Compiler.h>

#include "DataQueue_t.h"
#include "DebugControl.h"
#include "PipeLogHeaderBegin.h"
#define PIPE_TRACE TRACE_DATAQUEUE_HUB
#define PIPE_CLASS_TAG "DataQueueHub"
#define PIPE_ULOG_TAG NSCam::Utils::ULog::MOD_FPIPE_COMMON
#include "PipeLog.h"

#include <queue>
#include <thread>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {


template <typename Data_T>
void DataQueue<Data_T>::enque(const Data_T& d, uint32_t key) {
  TRACE_FUNC_ENTER();
  uint32_t id = key % mSize;
  bool ready = mDataReady[id].exchange(true,
          std::memory_order_acquire);
  while (ready) {
    MY_LOGW("try to enque %s %u-th slot ready:%u, sleep 5 ms and retry, "
            "depth not enough or same req enque twice!",
            mQueueHub->dataQueueHubName(), id, ready);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    ready = mDataReady[id].exchange(true,
          std::memory_order_acquire);
  }
  mData[id] = d;
  mQueueHub->notifyEnque(id);
  TRACE_FUNC_EXIT();
}

template <typename Data_T>
void DataQueue<Data_T>::free(uint32_t key) {
  TRACE_FUNC_ENTER();
  uint32_t id = key % mSize;
  bool ready = mDataReady[id].exchange(false, std::memory_order_acquire);
  mData[id] = Data_T();
  TRACE_FUNC_EXIT();
}

template <typename Data_T>
bool DataQueue<Data_T>::ready(uint32_t key) const {
  uint32_t id = key % mSize;
  return mDataReady[id].load(std::memory_order_acquire);
}

template <typename Data_T>
Data_T& DataQueue<Data_T>::operator[](uint32_t key) {
  uint32_t id = key % mSize;
  return mData[id];
}

template <typename Data_T>
void DataQueue<Data_T>::init(DataQueueHub* hub,
        const enum DataQueueType& type) {
  TRACE_FUNC_ENTER();
  // reset data
  mData.clear();
  mDataReady.clear();
  // set variable
  mType = type;
  mQueueHub = hub;
  mSize = mQueueHub->depth();
  mData.resize(mSize);
  for (uint32_t i = 0; i < mSize; i++) {
    mDataReady.emplace_back(false);
  }
  TRACE_FUNC_EXIT();
}

template <typename Data_T>
DataQueue<Data_T>::DataQueue() : mQueueHub(nullptr) {
}

template <typename Data_T>
DataQueue<Data_T>::~DataQueue() {
}

};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam

#include "PipeLogHeaderEnd.h"
#endif  // FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_DATAQUEUE_H_
