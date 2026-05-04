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

#include <memory>
#include <utility>
#include <vector>

#include "simu/Plus.h"


// Implementation of common Procs are here

namespace NSCam {

using Proc::RequestId;
using Proc::ProcInput;
using Proc::ProcOutput;


void deleteInternalBuffer(PlusImageBuffer* buffer) {
  // Release to pool if we have
  // Alternatively, we can use a class to pack the buffer handle,
  // and recycle buffer handle in the destructor.
  delete buffer;
}

std::shared_ptr<PlusImageBuffer> acquireInternalBuffer(
    PlusIFormat format,
    const PlusSize &size,
    int numPlanes,
    size_t stride[]) {
  return std::shared_ptr<PlusImageBuffer>(
      new PlusImageBuffer(format, size, numPlanes, stride),
      deleteInternalBuffer);
}

std::shared_ptr<PlusImageBuffer> acquireInternalBuffer(
    const PlusImageBuffer& bufferParam) {
  std::vector<size_t> strides;
  for (size_t i = 0; i < bufferParam.getPlaneCount(); i++)
    strides.push_back(bufferParam.getBufStridesInBytes(i));

  return std::shared_ptr<PlusImageBuffer>(
      new PlusImageBuffer(
          bufferParam.getImgFormat(),
          bufferParam.getImgSize(),
          bufferParam.getPlaneCount(),
          strides.data()),
      deleteInternalBuffer);
}


void P1Proc::onEnque(const ProcInput<PlusMeta>& request) {
  {
    std::lock_guard<std::mutex> lock(mMutex);
    mActive.push_back(request.requestId);
  }

  // Enque to HAL3+. We use Sleep Proc to simulate
  {
    ProcInput<int> hal3pInput;
    hal3pInput.requestId = request.requestId;
    mHal3Plus.enque(hal3pInput);
  }
}


void P1Proc::onHal3PlusCallback(const ProcOutput<int>&) {
  // Assume FIFO
  RequestId requestId = [this] {
    std::lock_guard<std::mutex> lock(mMutex);
    RequestId requestId = mActive.front();
    mActive.pop_front();
    return requestId;
  }();

  ProcInput<PlusMeta> input;
  if (queryActiveInputById(input, requestId)) {
    // Simulate the output
    auto output = std::make_shared<PlusMeta>();

    auto yuvSet = input.input->get<P1_YUV>();
    if (yuvSet) {
      for (size_t i = 0; i < P1YuvSet::size; i++) {
        auto image = yuvSet->image[i];
        if (image)
          touch(*image, *image, getInstanceId());
      }
      output->put<P1_YUV>(yuvSet);
    }

    auto rawSet = input.input->get<P1_RAW>();
    if (rawSet) {
      for (size_t i = 0; i < P1RawSet::size; i++) {
        auto image = rawSet->image[i];
        if (image)
          touch(*image, *image, getInstanceId());
      }
      output->put<P1_RAW>(rawSet);
    }

    output->put<P1_MEO>(std::make_shared<MotionEst>());
    notifyDone(requestId, std::move(output), Proc::RET_OK);
  }
}


bool MCNRProc::onRun(const ProcInput<PlusMeta>& request) {
  auto src = request.input->getNoNull<MAIN_IMG>();
  auto dest = request.input->getNoNull<MAIN_OUT_TARGET>();

  // MCNR processing. Invoke reprocessing API
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  touch(*src, *dest, getInstanceId());

  auto output = std::make_shared<PlusMeta>();
  output->put<MAIN_IMG>(dest);
  notifyDone(request.requestId, std::move(output), Proc::RET_OK);
  return true;
}


bool WarpPQ::onRun(const ProcInput<PlusMeta>& request) {
  auto output = std::make_shared<PlusMeta>();
  auto inBuffer = request.input->getNoNull<MAIN_IMG>();
  auto transform = request.input->get<MAIN_TRANSFORM>();
  auto wrot = request.input->getNoNull<MAIN_OUT_TARGET>();
  auto wdma = request.input->get<SECOND_OUT_TARGET>();

  // MDP-reprocess here
  (void)inBuffer;  // Avoid warning
  (void)transform;
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  touch(*inBuffer, *wrot, getInstanceId());

  output->put<MAIN_IMG>(wrot);
  if (wdma) {
    touch(*inBuffer, *wdma, getInstanceId());
    output->put<SECOND_IMG>(wdma);
  }

  notifyDone(request.requestId, std::move(output), Proc::RET_OK);

  return true;
}


bool SsvpWpe::onRun(const ProcInput<PlusMeta>& request) {
  auto inBuffer = request.input->getNoNull<MAIN_IMG>();
  auto outBuffer = request.input->getNoNull<MAIN_OUT_TARGET>();
  request.input->getNoNull<SSVP_WPE_CTRL>();

  // Simulate Ssvp-call here
  std::this_thread::sleep_for(std::chrono::milliseconds(8));
  touch(*inBuffer, *outBuffer, getInstanceId());

  auto output = std::make_shared<PlusMeta>();
  output->put<MAIN_IMG>(outBuffer);

  notifyDone(request.requestId, std::move(output), Proc::RET_OK);

  return true;
}

}  // namespace NSCam

