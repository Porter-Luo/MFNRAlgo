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

#define LOG_TAG "MtkCam/P1NodeImp"

#include <memory>

#include "./include/Meta.h"
#include "./include/P1NodeImp.h"

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

Meta::Meta(StreamId_T streamId,
           STREAM_META meta_type,
           std::weak_ptr<P1NodeImp>& p1,
           std::shared_ptr<IPipelineFrame>& frame)
    : mdata(nullptr),
      mwp1_helper(p1),
      mpframe(frame),
      mStreamId(streamId),
      mMeta_type(meta_type),
      mClassName(__FUNCTION__) {}

Meta::Meta(const Meta& m) : mClassName(__FUNCTION__) {
  mdata = m.mdata;
  mwp1_helper = m.mwp1_helper;
  mpframe = m.mpframe;
  mStreamId = m.mStreamId;
  mMeta_type = m.mMeta_type;
  mpMetaStreamBuffer = m.mpMetaStreamBuffer;
}

int32_t Meta::init() {
  IStreamBufferSet& rStreamBufferSet = mpframe->getStreamBufferSet();
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  int32_t const err = sp1_helper->ensureMetaBufferAvailable_(
      mpframe->getFrameNo(), mStreamId, rStreamBufferSet, mpMetaStreamBuffer);
  if (unlikely(err != 0)) {
    MY_LOGE("acqure metadata streamBuffer(%#" PRIx64 ") is failed", mStreamId);
    return err;
  }
  return 0;
}

int32_t Meta::acquire(MBOOL isWriteUsage) {
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  if (isWriteUsage)
    mdata = mpMetaStreamBuffer->tryWriteLock(sp1_helper->getNodeName());
  else
    mdata = mpMetaStreamBuffer->tryReadLock(sp1_helper->getNodeName());

  if (unlikely(mdata == nullptr)) {
    MY_LOGE("acquire metadata(%#" PRIx64 ") is failed", mStreamId);
    return -EINVAL;
  }
  return 0;
}

int32_t Meta::release(MBOOL isControl) {
  if (!isControl)
    mpMetaStreamBuffer->markStatus(!mbSucess ? STREAM_BUFFER_STATUS::WRITE_ERROR
                                             : STREAM_BUFFER_STATUS::WRITE_OK);
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  mpMetaStreamBuffer->unlock(sp1_helper->getNodeName(), mdata);
  IStreamBufferSet& rStreamBufferSet = mpframe->getStreamBufferSet();
  MUINT32 uStatus =
      (IUsersManager::UserStatus::RELEASE | IUsersManager::UserStatus::USED);
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("release metadata(%#" PRIx64 ") fail", mStreamId);
    return -EINVAL;
  }
  rStreamBufferSet.markUserStatus(mStreamId, sp1_helper->getNodeId(), uStatus);
  return 0;
}

int32_t Meta::uninit() {
  return 0;
}

int32_t Meta::updateStatus(MBOOL bSucess) {
  mbSucess = bSucess;
  return 0;
}

};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
