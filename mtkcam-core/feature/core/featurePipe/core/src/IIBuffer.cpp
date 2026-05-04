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
#include <memory>

#include "../include/IIBuffer.h"

#include "../include/DebugControl.h"
#define PIPE_TRACE TRACE_IIBUFFER
#define PIPE_CLASS_TAG "IIBuffer"
#include "../include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_COMMON);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

using mcam::IImageBuffer;

IIBuffer::IIBuffer() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

IIBuffer::~IIBuffer() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MBOOL IIBuffer::getOwnerID(const SharedBufferPool* pool, MUINT32& id) const {
  (void)pool;
  (void)id;
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return MFALSE;
}

MBOOL IIBuffer::changeOwnerID(const SharedBufferPool* pool,
                              unsigned newID,
                              unsigned& oldID) {
  (void)pool;
  (void)newID;
  (void)oldID;
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return MFALSE;
}

MSize IIBuffer::getImgSize() const {
  TRACE_FUNC_ENTER();
  mcam::IImageBuffer* ptr = getBufPtr();
  MSize ret = ptr ? ptr->getImgSize() : MSize();
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL IIBuffer::setExtParam(const MSize& size) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  mcam::IImageBuffer* ptr = getBufPtr();
  if (ptr) {
    MSize oldSize = ptr->getImgSize();
    ret = (size == oldSize) || ptr->setExtParam(size);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MINT64 IIBuffer::getTimestamp() const {
  TRACE_FUNC_ENTER();
  mcam::IImageBuffer* ptr = getBufPtr();
  MINT64 ret = ptr ? ptr->getTimestamp() : 0;
  TRACE_FUNC_EXIT();
  return ret;
}

MVOID IIBuffer::setTimestamp(MINT64 timestamp) {
  TRACE_FUNC_ENTER();
  mcam::IImageBuffer* ptr = getBufPtr();
  if (ptr) {
    ptr->setTimestamp(timestamp);
  }
  TRACE_FUNC_EXIT();
}

MBOOL IIBuffer::syncCache(mcam::CacheCtrl ctrl) {
  TRACE_FUNC_ENTER();
  mcam::IImageBuffer* ptr = getBufPtr();
  MBOOL ret = ptr ? ptr->syncCache(ctrl) : MFALSE;
  TRACE_FUNC_EXIT();
  return ret;
}

MINTPTR IIBuffer::getBufVA(size_t index) const {
  TRACE_FUNC_ENTER();
  mcam::IImageBuffer* ptr = getBufPtr();
  MINTPTR ret = ptr ? ptr->getBufVA(index) : NULL;
  TRACE_FUNC_EXIT();
  return ret;
}

std::shared_ptr<IIBuffer> IIBuffer::remakeBuffer(const MSize& size) {
  (void)size;
  return NULL;
}

MBOOL IIBuffer::erase() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  mcam::IImageBuffer* buffer = getBufPtr();
  if (buffer != NULL) {
    for (unsigned i = 0, n = buffer->getPlaneCount(); i < n; ++i) {
      void* ptr = reinterpret_cast<void*>(buffer->getBufVA(i));
      unsigned size = buffer->getBufSizeInBytes(i);
      memset(ptr, 0, size);
    }
    ret = MTRUE;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

IIBuffer_IImageBuffer::IIBuffer_IImageBuffer(mcam::IImageBuffer* buffer)
    : mBuffer(buffer) {}

IIBuffer_IImageBuffer::~IIBuffer_IImageBuffer() {}

mcam::IImageBuffer* IIBuffer_IImageBuffer::getBufPtr() const {
  return mBuffer;
}

ImgBuffer makeIIBuffer(mcam::IImageBuffer* buffer) {
  return buffer ? std::make_shared<IIBuffer_IImageBuffer>(buffer) : NULL;
}


};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam
