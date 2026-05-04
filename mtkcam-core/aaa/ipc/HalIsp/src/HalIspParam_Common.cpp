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
#define LOG_TAG "HalIspParam_Common"

#include <HalIspParam_Common.h>
#include <IPCCommon.h>
#include <IPCLog.h>
#include <algorithm>
#include <utility>

namespace mtk {
namespace ipc {
namespace isphal {

/**
 * Buffer
 */
Buffer& Buffer::operator=(const mtk::isphal::Buffer& buffer) {
  va = buffer.getVa();
  fd = buffer.getFd();
  offset = buffer.getOffset();
  buffersize = buffer.getBufferSize();

  return *this;
}

void Buffer::copyTo(mtk::isphal::Buffer& buffer, bool addrWithOffset) {
  mtk::isphal::Buffer* tmpBuffer;

  if (addrWithOffset) {
    tmpBuffer = new mtk::isphal::Buffer(va + offset, fd, offset, buffersize);
  } else {
    tmpBuffer = new mtk::isphal::Buffer(va, fd, offset, buffersize);
  }
  if (tmpBuffer == NULL) {
    IPC_LOGE("unable to allocate memory for tmp buffer");
    return;
  }

  buffer.reset(tmpBuffer);
  delete tmpBuffer;
}

/**
 * ImageBuffer
 */
ImageBuffer& ImageBuffer::operator=(
    const mtk::isphal::ImageBuffer& imageBuffer) {
  m_buffer = imageBuffer.getBuffer();

  m_width = imageBuffer.getWidth();
  m_height = imageBuffer.getHeight();
  m_bit_depth = imageBuffer.getBitDepth();
  m_image_domain = imageBuffer.getImageDomain();

  return *this;
}

void ImageBuffer::copyTo(mtk::isphal::ImageBuffer& imageBuffer) {
  mtk::isphal::Buffer buf;

  m_buffer.copyTo(buf);
  mtk::isphal::ImageBuffer imgBuf(m_width, m_height, m_bit_depth,
                                  m_image_domain, buf);
  imageBuffer = imgBuf;
}

/**
 * IspTuningBufferP1
 */
IspTuningBufferP1& IspTuningBufferP1::operator=(
    const mtk::isphal::IspTuningBufferP1* tuningBuffer) {
  p1_meta_buffer = tuningBuffer->p1_meta_buffer;

  if (tuningBuffer->out_image.size() > MAX_P1_OUT_IMAGE_NUM) {
    IPC_LOGE("The size of out_image is not enough (%d < %zu)",
             MAX_P1_OUT_IMAGE_RZINFO_NUM, tuningBuffer->out_image.size());
  } else {
    std::copy(tuningBuffer->out_image.begin(), tuningBuffer->out_image.end(),
              out_image);
    out_image_num = tuningBuffer->out_image.size();
  }

  return *this;
}

void IspTuningBufferP1::copyTo(mtk::isphal::IspTuningBufferP1* tuningBuffer) {
  p1_meta_buffer.copyTo(tuningBuffer->p1_meta_buffer);

  tuningBuffer->out_image.resize(out_image_num);
  for (int i = 0; i < out_image_num; i++) {
    auto& out_img = tuningBuffer->out_image[i].first;
    out_image[i].first.copyTo(out_img);
  }
}

/**
 * IspTuningBufferP2
 */
IspTuningBufferP2& IspTuningBufferP2::operator=(
    const mtk::isphal::IspTuningBufferP2* tuningBuffer) {
  p2_meta_buffer = tuningBuffer->p2_meta_buffer;
  return *this;
}

void IspTuningBufferP2::copyTo(mtk::isphal::IspTuningBufferP2* tuningBuffer) {
  p2_meta_buffer.copyTo(tuningBuffer->p2_meta_buffer);
}

/**
 * IspTuningStatisticsP1
 */
IspTuningStatisticsP1& IspTuningStatisticsP1::operator=(
    const mtk::isphal::IspTuningStatisticsP1& p1) {
  camsys_statistics = p1.camsys_statistics;
  return *this;
}

void IspTuningStatisticsP1::copyTo(mtk::isphal::IspTuningStatisticsP1& p1) {
  camsys_statistics.copyTo(p1.camsys_statistics);
}

/**
 * IspTuningStatisticsP2
 */
IspTuningStatisticsP2& IspTuningStatisticsP2::operator=(
    const mtk::isphal::IspTuningStatisticsP2* tuningStatistics) {
  camsys_statistics = tuningStatistics->camsys_statistics;
  imgsys_statistics = tuningStatistics->imgsys_statistics;
  imgsys_hist_buffer = tuningStatistics->imgsys_hist_buffer;

  // reserved
  uint32_t idx = 0;
  for (auto& it : tuningStatistics->reserved) {
    const mtk::isphal::Buffer& buffer = it.second;
    reserved[idx].bufType = it.first;
    reserved[idx].buffer = buffer;
    idx++;
  }
  reserved_size = tuningStatistics->reserved.size();

  return *this;
}

void IspTuningStatisticsP2::copyTo(
    mtk::isphal::IspTuningStatisticsP2* tuningStatistics) {
  camsys_statistics.copyTo(tuningStatistics->camsys_statistics);
  imgsys_statistics.copyTo(tuningStatistics->imgsys_statistics);
  imgsys_hist_buffer.copyTo(tuningStatistics->imgsys_hist_buffer);

  tuningStatistics->reserved.clear();
  for (uint32_t i = 0; i < reserved_size; i++) {
    bool addrWithOffset = true;
    Buffer& buffer = reserved[i].buffer;
    mtk::isphal::kISPExtBuf type = reserved[i].bufType;
    buffer.copyTo(tuningStatistics->reserved[type], addrWithOffset);
  }
}

}  // namespace isphal
}  // namespace ipc
}  // namespace mtk
