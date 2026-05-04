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

// public headers
#include <mtkcam-interfaces/isphal/Buffer.h>

// private headers
#define LOG_TAG "halisp-Buffer"
#include <isphalimp/utils/Log.h>
#include <Log_util.h>

namespace mtk {
namespace isphal {

Buffer::Buffer() : Buffer(0, 0, 0, 0) {
    m_stride_in_bytes = 0;
}


Buffer::Buffer(intptr_t va, int fd, size_t offset, size_t buf_size,
    NSCam::EImageFormat format)
        : m_va(va), m_fd(fd), m_offset(offset)
        , m_buffersize(buf_size)
        , m_format(format)
        , m_width(0)
        , m_height(0)
        , m_stride_in_bytes(0)
        , m_2dimension(false) {
    /* verify the arguments */
    const bool b_verified_info = [&]() {
        /* checks if any address is valid */
        const bool b_addr = (m_va != 0) || (m_fd != 0);
        return b_addr
            /* if any address is valid, buffer size must be greater than 0 */
            ? (m_buffersize > 0)
            /* if there's no any address info, no buffer size either */
            : (m_buffersize <= 0);
    }();


    if (!b_verified_info) {
        HAL_LLE1("wrong info, va=%" PRIdPTR ", fd=%d, bufSize=%zu",
                 m_va, m_fd, m_buffersize);
        m_va = 0;
        m_fd = 0;
        m_buffersize = 0;
    }
}

// 2 Dimension Buffer
Buffer::Buffer(intptr_t va, int fd, size_t offset, size_t buf_size,
               NSCam::EImageFormat format,
               size_t width, size_t height, size_t stride_in_bytes)
        : m_va(va), m_fd(fd), m_offset(offset)
        , m_buffersize(buf_size)
        , m_format(format)
        , m_width(width)
        , m_height(height)
        , m_stride_in_bytes(stride_in_bytes)
        , m_2dimension(true) {
    /* verify the arguments */
    const bool b_verified_info = [&]() {
        /* checks if any address is valid */
        const bool b_addr = (m_va != 0) || (m_fd != 0);
        return b_addr
            /* if any address is valid, buffer size must be greater than 0 */
            ? (m_buffersize > 0)
            /* if there's no any address info, no buffer size either */
            : (m_buffersize <= 0);
    }();


    if (!b_verified_info) {
        HAL_LLE1("wrong info, va=%" PRIdPTR ", fd=%d, bufSize=%zu",
                 m_va, m_fd, m_buffersize);
        m_va = 0;
        m_fd = 0;
        m_buffersize = 0;
    }
}

Buffer::~Buffer() {}


bool Buffer::isEmpty() const {
    return m_buffersize <= 0;
}


intptr_t Buffer::getVa() const {
    return m_va;
}


int Buffer::getFd() const {
    return m_fd;
}


size_t Buffer::getBufferSize() const {
    return m_buffersize;
}

NSCam::EImageFormat Buffer::getBufferFormat() const {
    return m_format;
}

size_t Buffer::getOffset() const {
      return m_offset;
}

  size_t Buffer::getWidth() const {
    return m_width;
}

size_t Buffer::getHeight() const {
    return m_height;
}

size_t Buffer::getStride() const {
    return m_stride_in_bytes;
}

void Buffer::reset(const Buffer* p_target /* = nullptr */) {
    if (p_target)
        *this = *p_target;
    else
        *this = Buffer();
}


bool Buffer::operator==(const Buffer& rhs) const {
    if (this == &rhs) return true;
    return (m_va == rhs.m_va) && (m_fd == rhs.m_fd)
        && (m_buffersize == rhs.m_buffersize);
}


bool Buffer::operator!=(const Buffer& rhs) const {
    return !(*this == rhs);
}


Buffer::operator bool() const {
    return m_buffersize > 0;
}


};  // namespace isphal
};  // namespace mtk

