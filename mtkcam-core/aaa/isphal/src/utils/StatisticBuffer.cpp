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
#include <isphal/utils/StatisticBuffer.h>
#include <mtkcam-interfaces/isphal/Buffer.h>  // Buffer

// private headers
#define LOG_TAG "halisp-StatisticBuffer"
#include <isphalimp/utils/Log.h>
#include <Log_util.h>

namespace mtk {
namespace isphal {

StatisticBuffer::StatisticBuffer()
        : StatisticBuffer(0, 0, 0, 0, 0, 0, 0, 0, 0) {}


StatisticBuffer::StatisticBuffer(
        int va, int pa, int fd,
        size_t width, size_t height)
        : StatisticBuffer(
                va, pa, fd, width, height, width, height, 1, width * height) {
}


StatisticBuffer::StatisticBuffer(
        int va, int pa, int fd,
        size_t width, size_t height,
        size_t stride, size_t scanlines,
        size_t bpp,
        size_t buffer_size) {
    // calculate data size automatically
    const size_t data_bytes = stride * scanlines * bpp;
    const bool valid_address = (va != 0) || (pa != 0) || (fd != 0);

    // check if the data size is valid, and address info
    if (data_bytes > buffer_size || !valid_address) {
        m_width = 0;
        m_height = 0;
        m_stride = 0;
        m_scanlines = 0;
        m_bytes_per_pixel = 0;
        HAL_LLE1("create an invalid StatisticBuffer");
        return;
    } else {
        m_width = width;
        m_height = height;
        m_stride = stride;
        m_scanlines = scanlines;
        m_bytes_per_pixel = bpp;
    }

    m_buffer = Buffer(va, pa, fd, data_bytes, buffer_size);
}


StatisticBuffer::StatisticBuffer(const Buffer& buffer)
        : m_buffer(buffer) {
    m_width = m_buffer.getDataSize();
    m_height = 1;
    m_stride = m_buffer.getBufferSize();
    m_scanlines = 1;
    m_bytes_per_pixel = 1;
}


void StatisticBuffer::reset(const StatisticBuffer* target /* = nullptr */) {
    if (target == nullptr) {
        m_width = 0;
        m_height = 0;
        m_stride = 0;
        m_scanlines = 0;
        m_bytes_per_pixel = 0;
        m_buffer = Buffer();
    } else {
        *this = *target;
    }
}


bool StatisticBuffer::operator==(const StatisticBuffer& rhs) const {
    if (this == &rhs) return true;
    return m_buffer == rhs.m_buffer
        && m_width == rhs.m_width
        && m_height == rhs.m_height
        && m_stride == rhs.m_stride
        && m_scanlines == rhs.m_scanlines
        && m_bytes_per_pixel == rhs.m_bytes_per_pixel;
}


bool StatisticBuffer::operator!=(const StatisticBuffer& rhs) const {
    return !(*this == rhs);
}


};  // namespace isphal
};  // namespace mtk

