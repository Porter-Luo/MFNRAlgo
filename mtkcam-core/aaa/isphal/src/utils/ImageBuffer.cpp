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
#include <mtkcam-interfaces/isphal/ImageBuffer.h>
#include <mtkcam-interfaces/isphal/Buffer.h>

// private headers
#define LOG_TAG "halisp-ImageBuffer"
#include <isphalimp/utils/Log.h>
#include <Log_util.h>

#include <utility>

namespace mtk {
namespace isphal {

ImageBuffer::ImageBuffer() :
        m_width(0),
        m_height(0),
        m_bit_depth(0),
        m_image_domain(kImageDomainUnknown),
        m_color_space(mcam::Dataspace::UNKNOWN) {}

ImageBuffer::ImageBuffer(
        size_t w,
        size_t h,
        size_t bit_depth,
        ImageDomain image_domain,
        const Buffer& buffer,
        mcam::Dataspace color_space)
        : m_width(w), m_height(h),
        m_bit_depth(bit_depth),
        m_image_domain(image_domain),
        m_color_space(color_space) {
    // check width, height must be greater than 0
    if (m_width <= 0 || m_height <= 0) {
        HAL_LLE1("Invalid ImageBuffer since width or height is 0");
        goto LB_ERROR;
    }

    // check Buffer is ok or not
    if (!buffer) {
        HAL_LLE1("Invalid ImageBuffer since the given Buffer is empty");
        goto LB_ERROR;
    }

    m_buffer = std::move(buffer);
    return;

LB_ERROR:
    m_width = 0;
    m_height = 0;
}

ImageBuffer::ImageBuffer(
        size_t w,
        size_t h,
        size_t bit_depth,
        ImageDomain image_domain,
        mcam::Dataspace color_space)
        : m_width(w), m_height(h),
        m_bit_depth(bit_depth),
        m_image_domain(image_domain),
        m_color_space(color_space) {
    // check width, height must be greater than 0
    if (m_width <= 0 || m_height <= 0) {
        HAL_LLE1("Invalid ImageBuffer since width or height is 0");
        goto LB_ERROR2;
    }

    return;

LB_ERROR2:
    m_width = 0;
    m_height = 0;
}

Buffer ImageBuffer::getBuffer() const {
    return m_buffer;
}

Buffer& ImageBuffer::getRefBuffer() {
      return m_buffer;
}

void ImageBuffer::set(
    size_t w, size_t h, size_t bit_depth, ImageDomain domain) {
    m_width = w;
    m_height = h;
    m_bit_depth = bit_depth;
    m_image_domain = domain;
}

int ImageBuffer::getVa() const {
    return m_buffer.getVa();
}


int ImageBuffer::getFd() const {
    return m_buffer.getFd();
}


size_t ImageBuffer::getBufferSize() const {
    return m_buffer.getBufferSize();
}


size_t ImageBuffer::getWidth() const {
    return m_width;
}


size_t ImageBuffer::getHeight() const {
    return m_height;
}

size_t ImageBuffer::getBitDepth() const {
      return m_bit_depth;
}

ImageDomain ImageBuffer::getImageDomain() const {
      return m_image_domain;
}

mcam::Dataspace ImageBuffer::getColorSpace() const {
      return m_color_space;
}

bool ImageBuffer::operator==(const ImageBuffer& rhs) const {
    if (this == &rhs) return true;
    return m_width == rhs.m_width
        && m_height == rhs.m_height
        && [&]() -> bool {
                const bool b = (m_buffer == rhs.m_buffer);
                if (!b)
                    return false;
                else
                    return true;
        }();
}


bool ImageBuffer::operator!=(const ImageBuffer& rhs) const {
    return !(*this == rhs);
}


ImageBuffer::operator bool() const {
    return (m_width > 0) && (m_height > 0);
}


};  // namespace isphal
};  // namespace mtk

