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

#ifndef AAA_ISPHAL_INCLUDE_ISPHAL_UTILS_STATISTICBUFFER_H_
#define AAA_ISPHAL_INCLUDE_ISPHAL_UTILS_STATISTICBUFFER_H_

#include <mtkcam-interfaces/isphal/Buffer.h>  // mtk::isphal::Buffer

#include <cstddef>  // size_t

namespace mtk {
namespace isphal {

/**
 * StatisticBuffer is a class to describe a statistic buffer, once the buffer
 * has been created, the information cannot be updated. If someone wants to
 * modify the information, it's better to create a new one.
 */
class StatisticBuffer {
 public:
    StatisticBuffer();

    /**
     * Constructor to create a StatisticBuffer which bytes per pixel is 1, and
     * buffer size equals to data size.
     *  @param va       Virtual address to the buffer.
     *  @param pa       Physical address to the buffer (can be 0).
     *  @param fd       File descriptor to the buffer (can be 0).
     *  @param width    Buffer width in pixel.
     *  @param height   Buffer height in pixel.
     */
    explicit StatisticBuffer(
            int va, int pa, int fd, size_t width, size_t height);

    /**
     * Constructor to create a StatisticBuffer with the given information.
     *  @param va       Virtual address to the buffer.
     *  @param pa       Physical address to the buffer (can be 0).
     *  @param fd       File descriptor to the buffer (can be 0).
     *  @param width    Buffer width in pixel.
     *  @param height   Buffer height in pixel.
     *  @param stride   Buffer stride per line, in bytes.
     *  @param scanlines Buffer scanlines, in lines.
     *  @param bpp      Bytes per pixel.
     *  @param buffer_size The real buffer size, basically, it might be
     *                     |stride| * |scanlines| * |bpp|.
     */
    explicit StatisticBuffer(
            int va, int pa, int fd,
            size_t width, size_t height,
            size_t stride, size_t scanlines,
            size_t bpp,
            size_t buffer_size);

    /**
     * Construct a StatisticBuffer according the given Buffer. The bytes per
     * pixel and height would be set to 1.
     *  @param buffer   The given Buffer instance.
     */
    explicit StatisticBuffer(const Buffer& buffer);

    virtual ~StatisticBuffer() = default;

 public:  // copyable & movable
    StatisticBuffer(const StatisticBuffer&) = default;
    StatisticBuffer(StatisticBuffer&&) = default;
    StatisticBuffer& operator=(const StatisticBuffer&) = default;
    StatisticBuffer& operator=(StatisticBuffer&&) = default;

 public:  // inline methods
    /**
     * Copy the Buffer instance.
     *  @return The Buffer instance that StatisticBuffer owns.
     */
    inline Buffer getBuffer() const { return m_buffer; }

    /**
     * Get the virtual address info.
     *  @return Virtual address.
     */
    inline int getVa() const { return m_buffer.getVa(); }

    /**
     * Get the physical address info (maybe 0).
     *  @return Physical address.
     */
    inline int getPa() const { return m_buffer.getPa(); }

    /**
     * Get the file descriptor (maybe 0).
     *  @return File descriptor.
     */
    inline int getFd() const { return m_buffer.getFd(); }

    /**
     * Get the width info.
     *  @return Width in pixel.
     */
    inline size_t getWidth() const { return m_width; }

    /**
     * Get the height info.
     *  @return Height in pixel.
     */
    inline size_t getHeight() const { return m_height; }

    /**
     * Get the stride info (unit is byte).
     *  @return Stride in bytes.
     */
    inline size_t getStride() const { return m_stride; }

    /**
     * Get the scanlines info (unit is line).
     *  @return Scanlines in line.
     */
    inline size_t getScanlines() const { return m_scanlines; }

    /**
     * Get the information that how many bytes to sample a pixel.
     *  @return Bytes per pixel.
     */
    inline size_t getBytesPerPixel() const { return m_bytes_per_pixel; }

    /**
     * Reset StatisticBuffer to an empty buffer if given a nullptr, or reset
     * StatisticBuffer to the given StatisticBuffer by copy.
     *  @param target   The target to be reset.
     */
    void reset(const StatisticBuffer* target = nullptr);

 public:  // operator bool, ==, !=
    inline operator bool() {
        return (m_width != 0) && (m_height != 0) && (!!m_buffer);
    }
    bool operator==(const StatisticBuffer& rhs) const;
    bool operator!=(const StatisticBuffer& rhs) const;

 public:  // forbidden operators
    bool operator+(const StatisticBuffer&) = delete;
    bool operator-(const StatisticBuffer&) = delete;
    bool operator*(const StatisticBuffer&) = delete;
    bool operator/(const StatisticBuffer&) = delete;

 private:
    mtk::isphal::Buffer m_buffer;
    size_t m_width;
    size_t m_height;
    size_t m_stride;
    size_t m_scanlines;
    size_t m_bytes_per_pixel;
};

};  // namespace isphal
};  // namespace mtk

#endif  // AAA_ISPHAL_INCLUDE_ISPHAL_UTILS_STATISTICBUFFER_H_

