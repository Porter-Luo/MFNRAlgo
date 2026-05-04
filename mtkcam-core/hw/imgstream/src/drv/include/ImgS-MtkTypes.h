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

#ifndef HW_IMGSTREAM_SRC_DRV_INCLUDE_IMGS_MTKTYPES_H_
#define HW_IMGSTREAM_SRC_DRV_INCLUDE_IMGS_MTKTYPES_H_

#include <linux/media.h>
#include <mtk_header_desc.h>

#include <cstdint>
#include <iomanip>
#include <ios>
#include <sstream>
#include <string>

#include "ImgS-LinuxTypes.h"


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// MTK Imgsys Types
// defined in device/mediatek/<platform>/kernel-headers/mtk_header_desc.h
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

static inline std::string toString(const struct v4l2_ext_plane& o) {
  std::ostringstream oss;
  oss << '{';
  oss << " .fd=" << o.m.dma_buf.fd;
  oss << " .offset=" << o.m.dma_buf.offset;
  oss << " }";
  return oss.str();
}

static inline std::string toString(const struct v4l2_ext_buffer& o) {
  std::ostringstream oss;
  oss << '{';
  oss << " .num_planes=" << o.num_planes;
  oss << " .planes[" << sizeof(o.planes)/sizeof(o.planes[0]) << "]={";
  for (size_t i = 0; i < sizeof(o.planes)/sizeof(o.planes[0]); i++) {
    oss << " " << ::toString(o.planes[i]);
  }
  oss << " }";
  oss << " }";
  return oss.str();
}

static inline std::string toString(const struct plane_pix_format& o) {
  std::ostringstream oss;
  oss << '{';
  oss << " .sizeimage=" << o.sizeimage;
  oss << " .bytesperline=" << o.bytesperline;
  oss << " }";
  return oss.str();
}

static inline std::string toString(const struct pix_format_mplane& o) {
  std::ostringstream oss;
  oss << '{';
  oss << " .width=" << o.width;
  oss << " .height=" << o.height;
  oss << " .pixelformat=0x" << std::hex << o.pixelformat << std::dec;
  oss << " .plane_fmt[" << sizeof(o.plane_fmt)/sizeof(o.plane_fmt[0]) << "]={";
  for (size_t i = 0; i < sizeof(o.plane_fmt)/sizeof(o.plane_fmt[0]); i++) {
    oss << " " << ::toString(o.plane_fmt[i]);
  }
  oss << " }";
  oss << " }";
  return oss.str();
}

static inline std::string toString(const struct buf_format& o) {
  std::ostringstream oss;
  oss << '{';
  oss << " .fmt.pix_mp=" << ::toString(o.fmt.pix_mp);
  oss << " }";
  return oss.str();
}

static inline std::string toString(const struct mtk_imgsys_crop& o) {
  std::ostringstream oss;
  oss << '{';
  oss << " .c=" << ::toString(o.c);
  oss << " .left_subpix=" << ::toString(o.left_subpix);
  oss << " .top_subpix=" << ::toString(o.top_subpix);
  oss << " .width_subpix=" << ::toString(o.width_subpix);
  oss << " .height_subpix=" << ::toString(o.height_subpix);
  oss << " }";
  return oss.str();
}

static inline std::string toString(const struct buf_info& o) {
  std::ostringstream oss;
  oss << '{';
  oss << " .buf=" << ::toString(o.buf);
  oss << " .fmt=" << ::toString(o.fmt);
  oss << " .crop=" << ::toString(o.crop);
  oss << " .rotation=" << o.rotation;
  oss << " .hflip=" << o.hflip;
//  oss << " .vflip=" << o.vflip;
  oss << " .resizeratio=" << static_cast<uint32_t>(o.resizeratio);
//  oss << " .secu=" << o.secu;
  oss << " }";
  return oss.str();
}


#endif  // HW_IMGSTREAM_SRC_DRV_INCLUDE_IMGS_MTKTYPES_H_
