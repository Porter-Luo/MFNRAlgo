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

#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_UTILS_EXIFSWTAG_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_UTILS_EXIFSWTAG_H_

// debug header
#include <debug_exif/aaa/dbg_aaa_param.h>

#define STRING(MOD) #MOD
#define ENUM_START(MOD) NSIspExifDebug::SW_##MOD##_START
#define ENUM_END(MOD) NSIspExifDebug::SW_##MOD##_END

#define GET_SW_TAG_POINTER(MOD_NAME, SRC_SIZE, DEST_BUF) ({ \
    void* ret = nullptr; \
    mtk::isphal::module_exif_info exif_info = {}; \
    exif_info.module_name = STRING(MOD_NAME); \
    exif_info.src_buf_size = SRC_SIZE; \
    exif_info.p_dest_buf = DEST_BUF; \
    exif_info.eStart =  ENUM_START(MOD_NAME); \
    exif_info.eEnd = ENUM_END(MOD_NAME); \
    ret = getExifSwTagPointer(exif_info); \
    ret; \
  })

namespace mtk {
namespace isphal {

/**
 * get camsys exif message.
 *  @module_name: module name between "SW_" & "_START"
 *  @src_buf_size: size of algo source exif (in bytes)
 *  @p_dest_buf: start point of isp exif sw tag
 *  @eStart: SW_TAG eNum start point
 *  @eEnd: SW_TAG eNum end point
 */
struct module_exif_info{
    const char* module_name;
    uint32_t src_buf_size;
    void* p_dest_buf;
    enum NSIspExifDebug::IspDebugTagID eStart;
    enum NSIspExifDebug::IspDebugTagID eEnd;
};

/**
 * Get a pointer to write EXIF info for specific module
 *  @param[in] exif_info  Module exif info
 *  @return               Pointer for specific module to write SW_TAG
 */
void* getExifSwTagPointer(module_exif_info& exif_info);

};  // namespace isphal
};  // namespace mtk

#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_UTILS_EXIFSWTAG_H_

