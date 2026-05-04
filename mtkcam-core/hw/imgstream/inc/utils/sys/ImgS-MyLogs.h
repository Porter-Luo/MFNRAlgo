/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#ifndef HW_IMGSTREAM_INC_UTILS_SYS_IMGS_MYLOGS_H_
#define HW_IMGSTREAM_INC_UTILS_SYS_IMGS_MYLOGS_H_

#include "ImgS-Compiler.h"
#include "ImgS-Logs.h"
#include "ImgS-Properties.h"


#define MY_LOGV(fmt, arg...) IMGS_LOGV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) IMGS_LOGD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGK(fmt, arg...) IMGS_LOGK("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) IMGS_LOGI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) IMGS_LOGW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) IMGS_LOGE("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) IMGS_LOGF("[%s] " fmt, __FUNCTION__, ##arg)

#define MY_LOG_IF(l, c, ...) do { if (c) { MY_LOG##l(__VA_ARGS__); } } while (0)

#if MTKCAM_TARGET_BUILD_VARIANT == 'u'
// User Build
#define MY_LOGV_IF(c, ...) MY_LOG_IF(V, cc_unlikely(c), __VA_ARGS__)
#define MY_LOGD_IF(c, ...) MY_LOG_IF(D, cc_unlikely(c), __VA_ARGS__)
#define MY_LOGK_IF(c, ...) MY_LOG_IF(K, cc_unlikely(c), __VA_ARGS__)
#define MY_LOGI_IF(c, ...) MY_LOG_IF(I, cc_unlikely(c), __VA_ARGS__)
#define MY_LOGW_IF(c, ...) MY_LOG_IF(W, cc_unlikely(c), __VA_ARGS__)
#define MY_LOGE_IF(c, ...) MY_LOG_IF(E, cc_unlikely(c), __VA_ARGS__)
#define MY_LOGF_IF(c, ...) MY_LOG_IF(F, cc_unlikely(c), __VA_ARGS__)
#else
// Non-User Build
#define MY_LOGV_IF(c, ...) MY_LOG_IF(V,            (c), __VA_ARGS__)
#define MY_LOGD_IF(c, ...) MY_LOG_IF(D,            (c), __VA_ARGS__)
#define MY_LOGK_IF(c, ...) MY_LOG_IF(K,            (c), __VA_ARGS__)
#define MY_LOGI_IF(c, ...) MY_LOG_IF(I,            (c), __VA_ARGS__)
#define MY_LOGW_IF(c, ...) MY_LOG_IF(W, cc_unlikely(c), __VA_ARGS__)
#define MY_LOGE_IF(c, ...) MY_LOG_IF(E, cc_unlikely(c), __VA_ARGS__)
#define MY_LOGF_IF(c, ...) MY_LOG_IF(F, cc_unlikely(c), __VA_ARGS__)
#endif


/******************************************************************************
 *
 ******************************************************************************/
#define DECLARE_LOG_VARIABLES(...)                                          \
    static const int  gMyLoglevel = imgs_property_get_int32(                \
                    "persist.vendor.camera.imgstream.myloglevel." LOG_TAG,  \
                    0);                                                     \
    static const bool gMyLoglevel0 = (gMyLoglevel >= 0);                    \
    static const bool gMyLoglevel1 = (gMyLoglevel >= 1);                    \
    static const bool gMyLoglevel2 = (gMyLoglevel >= 2);                    \
    static const bool gMyLoglevel3 = (gMyLoglevel >= 3);                    \
    static const bool gMyLoglevel4 = (gMyLoglevel >= 4);                    \
    static const bool gMyLoglevel5 = (gMyLoglevel >= 5);                    \

#define MY_LOGI0(...) MY_LOGI_IF(gMyLoglevel0, __VA_ARGS__)
#define MY_LOGI1(...) MY_LOGI_IF(gMyLoglevel1, __VA_ARGS__)
#define MY_LOGI2(...) MY_LOGI_IF(gMyLoglevel2, __VA_ARGS__)
#define MY_LOGI3(...) MY_LOGI_IF(gMyLoglevel3, __VA_ARGS__)
#define MY_LOGI4(...) MY_LOGI_IF(gMyLoglevel4, __VA_ARGS__)
#define MY_LOGI5(...) MY_LOGI_IF(gMyLoglevel5, __VA_ARGS__)


#endif  // HW_IMGSTREAM_INC_UTILS_SYS_IMGS_MYLOGS_H_
