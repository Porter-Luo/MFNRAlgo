/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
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
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek Software")
 * have been modified by MediaTek Inc. All revisions are subject to any receiver's
 * applicable license agreements with MediaTek Inc.
 */

///////////////////////////////////////////////////////////////////////////////
// No Warranty
// Except as may be otherwise agreed to in writing, no warranties of any
// kind, whether express or implied, are given by MTK with respect to any MTK
// Deliverables or any use thereof, and MTK Deliverables are provided on an
// "AS IS" basis.  MTK hereby expressly disclaims all such warranties,
// including any implied warranties of merchantability, non-infringement and
// fitness for a particular purpose and any warranties arising out of course
// of performance, course of dealing or usage of trade.  Parties further
// acknowledge that Company may, either presently and/or in the future,
// instruct MTK to assist it in the development and the implementation, in
// accordance with Company's designs, of certain softwares relating to
// Company's product(s) (the "Services").  Except as may be otherwise agreed
// to in writing, no warranties of any kind, whether express or implied, are
// given by MTK with respect to the Services provided, and the Services are
// provided on an "AS IS" basis.  Company further acknowledges that the
// Services may contain errors, that testing is important and Company is
// solely responsible for fully testing the Services and/or derivatives
// thereof before they are used, sublicensed or distributed.  Should there be
// any third party action brought against MTK, arising out of or relating to
// the Services, Company agree to fully indemnify and hold MTK harmless.
// If the parties mutually agree to enter into or continue a business
// relationship or other arrangement, the terms and conditions set forth
// hereunder shall remain effective and, unless explicitly stated otherwise,
// shall prevail in the event of a conflict in the terms in any agreements
// entered into between the parties.
////////////////////////////////////////////////////////////////////////////////
// Copyright (c) 2008, MediaTek Inc.
// All rights reserved.
//
// Unauthorized use, practice, perform, copy, distribution, reproduction,
// or disclosure of this information in whole or in part is prohibited.
////////////////////////////////////////////////////////////////////////////////

//! \file  AcdkUtility.cpp

#define LOG_TAG "AcdkUtility"

#define ISP_DRV_DEV_NAME  "/dev/camera-isp"

#define _ION_DEVICE_NAME_ "/dev/ion"

/*
 * ION_FLAG_CACHED: mappings of this buffer should be cached, ion will do cache
 * maintenance when the buffer is mapped for dma.
 */
#define ION_FLAG_CACHED 1

/*
 * ION_FLAG_CACHED_NEEDS_SYNC: mappings of this buffer will created
 * at mmap time, if this is set caches must be managed manually.
 */
#define ION_FLAG_CACHED_NEEDS_SYNC 2
#define USING_MTK_ION

#ifndef _UAPI_LINUX_ION_H
typedef int ion_user_handle_t;
#endif

#include <fcntl.h>
#include <sys/time.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <linux/dma-buf.h>
#include <mtkcam-interfaces/utils/std/Format.h>
#include <dlfcn.h>

#include <mt_iommu_port.h>

#include "ion/ion.h"
#include "linux/ion.h"
#include "linux/media-bus-format.h"
#include "linux/mtk_ion.h"

#if defined (USING_MTK_ION)
#include <sys/mman.h>
#include <ion.h>

#include <linux/ion_drv.h>
/*
#if defined(MTK_M4U_SUPPORT)
#include "2.0/m4u_lib_v2.h"
#endif
*/
#endif

#include <AcdkTypes.h>
#include <mtkcam-interfaces/def/common.h>
#include "mtkcam-interfaces/utils/debug/Properties.h"

#include "AcdkLog.h"
#include "AcdkErrCode.h"
#include "AcdkUtility.h"

#define UNUSED(x) (void)(x)

#define CAM_MEM_DRV_DEV_NAME  "/dev/camera-mem"
#define userName "AcdkUtility"
#define IMEM_MIN_ION_FD (0)

/*******************************************************************************
*
********************************************************************************/
#define PIXEL_BYTE_FP 2
#define ROUND_TO_2X(x) ((x) & (~0x1))

// #include <imem_buffer.h>
#ifndef CAM_M4U_PORT_DMA_MODULEID
#define CAM_M4U_PORT_DMA_MODULEID       M4U_PORT_CAM_IMGO
#endif
#ifdef M4U_PORT_CAM_MDP
#undef CAM_M4U_PORT_DMA_MODULEID
#define CAM_M4U_PORT_DMA_MODULEID       M4U_PORT_CAM_MDP
#endif

/*******************************************************************************
*
********************************************************************************/
static const MUINT32 g_capRange  = 8;
static MUINT32 g_capWidthRange[g_capRange] =
    {320, 640, 1024, 1280, 1600, 2048, 2560, 3264};
static MUINT32 g_capHeightRange[g_capRange] =
    {240, 480, 768, 960, 1200, 1536, 1920, 2448};

static const MUINT32 g_prvRange = 5;
static MUINT32 g_prvWidthRange[g_prvRange]  = {320, 640, 800, 960, 1280};
static MUINT32 g_prvHeightRange[g_prvRange] = {240, 480, 600, 540, 720};
MBOOL mDebugEnable;

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkUtility::ImageallocBuffer(mcam::IImageBuffer*& ppBuf,
        MUINT32 w, MUINT32 h, MUINT32 fmt, AMEM_BUF_INFO Imem) {
    UNUSED(ppBuf);
    UNUSED(w);
    UNUSED(h);
    UNUSED(fmt);
    UNUSED(Imem);

    return MTRUE;
}

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkUtility::deallocBuffer(mcam::IImageBuffer* &pBuf) {
    if (!pBuf) {
        ACDK_LOGD_IF(mDebugEnable, "free a null buffer");
        return MFALSE;
    }

    pBuf->unlockBuf(LOG_TAG);

    pBuf->decStrong(pBuf);

    pBuf = NULL;

    return MTRUE;
}

/*******************************************************************************
*
********************************************************************************/
NSACDK::AcdkUtility *NSACDK::AcdkUtility::createInstance() {
    ACDK_LOGD("createInstance");
    mDebugEnable = NSCam::Utils::Properties::property_get_int32(
                        "vendor.debug.acdk.util.log", 0);
    return new AcdkUtility;
}

/*******************************************************************************
*
********************************************************************************/
MVOID NSACDK::AcdkUtility::destroyInstance() {
}

/*******************************************************************************
*
********************************************************************************/
MVOID NSACDK::AcdkUtility::queryPrvSize(MUINT32 &oriW, MUINT32 &oriH) {
    ACDK_LOGD_IF(mDebugEnable, "oriW(%u), oriH(%u)", oriW, oriH);

    MUINT32 tempW = oriW, tempH = oriH;
    MBOOL isFound = MFALSE;

    for (MUINT32 i = 0; i < (g_prvRange - 1); ++i) {
        if ((tempW == g_prvWidthRange[i] && tempH == g_prvHeightRange[i])
            || (tempW >= g_prvWidthRange[i]
                && tempW < g_prvWidthRange[i + 1])) {
            oriW = g_prvWidthRange[i];
            oriH = g_prvHeightRange[i];
            isFound = MTRUE;
            break;
        }
    }

    if (isFound == MFALSE) {
        oriW = g_prvWidthRange[g_prvRange - 1];
        oriH = g_prvHeightRange[g_prvRange - 1];
    }

    ACDK_LOGD_IF(mDebugEnable, "before ROUND_TO_2X - oriW(%u),oriH(%u)",
            oriW, oriH);

    oriW = ROUND_TO_2X(oriW);
    oriH = ROUND_TO_2X(oriH);

    ACDK_LOGD_IF(mDebugEnable, "X - oriW(%u),oriH(%u)", oriW, oriH);
}

/*******************************************************************************
*
********************************************************************************/
MVOID NSACDK::AcdkUtility::queryCapSize(MUINT32 &oriW, MUINT32 &oriH) {
    ACDK_LOGD_IF(mDebugEnable, "oriW(%u),oriH(%u)", oriW, oriH);

    MUINT32 tempW = oriW, tempH = oriH;
    MBOOL isFound = MFALSE;

    for (MUINT32 i = 0; i < (g_capRange - 1); ++i) {
        if (tempW == g_capWidthRange[i] && tempH == g_capHeightRange[i]) {
            oriW = g_capWidthRange[i];
            oriH = g_capHeightRange[i];
            isFound = MTRUE;
            break;
        } else if (tempW >= g_capWidthRange[i]
                && tempW < g_capWidthRange[i + 1]) {
            oriW = g_capWidthRange[i + 1];
            oriH = g_capHeightRange[i + 1];
            isFound = MTRUE;
            break;
        }
    }

    if (isFound == MFALSE) {
        oriW = g_capWidthRange[g_capRange - 1];
        oriH = g_capHeightRange[g_capRange - 1];
    }

    ACDK_LOGD_IF(mDebugEnable,
        "before align 16x - oriW(%u),oriH(%u)",
        oriW, oriH);

    oriW = oriW & ~(0xf);
    oriH = oriH & ~(0xf);

    ACDK_LOGD_IF(mDebugEnable, "X - oriW(%u),oriH(%u)", oriW, oriH);
}

/*******************************************************************************
*
*******************************************************************************/
MINT32 NSACDK::AcdkUtility::queryRAWImgFormatInfo(MUINT32 const imgFmt,
                MUINT32 u4ImgWidth, MUINT32 &u4Stride, MUINT32 &pixel_byte) {
    MUINT32 stride = u4Stride;

    ACDK_LOGD_IF(mDebugEnable,
        "imgFmt(0x%x), u4ImgWidth(%u), u4Stride(%u), pixel_byte(%u)",
        imgFmt, u4ImgWidth, u4Stride, pixel_byte);

    if (u4ImgWidth % 2 || u4Stride % 2) {
        ACDK_LOGE("width and stride should be even number");
    }

    switch (imgFmt) {
    case NSCam::eImgFmt_BAYER8 :   // = 0x0001,   // Bayer format, 8-bit
        pixel_byte = 1 << PIXEL_BYTE_FP;
        break;
    case NSCam::eImgFmt_BAYER10 :  // = 0x0002,   // Bayer format, 10-bit
        pixel_byte = (5 << PIXEL_BYTE_FP) >> 2;  // 4 pixels-> 5 bytes, 1.25

        if (stride % 8) {
            stride = stride + 8 - (stride % 8);
        }

        if (u4Stride < stride) {
            ACDK_LOGE("RAW10 STRIDE SHOULD BE MULTIPLE OF 8(%u)->(%u)",
                       u4Stride, stride);
        }
        break;
    case NSCam::eImgFmt_BAYER12 :   // = 0x0004,   // Bayer format, 12-bit
        pixel_byte = (3 << PIXEL_BYTE_FP) >> 1;  // 2 pixels-> 3 bytes, 1.5

        if (stride % 4) {
            stride = stride + 4 - (stride % 4);
        }

        if (u4Stride < stride) {
                ACDK_LOGD_IF(mDebugEnable,
                        "RAW12 STRIDE SHOULD BE MULTIPLE OF 4(%u)->(%u)",
                        u4Stride, stride);
        }
        break;
    default:
        ACDK_LOGE("NOT SUPPORT imgFmt(%u)", imgFmt);
        return ACDK_RETURN_INVALID_PARA;
    }

    u4Stride = stride;
    ACDK_LOGD_IF(mDebugEnable,
                "X:imgFmt(0x%x), u4ImgWidth(%u), u4Stride(%u), pixel_byte(%u)",
                imgFmt, u4ImgWidth, u4Stride, pixel_byte);
    return ACDK_RETURN_NO_ERROR;
}

/*******************************************************************************
*
*******************************************************************************/
MINT32 NSACDK::AcdkUtility::queryRAWImgFullGInfo(MUINT32 const imgFmt,
            MUINT32 u4ImgWidth, MUINT32 &u4Stride, MUINT32 &pixel_byte) {
    MUINT32 stride = u4Stride;

    ACDK_LOGD_IF(mDebugEnable,
                "imgFmt(0x%x), u4ImgWidth(%u), u4Stride(%u), pixel_byte(%u)",
                imgFmt, u4ImgWidth, u4Stride, pixel_byte);

    if (u4ImgWidth % 2 || u4Stride % 2) {
        ACDK_LOGE("width and stride should be even number");
    }

    /*
        - mod(w*1.5*1.00,8) = 0;  // 8bit, w=16n
        - mod(w*1.5*1.25,8) = 0;  // 10bit w=64n
        - mod(w*1.5*1.50,8) = 0;  // 12bit w=32n
    */
    switch (imgFmt) {
    case NSCam::eImgFmt_FG_BAYER8 :  // = 0x0001,  // Bayer format, 8-bit
        stride = (u4ImgWidth >> 4) << 4;;
        break;
    case NSCam::eImgFmt_FG_BAYER10 :  // = 0x0002,  // Bayer format, 10-bit
        stride = (u4ImgWidth >> 6) << 6;
        break;
    case NSCam::eImgFmt_FG_BAYER12 :  // = 0x0004,  // Bayer format, 12-bit
        stride = (u4ImgWidth >> 5) << 5;
        break;
    default:
        ACDK_LOGE("NOT SUPPORT imgFmt(%u)", imgFmt);
        return ACDK_RETURN_INVALID_PARA;
    }

    u4Stride = stride;
    ACDK_LOGD_IF(mDebugEnable,
                "X:imgFmt(0x%x), u4ImgWidth(%u), u4Stride(%u), pixel_byte(%u)",
                imgFmt, u4ImgWidth, u4Stride, pixel_byte);
    return ACDK_RETURN_NO_ERROR;
}


/******************************************************************************
*
*******************************************************************************/
MINT32 NSACDK::AcdkUtility::queryImageSize(MUINT32 imgFormat,
        MUINT32 imgW, MUINT32 imgH, MUINT32 &imgSize) {
    ACDK_LOGD_IF(mDebugEnable, "imgFormat(0x%x)", imgFormat);

    MINT32 err = ACDK_RETURN_NO_ERROR;

    switch (imgFormat) {
        // YUV 420 format
        case NSCam::eImgFmt_YV12:
        case NSCam::eImgFmt_NV21:
        case NSCam::eImgFmt_NV21_BLK:
        case NSCam::eImgFmt_NV12:
        case NSCam::eImgFmt_NV12_BLK:
        case NSCam::eImgFmt_I420:
            imgSize = imgW * imgH * 3 / 2;
            break;
        // YUV 422 format , RGB565
        case NSCam::eImgFmt_YUY2:
        case NSCam::eImgFmt_UYVY:
        case NSCam::eImgFmt_YVYU:
        case NSCam::eImgFmt_VYUY:
        case NSCam::eImgFmt_YV16:
        case NSCam::eImgFmt_NV16:
        case NSCam::eImgFmt_NV61:
        case NSCam::eImgFmt_RGB565:
            imgSize = imgW * imgH * 2;
            break;
        case NSCam::eImgFmt_RGB888:
            imgSize = imgW * imgH * 3;
            break;
        case NSCam::eImgFmt_RGBA8888:
        case NSCam::eImgFmt_BGRA8888:
        case NSCam::eImgFmt_RGBX8888:
        case NSCam::eImgFmt_ARGB8888:
            imgSize = imgW * imgH * 4;
            break;
        case NSCam::eImgFmt_JPEG:
            imgSize = imgW * imgH / 4;
            break;
        case NSCam::eImgFmt_Y800:
            imgSize = imgW * imgH;
            break;
        case NSCam::eImgFmt_BAYER8:
            imgSize = imgW * imgH;
            break;
        case NSCam::eImgFmt_BAYER10:
            imgSize = imgW * 5 / 4 * imgH;
            break;
        case NSCam::eImgFmt_BAYER12:
            imgSize = imgW * 3 / 2 * imgH;
            break;
        default:
            imgSize = 0;
            ACDK_LOGE("cannot calculate image size");
            err = ACDK_RETURN_INVALID_PARA;
            break;
    }

    ACDK_LOGD_IF(mDebugEnable, "-");
    return err;
}

/*
typedef enum {
    ePixMode_NONE = 0,
    ePixMode_1,
    ePixMode_2,
    ePixMode_4,
    ePixMode_8,
    ePixMode_MAX,
    _UNKNOWN_PIX_MODE = ePixMode_NONE,
    _1_PIX_MODE = ePixMode_1,
    _2_PIX_MODE = ePixMode_2,
    _4_PIX_MODE = ePixMode_4,
    _8_PIX_MODE = ePixMode_8,
    _MAX_PIX_MODE = ePixMode_MAX,
}E_CamPixelMode;

*/
static MUINT32 _query_pix_mode_align_size(MUINT32 size, MUINT32 pixMode) {
    MUINT32 divisor = 0x7, align_size = size;

    switch (pixMode) {
        case PixMode_NONE:
        case PixMode_8:
            divisor = 0xF;
            break;
        case PixMode_4:
            divisor = 0x7;
            break;
        case PixMode_2:
            divisor = 0x3;
            break;
        case PixMode_1:
            divisor = 0x1;
            break;
        default:
            ACDK_LOGD_IF(mDebugEnable, "pix mode error(%d)", pixMode);
            break;
    }

    align_size = ((align_size + divisor) & ~divisor);

    return align_size;
}

static MUINT32 _query_p2_constraint(MUINT32 size) {
    return (size&0x1) ? 0 : 1;
}

static MUINT32 _query_pix_mode_constraint(MUINT32 size, MUINT32 pixMode) {
    /*
    1 pix mode => 2n
    2 pix mode => 4n
    but current flow , user have no pix mode information, so fix 4n for safety
    */
    MUINT32 divisor = 0x3;
    switch (pixMode) {
        case PixMode_NONE:
        case PixMode_8:
            divisor = 0xF;
            break;
        case PixMode_4:
            divisor = 0x7;
            break;
        case PixMode_2:
            divisor = 0x3;
            break;
        case PixMode_1:
            divisor = 0x1;
            break;
        default:
            ACDK_LOGD_IF(mDebugEnable,
                "pix mode error(%d)", pixMode);
            break;
    }
    if (size & divisor)
        return 0;
    else
        return 1;
}

/******************************************************************************
*
*******************************************************************************/
MINT32 NSACDK::AcdkUtility::queryImageStride(MUINT32 imgFormat,
        MUINT32 imgW, MUINT32 planeIndex, MUINT32 *imgStride) {
    ACDK_LOGD_IF(mDebugEnable, "imgFormat(0x%x)", imgFormat);

    MUINT32 pixMode = 4;  // ePixMode_8=4

    switch (imgFormat) {
        // YUV 420 format
        case NSCam::eImgFmt_NV21:
        case NSCam::eImgFmt_NV21_BLK:
        case NSCam::eImgFmt_NV12:
        case NSCam::eImgFmt_NV12_BLK:
            *imgStride = (planeIndex == 2) ? (0) : (imgW);
            break;
        case NSCam::eImgFmt_YV12:
        case NSCam::eImgFmt_I420:
            *imgStride = (planeIndex == 0) ? (imgW) : (imgW / 2);
            break;
        // YUV 422 format , RGB565
        case NSCam::eImgFmt_YUY2:
        case NSCam::eImgFmt_UYVY:
        case NSCam::eImgFmt_YVYU:
        case NSCam::eImgFmt_VYUY:
        case NSCam::eImgFmt_RGB565:
            *imgStride = (planeIndex == 0) ? (imgW) : 0;
            break;
        case NSCam::eImgFmt_YV16:
        case NSCam::eImgFmt_NV16:
        case NSCam::eImgFmt_NV61:
            *imgStride = (planeIndex == 0) ? (imgW) : (imgW / 2);
            break;
        case NSCam::eImgFmt_RGB888:
            *imgStride = imgW;
            break;
        case NSCam::eImgFmt_RGBA8888:
        case NSCam::eImgFmt_BGRA8888:
        case NSCam::eImgFmt_RGBX8888:
        case NSCam::eImgFmt_ARGB8888:
            *imgStride = imgW;
            break;
        case NSCam::eImgFmt_JPEG:
            *imgStride = imgW;
            break;
        case NSCam::eImgFmt_Y800:
            *imgStride = (planeIndex == 0) ? (imgW) : (0);
            break;
        case NSCam::eImgFmt_BAYER8:  /*raw image bit depth*/
            pixMode = 4;  // ePixMode_8=4
            if (imgW&0x3)
                imgW += (4- (imgW&0x3));

            *imgStride = imgW;
            // xsize[0] = outWidth;

            // expand stride, instead of shrink width
            if (!(_query_pix_mode_constraint(imgW, pixMode)
                    && _query_p2_constraint(imgW))) {
                MUINT32 aligned = _query_pix_mode_align_size(imgW, pixMode);

                if (_query_p2_constraint(aligned)) {
                    ACDK_LOGD_IF(mDebugEnable,
                        "constraint: align xsize(%d/%d)\n",
                        *imgStride, aligned);
                } else {
                    ACDK_LOGD_IF(mDebugEnable,
                        "constraint: cannot pass p2 constraint(%d)\n",
                        *imgStride);
                }
                *imgStride = aligned;
            }
            break;
        case NSCam::eImgFmt_BAYER10:
            pixMode = 4;
            if (imgW&0x3)
                imgW += (4- (imgW&0x3));

            // width need 4 alignment to make sure xsize is 8-alignment
            if (imgW & 0x2) {
                ACDK_LOGD_IF(mDebugEnable,
                    "WARNING: constraint: 4 align for outWidth(%d)\n",
                    imgW);
                imgW -= 2;
            }

            *imgStride = (imgW*10 + 7) / 8;
            *imgStride += (*imgStride & 0x1);

            // expand stride, instead of shrink width
            if (!((_query_pix_mode_constraint(*imgStride, pixMode)
                    && _query_p2_constraint(*imgStride)))) {
                MUINT32 aligned =
                    _query_pix_mode_align_size(*imgStride, pixMode);

                if (_query_p2_constraint(aligned)) {
                    ACDK_LOGD_IF(mDebugEnable,
                        "constraint: align xsize(%d/%d)\n",
                        *imgStride , aligned);
                } else {
                    ACDK_LOGD_IF(mDebugEnable,
                        "constraint: cannot pass p2 constraint(%d)\n",
                        *imgStride);
                }
                *imgStride = aligned;
            }
            break;
        case NSCam::eImgFmt_BAYER12:
            pixMode = 4;  // ePixMode_8=4
            if (imgW&0x3)
                imgW += (4 - (imgW&0x3));

            *imgStride = (imgW*12 + 7) / 8;
            *imgStride += (*imgStride & 0x1);

            // expand stride, instead of shrink width
            if (!((_query_pix_mode_constraint(*imgStride, pixMode)
                    && _query_p2_constraint(*imgStride)))) {
                MUINT32 aligned =
                    _query_pix_mode_align_size(*imgStride, pixMode);

                if (_query_p2_constraint(aligned)) {
                    ACDK_LOGD_IF(mDebugEnable,
                        "constraint: align xsize(%d/%d)\n",
                        *imgStride, aligned);
                } else {
                    ACDK_LOGD_IF(mDebugEnable,
                        "constraint: cannot pass p2 constraint(%d)\n",
                        *imgStride);
                }
                *imgStride = aligned;
            }
            break;
        case NSCam::eImgFmt_BAYER14:
            pixMode = 4;  // ePixMode_8=4
            if (imgW&0x3)
                imgW += (4- (imgW&0x3));

            // no need to patch under cropping,
            //     because outWidth must be at leaset 2-alignment
            *imgStride = (imgW*14 + 7) / 8;
            *imgStride += (*imgStride & 0x1);

            // expand stride, instead of shrink width
            if (!((_query_pix_mode_constraint(*imgStride, pixMode)
                    && _query_p2_constraint(*imgStride)))) {
                MUINT32 aligned =
                    _query_pix_mode_align_size(*imgStride, pixMode);

                if (_query_p2_constraint(aligned)) {
                    ACDK_LOGD_IF(mDebugEnable,
                        "constraint: align xsize(%d/%d)\n",
                        *imgStride, aligned);
                } else {
                    ACDK_LOGD_IF(mDebugEnable,
                        "constraint: cannot pass p2 constraint(%d)\n",
                        *imgStride);
                }
                *imgStride = aligned;
            }
            break;
        default:
            *imgStride = imgW;
            break;
    }

    ACDK_LOGD_IF(mDebugEnable, "-");
    return ACDK_RETURN_NO_ERROR;
}

#if 0
/******************************************************************************
*
*******************************************************************************/
MBOOL
NormalPipeModule::
query(
    MUINT32 portIdx,
    MUINT32 eCmd,
    MINT imgFmt,
    NormalPipe_QueryIn const& input,
    NormalPipe_QueryInfo &queryInfo
)   const {
    MBOOL ret = MTRUE;

    NormalPipe_InputInfo  qryInput;

    if (eCmd) {
        CAM_CAPIBILITY* pinfo = CAM_CAPIBILITY::CreateInsatnce(LOG_TAG);

        qryInput.format     = (EImageFormat)imgFmt;
        qryInput.width      = input.width;
        qryInput.pixelMode  = input.pixMode;

        if (pinfo->GetCapibility(portIdx, (ENPipeQueryCmd)eCmd,
                qryInput, queryInfo) == MFALSE) {
            MY_LOGE("some query op fail\n");
            ret = MFALSE;
        }
        pinfo->DestroyInstance(LOG_TAG);
    }

    return ret;
}
#endif
/******************************************************************************
*
*******************************************************************************/
MINT32 NSACDK::AcdkUtility::imageProcess(MUINT32 imgInFormat,
                                       MUINT32 imgOutFormat,
                                       MUINT32 srcImgW,
                                       MUINT32 srcImgH,
                                       MUINT32 orientaion,
                                       MUINT32 flip,
                                       AMEM_BUF_INFO srcImem,
                                       AMEM_BUF_INFO dstImem,
                                       MUINT32 dstImgW,
                                       MUINT32 dstImgH) {
    mcam::IImageBuffer* mpImageBuffer[2] = {NULL, NULL};
    MUINT32 u4Transform;
    UNUSED(dstImgW);
    UNUSED(dstImgH);
    ACDK_LOGD_IF(mDebugEnable, "Informat(0x%x), Outformat(0x%x)",
        imgInFormat, imgOutFormat);
    ACDK_LOGD_IF(mDebugEnable, "srcImgW(%u), srcImgH(%u)",
        srcImgW, srcImgH);
    ACDK_LOGD_IF(mDebugEnable, "orientaion(%u) ,flip(%u)",
        orientaion, flip);
    ACDK_LOGD_IF(mDebugEnable,
        "srcImem: size(%u), vir(0x%p), phy(0x%p), mimID(%d)",
        srcImem.size, reinterpret_cast<void*>(srcImem.virtAddr),
        reinterpret_cast<void*>(srcImem.phyAddr), srcImem.memID);
    ACDK_LOGD_IF(mDebugEnable,
        "dstImem: size(%u), vir(0x%p), phy(0x%p), mimID(%d)",
        dstImem.size, reinterpret_cast<void*>(dstImem.virtAddr),
        reinterpret_cast<void*>(dstImem.phyAddr), dstImem.memID);


    ImageallocBuffer(mpImageBuffer[0],
        srcImgW, srcImgH, imgInFormat, srcImem);

    if (orientaion == 90 || orientaion == 270) {
        ImageallocBuffer(mpImageBuffer[1],
            srcImgH, srcImgW, imgOutFormat, dstImem);
    } else {
        ImageallocBuffer(mpImageBuffer[1],
            srcImgW, srcImgH, imgOutFormat, dstImem);
    }

    switch (orientaion) {
        case 0:
            if (flip == true) {
                u4Transform = NSCam::eTransform_FLIP_H;
            } else {
                u4Transform = 0;
            }
            break;
        case 90:
            if (flip == true) {
                u4Transform =
                    NSCam::eTransform_ROT_90 | NSCam::eTransform_FLIP_V;
            } else {
                u4Transform = NSCam::eTransform_ROT_90;
            }
            break;
        case 180:
            if (flip == true) {
                u4Transform = NSCam::eTransform_FLIP_V;
            } else {
                u4Transform = NSCam::eTransform_ROT_180;
            }
            break;
        case 270:
            if (flip == true) {
                u4Transform =
                    NSCam::eTransform_ROT_90 | NSCam::eTransform_FLIP_H;
            } else {
                u4Transform = NSCam::eTransform_ROT_270;
            }
            break;
        default:
            u4Transform = 0;
            break;
    }

/*
    // create SImage object
    ISImager *sImager;
    #ifndef USING_MTK_LDVT
    sImager = ISImager::createInstance(mpImageBuffer[0]);
    #endif
    // ====== SImage Process ======

    if (MTRUE != sImager->setTargetImgBuffer(mpImageBuffer[1]))
        ACDK_LOGD_IF(mDebugEnable, "setTargetImgBuffer return fail");

    if (MTRUE != sImager->setTransform(u4Transform))
        ACDK_LOGD_IF(mDebugEnable, "setTransform return fail");

    if (MTRUE != sImager->execute())
        ACDK_LOGD_IF(mDebugEnable, "execute return fail");

    // ====== Destory Instance ======
    sImager->destroyInstance();
*/
    deallocBuffer(mpImageBuffer[0]);
    deallocBuffer(mpImageBuffer[1]);

    ACDK_LOGD_IF(mDebugEnable, "-");
    return ACDK_RETURN_NO_ERROR;
}


/******************************************************************************
*
*******************************************************************************/
MINT32 NSACDK::AcdkUtility::rawImgUnpack(AMEM_BUF_INFO srcImem,
                                       AMEM_BUF_INFO dstImem,
                                       MUINT32 a_imgW,
                                       MUINT32 a_imgH,
                                       MUINT32 a_bitDepth,
                                       MUINT32 a_Stride) {
    ACDK_LOGD_IF(mDebugEnable, "srcImem : VA(0x%p),PA(0x%p),ID(%d),SZ(%u)",
                    reinterpret_cast<void*>(srcImem.virtAddr),
                    reinterpret_cast<void*>(srcImem.phyAddr),
                    srcImem.memID,
                    srcImem.size);

    ACDK_LOGD_IF(mDebugEnable, "dstImem : VA(0x%p),PA(0x%p),ID(%d),SZ(%u)",
                    reinterpret_cast<void*>(dstImem.virtAddr),
                    reinterpret_cast<void*>(dstImem.phyAddr),
                    dstImem.memID,
                    dstImem.size);

    ACDK_LOGD_IF(mDebugEnable, "imgW(%u),imgH(%u),bitDepth(%u),stride(%u)",
                    a_imgW,
                    a_imgH,
                    a_bitDepth,
                    a_Stride);

    // ====== Unpack ======
    MUINT8 *pSrcBuf = reinterpret_cast<MUINT8*>(srcImem.virtAddr);
    MUINT16 *pDstBuf = reinterpret_cast<MUINT16*>(dstImem.virtAddr);

    if (a_bitDepth == 8) {
        MUINT8 pixelValue;
        for (MUINT32 i = 0; i < (a_imgW * a_imgH); ++i) {
            pixelValue = *(pSrcBuf++);
            *(pDstBuf) = pixelValue;
        }
    } else if (a_bitDepth == 10) {
        MUINT8 *lineBuf;

        for (MUINT32 i = 0; i < a_imgH; ++i) {
            lineBuf = pSrcBuf + i * a_Stride;

            for (MUINT32 j = 0; j < (a_imgW / 4); ++j) {
                MUINT8 byte0 = (MUINT8)(*(lineBuf++));
                MUINT8 byte1 = (MUINT8)(*(lineBuf++));
                MUINT8 byte2 = (MUINT8)(*(lineBuf++));
                MUINT8 byte3 = (MUINT8)(*(lineBuf++));
                MUINT8 byte4 = (MUINT8)(*(lineBuf++));

                *(pDstBuf++) =
                    (MUINT16)(byte0 + ((byte1 & 0x3) << 8));
                *(pDstBuf++) =
                    (MUINT16)(((byte1 & 0xFC) >> 2) + ((byte2 & 0xF) << 6));
                *(pDstBuf++) =
                    (MUINT16)(((byte2 & 0xF0) >> 4) + ((byte3 & 0x3F) << 4));
                *(pDstBuf++) =
                    (MUINT16)(((byte3 & 0xC0) >> 6) + (byte4 << 2));
            }

            // process last pixel in the width
            if ((a_imgW % 4) != 0) {
                MUINT8 byte0 = (MUINT8)(*(lineBuf++));
                MUINT8 byte1 = (MUINT8)(*(lineBuf++));
                MUINT8 byte2 = (MUINT8)(*(lineBuf++));
                MUINT8 byte3 = (MUINT8)(*(lineBuf++));
                MUINT8 byte4 = (MUINT8)(*(lineBuf++));

                for (MUINT32 j = 0; j < (a_imgW % 4); ++j) {
                    switch (j) {
                        case 0 : *(pDstBuf++) = (MUINT16)(byte0 +
                                            ((byte1 & 0x3) << 8));
                            break;
                        case 1 : *(pDstBuf++) =
                                (MUINT16)(((byte1 & 0x3F) >> 2) +
                                            ((byte2 & 0xF) << 6));
                            break;
                        case 2 : *(pDstBuf++) =
                                (MUINT16)(((byte2 & 0xF0) >> 4) +
                                            ((byte3 & 0x3F) << 6));
                            break;
                        case 3 : *(pDstBuf++) =
                                (MUINT16)(((byte3 & 0xC0) >> 6) + (byte4 << 2));
                            break;
                    }
                }
            }
        }
    } else if (a_bitDepth == 12) {
        MUINT8 *lineBuf;

        for (MUINT32 i = 0; i < a_imgH; ++i) {
            lineBuf = pSrcBuf + i * a_Stride;

            for (MUINT32 j = 0; j < (a_imgW / 4); ++j) {
                MUINT8 byte0 = (MUINT8)(*(lineBuf++));
                MUINT8 byte1 = (MUINT8)(*(lineBuf++));
                MUINT8 byte2 = (MUINT8)(*(lineBuf++));
                MUINT8 byte3 = (MUINT8)(*(lineBuf++));
                MUINT8 byte4 = (MUINT8)(*(lineBuf++));
                MUINT8 byte5 = (MUINT8)(*(lineBuf++));

                *(pDstBuf++) = (MUINT16)(byte0 + ((byte1 & 0xF) << 8));
                *(pDstBuf++) = (MUINT16)((byte1 >> 4) + (byte2 << 4));
                *(pDstBuf++) = (MUINT16)(byte3 + ((byte4 & 0xF) << 8));
                *(pDstBuf++) = (MUINT16)((byte4 >> 4) + (byte5 << 4));
            }

            // process last pixel in the width
            if ((a_imgW % 4) != 0) {
                MUINT8 byte0 = (MUINT8)(*(lineBuf++));
                MUINT8 byte1 = (MUINT8)(*(lineBuf++));
                MUINT8 byte2 = (MUINT8)(*(lineBuf++));
                MUINT8 byte3 = (MUINT8)(*(lineBuf++));
                MUINT8 byte4 = (MUINT8)(*(lineBuf++));
                MUINT8 byte5 = (MUINT8)(*(lineBuf++));

                for (MUINT32 j = 0; j < (a_imgW % 4); ++j) {
                    switch (j) {
                        case 0 : *(pDstBuf++) =
                                (MUINT16)(byte0 + ((byte1 & 0xF) << 8));
                            break;
                        case 1 : *(pDstBuf++) =
                                (MUINT16)((byte1 >> 4) + (byte2 << 4));
                            break;
                        case 2 : *(pDstBuf++) =
                                (MUINT16)(byte3 + ((byte4 & 0xF) << 8));
                            break;
                        case 3 : *(pDstBuf++) =
                                (MUINT16)((byte4 >> 4) + (byte5 << 4));
                            break;
                    }
                }
            }
        }
    }

    ACDK_LOGD_IF(mDebugEnable, "-");
    return ACDK_RETURN_NO_ERROR;
}


MBOOL NSACDK::AcdkUtility::init(void) {
    mIsLegacyIon = MTRUE;
    mIsIonAvailable = MTRUE;
    mBufAllocator = NULL;
    if (!BufferAllocator::CheckIonSupport()) {
        mIsIonAvailable = MFALSE;
        mBufAllocator = CreateDmabufHeapBufferAllocator();
        return MTRUE;
    }
#if defined (USING_MTK_ION)
/*** check ion version ****remove to create ??? ******/
    int ionfd = open(_ION_DEVICE_NAME_, O_RDWR);

    if (ionfd >= 0) {
        if (ion_is_legacy(ionfd)) {
            /* legacy ion */
            ACDK_LOGD("%s: legacy ion", __func__);
            mIsLegacyIon = MTRUE;
        } else {
            /* AOSP ion */
            ACDK_LOGD("%s: aosp ion", __func__);
            mIsLegacyIon = MFALSE;
        }
        close(ionfd);
        ACDK_LOGD("getpid[0x%08x],gettid[0x%08x]", getpid(), gettid());
    } else {
        ACDK_LOGE(
    "open ion dev failed. Force to aosp ion. getpid[0x%08x], gettid[0x%08x]",
            getpid(), gettid());
        mIsLegacyIon = MTRUE;
    }
/**************************************/

    if (mIsLegacyIon == MTRUE) {
        mIonDrv = mt_ion_open("AcdkUtility");

        if (mIonDrv < 0) {
            ACDK_LOGE("ion device open FAIL ");
            return MFALSE;
        }
        ACDK_LOGD("Open ion id(%d)", mIonDrv);

        return MTRUE;
    } else {
    this->m_cam_drv_Fd = open(CAM_MEM_DRV_DEV_NAME, O_RDWR);
    if (this->m_cam_drv_Fd < 0) {
        ACDK_LOGE("CAM MEM open failed, errno(%d):%s.",
                    errno, strerror(errno));
        return MFALSE;
    }

    this->ionfd = open(_ION_DEVICE_NAME_, O_RDWR);
    if (this->ionfd < 0) {
            ACDK_LOGE("ion dev open failed, errno(%d):%s.",
                        errno, strerror(errno));
            close(this->m_cam_drv_Fd);
            return MFALSE;
    }
    return MTRUE;
}
#else
    ACDK_LOGE("############ Fault: no ion lib exist #############");
    return MFALSE;
#endif
}

MBOOL NSACDK::AcdkUtility::uninit(void) {
    if (mIsIonAvailable == MFALSE) {
        if (mBufAllocator)
            FreeDmabufHeapBufferAllocator(mBufAllocator);
        return MTRUE;
    }
#if defined (USING_MTK_ION)
    if (mIsLegacyIon == MTRUE) {
        if (mIonDrv) {
            ACDK_LOGD("close ion id(%d)", mIonDrv);
            ion_close(mIonDrv);
        }
            return MTRUE;
    } else {
        if (ionfd) {
            close(this->m_Fd);
            close(this->m_cam_drv_Fd);
            close(this->ionfd);
        }
        return MTRUE;
    }
#else
    ACDK_LOGE("############ Fault: no ion lib exist #############");

    return MFALSE;
#endif
}

MINT32 NSACDK::AcdkUtility::allocVirtBuf(AMEM_BUF_INFO* pInfo) {
    if (mIsIonAvailable == MFALSE) {
        pInfo->memID = DmabufHeapAlloc(mBufAllocator,
                                        "mtk_mm-uncached", pInfo->size, 0, 0);
        if (pInfo->memID > 0) {
            buffer_va = (unsigned char *)mmap(0, pInfo->size,
                         PROT_READ | PROT_WRITE, MAP_SHARED, pInfo->memID, 0);
            if (buffer_va == MAP_FAILED) {
                ACDK_LOGE("mmap fail");
                return -1;
            }
            pInfo->virtAddr = (MUINTPTR)buffer_va;
        }
        return 0;
    }
#if defined (USING_MTK_ION)
    if (mIsLegacyIon == MTRUE) {
        ion_user_handle_t pIonHandle;
        MINT32 IonBufFd;
        int ion_prot_flags =
            pInfo->useNoncache ?
            0 : (ION_FLAG_CACHED | ION_FLAG_CACHED_NEEDS_SYNC);

        if (pInfo->size <= 0) {
            ACDK_LOGE("alloc size 0!");
            return -1;
        }

#if 1  // ndef USING_MTK_LDVT  // Not using LDVT.
        if (ion_alloc(
            mIonDrv,
            pInfo->size,
            0,  // 32  // alignment
            ION_HEAP_MULTIMEDIA_MASK,
            ion_prot_flags,
            &pIonHandle)) {
#else
        if (ion_alloc(
            mIonDrv,
            pInfo->size,
            0,  // 32  // alignment
            ION_HEAP_CARVEOUT_MASK,
            ion_prot_flags,
            &pIonHandle)) {
#endif
                ACDK_LOGE("ion_alloc fail, size(0x%x)", pInfo->size);
                return -1;
            }

        if (ion_share(
            mIonDrv,
            pIonHandle,
            &IonBufFd)) {
            ACDK_LOGE("ion_share fail");
            return -1;
        }

        pInfo->memID = (MINT32)IonBufFd;  // Tianshu suggest to keep this fd

        pInfo->virtAddr = (MUINTPTR)ion_mmap(mIonDrv, NULL, pInfo->size,
                                PROT_READ|PROT_WRITE,
                                MAP_SHARED, IonBufFd, 0);

        if (!pInfo->virtAddr) {
            ACDK_LOGE("Cannot map ion buffer. memID(0x%x)/size(0x%x)/va(0x%p)",
                    pInfo->memID, pInfo->size,
                    reinterpret_cast<void*>(pInfo->virtAddr));
            return -1;
        }

        ACDK_LOGD("alloc ion flag(%d) memid(%d) va(%p) pa(%p) size(%d)",
                    ion_prot_flags,
                    pInfo->memID,
                    reinterpret_cast<void*>(pInfo->virtAddr),
                    reinterpret_cast<void*>(pInfo->phyAddr),
                    pInfo->size);
        return 0;
    } else {
        int heap_cnt, buffer_fd;
        int i, ret;
        struct ion_heap_data *heap_data;

        if (pInfo == NULL) {
            ACDK_LOGE("pInfo is NULL\n");
            return -1;
        }

        /* query the number of heaps ion driver can support */
        ret = ion_query_heap_cnt(this->ionfd, &heap_cnt);
        if (ret < 0) {
            close(this->ionfd);
            ACDK_LOGE("ion_query_heap_cnt Failed: %s\n", strerror(errno));
            return -1;
        }

        heap_data = (struct ion_heap_data *)malloc(
            heap_cnt * sizeof(*heap_data));
        if (heap_data == NULL) {
            close(ionfd);
            ACDK_LOGE("[Error] %s: malloc failed.\n", __func__);
            return -1;
        }

        memset(heap_data, 0x0, heap_cnt * sizeof(*heap_data));
        ret = ion_query_get_heaps(ionfd, heap_cnt, heap_data);
        if (ret < 0) {
            ACDK_LOGE("ion_query_get_heaps Failed: %s\n", strerror(errno));
            goto err_query;
        }

        /* get heap id by the heap name. */
        for (i = 0; i < heap_cnt; i++) {
            if (strcmp(heap_data[i].name, "mtk_ion_mm_heap") == 0) {
                heap_id = heap_data[i].heap_id;
                break;
            }
        }

        if (i >= heap_cnt) {
            ACDK_LOGE("get_ion_heap_id Failed: %s\n", strerror(errno));
            goto err_query;
        }

        /* ion alloc buffer + mmap */
        flag = pInfo->useNoncache ? 0 :
                (ION_FLAG_CACHED | ION_FLAG_CACHED_NEEDS_SYNC);

        /* flag = 0; non-cached buffer */
            ret = ion_alloc_fd(ionfd, pInfo->size, 0,
                    1 << heap_id, flag, &buffer_fd);
        if (ret < 0) {
            ACDK_LOGE("ION_IOC_ALLOC Failed: %s\n", strerror(errno));
            goto err_alloc;
        }
#if 0
        if (ioctl(buffer_fd, DMA_BUF_SET_NAME, userName)) {
            ACDK_LOGE("DMA_BUF_SET_NAME failed for %s", userName);
        }
#endif
        /* mmap buffer */
        buffer_va = (unsigned char *)mmap(NULL, pInfo->size,
                                            PROT_READ|PROT_WRITE,
                                            MAP_SHARED, buffer_fd, 0);
        if (buffer_va == MAP_FAILED) {
            ACDK_LOGE("<%s>: Failed: mmap: %s\n",
                        __func__, strerror(errno));
            goto err_mmap;
        }
        pInfo->memID = buffer_fd;
        pInfo->virtAddr = (MUINTPTR)buffer_va;

        ion_alloc_count++;

        ACDK_LOGD("memID(%d)/size[0x%x]/VA[0x%" PRIxPTR "] user(%s)\n",
                pInfo->memID, pInfo->size, pInfo->virtAddr, userName);

        free(heap_data);
        // close(ionfd);

        return 0;

  err_mmap:
        close(buffer_fd);
  err_alloc:
  err_query:
        free(heap_data);
        close(ionfd);

        return -1;
    }
#else
    ACDK_LOGE("############ Fault: no ion lib exist #############");

    return -1;
#endif
}

MINT32 NSACDK::AcdkUtility::freeVirtBuf(AMEM_BUF_INFO* pInfo) {
    if (mIsIonAvailable == MFALSE) {
        if (munmap(reinterpret_cast<void*>(pInfo->virtAddr), pInfo->size) < 0) {
            ACDK_LOGE("munmap fail");
        }
        close(pInfo->memID);
        return 0;
    }
#if defined (USING_MTK_ION)
  if (mIsLegacyIon == MTRUE) {
    ion_user_handle_t pIonHandle;
    MINT32 IonBufFd;

    IonBufFd = pInfo->memID;

    if (ion_import(
        mIonDrv,
        IonBufFd,
        &pIonHandle)) {
        ACDK_LOGE("ion_import fail, memID(0x%x)", IonBufFd);
        return -1;
    }

    if (ion_free(
        mIonDrv,
        pIonHandle)) {
        ACDK_LOGE("ion_free fail");
        return -1;
    }

    ion_munmap(mIonDrv, reinterpret_cast<char*>(pInfo->virtAddr), pInfo->size);
    ion_share_close(mIonDrv, pInfo->memID);

    if (ion_free(
        mIonDrv,
        pIonHandle)) {
        ACDK_LOGE("ion_free fail");
        return -1;
    }
    return 0;
  } else {
    if (pInfo == NULL) {
        ACDK_LOGE("pInfo is NULL\n");
        return -1;
    }
    if ((pInfo->virtAddr == 0) || (pInfo->size == 0)) {
        ACDK_LOGE("Try to free a buf with va(0x0) or size(0).");
        ACDK_LOGE("AllocVirtBuf_AOSP_ion failed before?");
        return -1;
    }

    ACDK_LOGD(
"AOSP memID(%d)/size[0x%x]/VA[0x%" PRIxPTR "]/PA[0x%" PRIxPTR "]" "user(%s)",
        pInfo->memID, pInfo->size, pInfo->virtAddr, pInfo->phyAddr, userName);


    if (pInfo->memID < IMEM_MIN_ION_FD) {
        if ( pInfo->virtAddr != 0 ) {
            ::free(reinterpret_cast<MUINT8*>(pInfo->virtAddr));
        }
        return 0;
    } else {
        int ret =  0;
        /* ion munmap+ free buffer  */
        /* munmap buffer */
        ret = munmap(reinterpret_cast<void*>(pInfo->virtAddr), pInfo->size);
        if (ret < 0) {
            ACDK_LOGE("munmap Failed: %s\n", strerror(errno));
            return -1;
        }
        /* free buffer by close buffer fd */
        if (ion_alloc_count > 0) {
            close(pInfo->memID);
            ACDK_LOGD("free memory successful\n");
            ion_alloc_count--;
        } else {
            ACDK_LOGE("Free more than Alloc?");
    }
    return 0;
    }
  }
#else
    ACDK_LOGE("############ Fault: no ion lib exist #############");

    return -1;
#endif
}

MINT32 NSACDK::AcdkUtility::mapPhyAddr(AMEM_BUF_INFO* pInfo) {
    if (mIsIonAvailable == MFALSE) {
        return 0;
    }
#if defined (USING_MTK_ION)
  if (mIsLegacyIon == MTRUE) {
    ion_user_handle_t pIonHandle;
    MINT32 IonBufFd;
    struct ion_mm_data mm_data;
    // struct ion_sys_data sys_data;

    IonBufFd = pInfo->memID;

    if (ion_import(
        mIonDrv,
        IonBufFd,
        &pIonHandle)) {
        ACDK_LOGE("ion_import fail, memID(0x%x)", IonBufFd);
        return -1;
    }

    /* use get_iova replace config_buffer & get_phys*/
    memset(reinterpret_cast<void*>(&mm_data), 0, sizeof(mm_data));
    mm_data.mm_cmd = ION_MM_GET_IOVA;
    mm_data.get_phys_param.handle = (ion_user_handle_t)pIonHandle;
    mm_data.get_phys_param.module_id = CAM_M4U_PORT_DMA_MODULEID;
    mm_data.get_phys_param.security = pInfo->bufSecu;
    mm_data.get_phys_param.coherent = pInfo->bufCohe;
    if (ion_custom_ioctl(mIonDrv, ION_CMD_MULTIMEDIA, &mm_data)) {
        ACDK_LOGE("IOCTL[ION_IOC_CUSTOM] Config Buffer failed!");
        return -1;
    }

    pInfo->phyAddr = (MUINTPTR)(mm_data.get_phys_param.phy_addr);

    if (ion_free(
        mIonDrv,
        pIonHandle)) {
        ACDK_LOGE("ion_free fail");
        return -1;
    }

    // ACDK_LOGD("Physical address=0x%08X len=0x%X",
    // sys_data.get_phys_param.phy_addr, sys_data.get_phys_param.len);

    ACDK_LOGD("mID(0x%x),size(0x%x),VA(x%p),PA(0x%p),S/C(%d/%d)",
        pInfo->memID, pInfo->size, reinterpret_cast<void*>(pInfo->virtAddr),
        reinterpret_cast<void*>(pInfo->phyAddr),
        pInfo->bufSecu, pInfo->bufCohe);

    return 0;
  } else {
    if (pInfo == NULL)  {
        ACDK_LOGE("pInfo is NULL\n");
        return -1;
    }

    if (pInfo->memID < IMEM_MIN_ION_FD) {
        ACDK_LOGE("don't support m4u mapPhyAddr api, memID(%d)",
            pInfo->memID);
        return -1;
    }
#if 0
    CAM_MEM_DEV_ION_NODE_STRUCT MapTable;
    MapTable.memID  = pInfo->memID;
    MapTable.dma_pa = 0;

    strncpy(MapTable.username, userName, strlen(userName));
    MapTable.username[strlen(userName)] = '\0';

    if (ioctl(this->m_cam_drv_Fd, CAM_MEM_ION_MAP_PA, &MapTable) < 0) {
    ACDK_LOGE("ioctl(%d, CAM_MEM_ION_MAP_PA) fail. memID(%d); username(%s)\n",
                this->m_cam_drv_Fd, MapTable.memID, userName);
    return -1;
  }
  pInfo->phyAddr = MapTable.dma_pa;
#endif
    ACDK_LOGD(
        "memID(%d), size(0x%x), VA(0x%" PRIxPTR "), PA(0x%" PRIxPTR ")",
        pInfo->memID, pInfo->size, pInfo->virtAddr, pInfo->phyAddr);
    ACDK_LOGD("S/C(%d/%d), user(%s)", pInfo->bufSecu, pInfo->bufCohe, userName);

    return 0;
  }
#else
  ACDK_LOGE("############ Fault: no ion lib exist #############");
  return -1;
#endif
}

MINT32  NSACDK::AcdkUtility::unmapPhyAddr(AMEM_BUF_INFO* pInfo) {
    UNUSED(pInfo);
    return 0;
}

MINT32  NSACDK::AcdkUtility::cacheSyncbyRange(
        AMEM_CACHECTRL_ENUM ctrl, AMEM_BUF_INFO* pInfo) {
    MINT32  err = 0;
    if (mIsIonAvailable == MFALSE) {
        return 0;
    }
#if defined (USING_MTK_ION)
    MINT32  IonBufFd;
    ion_user_handle_t pIonHandle;
    struct ion_sys_data sys_data;

    ACDK_LOGD("+, c/m/va/sz/pa(%d/0x%x/0x%p/0x%x/0x%p)",
                    ctrl,
                    pInfo->memID,
                    reinterpret_cast<void*>(pInfo->virtAddr),
                    pInfo->size,
                    reinterpret_cast<void*>(pInfo->phyAddr));

    if ((ctrl == AMEM_CACHECTRL_ENUM_FLUSH) && (pInfo->size >= 0x3200000)) {
        // flush all if the buffer size is larger than 50M (suggested by K)
        // TBD......
    }

    // a. get handle of ION_IOC_SHARE from IonBufFd
    // and increase handle ref count
    IonBufFd = pInfo->memID;
    if (ion_import(mIonDrv, IonBufFd, &pIonHandle)) {
        ACDK_LOGE("ion_import fail, memId(0x%x)", IonBufFd);
        err = -1;
        goto SYNC_EXIT;
    }

    // b. cache sync by range
    sys_data.sys_cmd = ION_SYS_CACHE_SYNC;
    sys_data.cache_sync_param.va = reinterpret_cast<void*>(pInfo->virtAddr);
    sys_data.cache_sync_param.size = pInfo->size;
    sys_data.cache_sync_param.handle = (ion_user_handle_t)pIonHandle;

    switch (ctrl) {
        case AMEM_CACHECTRL_ENUM_FLUSH:
            sys_data.cache_sync_param.sync_type = ION_CACHE_FLUSH_BY_RANGE;
            break;
        case AMEM_CACHECTRL_ENUM_INVALID:
            sys_data.cache_sync_param.sync_type = ION_CACHE_INVALID_BY_RANGE;
            break;
        default:
            ACDK_LOGE("ERR cmd(%d)", ctrl);
            err = -1;
            goto SYNC_EXIT;
    }

    if (ion_custom_ioctl(mIonDrv, ION_CMD_SYSTEM, &sys_data)) {
        ACDK_LOGE("CAN NOT SYNC memID/(0x%x)", pInfo->memID);

        // decrease handle ref count if cache fail
        if (ion_free(mIonDrv, pIonHandle)) {
            ACDK_LOGE("ion_free fail");
        }

        err = -1;
        goto SYNC_EXIT;
    }

    // c. decrease handle ref count
    if (ion_free(mIonDrv, pIonHandle)) {
        ACDK_LOGE("ion_free fail");
        err = -1;
        goto SYNC_EXIT;
    }

SYNC_EXIT:
#else
    ACDK_LOGE("############ Fault: no ion lib exist #############");
    err = -1;
#endif
    return err;
}

