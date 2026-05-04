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

#ifndef PIPELINE_HWNODE_MYUTILS_H_
#define PIPELINE_HWNODE_MYUTILS_H_

#include <stdio.h>
#include <string.h>
#include <errno.h>
//
#include <sys/prctl.h>
#include <sys/resource.h>
//
#include <mtkcam-interfaces/def/common.h>
//
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/pipeline/stream/StreamId.h>
//
#include <isp_tuning/isp_tuning.h>     // EIspProfile_*

#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>

#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>


#include <set>
#include <memory>
#include <algorithm>
#include <utility>
#include <unordered_map>

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {

// utilities for crop

inline MINT32 div_round(MINT32 const numerator, MINT32 const denominator) {
    return ((numerator < 0) ^ (denominator < 0)) ?
           ((numerator - denominator/2)/denominator) :
           ((numerator + denominator/2)/denominator);
}

// vector with floating point
struct vector_f {
    MPoint  p;
    MPoint  pf;

                                vector_f(
                                        MPoint const& rP = MPoint(),
                                        MPoint const& rPf = MPoint()
                                        )
                                    : p(rP)
                                    , pf(rPf)
                                {}
};

struct simpleTransform {
    // just support translation than scale, not a general formulation
    // translation
    MPoint    tarOrigin;
    // scale
    MSize     oldScale;
    MSize     newScale;

                                simpleTransform(
                                        MPoint rOrigin = MPoint(),
                                        MSize  rOldScale = MSize(),
                                        MSize  rNewScale = MSize())
                                    : tarOrigin(rOrigin)
                                    , oldScale(rOldScale)
                                    , newScale(rNewScale)
                                {}
};

// transform MPoint
inline MPoint transform(simpleTransform const& trans, MPoint const& p) {
    return MPoint(
            div_round(
                      (p.x - trans.tarOrigin.x) * trans.newScale.w,
                       trans.oldScale.w),
                       div_round(
                          (p.y - trans.tarOrigin.y) * trans.newScale.h,
                          trans.oldScale.h));
}

inline MPointF transform(simpleTransform const& trans, MPointF const& p) {
    return MPointF(
            ((p.x - trans.tarOrigin.x) * trans.newScale.w / trans.oldScale.w),
            ((p.y - trans.tarOrigin.y) * trans.newScale.h / trans.oldScale.h));
}

inline MPoint inv_transform(simpleTransform const& trans, MPoint const& p) {
    return MPoint(
            div_round(p.x * trans.oldScale.w, trans.newScale.w)
            + trans.tarOrigin.x,
            div_round(p.y * trans.oldScale.h, trans.newScale.h)
            + trans.tarOrigin.y);
}

inline MPointF inv_transform(simpleTransform const& trans, MPointF const& p) {
    return MPointF(
            ((p.x * trans.oldScale.w / trans.newScale.w) + trans.tarOrigin.x),
            ((p.y * trans.oldScale.h / trans.newScale.h) + trans.tarOrigin.y));
}

inline int int_floor(float x) {
    int i = static_cast<int>(x);
    return i - (i > x);
}

// transform vector_f
inline vector_f transform(simpleTransform const& trans, vector_f const& p) {
    MFLOAT const x = (p.p.x + (p.pf.x/(MFLOAT)(1u << 31))) *
                      trans.newScale.w / trans.oldScale.w;
    MFLOAT const y = (p.p.y + (p.pf.y/(MFLOAT)(1u << 31))) *
                      trans.newScale.h / trans.oldScale.h;
    int const x_int = int_floor(x);
    int const y_int = int_floor(y);
    return vector_f(
            MPoint(x_int, y_int),
            MPoint((x - x_int) * (1u << 31), (y - y_int) * (1u << 31)));
}

inline vector_f inv_transform(simpleTransform const& trans, vector_f const& p) {
    MFLOAT const x = (p.p.x + (p.pf.x/(MFLOAT)(1u << 31))) *
                      trans.oldScale.w / trans.newScale.w;
    MFLOAT const y = (p.p.y + (p.pf.y/(MFLOAT)(1u << 31))) *
                      trans.oldScale.h / trans.newScale.h;
    int const x_int = int_floor(x);
    int const y_int = int_floor(y);
    return vector_f(
            MPoint(x_int, y_int),
            MPoint((x - x_int) * (1u << 31), (y - y_int) * (1u << 31)));
}

// transform MSize
inline MSize transform(simpleTransform const& trans, MSize const& s) {
    return MSize(
            div_round(s.w * trans.newScale.w, trans.oldScale.w),
            div_round(s.h * trans.newScale.h, trans.oldScale.h));
}

inline MSizeF transform(simpleTransform const& trans, MSizeF const& s) {
    return MSizeF(
            (s.w * trans.newScale.w / trans.oldScale.w),
            (s.h * trans.newScale.h / trans.oldScale.h));
}

inline MSize inv_transform(simpleTransform const& trans, MSize const& s) {
    return MSize(
            div_round(s.w * trans.oldScale.w, trans.newScale.w),
            div_round(s.h * trans.oldScale.h, trans.newScale.h));
}

inline MSizeF inv_transform(simpleTransform const& trans, MSizeF const& s) {
    return MSizeF(
            (s.w * trans.oldScale.w / trans.newScale.w),
            (s.h * trans.oldScale.h / trans.newScale.h));
}
// transform MRect
inline MRect transform(simpleTransform const& trans, MRect const& r) {
    return MRect(transform(trans, r.p), transform(trans, r.s));
}

inline MRectF transform(simpleTransform const& trans, MRectF const& r) {
    return MRectF(transform(trans, r.p), transform(trans, r.s));
}

inline MRect inv_transform(simpleTransform const& trans, MRect const& r) {
    return MRect(inv_transform(trans, r.p), inv_transform(trans, r.s));
}

inline MRectF inv_transform(simpleTransform const& trans, MRectF const& r) {
    return MRectF(inv_transform(trans, r.p), inv_transform(trans, r.s));
}
/******************************************************************************
 *  Metadata Access
 ******************************************************************************/
template <typename T>
inline MBOOL
tryGetMetadata(
    IMetadata const* pMetadata,
    MUINT32 const tag,
    T & rVal
) {
    if (pMetadata == NULL) {
        CAM_ULOGW(NSCam::Utils::ULog::MOD_METADATA, "pMetadata == NULL");
        return MFALSE;
    }
    //
    IMetadata::IEntry entry = pMetadata->entryFor(tag);
    if (!entry.isEmpty()) {
        rVal = entry.itemAt(0, Type2Type<T>());
        return MTRUE;
    }
    //
    return MFALSE;
}

template <typename T>
inline MBOOL
trySetMetadata(
    IMetadata* pMetadata,
    MUINT32 const tag,
    T const& val
) {
    if (pMetadata == NULL) {
        CAM_ULOGW(NSCam::Utils::ULog::MOD_METADATA, "pMetadata == NULL");
        return MFALSE;
    }
    //
    IMetadata::IEntry entry(tag);
    entry.push_back(val, Type2Type<T>());
    if (0 == pMetadata->update(tag, entry)) {
        return MTRUE;
    }
    //
    return MFALSE;
}

/******************************************************************************
 *  Simulate HAL 3A.
 ******************************************************************************/


/******************************************************************************
 *  Hardware Related
 ******************************************************************************/
inline MBOOL isPostProcRawSupported() {
    MBOOL bSupport = MTRUE;
    #if (MTKCAM_HW_NODE_WITH_LEGACY_SUPPORT > 0)
    bSupport = MFALSE;
    #endif
    return bSupport;
}


/******************************************************************************
 *  Opaque Reprocessing Utility
 ******************************************************************************/
#define MAX_METADATA_SIZE        (200000)

class OpaqueReprocUtil {
 private:
    typedef struct {
        MINT8 aligned_byte;
        MSize raw_size;
        MINT raw_format;
        size_t stride_in_bytes;
        size_t payload_offset;
        size_t payload_length;
        size_t app_meta_offset;
        size_t app_meta_length;
        size_t hal_meta_offset;
        size_t hal_meta_length;

        MVOID dump();
    } opaque_reproc_info_t;

 public:
    static MERROR setOpaqueInfoToHeap(
            std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap,
            MSize const rawSize,
            MINT const rawFormat,
            size_t const rawStrideInBytes,
            size_t const rawSizeInBytes);

    static MERROR getImageBufferFromHeap(
            std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap,
            std::shared_ptr<mcam::IImageBuffer> rpImageBuffer);

    static MERROR setAppMetadataToHeap(
            std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap,
            const IMetadata& appMeta);

    static MERROR setHalMetadataToHeap(
            std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap,
            const IMetadata& halMeta);

    static MERROR getAppMetadataFromHeap(
            std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap,
            IMetadata* appMeta);

    static MERROR getHalMetadataFromHeap(
            std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap,
            IMetadata* halMeta);
};

/******************************************************************************
 *  Crop Size/Destination Size and Metadata conversion Utility
 ******************************************************************************/

/**
 *  Extract Crop Size from IMetadata (MTK_P1NODE_CONTROL_SENSOR_CROP_REGION)
 */
bool Meta2Crop(
    IMetadata* meta,
    std::unordered_map<NSCam::StreamId_T, MRect>& cropTbl);

/**
 *  Extract Crop Size and Destination Size
 *          from IMetadata (MTK_P1NODE_RESULT_STREAM_SIZE_INFO)
 */
bool Meta2CropAndDstSize(
    IMetadata* meta,
    std::unordered_map<NSCam::StreamId_T, std::pair<MRect, MSize>>& tbl);

/**
 *  Fill Crop Size and Destination Size
 *          into IMetadata (MTK_P1NODE_RESULT_STREAM_SIZE_INFO)
 */
bool CropAndDstSize2Meta(
    std::unordered_map<NSCam::StreamId_T, std::pair<MRect, MSize>>& tbl,
    IMetadata* meta);
bool CropAndDstSize2Meta(
    std::unordered_map<NSCam::StreamId_T, std::pair<MRect, MSize>>& tbl,
    IMetadata::BurstEntry& entry);
};  // namespace v3
};  // namespace NSCam

#endif  // PIPELINE_HWNODE_MYUTILS_H_

