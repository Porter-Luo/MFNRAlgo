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
#define LOG_TAG "mtkcam-HwNodeUtils"
//
#include <pipeline/hwnode/MyUtils.h>
//
#include <memory>
#include <vector>
#include <utility>
#include <unordered_map>
//
#include "mtkcam-interfaces/pipeline/hwnode/StreamId.h"
//
CAM_ULOG_DECLARE_MODULE_ID(MOD_PHASED_OUT);

using NSCam::v3::OpaqueReprocUtil;

#if !defined(MY_UNLIKELY)
#define MY_UNLIKELY(x)     __builtin_expect(!!(x), 0)
#endif
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_ASSERT("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_TRACE_API_LIFE()     CAM_ULOGM_APILIFE()
#define MY_TRACE_FUNC_LIFE()    CAM_ULOGM_FUNCLIFE()
#define MY_TRACE_TAG_LIFE(name) CAM_ULOGM_TAGLIFE(name)
//
#define MY_LOGV_IF(cond, ...) do { if (            (cond) )             \
                                    { MY_LOGV(__VA_ARGS__); } } while (0)
#define MY_LOGD_IF(cond, ...) do { if (            (cond) )             \
                                    { MY_LOGD(__VA_ARGS__); } } while (0)
#define MY_LOGI_IF(cond, ...) do { if (            (cond) )             \
                                    { MY_LOGI(__VA_ARGS__); } } while (0)
#define MY_LOGW_IF(cond, ...) do { if ( MY_UNLIKELY(cond) )             \
                                    { MY_LOGW(__VA_ARGS__); } } while (0)
#define MY_LOGE_IF(cond, ...) do { if ( MY_UNLIKELY(cond) )             \
                                    { MY_LOGE(__VA_ARGS__); } } while (0)
#define MY_LOGA_IF(cond, ...) do { if ( MY_UNLIKELY(cond) )             \
                                    { MY_LOGA(__VA_ARGS__); } } while (0)
#define MY_LOGF_IF(cond, ...) do { if ( MY_UNLIKELY(cond) )             \
                                    { MY_LOGF(__VA_ARGS__); } } while (0)


MVOID
OpaqueReprocUtil::opaque_reproc_info_t::
dump() {
    MY_LOGD("[opaque] aligned_byte(0x%x) raw_size(%d,%d) raw_format(0x%x)"
            " stride_in_bytes(%zu) payload(%zu-%zu) app_meta(%zu-%zu)"
            " hal_meta(%zu-%zu)",
          aligned_byte, raw_size.w, raw_size.h, raw_format, stride_in_bytes,
          payload_offset, payload_length,
          app_meta_offset, app_meta_length,
          hal_meta_offset, hal_meta_length);
}

NSCam::MERROR
OpaqueReprocUtil::
setOpaqueInfoToHeap(
            std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap,
            MSize const rawSize,
            MINT const rawFormat,
            size_t const rawStrideInBytes,
            size_t const rawSizeInBytes
) {
    size_t infoOffset = (ssize_t)pImageBufferHeap->getBufSizeInBytes(0)
                        - sizeof(opaque_reproc_info_t);
    if (infoOffset < rawSizeInBytes)
        return -EINVAL;

    MINTPTR ptrOpaqueBuf = (MINTPTR) pImageBufferHeap->getBufVA(0);
    opaque_reproc_info_t *pInfo =
        reinterpret_cast<opaque_reproc_info_t *>(ptrOpaqueBuf + infoOffset);

    pInfo->aligned_byte = 0x00;
    pInfo->raw_size = rawSize;
    pInfo->raw_format = rawFormat;
    pInfo->stride_in_bytes = rawStrideInBytes;
    pInfo->payload_offset = rawSizeInBytes;
    pInfo->payload_length = infoOffset - rawSizeInBytes;
    pInfo->app_meta_offset = 0;
    pInfo->app_meta_length = 0;
    pInfo->hal_meta_offset = 0;
    pInfo->hal_meta_length = 0;

    return 0;
}

NSCam::MERROR
OpaqueReprocUtil::
getImageBufferFromHeap(
std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap,
std::shared_ptr<mcam::IImageBuffer> rpImageBuffer
) {
    size_t infoOffset = pImageBufferHeap->getBufSizeInBytes(0)
                        - sizeof(opaque_reproc_info_t);
    MINTPTR ptrOpaqueBuf = (MINTPTR) pImageBufferHeap->getBufVA(0);
    opaque_reproc_info_t *pInfo =
        reinterpret_cast<opaque_reproc_info_t *>(ptrOpaqueBuf + infoOffset);

    if (pInfo->aligned_byte != 0x00)
        return -EINVAL;

    size_t strideInBytes[3]{pInfo->stride_in_bytes, 0, 0};

    rpImageBuffer = pImageBufferHeap->createImageBuffer_FromBlobHeap(
            0, pInfo->raw_format, pInfo->raw_size, strideInBytes);

    // pInfo->dump();
    return 0;
}

NSCam::MERROR
OpaqueReprocUtil::
setAppMetadataToHeap(
    std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap,
    const IMetadata& appMeta
) {
    size_t infoOffset = pImageBufferHeap->getBufSizeInBytes(0)
                        - sizeof(opaque_reproc_info_t);
    MINTPTR ptrOpaqueBuf = (MINTPTR) pImageBufferHeap->getBufVA(0);
    opaque_reproc_info_t *pInfo =
        reinterpret_cast<opaque_reproc_info_t *>(ptrOpaqueBuf + infoOffset);

    if (pInfo->aligned_byte != 0x00)
        return -EINVAL;
    else if (pInfo->app_meta_length != 0)
        return -EINVAL;

    // calculate the offset of app meta where hal meta is probably empty
    pInfo->app_meta_offset = pInfo->payload_offset + pInfo->hal_meta_length;

    void *pAppMetaBuf =
        reinterpret_cast<void *>(ptrOpaqueBuf + pInfo->app_meta_offset);
    MINT32 max_size = pInfo->payload_length - pInfo->hal_meta_length;
    ssize_t ret = appMeta.flatten(pAppMetaBuf, max_size);

    if (ret < 0) {
        MY_LOGE("[opaque] oversized payload: ret=%zd, hal_meta_length=%zu",
                ret, pInfo->hal_meta_length);
        return ret;
    }
    pInfo->app_meta_length = ret;

    // pInfo->dump();
    return 0;
}

NSCam::MERROR
OpaqueReprocUtil::
setHalMetadataToHeap(
    std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap,
    const IMetadata& halMeta
) {
    size_t infoOffset = pImageBufferHeap->getBufSizeInBytes(0)
                        - sizeof(opaque_reproc_info_t);
    MINTPTR ptrOpaqueBuf = (MINTPTR) pImageBufferHeap->getBufVA(0);
    opaque_reproc_info_t *pInfo =
        reinterpret_cast<opaque_reproc_info_t *>(ptrOpaqueBuf + infoOffset);

    if (pInfo->aligned_byte != 0x00)
        return -EINVAL;
    else if (pInfo->hal_meta_length != 0)
        return -EINVAL;

    // calculate the offset of app meta where app meta is probably empty
    pInfo->hal_meta_offset = pInfo->payload_offset + pInfo->app_meta_length;

    void *pHalMetaBuf =
        reinterpret_cast<void *>(ptrOpaqueBuf + pInfo->hal_meta_offset);
    MINT32 max_size = pInfo->payload_length - pInfo->app_meta_length;
    ssize_t ret = halMeta.flatten(pHalMetaBuf, max_size);

    if (ret < 0) {
        MY_LOGE("[opaque] oversized payload: ret =%zd, app_meta_length=%zu",
                ret, pInfo->app_meta_length);
        return ret;
    }
    pInfo->hal_meta_length = ret;

    // pInfo->dump();
    return 0;
}

NSCam::MERROR
OpaqueReprocUtil::
getAppMetadataFromHeap(
    std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap,
    IMetadata* appMeta
) {
    size_t infoOffset = pImageBufferHeap->getBufSizeInBytes(0)
                        - sizeof(opaque_reproc_info_t);
    MINTPTR ptrOpaqueBuf = (MINTPTR) pImageBufferHeap->getBufVA(0);
    opaque_reproc_info_t *pInfo =
        reinterpret_cast<opaque_reproc_info_t *> (ptrOpaqueBuf + infoOffset);

    if (pInfo->aligned_byte != 0x00)
        return -EINVAL;

    void *pAppMetaBuf =
        reinterpret_cast<void *>(ptrOpaqueBuf + pInfo->app_meta_offset);
    ssize_t ret = appMeta->unflatten(pAppMetaBuf, pInfo->app_meta_length);
    MY_LOGD_IF(0, "[opaque] app meta unflatten from size: %zd", ret);
    if (ret < 0)
        return ret;

    // pInfo->dump();
    return 0;
}


NSCam::MERROR
OpaqueReprocUtil::
getHalMetadataFromHeap(
    std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap,
    IMetadata* halMeta
) {
    size_t infoOffset = pImageBufferHeap->getBufSizeInBytes(0)
                        - sizeof(opaque_reproc_info_t);
    MINTPTR ptrOpaqueBuf = (MINTPTR) pImageBufferHeap->getBufVA(0);
    opaque_reproc_info_t *pInfo =
        reinterpret_cast<opaque_reproc_info_t *>(ptrOpaqueBuf + infoOffset);

    if (pInfo->aligned_byte != 0x00)
        return -EINVAL;

    void *pHalMetaBuf =
        reinterpret_cast<void *>(ptrOpaqueBuf + pInfo->hal_meta_offset);
    ssize_t ret = halMeta->unflatten(pHalMetaBuf, pInfo->hal_meta_length);
    MY_LOGD_IF(0, "[opaque] hal meta unflatten from size: %zd", ret);
    if (ret < 0)
        return ret;

    // pInfo->dump();
    return 0;
}

/*******************************************************************************
 *  Crop Size/Destination Size and Metadata conversion Utility
 ******************************************************************************/

/**
 *  Extract Crop Size from IMetadata (MTK_P1NODE_CONTROL_SENSOR_CROP_REGION)
 *
 *  MTK_P1NODE_CONTROL_SENSOR_CROP_REGION Layout
 *       +----------+
 *       | count    |
 *       +----------+
 *       | StreamId |
 *       | Crop_x   |
 *       | Crop_y   |
 *       | Crop_w   |
 *       | Crop_h   |
 *       +----------+
 *       | StreamId |
 *       | ...      |
 */
bool NSCam::v3::Meta2Crop(
    IMetadata* meta,
    std::unordered_map<NSCam::StreamId_T, MRect>& cropTbl) {

    IMetadata::IEntry entry = meta->entryFor(
        MTK_P1NODE_CONTROL_SENSOR_CROP_REGION);
    constexpr auto kGroupNum = 5;
    if (!entry.isEmpty()) {
        MINT64 v[kGroupNum];
        cropTbl.reserve(entry.count()/kGroupNum);
        for (auto i = 0; i < entry.count(); i += kGroupNum) {
            for (auto j = i; j < i + kGroupNum; ++j)
                v[j-i] = entry.itemAt(j, Type2Type<MINT64>());
            NSCam::StreamId_T streamId = static_cast<NSCam::StreamId_T>(v[0]);
            cropTbl[streamId] = MRect(MPoint(v[1], v[2]), MSize(v[3], v[4]));
        }
    } else {
      MY_LOGD("MTK_P1NODE_CONTROL_SENSOR_CROP_REGION is empty");
      return true;
    }
    return true;
}

/**
 *  Extract Crop Size and Destination Size
 *          from IMetadata (MTK_P1NODE_RESULT_STREAM_SIZE_INFO)
 *
 *  MTK_P1NODE_RESULT_STREAM_SIZE_INFO Layout
 *       +-----------+
 *       | count     |
 *       +-----------+
 *       | StreamId  |
 *       | Crop_x    |
 *       | Crop_y    |
 *       | Crop_w    |
 *       | Crop_h    |
 *       | dstSize_w |
 *       | dstSize_h |
 *       +-----------+
 *       | StreamId  |
 *       | ...       |
 */
bool NSCam::v3::Meta2CropAndDstSize(
    IMetadata* meta,
    std::unordered_map<NSCam::StreamId_T, std::pair<MRect, MSize>>& tbl) {

    IMetadata::IEntry entry = meta->entryFor(
        MTK_P1NODE_RESULT_STREAM_SIZE_INFO);
    constexpr auto kGroupNum = 7;
    if (!entry.isEmpty()) {
        MINT64 v[kGroupNum];
        tbl.reserve(entry.count()/kGroupNum);
        for (auto i = 0; i < entry.count(); i += kGroupNum) {
            for (auto j = i; j < i + kGroupNum; ++j)
                v[j-i] = entry.itemAt(j, Type2Type<MINT64>());
            NSCam::StreamId_T streamId = static_cast<NSCam::StreamId_T>(v[0]);
            MRect r(MPoint(v[1], v[2]), MSize(v[3], v[4]));
            MSize s(v[5], v[6]);
            tbl[streamId] = std::make_pair(r, s);
        }
    } else {
      MY_LOGD("MTK_P1NODE_RESULT_STREAM_SIZE_INFO is empty");
      return false;
    }
    return true;
}

/**
 *  Fill Crop Size and Destination Size
 *          into IMetadata (MTK_P1NODE_RESULT_STREAM_SIZE_INFO)
 *
 *  MTK_P1NODE_RESULT_STREAM_SIZE_INFO Layout
 *       +-----------+
 *       | count     |
 *       +-----------+
 *       | StreamId  |
 *       | Crop_x    |
 *       | Crop_y    |
 *       | Crop_w    |
 *       | Crop_h    |
 *       | dstSize_w |
 *       | dstSize_h |
 *       +-----------+
 *       | StreamId  |
 *       | ...       |
 */
bool NSCam::v3::CropAndDstSize2Meta(
     std::unordered_map<NSCam::StreamId_T, std::pair<MRect, MSize>>& tbl,
     IMetadata* meta) {
    IMetadata::IEntry entry(MTK_P1NODE_RESULT_STREAM_SIZE_INFO);
    for (auto& item : tbl) {
        auto& crop = item.second.first;
        auto& dstSize = item.second.second;
        MINT64 data[7];
        data[0] = static_cast<MINT64>(item.first);
        data[1] = crop.p.x;
        data[2] = crop.p.y;
        data[3] = crop.s.w;
        data[4] = crop.s.h;
        data[5] = dstSize.w;
        data[6] = dstSize.h;
        entry.push_back(data, 7, Type2Type<MINT64>());
    }
    return meta->update(MTK_P1NODE_RESULT_STREAM_SIZE_INFO, entry) ==
           METADATA_OK;
}

bool NSCam::v3::CropAndDstSize2Meta(
     std::unordered_map<NSCam::StreamId_T, std::pair<MRect, MSize>>& tbl,
     IMetadata::BurstEntry& entry) {
    std::vector<MINT64> v(tbl.size()*7, 0);
    int j = 0;
    for (const auto& [id, p] : tbl) {
        auto& [crop, dstSize] = p;
        v[j++] = static_cast<MINT64>(id);
        v[j++] = crop.p.x;
        v[j++] = crop.p.y;
        v[j++] = crop.s.w;
        v[j++] = crop.s.h;
        v[j++] = dstSize.w;
        v[j++] = dstSize.h;
    }
    entry.writeEntries<MINT64>(MTK_P1NODE_RESULT_STREAM_SIZE_INFO,
        v.data(), v.size());
    return true;
}
