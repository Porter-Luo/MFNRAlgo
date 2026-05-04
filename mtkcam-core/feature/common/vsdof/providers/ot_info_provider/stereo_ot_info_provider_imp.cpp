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

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ******************************************************************************/
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "StereoOTInfoProvider"

#include "internal/stereo_ot_info_provider_imp.h"

#include <memory>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGD_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGD(arg);                \
  }

namespace StereoHAL {

StereoOTInfoProviderImp::StereoOTInfoProviderImp(const size_t cacheSize)
  : __logEnabled(GETPROP("vendor.STEREO.log", 0)),
    __cacheSize(cacheSize) {
  __cache.resize(__cacheSize);
  MY_LOGI("ctor, this:%p, cache size:%zu", this, sizeof(__cache));
}

void StereoOTInfoProviderImp::setOTInfo(const FRAME_NUM_T frameNo,
                                        const GF_INFO_TO_OT& info) {
  auto& cached = __cache[__getHashIndexSafe(eOTInfoRequest::REQ_PUSH_GF,
                                            frameNo)];
  cached.frameNo = frameNo;
  __copy(&info, &(cached.gfOTInfo));
  MY_LOGD_IF(__logEnabled, "[GF_INFO_TO_OT] frame %d", frameNo);
}

void StereoOTInfoProviderImp::setOTInfo(const FRAME_NUM_T frameNo,
                                        const ObjectTrackingInfo& info) {
  auto& cached = __cache[__getHashIndexSafe(eOTInfoRequest::REQ_PUSH_TRACKING,
                                            frameNo)];
  cached.frameNo = frameNo;
  __copy(&info, &(cached.trackingInfo));
  MY_LOGD_IF(__logEnabled, "[ObjectTrackingInfo] frame %d", frameNo);
}

void StereoOTInfoProviderImp::getOTInfo(OTInfoQueryParam& query) {
  auto pCached = &(__cache[__getHashIndexSafe(query._req, query._frameNo)]);
  if (query._req == eOTInfoRequest::REQ_GET_TRACKING) {
    __copy(&(pCached->trackingInfo), &(query._trackingInfo));
  } else if (query._req == eOTInfoRequest::REQ_GET_GF) {
    __copy(&(pCached->gfOTInfo), &(query._gfOTInfo));
  }
  MY_LOGD_IF(__logEnabled, " OTInfoQueryParam:%s", query.toStr().c_str());
}

void StereoOTInfoProviderImp::__copy(const ObjectTrackingInfo* const pSrc,
                                     ObjectTrackingInfo* const pDst) {
  pDst->i4TrackingBox[0] = pSrc->i4TrackingBox[0];
  pDst->i4TrackingBox[1] = pSrc->i4TrackingBox[1];
  pDst->i4TrackingBox[2] = pSrc->i4TrackingBox[2];
  pDst->i4TrackingBox[3] = pSrc->i4TrackingBox[3];
  // type
  pDst->i4ObjType = pSrc->i4ObjType;
  // confidence
  pDst->fTrustValue = pSrc->fTrustValue;
  // frameNo
  pDst->i4FrameNum = pSrc->i4FrameNum;
  // serial number
  pDst->u8image_timestamp = pSrc->u8image_timestamp;
}

void StereoOTInfoProviderImp::__copy(const GF_INFO_TO_OT* const pSrc,
                                     GF_INFO_TO_OT* const pDst) {
  pDst->_frameNo = pSrc->_frameNo;
  pDst->_status = pSrc->_status;
  // roi
  pDst->_triggerRoi = pSrc->_triggerRoi;
}

StereoOTInfoProviderImp::~StereoOTInfoProviderImp() {
  MY_LOGI("dtor, this:%p", this);
}

}  // namespace StereoHAL
