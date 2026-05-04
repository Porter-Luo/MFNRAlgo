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
#define LOG_TAG "StereoFDInfoProvider"

#include "internal/stereo_fd_info_provider_imp.h"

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

StereoFDInfoProviderImp::StereoFDInfoProviderImp(const size_t cacheSize)
  : __logEnabled(GETPROP("vendor.STEREO.log", 0)),
    __cacheSize(cacheSize) {
  __cache.resize(__cacheSize);
  MY_LOGI("ctor, this:%p, cache size:%zu", this, sizeof(__cache));
}

void StereoFDInfoProviderImp::setFDInfo(const FRAME_NUM_T frameNo,
                                        const MtkCameraFaceMetadata& meta) {
  auto &cachedFDInfo = __cache[__getCacheIndex(frameNo)];
  {
    cachedFDInfo.frameNo = frameNo;
    MtkCameraFaceMetadata& fdInfo = cachedFDInfo.fdInfo;
    __copy(&meta, &fdInfo);
    MY_LOGD_IF(__logEnabled, "frame %d number of faces %d",
               frameNo, fdInfo.number_of_faces);
  }
}

void StereoFDInfoProviderImp::getFDInfo(FDInfoQueryParam& query) {
  auto pCachedFDInfo = &(__cache[__getCacheIndex(query._frameNo)]);
  __copy(&(pCachedFDInfo->fdInfo), &(query._faceInfo));
}

void StereoFDInfoProviderImp::__copy(const MtkCameraFaceMetadata* const pSrc,
                                     MtkCameraFaceMetadata* const pDst) {
  pDst->number_of_faces = pSrc->number_of_faces;
  for (size_t i = 0; i < pDst->number_of_faces; ++i) {
    pDst->fld_rip[i] = pSrc->fld_rip[i];
    pDst->fld_rop[i] = pSrc->fld_rop[i];
    pDst->visible_percent[i] = pSrc->visible_percent[i];
    // face
    pDst->faces[i].score = pSrc->faces[i].score;
    pDst->faces[i].rect[0] = pSrc->faces[i].rect[0];
    pDst->faces[i].rect[1] = pSrc->faces[i].rect[1];
    pDst->faces[i].rect[2] = pSrc->faces[i].rect[2];
    pDst->faces[i].rect[3] = pSrc->faces[i].rect[3];
    // eye
    pDst->leyex0[i] = pSrc->leyex0[i];
    pDst->leyex1[i] = pSrc->leyex1[i];
    pDst->reyex0[i] = pSrc->reyex0[i];
    pDst->reyex1[i] = pSrc->reyex1[i];
    // nose
    pDst->nosex[i] = pSrc->nosex[i];
    // mouth
    pDst->mouthx0[i] = pSrc->mouthx0[i];
    pDst->mouthx1[i] = pSrc->mouthx1[i];
  }
}

StereoFDInfoProviderImp::~StereoFDInfoProviderImp() {
  MY_LOGI("dtor, this:%p", this);
}

}  // namespace StereoHAL
