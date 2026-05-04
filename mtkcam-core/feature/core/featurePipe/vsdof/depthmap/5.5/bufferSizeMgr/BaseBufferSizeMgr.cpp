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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#define LOG_TAG "DepthMapPipe/BaseBufferSizeMgr"

#include "5.5/bufferSizeMgr/BaseBufferSizeMgr.h"
#include "5.5/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

#define DEBUG_MSIZE(sizeCons) \
  VSDOF_LOGI("size: " #sizeCons " : %dx%d\n", sizeCons.w, sizeCons.h);

#define DEBUG_AREA(areaCons)                                                   \
  VSDOF_LOGI("Area: " #areaCons " : size=%dx%d padd=%dx%d startPt=(%d, %d)\n", \
          areaCons.size.w, areaCons.size.h, areaCons.padding.w,                \
          areaCons.padding.h, areaCons.startPt.x, areaCons.startPt.y);

char* SCENARIO_TO_NAME(StereoHAL::ENUM_STEREO_SCENARIO sce) {
  switch (sce) {
#define MAKE_NAME_CASE(name) \
  case name:                 \
    return #name;
    MAKE_NAME_CASE(StereoHAL::eSTEREO_SCENARIO_PREVIEW);
    MAKE_NAME_CASE(StereoHAL::eSTEREO_SCENARIO_RECORD);
    MAKE_NAME_CASE(StereoHAL::eSTEREO_SCENARIO_CAPTURE);
#undef MAKE_NAME_CASE
  }

  return "ERROR";
}

void BaseBufferSizeMgr::P1BufferSize::debug() const {
  VSDOF_LOGI("P1 debug size: scenario=%s, ", SCENARIO_TO_NAME(m_scenario));

  DEBUG_MSIZE(mMAIN1_FE_SIZE);
  DEBUG_MSIZE(mMAIN2_FE_SIZE);
  DEBUG_MSIZE(mMAIN1_DEPTH_SIZE);
  DEBUG_MSIZE(mMAIN2_DEPTH_SIZE);
}

void BaseBufferSizeMgr::FEFMBufferSize::debug() const {
  VSDOF_LOGI("FEFM debug size: scenario=%s, ", SCENARIO_TO_NAME(m_scenario));

  DEBUG_AREA(mFEB_INPUT_SIZE_MAIN1);
  DEBUG_AREA(mFEB_INPUT_SIZE_MAIN1_NONSLANT);
  DEBUG_AREA(mFEB_INPUT_SIZE_MAIN2);
  DEBUG_AREA(mFEB_INPUT_SIZE_MAIN2_NONSLANT);
  DEBUG_AREA(mFEC_INPUT_SIZE_MAIN1);
  DEBUG_AREA(mFEC_INPUT_SIZE_MAIN2);
}

void BaseBufferSizeMgr::N3DBufferSize::debug() const {
  VSDOF_LOGI("N3D debug size: scenario=%s, ", SCENARIO_TO_NAME(m_scenario));

  DEBUG_AREA(mWARP_IMG_SIZE);
  DEBUG_AREA(mWARP_MASK_SIZE);
  DEBUG_AREA(mWARP_MAP_SIZE_MAIN2);
}

void BaseBufferSizeMgr::DVSBufferSize::debug() const {
  VSDOF_LOGI("DVS debug size: scenario=%s, ", SCENARIO_TO_NAME(m_scenario));

  DEBUG_AREA(mDV_LR_SIZE);
  DEBUG_AREA(mCFM_SIZE);
  DEBUG_AREA(mNOC_SIZE);
  DEBUG_AREA(mCFM_NONSLANT_SIZE);
  DEBUG_AREA(mNOC_NONSLANT_SIZE);
}

void BaseBufferSizeMgr::DVPBufferSize::debug() const {
  VSDOF_LOGI("DVP debug size: scenario=%s, ", SCENARIO_TO_NAME(m_scenario));

  DEBUG_AREA(mASF_CRM_SIZE);
  DEBUG_AREA(mASF_HF_SIZE);
  DEBUG_AREA(mASF_RD_SIZE);
  DEBUG_AREA(mDMW_SIZE);
}

void BaseBufferSizeMgr::DLDepthBufferSize::debug() const {
  VSDOF_LOGI("DLDepth debug size: scenario=%s, ", SCENARIO_TO_NAME(m_scenario));

  DEBUG_AREA(mDLDEPTH_SIZE);
  DEBUG_AREA(mDLDEPTH_SIZE_NONSLANT);
}

void BaseBufferSizeMgr::GFBufferSize::debug() const {
  VSDOF_LOGI("GF debug size: scenario=%s, ", SCENARIO_TO_NAME(m_scenario));

  DEBUG_AREA(mDEPTHMAP_SIZE);
  DEBUG_AREA(mDMBG_SIZE);

  DEBUG_MSIZE(mGFAFOUT_SIZE);
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
