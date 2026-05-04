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

#define LOG_TAG "DepthMapPipe/NodeBufferSizeMgr"

#include "5.5/bufferSizeMgr/NodeBufferSizeMgr.h"

#include <memory>
#include <utility>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"

#include "5.5/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

NodeBufferSizeMgr::NodeBufferSizeMgr(const SCENARIO_T& scenario) {
  VSDOF_LOGI("+, this(%p)", this);
  mP1Size = NodeP1BufferSize(scenario);
  mFEFMSize = NodeFEFMBufferSize(scenario);
  mN3DSize = NodeN3DBufferSize(scenario);
  mDVSSize = NodeDVSBufferSize(scenario);
  mDVPSize = NodeDVPBufferSize(scenario);
  mGFSize = NodeGFBufferSize(scenario);
  mDLDepthSize = NodeDLDepthBufferSize(scenario);
  VSDOF_LOGI("-");
}

NodeBufferSizeMgr::~NodeBufferSizeMgr() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
}

NodeBufferSizeMgr::NodeP1BufferSize::NodeP1BufferSize(
  const SCENARIO_T& scenario)
    : P1BufferSize(scenario) {
  TRACE_FUNC_ENTER();
  auto const pSizePrvder = IStereoSizeProvider::getInstance();
  // query pass1 size from StereoSizeProvider
  MRect rect;
  pSizePrvder->getPass1Size(
      { StereoHAL::eSTEREO_SENSOR_MAIN1, eImgFmt_NV12,
        STEREO_DMA_PORT::FE, scenario },
      rect, mMAIN1_FE_SIZE, mMAIN1_FE_STRIDE);
  pSizePrvder->getPass1Size(
      { StereoHAL::eSTEREO_SENSOR_MAIN2, eImgFmt_NV12,
        STEREO_DMA_PORT::FE, scenario },
      rect, mMAIN2_FE_SIZE, mMAIN2_FE_STRIDE);
  pSizePrvder->getPass1Size(
      { StereoHAL::eSTEREO_SENSOR_MAIN1, eImgFmt_NV12,
        STEREO_DMA_PORT::DEPTH, scenario },
      rect, mMAIN1_DEPTH_SIZE, mMAIN1_DEPTH_STRIDE);
  pSizePrvder->getPass1Size(
      { StereoHAL::eSTEREO_SENSOR_MAIN2, eImgFmt_NV12,
        STEREO_DMA_PORT::DEPTH, scenario },
      rect, mMAIN2_DEPTH_SIZE, mMAIN2_DEPTH_STRIDE);
  debug();
  TRACE_FUNC_EXIT();
}

NodeBufferSizeMgr::NodeFEFMBufferSize::NodeFEFMBufferSize(
  const SCENARIO_T& scenario)
    : FEFMBufferSize(scenario) {
  TRACE_FUNC_ENTER();
  auto const pSizePrvder = IStereoSizeProvider::getInstance();
  // FEB
  mFEB_INPUT_SIZE_MAIN1 = pSizePrvder->getBufferSize(E_FEB_M, scenario);
  mFEB_INPUT_SIZE_MAIN2 = pSizePrvder->getBufferSize(E_FEB_S, scenario);
  // non-slant size for getGrid
  mFEB_INPUT_SIZE_MAIN1_NONSLANT =
    pSizePrvder->getBufferSize(E_FEB_M, scenario, false);
  mFEB_INPUT_SIZE_MAIN2_NONSLANT =
    pSizePrvder->getBufferSize(E_FEB_S, scenario, false);
  // FEC
  mFEC_INPUT_SIZE_MAIN1 = pSizePrvder->getBufferSize(E_FEC_M, scenario);
  mFEC_INPUT_SIZE_MAIN2 = pSizePrvder->getBufferSize(E_FEC_S, scenario);
  debug();
  TRACE_FUNC_EXIT();
}

NodeBufferSizeMgr::NodeN3DBufferSize::NodeN3DBufferSize(
  const SCENARIO_T& scenario)
    : N3DBufferSize(scenario) {
  TRACE_FUNC_ENTER();
  auto pSizeProvder = IStereoSizeProvider::getInstance();
  mWARP_IMG_SIZE = pSizeProvder->getBufferSize(E_MV_Y, scenario);
  mWARP_MASK_SIZE = pSizeProvder->getBufferSize(E_MASK_M_Y, scenario);
  mWARP_MAP_SIZE_MAIN2 = pSizeProvder->getBufferSize(E_WARP_MAP_S, scenario);
  debug();
  TRACE_FUNC_EXIT();
}

NodeBufferSizeMgr::NodeDVSBufferSize::NodeDVSBufferSize(
  const SCENARIO_T& scenario)
    : DVSBufferSize(scenario) {
  TRACE_FUNC_ENTER();
  auto pSizePrvder = IStereoSizeProvider::getInstance();
  mDV_LR_SIZE = pSizePrvder->getBufferSize(E_DV_LR, scenario);
  mCFM_SIZE = pSizePrvder->getBufferSize(E_CFM_M, scenario);
  mNOC_SIZE = pSizePrvder->getBufferSize(E_NOC, scenario);
  mCFM_NONSLANT_SIZE = pSizePrvder->getBufferSize(E_CFM_M, scenario, false);
  mNOC_NONSLANT_SIZE = pSizePrvder->getBufferSize(E_NOC, scenario, false);
  debug();
  TRACE_FUNC_EXIT();
}

NodeBufferSizeMgr::NodeDVPBufferSize::NodeDVPBufferSize(
  const SCENARIO_T& scenario)
    : DVPBufferSize(scenario) {
  TRACE_FUNC_ENTER();
  auto pSizePrvder = IStereoSizeProvider::getInstance();
  mASF_CRM_SIZE = pSizePrvder->getBufferSize(E_ASF_CRM, scenario);
  mASF_HF_SIZE = pSizePrvder->getBufferSize(E_ASF_HF, scenario);
  mASF_RD_SIZE = pSizePrvder->getBufferSize(E_ASF_RD, scenario);
  mDMW_SIZE = pSizePrvder->getBufferSize(E_DMW, scenario);
  debug();
  TRACE_FUNC_EXIT();
}

NodeBufferSizeMgr::NodeGFBufferSize::NodeGFBufferSize(
  const SCENARIO_T& scenario)
    : GFBufferSize(scenario) {
  TRACE_FUNC_ENTER();
  auto pSizeProvder = IStereoSizeProvider::getInstance();
  mDEPTHMAP_SIZE = pSizeProvder->getBufferSize(E_DEPTH_MAP, scenario);
  mDMBG_SIZE = pSizeProvder->getBufferSize(E_DMBG, scenario);
  mGFAFOUT_SIZE = pSizeProvder->getBufferSize(E_GF1OUT, scenario);
  debug();
  TRACE_FUNC_EXIT();
}

NodeBufferSizeMgr::NodeDLDepthBufferSize::NodeDLDepthBufferSize(
  const SCENARIO_T& scenario)
    : DLDepthBufferSize(scenario) {
  TRACE_FUNC_ENTER();
  auto pSizeProvder = IStereoSizeProvider::getInstance();
  mDLDEPTH_SIZE = pSizeProvder->getBufferSize(E_VAIDEPTH_DEPTHMAP, scenario);
  mDLDEPTH_SIZE_NONSLANT =
      pSizeProvder->getBufferSize(E_VAIDEPTH_DEPTHMAP, scenario, false);
  debug();
  TRACE_FUNC_EXIT();
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
