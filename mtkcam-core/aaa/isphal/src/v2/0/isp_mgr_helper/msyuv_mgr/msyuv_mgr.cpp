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
/* MediaTek Inc. (C) 2021. All rights reserved.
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

#define LOG_TAG "msyuv_mgr"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <msyuv_mgr/msyuv_mgr.h>

// utils
#include <aaa_types.h>
#include <isphal/utils/InstanceTemplate.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOG

// custom
#include <camera_custom_nvram.h>
#include <isp_tuning.h>
#include <isp_tuning_custom.h>

#include <array>
#include <memory>
#include <unordered_map>
#include <utility>

// using namespace NSIspTuning;
#define MY_INST std::weak_ptr<MsyuvMgr>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonMSYUVMgr;
static std::mutex g_multiton_lock;

namespace NSIspTuning {

std::shared_ptr<MsyuvMgr>
MsyuvMgr::createInstance(uint32_t const sensor_idx, uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  if (sensor_idx >= SENSOR_IDX_MAX) {
    MTKISPHAL_LOGE("[%s] Unsupport sensor Index: %d", __FUNCTION__,
                   sensor_idx);
    return nullptr;
  }

  std::shared_ptr<MsyuvMgr> rSingleton =
    gMultitonMSYUVMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<MsyuvMgr>(sensor_idx, user_id);

    gMultitonMSYUVMgr[std::make_pair(sensor_idx, user_id)] = rSingleton;

    MTKISPHAL_LOGD(
        "[%s] allocate instance for idx %d, "
        "user id %llu, addr (%p)",
        __FUNCTION__, sensor_idx, user_id, rSingleton.get());
  } else {
    MTKISPHAL_LOGD("[%s] get idx %d, user id %llu, addr (%p)", __FUNCTION__,
                   sensor_idx, user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<MsyuvMgr>
MsyuvMgr::getInstance(uint32_t const sensor_idx, uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<MsyuvMgr> rSingleton =
    gMultitonMSYUVMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    MTKISPHAL_LOGE("[%s] You must create instance before get !!! (%d, %lu)",
                   __FUNCTION__, sensor_idx, user_id);

    return nullptr;
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID
MsyuvMgr::fwAlgoCalculateMSYUV(MINT32 mode,      // 0: MFNR, 1: MCNR, 2: LPNR
                           MINT32 dsMode,    // 0: DS2, 1: DS4, 2: DS42
                           MINT32 numFrame,  // number of frames used in MFNR
                           MINT32 scale,     // scale index (0~5)

                           // Interpolated MSYUV SW registers
                           isp_msyuvmssnr_Param const& rMSYUV_MSSNR,
                           isp_msyuvmssnrs_Param const& rMSYUV_MSSNRS,
                           isp_msyuvmscnr_Param const& rMSYUV_MSCNR,
                           isp_msyuvmsabf_Param const& rMSYUV_MSABF,
                           isp_msyuvmsccr_Param const& rMSYUV_MSCCR,
                           isp_msyuvmsee_Param const& rMSYUV_MSEE,

                           // Interpolated SW_TNR SW registers
                           isp_swtnr_Param const& rSW_TNR,

                           // Interpolated F0 HW registers & converted
                           // HW registers
                           mtk_img_uapi_regmap_raw_snr& rSNR,
                           mtk_img_uapi_regmap_raw_snrs& rSNRS,
                           mtk_img_uapi_regmap_raw_cnr& rCNR,
                           mtk_img_uapi_regmap_raw_ee& rEE,

                           RegisterMsyuvSwtag* pRegisterMsyuvSwtag) {
  MSYUV_SW2HW(mode, dsMode, numFrame, scale, rMSYUV_MSSNR, rMSYUV_MSSNRS,
              rMSYUV_MSCNR, rMSYUV_MSABF, rMSYUV_MSCCR, rMSYUV_MSEE, rSW_TNR,
              rSNR, rSNRS, rCNR, rEE, pRegisterMsyuvSwtag);
}

MVOID
MsyuvMgr::fwAlgoCalculateMSYUVBatch(MINT32 mode,  // 0: MFNR, 1: MCNR, 2: LPNR
                           MINT32 dsMode,         // 0: DS2, 1: DS4, 2: DS42
                           MINT32 numFrame,    // number of frames used in MFNR
                           MINT32 totalScale,     // total scale

                           // Interpolated MSYUV SW registers
                           isp_msyuvmssnr_Param const& rMSYUV_MSSNR,
                           isp_msyuvmssnrs_Param const& rMSYUV_MSSNRS,
                           isp_msyuvmscnr_Param const& rMSYUV_MSCNR,
                           isp_msyuvmsabf_Param const& rMSYUV_MSABF,
                           isp_msyuvmsccr_Param const& rMSYUV_MSCCR,
                           isp_msyuvmsee_Param const& rMSYUV_MSEE,

                           // Interpolated SW_TNR SW registers
                           isp_swtnr_Param const& rSW_TNR,

                           // Interpolated F0 HW registers &
                           // converted HW registers
                           mtk_img_uapi_regmap_raw_snr* pSNR,
                           mtk_img_uapi_regmap_raw_snrs* pSNRS,
                           mtk_img_uapi_regmap_raw_cnr* pCNR,
                           mtk_img_uapi_regmap_raw_ee* pEE,

                           RegisterMsyuvSwtag* pRegisterMsyuvSwtag) {
  for (int i = totalScale-1; i >= 0; i--) {
    pSNR[i] = pSNR[0];
    pSNRS[i] = pSNRS[0];
    pCNR[i] = pCNR[0];
    pEE[i] = pEE[0];

    MSYUV_SW2HW(mode, dsMode, numFrame, i, rMSYUV_MSSNR, rMSYUV_MSSNRS,
                rMSYUV_MSCNR, rMSYUV_MSABF, rMSYUV_MSCCR, rMSYUV_MSEE, rSW_TNR,
                pSNR[i], pSNRS[i], pCNR[i], pEE[i], pRegisterMsyuvSwtag);
  }
}

};  // namespace NSIspTuning
