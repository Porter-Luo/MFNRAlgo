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

#ifndef AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_MSYUV_MGR_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_MSYUV_MGR_H_

#include <camera_custom_nvram.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <stdint.h>

#include <ispblocks/IspBlockControls.h>
#include <msyuv_mgr/msyuv_sw2hw.h>
#include <mutex>
#include <memory>

// using namespace NSIspTuning;

namespace NSIspTuning {
typedef enum {
  kMSYUV_SNR,
  kMSYUV_SNR_TNR,
  kMSYUV_SNRS,
  kMSYUV_CNR,
  kMSYUV_CCR,
  kMSYUV_ABF,
  kMSYUV_EE,
  kMSYUV_SW_TNR,  // in
} MSYUV_TYPE;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// MsyuvMgr Manager
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class MsyuvMgr {
 public:
  static std::shared_ptr<MsyuvMgr> createInstance(uint32_t const sensor_idx,
                                                  uint64_t const user_id);
  static std::shared_ptr<MsyuvMgr> getInstance(uint32_t const sensor_idx,
                                               uint64_t const user_id);
  virtual MVOID destroyInstance() {}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Index
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

 private:
  uint32_t m_sensor_idx;
  uint64_t m_user_id;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  MsyuvMgr
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////
  explicit MsyuvMgr(uint32_t const sensor_idx, uint64_t const user_id)
    : m_sensor_idx(sensor_idx), m_user_id(user_id) {}

  virtual ~MsyuvMgr() {}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  MVOID fwAlgoCalculateMSYUV(MINT32 mode,      // 0: MFNR, 1: MCNR, 2: LPNR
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

                        // Interpolated F0 HW registers & converted HW registers
                        mtk_img_uapi_regmap_raw_snr& rSNR,
                        mtk_img_uapi_regmap_raw_snrs& rSNRS,
                        mtk_img_uapi_regmap_raw_cnr& rCNR,
                        mtk_img_uapi_regmap_raw_ee& rEE,

                        RegisterMsyuvSwtag* pRegisterMsyuvSwtag);

  MVOID fwAlgoCalculateMSYUVBatch(MINT32 mode,      // 0: MFNR, 1: MCNR, 2: LPNR
                        MINT32 dsMode,    // 0: DS2, 1: DS4, 2: DS42
                        MINT32 numFrame,  // number of frames used in MFNR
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

                        // Interpolated F0 HW registers & converted HW registers
                        mtk_img_uapi_regmap_raw_snr* pSNR,
                        mtk_img_uapi_regmap_raw_snrs* pSNRS,
                        mtk_img_uapi_regmap_raw_cnr* pCNR,
                        mtk_img_uapi_regmap_raw_ee* pEE,

                        RegisterMsyuvSwtag* pRegisterMsyuvSwtag);
};

};  // namespace NSIspTuning

#endif  // AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_MSYUV_MGR_H_
