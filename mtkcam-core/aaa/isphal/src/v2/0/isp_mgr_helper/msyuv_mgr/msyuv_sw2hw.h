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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_MSYUV_SW2HW_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_MSYUV_SW2HW_H_

#include <fw_msyuv.h>
#include <BasicModule/auto/isp/isp_db_Type.h>
#include <imgsys/mtk_img_reg_user.h>

#ifdef _MSYUV_UNIT_TEST
typedef int32_t MINT32;
typedef void    MVOID;
#endif  // _MSYUV_UNIT_TEST

struct RegisterMsyuvSwtag {
  RegisterMsyuvTop    iRegMsyuvTop;
  RegisterMsyuvMssnr  iRegMsyuvMssnr;
  RegisterMsyuvMssnrs iRegMsyuvMssnrs;
  RegisterMsyuvMscnr  iRegMsyuvMscnr;
  RegisterMsyuvMsabf  iRegMsyuvMsabf;
  RegisterMsyuvMsccr  iRegMsyuvMsccr;
  RegisterMsyuvMsee   iRegMsyuvMsee;
};

MINT32 signed2Unsigned(MINT32 num, MINT32 bitDepth);
MINT32 unsigned2Signed(MINT32 num, MINT32 bitDepth);

namespace NSIspTuning {

MVOID MSYUV_SW2HW(MINT32 mode,      // 0: MFNR, 1: MCNR, 2: LPNR
                  MINT32 dsMode,    // 0: DS2, 1: DS4, 2: DS42
                  MINT32 numFrame,  // Number of frames used in MFNR
                  MINT32 scale,     // Scale index (0~5)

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

                  // SW tags
                  RegisterMsyuvSwtag* pRegisterMsyuvSwtag);

};  // namespace NSIspTuning

#endif  // AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_MSYUV_SW2HW_H_
