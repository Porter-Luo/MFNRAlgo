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

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#ifndef AAA_ISPHAL_SRC_V4_ISP_MGR_HELPER_ME_MGR_ME_MGR_H_
#define AAA_ISPHAL_SRC_V4_ISP_MGR_HELPER_ME_MGR_ME_MGR_H_

#include <fw_me/isp7_fw_me_dll.h>

#include <camsys/mtk_cam_metabuf.h>  // metabuffer
#include <imgsys/mtk_img_metabuf.h>  // metabuffer
#include <ispblocks/IspBlockControls.h>
#include <memory>

#include "BasicModule/auto/isp/isp_db_Type.h"

namespace NSIspTuning {

typedef enum {
  E_FORCE_GMM_EN_FREE_RUN = -1,
  E_FORCE_GMM_EN_FALSE = 0,
  E_FORCE_GMM_EN_TRUE = 1,
} EForceGmmEn_T;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ME Manager
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class MeMgr {
 public:
  static std::shared_ptr<MeMgr> createInstance(MUINT32 const sensor_idx);
  static std::shared_ptr<MeMgr> getInstance(MUINT32 const sensor_idx);
  virtual MVOID destroyInstance() {}

 private:
  MINT32 mLogEn;
  MINT32 mForceMock;
  MINT32 mDisableExif;
  MINT32 mForceGmmEn;
  uint32_t m_sensor_index;
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Ctor
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////
  explicit MeMgr(uint32_t const sensor_idx);

  virtual ~MeMgr();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    MVOID
    fwAlgoCalculateME(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                isp_fwme_Param* pInNvram,
                isp_fwmecfgbi_Param* pInNvramCfgBi,
                isp_fwmecfgbs_Param* pInNvramCfgBs,
                isp_fwicgyro_Param* pInIcGyro_db,
                ISP_HW_ME_T* p_hw_tuning_reg,
                SW_TOP_CONTROL_DATA_FW_ME* p_sw_top_ctrl_fw_me);

#ifdef FW_ME_DLL_API

 private:
  void setDefaultSwReg(const mtk_img_uapi_regmap_raw_me& regs,
                       ISP_HW_ME_T* p_hw_tuning_reg);
  void NDD_FWME(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                FW_ME_FST* pFWME_FST,
                MUINT32* prv_hwme_fst_0,
                MUINT32* prv_hwme_fst_1,
                int32_t* pMMG_FST,
                FW_ME_FST* pFWME_FST_T_minus1,
                FW_ME_TCY_FST_T* pTCY_FST,
                WPE_FST* pWPE_FST);
  void ODT_FWME(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                FW_ME_FST* pFWME_FST,
                MUINT32* prv_hwme_fst_0,
                MUINT32* prv_hwme_fst_1,
                int32_t* pMMG_FST,
                FW_ME_FST* pFWME_FST_T_minus1,
                FW_ME_TCY_FST_T* pTCY_FST,
                WPE_FST* pWPE_FST);
  int getRamType();
  static bool isLPDDR4(int type);
#endif
};

};      // namespace NSIspTuning
#endif  // AAA_ISPHAL_SRC_V4_ISP_MGR_HELPER_ME_MGR_ME_MGR_H_
