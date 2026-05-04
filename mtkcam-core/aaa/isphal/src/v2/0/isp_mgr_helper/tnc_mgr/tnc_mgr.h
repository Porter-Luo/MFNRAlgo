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
/* MediaTek Inc. (C) 2010. All rights reserved.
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
#ifndef AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_TNC_MGR_TNC_MGR_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_TNC_MGR_TNC_MGR_H_

#include <cpu_tnc_algo_ctrl.h>
#include <debug_exif/dbg_isp_param.h>
#include <mtkcam-core/aaahal/ae_mgr/ae_flow_params.h>
#include <isp_tuning_custom.h>

// #include <utils/Mutex.h>

#include <ispblocks/IspBlockControls.h>
#include <camera_custom_isp_nvram.h>
#include <color_interpolation.h>
#include <isp_interpolation.h>

#include <memory>

namespace NSIspTuning {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// TNC Manager
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class TncMgr {
 public:
  static std::shared_ptr<TncMgr> createInstance(
      MUINT32 const sensor_idx,
      uint64_t const user_id,
      std::shared_ptr<NSIspTuning::IspTuningCustom> isp_tuning_custom);
  static std::shared_ptr<TncMgr> getInstance(
      MUINT32 const sensor_idx,
      uint64_t const user_id);
  virtual MVOID destroyInstance() {}

 private:
  MUINT32 m_sensor_idx;
  uint64_t m_user_id;
  struct tnc_env_info mEnv;
  struct tnc_init_info mInit;
  struct tnc_main_in mInputInfo;
  struct tnc_main_out mAlgoOuput;
  struct tnc_gain_data_info mTNCGainCurve;
  struct tncs_main_in mTNCSInput;
  struct tncs_main_out mTNCSOutput;
  struct tnc_exif_info mOutExif;
  // struct tnc_multicam_sync_info mMasterResultSyncInfo;
  // MTK_TNC_DUALCAM_SYNC_INFO_T mTNCSyncInfo;
  ae_isp_info_t mLast_AEInfo;
  MINT32 mLogEn;
  MUINT16 m_PrvIdx;
  struct tnc_algo_data_buf mTNC_DumpBuf;
  // ALGO_TNC_INFO_T mLast_TNCSInfo;
  MUINT16 mColorVer;
  MBOOL m_bSmoothColor_FirstTimeBoot;
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
  mtk_img_uapi_regmap_raw_tnc m_SmoothColor_Prv_Reg;
#else
  ISP_NVRAM_TNC_T m_SmoothColor_Prv;
#endif
  ISP_COLOR_SWREG_PREV_STRUCT m_Color_Prv_Swreg;
  MBOOL m_bFishEye_Support;
  MBOOL m_bDebugFishEye_En;
  // struct in interpolation
  tone_gain_output m_rToneGain;

  std::shared_ptr<NSIspTuning::IspTuningCustom> m_ispTuningCustom;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////
  TncMgr(MUINT32 const sensor_idx, uint64_t const user_id,
         std::shared_ptr<NSIspTuning::IspTuningCustom> isp_tuning_custom);

  virtual ~TncMgr();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  MUINT16 getIDX() const { return m_PrvIdx; }
#if 0
    MVOID getLastTNCInfo(ALGO_TNC_INFO_T& rLast_TNCInfo) {
        rLast_TNCInfo = mLast_TNCInfo;
    }

    MVOID getLastSyncInfo(DUAL_TNC_SYNC_INFO_T* pLast_TNCSyncInfo) {
        ::memcpy(pLast_TNCSyncInfo,
                 &mMasterResultSyncInfo,
                 sizeof(tnc_multicam_sync_info));
    }
#endif

 public:
  MVOID
  fwAlgoCalculate_TNCS(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                  bool bRGBbin,
                  mtk_img_uapi_regmap_raw_tncs* pTNCS_Reg,
                  mtk_img_uapi_tncs_param_prot* pTNCS_Param);
  MVOID
  fwAlgoCalculate_TNC(mtk::isphal::v1_0::IspBlockControl* pCtrl);

  MVOID
  getLatest_ToneResult(void* pToneResult);

  inline void*
  getLatest_ToneResult() {return &mAlgoOuput;}

  inline tone_gain_output*
  getLatest_ToneGain() {return &m_rToneGain;}

  inline int32_t
  getLatest_GtmCurrGain() {return mAlgoOuput.gtm_curr_gain;}

  MVOID
  getGTM_Curve(int32_t* pGTM_Curve);

  MVOID
  AlgoTranslation(void* pToneResult,
                  mtk_img_uapi_regmap_raw_tnc* pTNC_Reg);

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
  MVOID
  fwAlgoCalculateCOLOR(
      mtk::isphal::v1_0::IspBlockControl* pCtrl,
      MUINT32 u4TNC_C3D_EN,    // C3D enable
      MUINT32 u4TNC_LMC_EN,    // LMC enable
      MUINT32 u4TNC_COLOR_EN,  // Color3.0 enable
      ISP_COLOW_FW_FUNCTION_DB_PARAM_T& color_hw_param,
      mtk_img_uapi_regmap_raw_tnc* p_reg);  // write to TNC HW
#else
  MVOID
  fwAlgoCalculateCOLOR(
      mtk::isphal::v1_0::IspBlockControl* pCtrl,
      MUINT32 u4TNC_C3D_EN,    // C3D enable
      MUINT32 u4TNC_LMC_EN,    // LMC enable
      MUINT32 u4TNC_COLOR_EN,  // Color3.0 enable
      ISP_COLOW_FW_FUNCTION_DB_PARAM_T& color_hw_param,
      ISP_NVRAM_TNC_T& rSmoothCOLOR_TBL,  // SmoothCOLOR output: write to TNC HW
      MUINT32& rTNC_GGM_BEFORE_C3D);
#endif

 private:
  MVOID setAEInfo(struct tnc_ae_info& ae_info,
                          mtk::isphal::v1_0::IspBlockControl* pCtrl);

  MVOID setFDInfo(struct tnc_fd_info& fd_info,
          mtk::isphal::CAMERA_TUNING_FD_INFO_T const& rFDIfno);

  MVOID printAEInfo(ae_isp_info_t const& rAEInfo, const char* username);
  MVOID printInfo() const;

  MVOID dumpTNC_Statistic(uint32_t u4dump_module,
                 mtk::isphal::v1_0::IspBlockControl* ctrl);
};
};      // namespace NSIspTuning
#endif  // AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_TNC_MGR_TNC_MGR_H_"
