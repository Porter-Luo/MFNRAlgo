/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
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
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek Software")
 * have been modified by MediaTek Inc. All revisions are subject to any receiver's
 * applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE") RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION,
TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS PRINCIPLES.
 ************************************************************************************************/
#ifndef AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_CCM_MGR_CCM_MGR_H_
#define AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_CCM_MGR_CCM_MGR_H_

#include <ccm_interpolation.h>
#include <ispblocks/IspBlockControls.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <stdint.h>
#include <camera_custom_isp_nvram.h>
#include <isp_tuning_custom.h>
#include <mtkcam-core/utils/mapping_mgr/idx_cache.h>

#include <memory>

namespace NSIspTuning {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CCM Manager
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class CcmMgr {
 public:
    static std::shared_ptr<CcmMgr> createInstance(
                    MUINT32 const sensor_idx,
                    uint64_t const user_id,
                    IspTuningCustom* pIspTuningCustom);
    static std::shared_ptr<CcmMgr> getInstance(
                    MUINT32 const sensor_idx,
                    uint64_t const user_id);
    virtual MVOID destroyInstance() {}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Index
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

 private:
    ISP_CCM_T m_rCCMOutput;
    MUINT32 m_sensor_index;
    uint64_t m_user_id;
    IspTuningCustom*    m_pIspTuningCustom;
    ISP_CCM_T m_rManualCCM;
    MUINT32 m_SmoothCCM_Counter;
    MUINT32 m_SmoothCCM_Coef[3];


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Ctor
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:     ////
    CcmMgr(MUINT32 const sensor_idx,
           uint64_t const user_id,
           IspTuningCustom* pIspTuningCustom)
        : m_sensor_index(sensor_idx)
        , m_user_id(user_id)
        , m_pIspTuningCustom(pIspTuningCustom)
        , m_rManualCCM()
        , m_SmoothCCM_Counter(0) {
            memset(m_SmoothCCM_Coef, 0, sizeof(m_SmoothCCM_Coef));
            m_SmoothCCM_Coef[0] = 1;
            m_SmoothCCM_Coef[1] = 2;
            m_SmoothCCM_Coef[2] = 2;

            m_rCCMOutput.M11 = 512;
            m_rCCMOutput.M12 = 0;
            m_rCCMOutput.M13 = 0;
            m_rCCMOutput.M21 = 0;
            m_rCCMOutput.M22 = 512;
            m_rCCMOutput.M23 = 0;
            m_rCCMOutput.M31 = 0;
            m_rCCMOutput.M32 = 0;
            m_rCCMOutput.M33 = 512;
        }

    virtual ~CcmMgr() {}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    MVOID
    tuningSmooth_CCM(mtk::isphal::v1_0::ccm_matrix_t* pCCM_Array, MUINT16& rVer,
             mtk::isphal::v1_0::IspBlockControl const* pCtrl,
             const isp_fwccm_Param& rCCMTuningUpper,
             const isp_fwccm_Param& rCCMTuningLower,
             MINT32 i4UpperLv, MINT32 i4LowerLv,
             const NSIspTuning::IDXCACHE_STAGE e_stage);

    MVOID
    getPrvCCM(mtk::isphal::v1_0::ccm_matrix_t& rCCM_Matrix);

    MVOID
    updateCCM(mtk::isphal::v1_0::ccm_matrix_t& rCCM_Matrix);

    MVOID
    getManualCCM(mtk::isphal::v1_0::ccm_matrix_t& rCCM_Matrix);

    MVOID
    setManualCCM(mtk::isphal::v1_0::IspBlockControl const* pCtrl);
};

};  // namespace NSIspTuning
#endif  // AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_CCM_MGR_CCM_MGR_H_

