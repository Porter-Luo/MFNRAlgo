/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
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
#ifndef AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_MM_MGR_MM_MGR_H_
#define AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_MM_MGR_MM_MGR_H_

#include <MTKHwme.h>

#include <ispblocks/IspBlockControls.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <memory>
#include <vector>

#include "BasicModule/auto/isp/isp_db_Type.h"

namespace NSIspTuning {


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// MM Manager
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class MmMgr {
 public:
    static std::shared_ptr<MmMgr> createInstance(
                                 MUINT32 const sensor_idx,
                                 uint64_t const user_id);
    static std::shared_ptr<MmMgr> getInstance(
                                 MUINT32 const sensor_idx,
                                 uint64_t const user_id);
    virtual MVOID destroyInstance() {}

 private:
    MINT32 mLogEn;
    MINT32 mAlgoEn;
    MINT32 mMockEn;
    MUINT32 m_sensor_index;
    MUINT32 m_workingBufferSize;
    MUINT32* m_gyroMvPointer;
    MUINT64* m_eisMvPointer;
    MUINT32 m_prevZoomRatiox100;

#ifdef _MTK_HWME_H
    MTKHwme* m_pMemmAlgo;
    MEMM_INIT_PARAM_STRUCT mInitParam;
    MEMM_GET_PROC_INFO_STRUCT mGetProcInfo;
    MEMM_SET_PROC_INFO_STRUCT mSetProcInfo;
    MEMM_PROC_OUT_STRUCT mProcOut;
#endif

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Ctor
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:     ////
    explicit MmMgr(MUINT32 const sensor_idx);

    virtual ~MmMgr();

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    MVOID
    fwAlgoCalculateMM(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                void *pInNvram);

#ifdef _MTK_HWME_H

 private:
  void init(mtk::isphal::v1_0::IspBlockControl* pCtrl);
  void getProc();
  void setProcAndAllocBuf(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                          void *pInNvram);
  void runMain(mtk::isphal::v1_0::IspBlockControl* pCtrl);

  void NDD_FWMM(mtk::isphal::v1_0::IspBlockControl* pCtrl);
  void ODT_FWMM(mtk::isphal::v1_0::IspBlockControl* pCtrl);

  void readODT(const NSCam::TuningUtils::mtk_tuning_cfg_info& fileCfg,
               uint32_t size, void* buffer);

#endif
};

};  // namespace NSIspTuning
#endif  // AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_MM_MGR_MM_MGR_H_

