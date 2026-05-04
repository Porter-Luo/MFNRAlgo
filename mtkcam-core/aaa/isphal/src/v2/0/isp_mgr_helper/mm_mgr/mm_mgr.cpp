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
#define LOG_TAG "mm_mgr"

#ifndef ENABLE_MY_LOG
    #define ENABLE_MY_LOG       (1)
#endif

#include <mm_mgr/mm_mgr.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <fw_me/isp7_fw_me_dll.h>

// utils
#include <aaa_types.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#define LOG_TAG "mm_mgr"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE
#include <isphalimp/utils/ExifSwTag.h>   // mtk::isphal::setExifSwTag
#include <assert.h>
#include <isphal/utils/InstanceTemplate.h>

// custom
#include <camera_custom_nvram.h>
#include <isp_tuning.h>
#include <isp_tuning_custom.h>

#include <array>
#include <memory>
#include <utility>
#include <unordered_map>
#define FWMM_ALIGN4(x) (((x) >> 2) << 2)
#define FWMM_ALIGN16(x) ((((x) + 15) >> 4) << 4)

#define MY_INST std::weak_ptr<MmMgr>

typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
    std::size_t operator() (const myIns &ins) const {
        return ins.first ^ ins.second;
    }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonMmMgr;
static std::mutex g_multiton_lock;

namespace NSIspTuning {

std::shared_ptr<MmMgr>
MmMgr::
createInstance(MUINT32 const sensor_idx, uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  if (sensor_idx >= SENSOR_IDX_MAX) {
      MTKISPHAL_LOGE("[%s] Unsupport sensor Index: %d",
                     __FUNCTION__, sensor_idx);
      return NULL;
  }

  std::shared_ptr<MmMgr> rSingleton =
  gMultitonMmMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<MmMgr>(sensor_idx);

    gMultitonMmMgr[std::make_pair(sensor_idx, user_id)] = rSingleton;

    MTKISPHAL_LOGD(
        "[%s] allocate instance for idx %d, "
        "user id %lu, addr (%p)",
        __FUNCTION__, sensor_idx, user_id, rSingleton.get());
  } else {
    MTKISPHAL_LOGD("[%s] get idx %d, user id %lu, addr (%p)", __FUNCTION__,
                   sensor_idx, user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<MmMgr>
MmMgr::
getInstance(MUINT32 const sensor_idx, uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<MmMgr> rSingleton =
    gMultitonMmMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    MTKISPHAL_LOGE("[%s] You must create instance before get !!! (%d)\n",
                   __FUNCTION__, sensor_idx);

    return nullptr;
  }
}

MmMgr::MmMgr(MUINT32 const sensor_idx)
    : mLogEn(MFALSE)
    , mAlgoEn(MTRUE)
    , m_sensor_idx(sensor_idx) {
    getPropInt("vendor.debug.memm_algo.log", &mLogEn, 0);
    getPropInt("vendor.debug.memm_algo.disable", &mAlgoEn, 0);
    mAlgoEn = !mAlgoEn;

#ifdef _MTK_HWME_H
    if (mAlgoEn) {
        m_pMemmAlgo = MTKHwme::createInstance(HWME_TYPE_MEMM);
        if (m_pMemmAlgo == NULL) {
            MTKISPHAL_LOGW("Error: createInstance() fail.");
        }
    } else {
        m_pMemmAlgo = NULL;
    }

    memset(&mInitParam,   0, sizeof(MEMM_INIT_PARAM_STRUCT));
    memset(&mGetProcInfo, 0, sizeof(MEMM_GET_PROC_INFO_STRUCT));
    memset(&mSetProcInfo, 0, sizeof(MEMM_SET_PROC_INFO_STRUCT));
    memset(&mProcOut,     0, sizeof(MEMM_PROC_OUT_STRUCT));

    MTKISPHAL_LOGD_IF(1, "[%s()] m_pMemmAlgo(%p)",
                      __FUNCTION__, m_pMemmAlgo);
#endif
}

MmMgr::~MmMgr() {
#ifdef _MTK_HWME_H
    if (m_pMemmAlgo) {
        m_pMemmAlgo->destroyInstance();
    }
    MTKISPHAL_LOGD_IF(1, "[%s()] destroyInstance (%p)",
                      __FUNCTION__, m_pMemmAlgo);
#endif
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID
MmMgr::
fwAlgoCalculateMM(mtk::isphal::v1_0::IspBlockControl* pCtrl,
            void *pInNvram) {
    MTKISPHAL_LOGD_IF(mLogEn,
                      "[%s] nvram:%p/me0_fst:%" PRIdPTR "/"
                      "me0_fmb:%" PRIdPTR "/"
                      "in_gyro_mv:%lx/out_fw_mm_mil:%p/out_fw_mm_mmg_rst:%p/"
                      "out_fw_mm_mmg_fbfst:%p", __FUNCTION__,
                      pInNvram,
                      pCtrl->me0_fst.getVa(),  // from mode0
                      pCtrl->me0_fmb.getVa(),   // from mode0
                      pCtrl->in_gyro_mv.getVa(),
                      pCtrl->out_fw_mm_mil,
                      pCtrl->out_fw_mm_mmg_rst,
                      pCtrl->out_fw_mm_mmg_fbfst);
#ifdef _MTK_HWME_H
    static_assert((sizeof(isp_fwmm_Param) == sizeof(NVRAM_FW_MM)),
                  "FWMM NVRAM structure size error");

    if (m_pMemmAlgo == NULL) {
        MTKISPHAL_LOGW("Error: m_pMemmAlgo is NULL.");
        return;
    }
    MRESULT result;
    // Set Mock Mode
    mInitParam.mockMode = pCtrl->base_imgsys->mock_imgsys;
    MTKISPHAL_LOGD_IF(mLogEn, "[%s()] Mock mode: %d", __FUNCTION__,
                      mInitParam.mockMode);
    // ME L0 resolution (from MW)
    mInitParam.imgWidth  = pCtrl->base_imgsys->rCropRzInfo.sMEL0out.width();
    mInitParam.imgHeight = pCtrl->base_imgsys->rCropRzInfo.sMEL0out.height();
    MTKISPHAL_LOGD_IF(mLogEn, "[%s()] ME L0 resolution %dx%d", __FUNCTION__,
                      mInitParam.imgWidth, mInitParam.imgHeight);
    // Gyro MV size (from MW)
    mInitParam.gyroMvWidth = pCtrl->base_imgsys->rCropRzInfo.sGyroMv.width();
    mInitParam.gyroMvHeight = pCtrl->base_imgsys->rCropRzInfo.sGyroMv.height();
    MTKISPHAL_LOGD_IF(mLogEn, "[%s()] Gyro Mv size %dx%d", __FUNCTION__,
                      mInitParam.gyroMvWidth, mInitParam.gyroMvHeight);
    // MIL/FMB Stride
    MUINT16 L0_WD = mInitParam.imgWidth;
    // FMB ST =  ((L0_WD/4) / 4 * 4 + 15) / 16 * 16 / 4
    mInitParam.iFMBStride = FWMM_ALIGN16(FWMM_ALIGN4(L0_WD >> 2)) >> 2;
    // MIL ST = ((L0_WD/4) + 15)/16 * 16
    mInitParam.oMILStride = FWMM_ALIGN16(L0_WD >> 2);
    MTKISPHAL_LOGD_IF(mLogEn,
                      "[%s()] FMB stride(%d),MIL stride(%d)", __FUNCTION__,
                      mInitParam.iFMBStride, mInitParam.oMILStride);
    result = m_pMemmAlgo->HwmeInit(&mInitParam, NULL);
    if (result != S_HWME_OK) {
        MTKISPHAL_LOGW("[%s()] Error: MemmInit() fail (%d)", __FUNCTION__,
                       result);
    }
    result = m_pMemmAlgo->HwmeFeatureCtrl(HWME_FEATURE_GET_PROC_INFO,
                                          NULL, &mGetProcInfo);
    if (result != S_HWME_OK) {
        MTKISPHAL_LOGW("[%s()] Error: HwmeFeatureCtrl() with "
                       "HWME_FEATURE_GET_PROC_INFO fail (%d)",
                       __FUNCTION__, result);
    }

    MTKISPHAL_LOGD_IF(mLogEn, "[%s()] Get Proc Infomation: "
                      "MEMM require %d bytes working buffer",
                      __FUNCTION__, mGetProcInfo.ext_mem_size);
    // Assign MemmAlgo working buffer
    mSetProcInfo.buf_size = mGetProcInfo.ext_mem_size;
    mSetProcInfo.workbuf_addr = new MUINT8[mSetProcInfo.buf_size];
    // Assign Input data
    mSetProcInfo.i4Input_fmb =
        reinterpret_cast<MINT32*>(pCtrl->me0_fmb.getVa());
    mSetProcInfo.ui4Input_gyro_mv =
        reinterpret_cast<MUINT32*>(pCtrl->in_gyro_mv.getVa());
    ODT_FWMM(pCtrl, mSetProcInfo.ui4Input_gyro_mv);
    mSetProcInfo.ui4Input_fst =
        reinterpret_cast<MUINT32*>(pCtrl->me0_fst.getVa());

    MTKISPHAL_LOGD_IF(mLogEn, "[%s()] Gyro MV: (%p) size: %zd", __FUNCTION__,
                      mSetProcInfo.ui4Input_gyro_mv,
                      pCtrl->in_gyro_mv.getBufferSize());
    mSetProcInfo.rrz_scale_width  =
        pCtrl->base_imgsys->rCropRzInfo.imgsys_in_size.width();
    mSetProcInfo.rrz_scale_height =
        pCtrl->base_imgsys->rCropRzInfo.imgsys_in_size.height();
    MTKISPHAL_LOGD_IF(mLogEn, "[%s()] RRZO resolution %dx%d", __FUNCTION__,
                      mSetProcInfo.rrz_scale_width,
                      mSetProcInfo.rrz_scale_height);

    mSetProcInfo.pTuning_params =
        reinterpret_cast<NVRAM_FW_MM*>(pInNvram);

    // Get EXIF pointer
    void* p_exif = GET_SW_TAG_POINTER(MM, sizeof(EXIF_FW_MM),
                                      pCtrl->pIspSwTags);
    mSetProcInfo.pExif = reinterpret_cast<EXIF_FW_MM*>(p_exif);

    result = m_pMemmAlgo->HwmeFeatureCtrl(HWME_FEATURE_SET_PROC_INFO,
                                          &mSetProcInfo, NULL);
    if (result != S_HWME_OK) {
        MTKISPHAL_LOGW("[%s()] Error: HwmeFeatureCtrl() with "
                       "HWME_FEATURE_SET_PROC_INFO fail (%d)",
                       __FUNCTION__, result);
    }
    MTKISPHAL_LOGD_IF(mLogEn, "[%s()] SetProcInfo Done!", __FUNCTION__);

    mProcOut.pi1inlierMap = reinterpret_cast<MINT8*>(pCtrl->out_fw_mm_mil);
    mProcOut.pi4mmgFst = reinterpret_cast<MINT32*>(pCtrl->out_fw_mm_mmg_rst);
    mProcOut.pi4fbFst = reinterpret_cast<MINT32*>(pCtrl->out_fw_mm_mmg_fbfst);

    result = m_pMemmAlgo->HwmeMain(NULL, &mProcOut);
    if (result != S_HWME_OK) {
        MTKISPHAL_LOGW("[%s()] Error: MemmMain() fail (%d)", __FUNCTION__,
                       result);
    }
    MTKISPHAL_LOGD_IF(mLogEn, "[%s()] MemmMain Done!", __FUNCTION__);

    delete[] mSetProcInfo.workbuf_addr;

    NDD_FWMM(pCtrl);
#endif
    return;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#ifdef _MTK_HWME_H
MVOID
MmMgr::
NDD_FWMM(mtk::isphal::v1_0::IspBlockControl* pCtrl) {
    // NDD dump for fwmm i/o
    INdd* ndd = INdd::getInstance();
    if (ndd && ndd->is_enable_ndd()) {
        MTKISPHAL_LOGD_IF(mLogEn,
            "[%s()] NDD category(%d), stage(%d), sensorId(%d)", __FUNCTION__,
            pCtrl->base_imgsys->rNdd_info.ndd_category,
            pCtrl->base_imgsys->rNdd_info.ndd_data.stage,
            pCtrl->base_imgsys->rNdd_info.ndd_data.sensorId);
        // update input
        NddData ndd_data = pCtrl->base_imgsys->rNdd_info.ndd_data;
        void* buffer = 0;
        int size = 0;
        ndd_data.stage = pCtrl->base_imgsys->rMapping_Info.eStage;
        ndd_data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(
            pCtrl->base_imgsys->sr_para.decision_param.staticInfo.sensorId);
        MTKISPHAL_LOGD_IF(mLogEn,
            "[%s()] update stage(%d), sensorId(%d)", __FUNCTION__,
            ndd_data.stage, ndd_data.sensorId);
        MUINT16 L0_WD = mInitParam.imgWidth;
        MUINT16 L0_HT = mInitParam.imgHeight;
        MUINT16 L1_WD = L0_WD >> 2;   // L1_WD = L0_WD/4
        MUINT16 L1_HT = L0_HT >> 2;   // L1_HT = L0_HT/4

        // NDD dump FWMM[input] HWME FST
        if (pCtrl->me0_fst.getVa() != NULL) {
            buffer = reinterpret_cast<void*>(pCtrl->me0_fst.getVa());
            size = pCtrl->me0_fst.getBufferSize();
            ndd_data.width = 1;
            ndd_data.height = size / sizeof(int32_t);
            ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                                eModule::kFWMM_HW_FST,
                                ndd_data, buffer, size);
        }

        // NDD dump FWMM[input] HWME FMB
        if (pCtrl->me0_fmb.getVa() != NULL) {
            buffer = reinterpret_cast<void*>(pCtrl->me0_fmb.getVa());
            ndd_data.width = L1_WD >> 2;
            ndd_data.height = L1_HT >> 2;
            ndd_data.pixelWidth = mInitParam.iFMBStride;
            ndd_data.pixelHeight = ndd_data.height;
            ndd_data.byteWidth = mInitParam.iFMBStride * 4;  // 4 byte per pixel
            size = ndd_data.byteWidth * ndd_data.pixelHeight;
            ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                                eModule::kFWMM_HW_FMB,
                                ndd_data, buffer, size);
        }

        // NDD dump FWMM[input] GYRO
        if (mSetProcInfo.ui4Input_gyro_mv != NULL) {
            buffer = reinterpret_cast<void*>(mSetProcInfo.ui4Input_gyro_mv);
            size = pCtrl->in_gyro_mv.getBufferSize();
            ndd_data.width = mInitParam.gyroMvWidth;
            ndd_data.height = mInitParam.gyroMvHeight;
            ndd_data.bitResultion =
                (size / (ndd_data.width * ndd_data.height)) << 2;
            ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                                eModule::kFWMM_GYRO_MV,
                                ndd_data, buffer, size);
        }

        // NDD dump FWMM[output] MIL
        if (mProcOut.pi1inlierMap != NULL) {
            buffer = reinterpret_cast<void*>(mProcOut.pi1inlierMap);
            ndd_data.width = L0_WD >> 2;
            ndd_data.height = L0_HT >> 2;
            ndd_data.pixelWidth = mInitParam.oMILStride;
            ndd_data.pixelHeight = ndd_data.height;
            ndd_data.byteWidth = mInitParam.oMILStride;
            size = ndd_data.byteWidth * ndd_data.pixelHeight;
            ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                                eModule::kFWMM_MIL,
                                ndd_data, buffer, size);
        }

        // NDD dump FWMM[output] RST
        if (mProcOut.pi4mmgFst != NULL) {
            buffer = reinterpret_cast<void*>(mProcOut.pi4mmgFst);
            // sizeof(FW_MM_MMG_RST_T): 33 x 4 byte
            size = sizeof(MMG_RST);
            ndd_data.width = 1;
            ndd_data.height = size / sizeof(int32_t);
            ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                                eModule::kFWMM_RST,
                                ndd_data, buffer, size);
        }

        // NDD dump FWMM[output] FBFST
        if (mProcOut.pi4fbFst != NULL) {
            buffer = reinterpret_cast<void*>(mProcOut.pi4fbFst);
            // sizeof(FW_MM_MMG_FBFST_T): 20 x 4 byte
            size = sizeof(FB_FST);
            ndd_data.width = 1;
            ndd_data.height = size / sizeof(int32_t);
            ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                                eModule::kFWMM_FBFST,
                                ndd_data, buffer, size);
        }
    }
    return;
#endif
}

MVOID
MmMgr::
ODT_FWMM(mtk::isphal::v1_0::IspBlockControl* pCtrl,
          void* p_targetBuffer) {
  std::shared_ptr<NSCam::TuningUtils::IOdtUtils> odt =
    NSCam::TuningUtils::IOdtUtils::getInstance(m_sensor_idx);

  if (odt && odt->is_enable()) {
    // input
    NSCam::TuningUtils::eModule e_dump_module = eModule::kFWMM_GYRO_MV;
    int32_t stage = pCtrl->base_imgsys->rMapping_Info.eStage;
    int32_t layer = pCtrl->base_imgsys->rNdd_info.ndd_data.layer;
    uint32_t action = pCtrl->base_imgsys->rMapping_Info.eAction;
    uint64_t request_id = pCtrl->base->u8Id;

    // output
    NSCam::TuningUtils::mtk_tuning_cfg_info fileCfg = {};

    // is streaming
    if (pCtrl->base_imgsys->rNdd_info.ndd_category == eCategory::kSTREAMING) {
      fileCfg =
        odt->get_cfg_info(request_id, e_dump_module, stage, layer, action);
    }

    if (fileCfg.error == NSCam::TuningUtils::MtkTuningError::kOK) {
      const char *outName2 = fileCfg.file_path.c_str();
      FILE* pFile2;

      uint32_t size = mInitParam.gyroMvWidth * mInitParam.gyroMvHeight;

      pFile2 = fopen(outName2, "r");
      if (pFile2 != NULL) {
        // GYRO Bit Depth = 32
        if (fread(static_cast<void*>(p_targetBuffer), sizeof(uint32_t),
           size,
           pFile2) != size) {
          MTKISPHAL_LOGE("[%s] fread fail", __FUNCTION__);
        }
        if (fclose(pFile2) < 0) {
          MTKISPHAL_LOGE("fclose return negative result.");
        }
      } else {
        MTKISPHAL_LOGE("[%s] can not fopen %s for ODT (read)",
                       __FUNCTION__, outName2);
      }
    } else {
      MTKISPHAL_LOGE("[%s] ODT Config Fail(%d)",
          __FUNCTION__, fileCfg.error);
    }
  }
}


}  // namespace NSIspTuning
