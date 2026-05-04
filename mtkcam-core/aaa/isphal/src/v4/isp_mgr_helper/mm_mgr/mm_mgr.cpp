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
#define LOG_TAG "mm_mgr"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <fw_me/isp7_fw_me_dll.h>
#include <mm_mgr/mm_mgr.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>

// utils
#include <aaa_types.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#define LOG_TAG "mm_mgr"
#include <Log_util.h>
#include <assert.h>
#include <isphal/utils/InstanceTemplate.h>
#include <isphalimp/utils/ExifSwTag.h>  // mtk::isphal::setExifSwTag
#include <isphalimp/utils/HalIspUtil.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

// custom
#include <camera_custom_nvram.h>
#include <isp_tuning.h>
#include <isp_tuning_custom.h>

#include <array>
#include <memory>
#include <unordered_map>
#include <utility>
#define FWMM_ALIGN4(x) (((x) >> 2) << 2)
#define FWMM_ALIGN16(x) ((((x) + 15) >> 4) << 4)

#define MY_INST std::weak_ptr<MmMgr>

typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonMmMgr;
static std::mutex g_multiton_lock;

namespace NSIspTuning {

std::shared_ptr<MmMgr> MmMgr::createInstance(MUINT32 const sensor_idx,
                                             uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<MmMgr> rSingleton =
      gMultitonMmMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<MmMgr>(sensor_idx);

    gMultitonMmMgr[std::make_pair(sensor_idx, user_id)] = rSingleton;

    HAL_LLD0("allocate instance for idx %d, user id %lu, addr (%p)", sensor_idx,
             user_id, rSingleton.get());
  } else {
    HAL_LLD0("get idx %d, user id %lu, addr (%p)", sensor_idx, user_id,
             rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<MmMgr> MmMgr::getInstance(MUINT32 const sensor_idx,
                                          uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<MmMgr> rSingleton =
      gMultitonMmMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    HAL_LLE0("You must create instance before get !!! (%d)", sensor_idx);

    return nullptr;
  }
}

MmMgr::MmMgr(MUINT32 const sensor_idx)
    : mLogEn(MFALSE),
      mAlgoEn(MTRUE),
      mMockEn(MFALSE),
      m_sensor_index(sensor_idx),
      m_workingBufferSize(0),
      m_gyroMvPointer(nullptr),
      m_eisMvPointer(nullptr),
      m_prevZoomRatiox100(100) {
  getPropInt("vendor.debug.memm_algo.log", &mLogEn, 0);
  getPropInt("vendor.debug.memm_algo.disable", &mAlgoEn, 0);
  getPropInt("vendor.debug.memm_algo.mock_en", &mMockEn, 0);
  mAlgoEn = !mAlgoEn;

#ifdef _MTK_HWME_H
  if (mAlgoEn) {
    m_pMemmAlgo = MTKHwme::createInstance(HWME_TYPE_MEMM);
    if (m_pMemmAlgo == NULL) {
      HAL_LLSW1("Error: createInstance() fail.");
    }
  } else {
    m_pMemmAlgo = NULL;
  }

  memset(&mInitParam, 0, sizeof(MEMM_INIT_PARAM_STRUCT));
  memset(&mGetProcInfo, 0, sizeof(MEMM_GET_PROC_INFO_STRUCT));
  memset(&mSetProcInfo, 0, sizeof(MEMM_SET_PROC_INFO_STRUCT));
  memset(&mProcOut, 0, sizeof(MEMM_PROC_OUT_STRUCT));

  HAL_LLSD2_IF(1, "m_pMemmAlgo(%p)", m_pMemmAlgo);
#endif
}

MmMgr::~MmMgr() {
#ifdef _MTK_HWME_H
  if (m_pMemmAlgo) {
    m_pMemmAlgo->destroyInstance();
  }

  HAL_LLSD2_IF(1, "destroyInstance (%p)", m_pMemmAlgo);
#endif
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID
MmMgr::fwAlgoCalculateMM(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                         void* pInNvram) {
  HAL_LLSD2_IF(mLogEn,
               "nvram:%p/me0_fst:%" PRIdPTR
               "/"
               "me0_fmb:%" PRIdPTR
               "/"
               "in_gyro_mv:%" PRIdPTR "/in_eis_mv:%" PRIdPTR
               "/"
               "out_fw_mm_mil:%p/out_memm_mmg_fst:%p",
               pInNvram,
               pCtrl->me0_fst.getVa(),  // from mode0
               pCtrl->me0_fmb.getVa(),  // from mode0
               pCtrl->in_gyro_mv.getVa(), pCtrl->in_eis_mv.getVa(),
               pCtrl->out_fw_mm_mil, pCtrl->out_memm_mmg_fst);

#ifdef _MTK_HWME_H
  static_assert((sizeof(isp_fwmm_Param) == sizeof(NVRAM_FW_MM)),
                "FWMM NVRAM structure size error");

  if (m_pMemmAlgo) {
    init(pCtrl);
    getProc();
    setProcAndAllocBuf(pCtrl, pInNvram);
    runMain(pCtrl);
  } else {
    HAL_LLSW1("Error: m_pMemmAlgo is NULL.");
  }

  NDD_FWMM(pCtrl, pInNvram);
#endif

  return;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#ifdef _MTK_HWME_H
void MmMgr::init(mtk::isphal::v1_0::IspBlockControl* pCtrl) {
  MUINT16 imgWidth = pCtrl->base_imgsys->rCropRzInfo.sMEL0out.width();
  MUINT16 imgHeight = pCtrl->base_imgsys->rCropRzInfo.sMEL0out.height();
  MUINT32 gyroMvWidth = pCtrl->in_gyro_mv.getWidth();
  MUINT32 gyroMvHeight = pCtrl->in_gyro_mv.getHeight();
  MUINT32 eisMvWidth = pCtrl->in_eis_mv.getWidth();
  MUINT32 eisMvHeight = pCtrl->in_eis_mv.getHeight();
  MUINT32 iFMBStride = FWMM_ALIGN16(FWMM_ALIGN4(imgWidth >> 2)) >> 2;
  MUINT32 oMILStride = FWMM_ALIGN16(imgWidth >> 2);

  MBOOL mockMode = pCtrl->base_imgsys->mock_imgsys;
  if (mMockEn) {
    mockMode = MTRUE;
  }

  MEMM_INIT_PARAM_STRUCT initParam = {
      .mockMode = mockMode,
      .imgWidth = imgWidth,
      .imgHeight = imgHeight,
      .gyroMvWidth = gyroMvWidth,
      .gyroMvHeight = gyroMvHeight,
      .eisMvWidth = eisMvWidth,
      .eisMvHeight = eisMvHeight,
      .iFMBStride = iFMBStride,
      .oMILStride = oMILStride,
  };

  mInitParam = initParam;
  HAL_LLSD2_IF(mLogEn,
               "Mock mode: %d, ME L0 resolution %dx%d, "
               "Gyro Mv size %dx%d, Eis Mv size %dx%d, "
               "FMB stride(%d), MIL stride(%d)",
               mInitParam.mockMode, mInitParam.imgWidth, mInitParam.imgHeight,
               mInitParam.gyroMvWidth, mInitParam.gyroMvHeight,
               mInitParam.eisMvWidth, mInitParam.eisMvHeight,
               mInitParam.iFMBStride, mInitParam.oMILStride);

  MRESULT result = m_pMemmAlgo->HwmeInit(&mInitParam, NULL);
  if (result != S_HWME_OK) {
    HAL_LLSW1("Error: MemmInit() fail (%d)", result);
  }

  return;
}

void MmMgr::getProc() {
  MRESULT result = m_pMemmAlgo->HwmeFeatureCtrl(HWME_FEATURE_GET_PROC_INFO,
                                                NULL, &mGetProcInfo);
  if (result != S_HWME_OK) {
    HAL_LLSW1(
        "Error: HwmeFeatureCtrl() with "
        "HWME_FEATURE_GET_PROC_INFO fail (%d)",
        result);
  }
  HAL_LLSD2_IF(mLogEn,
               "Get Proc Infomation: "
               "MEMM require %d bytes working buffer",
               mGetProcInfo.ext_mem_size);

  return;
}

void MmMgr::setProcAndAllocBuf(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                               void* pInNvram) {
  m_gyroMvPointer = reinterpret_cast<MUINT32*>(pCtrl->in_gyro_mv.getVa());
  m_eisMvPointer = reinterpret_cast<MUINT64*>(pCtrl->in_eis_mv.getVa());
  ODT_FWMM(pCtrl, pInNvram);

  void* p_exif = GET_SW_TAG_POINTER(MM, sizeof(EXIF_FW_MM), pCtrl->pIspSwTags);

  if (mGetProcInfo.ext_mem_size != m_workingBufferSize) {
    HAL_LLSD2_IF(mLogEn, "Working buffer size change %d -> %d",
                 m_workingBufferSize, mGetProcInfo.ext_mem_size);
    mWorkingBuffer.resize(mGetProcInfo.ext_mem_size);
    mSetProcInfo.workbuf_addr = mWorkingBuffer.data();
    m_workingBufferSize = mGetProcInfo.ext_mem_size;
  }

  mSetProcInfo.buf_size = mGetProcInfo.ext_mem_size;
  mSetProcInfo.i4Input_fmb = reinterpret_cast<MINT32*>(pCtrl->me0_fmb.getVa());
  mSetProcInfo.ui4Input_gyro_mv = m_gyroMvPointer;
  mSetProcInfo.ui4Input_eis_mv_64 = m_eisMvPointer;
  mSetProcInfo.hintInfo = pCtrl->base_imgsys->mcnrIspInfo.INLINE_WARP;
  auto pisp_hist =
      reinterpret_cast<ISP_HISTORY_T*>(pCtrl->buf_isp_history.getVa());
  mSetProcInfo.hintInfo |= pisp_hist->icgyro_hist.icgyro_bypass << 1;
  mSetProcInfo.hintInfo |= pisp_hist->icgyro_hist.icgyro_valid << 2;
  mSetProcInfo.imgIDX = pCtrl->base->u8Id;

  mSetProcInfo.ui4Input_fst =
      reinterpret_cast<MUINT32*>(pCtrl->me0_fst.getVa());
  mSetProcInfo.rrz_scale_width =
      pCtrl->base_imgsys->rCropRzInfo.imgsys_in_size.width();
  mSetProcInfo.rrz_scale_height =
      pCtrl->base_imgsys->rCropRzInfo.imgsys_in_size.height();
  mSetProcInfo.pTuning_params = reinterpret_cast<NVRAM_FW_MM*>(pInNvram);
  mSetProcInfo.pExif = reinterpret_cast<EXIF_FW_MM*>(p_exif);
  mSetProcInfo.curr_zoom_ratio_x100 = pCtrl->base->i4ZoomRatio_x100;
  mSetProcInfo.prev_zoom_ratio_x100 = m_prevZoomRatiox100;

  HAL_LLSD2_IF(mLogEn,
               "Gyro MV: (%p) size: %lu, Eis MV: (%p) size: %lu, "
               "RRZO resolution %dx%d, curr_zoom_ratio_x100(%d), "
               "prev_zoom_ratio_x100(%d), icgyro (%d, %d), historyptr(%p)",
               mSetProcInfo.ui4Input_gyro_mv, pCtrl->in_gyro_mv.getBufferSize(),
               mSetProcInfo.ui4Input_eis_mv_64,
               pCtrl->in_eis_mv.getBufferSize(), mSetProcInfo.rrz_scale_width,
               mSetProcInfo.rrz_scale_height, mSetProcInfo.curr_zoom_ratio_x100,
               mSetProcInfo.prev_zoom_ratio_x100,
               pisp_hist->icgyro_hist.icgyro_bypass,
               pisp_hist->icgyro_hist.icgyro_valid, pisp_hist);

  MRESULT result = m_pMemmAlgo->HwmeFeatureCtrl(HWME_FEATURE_SET_PROC_INFO,
                                                &mSetProcInfo, NULL);
  if (result != S_HWME_OK) {
    HAL_LLSW1(
        "Error: HwmeFeatureCtrl() with "
        "HWME_FEATURE_SET_PROC_INFO fail (%d)",
        result);
  }

  m_prevZoomRatiox100 = mSetProcInfo.curr_zoom_ratio_x100;

  return;
}

void MmMgr::runMain(mtk::isphal::v1_0::IspBlockControl* pCtrl) {
  mProcOut.pi1inlierMap = reinterpret_cast<MINT8*>(pCtrl->out_fw_mm_mil);
  mProcOut.pi4mmgFst = reinterpret_cast<MINT32*>(pCtrl->out_memm_mmg_fst);

  MRESULT result = m_pMemmAlgo->HwmeMain(NULL, &mProcOut);
  if (result != S_HWME_OK) {
    HAL_LLSW1("Error: MemmMain() fail (%d)", result);
  }
  HAL_LLSD2_IF(mLogEn, "MemmMain Done!");

  return;
}

MVOID
MmMgr::NDD_FWMM(mtk::isphal::v1_0::IspBlockControl* pCtrl, void* pInNvram) {
  // NDD dump for fwmm i/o
  INdd* ndd = INdd::getInstance();
  if (ndd && ndd->is_enable_ndd()) {
    HAL_LLSD2_IF(mLogEn, "NDD category(%d), stage(%d), sensorId(%d)",
                 pCtrl->base_imgsys->rNdd_info.ndd_category,
                 pCtrl->base_imgsys->rNdd_info.ndd_data.stage,
                 pCtrl->base_imgsys->rNdd_info.ndd_data.sensorId);
    // update input
    NddData ndd_data = pCtrl->base_imgsys->rNdd_info.ndd_data;
    void* buffer = 0;
    int size = 0;
    ndd_data.stage =
        pCtrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage;
    ndd_data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(
        pCtrl->base_imgsys->sr_para.decision_param.staticInfo.sensorId);
    HAL_LLSD2_IF(mLogEn, "update stage(%d), sensorId(%d)", ndd_data.stage,
                 ndd_data.sensorId);
    NddData ndd_ori = ndd_data;
    MUINT16 L0_WD = mInitParam.imgWidth;
    MUINT16 L0_HT = mInitParam.imgHeight;
    MUINT16 L1_WD = L0_WD >> 2;  // L1_WD = L0_WD/4
    MUINT16 L1_HT = L0_HT >> 2;  // L1_HT = L0_HT/4

    // NDD dump FWMM[input] HWME FST
    if (pCtrl->me0_fst.getVa() != 0) {
      ndd_data = ndd_ori;
      buffer = reinterpret_cast<void*>(pCtrl->me0_fst.getVa());
      size = pCtrl->me0_fst.getBufferSize();
      ndd_data.width = 1;
      ndd_data.height = size / sizeof(int32_t);
      ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kFWMM_HW_FST, ndd_data, buffer, size);
    }

    // NDD dump FWMM[input] HWME FMB
    if (pCtrl->me0_fmb.getVa() != 0) {
      ndd_data = ndd_ori;
      buffer = reinterpret_cast<void*>(pCtrl->me0_fmb.getVa());
      ndd_data.width = L1_WD >> 2;
      ndd_data.height = L1_HT >> 2;
      ndd_data.pixelWidth = mInitParam.iFMBStride;
      ndd_data.pixelHeight = ndd_data.height;
      ndd_data.byteWidth = mInitParam.iFMBStride * 4;  // 4 byte per pixel
      size = ndd_data.byteWidth * ndd_data.pixelHeight;
      ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kFWMM_HW_FMB, ndd_data, buffer, size);
    }

    // NDD dump FWMM[input] GYRO
    if (mSetProcInfo.ui4Input_gyro_mv != NULL) {
      ndd_data = ndd_ori;
      buffer = reinterpret_cast<void*>(mSetProcInfo.ui4Input_gyro_mv);
      size = pCtrl->in_gyro_mv.getBufferSize();
      ndd_data.width = mInitParam.gyroMvWidth;
      ndd_data.height = mInitParam.gyroMvHeight;
      ndd_data.bitResultion = (size / (ndd_data.width * ndd_data.height)) << 2;
      HAL_LLSD2_IF(
          mLogEn, "GYRO: size(%d), width(%d), height(%d), bitResultion(%d)",
          size, ndd_data.width, ndd_data.height, ndd_data.bitResultion);
      ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kFWMM_GYRO_MV, ndd_data, buffer, size);
    }

    // NDD dump FWMM[input] EIS MV
    if (mSetProcInfo.ui4Input_eis_mv_64 != NULL) {
      ndd_data = ndd_ori;
      buffer = reinterpret_cast<void*>(mSetProcInfo.ui4Input_eis_mv_64);
      size = pCtrl->in_eis_mv.getBufferSize();
      ndd_data.width = mInitParam.eisMvWidth;
      ndd_data.height = mInitParam.eisMvHeight;
      ndd_data.bitResultion = (size / (ndd_data.width * ndd_data.height)) << 2;
      HAL_LLSD2_IF(
          mLogEn, "EIS: size(%d), width(%d), height(%d), bitResultion(%d)",
          size, ndd_data.width, ndd_data.height, ndd_data.bitResultion);
      ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kFWMM_CAMERA_MV, ndd_data, buffer, size);
    }

    // NDD dump FWMM[output] MIL
    if (mProcOut.pi1inlierMap != NULL) {
      ndd_data = ndd_ori;
      buffer = reinterpret_cast<void*>(mProcOut.pi1inlierMap);
      ndd_data.width = L0_WD >> 2;
      ndd_data.height = L0_HT >> 2;
      ndd_data.pixelWidth = mInitParam.oMILStride;
      ndd_data.pixelHeight = ndd_data.height;
      ndd_data.byteWidth = mInitParam.oMILStride;
      size = ndd_data.byteWidth * ndd_data.pixelHeight;
      ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kFWMM_MIL, ndd_data, buffer, size);
    }

    // NDD dump FWMM[output] FST
    if (mProcOut.pi4mmgFst != NULL) {
      ndd_data = ndd_ori;
      buffer = reinterpret_cast<void*>(mProcOut.pi4mmgFst);
      // sizeof(FW_MM_MMG_RST_T): FST + RST = 140 bytes
      size = 140;
      ndd_data.width = size / sizeof(int32_t);
      ndd_data.height = 1;
      ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kFWMM_FST, ndd_data, buffer, size);
    }

    // NDD dump FWMM_TUNING
    if (pInNvram) {
      ndd_data = ndd_ori;
      buffer = reinterpret_cast<void*>(pInNvram);
      size = sizeof(NVRAM_FW_MM);
      ndd_data.width = size;
      ndd_data.height = 1;
      ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kFWMM_TUNING, ndd_data, buffer, size);
    }
  }
  return;
#endif
}

MVOID
MmMgr::ODT_FWMM(mtk::isphal::v1_0::IspBlockControl* pCtrl, void* pInNvram) {
  std::shared_ptr<NSCam::TuningUtils::IOdtUtils> odt =
      NSCam::TuningUtils::IOdtUtils::getInstance(m_sensor_index);

  if (odt && odt->is_enable()) {
    // input
    int32_t stage =
        pCtrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage;
    int32_t layer = pCtrl->base_imgsys->rNdd_info.ndd_data.layer;
    uint32_t action =
        pCtrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eAction;
    uint64_t request_id = pCtrl->base->u8Id;

    // output
    NSCam::TuningUtils::mtk_tuning_cfg_info gyroMvFileCfg = {};

    // Gyro mv ODT
    NSCam::TuningUtils::eModule e_dump_module = eModule::kFWMM_GYRO_MV;
    if (pCtrl->base_imgsys->rNdd_info.ndd_category == eCategory::kSTREAMING) {
      gyroMvFileCfg =
          odt->get_cfg_info(request_id, e_dump_module, stage, layer, action);
    }

    uint32_t size =
        mInitParam.gyroMvWidth * mInitParam.gyroMvHeight * sizeof(uint32_t);
    HAL_LLSD2_IF(true, "Gyro mv ODT: size(%d), m_gyroMvPointer(%p)", size,
                 m_gyroMvPointer);
    mtk::isphal::readODT(gyroMvFileCfg, size,
                         static_cast<void*>(m_gyroMvPointer));

    // Eis mv ODT
    NSCam::TuningUtils::mtk_tuning_cfg_info eisMvFileCfg = {};

    e_dump_module = eModule::kFWMM_CAMERA_MV;
    if (pCtrl->base_imgsys->rNdd_info.ndd_category == eCategory::kSTREAMING) {
      eisMvFileCfg =
          odt->get_cfg_info(request_id, e_dump_module, stage, layer, action);
    }

    size = mInitParam.eisMvWidth * mInitParam.eisMvHeight *
           sizeof(uint64_t);  // 64 bits
    HAL_LLSD2_IF(true, "Eis mv ODT: size(%d), m_eisMvPointer(%p)", size,
                 m_eisMvPointer);
    mtk::isphal::readODT(eisMvFileCfg, size,
                         static_cast<void*>(m_eisMvPointer));

    // tuning odt
    NSCam::TuningUtils::mtk_tuning_cfg_info tuningFileCfg = {};
    e_dump_module = eModule::kFWMM_TUNING;
    if (pCtrl->base_imgsys->rNdd_info.ndd_category == eCategory::kSTREAMING) {
      eisMvFileCfg =
          odt->get_cfg_info(request_id, e_dump_module, stage, layer, action);
    }
    size = sizeof(NVRAM_FW_MM);
    HAL_LLSD2_IF(true, "nvram: size(%d), nvram ptr(%p)", size, pInNvram);
    mtk::isphal::readODT(tuningFileCfg, size, static_cast<void*>(pInNvram));
  }
}

}  // namespace NSIspTuning
