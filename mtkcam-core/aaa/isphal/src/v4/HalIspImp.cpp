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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

// For Metadata
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>

#define LOG_TAG "HalIspImp"
#include <exif/HalIspExif.h>
#include <isphal/utils/PropertyStrings.h>
#include <isphalimp/utils/ExifSwTag.h>  // mtk::isphal::setExifSwTag

#include <Log_util.h>
#include <isphalimp/utils/HalIspUtil.h>
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

// For NodeID
#include <TuningCacheMgr.h>
#include <mtkcam-interfaces/hw/camsys/P1_dma.h>
#include <mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h>

// For systrace
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

// Dynamic Algo Manager
#include <ggm_mgr/ggm_mgr.h>
#include <me_mgr/me_mgr.h>
#include <tnc_mgr/tnc_mgr.h>

#include <HalIspImp.h>
#include <IHalIsp.h>

#include "MailBox.h"

#include <camsys/mtk_cam_metabuf.h>
#include <imgsys/mtk_img_metabuf.h>
#include <utils/metabuf_utils.h>

#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>

// FD Transformation
#include <mtkcam-core/feature/FaceDetection/fd_warp_convert.h>

#include <IISP3ADataPool.h>
#include <ILscMgr.h>

#include <dbg_aaa_param.h>

#include <public/aaa_hal_common.h>

#include <stdio.h>
// C++ std
#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

static bool s_bTraceEnable = false;

#define HALISP_TRACE_BEGIN(...)         \
  do {                                  \
    if (s_bTraceEnable) {               \
      CAM_TRACE_FMT_BEGIN(__VA_ARGS__); \
    }                                   \
  } while (0)
#define HALISP_TRACE_END() \
  do {                     \
    if (s_bTraceEnable) {  \
      CAM_TRACE_FMT_END(); \
    }                      \
  } while (0)

using mtk::isphal::v1::ITuningDataProvider;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::eSensorId;
using NSCam::TuningUtils::INdd;
using BlockControlDescriptor =
    mtk::isphal::PreAllocDescriptor<mtk::isphal::v1_0::IspBlockControl>;

namespace mtk {
namespace isphal {
namespace v1 {

std::shared_ptr<v1::IHalIsp> v1::IHalIsp::createInstance(
    isphal::v1_0::IspInitControl initCtrl) {
  std::shared_ptr<v1::IHalIsp> _halisp_inst =
      std::make_shared<v1_0::HalIspImp>(initCtrl);

  return _halisp_inst;
}
};  // namespace v1

namespace v1_0 {
HalIspImp::HalIspImp(IspInitControl initCtrl)
    : HalIspImpBase(initCtrl.sensor_dev,
                    initCtrl.sensor_idx,
                    initCtrl.user_id) {
  CAM_TRACE_NAME("HalIspImp_Constructor");

#if IS_BUILD_USER == 0
  m_i4LogEn = mtk::isphal::FORCE_GET_PROP("vendor.debug.halispimp.log_level",
                                          HALISP_LOG_DEFAULT);
#else
  m_i4LogEn =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.halispimp.log_level", 0);
#endif

  m_i4DbCheckLogEn =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.camera.isp.db_check_log", 0);

  m_i4AeRtvEn = mtk::isphal::FORCE_GET_PROP("vendor.debug.ae.rtv.enable", 0);

  m_i4PerframeUpdateToneCurveEn =
      mtk::isphal::FORCE_GET_PROP("vendor.perframe.update.tonecurve.enable", 0);

  s_bTraceEnable =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.halispimp.trace", 0);
  if (initCtrl.user_id == CAMSYS_USER_ID) {
    m_tuning_flow_camsys =
        v1::TuningControlFlow::createInstance(initCtrl, kIspPipe_Pass1);
    m_tuning_flow_camsys_wpath =
        v1::TuningControlFlow::createInstance(initCtrl, kIspPipe_Pass1WPath);
  } else {
    m_tuning_flow_traw =
        v1::TuningControlFlow::createInstance(initCtrl, kIspPipe_Traw);
    m_tuning_flow_dip =
        v1::TuningControlFlow::createInstance(initCtrl, kIspPipe_Dip);
    m_tuning_flow_pqdip =
        v1::TuningControlFlow::createInstance(initCtrl, kIspPipe_PqDip);
    m_tuning_flow_me =
        v1::TuningControlFlow::createInstance(initCtrl, kIspPipe_Me);
    m_tuning_flow_wpe =
        v1::TuningControlFlow::createInstance(initCtrl, kIspPipe_Wpe);
    m_tuning_flow_dpe =
        v1::TuningControlFlow::createInstance(initCtrl, kIspPipe_Dpe);
  }
  m_topctrlmgr = TopCtrlMgr::getInstance(initCtrl.sensor_idx, initCtrl.user_id);
  m_tuningProvider = v1::ITuningDataProvider::createInstance(
      initCtrl.sensor_idx, initCtrl.sensor_dev, initCtrl.user_id, 0);
  uint32_t _module_num = v1::TuningControlFlow::getTotalModuleCount();
  std::vector<uint32_t> sub_module_num_list(_module_num + 2, 1);
  if (initCtrl.user_id == CAMSYS_USER_ID) {
    m_tuning_flow_camsys->getSubModuleNumList(sub_module_num_list);
    m_tuning_flow_camsys_wpath->getSubModuleNumList(sub_module_num_list);
  } else {
    m_tuning_flow_traw->getSubModuleNumList(sub_module_num_list);
    m_tuning_flow_dip->getSubModuleNumList(sub_module_num_list);
    m_tuning_flow_pqdip->getSubModuleNumList(sub_module_num_list);
    m_tuning_flow_me->getSubModuleNumList(sub_module_num_list);
    m_tuning_flow_wpe->getSubModuleNumList(sub_module_num_list);
    m_tuning_flow_dpe->getSubModuleNumList(sub_module_num_list);
  }

  HAL_LLSUD0("dev id (%lu), prop en (%d), addr (%p), module count (%d)",
             initCtrl.sensor_dev, mtk::isphal::CHECK_PROP_EN(), this,
             _module_num);

  std::vector<BlockControlDescriptor> desc_list;
  m_block_ctrl_handler.getControlList(PRE_ALLOC_BLOCK_NUM, desc_list);

  m_block_ctrl_handler.lock();

  for (auto& desc : desc_list) {
    desc.control->resizeArr4Module(_module_num, sub_module_num_list);
  }

  m_block_ctrl_handler.unlock();

  m_block_ctrl_handler.releaseControlList(desc_list);
}

HalIspImp::~HalIspImp() {
  m_tuning_flow_camsys = nullptr;
  m_tuning_flow_camsys_wpath = nullptr;
  m_tuning_flow_traw = nullptr;
  m_tuning_flow_dip = nullptr;
  m_tuning_flow_pqdip = nullptr;
  m_tuning_flow_me = nullptr;
  m_tuning_flow_wpe = nullptr;
  m_tuning_flow_dpe = nullptr;

  TuningCacheMgr::getInstance(m_sensor_index, m_user_id)
      ->deallocateModuleBuffer();

  std::vector<BlockControlDescriptor> desc_list;
  m_block_ctrl_handler.getControlList(PRE_ALLOC_BLOCK_NUM, desc_list);

  m_block_ctrl_handler.releaseControlList(desc_list);

  HAL_LLSUD0("destory dev %lu, addr %p", m_sensor_dev, this);
}

static uint32_t halisp_magic1 = 0;
static uint32_t halisp_magic2 = 0;

bool HalIspImp::get3AResult(size_t sensor_idx,
                            uint64_t magic_num,
                            int32_t /* subsample_count */,
                            IspReadOnlyControl* cam_info_3a,
                            IspBlockControl* cam_info,
                            int32_t i4DbCheckLogEn) {
  bool ret = true;

  hal3a::IISP3ADataPool* res_pool =
      mtk::hal3a::IISP3ADataPool::GetInstance(sensor_idx);

  hal3a::data_2a frame_data;
  data_aiseg aiseg_data;
  if (res_pool != NULL && cam_info != NULL) {
    auto ret_3a = res_pool->getData(magic_num, &frame_data);
    auto ret_aiseg = res_pool->getLastData(&aiseg_data);
    uint32_t dump_pool = mtk::isphal::GET_PROP("vendor.isp.fake3a.dump", 0);
    if (dump_pool) {
      FILE* pFile1;
      const char* outName = "/data/vendor/camera_dump/fake_data_pool.bin";
      size_t dump_size = sizeof(hal3a::data_2a);
      pFile1 = fopen(outName, "wb");
      if (pFile1 != NULL) {
        if (fwrite(&dump_size, sizeof(size_t), 1, pFile1) != 1) {
          HAL_LLSUE1("fwrite size of data_2a fail. (addr:%p, size:%lu)",
                     &dump_size, sizeof(size_t));
        }
        if (fwrite(&frame_data, sizeof(hal3a::data_2a), 1, pFile1) != 1) {
          HAL_LLSUE1("fwrite for data_2a fail. (addr:%p, size:%lu)",
                     &frame_data, sizeof(hal3a::data_2a));
        }

        ISPHAL_FCLOSE(pFile1);
      } else {
        HAL_LLSUE1("can not fopen for data_2a");
      }
    }
#if FAKE_3A_POOL
    FILE* pFile1;
    const char* outName = "/data/vendor/camera_dump/fake_data_pool.bin";
    size_t dump_size = 0;
    pFile1 = fopen(outName, "rb");
    if (pFile1 != NULL) {
      if (fread(&dump_size, sizeof(size_t), 1, pFile1) != 1) {
        HAL_LLSUE1("fread size of data_2a fail. (addr:%p, size:%lu)",
                   &dump_size, sizeof(size_t));
      }
      if (dump_size != sizeof(hal3a::data_2a)) {
        HAL_LLSUE1(
            "fake 3a data size mismatch. "
            "(dump_size:%lu, code_base_size:%lu)",
            dump_size, sizeof(hal3a::data_2a));
      }
      if (fread(&frame_data, sizeof(hal3a::data_2a), 1, pFile1) != 1) {
        HAL_LLSUE1("fread for data_2a fail. (addr:%p, size:%lu)", &frame_data,
                   sizeof(hal3a::data_2a));
      }

      ISPHAL_FCLOSE(pFile1);
    } else {
      HAL_LLSUE1("can not fopen for data_2a");
    }
#endif

    cam_info->base->ae_info = frame_data.ae_isp_info;
    cam_info->base->awb_info = frame_data.awb_isp_info;
    cam_info_3a->lsc_info = frame_data.lsc_isp_info;

    uint32_t fake3Asetting =
        mtk::isphal::GET_PROP("vendor.isp.fake3a.enable", 0);

    if (fake3Asetting) {
      cam_info->base->awb_info.cct = 6666;

      cam_info->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].iso = 6666;

      cam_info->base->awb_info.rpg.i4B = 1025;
      cam_info->base->awb_info.rpg.i4G = 666;
      cam_info->base->awb_info.rpg.i4R = 758;

      cam_info->base->awb_info.pgn.i4B = 1025;
      cam_info->base->awb_info.pgn.i4G = 666;
      cam_info->base->awb_info.pgn.i4R = 758;
    }

    // LTM
    cam_info->base->ltm_info.ltm_valid = frame_data.ltm_isp_info.ltm_valid;
    if (cam_info->base->ltm_info.ltm_valid) {
      // exif
      void* p_exif = GET_SW_TAG_POINTER(
          LTM, frame_data.ltm_isp_info.ltm_exif_size, cam_info->pIspSwTags);
      if (p_exif) {
        memcpy(p_exif, frame_data.ltm_isp_info.ltm_exif,
               frame_data.ltm_isp_info.ltm_exif_size);
      }
      void* p_exif_w =
          GET_SW_TAG_POINTER(LTM, frame_data.ltm_isp_info.ltm_exif_size,
                             cam_info->pIspSwTagsWpath);
      if (p_exif_w) {
        memcpy(p_exif_w, frame_data.ltm_isp_info.ltm_exif,
               frame_data.ltm_isp_info.ltm_exif_size);
      }
      // gyro
      memcpy(cam_info->base->ltm_info.gyro_acc,
             frame_data.ltm_isp_info.gyro_acc,
             sizeof(frame_data.ltm_isp_info.gyro_acc));
      memcpy(cam_info->base->ltm_info.gyro_rot,
             frame_data.ltm_isp_info.gyro_rot,
             sizeof(frame_data.ltm_isp_info.gyro_rot));
      cam_info->base->ltm_info.flash_state =
        frame_data.ltm_isp_info.flash_state;
      cam_info->base->ltm_info.stt_flash_state =
        frame_data.ltm_isp_info.stt_flash_state;
      cam_info->base->ltm_info.flash_3a_action =
        frame_data.ltm_isp_info.flash_3a_action;
    }

    cam_info->base->is_APP_manual = frame_data.ltm_isp_info.is_APP_manual;

    // FW ME TCY
    cam_info->base->fw_me_tcy_info.fw_tcy_en =
        frame_data.me_tcy_isp_info.fw_tcy_en;
    cam_info->base->fw_me_tcy_info.stt_req_id =
        frame_data.me_tcy_isp_info.stt_req_id;
    cam_info->base->fw_me_tcy_info.isp_request_num =
        frame_data.me_tcy_isp_info.isp_request_num;
    memcpy(&(cam_info->base->fw_me_tcy_info.fw_tcy_fst[0]),
           &(frame_data.me_tcy_isp_info.fw_tcy_fst[0]),
           sizeof(cam_info->base->fw_me_tcy_info.fw_tcy_fst));
    if (cam_info->base->fw_me_tcy_info.fw_tcy_en) {
      void* p_exif = GET_SW_TAG_POINTER(
          ME_TCY, frame_data.me_tcy_isp_info.fw_tcy_exif_size,
          cam_info->pIspSwTags);
      if (p_exif) {
        memcpy(p_exif, &(frame_data.me_tcy_isp_info.fw_tcy_exif[0]),
               frame_data.me_tcy_isp_info.fw_tcy_exif_size);
      }
      void* p_exif_w = GET_SW_TAG_POINTER(
          ME_TCY, frame_data.me_tcy_isp_info.fw_tcy_exif_size,
          cam_info->pIspSwTagsWpath);
      if (p_exif_w) {
        memcpy(p_exif_w, &(frame_data.me_tcy_isp_info.fw_tcy_exif[0]),
               frame_data.me_tcy_isp_info.fw_tcy_exif_size);
      }
    }

    // ATMs
    cam_info->base->rMapping_Info_with_sys_info.mapping_info.eFlash =
        frame_data.mapping_info.eFlash;
    cam_info->base->rMapping_Info_with_sys_info.mapping_info.eFPS =
        frame_data.mapping_info.eFPS;
    cam_info->base->rMapping_Info_with_sys_info.mapping_info.eCustom =
        frame_data.mapping_info.eCustom;
    cam_info->base->rMapping_Info_with_sys_info.mapping_info.eCameraModule =
        frame_data.mapping_info.eCameraModule;

    // IR IRIS
    if (frame_data.ir_isp_info.isp_mode == ISP_MONO) {
      cam_info->base->srcimg_descriptor.format = isphal::kImageFormatMtkRawIR;
    } else {
      cam_info->base->srcimg_descriptor.format =
          isphal::kImageFormatMtkRawBayer;
    }

    // AISEG set info
    memcpy(cam_info->base->ggm_info.ggm_r3_lut, aiseg_data.ggm_table,
           sizeof(aiseg_data.ggm_table));
    HAL_LLSUD1(
        "[mwReq:%#lx(%u)][3aReq:%#lx(%u)] ret_3a(%d), ret_aiseg(%d), "
        "AwbGain(NoPref): r(%d), g(%d), b(%d), "
        "AwbGain(RPG): r(%d), g(%d), b(%d), "
        "AwbGain(PGN): r(%d), g(%d), b(%d), AWB: CCT(%d), "
        "AE: ISO(%d), DgnGain(%d) FullRatio(%d) Ratio(%d) LV(%d), "
        "AE_PIPEINFO(addr:%p/size:%lu), fake 3a (%d), AIAWB: "
        "ggm_r3[0](%u) ggm_r3[64](%u) ggm_r3[128](%u) "
        "ggm_r3[192](%u) ggm_r3[255](%u), "
        "LTM: valid(%d), "
        "fw_tcy_en(%d) P1TNCSYO_stt_req_num(%d), "
        "Sl2Gain: 0(%d), 1(%d), 2(%d), 3(%d), 4(%d), "
        "ir status(%d), pModulesCtrl(%p), "
        "flashstatus(%d)(%d)(%d)",
        cam_info->base->u8Id, static_cast<int32_t>(cam_info->base->u8Id),
        magic_num, static_cast<int32_t>(magic_num), ret_3a, ret_aiseg,
        frame_data.awb_isp_info.awbgain_nopref.i4R,
        frame_data.awb_isp_info.awbgain_nopref.i4G,
        frame_data.awb_isp_info.awbgain_nopref.i4B,
        frame_data.awb_isp_info.rpg.i4R, frame_data.awb_isp_info.rpg.i4G,
        frame_data.awb_isp_info.rpg.i4B, frame_data.awb_isp_info.pgn.i4R,
        frame_data.awb_isp_info.pgn.i4G, frame_data.awb_isp_info.pgn.i4B,
        frame_data.awb_isp_info.cct,
        frame_data.ae_isp_info.exp_table.table[AE_EXP_MODE_NE_T].iso,
        frame_data.ae_isp_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain,
        frame_data.ae_isp_info.calc_table.full_ratio,
        frame_data.ae_isp_info.calc_table.table[AE_EXP_MODE_NE_T].ratio,
        frame_data.ae_isp_info.isp_data.i4RealLightValue_x10,
        frame_data.ae_isp_info.pipe_info.data(),
        sizeof(frame_data.ae_isp_info.pipe_info), fake3Asetting,
        cam_info->base->ggm_info.ggm_r3_lut[0],
        cam_info->base->ggm_info.ggm_r3_lut[64],
        cam_info->base->ggm_info.ggm_r3_lut[128],
        cam_info->base->ggm_info.ggm_r3_lut[192],
        cam_info->base->ggm_info.ggm_r3_lut[255],
        cam_info->base->ltm_info.ltm_valid,
        cam_info->base->fw_me_tcy_info.fw_tcy_en,
        cam_info->base->fw_me_tcy_info.stt_req_id,
        frame_data.lsc_isp_info.sl2_info.i4Gain0,
        frame_data.lsc_isp_info.sl2_info.i4Gain1,
        frame_data.lsc_isp_info.sl2_info.i4Gain2,
        frame_data.lsc_isp_info.sl2_info.i4Gain3,
        frame_data.lsc_isp_info.sl2_info.i4Gain4,
        frame_data.ir_isp_info.isp_mode, cam_info->pModulesCtrl,
        cam_info->base->ltm_info.flash_state,
        cam_info->base->ltm_info.stt_flash_state,
        cam_info->base->ltm_info.flash_3a_action);

    if (cam_info->base->mock_camsys) {
      cam_info->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain = 4096;
      HAL_LLSUD1(
          "MockMode fake isp_gain(%d)",
          cam_info->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain);
    }

    HAL_LLSUD2_IF(
        i4DbCheckLogEn,
        "[CAT][ISP][DB_CHECK][3A] magic_num:%#lx u8Id:%#lx sensor_mode:%d "
        "eFlash:%d targetSize.w:%lu targetSize.h:%lu eApp:%d eSensorFeature:%d "
        "eCustomFeature:%d eFeature:%d eCustom:%d fgFDEnable:%d",
        magic_num, cam_info->base->u8Id,
        cam_info->base->rMapping_Info_with_sys_info.mapping_info.eSensorMode,
        cam_info->base->rMapping_Info_with_sys_info.mapping_info.eFlash,
        cam_info->base->rCropRzInfo.targetSize.width(),
        cam_info->base->rCropRzInfo.targetSize.height(),
        cam_info->base->rMapping_Info_with_sys_info.mapping_info.eApp,
        cam_info->base->rMapping_Info_with_sys_info.mapping_info.eSensorFeature,
        cam_info->base->rMapping_Info_with_sys_info.mapping_info.eCustomFeature,
        cam_info->base->rMapping_Info_with_sys_info.mapping_info.eFeature,
        cam_info->base->rMapping_Info_with_sys_info.mapping_info.eCustom,
        cam_info->base->fgFDEnable);

    // Log for AE Info UT/IT
    CAT_LOGD(
        "[CAT][ISP_AE_SRC] sensor_index:%lu camsysRequestId:%d "
        "aaaResultId:%d dgnGain:%d hdrIso:%d",
        sensor_idx, static_cast<int32_t>(cam_info->base->u8Id),
        static_cast<int32_t>(magic_num),
        cam_info->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain,
        cam_info->base->ae_info.calc_table.full_ratio);

    ret &= !(v1::TuningControlFlow::updateDBKeyBy3AStatistics(
        cam_info, m_tuningProvider));
  } else {
    HAL_LLSUE1("3a_res_pool(%p) or cam_info(%p) is null !!", res_pool,
               cam_info);
    ret = false;
  }

  return ret;
}

inline static bool setISPResultTo3A(uint64_t magic_num,
                                    size_t sensor_idx,
                                    IspBlockControl* cam_info) {
  bool ret = false;

  hal3a::IISP3ADataPool* res_pool =
      mtk::hal3a::IISP3ADataPool::GetInstance(sensor_idx);

  // set isp data to lsc data pool
  {
    ILscMgr* p1_lsc_mgr = ILscMgr::getInstance(sensor_idx, 0);
    if (p1_lsc_mgr) {
      ILscDataPool* lsc_data_pool = p1_lsc_mgr->getDataPool();
      if (cam_info != NULL && lsc_data_pool != NULL) {
        LscIspInput input = {
          .ccm_matrix = cam_info->base->ccm_info.matrix.element,
          .ccm_acc = cam_info->ccm_aac,
          .ggm_lut = cam_info->base->ggm_info.ggm_lut,
          .ggm_lut_end_var = cam_info->base->ggm_info.ggm_end_var
        };
        lsc_data_pool->SetIspInfo(input);
      }
    }
  }

  if (cam_info == NULL || res_pool == NULL)
    return ret;

  // data is avaiable for 3a
  hal3a::data_isp frame_data;

  frame_data.ccm[0] = cam_info->base->ccm_info.matrix.element[0];
  frame_data.ccm[1] = cam_info->base->ccm_info.matrix.element[1];
  frame_data.ccm[2] = cam_info->base->ccm_info.matrix.element[2];
  frame_data.ccm[3] = cam_info->base->ccm_info.matrix.element[3];
  frame_data.ccm[4] = cam_info->base->ccm_info.matrix.element[4];
  frame_data.ccm[5] = cam_info->base->ccm_info.matrix.element[5];
  frame_data.ccm[6] = cam_info->base->ccm_info.matrix.element[6];
  frame_data.ccm[7] = cam_info->base->ccm_info.matrix.element[7];
  frame_data.ccm[8] = cam_info->base->ccm_info.matrix.element[8];

  // save TNC data to pool
  frame_data.tnc_gtm_curve_domain = 0;
  int32_t i4Value = 0;
  for (int32_t i = 0; i < 17; i++) {
    frame_data.tnc_gtm_lftc_y[i] = i4Value;
    i4Value += 256;
  }

  // save LSC RA to pool
  frame_data.magic_num = magic_num;
  frame_data.lsc_ra = cam_info->lsc_ra;

  if (res_pool->setData(magic_num, frame_data) == 0) {
    ret = true;
  } else {
    HAL_LLD1("send 3a data fail");
  }

  return ret;
}

int HalIspImp::getCamSysMetaTuning(
    mtk::isphal::v1_0::TuningParamP1* tuning_param,
    mtk::isphal::v1_0::ReturnParamP1* p_return) {
  if (tuning_param != NULL) {
    // Not only dummy for constructor of control,
    // but also common code for hwblock of camsys
    IspImgSysControl img_sys_ctrl;
    IspBlockControl* rP1CamInfo;

    // get available caminfo from pre-alloc buffer pool
    std::vector<BlockControlDescriptor> p1_camInfo_list;

    bool block_control_ret =
        m_block_ctrl_handler.getControlList(1, p1_camInfo_list);

    HAL_LLSUD2_IF(
        (m_i4LogEn & HALISP_LOG_GET_P1) || (block_control_ret == false),
        "block control pool status is (%u) for p1",
        m_block_ctrl_handler.getDataSize());

    if (block_control_ret == false) {
      return -2;
    }

    rP1CamInfo = p1_camInfo_list[0].control;
    rP1CamInfo->i4CtrlStage = NSIspTuning::IDXCACHE_STAGE_P1;
    {
      ISPHAL_CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                        "getCamSysMetaTuning Preprocess", 2000,
                                        2000, "HalISP", IS_BUILD_USER);
      // init buffer from pool
      if (!tuning_param->cam_info->is_camsys_reprocess) {
        rP1CamInfo->init(tuning_param->cam_info, &img_sys_ctrl,
                         tuning_param->cam_info_3a, tuning_param->pModulesCtrl,
                         reinterpret_cast<uint8_t*>(
                             p_return->tuning_data->p1_meta_buffer.getVa()),
                         p_return->tuning_data->p1_meta_buffer.getBufferSize());
      } else {
        // Ensure shading table is available in reprocessing flow
        rP1CamInfo->init(tuning_param->cam_info, &img_sys_ctrl,
                         tuning_param->cam_info_3a, tuning_param->pModulesCtrl,
                         reinterpret_cast<uint8_t*>(
                             p_return->tuning_data->p1_meta_buffer.getVa()),
                         p_return->tuning_data->p1_meta_buffer.getBufferSize());
      }

      p_return->exif.valid = tuning_param->is_need_exif ? 1 : 0;

      // setUp meta from 3A
      rP1CamInfo->base_shading_table = tuning_param->shading_table;
      rP1CamInfo->base_ltm_data = tuning_param->ltm_data;
      rP1CamInfo->ltm_data_size = tuning_param->ltm_data_size;
      rP1CamInfo->ltm_data_valid = tuning_param->ltm_data_valid;

      if (p_return->exif.valid) {
        // Setup ISP EXIF SW TAG Pointer
        AAA_DEBUG_INFO2_T& rDbgIspInfo =
            *reinterpret_cast<AAA_DEBUG_INFO2_T*>(&(p_return->exif.data[0]));
        rP1CamInfo->pIspSwTags = reinterpret_cast<void*>(
            &rDbgIspInfo.rISPDebugInfo.debugInfo.tags[0]);

#if EN_RGBWM_R1
        if (rP1CamInfo->base->RgbwModeInfo.rgbwMode) {
          p_return->exif_wPath.valid = true;
          AAA_DEBUG_INFO2_T& rDbgIspInfo =
              *reinterpret_cast<AAA_DEBUG_INFO2_T*>(
                  &(p_return->exif_wPath.data[0]));
          rP1CamInfo->pIspSwTagsWpath = reinterpret_cast<void*>(
              &rDbgIspInfo.rISPDebugInfo.debugInfo.tags[0]);
        }
#endif
      }

      // set VHDR setting (must before get3AResult)
      setCamsysVHDRInfo(rP1CamInfo);

      if (!tuning_param->cam_info->is_camsys_reprocess) {
        HALISP_TRACE_BEGIN("GET3ARESULT");

        get3AResult(m_sensor_index, tuning_param->aaa_magic_num,
                    tuning_param->subsample_count, tuning_param->cam_info_3a,
                    rP1CamInfo, m_i4DbCheckLogEn);

        HALISP_TRACE_END();
      }

      setupCamsysBlockControlByResultInfo(p_return->tuning_data, rP1CamInfo);

      // setup init port id for in image
      if (p_return->raw_in_select.second != NULL) {
        (rP1CamInfo->base_port_select_info)[p_return->raw_in_select.first] =
            p_return->raw_in_select.second;
      }

      // setup init port id for output image
      if (p_return->raw_out_select.second != NULL) {
        (rP1CamInfo->base_port_select_info)[p_return->raw_out_select.first] =
            p_return->raw_out_select.second;
      }

      // setup init port id for drzb2n output image
      if (p_return->raw_resize_out_select.second != NULL) {
        (rP1CamInfo
             ->base_port_select_info)[p_return->raw_resize_out_select.first] =
            p_return->raw_resize_out_select.second;
      }

      // setup init bit depth for output image
      for (auto& img_pair : p_return->tuning_data->out_image) {
        rP1CamInfo->bitdepth_map[img_pair.second] =
            img_pair.first.getBitDepth();
      }
    }
    // setup buffers to caminfo

    // for reg and dma buffer: shading_table, bpc_table
    p_return->meta_size = sizeof(mtk_cam_uapi_meta_raw_stats_cfg);
    struct mtk_cam_uapi_meta_raw_stats_cfg* reg_out =
        (struct mtk_cam_uapi_meta_raw_stats_cfg*)
            p_return->tuning_data->p1_meta_buffer.getVa();

    // TODO(MTL): also check if need to reset buffer of original p1
    if (tuning_param->cam_info->is_camsys_reprocess) {
      memset(reg_out, 0, p_return->tuning_data->p1_meta_buffer.getBufferSize());
      uint32_t width =
          tuning_param->cam_info->rCropRzInfo.cac_in_size.width()
              ? tuning_param->cam_info->rCropRzInfo.cac_in_size.width()
              : tuning_param->cam_info->rCropRzInfo.sTGout.width();
      uint32_t height =
          tuning_param->cam_info->rCropRzInfo.cac_in_size.height()
              ? tuning_param->cam_info->rCropRzInfo.cac_in_size.height()
              : tuning_param->cam_info->rCropRzInfo.sTGout.height();
#if EN_CAC_R1
      reg_out->cac_param.caci_buf.offset =
          sizeof(mtk_cam_uapi_meta_raw_stats_cfg);
      reg_out->cac_param.caci_buf.size = CAC_TABLE_SIZE(width, height);
#endif
    }

    reg_out->prot.yuvo_r2_param.drzh2n_fixed_down_ratio =
        rP1CamInfo->base->yuvo_ds_mode_info.yuvo_r2_ds;
    reg_out->prot.yuvo_r4_param.drzh2n_fixed_down_ratio =
        rP1CamInfo->base->yuvo_ds_mode_info.yuvo_r4_ds;

    switch (rP1CamInfo->base->drzh1n_path_select) {
      default:
        reg_out->prot.drzh1n_sel_param.select_control =
            ISP_DEFAULT_DRZ1N_PATH_SELECT;
        break;
    }

    reg_out->prot.crm_param.bit_depth = rP1CamInfo->crm_operator_bit;
    reg_out->prot.vhdr_param.operator_bit_r1 =
        rP1CamInfo->vhdr_instance_info[0].is_valid
            ? rP1CamInfo->vhdr_instance_info[0].operator_info.operator_bit
            : 0;
    reg_out->prot.vhdr_param.operator_bit_r2 =
        rP1CamInfo->vhdr_instance_info[1].is_valid
            ? rP1CamInfo->vhdr_instance_info[1].operator_info.operator_bit
            : 0;
    reg_out->prot.vhdr_param.operator_bit_r3 =
        rP1CamInfo->vhdr_instance_info[2].is_valid
            ? rP1CamInfo->vhdr_instance_info[2].operator_info.operator_bit
            : 0;

    reg_out->prot.bin_sel_param.select_control = MTK_CAM_UAPI_BIN_SEL_FROM_TG;

    Buffer bpc_table((intptr_t)(reg_out->prot.bpc_param.table), 0, 0,
                     sizeof(uint8_t) * MTK_CAM_BPCI_TABLE_SIZE);

    rP1CamInfo->bpc_table = bpc_table;

    // follow history if reprocessing flow
    if (!tuning_param->cam_info->is_camsys_reprocess)
      rP1CamInfo->base->shd_info.p1_shading_enable = reg_out->prot.lsc_enable;

    // statistic from p1
    mtk_cam_uapi_meta_raw_stats_0* p1_statistic_ptr = nullptr;
    if (tuning_param->tuning_stat != nullptr) {
      p1_statistic_ptr = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_0*>(
          tuning_param->tuning_stat->camsys_statistics.getVa());
    }

    // Version of camsys meta
    rP1CamInfo->base->rNdd_info.ndd_data.version =
        (MTK_CAM_META_VERSION_MAJOR)*1000 + (MTK_CAM_META_VERSION_MINOR);

    TuningBuffer tuning_buf(
        reinterpret_cast<uint32_t*>(
            (intptr_t)(p_return->tuning_data->p1_meta_buffer.getVa())),
        p_return->tuning_data->p1_meta_buffer.getBufferSize() / 4,
        TuningBuffer::kUseAlais);
    HAL_LLSUD2_IF(
        m_i4LogEn & HALISP_LOG_SETBUF_P1,
        "tuning_buf address(%p), p_return(%p), "
        "P1 Meta: VA(%#lx), FD(%d), buf size (%lu), "
        "LSC table VA(%#lx)",
        &tuning_buf, p_return, p_return->tuning_data->p1_meta_buffer.getVa(),
        p_return->tuning_data->p1_meta_buffer.getFd(),
        p_return->tuning_data->p1_meta_buffer.getBufferSize(),
        p_return->tuning_data->p1_meta_buffer.getVa() +
            offsetof(mtk_cam_uapi_meta_raw_stats_cfg, prot.lsc_param.table));
    // Calculate real register and get tuning buffer here
    HALISP_TRACE_BEGIN("P1_VLD");

    int ret = 0;

#if EN_RGBWM_R1
    if (rP1CamInfo->base->RgbwModeInfo.rgbwMode) {
      // set RGBW enviroment
      rP1CamInfo->base->RgbwModeInfo.fgWpath = true;
      rP1CamInfo->base->rMapping_Info_with_sys_info.mapping_info.eStage =
          NSIspTuning::EStage_P1_W;
      rP1CamInfo->base->rNdd_info.ndd_data.stage = NSIspTuning::EStage_P1_W;

      rP1CamInfo->base_ltm_data_w = tuning_param->ltm_data_w;
      rP1CamInfo->ltm_data_size_w = tuning_param->ltm_data_size_w;
      rP1CamInfo->ltm_data_valid_w = tuning_param->ltm_data_valid_w;

      TuningBuffer tuning_buf_w(
          reinterpret_cast<uint32_t*>((intptr_t)(
              p_return->tuning_data->p1_meta_buffer.getVa() +
              offsetof(mtk_cam_uapi_meta_raw_stats_rgbw_cfg, meta_w))),
          sizeof(mtk_cam_uapi_meta_raw_stats_w_cfg) / 4,
          TuningBuffer::kUseAlais);

      ret |= v1::TuningControlFlow::updateDBKey(rP1CamInfo, m_tuningProvider);

      ret |= v1::TuningControlFlow::prepareTopControl(
          m_sensor_index, m_sensor_dev, m_user_id, v1_0::kIspPipe_Pass1,
          rP1CamInfo, reinterpret_cast<TopCtrlMgr*>(m_topctrlmgr.get()));

      ret |= m_tuning_flow_camsys_wpath->perframe(&tuning_buf_w, rP1CamInfo);

      // Get EXIF for CAMSYS
      if (p_return && p_return->exif.valid) {
        // set EXIF info
        v1::HalIspExif::getCamSysDebugInfo(m_sensor_index, m_sensor_dev,
                                           m_user_id, rP1CamInfo, p_return);
      }

      // revert RGBW enviroment
      rP1CamInfo->base->RgbwModeInfo.fgWpath = false;
      rP1CamInfo->base->rMapping_Info_with_sys_info.mapping_info.eStage =
          NSIspTuning::EStage_P1_RGBWM;
      rP1CamInfo->base->rNdd_info.ndd_data.stage = NSIspTuning::EStage_P1_RGBWM;
    }
#endif

    ret |= v1::TuningControlFlow::updateDBKey(rP1CamInfo, m_tuningProvider);

    ret |= v1::TuningControlFlow::prepareTopControl(
        m_sensor_index, m_sensor_dev, m_user_id, v1_0::kIspPipe_Pass1,
        rP1CamInfo, reinterpret_cast<TopCtrlMgr*>(m_topctrlmgr.get()));

    ret |= m_tuning_flow_camsys->perframe(&tuning_buf, rP1CamInfo);

    // Get EXIF for CAMSYS
    if (p_return && p_return->exif.valid) {
      // set EXIF info
      v1::HalIspExif::getCamSysDebugInfo(m_sensor_index, m_sensor_dev,
                                         m_user_id, rP1CamInfo, p_return);
    }

    HALISP_TRACE_END();

    {
      ISPHAL_CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                        "getCamSysMetaTuning Postprocess", 2000,
                                        2000, "HalISP", IS_BUILD_USER);

      // read back tuning buffer for p1
      uint32_t read_meta =
          mtk::isphal::GET_PROP("vendor.isphal.read.camsys.meta",
                                0);  // 1: enable, 0: disable

      if (read_meta) {
        char outName2[128] = "";
        if (snprintf(outName2, sizeof(outName2),
                     "/data/vendor/camera_dump/tuning_P1.meta") >= 0) {
          FILE* pFile2;

          pFile2 = fopen(outName2, "r");
          if (pFile2 != NULL) {
            if (fread(static_cast<void*>(reg_out), sizeof(uint8_t),
                      sizeof(mtk_cam_uapi_meta_raw_stats_cfg),
                      pFile2) != sizeof(mtk_cam_uapi_meta_raw_stats_cfg)) {
              HAL_LLSUE1("fread fail");
            }
            ISPHAL_FCLOSE(pFile2);
          } else {
            HAL_LLSUE1("can not fopen for p1 tuning (read)");
          }
        }
      }

      // dump tuning buffer for p1
      uint32_t dump_meta =
          mtk::isphal::GET_PROP("vendor.isphal.dump.camsys.meta",
                                0);  // 1: enable, 0: disable

      if (dump_meta) {
        char outName2[128] = "";
        if (snprintf(outName2, sizeof(outName2),
                     "/data/vendor/camera_dump/tuning_%lu_%u_%d_%d.p1_meta",
                     m_sensor_dev,
                     static_cast<uint32_t>(tuning_param->magic_num),
                     halisp_magic1++,
                     tuning_param->cam_info->is_camsys_reprocess) >= 0) {
          FILE* pFile2;
          pFile2 = fopen(outName2, "w");
          if (pFile2 != NULL) {
            if (fwrite(static_cast<void*>(reg_out), sizeof(uint8_t),
                       sizeof(mtk_cam_uapi_meta_raw_stats_cfg),
                       pFile2) != sizeof(mtk_cam_uapi_meta_raw_stats_cfg)) {
              HAL_LLSUE1("fwrite size of p1_meta fail. (addr:%p, size:%lu)",
                         static_cast<void*>(reg_out),
                         sizeof(mtk_cam_uapi_meta_raw_stats_cfg));
            }
            ISPHAL_FCLOSE(pFile2);
          } else {
            HAL_LLSUE1("can not fopen for p1 tuning (write)");
          }
        }
      }

      // setup debug msg for p1
      if (m_i4LogEn & HALISP_LOG_GET_P1) {
        tuning_param->debugPreFix = "Calculate";
        printCamsysGetResult(tuning_param, p_return);
      }

      // summary adpater return value
      summaryReturnVal(rP1CamInfo);

      HALISP_TRACE_BEGIN("SETISPRESULT43A");

      int ret_3a =
          setISPResultTo3A(tuning_param->magic_num, m_sensor_index, rP1CamInfo);

      HALISP_TRACE_END();

      if (!ret_3a) {
        HAL_LLSUE1("ret_3a(%d)", ret_3a);
      }

      // push back caminfo to pool
      m_block_ctrl_handler.releaseControlList(p1_camInfo_list);
    }
    return 0;
  } else {
    return -1;
  }
}

int HalIspImp::reportStatus4CamSys(
    mtk::isphal::v1_0::TuningParamP1* tuning_param,
    mtk::isphal::v1_0::ReturnParamP1* p_return) {
  if (m_i4LogEn & HALISP_LOG_DEFAULT) {
    tuning_param->debugPreFix = "Notify";
    printCamsysGetResult(tuning_param, p_return);
  }

  setCamsysReportStatus(p_return->tuning_data);

  return 0;
}

int HalIspImp::getImgSysMetaTuning(
    mtk::isphal::v1_0::TuningParamDip* tuning_param,
    mtk::isphal::v1_0::TuningParamStage* tuning_param_stage,
    mtk::isphal::v1_0::ReturnParamDip* result_4_dip) {
  if ((tuning_param_stage->imgsys_info.size() !=
       tuning_param_stage->tuning_stat.size()) ||
      (tuning_param_stage->tuning_stat.size() !=
       result_4_dip->tuning_data.size()))
    return -1;

  mtk::isphal::v1_0::IspImgSysControl* imgsys_info;
  mtk::isphal::IspTuningBufferP2* tuning_data;
  const IspTuningStatisticsP2* tuning_stat;

  int batch_size = tuning_param_stage->imgsys_info.size();

  // get available caminfo from pre-alloc buffer pool
  std::vector<BlockControlDescriptor> p2_camInfo_list;

  bool block_control_ret =
      m_block_ctrl_handler.getControlList(batch_size, p2_camInfo_list);

  HAL_LLSUD2_IF((m_i4LogEn & HALISP_LOG_GET_P2) || (block_control_ret == false),
                "block control pool status is (%u) for p2",
                m_block_ctrl_handler.getDataSize());

  if (block_control_ret == false) {
    return -2;
  }

  // start batch loop here
  int batch_index = 0;
  {
    ISPHAL_CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                      "ImgSys Preprocess", 2000, 2000, "HalISP",
                                      IS_BUILD_USER);
    for (; batch_index < batch_size; batch_index++) {
      if (tuning_param_stage->is_bs[batch_index]) {
        HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_P2,
                      "Skip this stage(%d) due to bs hint",
                      tuning_param_stage->imgsys_info[batch_index]
                          ->rMapping_Info_with_sys_info.mapping_info.eStage);
        continue;
      }
      // select correct batch index
      imgsys_info = tuning_param_stage->imgsys_info[batch_index];
      tuning_stat = tuning_param_stage->tuning_stat[batch_index];
      tuning_data = result_4_dip->tuning_data[batch_index];

      HALISP_TRACE_BEGIN("CASTCAMINFO");

      IspBlockControl* rP2CamInfo = p2_camInfo_list[batch_index].control;

      // init buffer from pool
      rP2CamInfo->init(
          tuning_param->cam_info, imgsys_info, tuning_param->cam_info_3a,
          tuning_param->pModulesCtrl,
          reinterpret_cast<uint8_t*>(tuning_data->p2_meta_buffer.getVa()),
          tuning_data->p2_meta_buffer.getBufferSize());

      rP2CamInfo->i4CtrlStage = NSIspTuning::IDXCACHE_STAGE_P2;
      rP2CamInfo->bit_info.enable = tuning_param->bit_info.enable;
      rP2CamInfo->bit_info.hlr_bit = tuning_param->bit_info.hlr_bit;
      rP2CamInfo->bit_info.ltm_bit = tuning_param->bit_info.ltm_bit;

      rP2CamInfo->c3d_tbl_custom_enable =
        tuning_param->c3d_tbl_custom_enable;

      // setup meta from 3A
      rP2CamInfo->base_shading_table = tuning_param->shading_table;
      rP2CamInfo->base_shading_table_w = tuning_param->shading_table_w;
      rP2CamInfo->base_tsfso = tuning_param->tsfso;
      rP2CamInfo->tsfs_bit_depth = tuning_param->tsfs_bit_depth;
      rP2CamInfo->base_ltm_data = tuning_param->ltm_data;
      rP2CamInfo->ltm_data_size = tuning_param->ltm_data_size;
      rP2CamInfo->ltm_data_valid = tuning_param->ltm_data_valid;

      result_4_dip->exif.valid &= tuning_param->is_need_exif;

      if (result_4_dip->exif.valid) {
        // Setup ISP EXIF SW TAG Pointer
        AAA_DEBUG_INFO2_T& rDbgIspInfo = *reinterpret_cast<AAA_DEBUG_INFO2_T*>(
            &(result_4_dip->exif.data[0]));
        rP2CamInfo->pIspSwTags = reinterpret_cast<void*>(
            &rDbgIspInfo.rISPDebugInfo.debugInfo.tags[0]);

        // Setup LSC SW TAG Pointer
        AAA_DEBUG_INFO1_T& rDbg3AInfo = *reinterpret_cast<AAA_DEBUG_INFO1_T*>(
            &(tuning_param->exif_3a.data[0]));
        rP2CamInfo->pShadingDbgInfo = reinterpret_cast<void*>(
            &rDbg3AInfo.rShadigDebugInfo);
      }
      HALISP_TRACE_END();

      // set VHDR setting (must before updateDBKeyBy3AStatistics)
      setImgsysVHDRInfo(rP2CamInfo);

      // Capture use other ISO by MW hint in fake dol
      if (rP2CamInfo->base_imgsys->rMapping_Info_with_sys_info.mapping_info
                  .eAction == EAction_Capture) {
        if (rP2CamInfo->base->vhdr_fake_dol &&
            rP2CamInfo->base_imgsys->capture_iso_type != kP2_ISO_TYPE_NE) {
          AE_EXP_MODE_T capture_iso_exp_mode =
              rP2CamInfo->base_imgsys->capture_iso_type == kP2_ISO_TYPE_SE
                  ? AE_EXP_MODE_SE_T
                  : AE_EXP_MODE_ME_T;

          rP2CamInfo->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T] =
              rP2CamInfo->base->ae_info.exp_table.table[capture_iso_exp_mode];
          rP2CamInfo->base->ae_info.calc_table.table[AE_EXP_MODE_NE_T] =
              rP2CamInfo->base->ae_info.calc_table.table[capture_iso_exp_mode];

          HAL_LLSUD1("capture_iso_type(%d)",
                   rP2CamInfo->base_imgsys->capture_iso_type);
        }
        v1::TuningControlFlow::updateDBKeyBy3AStatistics(rP2CamInfo,
                                                         m_tuningProvider);
      }

      // get ResultInfo
      setupImgsysBlockControlByResultInfo(tuning_data, rP2CamInfo);

      // setup init port id for in image
      if (result_4_dip->raw_in_select.second != NULL) {
        (rP2CamInfo->base_port_select_info)[result_4_dip->raw_in_select.first] =
            result_4_dip->raw_in_select.second;
      }

      // setup init port id for out image
      if (result_4_dip->raw_out_select.second != NULL) {
        (rP2CamInfo
             ->base_port_select_info)[result_4_dip->raw_out_select.first] =
            result_4_dip->raw_out_select.second;
      }

      // Version of imgsys meta
      rP2CamInfo->base_imgsys->rNdd_info.ndd_data.version =
          (MTK_IMG_META_VERSION_MAJOR)*1000 + (MTK_IMG_META_VERSION_MINOR);

      // set meta buf common part
      result_4_dip->meta_size = sizeof(mtk_img_uapi_meta_raw_stats_cfg);

      setupImgSysBuf4FirmwareALG(tuning_stat, rP2CamInfo);

      // Set GMA tonemap curve
      if (rP2CamInfo->base->tone_map_mode == kToneMapModeMaual) {
        auto pGgmMgr = GgmMgr::getInstance(m_sensor_index, m_user_id);
        if (pGgmMgr) {
          pGgmMgr->setTonemapCurve_Red(
              rP2CamInfo->base->tone_map_curve.red,
              rP2CamInfo->base->tone_map_curve.red_Cnt);
          pGgmMgr->setTonemapCurve_Green(
              rP2CamInfo->base->tone_map_curve.green,
              rP2CamInfo->base->tone_map_curve.green_Cnt);
          pGgmMgr->setTonemapCurve_Blue(
              rP2CamInfo->base->tone_map_curve.blue,
              rP2CamInfo->base->tone_map_curve.blue_Cnt);
        }
      }
      HALISP_TRACE_BEGIN("P2_TOPNATMS");

      v1::TuningControlFlow::updateDBKey(rP2CamInfo, m_tuningProvider);

      v1::TuningControlFlow::prepareTopControl(
          m_sensor_index, m_sensor_dev, m_user_id, v1_0::kIspPipe_Pass2,
          rP2CamInfo, reinterpret_cast<TopCtrlMgr*>(m_topctrlmgr.get()));

#if EN_RGBWM_R1
      if ((rP2CamInfo->base_imgsys->rMapping_Info_with_sys_info.mapping_info
               .eAction == EAction_Capture) &&
          v1::TuningControlFlow::rgbw_w_path(rP2CamInfo)) {
        rP2CamInfo->base_imgsys->RgbwModeInfo.fgWpath = true;

        rP2CamInfo->base_ltm_data_w = tuning_param->ltm_data_w;
        rP2CamInfo->ltm_data_size_w = tuning_param->ltm_data_size_w;
        rP2CamInfo->ltm_data_valid_w = tuning_param->ltm_data_valid_w;
      }
#endif

      HALISP_TRACE_END();
    }
  }
  uint32_t fake_batch =
      mtk::isphal::GET_PROP("vendor.isphal.imgsys.batch.fake", 0);
  uint32_t force_batch =
      mtk::isphal::GET_PROP("vendor.isphal.imgsys.batch.force", 0);

  if ((tuning_param->is_batch == false || fake_batch) && !force_batch) {
    batch_index = 0;

    // select correct batch index
    imgsys_info = tuning_param_stage->imgsys_info[batch_index];
    tuning_stat = tuning_param_stage->tuning_stat[batch_index];
    tuning_data = result_4_dip->tuning_data[batch_index];

    IspBlockControl* rP2CamInfo = p2_camInfo_list[batch_index].control;

    TuningBuffer tuning_buf(reinterpret_cast<uint32_t*>((intptr_t)(
                                tuning_data->p2_meta_buffer.getVa())),
                            tuning_data->p2_meta_buffer.getBufferSize() / 4,
                            TuningBuffer::kUseAlais);

    // Calculate real register and get tuning buffer here
    HALISP_TRACE_BEGIN("P2_VLD");

    bool bTraw = rP2CamInfo->function_control.test(F_TOP_DB_MODULE_DMN_TRAW);
    bool bDip = rP2CamInfo->function_control.test(F_TOP_DB_MODULE_DMN_DIP);
    bool bPqDip = rP2CamInfo->function_control.test(F_TOP_DB_MODULE_DMN_PQDIP);
    bool bMe = rP2CamInfo->function_control.test(F_TOP_DB_MODULE_ME) ||
               rP2CamInfo->function_control.test(F_TOP_DB_MODULE_FWMM) ||
               rP2CamInfo->function_control.test(F_TOP_DB_MODULE_HWMM);
    bool bWpe = (tuning_data->wpe_info.size() > 0) ? 1 : 0;
    bool bDpe = rP2CamInfo->function_control.test(F_TOP_DB_MODULE_DVS) ||
                rP2CamInfo->function_control.test(F_TOP_DB_MODULE_DVP) ||
                rP2CamInfo->function_control.test(F_TOP_DB_MODULE_DVGF);

    // clear top control
    // no need to lock instance, they are thread safe function
    HALISP_TRACE_BEGIN("reset top");
    metabuf_utils::reset_top_control(
        reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
            tuning_data->p2_meta_buffer.getVa()));
    HALISP_TRACE_END();

    // set common part
    setupImgsysMetaBufCommonPart(*rP2CamInfo, tuning_data);

    HALISP_TRACE_BEGIN("WPE_VLD");

    if (bWpe) {
      m_WpeMtx.lock();
      m_tuning_flow_wpe->perframe(&tuning_buf, rP2CamInfo);
      m_WpeMtx.unlock();
    }

    HALISP_TRACE_END();

    HALISP_TRACE_BEGIN("TRAW_VLD");

    if (bTraw) {
      m_TrawMtx.lock();
      m_tuning_flow_traw->perframe(&tuning_buf, rP2CamInfo);
      m_TrawMtx.unlock();
    }

    HALISP_TRACE_END();

    HALISP_TRACE_BEGIN("DIP_VLD");

    if (bDip) {
      m_DipMtx.lock();
      m_tuning_flow_dip->perframe(&tuning_buf, rP2CamInfo);
      m_DipMtx.unlock();
    }

    HALISP_TRACE_END();

    HALISP_TRACE_BEGIN("PQDIP_VLD");

    if (bPqDip) {
      m_PqDipMtx.lock();
      m_tuning_flow_pqdip->perframe(&tuning_buf, rP2CamInfo);
      m_PqDipMtx.unlock();
    }

    HALISP_TRACE_END();

    HALISP_TRACE_BEGIN("ME_VLD");

    if (bMe) {
      m_MeMtx.lock();
      m_tuning_flow_me->perframe(&tuning_buf, rP2CamInfo);
      m_MeMtx.unlock();
    }

    HALISP_TRACE_END();

    HALISP_TRACE_BEGIN("DPE_VLD");

    if (bDpe) {
      m_DpeMtx.lock();
      m_tuning_flow_dpe->perframe(&tuning_buf, rP2CamInfo);
      m_DpeMtx.unlock();
    }

    HALISP_TRACE_END();

    HALISP_TRACE_END();
  } else {
    // body of batch mode
    std::vector<IspBlockControl*> rP2CamInfo_list;
    std::vector<TuningBuffer> tuning_buf_list;

    rP2CamInfo_list.reserve(batch_size);
    tuning_buf_list.reserve(batch_size);

    bool bTraw = false;
    bool bDip = false;
    bool bPqDip = false;
    bool bMe = false;
    bool bWpe = false;
    bool bDpe = false;

    for (batch_index = 0; batch_index < batch_size; batch_index++) {
      if (tuning_param_stage->is_bs[batch_index]) {
        continue;
      }
      IspBlockControl* rP2CamInfo = p2_camInfo_list[batch_index].control;

      rP2CamInfo_list.push_back(rP2CamInfo);

      // clear top control
      metabuf_utils::reset_top_control(
          reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
              result_4_dip->tuning_data[batch_index]->p2_meta_buffer.getVa()));

      // set common part
      setupImgsysMetaBufCommonPart(*rP2CamInfo,
                                   result_4_dip->tuning_data[batch_index]);

      TuningBuffer tuning_buf(
          reinterpret_cast<uint32_t*>((intptr_t)(
              result_4_dip->tuning_data[batch_index]->p2_meta_buffer.getVa())),
          result_4_dip->tuning_data[batch_index]
                  ->p2_meta_buffer.getBufferSize() /
              4,
          TuningBuffer::kUseAlais);

      tuning_buf_list.push_back(tuning_buf);

      bTraw |= rP2CamInfo->function_control.test(F_TOP_DB_MODULE_DMN_TRAW);
      bDip |= rP2CamInfo->function_control.test(F_TOP_DB_MODULE_DMN_DIP);
      bPqDip |= rP2CamInfo->function_control.test(F_TOP_DB_MODULE_DMN_PQDIP);
      bMe |= rP2CamInfo->function_control.test(F_TOP_DB_MODULE_ME) ||
             rP2CamInfo->function_control.test(F_TOP_DB_MODULE_FWMM) ||
             rP2CamInfo->function_control.test(F_TOP_DB_MODULE_HWMM);
      bWpe |=
          (result_4_dip->tuning_data[batch_index]->wpe_info.size() > 0) ? 1 : 0;
      bDpe = rP2CamInfo->function_control.test(F_TOP_DB_MODULE_DVS) ||
             rP2CamInfo->function_control.test(F_TOP_DB_MODULE_DVP) ||
             rP2CamInfo->function_control.test(F_TOP_DB_MODULE_DVGF);
    }

    // Calculate real register and get tuning buffer here
    HALISP_TRACE_BEGIN("P2_VLD");

    HALISP_TRACE_BEGIN("WPE_VLD");

    if (bWpe) {
      m_WpeMtx.lock();
      m_tuning_flow_wpe->batchframe(tuning_buf_list, rP2CamInfo_list);
      m_WpeMtx.unlock();
    }

    HALISP_TRACE_END();

    HALISP_TRACE_BEGIN("TRAW_VLD");

    if (bTraw) {
      m_TrawMtx.lock();
      m_tuning_flow_traw->batchframe(tuning_buf_list, rP2CamInfo_list);
      m_TrawMtx.unlock();
    }

    HALISP_TRACE_END();

    HALISP_TRACE_BEGIN("DIP_VLD");

    if (bDip) {
      m_DipMtx.lock();
      m_tuning_flow_dip->batchframe(tuning_buf_list, rP2CamInfo_list);
      m_DipMtx.unlock();
    }

    HALISP_TRACE_END();

    HALISP_TRACE_BEGIN("PQDIP_VLD");

    if (bPqDip) {
      m_PqDipMtx.lock();
      m_tuning_flow_pqdip->batchframe(tuning_buf_list, rP2CamInfo_list);
      m_PqDipMtx.unlock();
    }

    HALISP_TRACE_END();

    HALISP_TRACE_BEGIN("ME_VLD");

    if (bMe) {
      m_MeMtx.lock();
      m_tuning_flow_me->batchframe(tuning_buf_list, rP2CamInfo_list);
      m_MeMtx.unlock();
    }

    HALISP_TRACE_END();

    HALISP_TRACE_BEGIN("DPE_VLD");

    if (bDpe) {
      m_DpeMtx.lock();
      m_tuning_flow_dpe->batchframe(tuning_buf_list, rP2CamInfo_list);
      m_DpeMtx.unlock();
    }

    HALISP_TRACE_END();

    HALISP_TRACE_END();
  }

  {
    ISPHAL_CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                      "ImgSys Postprocess", 2000, 2000,
                                      "HalISP", IS_BUILD_USER);
    for (batch_index = 0; batch_index < batch_size; batch_index++) {
      if (tuning_param_stage->is_bs[batch_index]) {
        continue;
      }
      // select correct batch index
      tuning_stat = tuning_param_stage->tuning_stat[batch_index];
      tuning_data = result_4_dip->tuning_data[batch_index];

      IspBlockControl* rP2CamInfo = p2_camInfo_list[batch_index].control;

      // set meta buf common part
      auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
          tuning_data->p2_meta_buffer.getVa());

      // 1: enable, 0: disable
      uint32_t dump_meta =
          mtk::isphal::GET_PROP("vendor.isphal.dump.imgsys.meta", 0);

      if (dump_meta) {
        char outName2[128] = "";
        if (snprintf(outName2, sizeof(outName2),
                     "/data/vendor/camera_dump/tuning_%lu_%u_%d.p2_meta",
                     m_sensor_dev,
                     static_cast<uint32_t>(tuning_param->cam_info->u8Id),
                     halisp_magic2++) >= 0) {
          FILE* pFile2;

          pFile2 = fopen(outName2, "w");
          if (pFile2 != NULL) {
            if (fwrite(static_cast<void*>(reg_out), sizeof(uint8_t),
                       sizeof(mtk_img_uapi_meta_raw_stats_cfg),
                       pFile2) != sizeof(mtk_cam_uapi_meta_raw_stats_cfg)) {
              HAL_LLSUE1("fwrite size of p2_meta fail. (addr:%p, size:%lu)",
                         static_cast<void*>(reg_out),
                         sizeof(mtk_cam_uapi_meta_raw_stats_cfg));
            }
            ISPHAL_FCLOSE(pFile2);
          } else {
            HAL_LLSUE1("can not fopen for p1 tuning (write)");
          }
        }
      }

      // Get GMA tonemap curve
      if (rP2CamInfo->base->tone_map_mode == kToneMapModeMaual ||
          m_i4PerframeUpdateToneCurveEn) {
        auto pGgmMgr = GgmMgr::getInstance(m_sensor_index, m_user_id);
        if (pGgmMgr) {
          pGgmMgr->getTonemapCurve_Red(result_4_dip->tone_map_curve.red);
          pGgmMgr->getTonemapCurve_Green(result_4_dip->tone_map_curve.green);
          pGgmMgr->getTonemapCurve_Blue(result_4_dip->tone_map_curve.blue);
        }
      }

      // debug info
      if (result_4_dip->exif.valid) {
        HALISP_TRACE_BEGIN("EXIF");

        v1::HalIspExif::getImgSysDebugInfo(m_sensor_index, m_sensor_dev,
                                           m_user_id, rP2CamInfo, result_4_dip);

        HALISP_TRACE_END();
      }

      // For AE Real Time Viewer
      if (m_i4AeRtvEn)
        setAeRtvHdrIso(rP2CamInfo);

      // summary adpater return value
      summaryReturnVal(rP2CamInfo);
    }

    if (m_i4LogEn & HALISP_LOG_DEFAULT)
      printImgsysGetResult(tuning_param, tuning_param_stage, result_4_dip);

    // push back caminfo to pool
    m_block_ctrl_handler.releaseControlList(p2_camInfo_list);
  }
  return 0;
}

int HalIspImp::sendIspCtrl(kISPCtrl_HalIsp_T eISPCtrl,
                           intptr_t iArg1,
                           uint32_t sizeArg1,
                           intptr_t iArg2,
                           uint32_t sizeArg2) {
  switch (eISPCtrl) {
    case kISPCtrl_HalIsp_GetLCEGain:
      m_tuning_flow_dip->sendIspCtrl(eISPCtrl, iArg1, sizeArg1, iArg2,
                                     sizeArg2);
      break;
    case kISPCtrl_HalIsp_GetCustomTncGain:
      m_tuning_flow_dip->sendIspCtrl(eISPCtrl, iArg1, sizeArg1, iArg2,
                                     sizeArg2);
      break;
    case kISPCtrl_HalIsp_GetAOVTuning:
      m_tuning_flow_camsys->sendIspCtrl(eISPCtrl, iArg1, sizeArg1, iArg2,
                                        sizeArg2);
      break;
    case kISPCtrl_HalIsp_GetAOVTuningSize:
      m_tuning_flow_camsys->sendIspCtrl(eISPCtrl, iArg1, sizeArg1, iArg2,
                                        sizeArg2);
      break;
    default:

      HAL_LLSUD1("All backdoor function deprecated(%d)", eISPCtrl);
      return -ENOTSUP;
  }
  return 0;
}

bool HalIspImp::setupCamsysBlockControlByResultInfo(
    mtk::isphal::IspTuningBufferP1* tuning_data,
    IspBlockControl* ctrl) {
  int force_iso = mtk::isphal::GET_PROP("vendor.debug.hhhhhh.cache_iso",
                                        100);  // 0: enable, 1: disable
  if (force_iso != 100)
    ctrl->system_info.iso = force_iso;
  else
    ctrl->system_info.iso = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value;

  ctrl->system_info.ct = ctrl->base->awb_info.cct;
  ctrl->system_info.lv = ctrl->base->ae_info.isp_data.i4RealLightValue_x10;
  ctrl->system_info.zoomx100 = ctrl->base->i4ZoomRatio_x100;

  mcam::Dataspace in_data_space = tuning_data->in_image.first.getColorSpace();
  mtk::isphal::ImageDomain in_format =
    tuning_data->in_image.first.getImageDomain();
  ctrl->in_color_space.push_back(std::make_pair(in_data_space, in_format));

  for (auto& image_dec : tuning_data->out_image) {
    mcam::Dataspace out_data_space = image_dec.first.getColorSpace();
    mtk::isphal::ImageDomain out_format = image_dec.first.getImageDomain();
    ctrl->out_color_space.push_back(std::make_pair(out_data_space, out_format));
    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_P1,
                  "Color space for P1 out %x format %d port %d",
                  out_data_space, out_format, image_dec.second);
  }

  HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_P1,
                "Color space for P1 in %x format %d port %d",
                in_data_space, in_format, tuning_data->in_image.second);
  return true;
}

bool HalIspImp::setupImgsysBlockControlByResultInfo(
    mtk::isphal::IspTuningBufferP2* tuning_data,
    IspBlockControl* ctrl) {
  const std::vector<PQInfo>& pq_info = tuning_data->pq_info;
  const std::vector<WPEInfo>& wpe_info = tuning_data->wpe_info;

  int pq_size = pq_info.size();
  int wpe_size = wpe_info.size();

  ctrl->all_pq_info.port_info[0].is_valid = false;
  ctrl->all_pq_info.port_info[0].serial_id = 0;
  ctrl->all_pq_info.port_info[1].is_valid = false;
  ctrl->all_pq_info.port_info[1].serial_id = 0;

  ctrl->all_wpe_info.port_info[0].is_valid = false;
  ctrl->all_wpe_info.port_info[1].is_valid = false;
  ctrl->all_wpe_info.port_info[2].is_valid = false;

  int force_iso = mtk::isphal::GET_PROP("vendor.debug.hhhhhh.cache_iso",
                                        100);  // 0: enable, 1: disable
  if (force_iso != 100)
    ctrl->system_info.iso = force_iso;
  else
    ctrl->system_info.iso = ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value;

  int msyuv_mode = 0;  // 0: MFNR, 1: MCNR, 2: LPNR
  if (ctrl->base_imgsys->tnr_fw_config.frameTotal) {
    msyuv_mode = 0;
  } else {
    if (ctrl->base_imgsys->is_capture)
      msyuv_mode = 2;
    else
      msyuv_mode = 1;
  }

  ctrl->system_info.ct = ctrl->base->awb_info.cct;
  ctrl->system_info.lv = ctrl->base->ae_info.isp_data.i4RealLightValue_x10;
  ctrl->system_info.zoomx100 = ctrl->base->i4ZoomRatio_x100;
  ctrl->system_info.ds_mode = ctrl->base_imgsys->ds_mode;
  ctrl->system_info.msyuv_mode = msyuv_mode;
  ctrl->system_info.scaleIndex = ctrl->base_imgsys->tnr_fw_config.scaleIndex;

  if (pq_size > 2 || pq_size < 0) {
    HAL_LLSUE1("PQInfo size error size(%d)", pq_size);
  } else if (pq_size != 0) {
    // get ndd layer for avoiding .ispinfo name duplicate
    ctrl->base_imgsys->rNdd_info.ndd_data.layer = pq_info[0].ndd_layer;

    for (int i = 0; i < pq_size; ++i) {
      const mtk::isphal::PQInfo& mw_pq_info = pq_info[i];
      ctrl->all_pq_info.port_info[i].serial_id = mw_pq_info.serial_id;
      HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_P2,
                    "PQ info (%d, serial id: %d, ctrl: %d)", i,
                    mw_pq_info.serial_id, mw_pq_info.ctrl);

      if (mw_pq_info.ctrl == mtk::isphal::kIspPQControlModeAuto) {
        ctrl->all_pq_info.port_info[i].is_valid = true;
        ctrl->all_pq_info.port_info[i].active_tcc = mw_pq_info.active_tcc;
        ctrl->all_pq_info.port_info[i].ratio =
            100 * std::min(static_cast<float>(mw_pq_info.OutSize.width) /
                               static_cast<float>(mw_pq_info.CropSize.width),
                           static_cast<float>(mw_pq_info.OutSize.height) /
                               static_cast<float>(mw_pq_info.CropSize.height));
      } else if (mw_pq_info.ctrl == mtk::isphal::kIspPQControlModeOff) {
        HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_P2,
                      "PQInfo force off size/index(%d/%d)", pq_size, i);
      } else {
        HAL_LLSUE1("undefined PQControl enum");
      }
    }
  }

  for (uint32_t i = 0; i < wpe_size; i++) {
    if ((wpe_info[i].buf_id >= 0) && (wpe_info[i].buf_id < 3)) {
      ctrl->all_wpe_info.port_info[wpe_info[i].buf_id].is_valid = true;
      ctrl->all_wpe_info.port_info[wpe_info[i].buf_id].is_motion =
          wpe_info[i].is_motion;
    } else {
      HAL_LLSUE1("Illegal wpe index");
    }
    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_P2,
                  "WPE info (%u, id: %d, motion: %d)", i, wpe_info[i].buf_id,
                  wpe_info[i].is_motion);
  }

  // setup color space for in/out image
  {
    mcam::Dataspace in_data_space = tuning_data->in_image.first.getColorSpace();
    mtk::isphal::ImageDomain in_format =
      tuning_data->in_image.first.getImageDomain();
    ctrl->in_color_space.push_back(std::make_pair(in_data_space, in_format));

    for (auto& image_dec : tuning_data->out_image) {
      mcam::Dataspace out_data_space = image_dec.first.getColorSpace();
      mtk::isphal::ImageDomain out_format = image_dec.first.getImageDomain();
      ctrl->out_color_space.push_back(std::make_pair(out_data_space,
                                                     out_format));
      HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_P2,
                    "Color space for P2 out %x fotmat %d port %d",
                    out_data_space, out_format, image_dec.second);
    }

    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_P2,
                  "Color space for P2 in %x fotmat %d port %d",
                  in_data_space, in_format, tuning_data->in_image.second);
  }


  // setup init bit depth for output image
  for (auto& img_pair : tuning_data->out_image) {
    ctrl->bitdepth_map[img_pair.second] = img_pair.first.getBitDepth();
  }

  ctrl->base_imgsys->rCropRzInfo.bP1_FullSize =
      (tuning_data->p2In_p1Src_CropRzinfo.out_size.width == 0) ||
      (tuning_data->p2In_p1Src_CropRzinfo.out_size.height == 0) ||
      (tuning_data->p2In_p1Src_CropRzinfo.out_size.width ==
           ctrl->base->rCropRzInfo.sTGout.width() &&
       tuning_data->p2In_p1Src_CropRzinfo.out_size.height ==
           ctrl->base->rCropRzInfo.sTGout.height());

  if (ctrl->base_imgsys->rCropRzInfo.bP1_FullSize) {
    mtk::isphal::Rectangle p1_CropInfo(0, 0,
                                       ctrl->base->rCropRzInfo.sTGout.width(),
                                       ctrl->base->rCropRzInfo.sTGout.height());
    ctrl->base_imgsys->rCropRzInfo.rP1_Crop = p1_CropInfo;

    mtk::isphal::Size p1_OutSize(ctrl->base->rCropRzInfo.sTGout.width(),
                                 ctrl->base->rCropRzInfo.sTGout.height());
    ctrl->base_imgsys->rCropRzInfo.rP1_OutSize = p1_OutSize;
  } else {
    mtk::isphal::Rectangle p1_CropInfo(
        tuning_data->p2In_p1Src_CropRzinfo.crop_ofst.width,
        tuning_data->p2In_p1Src_CropRzinfo.crop_ofst.height,
        tuning_data->p2In_p1Src_CropRzinfo.crop_size.width,
        tuning_data->p2In_p1Src_CropRzinfo.crop_size.height);
    ctrl->base_imgsys->rCropRzInfo.rP1_Crop = p1_CropInfo;

    mtk::isphal::Size p1_OutSize(
        tuning_data->p2In_p1Src_CropRzinfo.out_size.width,
        tuning_data->p2In_p1Src_CropRzinfo.out_size.height);
    ctrl->base_imgsys->rCropRzInfo.rP1_OutSize = p1_OutSize;
  }

  return true;
}

inline static mtk::hal3a::mtk_3a_area _clipArea(
    const MINT32 i4TgWidth,
    const MINT32 i4TgHeight,
    const mtk::hal3a::mtk_3a_area& area) {
  if (area.left == 0 && area.top == 0 && area.right == 0 && area.bottom == 0) {
    return area;
  }
  if (i4TgWidth == 0 && i4TgHeight == 0) {
    return area;
  }
  mtk::hal3a::mtk_3a_area rOut;
  MINT32 i4AreaWidth = area.right - area.left;
  MINT32 i4AreaHeight = area.bottom - area.top;
  MINT32 xOffset = 0;
  MINT32 yOffset = 0;

  if (i4AreaWidth > i4TgWidth)
    xOffset = (i4AreaWidth - i4TgWidth) / 2;
  if (i4AreaHeight > i4TgHeight)
    yOffset = (i4AreaHeight - i4TgHeight) / 2;

  rOut.left = area.left + xOffset;
  rOut.top = area.top + yOffset;
  rOut.right = area.right - xOffset;
  rOut.bottom = area.bottom - yOffset;
  rOut.weight = area.weight;

  return rOut;
}

bool HalIspImp::setFDInfo2Ctrl(IspPerframeControl& rP1CamInfo, void* prFaces) {
  if (rP1CamInfo.fgFDEnable) {
    auto pFaces = reinterpret_cast<MtkCameraFaceMetadata*>(prFaces);
    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_FD, "faceMagicNo(%d), faceNum(%d)",
                  pFaces->magicNo, pFaces->number_of_faces);

    memset(&rP1CamInfo.rFdInfo, 0, sizeof(isphal::CAMERA_TUNING_FD_INFO_T));
    rP1CamInfo.rFdInfo.FD_magicNo = pFaces->magicNo;
    rP1CamInfo.rFdInfo.FaceNum = pFaces->number_of_faces;
    static_assert(sizeof(pFaces->YUVsts) <= sizeof(rP1CamInfo.rFdInfo.YUVsts),
                  "face struct YUVsts size error");
    static_assert(sizeof(pFaces->GenderLabel) <=
                      sizeof(rP1CamInfo.rFdInfo.fld_GenderLabel),
                  "face struct fld_GenderLabel size error");
    static_assert(sizeof(pFaces->fld_GenderInfo) <=
                      sizeof(rP1CamInfo.rFdInfo.fld_GenderInfo),
                  "face struct fld_GenderInfo size error");
    static_assert(sizeof(pFaces->fld_rop) <= sizeof(rP1CamInfo.rFdInfo.fld_rop),
                  "face struct fld_rop size error");

    memcpy(&(rP1CamInfo.rFdInfo.YUVsts), &(pFaces->YUVsts),
           sizeof(pFaces->YUVsts));
    memcpy(&(rP1CamInfo.rFdInfo.fld_GenderLabel), &(pFaces->GenderLabel),
           sizeof(pFaces->GenderLabel));
    memcpy(&(rP1CamInfo.rFdInfo.fld_GenderInfo), &(pFaces->fld_GenderInfo),
           sizeof(pFaces->fld_GenderInfo));
    memcpy(&(rP1CamInfo.rFdInfo.fld_rop), &(pFaces->fld_rop),
           sizeof(pFaces->fld_rop));
    memcpy(&(rP1CamInfo.rFdInfo.Landmark_CV), &(pFaces->fa_cv),
           sizeof(pFaces->fa_cv));

    rP1CamInfo.rFdInfo.GenderNum = pFaces->genderNum;
    rP1CamInfo.rFdInfo.LandmarkNum = pFaces->poseNum;

    // FD TCY
    rP1CamInfo.rFdInfo.tcy_index = pFaces->tcy_index;
    rP1CamInfo.rFdInfo.tcy_uv_gain = pFaces->tcy_uv_gain;
    memcpy(&(rP1CamInfo.rFdInfo.tcy_y_curve), &(pFaces->tcy_y_curve),
           sizeof(pFaces->tcy_y_curve));

    if (rP1CamInfo.rFdInfo.FaceNum != 0) {
      // calculate face TG size
      int i = 0;
      mtk::hal3a::mtk_3a_area area = {};

      for (i = 0; i < rP1CamInfo.rFdInfo.FaceNum; i++) {
        rP1CamInfo.rFdInfo.fld_rip[i] = pFaces->posInfo[i].rip_dir;

        // face
        area.left = pFaces->faces[i].rect[0];    // Left
        area.top = pFaces->faces[i].rect[1];     // Top
        area.right = pFaces->faces[i].rect[2];   // Right
        area.bottom = pFaces->faces[i].rect[3];  // Bottom
        area.weight = 0;

        area = _clipArea(rP1CamInfo.rCropRzInfo.sTGout.width(),
                         rP1CamInfo.rCropRzInfo.sTGout.height(), area);
        HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_FD,
                      "After _transformArea x0(%d), y0(%d), x1(%d), y1(%d)",
                      area.left, area.top, area.right, area.bottom);
        rP1CamInfo.rFdInfo.rect[i][0] = area.left;
        rP1CamInfo.rFdInfo.rect[i][1] = area.top;
        rP1CamInfo.rFdInfo.rect[i][2] = area.right;
        rP1CamInfo.rFdInfo.rect[i][3] = area.bottom;

        // face without smooth
        area.left = pFaces->faces_origin[i].rect[0];    // Left
        area.top = pFaces->faces_origin[i].rect[1];     // Top
        area.right = pFaces->faces_origin[i].rect[2];   // Right
        area.bottom = pFaces->faces_origin[i].rect[3];  // Bottom
        area.weight = 0;

        area = _clipArea(rP1CamInfo.rCropRzInfo.sTGout.width(),
                         rP1CamInfo.rCropRzInfo.sTGout.height(), area);
        HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_FD,
                      "After _transformArea x0(%d), y0(%d), x1(%d), y1(%d)",
                      area.left, area.top, area.right, area.bottom);
        rP1CamInfo.rFdInfo.rect_origin[i][0] = area.left;
        rP1CamInfo.rFdInfo.rect_origin[i][1] = area.top;
        rP1CamInfo.rFdInfo.rect_origin[i][2] = area.right;
        rP1CamInfo.rFdInfo.rect_origin[i][3] = area.bottom;

        if (pFaces->fa_cv[i] > 0) {  // 0 is invalid value
          // left eye
          area.left = pFaces->leyex0[i];    // Left
          area.top = pFaces->leyey0[i];     // Top
          area.right = pFaces->leyex1[i];   // Right
          area.bottom = pFaces->leyey1[i];  // Bottom

          area = _clipArea(rP1CamInfo.rCropRzInfo.sTGout.width(),
                           rP1CamInfo.rCropRzInfo.sTGout.height(), area);
          rP1CamInfo.rFdInfo.Face_Leye[i][0] = area.left;
          rP1CamInfo.rFdInfo.Face_Leye[i][1] = area.top;
          rP1CamInfo.rFdInfo.Face_Leye[i][2] = area.right;
          rP1CamInfo.rFdInfo.Face_Leye[i][3] = area.bottom;

          // right eye
          area.left = pFaces->reyex0[i];    // Left
          area.top = pFaces->reyey0[i];     // Top
          area.right = pFaces->reyex1[i];   // Right
          area.bottom = pFaces->reyey1[i];  // Bottom

          area = _clipArea(rP1CamInfo.rCropRzInfo.sTGout.width(),
                           rP1CamInfo.rCropRzInfo.sTGout.height(), area);
          rP1CamInfo.rFdInfo.Face_Reye[i][0] = area.left;
          rP1CamInfo.rFdInfo.Face_Reye[i][1] = area.top;
          rP1CamInfo.rFdInfo.Face_Reye[i][2] = area.right;
          rP1CamInfo.rFdInfo.Face_Reye[i][3] = area.bottom;
        }
      }

      if (m_i4LogEn & HALISP_LOG_SET_FD) {
        HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_FD, "fld_GenderLabel: %d ",
                      rP1CamInfo.rFdInfo.fld_GenderLabel[i]);
        for (int j = 0; j < 5; j++) {
          HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_FD,
                        "faceNum(%d), rP1CamInfo.rFdInfo.YUVsts[%d][%d]: %d ",
                        rP1CamInfo.rFdInfo.FaceNum, i, j,
                        rP1CamInfo.rFdInfo.YUVsts[i][j]);
        }
      }

#ifdef NVRAM_ISP_REGS_FACEDETECTION_GROUP_NUM
      for (uint32_t group_index = 0;
           group_index < NVRAM_ISP_REGS_FACEDETECTION_GROUP_NUM;
           group_index++) {
        rP1CamInfo.rMapping_Info_with_sys_info.mapping_info
            .eFaceDetection[group_index] = EFaceDetection_Yes;
      }
#else
      rP1CamInfo.rMapping_Info_with_sys_info.mapping_info.eFaceDetection =
          EFaceDetection_Yes;
#endif

      HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_FD, "EFaceDetection_Yes");
    } else {
#ifdef NVRAM_ISP_REGS_FACEDETECTION_GROUP_NUM
      for (uint32_t group_index = 0;
           group_index < NVRAM_ISP_REGS_FACEDETECTION_GROUP_NUM;
           group_index++) {
        rP1CamInfo.rMapping_Info_with_sys_info.mapping_info
            .eFaceDetection[group_index] = EFaceDetection_No;
      }
#else
      rP1CamInfo.rMapping_Info_with_sys_info.mapping_info.eFaceDetection =
          EFaceDetection_No;
#endif

      HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_FD, "EFaceDetection_No");
    }

    if (pFaces->FDResultDomain == P2F0_AFTER_WARP) {
      rP1CamInfo.rFdInfo.bAfterWarping = true;
    }

    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_FD,
                  "FDResultDomain(%d), rFdInfo.bAfterWarping(%d)",
                  pFaces->FDResultDomain, rP1CamInfo.rFdInfo.bAfterWarping);
  } else {
    memset(&(rP1CamInfo.rFdInfo), 0, sizeof(isphal::CAMERA_TUNING_FD_INFO_T));
  }
  return true;
}

bool HalIspImp::setupImgsysMetaBufCommonPart(
    const IspBlockControl& ctrl,
    mtk::isphal::IspTuningBufferP2* tuning_data) {
  uint32_t disableTraw = mtk::isphal::GET_PROP("vendor.isp.traw.disable",
                                               0);  // 0: enable, 1: disable

  uint32_t disableDip = mtk::isphal::GET_PROP("vendor.isp.dip.disable",
                                              0);  // 0: enable, 1: disable

  uint32_t disablePqdip = mtk::isphal::GET_PROP("vendor.isp.pqdip.disable",
                                                0);  // 0: enable, 1: disable

  uint32_t disableMe = mtk::isphal::GET_PROP("vendor.isp.me.disable",
                                             0);  // 0: enable, 1: disable

  bool bTraw =
      (ctrl.function_control.test(F_TOP_DB_MODULE_DMN_TRAW) && !disableTraw);
  bool bDip =
      (ctrl.function_control.test(F_TOP_DB_MODULE_DMN_DIP) && !disableDip);
  bool bPqDip =
      (ctrl.function_control.test(F_TOP_DB_MODULE_DMN_PQDIP) && !disablePqdip);
  bool bMe = (ctrl.function_control.test(F_TOP_DB_MODULE_ME) && !disableMe);
  bool bWpe = (tuning_data->wpe_info.size() > 0) ? 1 : 0;

  mtk_img_uapi_meta_raw_stats_cfg* reg_out =
      reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
          tuning_data->p2_meta_buffer.getVa());

  reg_out->prot.traw_tuning_enable = bTraw;
  reg_out->prot.dip_tuning_enable = bDip;
  reg_out->prot.pq_dip_tuning_enable = bPqDip;
  reg_out->prot.me_e1_enable = bMe;

  // common
  reg_out->meta_size = sizeof(mtk_img_uapi_meta_raw_stats_cfg);
  reg_out->sensor_param.sensor_device = m_sensor_dev;
  reg_out->sensor_param.sensor_index = m_sensor_index;
  reg_out->sensor_param.sensor_mode =
      ctrl.base_imgsys->rMapping_Info_with_sys_info.mapping_info.eSensorMode;
  reg_out->sensor_param.tg_width = ctrl.base->rCropRzInfo.sTGout.width();
  reg_out->sensor_param.tg_height = ctrl.base->rCropRzInfo.sTGout.height();

  HALISP_ASSERT((reg_out->sensor_param.tg_width != 0) &&
                    (reg_out->sensor_param.tg_height != 0),
                "tg_width(%d) or tg_height(%d) equal to zero",
                reg_out->sensor_param.tg_width,
                reg_out->sensor_param.tg_height);

  if (bTraw || bDip || bPqDip || bMe) {
    // P1 Crop/ Resize Infomation
    reg_out->prot.p1_crop_resize_param.is_enable =
        !ctrl.base_imgsys->rCropRzInfo.bP1_FullSize;
    reg_out->prot.p1_crop_resize_param.p1_output_width =
        ctrl.base_imgsys->rCropRzInfo.rP1_OutSize.width();
    reg_out->prot.p1_crop_resize_param.p1_output_height =
        ctrl.base_imgsys->rCropRzInfo.rP1_OutSize.height();

    if (reg_out->prot.p1_crop_resize_param.is_enable) {
      reg_out->prot.p1_crop_resize_param.crop_input_width =
          ctrl.base->rCropRzInfo.sTGout.width();
      reg_out->prot.p1_crop_resize_param.crop_input_height =
          ctrl.base->rCropRzInfo.sTGout.height();
      reg_out->prot.p1_crop_resize_param.crop_output_width =
          ctrl.base_imgsys->rCropRzInfo.rP1_Crop.size().width();
      reg_out->prot.p1_crop_resize_param.crop_output_height =
          ctrl.base_imgsys->rCropRzInfo.rP1_Crop.size().height();
      reg_out->prot.p1_crop_resize_param.crop_start_ofst_x =
          ctrl.base_imgsys->rCropRzInfo.rP1_Crop.pos().x();
      reg_out->prot.p1_crop_resize_param.crop_start_ofst_y =
          ctrl.base_imgsys->rCropRzInfo.rP1_Crop.pos().y();
      HALISP_ASSERT(
          (reg_out->prot.p1_crop_resize_param.crop_output_height != 0) &&
              (reg_out->prot.p1_crop_resize_param.crop_output_width != 0),
          "crop_width(%d) or crop_height(%d) equal to zero",
          reg_out->prot.p1_crop_resize_param.crop_output_width,
          reg_out->prot.p1_crop_resize_param.crop_output_height);
    }
  }

  if (bPqDip) {
    reg_out->prot.pq_serial_num_param.serial_num_p1a =
        ctrl.all_pq_info.port_info[0].serial_id;
    reg_out->prot.pq_serial_num_param.serial_num_p1b =
        ctrl.all_pq_info.port_info[1].serial_id;
  }

  if (ctrl.base_imgsys->mcnrIspInfo.INLINE_WARP) {
    // Struct check
    static_assert((sizeof(struct mtk_img_uapi_warping_param_prot) ==
                   sizeof(struct mtk::isphal::WarpingParam)),
                  "invalid structure size wrapping param");

    // update Wrapping info for imgsys
    memcpy(&reg_out->prot.warping_param, &ctrl.base_imgsys->rWarpingInfo,
           sizeof(struct mtk_img_uapi_warping_param_prot));
  } else {
    reg_out->prot.warping_param.CRT_EN = 0;
  }

  if (bTraw) {
    reg_out->lsc_param.lsci_buf.offset =
        sizeof(mtk_img_uapi_meta_raw_stats_cfg);
    reg_out->lsc_param.lsci_buf.size = MTK_IMG_LSCI_TABLE_SIZE;
#if EN_CAC_T1
    reg_out->cac_param.caci_buf.offset =
        sizeof(mtk_img_uapi_meta_raw_stats_cfg) + MTK_IMG_LSCI_TABLE_SIZE +
        MTK_IMG_APLHA_MAP_SIZE;
    reg_out->cac_param.caci_buf.size =
        CAC_TABLE_SIZE(ctrl.base_imgsys->rCropRzInfo.imgsys_in_size.width(),
                       ctrl.base_imgsys->rCropRzInfo.imgsys_in_size.height());
    HAL_LLSUD2_IF(
        m_i4LogEn & HALISP_LOG_SET_P2,
        "caci offset/size (%d/%d), "
        "lsci offset/size (%d/%d)",
        reg_out->cac_param.caci_buf.offset, reg_out->cac_param.caci_buf.size,
        reg_out->lsc_param.lsci_buf.offset, reg_out->lsc_param.lsci_buf.size);
#else
    HAL_LLSUD2_IF(
        m_i4LogEn & HALISP_LOG_SET_P2,
        "lsci offset/size (%d/%d)",
        reg_out->lsc_param.lsci_buf.offset, reg_out->lsc_param.lsci_buf.size);
#endif
  }

  if (bDip) {
    reg_out->snr_param.snri_buf.offset =
        sizeof(mtk_img_uapi_meta_raw_stats_cfg) + MTK_IMG_LSCI_TABLE_SIZE;
    reg_out->snr_param.snri_buf.size = MTK_IMG_APLHA_MAP_SIZE;
    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_P2, "snri offset/size (%d/%d)",
                  reg_out->snr_param.snri_buf.offset,
                  reg_out->snr_param.snri_buf.size);
  }

  HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_P2,
                "start of perframe, update mode(%d), "
                "top (traw, dip, pqdip, me) = (%d, %d, %d, %d)",
                ctrl.base_imgsys->tuing_update_mode,
                reg_out->prot.traw_tuning_enable,
                reg_out->prot.dip_tuning_enable,
                reg_out->prot.pq_dip_tuning_enable, reg_out->prot.me_e1_enable);

  return true;
}

bool HalIspImp::setupImgSysBuf4FirmwareALG(
    const IspTuningStatisticsP2* tuning_stat,
    IspBlockControl* ctrl) {
  if (ctrl == NULL)
    return false;

  mtk_img_uapi_meta_raw_stats_0* me0_stat = NULL;
  mtk_img_uapi_meta_raw_stats_0* me1_stat = NULL;
  bool _me0_frame_status_available = false;
  bool _me0_feature_match_blocks_l0_available = false;
  bool _me1_frame_status_available = false;
#if EN_CSMCS_D1
  mtk_img_uapi_meta_raw_stats_1* csmcso_stat = NULL;
  bool _csmcso_stat_available = false;
#endif

  // input fw buffer
  for (auto& entry : tuning_stat->reserved) {
    switch (entry.first) {
      case kISPExtBif_IN_HWME_STAT_0: {
        me0_stat = reinterpret_cast<mtk_img_uapi_meta_raw_stats_0*>(
            entry.second.getVa());
        if (me0_stat) {
          _me0_frame_status_available = me0_stat->me_frame_status_available;
          _me0_feature_match_blocks_l0_available =
              me0_stat->me_feature_match_blocks_l0_available;
          if (_me0_frame_status_available) {
            ctrl->me0_fst =
                Buffer((intptr_t)(reinterpret_cast<uint8_t*>(me0_stat) +
                                  me0_stat->me_frame_status.me_fst_buf.offset),
                       0, 0, me0_stat->me_frame_status.me_fst_buf.size);
          }
          if (_me0_feature_match_blocks_l0_available) {
            ctrl->me0_fmb = Buffer(
                (intptr_t)(
                    reinterpret_cast<uint8_t*>(me0_stat) +
                    me0_stat->me_feature_match_blocks_l0.me_fmb_buf.offset),
                0, 0, me0_stat->me_feature_match_blocks_l0.me_fmb_buf.size);
          }
        }
      } break;
      case kISPExtBif_IN_HWME_STAT_1: {
        me1_stat = reinterpret_cast<mtk_img_uapi_meta_raw_stats_0*>(
            entry.second.getVa());
        if (me1_stat) {
          _me1_frame_status_available = me1_stat->me_frame_status_available;
          if (_me1_frame_status_available) {
            ctrl->me1_fst =
                Buffer((intptr_t)(reinterpret_cast<uint8_t*>(me1_stat) +
                                  me1_stat->me_frame_status.me_fst_buf.offset),
                       0, 0, me1_stat->me_frame_status.me_fst_buf.size);
          }
        }
      } break;
      case kISPExtBif_IN_HWME_STAT_FST_MD0:
        ctrl->me0_fst = entry.second;
        break;
      case kISPExtBif_IN_HWME_STAT_FMB_MD0:
        ctrl->me0_fmb = entry.second;
        break;
      case kISPExtBif_IN_HWME_STAT_FST_MD1:
        ctrl->me1_fst = entry.second;
        break;
      case kISPExtBif_IN_HWME_MODE_0_TUN_BUF:
        ctrl->in_hwme_mode0_reg = reinterpret_cast<void*>(entry.second.getVa());
        break;
      case kISPExtBif_IN_FWME_FST:
        ctrl->in_fw_me_fst = reinterpret_cast<uint32_t*>(entry.second.getVa());
        break;
      case kISPExtBif_IN_MEMM_MMG_FST:
        ctrl->in_memm_mmg_fst =
            reinterpret_cast<int32_t*>(entry.second.getVa());
        break;
      case kISPExtBif_IN_WPE_BW_INFO:
        ctrl->in_wpe_bw_info =
            reinterpret_cast<uint32_t*>(entry.second.getVa());
        break;
      case kISPExtBif_IN_GYRO_MV:
        ctrl->in_gyro_mv = entry.second;
        break;
      case kISPExtBif_IN_EIS_MV:
        ctrl->in_eis_mv = entry.second;
        break;
      case kISPExtBif_INOUT_ICGYRO_MV:
        ctrl->ic_gyro_info.icgyro_mv = entry.second;
        break;
#if EN_CSMCS_D1
      case kISPExtBif_IN_CSMCSO: {
        csmcso_stat = reinterpret_cast<mtk_img_uapi_meta_raw_stats_1*>(
            entry.second.getVa());
        if (csmcso_stat) {
          _csmcso_stat_available = csmcso_stat->csmc_stats_available;
          if (_csmcso_stat_available) {
            ctrl->csmc_stat_capture_info.valid = true;
            ctrl->csmc_stat_capture_info.in_csmcso =
                Buffer((intptr_t)(reinterpret_cast<uint8_t*>(csmcso_stat) +
                                  csmcso_stat->csmc_stats.csmcso_buf.offset),
                       0, 0, csmcso_stat->csmc_stats.csmcso_buf.size);
            ctrl->tnc_f0_f1_sync_info.valid = true;
            ctrl->tnc_f0_f1_sync_info.tnc_f1_reg =
                Buffer((intptr_t)(&csmcso_stat->tnc_d1), 0, 0,
                       sizeof(csmcso_stat->tnc_d1));
          }
        }
      } break;
#endif
      case kISPExtBif_IN_STREAMING_CSMCSO:
        ctrl->csmc_stat_streaming_info.valid = true;
        ctrl->csmc_stat_streaming_info.in_csmcso = entry.second;
        break;
      case kISPExtBif_IN_AI_CAPTURE_INFO:
        ctrl->in_ai_capture_info =
            reinterpret_cast<AiCaptureInfo*>(entry.second.getVa());
        break;
      case kISPExtBif_IN_AI_STREAMING_INFO:
        ctrl->in_ai_streaming_info =
            reinterpret_cast<AiStreamingInfo*>(entry.second.getVa());
        break;
      case kISPExtBif_OUT_FWME_FST:
        ctrl->out_fw_me_fst = reinterpret_cast<uint32_t*>(entry.second.getVa());
        break;
      case kISPExtBif_OUT_MEMM_MMG_FST:
        ctrl->out_memm_mmg_fst =
            reinterpret_cast<uint32_t*>(entry.second.getVa());
        break;
      case kISPExtBif_OUT_FWMM_MIL:
        ctrl->out_fw_mm_mil = reinterpret_cast<uint32_t*>(entry.second.getVa());
        break;
      case kISPExtBif_OUT_CSMCI:
        ctrl->out_csmci = reinterpret_cast<uint8_t*>(entry.second.getVa());
        break;
      case kISPExtBif_OUT_ICGYRO_FST:
        ctrl->ic_gyro_info.icgyro_fst = entry.second;
        break;
      case kISPExtBif_OUT_ICGYRO_MMG_FST:
        ctrl->ic_gyro_info.icgyro_mmg_fst = entry.second;
        break;
      case kISPExtBif_OUT_ICGYRO_MIL:
        ctrl->ic_gyro_info.icgyro_mil = entry.second;
        break;
      case kISPExtBif_IN_WARP_MAP_X:
        ctrl->warp_map_x = entry.second;
        break;
      case kISPExtBif_IN_WARP_MAP_Y:
        ctrl->warp_map_y = entry.second;
        break;
      case kISPExtBif_IN_EIS_WPE_MAP_X:
        ctrl->ic_gyro_info.eis_wpe_map_x = entry.second;
        break;
      case kISPExtBif_IN_EIS_WPE_MAP_Y:
        ctrl->ic_gyro_info.eis_wpe_map_y = entry.second;
        break;
      case kISPExtBif_IN_EIS_WPE_MAP_X_P:
        ctrl->ic_gyro_info.eis_wpe_map_x_p = entry.second;
        break;
      case kISPExtBif_IN_EIS_WPE_MAP_Y_P:
        ctrl->ic_gyro_info.eis_wpe_map_y_p = entry.second;
        break;
      case kISPExtBif_CcmSetting:
        ctrl->user_ccm.setting =
            reinterpret_cast<uint32_t*>(entry.second.getVa());
        ctrl->user_ccm.valid = true;
        break;
      case kISPExtBif_LtmSetting:
        ctrl->userSettingLtm = reinterpret_cast<void*>(entry.second.getVa());
        break;
      case kISPExtBif_TncSetting:
        ctrl->userSettingTnc = reinterpret_cast<void*>(entry.second.getVa());
        break;
      case kISPExtBif_AwbSetting:
        ctrl->userSettingAwb = reinterpret_cast<void*>(entry.second.getVa());
        break;
      case kISPExtBif_IN_P2_PRECISE_FD_INFO:
        setFDInfo2Ctrl(*(ctrl->base),
                       reinterpret_cast<void*>(entry.second.getVa()));
        HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_FD, "Re-Pair Precise FD Info");
        break;
      case kISPExtBif_IN_AI_CAPTURE_TSF_INFO:
        ctrl->pAiTsfInput = reinterpret_cast<void*>(entry.second.getVa());
        break;
      default:
        break;
    }
  }

  mtk_img_uapi_meta_raw_stats_0* tnc_stat =
      reinterpret_cast<mtk_img_uapi_meta_raw_stats_0*>(
          tuning_stat->imgsys_statistics.getVa());

  bool _tnc_stats_available = false;
  bool _tnch_stats_available = false;
  bool _tncb_stats_available = false;
  bool _tncy_stats_available = false;

  if (tnc_stat) {
    _tnc_stats_available =
        tnc_stat->tnc_t1_stats_available || tnc_stat->tnc_d1_stats_available;
    _tnch_stats_available =
        tnc_stat->tnch_t1_stats_available || tnc_stat->tnch_d1_stats_available;
    _tncb_stats_available =
        tnc_stat->tncb_t1_stats_available || tnc_stat->tncb_d1_stats_available;
    _tncy_stats_available =
        tnc_stat->tncy_t1_stats_available || tnc_stat->tncy_d1_stats_available;

    if (_tnc_stats_available) {
      ctrl->tnc_static_info.buf_tncso =
          Buffer((intptr_t)(reinterpret_cast<uint8_t*>(tnc_stat) +
                            tnc_stat->tnc_stats.tncso_buf.offset),
                 0, 0, tnc_stat->tnc_stats.tncso_buf.size);

      // TNCSO
      mtk::isphal::Size tncso_size(tnc_stat->gtms_slm_drzs1n_out_wd,
                                   tnc_stat->gtms_slm_drzs1n_out_ht);
      ctrl->tnc_static_info.tncso_size = tncso_size;
    }

    if (_tnch_stats_available) {
      ctrl->tnc_static_info.buf_tncsho =
          Buffer((intptr_t)(reinterpret_cast<uint8_t*>(tnc_stat) +
                            tnc_stat->tnch_stats.tncsho_buf.offset),
                 0, 0, tnc_stat->tnch_stats.tncsho_buf.size);
    }

    if (_tncb_stats_available) {
      ctrl->tnc_static_info.buf_tncsbo =
          Buffer((intptr_t)(reinterpret_cast<uint8_t*>(tnc_stat) +
                            tnc_stat->tncb_stats.tncsbo_buf.offset),
                 0, 0, tnc_stat->tncb_stats.tncsbo_buf.size);
      // BCES Block Num
      mtk::isphal::Size bces_block_num(tnc_stat->bces_blk_num_x,
                                       tnc_stat->bces_blk_num_y);
      ctrl->tnc_static_info.bces_block_num = bces_block_num;
    }

    if (_tncy_stats_available) {
      ctrl->tnc_static_info.buf_tncsyo =
          Buffer((intptr_t)(reinterpret_cast<uint8_t*>(tnc_stat) +
                            tnc_stat->tncy_stats.tncsyo_buf.offset),
                 0, 0, tnc_stat->tncy_stats.tncsyo_buf.size);
    }
  }

  intptr_t history_stat = tuning_stat->imgsys_hist_buffer.getVa();

  size_t history_size = tuning_stat->imgsys_hist_buffer.getBufferSize();

  ctrl->buf_isp_history = Buffer(history_stat, 0, 0, history_size);

  HAL_LLSUD2_IF(
      m_i4LogEn & HALISP_LOG_SET_P2,
      "(f,s,c,fs) = (%d, %d, %d, %d), "
      "Get me  stat (me0, me1) = (%p, %p), "
      "(FST0, FMB, FST1) = (%d, %d, %d), "
      "Get tnc stat (%p), (%d, %d, %d, %d), "
      "History Buffer is (%p, %lu)",
      ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eFeature,
      ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage,
      ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info
          .eCustomFeature,
      ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info
          .eSensorFeature,
      me0_stat, me1_stat, _me0_frame_status_available,
      _me0_feature_match_blocks_l0_available, _me1_frame_status_available,
      tnc_stat, _tnc_stats_available, _tnch_stats_available,
      _tncb_stats_available, _tncy_stats_available,
      reinterpret_cast<void*>(history_stat), history_size);
#if EN_CSMCS_D1
  HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_P2, "csmcso(%p, %d)", csmcso_stat,
                _csmcso_stat_available);
#endif

  return true;
}

void HalIspImp::printCamsysGetResult(v1_0::TuningParamP1* tuning_param,
                                     v1_0::ReturnParamP1* p_return) {
  TuningBuffer tuning_buf(
      reinterpret_cast<uint32_t*>(
          (intptr_t)(p_return->tuning_data->p1_meta_buffer.getVa())),
      p_return->tuning_data->p1_meta_buffer.getBufferSize() / 4,
      TuningBuffer::kUseAlais);

  struct mtk_cam_uapi_meta_raw_stats_cfg* reg_out =
      (struct mtk_cam_uapi_meta_raw_stats_cfg*)
          p_return->tuning_data->p1_meta_buffer.getVa();

  // ISP Top Enable Debug Log
  HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_DEFAULT,
                "[FrameNo: %u] Due(%d), %s, "
                "yuv0_ds(r2:%d/r4:%d), bit(crm:%d/r1:%d/r2:%d/r3:%d), "
                "ob_ofst(%d)",
                static_cast<uint32_t>(tuning_param->magic_num),
                tuning_param->tuning_control.fgDue,
                metabuf_utils::get_top_control_log(reg_out).c_str(),
                reg_out->prot.yuvo_r2_param.drzh2n_fixed_down_ratio,
                reg_out->prot.yuvo_r4_param.drzh2n_fixed_down_ratio,
                reg_out->prot.crm_param.bit_depth,
                reg_out->prot.vhdr_param.operator_bit_r1,
                reg_out->prot.vhdr_param.operator_bit_r2,
                reg_out->prot.vhdr_param.operator_bit_r3,
                tuning_param->cam_info->obc_ofst[0]);

#if EN_RGBWM_R1
  if (tuning_param->cam_info->RgbwModeInfo.rgbwMode) {
    // ISP Top Enable Debug Log
    auto reg_out_w = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
        (p_return->tuning_data->p1_meta_buffer.getVa() +
         offsetof(mtk_cam_uapi_meta_raw_stats_rgbw_cfg, meta_w)));
    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_DEFAULT, "[FrameNo: %u] wPath %s ",
                  static_cast<uint32_t>(tuning_param->magic_num),
                  metabuf_utils::get_top_control_log(reg_out_w).c_str());
  }
#endif

  HAL_LLSUD2_IF((m_i4LogEn & HALISP_LOG_GET_P1) &&
                    (p_return->raw_in_select.second != NULL),
                "rawIn(%d/%d)", p_return->raw_in_select.first,
                *p_return->raw_in_select.second);

  HAL_LLSUD2_IF((m_i4LogEn & HALISP_LOG_GET_P1) &&
                    (p_return->raw_out_select.second != NULL),
                "rawOut(%d/%d)", p_return->raw_out_select.first,
                *p_return->raw_out_select.second);

  HAL_LLSUD2_IF((m_i4LogEn & HALISP_LOG_GET_P1) &&
                    (p_return->raw_resize_out_select.second != NULL),
                "rawResizeOut(%d/%d)", p_return->raw_resize_out_select.first,
                *p_return->raw_resize_out_select.second);
}

void HalIspImp::printImgsysGetResult(v1_0::TuningParamDip* tuning_param,
                                     v1_0::TuningParamStage* tuning_param_stage,
                                     v1_0::ReturnParamDip* p_retrun) {
  const mtk::isphal::IspTuningBufferP2* tuning_data;
  const IspTuningStatisticsP2* tuning_stat;

  std::string buffAsStdStr = "";

  int batch_size = tuning_param_stage->imgsys_info.size();

  // start batch loop here
  int batch_index = 0;
  int snprintf_ret = 0;
  for (; batch_index < batch_size; batch_index++) {
    // select correct batch index
    tuning_stat = tuning_param_stage->tuning_stat[batch_index];
    tuning_data = p_retrun->tuning_data[batch_index];
    bool is_bs = tuning_param_stage->is_bs[batch_index];

    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
        tuning_data->p2_meta_buffer.getVa());

    char buff[1024];

    snprintf_ret =
        snprintf(buff, sizeof(buff),
                 "[ImgsysOut %u] bat(%d), [i=%d], "
                 "(f,s,c,fs)=(%d, %d, %d, %d), "
                 "addr(%#lx), fd(%d), offset(%lu), size(%lu), bs(%d), %s",
                 static_cast<uint32_t>(tuning_param->cam_info->u8Id),
                 tuning_param->is_batch, batch_index,
                 tuning_param_stage->imgsys_info[batch_index]
                     ->rMapping_Info_with_sys_info.mapping_info.eFeature,
                 tuning_param_stage->imgsys_info[batch_index]
                     ->rMapping_Info_with_sys_info.mapping_info.eStage,
                 tuning_param_stage->imgsys_info[batch_index]
                     ->rMapping_Info_with_sys_info.mapping_info.eCustomFeature,
                 tuning_param_stage->imgsys_info[batch_index]
                     ->rMapping_Info_with_sys_info.mapping_info.eSensorFeature,
                 tuning_data->p2_meta_buffer.getVa(),
                 tuning_data->p2_meta_buffer.getFd(),
                 tuning_data->p2_meta_buffer.getOffset(),
                 tuning_data->p2_meta_buffer.getBufferSize(),
                 is_bs,
                 metabuf_utils::get_top_control_log(reg_out).c_str());

    if (snprintf_ret < 0)
      HAL_LLSUE1("snprintf fail");

    std::string imgsys_print = buff;

    if ((buffAsStdStr.size() + imgsys_print.size()) > MTKISPHAL_LOG_LINE_CNT) {
      HAL_LLSUD1("%s", buffAsStdStr.c_str());

      buffAsStdStr = "";
    }

    buffAsStdStr += imgsys_print;
  }

  if (buffAsStdStr.size() > 0)
    HAL_LLSUD1("%s", buffAsStdStr.c_str());
}

bool HalIspImp::queryISPBufferInfo(mtk_isp_buf_info* bufferInfo,
                                   isphal::size imgSize) {
  if (bufferInfo != NULL) {
    // LCESO Info
    bufferInfo->lceso_size =
        (680 * 510 * 2);  // ISP_LCS_OUT_WD * ISP_LCS_OUT_HT * depth: 2 byte.
                          // Note: depth 2 byte

    // DCESO Info
    bufferInfo->dceso_size = (21000);  // ISP_DCS_OUT_WD * ISP_DCS_OUT_HT *
                                       // depth: 4 byte. (128 * 40 * 4) and
                                       // reserve header Note: depth 4 byte

    // LCESHO Info
    bufferInfo->lcesho_size =
        (1548 * 2);  // ISP_LCESHO_OUT_WD * ISP_LCESHO_OUT_HT * depth: 2 byte.
                     // Note: depth 2 byte

    // Total size of statistics from p1
    bufferInfo->camsys_stat_size = MTK_CAM_UAPI_ACTSO_SIZE + 1;

    // total input meta size within cam for p1 driver
    bufferInfo->camsys_meta_size = sizeof(mtk_cam_uapi_meta_raw_stats_cfg);

    bufferInfo->camsys_meta_version =
        (MTK_CAM_META_VERSION_MAJOR)*1000 + (MTK_CAM_META_VERSION_MINOR);

    // put actual size of traw stat buf
    bufferInfo->imgsys_stat_size =
        (((
#if EN_LTMS_T1
              MTK_IMG_UAPI_LTMSO_SIZE + MTK_IMG_UAPI_LTMSHO_SIZE +
#endif
              MTK_IMG_UAPI_TNCSO_SIZE + MTK_IMG_UAPI_TNCSHO_SIZE +
              MTK_IMG_UAPI_TNCSBO_SIZE + MTK_IMG_UAPI_TNCSYO_SIZE +
              MTK_IMG_UAPI_ME_FST_SIZE + MTK_IMG_UAPI_ME_FMB_L0_SIZE +
              MTK_IMG_UAPI_ME_FMB_L1_SIZE + MTK_IMG_UAPI_ME_LMI_SIZE +
              sizeof(mtk_img_uapi_meta_raw_stats_0) + 100) >>
          4) +
         1)
        << 4;
    // reserve 100 byte for address alignment

#if EN_CSMCS_D1
    bufferInfo->imgsys_ai_color_stat_size =
        (((MTK_IMG_UAPI_CSMCSO_SIZE + sizeof(mtk_img_uapi_meta_raw_stats_1) +
           100) >>
          4) +
         1)
        << 4;
    // reserve 100 byte for address alignment

    bufferInfo->imgsys_ai_color_streaming_stat_size = MTK_IMG_UAPI_CSMCSO_SIZE;
#endif

    bufferInfo->imgsys_meta_version =
        (MTK_IMG_META_VERSION_MAJOR)*1000 + (MTK_IMG_META_VERSION_MINOR);

    // ME STT buffer size: HWME FST
    bufferInfo->hwme_stat_fst_size = MTK_IMG_UAPI_ME_FST_SIZE;
    // ME STT buffer size: HWME FMB L0/L1
    bufferInfo->hwme_stat_fmb_size = MTK_IMG_UAPI_ME_FMB_SIZE;
    // ME STT buffer size: HWME LMI
    bufferInfo->hwme_stat_lmi_size = MTK_IMG_UAPI_ME_LMI_SIZE;

    // total input meta size within cam for p2 driver
    bufferInfo->imgsys_streaming_meta_size =
        sizeof(mtk_img_uapi_meta_raw_stats_cfg);
    if (imgSize.width <= 1 || imgSize.height <= 1) {
      bufferInfo->imgsys_capture_meta_size =
          sizeof(mtk_img_uapi_meta_raw_stats_cfg) + MTK_IMG_LSCI_TABLE_SIZE +
          MTK_IMG_APLHA_MAP_SIZE + 50000;
    } else {
#if EN_CAC_T1
      uint32_t cacSize = CAC_TABLE_SIZE(imgSize.width, imgSize.height);
      bufferInfo->imgsys_capture_meta_size =
          sizeof(mtk_img_uapi_meta_raw_stats_cfg) + MTK_IMG_LSCI_TABLE_SIZE +
          MTK_IMG_APLHA_MAP_SIZE + cacSize;
#else
      bufferInfo->imgsys_capture_meta_size =
          sizeof(mtk_img_uapi_meta_raw_stats_cfg) + MTK_IMG_LSCI_TABLE_SIZE +
          MTK_IMG_APLHA_MAP_SIZE;
#endif
    }

    // sizeof(FW_ME_FST_T): 100 x 4 = 400 bytes
    bufferInfo->fwme_fst_meta_size = sizeof(FW_ME_FST);
    // sizeof(FW_MM_MMG_FBFST_T): FST + RST = 140 bytes
    bufferInfo->fwmm_mmg_fbfst_meta_size = 140;
    // sizeof(FW_MM_MMG_RST_T): 33 x 4 = 132 bytes
    bufferInfo->fwmm_mmg_rst_meta_size = sizeof(MMG_RST);
    // sizeof(FW_MM_MIL): (max) W=144 x H=108 x 1 = 15552 bytes
    bufferInfo->fwmm_mil_meta_size = 16000;
    // all register for tnc module
    bufferInfo->imgsys_hist_buf_size = sizeof(ISP_HISTORY_T);

#if EN_CAC_R1
    bufferInfo->support_cac = true;
#endif

    HAL_LLSUD1("buffer info p1 meta %lu, p2 meta (%lu, %lu)",
               bufferInfo->camsys_meta_size,
               bufferInfo->imgsys_streaming_meta_size,
               bufferInfo->imgsys_capture_meta_size);
    HAL_LLSUD1(
        "buffer info p1 stat %lu, p2 stat %lu, ai color stat %lu "
        "imgsys_hist_buf_size %lu, caminfo %lu, roInfo %lu, "
        "TuningParamDip %lu",
        bufferInfo->camsys_stat_size, bufferInfo->imgsys_stat_size,
        bufferInfo->imgsys_ai_color_stat_size, bufferInfo->imgsys_hist_buf_size,
        sizeof(IspPerframeControl), sizeof(IspReadOnlyControl),
        sizeof(mtk::isphal::v1_0::TuningParamDip));

#if EN_RGBWM_R1
    bufferInfo->camsys_meta_w_size = sizeof(mtk_cam_uapi_meta_raw_stats_w_cfg);
    bufferInfo->camsys_meta_w_offset =
        offsetof(mtk_cam_uapi_meta_raw_stats_rgbw_cfg, meta_w);
#endif

    bufferInfo->camsys_lsci_offset =
        offsetof(mtk_cam_uapi_meta_raw_stats_cfg, prot.lsc_param.table);
#if EN_LSC_R1W
    bufferInfo->camsys_lsci_w_offset = offsetof(
        mtk_cam_uapi_meta_raw_stats_rgbw_cfg, meta_w.prot.lsc_param.table);
#endif
    bufferInfo->lsci_size = 32768;
    HAL_LLSUD1("buffer info p1_w meta %lu, offset %lu",
               bufferInfo->camsys_meta_w_size,
               bufferInfo->camsys_meta_w_offset);
    return true;
  } else {
    return false;
  }
}

bool HalIspImp::setAeRtvHdrIso(IspBlockControl* ctrl) {
  // get AE setted property
  char value[500] = {'\0'};
  NSCam::Utils::Properties::property_get("vendor.debug.ae_rtv.data_tmp", value,
                                         "0");
  HAL_LLSUD1("AE setted AE_RTV: %s", value);
  if (ctrl->base->hwhdr_info.i4fus_num > 1) {
    char newValue[500] = {'\0'};
    char HDR_ISO[40] = {'\0'};
    char* pValue = nullptr;
    char* token = nullptr;
    pValue = value;
    if ((token = strstr(pValue, "225,")) != nullptr) {
      pValue = token + strlen("225,");
      strncpy(newValue, value, token - value + strlen("225,"));
      newValue[token - value + strlen("225,")] = '\0';
      if ((token = strsep(&pValue, ";")) != nullptr) {
        if (snprintf(HDR_ISO, sizeof(HDR_ISO), "%u",
                     ctrl->base->isp_iso_info[kAfterFUS].isp_iso_value) >= 0) {
          strncat(newValue, HDR_ISO, strlen(HDR_ISO));
          strncat(newValue, ";", 1);
          if ((strlen(newValue) + strlen(pValue)) < 500)
            strncat(newValue, pValue, strlen(pValue));
        } else {
          HAL_LLSUE1("snprintf fail.");
        }
      }
      HAL_LLSUD1("Modified AE_RTV: %s", newValue);
      NSCam::Utils::Properties::property_set("vendor.debug.ae_rtv.data",
                                             newValue);
    } else {
      HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_P2,
                    "No 225 AE_RTV index. Use AE setted property");
      NSCam::Utils::Properties::property_set("vendor.debug.ae_rtv.data", value);
    }
  } else {
    HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_SET_P2, "Use AE setted property");
    NSCam::Utils::Properties::property_set("vendor.debug.ae_rtv.data", value);
  }
  return true;
}

void HalIspImp::setCamsysReportStatus(
    mtk::isphal::IspTuningBufferP1* tuning_data) {
  struct mtk_cam_uapi_meta_raw_stats_cfg* reg_out =
      (struct mtk_cam_uapi_meta_raw_stats_cfg*)
          tuning_data->p1_meta_buffer.getVa();

  tuning_data->isp_status[kISPStatus_FUS_ON] = reg_out->prot.fus_enable;
}

void HalIspImp::summaryReturnVal(IspBlockControl* ctrl) {
  int& summary = ctrl->base->summary_ret_err;

  if (summary == kISPErr_NoErr &&
      ctrl->ret_err_color_space == kISPErr_InValidColorSpace) {
    summary = ctrl->ret_err_color_space;
  }
  HAL_LLSUD2_IF(m_i4LogEn & HALISP_LOG_COMMON, "summary value(%d)", summary);
}

void HalIspImp::setCamsysVHDRInfo(IspBlockControl* ctrl) {
  const ESensorFeature_T sensorFeature =
      ctrl->base->rMapping_Info_with_sys_info.mapping_info.eSensorFeature;
  bool found = false;
  std::map<ESensorFeature_T, vhdr_operator_infos>::const_iterator _it;

  int ctrl_idx_r1 = ITuningDataProvider::IspGroupTypeBase::subGroupId2CtrlIdx(
      ITuningDataProvider::IspGroupTypeBase::SubGroupId_R1);
  int ctrl_idx_r2 = ITuningDataProvider::IspGroupTypeBase::subGroupId2CtrlIdx(
      ITuningDataProvider::IspGroupTypeBase::SubGroupId_R2);
  int ctrl_idx_r3 = ITuningDataProvider::IspGroupTypeBase::subGroupId2CtrlIdx(
      ITuningDataProvider::IspGroupTypeBase::SubGroupId_R3);

  int fake_sensorfeature =
      mtk::isphal::GET_PROP("vendor.debug.halisp.fake_sensorfeature", -1);
  int fake_crm_bit = mtk::isphal::GET_PROP("vendor.debug.halisp.crm_op_bit", 0);
  int fake_bit_r1 = mtk::isphal::GET_PROP("vendor.debug.halisp.op_bit_r1", 0);
  int fake_bit_r2 = mtk::isphal::GET_PROP("vendor.debug.halisp.op_bit_r2", 0);
  int fake_bit_r3 = mtk::isphal::GET_PROP("vendor.debug.halisp.op_bit_r3", 0);

  if (ctrl->base->hwhdr_info.u4support_exp_num == 2) {
    _it = vhdr_mapping_tbl_sup_2_exp.find(sensorFeature);
    if (_it == vhdr_mapping_tbl_sup_2_exp.end()) {
      HAL_LLSUE1("unexpected sensorFeatureMode(%d, %s)", sensorFeature,
                 SensorFeature_str[sensorFeature].c_str());
    } else {
      found = true;
    }
  } else if (ctrl->base->hwhdr_info.u4support_exp_num == 3) {
    _it = vhdr_mapping_tbl_sup_3_exp.find(sensorFeature);
    if (_it == vhdr_mapping_tbl_sup_3_exp.end()) {
      HAL_LLSUE1("unexpected sensorFeatureMode(%d, %s)", sensorFeature,
                 SensorFeature_str[sensorFeature].c_str());
    } else {
      found = true;
    }
  }
  if (!ctrl->base->vhdr_fake_dol && found) {
    const vhdr_operator_infos& info = _it->second;
    ctrl->vhdr_instance_info[ctrl_idx_r1].operator_info = info.r1;
    ctrl->vhdr_instance_info[ctrl_idx_r1].is_valid = true;
    ctrl->vhdr_instance_info[ctrl_idx_r2].operator_info = info.r2;
    ctrl->vhdr_instance_info[ctrl_idx_r2].is_valid = true;
    ctrl->vhdr_instance_info[ctrl_idx_r3].operator_info = info.r3;
    ctrl->vhdr_instance_info[ctrl_idx_r3].is_valid = true;
    ctrl->crm_operator_bit = info.crm_operator_bit;
    ctrl->er_mapping = info.er_mapping;

    if (fake_sensorfeature != -1 && fake_sensorfeature == sensorFeature) {
      HAL_LLSUD1(
          "VHDR debug mode: fake crm op bit [%d] "
          "obc op bit(r1/2/3) [%d/%d/%d] ",
          fake_crm_bit, fake_bit_r1, fake_bit_r2, fake_bit_r3);
      if (fake_crm_bit != 0) {
        ctrl->crm_operator_bit = fake_crm_bit;
      }

      if (fake_bit_r1 != 0) {
        ctrl->vhdr_instance_info[ctrl_idx_r1].operator_info.operator_bit =
            fake_bit_r1;
      }

      if (fake_bit_r2 != 0) {
        ctrl->vhdr_instance_info[ctrl_idx_r2].operator_info.operator_bit =
            fake_bit_r2;
      }

      if (fake_bit_r3 != 0) {
        ctrl->vhdr_instance_info[ctrl_idx_r3].operator_info.operator_bit =
            fake_bit_r3;
      }
    }

    HAL_LLSUD2_IF(
        m_i4LogEn & HALISP_LOG_SET_P1,
        "bit_crm:%d, "
        "r1(EXP:%d, bit_o:%d), r2(EXP:%d, bit_o:%d), r3(EXP:%d, bit_o:%d)",
        ctrl->crm_operator_bit,
        ctrl->vhdr_instance_info[ctrl_idx_r1].operator_info.exp_mode,
        ctrl->vhdr_instance_info[ctrl_idx_r1].operator_info.operator_bit,
        ctrl->vhdr_instance_info[ctrl_idx_r2].operator_info.exp_mode,
        ctrl->vhdr_instance_info[ctrl_idx_r2].operator_info.operator_bit,
        ctrl->vhdr_instance_info[ctrl_idx_r3].operator_info.exp_mode,
        ctrl->vhdr_instance_info[ctrl_idx_r3].operator_info.operator_bit);
  } else {
    ctrl->vhdr_instance_info[ctrl_idx_r1].operator_info.exp_mode = EExposure_NE;
    ctrl->vhdr_instance_info[ctrl_idx_r1].operator_info.operator_bit = 16;
    ctrl->vhdr_instance_info[ctrl_idx_r1].is_valid = true;
    ctrl->crm_operator_bit = ISP_DEFAULT_CRM_BIT;

    HAL_LLSUD2_IF(
        m_i4LogEn & HALISP_LOG_SET_P1,
        "bit_crm:%d, r1(EXP:%d, bit_o:%d) vhdr_fake_dol(%d)",
        ctrl->crm_operator_bit,
        ctrl->vhdr_instance_info[ctrl_idx_r1].operator_info.exp_mode,
        ctrl->vhdr_instance_info[ctrl_idx_r1].operator_info.operator_bit,
        ctrl->base->vhdr_fake_dol);
  }
}

void HalIspImp::setImgsysVHDRInfo(IspBlockControl* ctrl) {
  int ctrl_idx_t1 = ITuningDataProvider::IspGroupTypeBase::subGroupId2CtrlIdx(
      ITuningDataProvider::IspGroupTypeBase::SubGroupId_T1);

  ctrl->vhdr_instance_info[ctrl_idx_t1].operator_info.exp_mode = EExposure_NE;
  ctrl->vhdr_instance_info[ctrl_idx_t1].operator_info.operator_bit = 16;
  ctrl->vhdr_instance_info[ctrl_idx_t1].is_valid = true;
  ctrl->crm_operator_bit = ISP_DEFAULT_CRM_BIT;

  HAL_LLSUD2_IF(
      m_i4LogEn & HALISP_LOG_SET_P2, "bit_crm:%d, t1(EXP:%d, bit_o:%d)",
      ctrl->crm_operator_bit,
      ctrl->vhdr_instance_info[ctrl_idx_t1].operator_info.exp_mode,
      ctrl->vhdr_instance_info[ctrl_idx_t1].operator_info.operator_bit);
}

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
