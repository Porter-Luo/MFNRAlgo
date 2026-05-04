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
#include <isphal/utils/PropertyStrings.h>
#include <isphalimp/utils/ExifSwTag.h>   // mtk::isphal::setExifSwTag
#include <exif/HalIspExif.h>

#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <Log_util.h>

// For NodeID
#include <mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h>
#include <mtkcam-interfaces/hw/camsys/P1_dma.h>
#include <TuningCacheMgr.h>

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

#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>

// FD Transformation
#include <mtkcam-core/feature/FaceDetection/fd_warp_convert.h>

#include <IISP3ADataPool.h>

#include <dbg_aaa_param.h>

#include <public/aaa_hal_common.h>

#include <stdio.h>
// C++ std
#include <algorithm>
#include <memory>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::eSensorId;
using NSCam::TuningUtils::INdd;

MINT32 AAA_TRACE_LEVEL = 0;

namespace mtk {
namespace isphal {
namespace v1 {

std::shared_ptr<v1::IHalIsp> v1::IHalIsp::createInstance(size_t sensor_dev,
                                                         size_t sensor_idx,
                                                         uint64_t user_id) {
  std::shared_ptr<v1::IHalIsp> _halisp_inst =
      std::make_shared<v1_0::HalIspImp>(sensor_dev, sensor_idx, user_id);

  return _halisp_inst;
}
};  // namespace v1

namespace v1_0 {
HalIspImp::HalIspImp(size_t sensor_dev, size_t sensor_idx, uint64_t user_id)
    : HalIspImpBase(sensor_dev, sensor_idx, user_id) {
  AAA_TRACE_LEVEL = mtk::isphal::GET_PROP("vendor.debug.hal3av3.aaatrace", 0);

#if IS_BUILD_USER == 0
  m_i4LogEn =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.halispimp.log_level",
                                  HALISP_LOG_SET_P1 | HALISP_LOG_COMMON);
#else
  m_i4LogEn =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.halispimp.log_level", 0);
#endif

  m_i4DbCheckLogEn =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.camera.isp.db_check_log", 0);

  m_i4AeRtvEn = mtk::isphal::FORCE_GET_PROP("vendor.debug.ae.rtv.enable", 0);

  m_tuning_flow_camsys = v1::TuningControlFlow::createInstance(
      sensor_idx, user_id, sensor_dev, kIspPipe_Pass1);

  m_tuning_flow_traw = v1::TuningControlFlow::createInstance(
      sensor_idx, user_id, sensor_dev, kIspPipe_Traw);
  m_tuning_flow_dip = v1::TuningControlFlow::createInstance(
      sensor_idx, user_id, sensor_dev, kIspPipe_Dip);
  m_tuning_flow_pqdip = v1::TuningControlFlow::createInstance(
      sensor_idx, user_id, sensor_dev, kIspPipe_PqDip);
  m_tuning_flow_me = v1::TuningControlFlow::createInstance(
      sensor_idx, user_id, sensor_dev, kIspPipe_Me);
  m_tuning_flow_wpe = v1::TuningControlFlow::createInstance(
      sensor_idx, user_id, sensor_dev, kIspPipe_Wpe);
  m_topctrlmgr = TopCtrlMgr::getInstance(
      sensor_idx, user_id);

  uint32_t _module_num = v1::TuningControlFlow::getTotalModuleCount();
  std::vector<uint32_t> sub_module_num_list(_module_num + 2, 1);

  m_tuning_flow_camsys->getSubModuleNumList(sub_module_num_list);
  m_tuning_flow_traw->getSubModuleNumList(sub_module_num_list);
  m_tuning_flow_dip->getSubModuleNumList(sub_module_num_list);
  m_tuning_flow_pqdip->getSubModuleNumList(sub_module_num_list);
  m_tuning_flow_me->getSubModuleNumList(sub_module_num_list);
  m_tuning_flow_wpe->getSubModuleNumList(sub_module_num_list);

  MTKISPHAL_LOGD(
      "[%s] dev id (%lu), idx (%lu), prop en (%d), user_id (%llu) "
      "addr (%p), module count (%d)",
      __FUNCTION__, sensor_dev, sensor_idx, mtk::isphal::CHECK_PROP_EN(),
      user_id, this, _module_num);

  m_qMutex.lock();

  for (uint32_t i = 0; i < PRE_ALLOC_BLOCK_NUM; i++) {
    rP1CamInfo_list[i].resizeArr4Module(_module_num, sub_module_num_list);
    rP1CamInfo_list_index_que.push_back(i);
  }

  m_qMutex.unlock();
}

HalIspImp::~HalIspImp() {
  m_tuning_flow_camsys = nullptr;
  m_tuning_flow_traw   = nullptr;
  m_tuning_flow_dip    = nullptr;
  m_tuning_flow_pqdip  = nullptr;
  m_tuning_flow_me     = nullptr;
  m_tuning_flow_wpe    = nullptr;

  TuningCacheMgr::getInstance(
    m_sensor_idx, m_user_id)->deallocateModuleBuffer();

  MTKISPHAL_LOGD("[%s] destory dev %lu, idx %lu, uid %llu, addr %p",
                 __FUNCTION__, m_sensor_dev, m_sensor_idx, m_user_id,
                 this);
}

static uint32_t halisp_magic1 = 0;
static uint32_t halisp_magic2 = 0;

bool HalIspImp::get3AResult(size_t sensor_idx,
                            uint64_t magic_num,
                            int32_t subsample_count,
                            IspReadOnlyControl* cam_info_3a,
                            IspBlockControl* cam_info,
                            int32_t i4DbCheckLogEn) {
  bool ret = true;

  hal3a::IISP3ADataPool* res_pool =
      mtk::hal3a::IISP3ADataPool::GetInstance(sensor_idx);

  hal3a::data_2a frame_data;
  data_aiseg  aiseg_data;
  if (res_pool != NULL && cam_info != NULL) {
    auto ret_3a = res_pool->getData(magic_num, &frame_data);
    auto ret_aiseg = res_pool->getLastData(&aiseg_data);
    uint32_t dump_pool = mtk::isphal::GET_PROP("vendor.isp.fake3a.dump", 0);
    if (dump_pool) {
      FILE* pFile1;
      char* outName = "/data/vendor/camera_dump/fake_data_pool.bin";
      size_t dump_size = sizeof(hal3a::data_2a);
      pFile1 = fopen(outName, "wb");
      if (pFile1 != NULL) {
        if (fwrite(&dump_size, sizeof(size_t), 1, pFile1) != 1) {
          MTKISPHAL_LOGE(
              "[ERROR] fwrite size of data_2a fail. "
              "(addr:%p, size:%lu)",
              &dump_size, sizeof(size_t));
        }
        if (fwrite(&frame_data, sizeof(hal3a::data_2a), 1, pFile1) != 1) {
          MTKISPHAL_LOGE("[ERROR] fwrite for data_2a fail. (addr:%p, size:%lu)",
                         &frame_data, sizeof(hal3a::data_2a));
        }

        fclose(pFile1);
      } else {
        MTKISPHAL_LOGE("can not fopen for data_2a");
      }
    }
#if FAKE_3A_POOL
    FILE* pFile1;
    char* outName = "/data/vendor/camera_dump/fake_data_pool.bin";
    size_t dump_size = 0;
    pFile1 = fopen(outName, "rb");
    if (pFile1 != NULL) {
      if (fread(&dump_size, sizeof(size_t), 1, pFile1) != 1) {
        MTKISPHAL_LOGE(
            "[ERROR] fread size of data_2a fail. "
            "(addr:%p, size:%lu)",
            &dump_size, sizeof(size_t));
      }
      if (dump_size != sizeof(hal3a::data_2a)) {
        MTKISPHAL_LOGE(
            "[ERROR] fake 3a data size mismatch. "
            "(dump_size:%lu, code_base_size:%lu)",
            dump_size, sizeof(hal3a::data_2a));
      }
      if (fread(&frame_data, sizeof(hal3a::data_2a), 1, pFile1) != 1) {
        MTKISPHAL_LOGE("[ERROR] fread for data_2a fail. (addr:%p, size:%lu)",
                       &frame_data, sizeof(hal3a::data_2a));
      }

      fclose(pFile1);
    } else {
      MTKISPHAL_LOGE("can not fopen for data_2a");
    }
#endif

    cam_info->base->ae_info = frame_data.ae_isp_info;
    cam_info->base->awb_info = frame_data.awb_isp_info;
    cam_info_3a->lsc_info = frame_data.lsc_isp_info;

    uint32_t fake3Asetting =
        mtk::isphal::GET_PROP("vendor.isp.fake3a.enable", 0);

    if (fake3Asetting) {
      cam_info->base->awb_info.cct = 6666;

      cam_info->base->ae_info.exp_table.table[
        AE_EXP_MODE_NE_T].gainRA_x100 = 6666;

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
      memcpy(cam_info->base->ltm_info.p1_ltm_data,
             frame_data.ltm_isp_info.p1_ltm_data,
             sizeof(frame_data.ltm_isp_info.p1_ltm_data));
      memcpy(cam_info->base->ltm_info.p1_ltm_curve,
             frame_data.ltm_isp_info.p1_ltm_curve,
             sizeof(frame_data.ltm_isp_info.p1_ltm_curve));
      memcpy(cam_info->base->ltm_info.p1_ltm_clp,
             frame_data.ltm_isp_info.p1_ltm_clp,
             sizeof(frame_data.ltm_isp_info.p1_ltm_clp));
      memcpy(cam_info->base->ltm_info.p2_ltm_data,
             frame_data.ltm_isp_info.p2_ltm_data,
             sizeof(frame_data.ltm_isp_info.p2_ltm_data));
      memcpy(cam_info->base->ltm_info.p2_ltm_curve,
             frame_data.ltm_isp_info.p2_ltm_curve,
             sizeof(frame_data.ltm_isp_info.p2_ltm_curve));
      memcpy(cam_info->base->ltm_info.p2_ltm_clp,
             frame_data.ltm_isp_info.p2_ltm_clp,
             sizeof(frame_data.ltm_isp_info.p2_ltm_clp));
      void* p_exif = GET_SW_TAG_POINTER(
          LTM, frame_data.ltm_isp_info.ltm_exif_size, cam_info->pIspSwTags);
      if (p_exif) {
        memcpy(p_exif, frame_data.ltm_isp_info.ltm_exif,
               frame_data.ltm_isp_info.ltm_exif_size);
      }
    }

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
    }

    // ATMs
    cam_info->base->rMapping_Info.eFlash = frame_data.mapping_info.eFlash;
    cam_info->base->rMapping_Info.eCustom = frame_data.mapping_info.eCustom;
    cam_info->base->rMapping_Info.eCameraModule =
        frame_data.mapping_info.eCameraModule;

    // IR IRIS
    if (frame_data.ir_isp_info.isp_mode == ISP_MONO) {
      cam_info->base->srcimg_descriptor.format = isphal::kImageFormatMtkRawIR;
    } else {
      cam_info->base->srcimg_descriptor.format =
          isphal::kImageFormatMtkRawBayer;
    }
    auto p_cam_ltm = reinterpret_cast<mtk_cam_uapi_regmap_raw_ltm*>(
          cam_info->base->ltm_info.p1_ltm_data);

    // AISEG set info
    memcpy(cam_info->base->ggm_info.ggm_r3_lut,
           aiseg_data.ggm_table,
           sizeof(aiseg_data.ggm_table));
    MTKISPHAL_LOGD("[%s] idx(%lu) [magic_num:%llu] ret_3a(%d), "
           "ret_aiseg(%d), AwbGain(NoPref): r(%d), g(%d), b(%d), "
           "AwbGain(RPG): r(%d), g(%d), b(%d), "
           "AwbGain(PGN): r(%d), g(%d), b(%d), AWB: CCT(%d), "
           "AE: ISO(%d), DgnGain(%d) FullRatio(%d) Ratio(%d), "
           "AE_PIPEINFO(addr:%p/size:%lu), fake 3a (%d), AIAWB: "
           "ggm_r3[0](0x%08X) ggm_r3[64](0x%08X) ggm_r3[128](0x%08X) "
           "ggm_r3[192](0x%08X) ggm_r3[255](0x%08X), "
           "LTM: valid(%d) blk_num(X:%d/Y:%d), "
           "fw_tcy_en(%d) P1TNCSYO_stt_req_num(%d), "
           "Sl2Gain: 0(%d), 1(%d), 2(%d), 3(%d), 4(%d), "
           "ir status(%d), pModulesCtrl(%p)",
           __FUNCTION__, sensor_idx, magic_num, ret_3a, ret_aiseg,
           frame_data.awb_isp_info.awbgain_nopref.i4R,
           frame_data.awb_isp_info.awbgain_nopref.i4G,
           frame_data.awb_isp_info.awbgain_nopref.i4B,
           frame_data.awb_isp_info.rpg.i4R,
           frame_data.awb_isp_info.rpg.i4G,
           frame_data.awb_isp_info.rpg.i4B,
           frame_data.awb_isp_info.pgn.i4R,
           frame_data.awb_isp_info.pgn.i4G,
           frame_data.awb_isp_info.pgn.i4B,
           frame_data.awb_isp_info.cct,
           frame_data.ae_isp_info.exp_table.table[AE_EXP_MODE_NE_T].gainRA_x100,
           frame_data.ae_isp_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain,
           frame_data.ae_isp_info.calc_table.full_ratio,
           frame_data.ae_isp_info.calc_table.table[AE_EXP_MODE_NE_T].ratio,
           frame_data.ae_isp_info.pipe_info.data(),
           sizeof(frame_data.ae_isp_info.pipe_info),
           fake3Asetting,
           cam_info->base->ggm_info.ggm_r3_lut[0],
           cam_info->base->ggm_info.ggm_r3_lut[64],
           cam_info->base->ggm_info.ggm_r3_lut[128],
           cam_info->base->ggm_info.ggm_r3_lut[192],
           cam_info->base->ggm_info.ggm_r3_lut[255],
           cam_info->base->ltm_info.ltm_valid,
           p_cam_ltm->LTM_BLK_NUM.bits.LTM_BLK_X_NUM,
           p_cam_ltm->LTM_BLK_NUM.bits.LTM_BLK_Y_NUM,
           cam_info->base->fw_me_tcy_info.fw_tcy_en,
           cam_info->base->fw_me_tcy_info.stt_req_id,
           frame_data.lsc_isp_info.sl2_info.i4Gain0,
           frame_data.lsc_isp_info.sl2_info.i4Gain1,
           frame_data.lsc_isp_info.sl2_info.i4Gain2,
           frame_data.lsc_isp_info.sl2_info.i4Gain3,
           frame_data.lsc_isp_info.sl2_info.i4Gain4,
           frame_data.ir_isp_info.isp_mode,
           cam_info->pModulesCtrl);

    if (cam_info->base->mock_camsys) {
      cam_info->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain = 4096;
      MTKISPHAL_LOGD(
          "MockMode fake isp_gain(%d)",
          cam_info->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain);
    }

    MTKISPHAL_LOGD_IF(
        i4DbCheckLogEn,
        "[CAT][ISP][DB_CHECK][3A] magic_num:%llu u8Id:%lu sensor_mode:%d "
        "eFlash:%d targetSize.w:%lu targetSize.h:%lu eApp:%d eSensorFeature:%d "
        "eCustomFeature:%d eFeature:%d eCustom:%d fgFDEnable:%d",
        magic_num, cam_info->base->u8Id,
        cam_info->base->rMapping_Info.eSensorMode,
        cam_info->base->rMapping_Info.eFlash,
        cam_info->base->rCropRzInfo.targetSize.width(),
        cam_info->base->rCropRzInfo.targetSize.height(),
        cam_info->base->rMapping_Info.eApp,
        cam_info->base->rMapping_Info.eSensorFeature,
        cam_info->base->rMapping_Info.eCustomFeature,
        cam_info->base->rMapping_Info.eFeature,
        cam_info->base->rMapping_Info.eCustom, cam_info->base->fgFDEnable);

    // Log for AE Info UT/IT
    CAT_LOGD("[CAT][ISP_AE_SRC] sensor_index:%lu camsysRequestId:%d "
             "aaaResultId:%d dgnGain:%d hdrIso:%d", sensor_idx,
             static_cast<int32_t>(cam_info->base->u8Id),
             static_cast<int32_t>(magic_num),
             cam_info->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain,
             cam_info->base->ae_info.calc_table.full_ratio);
  } else {
    MTKISPHAL_LOGE("[%s] 3a_res_pool(%p) or cam_info(%p) is null !!",
                   __FUNCTION__, res_pool, cam_info);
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
    MTKISPHAL_LOGD("[%s] idx %lu, send 3a data fail", __FUNCTION__, sensor_idx);
  }

  return ret;
}

int HalIspImp::getCamSysMetaTuning(
    mtk::isphal::v1_0::TuningParamP1* tuning_param,
    mtk::isphal::v1_0::ReturnParamP1* p_return) {
  if (tuning_param != NULL) {
    AAA_TRACE_ISP(CASTCAMINFO);

    // Not only dummy for constructor of blockcontrol,
    // but also common code for hwblock of camsys
    IspImgSysControl img_sys_ctrl;
    IspBlockControl* rP1CamInfo;

    // get available caminfo from pre-alloc buffer pool
    std::vector<BlockControlElement> p1_camInfo_list;

    if (getPreAllocBlockControl(1, p1_camInfo_list) == false) {
      MTKISPHAL_LOGE(
          "error not enough free buffer "
          "within the pool of blockcontrol");
      return -2;
    }

    rP1CamInfo = p1_camInfo_list[0].blockControl;
    rP1CamInfo->i4CtrlStage = NSIspTuning::IDXCACHE_STAGE_P1;

    // init buffer from pool
    if (!tuning_param->cam_info->is_camsys_reprocess) {
      rP1CamInfo->init(tuning_param->cam_info, &img_sys_ctrl,
                       tuning_param->cam_info_3a, nullptr,
                       nullptr, tuning_param->pModulesCtrl);
    } else {
      // Ensure shading table is available in reprocessing flow
      rP1CamInfo->init(tuning_param->cam_info, &img_sys_ctrl,
                       tuning_param->cam_info_3a, tuning_param->shading_table,
                       nullptr, tuning_param->pModulesCtrl);
    }

    p_return->exif.valid = tuning_param->is_need_exif ? 1 : 0;

    if (p_return->exif.valid) {
      // Setup ISP EXIF SW TAG Pointer
      AAA_DEBUG_INFO2_T& rDbgIspInfo =
          *reinterpret_cast<AAA_DEBUG_INFO2_T*>(&(p_return->exif.data[0]));
      rP1CamInfo->pIspSwTags =
          reinterpret_cast<void*>(&rDbgIspInfo.rISPDebugInfo.debugInfo.tags[0]);
    }

    AAA_TRACE_END_ISP;

    if (!tuning_param->cam_info->is_camsys_reprocess) {
      AAA_TRACE_ISP(GET3ARESULT);

      get3AResult(m_sensor_idx, tuning_param->aaa_magic_num,
                  tuning_param->subsample_count, tuning_param->cam_info_3a,
                  rP1CamInfo, m_i4DbCheckLogEn);

      AAA_TRACE_END_ISP;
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

    // setup init bit depth for output image
    for (auto& img_pair : p_return->tuning_data->out_image) {
      rP1CamInfo->bitdepth_map[img_pair.second] =
          img_pair.first.getBitDepth();
    }

    // setup buffers to caminfo

    // for reg and dma buffer: shading_table, bpc_table
    p_return->meta_size = sizeof(mtk_cam_uapi_meta_raw_stats_cfg);
    struct mtk_cam_uapi_meta_raw_stats_cfg* reg_out =
        (struct mtk_cam_uapi_meta_raw_stats_cfg*)
            p_return->tuning_data->p1_meta_buffer.getVa();

    reg_out->prot.yuvo_r2_param.drzh2n_fixed_down_ratio =
      rP1CamInfo->base->yuvo_ds_mode_info.yuvo_r2_ds;
    reg_out->prot.yuvo_r4_param.drzh2n_fixed_down_ratio =
      rP1CamInfo->base->yuvo_ds_mode_info.yuvo_r4_ds;

    switch (rP1CamInfo->base->drzh1n_path_select) {
      case MTK_ISP_P1_ME_PATH_R1:
        reg_out->prot.drzh1n_sel.select_control =
          MTK_CAM_UAPI_DRZH1N_SEL_FROM_DRZ1_2;
        break;
      case MTK_ISP_P1_ME_PATH_R3:
        reg_out->prot.drzh1n_sel.select_control =
          MTK_CAM_UAPI_DRZH1N_SEL_FROM_DRZ3_4;
        break;
      case MTK_ISP_P1_ME_PATH_DEPTH:
        reg_out->prot.drzh1n_sel.select_control =
          MTK_CAM_UAPI_DRZH1N_SEL_FROM_CCM_R2;
        break;
      default:
        reg_out->prot.drzh1n_sel.select_control =
          MTK_CAM_UAPI_DRZH1N_SEL_FROM_DRZ1_2;
        MTKISPHAL_LOGE("Unexpected drz1n path select(%d)",
                       rP1CamInfo->base->drzh1n_path_select);
        break;
    }

    // TODO(MTL): also check if need to reset buffer of original p1
    if (tuning_param->cam_info->is_camsys_reprocess) {
      memset(reg_out, 0, p_return->tuning_data->p1_meta_buffer.getBufferSize());
    }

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
    MTKISPHAL_LOGD_IF(
        m_i4LogEn & HALISP_LOG_SETBUF_P1,
        "[%s] tuning_buf address(%p), p_return(%p), "
        "P1 Meta: VA(%#lx), FD(%d), buf size (%lu), "
        "LSC table VA(%#lx)",
        __FUNCTION__, &tuning_buf, p_return,
        p_return->tuning_data->p1_meta_buffer.getVa(),
        p_return->tuning_data->p1_meta_buffer.getFd(),
        p_return->tuning_data->p1_meta_buffer.getBufferSize(),
        p_return->tuning_data->p1_meta_buffer.getVa() +
          offsetof(mtk_cam_uapi_meta_raw_stats_cfg, prot.lsc_param.table));

    // Calculate real register and get tuning buffer here
    AAA_TRACE_D("P1_VLD");
    AAA_TRACE_ISP(P1_VLD);

    int ret = v1::TuningControlFlow::prepareTopControl(
                m_sensor_idx, m_sensor_dev,
                v1_0::kIspPipe_Pass1, rP1CamInfo,
                reinterpret_cast<TopCtrlMgr*>(m_topctrlmgr.get()));

    AAA_TRACE_D("P1_ALLOC_PIPE");

    if (m_tuning_flow_camsys == nullptr) {
      m_tuning_flow_camsys = v1::TuningControlFlow::createInstance(
        m_sensor_idx, m_user_id, m_sensor_dev, kIspPipe_Pass1);
    }

    AAA_TRACE_END_D;

    ret |= m_tuning_flow_camsys->perframe(&tuning_buf, rP1CamInfo);

    AAA_TRACE_END_ISP;
    AAA_TRACE_END_D;

    // read back tuning buffer for p1
    uint32_t read_meta = mtk::isphal::GET_PROP("vendor.isphal.read.camsys.meta",
                                               0);  // 1: enable, 0: disable

    if (read_meta) {
      char outName2[128] = "";
      snprintf(outName2, sizeof(outName2),
               "/data/vendor/camera_dump/tuning_P1.meta");

      FILE* pFile2;

      pFile2 = fopen(outName2, "r");
      if (pFile2 != NULL) {
        if (fread(static_cast<void*>(reg_out), sizeof(uint8_t),
                  sizeof(mtk_cam_uapi_meta_raw_stats_cfg),
                  pFile2) != sizeof(mtk_cam_uapi_meta_raw_stats_cfg)) {
          MTKISPHAL_LOGE("[%s] fread fail", __FUNCTION__);
        }
        fclose(pFile2);
      } else {
        MTKISPHAL_LOGE("[%s] can not fopen for p1 tuning (read)", __FUNCTION__);
      }
    }

    // dump tuning buffer for p1
    uint32_t dump_meta = mtk::isphal::GET_PROP("vendor.isphal.dump.camsys.meta",
                                               0);  // 1: enable, 0: disable

    if (dump_meta) {
      char outName2[128] = "";
      snprintf(outName2, sizeof(outName2),
               "/data/vendor/camera_dump/tuning_%lu_%u_%d_%d.p1_meta",
               m_sensor_dev, static_cast<uint32_t>(tuning_param->magic_num),
               halisp_magic1++, tuning_param->cam_info->is_camsys_reprocess);

      FILE* pFile2;

      pFile2 = fopen(outName2, "w");
      if (pFile2 != NULL) {
        fwrite(static_cast<void*>(reg_out), sizeof(uint8_t),
               sizeof(mtk_cam_uapi_meta_raw_stats_cfg), pFile2);
        fclose(pFile2);
      } else {
        MTKISPHAL_LOGE("[%s] can not fopen for p1 tuning (write)",
                       __FUNCTION__);
      }
    }

    // setup debug msg for p1
    if (m_i4LogEn & HALISP_LOG_GET_P1) {
      tuning_param->debugPreFix = "Calculate";
      printCamsysGetResult(tuning_param, p_return);
    }

    // Get EXIF for CAMSYS
    if (p_return && p_return->exif.valid) {
      // set EXIF info
      v1::HalIspExif::getCamSysDebugInfo(m_sensor_idx, m_sensor_dev,
        m_user_id, rP1CamInfo, p_return);
    }

    // summary adpater return value
    summaryReturnVal(rP1CamInfo);

    AAA_TRACE_ISP(SETISPRESULT43A);

    int ret_3a =
        setISPResultTo3A(tuning_param->magic_num, m_sensor_idx, rP1CamInfo);

    AAA_TRACE_END_ISP;

    if (!ret_3a) {
      MTKISPHAL_LOGE("[%s] ret_3a(%d)", __FUNCTION__, ret_3a);
    }

    if (mtk::isphal::GET_PROP("vendor.debug.isp.ltms.apply_log", 0)) {
      MTKISPHAL_LOGD("[%s][magic_num:%u][LTMS_R1]", __FUNCTION__,
                     static_cast<uint32_t>(tuning_param->magic_num));
      MTKISPHAL_LOGD(
          "[%s][magic_num:%u] "
          "max_div(0x%08X) blkhist_lb(0x%08X) blkhist_mb(0x%08X) "
          "blkhist_ub(0x%08X) blkhist_int(0x%08X) "
          "clip_th_cal(0x%08X) clip_th_lb(0x%08X) "
          "clip_th_hb(0x%08X) glbhist_int(0x%08X)",
          __FUNCTION__, static_cast<uint32_t>(tuning_param->magic_num),
          reg_out->prot.ltms_r1.LTMS_MAX_DIV.val,
          reg_out->prot.ltms_r1.LTMS_BLKHIST_LB.val,
          reg_out->prot.ltms_r1.LTMS_BLKHIST_MB.val,
          reg_out->prot.ltms_r1.LTMS_BLKHIST_UB.val,
          reg_out->prot.ltms_r1.LTMS_BLKHIST_INT.val,
          reg_out->prot.ltms_r1.LTMS_CLIP_TH_CAL.val,
          reg_out->prot.ltms_r1.LTMS_CLIP_TH_LB.val,
          reg_out->prot.ltms_r1.LTMS_CLIP_TH_HB.val,
          reg_out->prot.ltms_r1.LTMS_GLBHIST_INT.val);
    }
    if (mtk::isphal::GET_PROP("vendor.debug.isp.ltm.apply_log", 0)) {
      MTKISPHAL_LOGD("[%s][magic_num:%u][LTM_R1]", __FUNCTION__,
                     static_cast<uint32_t>(tuning_param->magic_num));
      MTKISPHAL_LOGD(
          "[%s][magic_num:%u] "
          "ctrl(0x%08X) blk_num(0x%08X) max_div(0x%08X) "
          "clip(0x%08X) cfg(0x%08X) clip_th(0x%08X) "
          "gain_map(0x%08X) cvnode_grp0(0x%08X) "
          "cvnode_grp1(0x%08X) cvnode_grp2(0x%08X) "
          "cvnode_grp3(0x%08X) cvnode_grp4(0x%08X) "
          "cvnode_grp5(0x%08X) cvnode_grp6(0x%08X) "
          "cvnode_grp7(0x%08X) cvnode_grp8(0x%08X) "
          "cvnode_grp9(0x%08X) cvnode_grp10(0x%08X) "
          "cvnode_grp11(0x%08X) cvnode_grp12(0x%08X) "
          "cvnode_grp13(0x%08X) cvnode_grp14(0x%08X) "
          "cvnode_grp15(0x%08X) cvnode_grp16(0x%08X) "
          "out_str(0x%08X) act_win_x(0x%08X) "
          "act_win_y(0x%08X)",
          __FUNCTION__, static_cast<uint32_t>(tuning_param->magic_num),
          reg_out->prot.ltm_r1.LTM_CTRL.val,
          reg_out->prot.ltm_r1.LTM_BLK_NUM.val,
          reg_out->prot.ltm_r1.LTM_MAX_DIV.val,
          reg_out->prot.ltm_r1.LTM_CLIP.val, reg_out->prot.ltm_r1.LTM_CFG.val,
          reg_out->prot.ltm_r1.LTM_CLIP_TH.val,
          reg_out->prot.ltm_r1.LTM_GAIN_MAP.val,
          reg_out->prot.ltm_r1.LTM_CVNODE_GRP0.val,
          reg_out->prot.ltm_r1.LTM_CVNODE_GRP1.val,
          reg_out->prot.ltm_r1.LTM_CVNODE_GRP2.val,
          reg_out->prot.ltm_r1.LTM_CVNODE_GRP3.val,
          reg_out->prot.ltm_r1.LTM_CVNODE_GRP4.val,
          reg_out->prot.ltm_r1.LTM_CVNODE_GRP5.val,
          reg_out->prot.ltm_r1.LTM_CVNODE_GRP6.val,
          reg_out->prot.ltm_r1.LTM_CVNODE_GRP7.val,
          reg_out->prot.ltm_r1.LTM_CVNODE_GRP8.val,
          reg_out->prot.ltm_r1.LTM_CVNODE_GRP9.val,
          reg_out->prot.ltm_r1.LTM_CVNODE_GRP10.val,
          reg_out->prot.ltm_r1.LTM_CVNODE_GRP11.val,
          reg_out->prot.ltm_r1.LTM_CVNODE_GRP12.val,
          reg_out->prot.ltm_r1.LTM_CVNODE_GRP13.val,
          reg_out->prot.ltm_r1.LTM_CVNODE_GRP14.val,
          reg_out->prot.ltm_r1.LTM_CVNODE_GRP15.val,
          reg_out->prot.ltm_r1.LTM_CVNODE_GRP16.val,
          reg_out->prot.ltm_r1.LTM_OUT_STR.val,
          reg_out->prot.ltm_r1.LTM_ACT_WIN_X.val,
          reg_out->prot.ltm_r1.LTM_ACT_WIN_Y.val);
      MTKISPHAL_LOGD(
          "[%s][magic_num:%u] "
          "curve[0](0x%08X) curve[432](0x%08X) curve[864](0x%08X) "
          "curve[1296](0x%08X) curve[1727](0x%08X) ",
          __FUNCTION__, static_cast<uint32_t>(tuning_param->magic_num),
          reg_out->prot.ltm_r1.LTMTC_CURVE[0].val,
          reg_out->prot.ltm_r1.LTMTC_CURVE[432].val,
          reg_out->prot.ltm_r1.LTMTC_CURVE[864].val,
          reg_out->prot.ltm_r1.LTMTC_CURVE[1296].val,
          reg_out->prot.ltm_r1.LTMTC_CURVE[1727].val);
      MTKISPHAL_LOGD(
          "[%s][magic_num:%u] "
          "clp[0](0x%08X) clp[25](0x%08X) clp[50](0x%08X) "
          "clp[75](0x%08X) clp[107](0x%08X) ",
          __FUNCTION__, static_cast<uint32_t>(tuning_param->magic_num),
          reg_out->prot.ltm_r1.LTMTC_CLP[0].val,
          reg_out->prot.ltm_r1.LTMTC_CLP[25].val,
          reg_out->prot.ltm_r1.LTMTC_CLP[50].val,
          reg_out->prot.ltm_r1.LTMTC_CLP[75].val,
          reg_out->prot.ltm_r1.LTMTC_CLP[107].val);
    }

    // push back caminfo to pool
    releaseBlockControl(p1_camInfo_list);

    return 0;
  } else {
    return -1;
  }
}

int HalIspImp::dump4CamSysModule(
    mtk::isphal::v1_0::TuningParamP1* tuning_param,
    mtk::isphal::v1_0::ReturnParamP1* p_return) {
  if (tuning_param != NULL) {
    AAA_TRACE_ISP(CASTCAMINFO);

    // Not only dummy for constructor of blockcontrol,
    // but also common code for hwblock of camsys
    IspImgSysControl img_sys_ctrl;
    IspBlockControl* rP1CamInfo;

    // get available caminfo from pre-alloc buffer pool
    std::vector<BlockControlElement> p1_camInfo_list;

    if (getPreAllocBlockControl(1, p1_camInfo_list) == false) {
      MTKISPHAL_LOGE(
          "error not enough free buffer "
          "within the pool of blockcontrol");
      return -2;
    }

    rP1CamInfo = p1_camInfo_list[0].blockControl;
    rP1CamInfo->i4CtrlStage = NSIspTuning::IDXCACHE_STAGE_P1;

    // init buffer from pool
    if (!tuning_param->cam_info->is_camsys_reprocess) {
      rP1CamInfo->init(tuning_param->cam_info, &img_sys_ctrl,
                       tuning_param->cam_info_3a, nullptr,
                       nullptr, tuning_param->pModulesCtrl);
    } else {
      // Ensure shading table is available in reprocessing flow
      rP1CamInfo->init(tuning_param->cam_info, &img_sys_ctrl,
                       tuning_param->cam_info_3a, tuning_param->shading_table,
                       nullptr, tuning_param->pModulesCtrl);
    }

    TuningBuffer tuning_buf(
      reinterpret_cast<uint32_t*>(
          (intptr_t)(p_return->tuning_data->p1_meta_buffer.getVa())),
      p_return->tuning_data->p1_meta_buffer.getBufferSize() / 4,
      TuningBuffer::kUseAlais);

    AAA_TRACE_END_ISP;

    m_tuning_flow_camsys->dumpPipeNDD(&tuning_buf, rP1CamInfo);

    // push back caminfo to pool
    releaseBlockControl(p1_camInfo_list);

    return 0;
  } else {
    return -1;
  }
}

int HalIspImp::reportStatus4CamSys(
    mtk::isphal::v1_0::TuningParamP1* tuning_param,
    mtk::isphal::v1_0::ReturnParamP1* p_return) {
  if (m_i4LogEn & HALISP_LOG_COMMON) {
    tuning_param->debugPreFix = "Notify";
    printCamsysGetResult(tuning_param, p_return);
  }

  setCamsysReportStatus(p_return->tuning_data);

  return 0;
}

int HalIspImp::getImgSysMetaTuning(
    mtk::isphal::v1_0::TuningParamDip* tuning_param,
    mtk::isphal::v1_0::ReturnParamDip* result_4_dip) {
  if ((tuning_param->imgsys_info.size() != tuning_param->tuning_stat.size()) ||
      (tuning_param->tuning_stat.size() != result_4_dip->tuning_data.size()))
    return -1;

  mtk::isphal::v1_0::IspImgSysControl* imgsys_info;
  mtk::isphal::IspTuningBufferP2* tuning_data;
  const IspTuningStatisticsP2* tuning_stat;

  int batch_size = tuning_param->imgsys_info.size();

  // get available caminfo from pre-alloc buffer pool
  std::vector<BlockControlElement> p2_camInfo_list;

  if (getPreAllocBlockControl(batch_size, p2_camInfo_list) == false) {
    MTKISPHAL_LOGE(
        "error not enough free buffer "
        "within the pool of blockcontrol");
    return -2;
  }

  // start batch loop here
  int batch_index = 0;
  {
    CAM_TRACE_NAME("ImgSys Preprocess");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                               "ImgSys Preprocess timeout", 5000, 5000,
                               "HalISP");
    for (; batch_index < batch_size; batch_index++) {
      // select correct batch index
      imgsys_info = &tuning_param->imgsys_info[batch_index];
      tuning_stat = tuning_param->tuning_stat[batch_index];
      tuning_data = result_4_dip->tuning_data[batch_index];

      AAA_TRACE_ISP(CASTCAMINFO);

      IspBlockControl* rP2CamInfo = p2_camInfo_list[batch_index].blockControl;

      // init buffer from pool
      rP2CamInfo->init(&tuning_param->cam_info, imgsys_info,
                       tuning_param->cam_info_3a, tuning_param->shading_table,
                       tuning_param->tsfso, tuning_param->pModulesCtrl);

      rP2CamInfo->i4CtrlStage = NSIspTuning::IDXCACHE_STAGE_P2;
      rP2CamInfo->bit_info.enable = tuning_param->bit_info.enable;
      rP2CamInfo->bit_info.hlr_bit = tuning_param->bit_info.hlr_bit;
      rP2CamInfo->bit_info.ltm_bit = tuning_param->bit_info.ltm_bit;

      result_4_dip->exif.valid &= tuning_param->is_need_exif;

      if (result_4_dip->exif.valid) {
        // Setup ISP EXIF SW TAG Pointer
        AAA_DEBUG_INFO2_T& rDbgIspInfo = *reinterpret_cast<AAA_DEBUG_INFO2_T*>(
            &(result_4_dip->exif.data[0]));
        rP2CamInfo->pIspSwTags = reinterpret_cast<void*>(
            &rDbgIspInfo.rISPDebugInfo.debugInfo.tags[0]);
      }
      AAA_TRACE_END_ISP;

      // get ResultInfo
      setupImgsysBlockControlByResultInfo(tuning_data, rP2CamInfo);

      // setup init port id for in image
      if (result_4_dip->raw_in_select.second != NULL) {
        (rP2CamInfo->base_port_select_info)[
          result_4_dip->raw_in_select.first] =
            result_4_dip->raw_in_select.second;
      }

      // setup init port id for out image
      if (result_4_dip->raw_out_select.second != NULL) {
        (rP2CamInfo->base_port_select_info)[
          result_4_dip->raw_out_select.first] =
            result_4_dip->raw_out_select.second;
      }

      // Version of imgsys meta
      rP2CamInfo->base_imgsys->rNdd_info.ndd_data.version =
          (MTK_IMG_META_VERSION_MAJOR)*1000 + (MTK_IMG_META_VERSION_MINOR);

      // set meta buf common part
      result_4_dip->meta_size = sizeof(mtk_img_uapi_meta_raw_stats_cfg);
      auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
          tuning_data->p2_meta_buffer.getVa());

      setupImgsysMetaBufCommonPart(*rP2CamInfo, reg_out);

      setupImgSysBuf4FirmwareALG(tuning_stat, rP2CamInfo);

      recalculation_FDByWarpInfo(rP2CamInfo);

      // Set GMA tonemap curve
      if (rP2CamInfo->base->tone_map_mode == kToneMapModeMaual) {
        auto pGgmMgr = GgmMgr::getInstance(m_sensor_idx, m_user_id);
        pGgmMgr->setTonemapCurve_Red(rP2CamInfo->base->tone_map_curve.red_X,
                                     rP2CamInfo->base->tone_map_curve.red_Y,
                                     &rP2CamInfo->base->tone_map_curve.red_Cnt);
        pGgmMgr->setTonemapCurve_Green(
            rP2CamInfo->base->tone_map_curve.green_X,
            rP2CamInfo->base->tone_map_curve.green_Y,
            &rP2CamInfo->base->tone_map_curve.green_Cnt);
        pGgmMgr->setTonemapCurve_Blue(
            rP2CamInfo->base->tone_map_curve.blue_X,
            rP2CamInfo->base->tone_map_curve.blue_Y,
            &rP2CamInfo->base->tone_map_curve.blue_Cnt);
      }
      AAA_TRACE_D("P2_TOPNATMS");
      AAA_TRACE_ISP(P2_TOPNATMS);

      v1::TuningControlFlow::prepareTopControl(
          m_sensor_idx, m_sensor_dev,
          v1_0::kIspPipe_Pass2, rP2CamInfo,
          reinterpret_cast<TopCtrlMgr*>(m_topctrlmgr.get()));

      AAA_TRACE_END_ISP;
      AAA_TRACE_END_D;
    }
  }

  uint32_t fake_batch =
      mtk::isphal::GET_PROP("vendor.isphal.imgsys.batch.fake", 0);
  uint32_t force_batch =
      mtk::isphal::GET_PROP("vendor.isphal.imgsys.batch.force", 0);

  if ((tuning_param->is_batch == false || fake_batch) && !force_batch) {
    batch_index = 0;

    // select correct batch index
    imgsys_info = &tuning_param->imgsys_info[batch_index];
    tuning_stat = tuning_param->tuning_stat[batch_index];
    tuning_data = result_4_dip->tuning_data[batch_index];

    IspBlockControl* rP2CamInfo = p2_camInfo_list[batch_index].blockControl;

    TuningBuffer tuning_buf(reinterpret_cast<uint32_t*>((intptr_t)(
                                tuning_data->p2_meta_buffer.getVa())),
                            tuning_data->p2_meta_buffer.getBufferSize() / 4,
                            TuningBuffer::kUseAlais);

    // Calculate real register and get tuning buffer here
    AAA_TRACE_D("P2_VLD");
    AAA_TRACE_ISP(P2_VLD);

    bool bTraw  = rP2CamInfo->function_control.test(F_TOP_DB_MODULE_DMN_TRAW);
    bool bDip   = rP2CamInfo->function_control.test(F_TOP_DB_MODULE_DMN_DIP);
    bool bPqDip = rP2CamInfo->function_control.test(F_TOP_DB_MODULE_DMN_PQDIP);
    bool bMe    = rP2CamInfo->function_control.test(F_TOP_DB_MODULE_ME) ||
                  rP2CamInfo->function_control.test(F_TOP_DB_MODULE_MM);
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
defined(ISP_HAL_MT6895)
    bool bWpe   = (tuning_data->wpe_info.size() > 0)? 1 : 0;

    // clear top control
    // no need to lock instance, they are thread safe function
    m_tuning_flow_wpe->resetTopCtrl(&tuning_buf);
    m_tuning_flow_traw->resetTopCtrl(&tuning_buf);
    m_tuning_flow_dip->resetTopCtrl(&tuning_buf);
    m_tuning_flow_pqdip->resetTopCtrl(&tuning_buf);
    m_tuning_flow_me->resetTopCtrl(&tuning_buf);

    AAA_TRACE_D("WPE_VLD");
    AAA_TRACE_ISP(WPE_VLD);

    if (bWpe) {
      m_WpeMtx.lock();
      m_tuning_flow_wpe->perframe(&tuning_buf, rP2CamInfo);
      m_WpeMtx.unlock();
    }

    AAA_TRACE_END_ISP;
    AAA_TRACE_END_D;
#endif

    AAA_TRACE_D("TRAW_VLD");
    AAA_TRACE_ISP(TRAW_VLD);

    if (bTraw) {
      m_TrawMtx.lock();
      m_tuning_flow_traw->perframe(&tuning_buf, rP2CamInfo);
      m_TrawMtx.unlock();
    }

    AAA_TRACE_END_ISP;
    AAA_TRACE_END_D;

    AAA_TRACE_D("DIP_VLD");
    AAA_TRACE_ISP(DIP_VLD);


    if (bDip) {
      m_DipMtx.lock();
      m_tuning_flow_dip->perframe(&tuning_buf, rP2CamInfo);
      m_DipMtx.unlock();
    }

    AAA_TRACE_END_ISP;
    AAA_TRACE_END_D;

    AAA_TRACE_D("PQDIP_VLD");
    AAA_TRACE_ISP(PQDIP_VLD);

    if (bPqDip) {
      m_PqDipMtx.lock();
      m_tuning_flow_pqdip->perframe(&tuning_buf, rP2CamInfo);
      m_PqDipMtx.unlock();
    }

    AAA_TRACE_END_ISP;
    AAA_TRACE_END_D;

    AAA_TRACE_D("ME_VLD");
    AAA_TRACE_ISP(ME_VLD);


    if (bMe) {
      m_MeMtx.lock();
      m_tuning_flow_me->perframe(&tuning_buf, rP2CamInfo);
      m_MeMtx.unlock();
    }

    AAA_TRACE_END_ISP;
    AAA_TRACE_END_D;

    AAA_TRACE_END_ISP;
    AAA_TRACE_END_D;
  } else {
    // body of batch mode
    std::vector<IspBlockControl*> rP2CamInfo_list;
    std::vector<TuningBuffer> tuning_buf_list;

    bool bTraw = false;
    bool bDip = false;
    bool bPqDip = false;
    bool bMe = false;
    bool bWpe = false;
    std::tuple<bool, bool, bool, bool> componentTop =
        std::make_tuple(0, 0, 0, 0);

    for (batch_index = 0; batch_index < batch_size; batch_index++) {
      IspBlockControl* rP2CamInfo = p2_camInfo_list[batch_index].blockControl;

      rP2CamInfo_list.push_back(rP2CamInfo);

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
             rP2CamInfo->function_control.test(F_TOP_DB_MODULE_MM);
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
     defined(ISP_HAL_MT6895)
      bWpe   |=
        (result_4_dip->tuning_data[batch_index]->wpe_info.size() > 0)? 1 : 0;
#endif

      if ((std::get<0>(componentTop) == 0) &&
          (std::get<1>(componentTop) == 0) &&
          (std::get<2>(componentTop) == 0) &&
          (std::get<3>(componentTop) == 0)) {
        // first time
        componentTop = std::make_tuple(bTraw, bDip, bPqDip, bMe);
      } else if ((std::get<0>(componentTop) != bTraw) &&
                 (std::get<1>(componentTop) != bDip) &&
                 (std::get<2>(componentTop) != bPqDip) &&
                 (std::get<3>(componentTop) != bMe)) {
        MTKISPHAL_LOGE(
            "unsupport batch mode accross "
            "different hw component");
        // return -3;
      }
    }

    // Calculate real register and get tuning buffer here
    AAA_TRACE_D("P2_VLD");
    AAA_TRACE_ISP(P2_VLD);

    // no need to lock instance, they are thread safe function
    m_tuning_flow_wpe->batchResetTopCtrl(tuning_buf_list);
    m_tuning_flow_traw->batchResetTopCtrl(tuning_buf_list);
    m_tuning_flow_dip->batchResetTopCtrl(tuning_buf_list);
    m_tuning_flow_pqdip->batchResetTopCtrl(tuning_buf_list);
    m_tuning_flow_me->batchResetTopCtrl(tuning_buf_list);

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
    AAA_TRACE_D("WPE_VLD");
    AAA_TRACE_ISP(WPE_VLD);


    if (bWpe) {
      m_WpeMtx.lock();
      m_tuning_flow_wpe->batchframe(tuning_buf_list, rP2CamInfo_list);
      m_WpeMtx.unlock();
    }

    AAA_TRACE_END_ISP;
    AAA_TRACE_END_D;
#endif

    AAA_TRACE_D("TRAW_VLD");
    AAA_TRACE_ISP(TRAW_VLD);

    if (bTraw) {
      m_TrawMtx.lock();
      m_tuning_flow_traw->batchframe(tuning_buf_list, rP2CamInfo_list);
      m_TrawMtx.unlock();
    }

    AAA_TRACE_END_ISP;
    AAA_TRACE_END_D;

    AAA_TRACE_D("DIP_VLD");
    AAA_TRACE_ISP(DIP_VLD);

    if (bDip) {
      m_DipMtx.lock();
      m_tuning_flow_dip->batchframe(tuning_buf_list, rP2CamInfo_list);
      m_DipMtx.unlock();
    }

    AAA_TRACE_END_ISP;
    AAA_TRACE_END_D;

    AAA_TRACE_D("PQDIP_VLD");
    AAA_TRACE_ISP(PQDIP_VLD);

    if (bPqDip) {
      m_PqDipMtx.lock();
      m_tuning_flow_pqdip->batchframe(tuning_buf_list, rP2CamInfo_list);
      m_PqDipMtx.unlock();
    }

    AAA_TRACE_END_ISP;
    AAA_TRACE_END_D;

    AAA_TRACE_D("ME_VLD");
    AAA_TRACE_ISP(ME_VLD);

    if (bMe) {
      m_MeMtx.lock();
      m_tuning_flow_me->batchframe(tuning_buf_list, rP2CamInfo_list);
      m_MeMtx.unlock();
    }

    AAA_TRACE_END_ISP;
    AAA_TRACE_END_D;

    AAA_TRACE_END_ISP;
    AAA_TRACE_END_D;
  }

  {
    CAM_TRACE_NAME("ImgSys Postprocess");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                               "ImgSys Postprocess timeout", 5000, 5000,
                               "HalISP");
    for (batch_index = 0; batch_index < batch_size; batch_index++) {
      // select correct batch index
      tuning_stat = tuning_param->tuning_stat[batch_index];
      tuning_data = result_4_dip->tuning_data[batch_index];

      IspBlockControl* rP2CamInfo = p2_camInfo_list[batch_index].blockControl;

      // set meta buf common part
      auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
          tuning_data->p2_meta_buffer.getVa());

      // 1: enable, 0: disable
      uint32_t dump_meta =
          mtk::isphal::GET_PROP("vendor.isphal.dump.imgsys.meta", 0);

      if (dump_meta) {
        char outName2[128] = "";
        snprintf(outName2, sizeof(outName2),
                 "/data/vendor/camera_dump/tuning_%lu_%u_%d.p2_meta",
                 m_sensor_dev,
                 static_cast<uint32_t>(tuning_param->cam_info.u8Id),
                 halisp_magic2++);

        FILE* pFile2;

        pFile2 = fopen(outName2, "w");
        if (pFile2 != NULL) {
          fwrite(static_cast<void*>(reg_out), sizeof(uint8_t),
                 sizeof(mtk_img_uapi_meta_raw_stats_cfg), pFile2);
          fclose(pFile2);
        } else {
          MTKISPHAL_LOGE("[%s] can not fopen for p1 tuning (write)",
                         __FUNCTION__);
        }
      }

      // Get GMA tonemap curve
      if (rP2CamInfo->base->tone_map_mode == kToneMapModeMaual) {
        int32_t i = 0;
        int32_t i4NumPt;
        float *pIn, *pOut;
        auto pGgmMgr = GgmMgr::getInstance(m_sensor_idx, m_user_id);
        rP2CamInfo->base->tone_map_curve = {};
        pGgmMgr->getTonemapCurve_Red(pIn, pOut, &i4NumPt);
        for (i = 0; i < i4NumPt; i++) {
          rP2CamInfo->base->tone_map_curve.red_X[i] = pIn[i];
          rP2CamInfo->base->tone_map_curve.red_Y[i] = pOut[i];
        }
        pGgmMgr->getTonemapCurve_Green(pIn, pOut, &i4NumPt);
        for (i = 0; i < i4NumPt; i++) {
          rP2CamInfo->base->tone_map_curve.green_X[i] = pIn[i];
          rP2CamInfo->base->tone_map_curve.green_Y[i] = pOut[i];
        }
        pGgmMgr->getTonemapCurve_Blue(pIn, pOut, &i4NumPt);
        for (i = 0; i < i4NumPt; i++) {
          rP2CamInfo->base->tone_map_curve.blue_X[i] = pIn[i];
          rP2CamInfo->base->tone_map_curve.blue_Y[i] = pOut[i];
        }
      }

      // debug info
      if (result_4_dip->exif.valid) {
        v1::HalIspExif::getImgSysDebugInfo(m_sensor_idx, m_sensor_dev,
          m_user_id, rP2CamInfo, result_4_dip);
      }

      // For AE Real Time Viewer
      if (m_i4AeRtvEn)
        setAeRtvHdrIso(rP2CamInfo);

      // summary adpater return value
      summaryReturnVal(rP2CamInfo);
    }

    if (m_i4LogEn & HALISP_LOG_COMMON)
      printImgsysGetResult(tuning_param, result_4_dip);

    // push back caminfo to pool
    releaseBlockControl(p2_camInfo_list);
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
      {
        auto pTncMgr = TncMgr::getInstance(m_sensor_idx, m_user_id);
        if (pTncMgr == nullptr) {
          MTKISPHAL_LOGE("tnc mgr is null !");
          return -1;
        }
        *reinterpret_cast<int32_t*>(iArg1) = pTncMgr->getLatest_GtmCurrGain();
        break;
      }
    default:

      MTKISPHAL_LOGD("[%s] Unsupport Command(%d)", __FUNCTION__, eISPCtrl);
      return -ENOTSUP;
  }
  return 0;
}

bool HalIspImp::getPreAllocBlockControl(
    uint32_t request_size,
    std::vector<BlockControlElement>& camInfo_list) {
  if (rP1CamInfo_list_index_que.size() < request_size)
    return false;

  for (uint32_t i = 0; i < request_size; i++) {
    BlockControlElement el;

    m_qMutex.lock();

    el.pre_alloc_idx = rP1CamInfo_list_index_que.front();

    el.blockControl = &rP1CamInfo_list[el.pre_alloc_idx];

    rP1CamInfo_list_index_que.pop_front();

    if (rP1CamInfo_list_index_que.size() < 10)
      MTKISPHAL_LOGW("[%s] low pool size to blockcontrol (%lu)", __FUNCTION__,
                     rP1CamInfo_list_index_que.size());

    m_qMutex.unlock();

    camInfo_list.push_back(el);
  }

  return true;
}

bool HalIspImp::releaseBlockControl(
    std::vector<BlockControlElement>& camInfo_list) {
  m_qMutex.lock();

  for (auto caminfo : camInfo_list) {
    rP1CamInfo_list_index_que.push_back(caminfo.pre_alloc_idx);
  }

  m_qMutex.unlock();

  return true;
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

  {
     mcam::Dataspace in_data_space =
       tuning_data->in_image.first.getColorSpace();
     ctrl->in_color_space.push_back(in_data_space);

     for (auto& image_dec : tuning_data->out_image) {
       mcam::Dataspace out_data_space = image_dec.first.getColorSpace();
       ctrl->out_color_space.push_back(out_data_space);
     }

     MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_P1,
                       "Color space for P1 in %x", in_data_space);
  }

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
  if (ctrl->base_imgsys->total_frame_num) {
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
    MTKISPHAL_LOGE("PQInfo size error size(%d)", pq_size);
  } else if (pq_size != 0) {
    // get ndd layer for avoiding .ispinfo name duplicate
    ctrl->base_imgsys->rNdd_info.ndd_data.layer = pq_info[0].ndd_layer;

    for (int i = 0; i < pq_size; ++i) {
      const mtk::isphal::PQInfo& mw_pq_info = pq_info[i];
      ctrl->all_pq_info.port_info[i].serial_id = mw_pq_info.serial_id;
      MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_P2,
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
        MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_P2,
                          "PQInfo force off size/index(%d/%d)", pq_size, i);
      } else {
        MTKISPHAL_LOGE("undefined PQControl enum");
      }
    }
  }

  for (uint32_t i = 0; i < wpe_size; i++) {
    if ((wpe_info[i].buf_id >= 0) && (wpe_info[i].buf_id < 3)) {
      ctrl->all_wpe_info.port_info[wpe_info[i].buf_id].is_valid = true;
      ctrl->all_wpe_info.port_info[wpe_info[i].buf_id].is_motion =
          wpe_info[i].is_motion;
    } else {
      MTKISPHAL_LOGE("Illegal wpe index");
    }
    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_P2,
                      "WPE info (%u, id: %d, motion: %d)", i,
                      wpe_info[i].buf_id, wpe_info[i].is_motion);
  }

  // setup color space for in/out image
  {
     mcam::Dataspace in_data_space =
       tuning_data->in_image.first.getColorSpace();
     ctrl->in_color_space.push_back(in_data_space);

     for (auto& image_dec : tuning_data->out_image) {
       mcam::Dataspace out_data_space = image_dec.first.getColorSpace();
       ctrl->out_color_space.push_back(out_data_space);
     }

     MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_P2,
                       "Color space for P2 in %x", in_data_space);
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

      mtk::isphal::Size p1_OutSize(
        ctrl->base->rCropRzInfo.sTGout.width(),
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

bool HalIspImp::setFDInfo2Ctrl(IspPerframeControl& rP1CamInfo,
       void* prFaces) {
  if (rP1CamInfo.fgFDEnable) {
    MtkCameraFaceMetadata* pFaces =
        reinterpret_cast<MtkCameraFaceMetadata*>(prFaces);
    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_FD,
                      "[%s] faceMagicNo(%d), faceNum(%d)", __FUNCTION__,
                      pFaces->magicNo, pFaces->number_of_faces);

    isphal::CAMERA_TUNING_FD_INFO_T fd_tuning_info;
    memset(&fd_tuning_info, 0, sizeof(isphal::CAMERA_TUNING_FD_INFO_T));
    fd_tuning_info.FD_magicNo = pFaces->magicNo;
    fd_tuning_info.FaceNum = pFaces->number_of_faces;
    static_assert(sizeof(pFaces->YUVsts) <= sizeof(fd_tuning_info.YUVsts),
                  "face struct YUVsts size error");
    static_assert(
        sizeof(pFaces->GenderLabel) <= sizeof(fd_tuning_info.fld_GenderLabel),
        "face struct fld_GenderLabel size error");
    static_assert(
        sizeof(pFaces->fld_GenderInfo) <= sizeof(fd_tuning_info.fld_GenderInfo),
        "face struct fld_GenderInfo size error");
    static_assert(sizeof(pFaces->fld_rop) <= sizeof(fd_tuning_info.fld_rop),
                  "face struct fld_rop size error");

    memcpy(&(fd_tuning_info.YUVsts), &(pFaces->YUVsts), sizeof(pFaces->YUVsts));
    memcpy(&(fd_tuning_info.fld_GenderLabel), &(pFaces->GenderLabel),
           sizeof(pFaces->GenderLabel));
    memcpy(&(fd_tuning_info.fld_GenderInfo), &(pFaces->fld_GenderInfo),
           sizeof(pFaces->fld_GenderInfo));
    memcpy(&(fd_tuning_info.fld_rop), &(pFaces->fld_rop),
           sizeof(pFaces->fld_rop));
    memcpy(&(fd_tuning_info.Landmark_CV), &(pFaces->fa_cv),
           sizeof(pFaces->fa_cv));

    fd_tuning_info.GenderNum = pFaces->genderNum;
    fd_tuning_info.LandmarkNum = pFaces->poseNum;

    // FD TCY
    fd_tuning_info.tcy_index = pFaces->tcy_index;
    fd_tuning_info.tcy_uv_gain = pFaces->tcy_uv_gain;
    memcpy(&(fd_tuning_info.tcy_y_curve), &(pFaces->tcy_y_curve),
           sizeof(pFaces->tcy_y_curve));

    MUINT32 FaceArea = 0;
    MUINT32 temp_area = 0;

    if (pFaces->number_of_faces != 0) {
      // calculate face TG size
      int i = 0;
      mtk::hal3a::mtk_3a_area area;

      for (i = 0; i < pFaces->number_of_faces; i++) {
        fd_tuning_info.fld_rip[i] = pFaces->posInfo[i].rip_dir;

        // face
        area.left = pFaces->faces[i].rect[0];    // Left
        area.top = pFaces->faces[i].rect[1];     // Top
        area.right = pFaces->faces[i].rect[2];   // Right
        area.bottom = pFaces->faces[i].rect[3];  // Bottom
        area.weight = 0;

        area = _clipArea(rP1CamInfo.rCropRzInfo.sTGout.width(),
                         rP1CamInfo.rCropRzInfo.sTGout.height(), area);
        MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_FD,
                          "After _transformArea x0(%d), y0(%d), x1(%d), y1(%d)",
                          area.left, area.top, area.right, area.bottom);

        fd_tuning_info.rect[i][0] = area.left;
        fd_tuning_info.rect[i][1] = area.top;
        fd_tuning_info.rect[i][2] = area.right;
        fd_tuning_info.rect[i][3] = area.bottom;

        if (pFaces->fa_cv[i] > 0) {  // 0 is invalid value
          // left eye
          area.left = pFaces->leyex0[i];    // Left
          area.top = pFaces->leyey0[i];     // Top
          area.right = pFaces->leyex1[i];   // Right
          area.bottom = pFaces->leyey1[i];  // Bottom

          area = _clipArea(rP1CamInfo.rCropRzInfo.sTGout.width(),
                           rP1CamInfo.rCropRzInfo.sTGout.height(), area);
          fd_tuning_info.Face_Leye[i][0] = area.left;
          fd_tuning_info.Face_Leye[i][1] = area.top;
          fd_tuning_info.Face_Leye[i][2] = area.right;
          fd_tuning_info.Face_Leye[i][3] = area.bottom;

          // right eye
          area.left = pFaces->reyex0[i];    // Left
          area.top = pFaces->reyey0[i];     // Top
          area.right = pFaces->reyex1[i];   // Right
          area.bottom = pFaces->reyey1[i];  // Bottom

          area = _clipArea(rP1CamInfo.rCropRzInfo.sTGout.width(),
                           rP1CamInfo.rCropRzInfo.sTGout.height(), area);
          fd_tuning_info.Face_Reye[i][0] = area.left;
          fd_tuning_info.Face_Reye[i][1] = area.top;
          fd_tuning_info.Face_Reye[i][2] = area.right;
          fd_tuning_info.Face_Reye[i][3] = area.bottom;
        }
      }
    }

    if (pFaces->FDResultDomain == P2F0_AFTER_WARP) {
      rP1CamInfo.rFdInfo.bAfterWarping = true;
    }

    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_FD,
      "[%s] FDResultDomain(%d), rFdInfo.bAfterWarping(%d)",
      __FUNCTION__,
      pFaces->FDResultDomain,
      rP1CamInfo.rFdInfo.bAfterWarping);

    memcpy(&(rP1CamInfo.rFdInfo), &fd_tuning_info,
           sizeof(isphal::CAMERA_TUNING_FD_INFO_T));

    for (int i = 0; i < rP1CamInfo.rFdInfo.FaceNum; i++) {
      MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_FD,
                        "[%s] fld_GenderLabel: %d ", __FUNCTION__,
                        rP1CamInfo.rFdInfo.fld_GenderLabel[i]);

      for (int j = 0; j < 5; j++) {
        MTKISPHAL_LOGD_IF(
            m_i4LogEn & HALISP_LOG_SET_FD,
            "[%s] faceNum(%d), rP1CamInfo.rFdInfo.YUVsts[%d][%d]: %d ",
            __FUNCTION__, rP1CamInfo.rFdInfo.FaceNum, i, j,
            rP1CamInfo.rFdInfo.YUVsts[i][j]);
      }
    }

    if (rP1CamInfo.rFdInfo.FaceNum != 0) {
      rP1CamInfo.rMapping_Info.eFaceDetection = EFaceDetection_Yes;
      MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_FD,
                        "[%s] EFaceDetection_Yes", __FUNCTION__);
    } else {
      rP1CamInfo.rMapping_Info.eFaceDetection = EFaceDetection_No;
      MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_FD, "[%s] EFaceDetection_No",
                        __FUNCTION__);
    }
  } else {
    memset(&(rP1CamInfo.rFdInfo), 0, sizeof(isphal::CAMERA_TUNING_FD_INFO_T));
  }
  return true;
}


bool HalIspImp::recalculation_FDByWarpInfo(IspBlockControl* ctrl) {
  MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_FD,
                    "[%s] feature(%d), stage(%s), ReqID(%lu), faceMagicNo(%d)",
                    __FUNCTION__,
                    ctrl->base_imgsys->rMapping_Info.eFeature,
                    Stage_str[ctrl->base_imgsys->rMapping_Info.eStage].c_str(),
                    ctrl->base->u8Id,
                    ctrl->base->rFdInfo.FD_magicNo);

  ctrl->base_imgsys->rFdInfo_p2Domain = ctrl->base->rFdInfo;

  // Considering p2 reset precise fd info, face num in "base" would change
  if (ctrl->base->rFdInfo.FaceNum != 0) {
    ctrl->base_imgsys->rMapping_Info.eFaceDetection = EFaceDetection_Yes;
    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_FD,
                      "[%s] imgsys EFaceDetection_Yes", __FUNCTION__);
  } else {
    ctrl->base_imgsys->rMapping_Info.eFaceDetection = EFaceDetection_No;
    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_FD,
                      "[%s] imgsys EFaceDetection_No",
                      __FUNCTION__);
  }

  MTKISPHAL_LOGD_IF(
    m_i4LogEn & HALISP_LOG_SET_FD,
    "[%s] afterWarp(%d), feature(%d), scale(%d), TG(%lu, %lu), "
    "P1 FullSize (%d), P1 Crop(xywh)=(%d, %d, %lu, %lu), P1 Out(%lu, %lu)",
    __FUNCTION__,
    ctrl->base_imgsys->rFdInfo_p2Domain.bAfterWarping,
    ctrl->base_imgsys->rMapping_Info.eFeature,
    ctrl->base_imgsys->tnr_fw_config.scaleIndex,
    ctrl->base->rCropRzInfo.sTGout.width(),
    ctrl->base->rCropRzInfo.sTGout.height(),
    ctrl->base_imgsys->rCropRzInfo.bP1_FullSize,
    ctrl->base_imgsys->rCropRzInfo.rP1_Crop.pos().x(),
    ctrl->base_imgsys->rCropRzInfo.rP1_Crop.pos().y(),
    ctrl->base_imgsys->rCropRzInfo.rP1_Crop.size().width(),
    ctrl->base_imgsys->rCropRzInfo.rP1_Crop.size().height(),
    ctrl->base_imgsys->rCropRzInfo.rP1_OutSize.width(),
    ctrl->base_imgsys->rCropRzInfo.rP1_OutSize.height());

  // FD Coordinate Transformation
  // Step1. P1 Crop,Resize
  NSCam::FDUtil::InResizeParam p1CropRzInfo = {};

  p1CropRzInfo.flagInResize =
      !ctrl->base_imgsys->rCropRzInfo.bP1_FullSize;

  if (p1CropRzInfo.flagInResize) {
    if ((ctrl->base_imgsys->rCropRzInfo.rP1_Crop.size().width() == 0) ||
       (ctrl->base_imgsys->rCropRzInfo.rP1_Crop.size().height() == 0)) {
       MTKISPHAL_LOGD_IF(
         m_i4LogEn & HALISP_LOG_SET_FD, "P1 Crop Out Size Error");
       ctrl->base_imgsys->rFdInfo_p2Domain.bISPRecalculation = false;
       return true;
    }

    p1CropRzInfo.resizeOffset.x =
        ctrl->base_imgsys->rCropRzInfo.rP1_Crop.pos().x();
    p1CropRzInfo.resizeOffset.y =
        ctrl->base_imgsys->rCropRzInfo.rP1_Crop.pos().y();

    p1CropRzInfo.resizeScale.w = static_cast<int>(
      ctrl->base_imgsys->rCropRzInfo.rP1_OutSize.width() * 1024 /
      ctrl->base_imgsys->rCropRzInfo.rP1_Crop.size().width());

    p1CropRzInfo.resizeScale.h = static_cast<int>(
      ctrl->base_imgsys->rCropRzInfo.rP1_OutSize.height() * 1024 /
      ctrl->base_imgsys->rCropRzInfo.rP1_Crop.size().height());

    MTKISPHAL_LOGD_IF(
        m_i4LogEn & HALISP_LOG_SET_FD,
        "[%s] InResizeParam CropRz En (%d), Ofst(%d, %d),"
        "ratio_x1024 (%d, %d)",
        __FUNCTION__,
        p1CropRzInfo.flagInResize,
        p1CropRzInfo.resizeOffset.x,
        p1CropRzInfo.resizeOffset.y,
        p1CropRzInfo.resizeScale.w,
        p1CropRzInfo.resizeScale.h);
  }

  MTKISPHAL_LOGD_IF(
      m_i4LogEn & HALISP_LOG_SET_FD,
      "[%s] WarpOut(%d, %d) SW Crop (xywh)=(%d, %d, %lu, %lu), "
      "P2 inSize (%lu, %lu)",
      __FUNCTION__,
      ctrl->base_imgsys->rWarpingInfo.CRT_CROP_WD,
      ctrl->base_imgsys->rWarpingInfo.CRT_CROP_HT,
      ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.pos().x(),
      ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.pos().y(),
      ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.size().width(),
      ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.size().height(),
      ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width(),
      ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height());

  // Step2. Warping
  NSCam::FDUtil::WarpParam warpInfo = {};
  warpInfo.warpXArray =
      reinterpret_cast<int*>(ctrl->warp_map_x.getVa());
  warpInfo.warpYArray =
      reinterpret_cast<int*>(ctrl->warp_map_y.getVa());

  warpInfo.flagWarp =
      (warpInfo.warpXArray && warpInfo.warpYArray) ?
      true : false;

  if (warpInfo.flagWarp) {
    warpInfo.warpBufferSize.w =
      ctrl->warp_map_x.getBufferSize();
    warpInfo.warpBufferSize.h =
      ctrl->warp_map_y.getBufferSize();

    // note that grid of warp_map_x and warp_map_y are the same.
    warpInfo.warpMapSize.w =
      static_cast<int>(ctrl->warp_map_x.getWidth());
    warpInfo.warpMapSize.h =
      static_cast<int>(ctrl->warp_map_x.getHeight());

    // note that stride of warp_map_x and warp_map_y are the same.
    warpInfo.warpStride =
      ctrl->warp_map_x.getStride();
    warpInfo.outSize.w = ctrl->base_imgsys->rWarpingInfo.CRT_CROP_WD;
    warpInfo.outSize.h = ctrl->base_imgsys->rWarpingInfo.CRT_CROP_HT;
  }


  MTKISPHAL_LOGD_IF(
      m_i4LogEn & HALISP_LOG_SET_FD,
      "[%s] warpInfo En(%d), warpX(%p, %d), warpY(%p, %d) stride(%d), "
      "WarpGrid(%d, %d), WarpOut(%d, %d)",
      __FUNCTION__, warpInfo.flagWarp,
      warpInfo.warpXArray, warpInfo.warpBufferSize.w,
      warpInfo.warpYArray, warpInfo.warpBufferSize.h,
      warpInfo.warpStride,
      warpInfo.warpMapSize.w, warpInfo.warpMapSize.h,
      warpInfo.outSize.w, warpInfo.outSize.h);

  // Step3. SW Crop, Resize & TRAW Resize Effect
  NSCam::FDUtil::OutResizeParam swCropRzInfo = {};
  int srcWidth, srcHeight = 0;

  swCropRzInfo.flagOutResize = false;
  swCropRzInfo.resizeOffset.x = 0;
  swCropRzInfo.resizeOffset.y = 0;

  if (ctrl->base_imgsys->rCropRzInfo.bP2In_SW_Crop_En) {
      swCropRzInfo.flagOutResize = true;
      swCropRzInfo.resizeOffset.x =
        ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.pos().x();
      swCropRzInfo.resizeOffset.y =
        ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.pos().y();
      srcWidth =
        ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.size().width();
      srcHeight =
        ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.size().height();
  } else if (warpInfo.flagWarp) {
      srcWidth =
        ctrl->base_imgsys->rWarpingInfo.CRT_CROP_WD;
      srcHeight =
        ctrl->base_imgsys->rWarpingInfo.CRT_CROP_HT;
  } else {
      srcWidth =
        ctrl->base_imgsys->rCropRzInfo.rP1_OutSize.width();
      srcHeight =
        ctrl->base_imgsys->rCropRzInfo.rP1_OutSize.height();
  }

  // consider resize
  if ((srcWidth  != ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width()) ||
      (srcHeight != ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height())) {
      swCropRzInfo.flagOutResize = true;
  }

  // have to consider 3 case:
  // 1. only crop 2. only resize 3. crop + resize
  // note: resize include TRAW recontructor small img effect
  if (swCropRzInfo.flagOutResize) {
    if (srcWidth == 0 || srcHeight == 0) {
      MTKISPHAL_LOGD_IF(
         m_i4LogEn & HALISP_LOG_SET_FD, "Before P2 Resize, Src Size Error");
      ctrl->base_imgsys->rFdInfo_p2Domain.bISPRecalculation = false;
      return true;
    }
    swCropRzInfo.resizeScale.w = static_cast<int>(
      ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width() * 1024 /
      srcWidth);

    swCropRzInfo.resizeScale.h = static_cast<int>(
      ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height() * 1024 /
      srcHeight);
  }

  // Special case 1
  // MCNR IDI Stage Use F0 Size for FD in TNC Algo
  if ((ctrl->base_imgsys->rMapping_Info.eAction != EAction_Capture) &&
      (ctrl->base_imgsys->tnr_fw_config.scaleIndex ==
         ctrl->base_imgsys->tnr_fw_config.totalScaleNo - 1)) {
      swCropRzInfo.resizeScale.w = 1024;
      swCropRzInfo.resizeScale.h = 1024;
      // Only consider TRAW Resize, how about SW Resize?
  }

  // Special case 2
  // 3rd Party Warping
  if (ctrl->base_imgsys->rFdInfo_p2Domain.bAfterWarping) {
      p1CropRzInfo.flagInResize = false;
      warpInfo.flagWarp = false;
      MTKISPHAL_LOGD_IF(
          m_i4LogEn & HALISP_LOG_SET_FD,
          "[%s] Action (%d), Scale Index (%d), MaxScale(%d)",
          __FUNCTION__,
          ctrl->base_imgsys->rMapping_Info.eAction,
          ctrl->base_imgsys->tnr_fw_config.scaleIndex,
          ctrl->base_imgsys->tnr_fw_config.totalScaleNo);
  }

  MTKISPHAL_LOGD_IF(
      m_i4LogEn & HALISP_LOG_SET_FD,
      "[%s] Action (%d), Scale Index (%d), MaxScale(%d), "
      "P1CropRz(%d), Warp(%d)",
      __FUNCTION__,
      ctrl->base_imgsys->rMapping_Info.eAction,
      ctrl->base_imgsys->tnr_fw_config.scaleIndex,
      ctrl->base_imgsys->tnr_fw_config.totalScaleNo,
      p1CropRzInfo.flagInResize,
      warpInfo.flagWarp);

  MTKISPHAL_LOGD_IF(
      m_i4LogEn & HALISP_LOG_SET_FD,
      "[%s] swCropRzInfo En(%d), Crop (%d, %d), rto_x1024(%d, %d), "
      "P2 In(%lu, %lu), Src(%d, %d)",
      __FUNCTION__,
      swCropRzInfo.flagOutResize,
      swCropRzInfo.resizeOffset.x, swCropRzInfo.resizeOffset.y,
      swCropRzInfo.resizeScale.w, swCropRzInfo.resizeScale.h,
      ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width(),
      ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height(),
      srcWidth, srcHeight);

  // Step4. Other Info
  int faceNUM = ctrl->base->rFdInfo.FaceNum;
  MTKISPHAL_LOGD_IF(
      m_i4LogEn & HALISP_LOG_SET_FD,
      "[%s] face Num(%d)",    __FUNCTION__, faceNUM);
  // (Face, Reye, Leye) * max face num * (TopLeft, BottomRight) * (x ,y)
  int target_fd_point[3 * 15 * 2 * 2] = {};
  int rect_ofst = faceNUM * 0 * 4;
  int leye_ofst = faceNUM * 1 * 4;
  int reye_ofst = faceNUM * 2 * 4;

  for (int i = 0; i < faceNUM; i++) {
    // face part
    target_fd_point[rect_ofst + 4 * i + 0] =
        ctrl->base->rFdInfo.rect[i][0];  // X, left
    target_fd_point[rect_ofst + 4 * i + 1] =
        ctrl->base->rFdInfo.rect[i][1];  // Y, Top
    target_fd_point[rect_ofst + 4 * i + 2] =
        ctrl->base->rFdInfo.rect[i][2];  // X, Right
    target_fd_point[rect_ofst + 4 * i + 3] =
        ctrl->base->rFdInfo.rect[i][3];  // Y, Bottom

    // Leye part
    target_fd_point[leye_ofst + 4 * i + 0] =
        ctrl->base->rFdInfo.Face_Leye[i][0];  // X, left
    target_fd_point[leye_ofst + 4 * i + 1] =
        ctrl->base->rFdInfo.Face_Leye[i][1];  // Y, Top
    target_fd_point[leye_ofst + 4 * i + 2] =
        ctrl->base->rFdInfo.Face_Leye[i][2];  // X, Right
    target_fd_point[leye_ofst + 4 * i + 3] =
        ctrl->base->rFdInfo.Face_Leye[i][3];  // Y, Bottom

    // Reye part
    target_fd_point[reye_ofst + 4 * i + 0] =
        ctrl->base->rFdInfo.Face_Reye[i][0];  // X, left
    target_fd_point[reye_ofst + 4 * i + 1] =
        ctrl->base->rFdInfo.Face_Reye[i][1];  // Y, Top
    target_fd_point[reye_ofst + 4 * i + 2] =
        ctrl->base->rFdInfo.Face_Reye[i][2];  // X, Right
    target_fd_point[reye_ofst + 4 * i + 3] =
        ctrl->base->rFdInfo.Face_Reye[i][3];  // Y, Bottom

    MTKISPHAL_LOGD_IF(
        m_i4LogEn & HALISP_LOG_SET_FD,
        "[%s] Face Rect Before Warp(%d), LT(%d, %d), RB(%d, %d)",
        __FUNCTION__, i, ctrl->base->rFdInfo.rect[i][0],
        ctrl->base->rFdInfo.rect[i][1],
        ctrl->base->rFdInfo.rect[i][2],
        ctrl->base->rFdInfo.rect[i][3]);
    MTKISPHAL_LOGD_IF(
        m_i4LogEn & HALISP_LOG_SET_FD,
        "[%s] Face Leye Before Warp(%d), LT(%d, %d), RB(%d, %d)",
        __FUNCTION__, i, ctrl->base->rFdInfo.Face_Leye[i][0],
        ctrl->base->rFdInfo.Face_Leye[i][1],
        ctrl->base->rFdInfo.Face_Leye[i][2],
        ctrl->base->rFdInfo.Face_Leye[i][3]);
    MTKISPHAL_LOGD_IF(
        m_i4LogEn & HALISP_LOG_SET_FD,
        "[%s] Face Reye Before Warp(%d), LT(%d, %d), RB(%d, %d)",
        __FUNCTION__, i, ctrl->base->rFdInfo.Face_Reye[i][0],
        ctrl->base->rFdInfo.Face_Reye[i][1],
        ctrl->base->rFdInfo.Face_Reye[i][2],
        ctrl->base->rFdInfo.Face_Reye[i][3]);
  }

  NSCam::FDUtil::fwAlgoCalculate_CoordinateTransformByWarpInfo(
    &(target_fd_point[0]),
    (3 * ctrl->base->rFdInfo.FaceNum * 2),
    p1CropRzInfo, warpInfo, swCropRzInfo,
    &(target_fd_point[0]));

  for (int i = 0; i < faceNUM; i++) {
    // face part
    ctrl->base_imgsys->rFdInfo_p2Domain.rect[i][0] =
        target_fd_point[rect_ofst + 4 * i + 0];
    ctrl->base_imgsys->rFdInfo_p2Domain.rect[i][1] =
        target_fd_point[rect_ofst + 4 * i + 1];
    ctrl->base_imgsys->rFdInfo_p2Domain.rect[i][2] =
        target_fd_point[rect_ofst + 4 * i + 2];
    ctrl->base_imgsys->rFdInfo_p2Domain.rect[i][3] =
        target_fd_point[rect_ofst + 4 * i + 3];

    // Leye part
    ctrl->base_imgsys->rFdInfo_p2Domain.Face_Leye[i][0] =
        target_fd_point[leye_ofst + 4 * i + 0];
    ctrl->base_imgsys->rFdInfo_p2Domain.Face_Leye[i][1] =
        target_fd_point[leye_ofst + 4 * i + 1];
    ctrl->base_imgsys->rFdInfo_p2Domain.Face_Leye[i][2] =
        target_fd_point[leye_ofst + 4 * i + 2];
    ctrl->base_imgsys->rFdInfo_p2Domain.Face_Leye[i][3] =
        target_fd_point[leye_ofst + 4 * i + 3];

    // Reye part
    ctrl->base_imgsys->rFdInfo_p2Domain.Face_Reye[i][0] =
        target_fd_point[reye_ofst + 4 * i + 0];
    ctrl->base_imgsys->rFdInfo_p2Domain.Face_Reye[i][1] =
        target_fd_point[reye_ofst + 4 * i + 1];
    ctrl->base_imgsys->rFdInfo_p2Domain.Face_Reye[i][2] =
        target_fd_point[reye_ofst + 4 * i + 2];
    ctrl->base_imgsys->rFdInfo_p2Domain.Face_Reye[i][3] =
        target_fd_point[reye_ofst + 4 * i + 3];

    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_FD,
                      "[%s] Face Rect After Warp(%d), LT(%d, %d), RB(%d, %d)",
                      __FUNCTION__, i,
                      ctrl->base_imgsys->rFdInfo_p2Domain.rect[i][0],
                      ctrl->base_imgsys->rFdInfo_p2Domain.rect[i][1],
                      ctrl->base_imgsys->rFdInfo_p2Domain.rect[i][2],
                      ctrl->base_imgsys->rFdInfo_p2Domain.rect[i][3]);
    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_FD,
                      "[%s] Face Leye After Warp(%d), LT(%d, %d), RB(%d, %d)",
                      __FUNCTION__, i,
                      ctrl->base_imgsys->rFdInfo_p2Domain.Face_Leye[i][0],
                      ctrl->base_imgsys->rFdInfo_p2Domain.Face_Leye[i][1],
                      ctrl->base_imgsys->rFdInfo_p2Domain.Face_Leye[i][2],
                      ctrl->base_imgsys->rFdInfo_p2Domain.Face_Leye[i][3]);
    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_FD,
                      "[%s] Face Reye After Warp(%d), LT(%d, %d), RB(%d, %d)",
                      __FUNCTION__, i,
                      ctrl->base_imgsys->rFdInfo_p2Domain.Face_Reye[i][0],
                      ctrl->base_imgsys->rFdInfo_p2Domain.Face_Reye[i][1],
                      ctrl->base_imgsys->rFdInfo_p2Domain.Face_Reye[i][2],
                      ctrl->base_imgsys->rFdInfo_p2Domain.Face_Reye[i][3]);
  }

  ctrl->base_imgsys->rFdInfo_p2Domain.bISPRecalculation = true;

  return true;
}

bool HalIspImp::setupImgsysMetaBufCommonPart(const IspBlockControl& ctrl,
                                             void* meta_buf) {
  auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(meta_buf);

  reg_out->meta_size = sizeof(mtk_img_uapi_meta_raw_stats_cfg);
  reg_out->sensor_param.sensor_device = m_sensor_dev;
  reg_out->sensor_param.sensor_index = m_sensor_idx;
  reg_out->sensor_param.sensor_mode =
      ctrl.base_imgsys->rMapping_Info.eSensorMode;
  reg_out->sensor_param.tg_width = ctrl.base->rCropRzInfo.sTGout.width();
  reg_out->sensor_param.tg_height = ctrl.base->rCropRzInfo.sTGout.height();
  HALISP_ASSERT((reg_out->sensor_param.tg_width != 0) &&
                (reg_out->sensor_param.tg_height != 0),
                "tg_width(%d) or tg_height(%d) equal to zero",
                reg_out->sensor_param.tg_width,
                reg_out->sensor_param.tg_height);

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

  reg_out->prot.pq_serial_num_param.serial_num_p1a =
      ctrl.all_pq_info.port_info[0].serial_id;
  reg_out->prot.pq_serial_num_param.serial_num_p1b =
      ctrl.all_pq_info.port_info[1].serial_id;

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
      case kISPExtBif_IN_FWMM_MMG_FBFST:
        ctrl->in_fw_mm_mmg_fbfst =
            reinterpret_cast<int32_t*>(entry.second.getVa());
        break;
      case kISPExtBif_IN_FWMM_MMG_RST:
        ctrl->in_fw_mm_mmg_rst =
            reinterpret_cast<uint32_t*>(entry.second.getVa());
        break;
      case kISPExtBif_IN_WPE_BW_INFO:
        ctrl->in_wpe_bw_info =
            reinterpret_cast<uint32_t*>(entry.second.getVa());
        break;
      case kISPExtBif_IN_GYRO_MV:
        ctrl->in_gyro_mv = entry.second;
        break;
      case kISPExtBif_OUT_FWME_FST:
        ctrl->out_fw_me_fst = reinterpret_cast<uint32_t*>(entry.second.getVa());
        break;
      case kISPExtBif_OUT_FWMM_MMG_FBFST:
        ctrl->out_fw_mm_mmg_fbfst =
            reinterpret_cast<int32_t*>(entry.second.getVa());
        break;
      case kISPExtBif_OUT_FWMM_MMG_RST:
        ctrl->out_fw_mm_mmg_rst =
            reinterpret_cast<uint32_t*>(entry.second.getVa());
        break;
      case kISPExtBif_OUT_FWMM_MIL:
        ctrl->out_fw_mm_mil = reinterpret_cast<uint32_t*>(entry.second.getVa());
        break;
      case kISPExtBif_IN_WARP_MAP_X:
        ctrl->warp_map_x = entry.second;
        break;
      case kISPExtBif_IN_WARP_MAP_Y:
        ctrl->warp_map_y = entry.second;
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
        MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_FD,
            "[%s] Re-Pair Precise FD Info", __FUNCTION__);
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
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895)
    _tnc_stats_available = tnc_stat->tnc_stats_available;
    _tnch_stats_available = tnc_stat->tnch_stats_available;
    _tncb_stats_available = tnc_stat->tncb_stats_available;
    _tncy_stats_available = tnc_stat->tncy_stats_available;
#else
    _tnc_stats_available =
        tnc_stat->tnc_t1_stats_available || tnc_stat->tnc_d1_stats_available;
    _tnch_stats_available =
        tnc_stat->tnch_t1_stats_available || tnc_stat->tnch_d1_stats_available;
    _tncb_stats_available =
        tnc_stat->tncb_t1_stats_available || tnc_stat->tncb_d1_stats_available;
    _tncy_stats_available =
        tnc_stat->tncy_t1_stats_available || tnc_stat->tncy_d1_stats_available;
#endif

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

#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895)
  MTKISPHAL_LOGD_IF(
      m_i4LogEn & HALISP_LOG_SET_P2,
      "[%s] (f,s,c,fs) = (%d, %d, %d, %d), "
      "Get me  stat (me0, me1) = (%p, %p), "
      "(FST0, FMB, FST1) = (%d, %d, %d), "
      "Get tnc stat (%p), (%d, %d, %d, %d)",
      __FUNCTION__, ctrl->base_imgsys->rMapping_Info.eFeature,
      ctrl->base_imgsys->rMapping_Info.eStage,
      ctrl->base_imgsys->rMapping_Info.eCustomFeature,
      ctrl->base_imgsys->rMapping_Info.eSensorFeature, me0_stat, me1_stat,
      _me0_frame_status_available, _me0_feature_match_blocks_l0_available,
      _me1_frame_status_available, tnc_stat, _tnc_stats_available,
      _tnch_stats_available, _tncb_stats_available, _tncy_stats_available);
#else
  MTKISPHAL_LOGD_IF(
      m_i4LogEn & HALISP_LOG_SET_P2,
      "[%s] (f,s,c,fs) = (%d, %d, %d, %d), "
      "Get me  stat (me0, me1) = (%p, %p), "
      "(FST0, FMB, FST1) = (%d, %d, %d), "
      "Get tnc stat (%p), (%d, %d, %d, %d)",
      __FUNCTION__, ctrl->base_imgsys->rMapping_Info.eFeature,
      ctrl->base_imgsys->rMapping_Info.eStage,
      ctrl->base_imgsys->rMapping_Info.eCustomFeature,
      ctrl->base_imgsys->rMapping_Info.eSensorFeature, me0_stat, me1_stat,
      _me0_frame_status_available, _me0_feature_match_blocks_l0_available,
      _me1_frame_status_available, tnc_stat, _tnc_stats_available,
      _tnch_stats_available, _tncb_stats_available, _tncy_stats_available);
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
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895)
  // for cac_enable & tncs_r1_enable
  MTKISPHAL_LOGP(
    "[FrameNo: %u, %u] %s(%lu), Due(%d), Reproc(%d), "
    "(f,s,c,fs) = (%d, %d, %d, %d), "
    "reproc(%d), "
    "aa(%d), af(%d), "
    "dgn(%d, %d), flk(%d), tsf(%d), wb(%d, %d, %d, %d), "
    "lsc(%d), hlr(%d), ltm(%d), ltms(%d), "
    "dm(%d), bpc(r1:%d/r2:%d/r3:%d), cac(%d), "
    "obc(r1:%d/r2:%d/r3:%d), ccm(r1:%d/r2:%d/r3:%d), "
    "ggm(r1:%d/r2:%d/r3:%d), g2c(r1:%d/r2:%d/r3:%d), "
    "tcy(r1:%d/r2:%d), tncs(r1:%d), fus(%d, %d), "
    "drz1n_sel(%d)",
    static_cast<uint32_t>(tuning_param->magic_num),
    static_cast<uint32_t>(tuning_param->aaa_magic_num),
    tuning_param->debugPreFix.c_str(),
    m_sensor_idx,
    tuning_param->tuning_control.fgDue,
    tuning_param->cam_info->is_camsys_reprocess,
    tuning_param->cam_info->rMapping_Info.eFeature,
    tuning_param->cam_info->rMapping_Info.eStage,
    tuning_param->cam_info->rMapping_Info.eCustomFeature,
    tuning_param->cam_info->rMapping_Info.eSensorFeature,
    tuning_param->cam_info->is_camsys_reprocess,
    reg_out->ae_awb_enable, reg_out->af_enable, reg_out->dgn_enable,
    reg_out->dgn_param.gain, reg_out->flk_enable, reg_out->tsf_enable,
    reg_out->wb_enable, reg_out->wb_param.gain_r, reg_out->wb_param.gain_g,
    reg_out->wb_param.gain_b, reg_out->prot.lsc_enable,
    reg_out->prot.hlr_enable, reg_out->prot.ltm_enable,
    reg_out->prot.ltms_enable, reg_out->prot.dm_tuning_enable,
    reg_out->prot.bpc_r1_enable, reg_out->prot.bpc_r2_enable,
    reg_out->prot.bpc_r3_enable, reg_out->prot.cac_enable,
    reg_out->prot.obc_r1_enable, reg_out->prot.obc_r2_enable,
    reg_out->prot.obc_r3_enable, reg_out->prot.ccm_r1_enable,
    reg_out->prot.ccm_r2_enable, reg_out->prot.ccm_r3_enable,
    reg_out->prot.ggm_r1_tuning_enable, reg_out->prot.ggm_r2_tuning_enable,
    reg_out->prot.ggm_r3_tuning_enable, reg_out->prot.g2c_r1_enable,
    reg_out->prot.g2c_r2_enable, reg_out->prot.g2c_r3_enable,
    reg_out->prot.tcy_r1_enable, reg_out->prot.tcy_r2_enable,
    reg_out->prot.tncs_r1_enable, reg_out->prot.fus_enable,
    reg_out->prot.fus_r1.FUS_RATIO_AE.bits.FUS_HDR_RATIO_0,
    reg_out->prot.drzh1n_sel.select_control);
#else
#if SUPPORT_QuadBayer == 1
  MTKISPHAL_LOGP(
    "[FrameNo: %u, %u] %s(%lu), Due(%d), Reproc(%d), EN: aa(%d), af(%d), "
    "dgn(%d, %d), flk(%d), tsf(%d), wb(%d, %d, %d, %d), "
    "lsc(%d), hlr(%d), ltm(%d), ltms(%d), "
    "dm(%d), bpc(r1:%d/r2:%d/r3:%d), "
    "obc(r1:%d/r2:%d/r3:%d), ccm(r1:%d/r2:%d/r3:%d), "
    "ggm(r1:%d/r2:%d/r3:%d), g2c(r1:%d/r2:%d/r3:%d), "
    "tcy(r1:%d/r2:%d), qbpc(%d), qrm (%d), "
    "yuv0_ds(r2:%d/r4:%d), fus(%d, %d), "
    "drz1n_sel(%d)",
    static_cast<uint32_t>(tuning_param->magic_num),
    static_cast<uint32_t>(tuning_param->aaa_magic_num),
    tuning_param->debugPreFix.c_str(),
    m_sensor_idx,
    tuning_param->tuning_control.fgDue,
    tuning_param->cam_info->is_camsys_reprocess,
    reg_out->ae_awb_enable, reg_out->af_enable, reg_out->dgn_enable,
    reg_out->dgn_param.gain, reg_out->flk_enable, reg_out->tsf_enable,
    reg_out->wb_enable, reg_out->wb_param.gain_r, reg_out->wb_param.gain_g,
    reg_out->wb_param.gain_b, reg_out->prot.lsc_enable,
    reg_out->prot.hlr_enable, reg_out->prot.ltm_enable,
    reg_out->prot.ltms_enable, reg_out->prot.dm_tuning_enable,
    reg_out->prot.bpc_r1_enable, reg_out->prot.bpc_r2_enable,
    reg_out->prot.bpc_r3_enable, reg_out->prot.obc_r1_enable,
    reg_out->prot.obc_r2_enable, reg_out->prot.obc_r3_enable,
    reg_out->prot.ccm_r1_enable, reg_out->prot.ccm_r2_enable,
    reg_out->prot.ccm_r3_enable, reg_out->prot.ggm_r1_tuning_enable,
    reg_out->prot.ggm_r2_tuning_enable, reg_out->prot.ggm_r3_tuning_enable,
    reg_out->prot.g2c_r1_enable, reg_out->prot.g2c_r2_enable,
    reg_out->prot.g2c_r3_enable, reg_out->prot.tcy_r1_enable,
    reg_out->prot.tcy_r2_enable, reg_out->prot.qbpc_enable,
    reg_out->prot.qrm_tuning_enable,
    reg_out->prot.yuvo_r2_param.drzh2n_fixed_down_ratio,
    reg_out->prot.yuvo_r4_param.drzh2n_fixed_down_ratio,
    reg_out->prot.fus_enable,
    reg_out->prot.fus_r1.FUS_RATIO_AE.bits.FUS_HDR_RATIO_0,
    reg_out->prot.drzh1n_sel.select_control);
#else
#ifdef ISP_HAL_MT6879
  MTKISPHAL_LOGP(
    "[FrameNo: %u, %u] %s(%lu), Due(%d), Reproc(%d), EN: aa(%d), af(%d), "
    "dgn(%d, %d), flk(%d), tsf(%d), wb(%d, %d, %d, %d), "
    "lsc(%d), hlr(%d), ltm(%d), ltms(%d), "
    "dm(%d), bpc(r1:%d/r2:%d), "
    "obc(r1:%d/r2:%d), ccm(r1:%d/r2:%d/r3:%d), "
    "ggm(r1:%d/r2:%d/r3:%d), g2c(r1:%d/r2:%d/r3:%d), "
    "tcy(r1:%d/r2:%d), yuv0_ds(r2:%d/r4:%d), "
    "drz1n_sel(%d)",
    static_cast<uint32_t>(tuning_param->magic_num),
    static_cast<uint32_t>(tuning_param->aaa_magic_num),
    tuning_param->debugPreFix.c_str(),
    m_sensor_idx,
    tuning_param->tuning_control.fgDue,
    tuning_param->cam_info->is_camsys_reprocess,
    reg_out->ae_awb_enable, reg_out->af_enable, reg_out->dgn_enable,
    reg_out->dgn_param.gain, reg_out->flk_enable, reg_out->tsf_enable,
    reg_out->wb_enable, reg_out->wb_param.gain_r, reg_out->wb_param.gain_g,
    reg_out->wb_param.gain_b, reg_out->prot.lsc_enable,
    reg_out->prot.hlr_enable, reg_out->prot.ltm_enable,
    reg_out->prot.ltms_enable, reg_out->prot.dm_tuning_enable,
    reg_out->prot.bpc_r1_enable, reg_out->prot.bpc_r2_enable,
    reg_out->prot.obc_r1_enable, reg_out->prot.obc_r2_enable,
    reg_out->prot.ccm_r1_enable, reg_out->prot.ccm_r2_enable,
    reg_out->prot.ccm_r3_enable, reg_out->prot.ggm_r1_tuning_enable,
    reg_out->prot.ggm_r2_tuning_enable, reg_out->prot.ggm_r3_tuning_enable,
    reg_out->prot.g2c_r1_enable, reg_out->prot.g2c_r2_enable,
    reg_out->prot.g2c_r3_enable, reg_out->prot.tcy_r1_enable,
    reg_out->prot.tcy_r2_enable,
    reg_out->prot.yuvo_r2_param.drzh2n_fixed_down_ratio,
    reg_out->prot.yuvo_r4_param.drzh2n_fixed_down_ratio,
    reg_out->prot.drzh1n_sel.select_control);
#else
  MTKISPHAL_LOGP(
    "[FrameNo: %u, %u] %s(%lu), Due(%d), Reproc(%d), EN: aa(%d), af(%d), "
    "dgn(%d, %d), flk(%d), tsf(%d), wb(%d, %d, %d, %d), "
    "lsc(%d), hlr(%d), ltm(%d), ltms(%d), "
    "dm(%d), bpc(r1:%d/r2:%d/r3:%d), "
    "obc(r1:%d/r2:%d/r3:%d), ccm(r1:%d/r2:%d/r3:%d), "
    "ggm(r1:%d/r2:%d/r3:%d), g2c(r1:%d/r2:%d/r3:%d), "
    "tcy(r1:%d/r2:%d), yuv0_ds(r2:%d/r4:%d), fus(%d, %d), "
    "drz1n_sel(%d)",
    static_cast<uint32_t>(tuning_param->magic_num),
    static_cast<uint32_t>(tuning_param->aaa_magic_num),
    tuning_param->debugPreFix.c_str(),
    m_sensor_idx,
    tuning_param->tuning_control.fgDue,
    tuning_param->cam_info->is_camsys_reprocess,
    reg_out->ae_awb_enable, reg_out->af_enable, reg_out->dgn_enable,
    reg_out->dgn_param.gain, reg_out->flk_enable, reg_out->tsf_enable,
    reg_out->wb_enable, reg_out->wb_param.gain_r, reg_out->wb_param.gain_g,
    reg_out->wb_param.gain_b, reg_out->prot.lsc_enable,
    reg_out->prot.hlr_enable, reg_out->prot.ltm_enable,
    reg_out->prot.ltms_enable, reg_out->prot.dm_tuning_enable,
    reg_out->prot.bpc_r1_enable, reg_out->prot.bpc_r2_enable,
    reg_out->prot.bpc_r3_enable, reg_out->prot.obc_r1_enable,
    reg_out->prot.obc_r2_enable, reg_out->prot.obc_r3_enable,
    reg_out->prot.ccm_r1_enable, reg_out->prot.ccm_r2_enable,
    reg_out->prot.ccm_r3_enable, reg_out->prot.ggm_r1_tuning_enable,
    reg_out->prot.ggm_r2_tuning_enable, reg_out->prot.ggm_r3_tuning_enable,
    reg_out->prot.g2c_r1_enable, reg_out->prot.g2c_r2_enable,
    reg_out->prot.g2c_r3_enable, reg_out->prot.tcy_r1_enable,
    reg_out->prot.tcy_r2_enable,
    reg_out->prot.yuvo_r2_param.drzh2n_fixed_down_ratio,
    reg_out->prot.yuvo_r4_param.drzh2n_fixed_down_ratio,
    reg_out->prot.fus_enable,
    reg_out->prot.fus_r1.FUS_RATIO_AE.bits.FUS_HDR_RATIO_0,
    reg_out->prot.drzh1n_sel.select_control);
#endif
#endif
#endif
}


void HalIspImp::printImgsysGetResult(v1_0::TuningParamDip* tuning_param,
                                     v1_0::ReturnParamDip* p_retrun) {
  const mtk::isphal::IspTuningBufferP2* tuning_data;
  const IspTuningStatisticsP2* tuning_stat;

  std::string buffAsStdStr = "";

  int batch_size = tuning_param->imgsys_info.size();

  // start batch loop here
  int batch_index = 0;
  int snprintf_ret = 0;
  for (; batch_index < batch_size; batch_index++) {
    // select correct batch index
    tuning_stat = tuning_param->tuning_stat[batch_index];
    tuning_data = p_retrun->tuning_data[batch_index];

    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
        tuning_data->p2_meta_buffer.getVa());

    char buff[1024];

#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895)
    // for rzh4n6t_p1a/b & cac & hpx
    snprintf_ret = snprintf(
        buff, sizeof(buff),
        "[ImgsysOut %u] bat(%d), [i=(%d)], "
        "(f,s,c,fs) = (%d, %d, %d, %d), "
        "addr(%#lx), fd (%d), size %lu, "
        "LSCI (%p), DMGI (%p), "
        "dgn(%d, %d), wb(%d, %d, %d, %d), "
        "dm(%d), rzh2n(%d, %d, %d, %d, %d, %d), "
        "ggm(%d), qrm(%d), rec(%d), rzh4n6t(%d, %d), "
        "[traw %d], "
        "bpc(%d), c2g(%d), cac(%d), ccm(%d), g2cx(%d), hlr(%d), "
        "iggm(%d), lsc(%d), ltm(%d), obc(%d), qbpc(%d), tcy(%d), "
        "tncs(%d), "
        "[dip %d], "
        "aks(%d), cnr(%d), ee(%d), hpx(%d, %d), ndg(%d), "
        "snrs(%d), snr(%d), tcy(%d, %d), tnc(%d), tnr(%d)"
        "[pq-dip %d], "
        "tdshp(%d, %d), "
        "[me %d] ",
        static_cast<uint32_t>(tuning_param->cam_info.u8Id),
        tuning_param->is_batch, batch_index,
        tuning_param->imgsys_info[batch_index].rMapping_Info.eFeature,
        tuning_param->imgsys_info[batch_index].rMapping_Info.eStage,
        tuning_param->imgsys_info[batch_index].rMapping_Info.eCustomFeature,
        tuning_param->imgsys_info[batch_index].rMapping_Info.eSensorFeature,
        tuning_data->p2_meta_buffer.getVa(),
        tuning_data->p2_meta_buffer.getFd(),
        tuning_data->p2_meta_buffer.getBufferSize(),
        tuning_data->p2_meta_buffer.getVa() +
            offsetof(mtk_img_uapi_meta_raw_stats_cfg, prot.lsc_param.table),
        tuning_data->p2_meta_buffer.getVa() +
            offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                     prot.snr_d1_param.snri_alpha_map),
        reg_out->dgn_enable, reg_out->dgn_param.gain, reg_out->wb_enable,
        reg_out->wb_param.gain_r, reg_out->wb_param.gain_g,
        reg_out->wb_param.gain_b, reg_out->prot.dm_t1_tuning_enable,
        reg_out->prot.drzh2n_t1_tuning_enable,
        reg_out->prot.drzh2n_t2_tuning_enable,
        reg_out->prot.drzh2n_t3_tuning_enable,
        reg_out->prot.drzh2n_t4_tuning_enable,
        reg_out->prot.drzh2n_t5_tuning_enable,
        reg_out->prot.drzh2n_t6_tuning_enable,
        reg_out->prot.ggm_t1_tuning_enable, reg_out->prot.qrm_t1_tuning_enable,
        reg_out->prot.rec_d1_tuning_enable,
        reg_out->prot.rzh4n6t_p1a_tuning_enable,
        reg_out->prot.rzh4n6t_p1b_tuning_enable,
        reg_out->prot.traw_tuning_enable, reg_out->prot.bpc_t1_enable,
        reg_out->prot.c2g_t1_enable, reg_out->prot.cac_t1_enable,
        reg_out->prot.ccm_t1_enable, reg_out->prot.g2cx_t1_enable,
        reg_out->prot.hlr_t1_enable, reg_out->prot.iggm_t1_enable,
        reg_out->prot.lsc_t1_enable, reg_out->prot.ltm_t1_enable,
        reg_out->prot.obc_t1_enable, reg_out->prot.qbpc_t1_enable,
        reg_out->prot.tcy_t1_enable, reg_out->prot.tncs_t1_tuning_enable,
        reg_out->prot.dip_tuning_enable, reg_out->prot.aks_d1_enable,
        reg_out->prot.cnr_d1_enable, reg_out->prot.ee_d1_enable,
        reg_out->prot.hpx_d1_enable, reg_out->prot.hpx_d2_enable,
        reg_out->prot.ndg_d1_enable, reg_out->prot.snrs_d1_enable,
        reg_out->prot.snr_d1_enable, reg_out->prot.tcy_d1_enable,
        reg_out->prot.tcy_d2_enable, reg_out->prot.tnc_d1_enable,
        reg_out->prot.tnr_d1_enable, reg_out->prot.pq_dip_tuning_enable,
        reg_out->prot.tdshp_p1a_enable, reg_out->prot.tdshp_p1b_enable,
        reg_out->prot.me_e1_enable);
    if (snprintf_ret < 0)
      MTKISPHAL_LOGE("snprintf fail");
#else
#ifdef TRAW_WO_RAW_MOD
    snprintf_ret = snprintf(
        buff, sizeof(buff),
        "[ImgsysOut %u] bat(%d), [i=(%d)], "
        "(f,s,c,fs) = (%d, %d, %d, %d), "
        "addr(%#lx), fd (%d), size %lu, "
        "LSCI (%p), DMGI (%p), "
        "dgn(%d, %d), wb(%d, %d, %d, %d), "
        "dm(%d), rzh2n(t1:%d,t2:%d,t3:%d,t4:%d,t5:%d,t6:%d), "
        "ggm(%d),  qrm(%d), rec(%d), rzh4n6t(p1a:%d, p1b:%d), "
        "[traw %d], "
        "c2g(%d), ccm(%d), g2cx(%d), iggm(%d), tcy(%d), tncs(%d), "
        "[dip %d], "
        "aks(%d), cnr(%d), ee(%d), hpx(d1:%d, d2:%d), ndg(%d), "
        "snrs(%d), snr(%d), tcy(d1:%d, d2:%d), tnc(%d), tnr(%d)"
        "[pq-dip %d], "
        "tdshp(p1a:%d, p1b:%d), "
        "[me %d]",
        __FUNCTION__, static_cast<uint32_t>(tuning_param->cam_info.u8Id),
        tuning_param->is_batch, batch_index,
        tuning_param->imgsys_info[batch_index].rMapping_Info.eFeature,
        tuning_param->imgsys_info[batch_index].rMapping_Info.eStage,
        tuning_param->imgsys_info[batch_index].rMapping_Info.eCustomFeature,
        tuning_param->imgsys_info[batch_index].rMapping_Info.eSensorFeature,
        tuning_data->p2_meta_buffer.getVa(),
        tuning_data->p2_meta_buffer.getFd(),
        tuning_data->p2_meta_buffer.getBufferSize(),
        tuning_data->p2_meta_buffer.getVa() +
            offsetof(mtk_img_uapi_meta_raw_stats_cfg, prot.lsc_param.table),
        tuning_data->p2_meta_buffer.getVa() +
            offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                     prot.snr_d1_param.snri_alpha_map),
        reg_out->dgn_enable, reg_out->dgn_param.gain, reg_out->wb_enable,
        reg_out->wb_param.gain_r, reg_out->wb_param.gain_g,
        reg_out->wb_param.gain_b, reg_out->prot.dm_t1_tuning_enable,
        reg_out->prot.drzh2n_t1_tuning_enable,
        reg_out->prot.drzh2n_t2_tuning_enable,
        reg_out->prot.drzh2n_t3_tuning_enable,
        reg_out->prot.drzh2n_t4_tuning_enable,
        reg_out->prot.drzh2n_t5_tuning_enable,
        reg_out->prot.drzh2n_t6_tuning_enable,
        reg_out->prot.ggm_t1_tuning_enable, reg_out->prot.rec_d1_tuning_enable,
        reg_out->prot.traw_tuning_enable, reg_out->prot.c2g_t1_enable,
        reg_out->prot.ccm_t1_enable, reg_out->prot.g2cx_t1_enable,
        reg_out->prot.iggm_t1_enable, reg_out->prot.tcy_t1_enable,
        reg_out->prot.tncs_t1_tuning_enable, reg_out->prot.dip_tuning_enable,
        reg_out->prot.aks_d1_enable, reg_out->prot.cnr_d1_enable,
        reg_out->prot.ee_d1_enable, reg_out->prot.hpx_d1_enable,
        reg_out->prot.hpx_d2_enable, reg_out->prot.ndg_d1_enable,
        reg_out->prot.snrs_d1_enable, reg_out->prot.snr_d1_enable,
        reg_out->prot.tcy_d1_enable, reg_out->prot.tcy_d2_enable,
        reg_out->prot.tnc_d1_enable, reg_out->prot.tnr_d1_enable,
        reg_out->prot.pq_dip_tuning_enable, reg_out->prot.tdshp_p1a_enable,
        reg_out->prot.tdshp_p1b_enable, reg_out->prot.me_e1_enable);
    if (snprintf_ret < 0)
      MTKISPHAL_LOGE("snprintf fail");
#else

    // alloc log buffer
    char buff_traw[256];
    char buff_dip[256];
    char buff_pq_dip[64];
    char buff_rest[64];

    snprintf_ret = snprintf(
        buff, sizeof(buff),
        "[ImgsysOut %u] bat(%d), [i=%d], "
        "(f,s,c,fs)=(%d, %d, %d, %d), "
        "addr(%#lx), fd(%d), offset(%lu), size(%lu), ",
        static_cast<uint32_t>(tuning_param->cam_info.u8Id),
        tuning_param->is_batch, batch_index,
        tuning_param->imgsys_info[batch_index].rMapping_Info.eFeature,
        tuning_param->imgsys_info[batch_index].rMapping_Info.eStage,
        tuning_param->imgsys_info[batch_index].rMapping_Info.eCustomFeature,
        tuning_param->imgsys_info[batch_index].rMapping_Info.eSensorFeature,
        tuning_data->p2_meta_buffer.getVa(),
        tuning_data->p2_meta_buffer.getFd(),
        tuning_data->p2_meta_buffer.getOffset(),
        tuning_data->p2_meta_buffer.getBufferSize());
    if (snprintf_ret < 0)
      MTKISPHAL_LOGE("snprintf fail");

    if (reg_out->prot.traw_tuning_enable) {
#ifdef ISP_HAL_MT6879
      if (!tuning_param->is_batch) {
        snprintf_ret = snprintf(
          buff_traw, sizeof(buff_traw),
          "[traw %d], "
          "dgn(%d, %d), wb(%d, %d, %d, %d), "
          "dm(%d), rzh2n(%d, %d, %d, %d, %d, %d, %d, %d, %d), "
          "drzs4n(%d), drzs8t(%d), ggm(%d), "
          "bpc(%d), c2g(%d), ccm(%d), g2cx(%d), hlr(%d), "
          "iggm(%d), lsc(%d), ltm(%d), obc(%d), tcy(%d), "
          "tncs(%d)",
          reg_out->prot.traw_tuning_enable,
          reg_out->dgn_enable,
          reg_out->dgn_param.gain, reg_out->wb_enable, reg_out->wb_param.gain_r,
          reg_out->wb_param.gain_g, reg_out->wb_param.gain_b,
          reg_out->prot.dm_t1_tuning_enable,
          reg_out->prot.drzh2n_t1_tuning_enable,
          reg_out->prot.drzh2n_t2_tuning_enable,
          reg_out->prot.drzh2n_t3_tuning_enable,
          reg_out->prot.drzh2n_t4_tuning_enable,
          reg_out->prot.drzh2n_t5_tuning_enable,
          reg_out->prot.drzh2n_t6_tuning_enable,
          reg_out->prot.drzh2n_t7_tuning_enable,
          reg_out->prot.drzh2n_t8_tuning_enable,
          reg_out->prot.drzh2n_t9_tuning_enable,
          reg_out->prot.drzs4n_t1_tuning_enable,
          reg_out->prot.drzs8t_t1_tuning_enable,
          reg_out->prot.ggm_t1_tuning_enable,
          reg_out->prot.bpc_t1_enable, reg_out->prot.c2g_t1_enable,
          reg_out->prot.ccm_t1_enable, reg_out->prot.g2cx_t1_enable,
          reg_out->prot.hlr_t1_enable, reg_out->prot.iggm_t1_enable,
          reg_out->prot.lsc_t1_enable, reg_out->prot.ltm_t1_enable,
          reg_out->prot.obc_t1_enable, reg_out->prot.tcy_t1_enable,
          reg_out->prot.tncs_t1_tuning_enable);
        if (snprintf_ret < 0)
          MTKISPHAL_LOGE("snprintf fail");
      } else {
        snprintf_ret = snprintf(
          buff_traw, sizeof(buff_traw),
          "[traw %d], "
          "rzh2n(%d, %d, %d, %d, %d, %d, %d, %d, %d), "
          "drzs4n(%d), drzs8t(%d), ggm(%d), "
          "c2g(%d), ccm(%d), g2cx(%d), "
          "iggm(%d), tcy(%d), "
          "tncs(%d)",
          reg_out->prot.traw_tuning_enable,
          reg_out->prot.drzh2n_t1_tuning_enable,
          reg_out->prot.drzh2n_t2_tuning_enable,
          reg_out->prot.drzh2n_t3_tuning_enable,
          reg_out->prot.drzh2n_t4_tuning_enable,
          reg_out->prot.drzh2n_t5_tuning_enable,
          reg_out->prot.drzh2n_t6_tuning_enable,
          reg_out->prot.drzh2n_t7_tuning_enable,
          reg_out->prot.drzh2n_t8_tuning_enable,
          reg_out->prot.drzh2n_t9_tuning_enable,
          reg_out->prot.drzs4n_t1_tuning_enable,
          reg_out->prot.drzs8t_t1_tuning_enable,
          reg_out->prot.ggm_t1_tuning_enable,
          reg_out->prot.c2g_t1_enable,
          reg_out->prot.ccm_t1_enable, reg_out->prot.g2cx_t1_enable,
          reg_out->prot.iggm_t1_enable,
          reg_out->prot.tcy_t1_enable,
          reg_out->prot.tncs_t1_tuning_enable);
        if (snprintf_ret < 0)
          MTKISPHAL_LOGE("snprintf fail");
      }
#else
    if (!tuning_param->is_batch) {
      snprintf_ret = snprintf(
        buff_traw, sizeof(buff_traw),
        "[traw %d], "
        "dgn(%d, %d), wb(%d, %d, %d, %d), "
        "dm(%d), rzh2n(%d, %d, %d, %d, %d, %d, %d, %d, %d), "
        "drzs4n(%d), drzs8t(%d), ggm(%d), qrm(%d), "
        "bpc(%d), c2g(%d), ccm(%d), g2cx(%d), hlr(%d), "
        "iggm(%d), lsc(%d), ltm(%d), obc(%d), qbpc(%d), tcy(%d), "
        "tncs(%d)",
        reg_out->prot.traw_tuning_enable,
        reg_out->dgn_enable,
        reg_out->dgn_param.gain, reg_out->wb_enable, reg_out->wb_param.gain_r,
        reg_out->wb_param.gain_g, reg_out->wb_param.gain_b,
        reg_out->prot.dm_t1_tuning_enable,
        reg_out->prot.drzh2n_t1_tuning_enable,
        reg_out->prot.drzh2n_t2_tuning_enable,
        reg_out->prot.drzh2n_t3_tuning_enable,
        reg_out->prot.drzh2n_t4_tuning_enable,
        reg_out->prot.drzh2n_t5_tuning_enable,
        reg_out->prot.drzh2n_t6_tuning_enable,
        reg_out->prot.drzh2n_t7_tuning_enable,
        reg_out->prot.drzh2n_t8_tuning_enable,
        reg_out->prot.drzh2n_t9_tuning_enable,
        reg_out->prot.drzs4n_t1_tuning_enable,
        reg_out->prot.drzs8t_t1_tuning_enable,
        reg_out->prot.ggm_t1_tuning_enable, reg_out->prot.qrm_t1_tuning_enable,
        reg_out->prot.bpc_t1_enable, reg_out->prot.c2g_t1_enable,
        reg_out->prot.ccm_t1_enable, reg_out->prot.g2cx_t1_enable,
        reg_out->prot.hlr_t1_enable, reg_out->prot.iggm_t1_enable,
        reg_out->prot.lsc_t1_enable, reg_out->prot.ltm_t1_enable,
        reg_out->prot.obc_t1_enable, reg_out->prot.qbpc_t1_enable,
        reg_out->prot.tcy_t1_enable, reg_out->prot.tncs_t1_tuning_enable);
      if (snprintf_ret < 0)
        MTKISPHAL_LOGE("snprintf fail");
    } else {
      snprintf_ret = snprintf(
          buff_traw, sizeof(buff_traw),
          "[traw %d], "
          "rzh2n(%d, %d, %d, %d, %d, %d, %d, %d, %d), "
          "drzs4n(%d), drzs8t(%d), ggm(%d), "
          "c2g(%d), ccm(%d), g2cx(%d), "
          "iggm(%d), tcy(%d), "
          "tncs(%d)",
          reg_out->prot.traw_tuning_enable,
          reg_out->prot.drzh2n_t1_tuning_enable,
          reg_out->prot.drzh2n_t2_tuning_enable,
          reg_out->prot.drzh2n_t3_tuning_enable,
          reg_out->prot.drzh2n_t4_tuning_enable,
          reg_out->prot.drzh2n_t5_tuning_enable,
          reg_out->prot.drzh2n_t6_tuning_enable,
          reg_out->prot.drzh2n_t7_tuning_enable,
          reg_out->prot.drzh2n_t8_tuning_enable,
          reg_out->prot.drzh2n_t9_tuning_enable,
          reg_out->prot.drzs4n_t1_tuning_enable,
          reg_out->prot.drzs8t_t1_tuning_enable,
          reg_out->prot.ggm_t1_tuning_enable,
          reg_out->prot.c2g_t1_enable,
          reg_out->prot.ccm_t1_enable, reg_out->prot.g2cx_t1_enable,
          reg_out->prot.iggm_t1_enable,
          reg_out->prot.tcy_t1_enable,
          reg_out->prot.tncs_t1_tuning_enable);
      if (snprintf_ret < 0)
        MTKISPHAL_LOGE("snprintf fail");
    }
#endif
    } else {
      snprintf_ret = snprintf(
        buff_traw, sizeof(buff_traw),
        "[traw %d], ", reg_out->prot.traw_tuning_enable);
      if (snprintf_ret < 0)
        MTKISPHAL_LOGE("snprintf fail");
    }

    if (reg_out->prot.dip_tuning_enable) {
      snprintf_ret = snprintf(
        buff_dip, sizeof(buff_dip),
        "[dip %d], "
        "rzh2n(%d), drzs8t(%d), rec(%d), "
        "aks(%d), cnr(%d), ee(%d), ndg(%d), "
        "snrs(%d), snr(%d), tcy(%d, %d), tnc(%d), tnr(%d)",
        reg_out->prot.dip_tuning_enable,
        reg_out->prot.drzh2n_d1_tuning_enable,
        reg_out->prot.drzs8t_d1_tuning_enable,
        reg_out->prot.rec_d1_tuning_enable,
        reg_out->prot.aks_d1_enable,
        reg_out->prot.cnr_d1_enable, reg_out->prot.ee_d1_enable,
        reg_out->prot.ndg_d1_enable, reg_out->prot.snrs_d1_enable,
        reg_out->prot.snr_d1_enable, reg_out->prot.tcy_d1_enable,
        reg_out->prot.tcy_d2_enable, reg_out->prot.tnc_d1_enable,
        reg_out->prot.tnr_d1_enable);
      if (snprintf_ret < 0)
        MTKISPHAL_LOGE("snprintf fail");
    } else {
      snprintf_ret = snprintf(
        buff_dip, sizeof(buff_dip),
        "[dip %d], ", reg_out->prot.dip_tuning_enable);
      if (snprintf_ret < 0)
        MTKISPHAL_LOGE("snprintf fail");
    }

    if (reg_out->prot.pq_dip_tuning_enable) {
      snprintf_ret = snprintf(
        buff_pq_dip, sizeof(buff_pq_dip),
        "[pq-dip %d], tdshp(%d, %d), tcc(%d, %d)",
        reg_out->prot.pq_dip_tuning_enable,
        reg_out->prot.tdshp_p1a_enable, reg_out->prot.tdshp_p1b_enable,
        reg_out->prot.tcc_p1a_enable, reg_out->prot.tcc_p1b_enable);
      if (snprintf_ret < 0)
        MTKISPHAL_LOGE("snprintf fail");
    } else {
      snprintf_ret = snprintf(
        buff_pq_dip, sizeof(buff_pq_dip),
        "[pq-dip %d]", reg_out->prot.pq_dip_tuning_enable);
      if (snprintf_ret < 0)
        MTKISPHAL_LOGE("snprintf fail");
    }

    snprintf_ret = snprintf(
      buff_rest, sizeof(buff_rest),
      "[me %d], "
      "[wpe (%d, %d, %d)]",
      reg_out->prot.me_e1_enable,
      reg_out->prot.wpe_e1a_enable,
      reg_out->prot.wpe_e1b_enable,
      reg_out->prot.wpe_e1c_enable);

    if (snprintf_ret < 0)
      MTKISPHAL_LOGE("snprintf fail");

    strncat(buff, buff_traw, sizeof(buff_traw));
    strncat(buff, buff_dip, sizeof(buff_dip));
    strncat(buff, buff_pq_dip, sizeof(buff_pq_dip));
    strncat(buff, buff_rest, sizeof(buff_rest));

#endif
#endif
    std::string imgsys_print = buff;

    if ((buffAsStdStr.size() + imgsys_print.size()) > MTKISPHAL_LOG_LINE_CNT) {
      MTKISPHAL_LOGP("%s", buffAsStdStr.c_str());

      buffAsStdStr = "";
    }

    buffAsStdStr += imgsys_print;
  }

  if (buffAsStdStr.size() > 0)
    MTKISPHAL_LOGP("%s", buffAsStdStr.c_str());
}

bool HalIspImp::queryISPBufferInfo(mtk_isp_buf_info* bufferInfo) {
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

    // TODO(MTK): Hsiao-Chung put actual size of traw stat buf
    bufferInfo->imgsys_stat_size =
        (((MTK_IMG_UAPI_TNCSO_SIZE + MTK_IMG_UAPI_TNCSHO_SIZE +
           MTK_IMG_UAPI_TNCSBO_SIZE + MTK_IMG_UAPI_TNCSYO_SIZE +
           MTK_IMG_UAPI_ME_FST_SIZE + MTK_IMG_UAPI_ME_FMB_L0_SIZE +
           MTK_IMG_UAPI_ME_FMB_L1_SIZE + MTK_IMG_UAPI_ME_LMI_SIZE +
           sizeof(mtk_img_uapi_meta_raw_stats_0) + 100) >>
          4) +
         1)
        << 4;
    // reserve 100 byte for address alignment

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
    bufferInfo->imgsys_capture_meta_size =
      sizeof(mtk_img_uapi_meta_raw_stats_cfg);

    // sizeof(FW_ME_FST_T): 100 x 4 = 400 bytes
    bufferInfo->fwme_fst_meta_size = sizeof(FW_ME_FST);
    // sizeof(FW_MM_MMG_FBFST_T): 20 x 4 = 80 bytes
    bufferInfo->fwmm_mmg_fbfst_meta_size = sizeof(FB_FST);
    // sizeof(FW_MM_MMG_RST_T): 33 x 4 = 132 bytes
    bufferInfo->fwmm_mmg_rst_meta_size = sizeof(MMG_RST);
    // sizeof(FW_MM_MIL): (max) W=144 x H=108 x 1 = 15552 bytes
    bufferInfo->fwmm_mil_meta_size = 16000;
    // all register for tnc module
    bufferInfo->imgsys_hist_buf_size = sizeof(ISP_HISTORY_T);

    MTKISPHAL_LOGD("[%s] buffer info p1 meta %lu, p2 meta %lu", __FUNCTION__,
                   bufferInfo->camsys_meta_size,
                   bufferInfo->imgsys_streaming_meta_size);
    MTKISPHAL_LOGD("[%s] buffer info p1 stat %lu, p2 stat %lu", __FUNCTION__,
                   bufferInfo->camsys_stat_size, bufferInfo->imgsys_stat_size);

    return true;
  } else {
    return false;
  }
}

bool HalIspImp::setAeRtvHdrIso(IspBlockControl* ctrl) {
  // get AE setted property
  char value[500] = {'\0'};
  NSCam::Utils::Properties::property_get("vendor.debug.ae_rtv.data_tmp",
                                         value, "0");
  MTKISPHAL_LOGD("[%s] AE setted AE_RTV: %s", __FUNCTION__, value);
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
          MTKISPHAL_LOGE("[%s] snprintf fail.", __FUNCTION__);
        }
      }
      MTKISPHAL_LOGD("[%s] Modified AE_RTV: %s", __FUNCTION__, newValue);
      NSCam::Utils::Properties::property_set("vendor.debug.ae_rtv.data",
                                             newValue);
    } else {
      MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_P2,
                        "[%s] No 225 AE_RTV index. Use AE setted property",
                        __FUNCTION__);
      NSCam::Utils::Properties::property_set("vendor.debug.ae_rtv.data",
                                             value);
    }
  } else {
    MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_SET_P2,
                      "[%s] Use AE setted property", __FUNCTION__);
    NSCam::Utils::Properties::property_set("vendor.debug.ae_rtv.data", value);
  }
  return true;
}

void HalIspImp::setCamsysReportStatus(
    mtk::isphal::IspTuningBufferP1* tuning_data) {
  struct mtk_cam_uapi_meta_raw_stats_cfg* reg_out =
    (struct mtk_cam_uapi_meta_raw_stats_cfg*)
      tuning_data->p1_meta_buffer.getVa();

  tuning_data->isp_status[kISPStatus_FUS_ON] =
    reg_out->prot.fus_enable;
}

void HalIspImp::summaryReturnVal(IspBlockControl* ctrl) {
  auto& err = ctrl->ret_err;
  int& summary = ctrl->base->summary_ret_err;

  if (summary == kISPErr_NoErr && err.size() >= 1) {
    summary = err[0];
  }
  MTKISPHAL_LOGD_IF(m_i4LogEn & HALISP_LOG_COMMON,
                    "summary value(%d)", summary);
}


};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
