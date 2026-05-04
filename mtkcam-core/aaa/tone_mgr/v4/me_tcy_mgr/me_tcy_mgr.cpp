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
#define LOG_TAG "me_tcy_mgr"
#include <me_tcy_mgr.h>

// utils
#include <tone_log_util.h>
#include <private/aaa_utils.h>

// CAT Log
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>

#include <mtkcam-interfaces/utils/ndd/INdd.h>

// c system
#include <vector>
#include <unordered_map>

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "BasicModule/auto/isp/isp_db_Type.h"
#include "mtkcam-impl/utils/std/TracePlatform.h"  // CAM_TRACE_NAME

#define SW_REG_TO_HW_REG(REG) \
  p_regs->tcy_r2.REG.val = m_MeTcyFst[m_RingIdx].output_tcy_curve.curve.REG.val

template <typename T>
struct INST_T{
    std::once_flag onceFlag;
    std::unique_ptr<T> instance;
};

#define MY_INST INST_T<MeTcyMgr>
static std::unordered_map<uint32_t, MY_INST> gMultiton;
static std::mutex g_multiton_lock;

// aka v1_0::TuningDataProvider
typedef mtk::isphal::v1::TuningDataProviderTypeHelper<
          mtk::isphal::v1_0::TuningDataProvider::Ver>::Type TuningProviderType;

namespace NSIspTuning {
MeTcyMgr* MeTcyMgr::getInstance(const uint32_t sensor_idx) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  MY_INST& rSingleton = gMultiton[sensor_idx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<MeTcyMgr>(sensor_idx);
  });

  return rSingleton.instance.get();
}

MeTcyMgr::MeTcyMgr(const uint32_t sensor_idx)
    : m_sensor_idx(sensor_idx)
    , m_RingIdx(0)
    , m_fw_me_tcy_workingbuf{}
    , m_prev_workingbuf{}
    , m_tcyso_ring{}
    , mLogEn(0)
    , mMockMode(0)
    , m_MeTcyEn(false)
    , m_stt_req_id(-1)
    , m_isp_request_num(-1)
    , m_MeTcyFst{}
    , m_algo_exif{}
    , m_ispTuningCustom(nullptr)
    , m_qry_info{} {
  m_eSensorDev = NS3Av3::mapSensorIdxToDev(sensor_idx);
  m_sensor_id = NS3Av3::mapSensorIdxToSensorId(sensor_idx);
  mLogEn = NSCam::Utils::Properties::property_get_int32(
                      "vendor.debug.fw_me_tcy.log", 0);
}

MeTcyMgr::~MeTcyMgr() {}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void MeTcyMgr::DoHeavyLoadStuffs() {}

void MeTcyMgr::Init(const tone_init_info& init_info) {
    mMockMode = init_info.mock_mode;
}

void MeTcyMgr::Config(const tone_config_info& /* config_info */) {
    CAM_TRACE_NAME("METCY_MGR_Config");
    // Read DB data
    mtk::isphal::v1_0::IspGroupType_ME_TCY::DBType db_data = {};
    auto tuning_provider =
      mtk::isphal::v1::ITuningDataProvider::createInstance(
        m_sensor_idx, m_eSensorDev, CAMSYS_USER_ID, m_sensor_id);

    auto _provider = static_cast<TuningProviderType*>(tuning_provider.get());
    _provider->readData<mtk::isphal::v1_0::IspGroupType_ME_TCY,
                        mtk::isphal::v1_0::IspGroupType_ME_TCY::DBType>(
        &db_data, m_qry_info, NSIspTuning::IDXCACHE_STAGE_P1);

    CAT_LOGD("[CAT][MCNR] FWMETCY_Config:1");
    {
      CAM_TRACE_NAME("METCY_ALG_Core");
      fw_me_tcy_core(&db_data,
                     nullptr,
                     m_fw_me_tcy_workingbuf,
                     &(m_MeTcyFst[m_RingIdx]),
                     &m_algo_exif);
    }
}

void MeTcyMgr::Start(const tone_start_info& /* start_info */) {}

void MeTcyMgr::SetParams(const tone_input_info& input_info) {
    CAM_TRACE_NAME("METCY_MGR_SetParams");
    m_qry_info = input_info.mapping_info;
}

void MeTcyMgr::Calculate(const tone_calc_info& calc_info) {
    CAM_TRACE_NAME("METCY_MGR_Calculate");
    // Read DB data
    mtk::isphal::v1_0::IspGroupType_ME_TCY::DBType db_data = {};

    auto tuning_provider =
      mtk::isphal::v1::ITuningDataProvider::createInstance(
        m_sensor_idx, m_eSensorDev, CAMSYS_USER_ID, m_sensor_id);

    auto _provider = static_cast<TuningProviderType*>(tuning_provider.get());
    _provider->readData<mtk::isphal::v1_0::IspGroupType_ME_TCY,
                        mtk::isphal::v1_0::IspGroupType_ME_TCY::DBType>(
        &db_data, m_qry_info, NSIspTuning::IDXCACHE_STAGE_P1);

    uint32_t* tcys_stt = getTcysStt(calc_info);

    m_RingIdx = (m_RingIdx + 1) % FW_ME_TCY_RING_BUF;
    memset(&(m_MeTcyFst[m_RingIdx]), 0, sizeof(m_MeTcyFst[m_RingIdx]));
    TONE_LOG_IF(mLogEn, "[%s] fw_me_tcy_core: mock_en: %d, isp_reg_id[%d] "
                "tcys_stt[stt_id:%d]:%p/tcy fst[%d]:%p", __FUNCTION__,
                mMockMode, calc_info.isp_request_num, calc_info.stt_req_id,
                tcys_stt, m_RingIdx, &(m_MeTcyFst[m_RingIdx]));
    CAT_LOGD("[CAT][MCNR] FWMETCY_IspReqID:%d tcyso_buf:%d",
             calc_info.isp_request_num,
             ((tcys_stt == nullptr) ? 0 : 1));

    INdd* ndd = INdd::getInstance();
    if (ndd && ndd->is_enable_ndd()) {
      memcpy(m_prev_workingbuf[m_RingIdx], m_fw_me_tcy_workingbuf,
            sizeof(m_prev_workingbuf[m_RingIdx]));
      if (tcys_stt) {
        memcpy(m_tcyso_ring[m_RingIdx], tcys_stt,
              sizeof(m_tcyso_ring[m_RingIdx]));
      }
    }

    fwAlgoCalculateMeTcy(&db_data, tcys_stt);

    m_MeTcyEn = true;
    m_stt_req_id = calc_info.stt_req_id;
    m_isp_request_num = calc_info.isp_request_num;
}

void MeTcyMgr::GetInfo(std::vector<uint8_t>* const output_info) {
    CAM_TRACE_NAME("METCY_MGR_GetInfo");
    auto p_regs = reinterpret_cast<tone_output_info*>(output_info->data());
    static_assert((sizeof(FW_ME_TCY_FST_T) ==
                   sizeof(p_regs->me_tcy_isp_info.fw_tcy_fst)),
                  "FW_ME_TCY_FST_T size error");
    // for 3a metabuf
    SW_REG_TO_HW_REG(TCY_TC_G1);
    SW_REG_TO_HW_REG(TCY_TC_G2);
    SW_REG_TO_HW_REG(TCY_TC_G3);
    SW_REG_TO_HW_REG(TCY_TC_G4);
    SW_REG_TO_HW_REG(TCY_TC_G5);
    SW_REG_TO_HW_REG(TCY_TC_G6);
    SW_REG_TO_HW_REG(TCY_TC_G7);
    SW_REG_TO_HW_REG(TCY_TC_G8);
    SW_REG_TO_HW_REG(TCY_TC_G9);
    SW_REG_TO_HW_REG(TCY_TC_G10);
    SW_REG_TO_HW_REG(TCY_TC_G11);
    SW_REG_TO_HW_REG(TCY_TC_G12);
    SW_REG_TO_HW_REG(TCY_TC_G13);
    SW_REG_TO_HW_REG(TCY_TC_G14);
    SW_REG_TO_HW_REG(TCY_TC_G15);
    SW_REG_TO_HW_REG(TCY_TC_G16);
    SW_REG_TO_HW_REG(TCY_TC_G17);
    SW_REG_TO_HW_REG(TCY_TC_G18);
    SW_REG_TO_HW_REG(TCY_TC_G19);
    SW_REG_TO_HW_REG(TCY_TC_G20);
    SW_REG_TO_HW_REG(TCY_TC_G21);
    SW_REG_TO_HW_REG(TCY_TC_G22);
    SW_REG_TO_HW_REG(TCY_TC_G23);
    SW_REG_TO_HW_REG(TCY_TC_G24);
    SW_REG_TO_HW_REG(TCY_TC_G25);
    SW_REG_TO_HW_REG(TCY_TC_G26);
    SW_REG_TO_HW_REG(TCY_TC_G27);
    SW_REG_TO_HW_REG(TCY_TC_G28);
    SW_REG_TO_HW_REG(TCY_TC_G29);
    SW_REG_TO_HW_REG(TCY_TC_G30);
    SW_REG_TO_HW_REG(TCY_TC_G31);
    SW_REG_TO_HW_REG(TCY_TC_G32);
    // SW_REG_TO_HW_REG(TCY_GAIN);

    // for FW ME TCY FST setting
    p_regs->me_tcy_isp_info.fw_tcy_en = m_MeTcyEn;
    p_regs->me_tcy_isp_info.stt_req_id = m_stt_req_id;
    p_regs->me_tcy_isp_info.isp_request_num = m_isp_request_num;
    memcpy(&(p_regs->me_tcy_isp_info.fw_tcy_fst[0]), &(m_MeTcyFst[m_RingIdx]),
            sizeof(p_regs->me_tcy_isp_info.fw_tcy_fst));
    // set EXIF info
    p_regs->me_tcy_isp_info.fw_tcy_exif_size = sizeof(isp_fwmetcy_Param);
    memcpy(&(p_regs->me_tcy_isp_info.fw_tcy_exif[0]),
           &m_algo_exif,
           sizeof(p_regs->me_tcy_isp_info.fw_tcy_exif));

    p_regs->p_me_tcy_in_workbuf_data =
        reinterpret_cast<void*>(m_prev_workingbuf[m_RingIdx]);
    p_regs->me_tcy_in_workbuf_data_size = sizeof(m_prev_workingbuf[m_RingIdx]);
    p_regs->p_me_tcy_fst_o_data =
        reinterpret_cast<void*>(&(m_MeTcyFst[m_RingIdx]));
    p_regs->me_tcy_fst_o_data_size = sizeof(FW_ME_TCY_FST_T);

    p_regs->p_tcyso = reinterpret_cast<void*>(m_tcyso_ring[m_RingIdx]);
    p_regs->tcyso_size = TCYSO_SIZE * sizeof(int32_t);

    TONE_LOG_IF(mLogEn, "p_regs->p_tcyso(%p), tcyso_size(%d)",
      p_regs->p_tcyso, p_regs->tcyso_size);
}

void MeTcyMgr::Stop(const tone_stop_info& /* stop_info */) {}

void MeTcyMgr::Uninit(const tone_uninit_info& /* uninit_info */) {}

void MeTcyMgr::NotifyEventDue(const uint64_t& /* request_id */) {}

uint32_t* MeTcyMgr::getTcysStt(const tone_calc_info& calc_info) {
  uint32_t* tcys_stt = nullptr;
  bool tcysSttValid = (mMockMode == 0)
                      && (calc_info.stt_buf)
                      && (calc_info.stt_buf->tcys_stats_enabled);
  if (!tcysSttValid) {
    TONE_LOG("Tcys Stt is not valid: mMockMode(%d), stt_buf(%p)",
      mMockMode, calc_info.stt_buf);
    if (calc_info.stt_buf) {
      TONE_LOG("Tcys Stt is not valid: tcys_stats_enabled(%d)",
        calc_info.stt_buf->tcys_stats_enabled);
    }
    return nullptr;
  }

  uint32_t tcys_offset = 0;
  uint32_t tcys_size = 0;
  if (calc_info.is_rgbw_plane) {
    tcys_offset =
      calc_info.stt_buf->tcys_stats_w.tcyso_buf.offset / sizeof(uint32_t);
    tcys_size =
      calc_info.stt_buf->tcys_stats_w.tcyso_buf.size / sizeof(uint32_t);
  } else {
    tcys_offset =
      calc_info.stt_buf->tcys_stats.tcyso_buf.offset / sizeof(uint32_t);
    tcys_size =
      calc_info.stt_buf->tcys_stats.tcyso_buf.size / sizeof(uint32_t);
  }

  mtk_cam_uapi_meta_raw_stats_0* stt_base_ptr =
    const_cast<mtk_cam_uapi_meta_raw_stats_0*>(calc_info.stt_buf);
  tcys_stt = reinterpret_cast<uint32_t*>(stt_base_ptr) + tcys_offset;

  TONE_LOG_IF(mLogEn,
    "stt_base_ptr(%p), tcys_offset(%d), tcys_stt(%p), tcys_size(%d)",
    stt_base_ptr, tcys_offset, tcys_stt, tcys_size);

  if (mLogEn) {
    for (int _idx = 0; _idx < tcys_size; _idx++) {
      TONE_LOG("TNCS_STT[%d]: %d", _idx, tcys_stt[_idx]);
    }
  }

  return tcys_stt;
}

void MeTcyMgr::fwAlgoCalculateMeTcy(
    mtk::isphal::v1_0::IspGroupType_ME_TCY::DBType* db_data,
    uint32_t* tcys_stt) {
  CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                              "fw_me_tcy_core", 1000, 2000, "MeTcyMgr");
  fw_me_tcy_core(db_data,
                 reinterpret_cast<int*>(tcys_stt),
                 m_fw_me_tcy_workingbuf,
                 &(m_MeTcyFst[m_RingIdx]),
                 &m_algo_exif);
  return;
}

}  // namespace NSIspTuning
