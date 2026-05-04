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
#define LOG_TAG "Hal3AImp_v1_0"

// for AOV
#include <aaa_db_utility_if.h>

#include <common/include/3a_hal_log.h>
#include <pthread.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <tuning/TuningDataProvider.h>
#include <ITuningDataProvider.h>
#include <camera_custom_isp_nvram.h>

// trace
#include <aaa_trace.h>
#include <sys/prctl.h>
#include <optional>
#include <condition_variable>
#include <functional>
#include <list>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#include <mutex>
#include <future>
#include <typeinfo>

#include "mtkcam-core/aaa/aaahal/include/IISP3ADataPool.h"
#include "mtkcam-core/aaa/aaahal/source/Hal3A/Hal3AImp.h"
#include "mtkcam-core/aaa/aaahal/source/Hal3A/EnQInfoImp.h"
#include "mtkcam-core/aaa/aaahal/source/Hal3A/utils/property_utils.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/AeMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/AfAssistMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/AfMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/Ai3aMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/AwbMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/FlashMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/FlickerMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/IrMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/LscMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/SensorMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/SttMgrAdapt.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/ToneMgrAdapt.h"
#include "mtkcam-interfaces/def/PriorityDefs.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/TuningUtils/CommonRule.h"

// for SQLite
#include "BasicModule/db_Type.h"
#include "SQLiteModule/sqlitemod_Function.h"

// Index manager
#include "ATMsEventMgr.h"
#include "EApp_string.h"
#include "EIspProfile_string.h"
#include "EModule_string.h"
#include "ESensorMode_string.h"
#ifdef MTKCAM_ISP7_IT
#include "hal/inc/camera_custom_msdk.h"
#else
#include "hal/camera_3a/camera_custom_msdk.h"
#endif
#include "isp_tuning/isp_tuning_cam_info.h"
#include "hal/inc/isp_tuning/ver1/isp_tuning_custom.h"
#include "mtkcam-core/utils/mapping_mgr/cam_idx_mgr.h"
#include "mtkcam-core/utils/mapping_mgr/idx_cache.h"

// CCT
#include "mtkcam-core/aaa/common/cct_svr/cct_server.h"
#include "mtkcam-core/aaa/common/cct_svr/cctsvr_entry.h"


/******************************************************************************
 *
 ******************************************************************************/
using std::optional;
using mtk::hal3a::Hal3AImp;
using mtk::hal3a::mgr3a::ActiveFlag;
using mtk::hal3a::v1_0::mtk_result_event;
using mtk::hal3a::v1_0::mtk_wb_remap_out;
using mtk::hal3a::v1_0::mtk_hal3a_partial_result;
using mtk::hal3a::Mtk3AActiveItem::kAE;
using mtk::hal3a::Mtk3AActiveItem::kAF;
using mtk::hal3a::Mtk3AActiveItem::kAWB;
using mtk::hal3a::Mtk3AActiveItem::kFlash;
using mtk::hal3a::Mtk3AActiveItem::kFlicker;
using mtk::hal3a::Mtk3AActiveItem::kShading;

#define HAL3AIMP_LOG_MULTICAM (1 << 0)

#define SENSOR_IDX_MAX 20
#define TIMEOUT 5000

#define CRITICAL_3A_TIMEBOMB(_isCritical, _literalTag, _dispatchKey...) \
  uint32_t _timeout = (_isCritical)? 1500 : 1500;                       \
  auto bomb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(                         \
        NSCam::Utils::ULog::MOD_HAL3A_BASIC,                            \
        _literalTag, 1000, _timeout, _timeout, _dispatchKey);
//
struct TUNING_INIT_CTRL_T {
  MBOOL bHadModuleId;
  MBOOL bIsFirstTime;
  MUINT32 u4ModuleId;
  TUNING_INIT_CTRL_T()
      : bHadModuleId(MFALSE), bIsFirstTime(MTRUE), u4ModuleId(0) {}
};

static std::array<TUNING_INIT_CTRL_T, SENSOR_IDX_MAX> gTuningInitCtrl;
/******************************************************************************
 *  Public API::Life cycle
 ******************************************************************************/
Hal3AImp::Hal3AImp(const uint32_t open_id)
    : m_enableCCT(0),
      m_enable3ASetParam(true),
      m_auto_test_enable(0),
      m_sensor_index(open_id),
      m_3a_param{},
      m_af_param{},
      m_3a_comm(std::make_shared<MgrCommParam>()),
      m_3a_output(std::make_shared<Mgr3AOutput>()),
      m_scenario_hqc(open_id),
      m_stt_buf_mgr(open_id) {
  m_3a_param.comm = m_3a_comm;
  m_af_param.comm = m_3a_comm;
  m_3a_param._3a_output = m_3a_output;
  m_af_param._3a_output = m_3a_output;
  m_debug_log = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.hal3actrl.enable", 0);
  m_auto_test_enable = NSCam::Utils::Properties::property_get_int32(
      "vendor.autotesttool.enable", 0);
  m_data_pool = IISP3ADataPool::GetInstance(m_sensor_index);
  m_hal3a_guard = Hal3AGuard::GetInstance(m_sensor_index);

// [3AHAL Customize plug-in]
#if HAL3A_CUSTOM_FLOW == 1
  m_hal3a_custom =
      mtk::hal3aCustom::IHal3ACustom::createInstance(m_sensor_index);
#endif

  HAL_LLSI0(
      "[%d] m_debug_log(%d)", __LINE__, m_debug_log);
}
Hal3AImp::~Hal3AImp() {
  HAL_LLSI0("[%d]", __LINE__);
  return;
}
int32_t Hal3AImp::Init(const mtk_3a_init& init) {
  setTraceLevel();
  HAL_LLSI0("[%d]", __LINE__);

  m_hal3a_guard->initTimerRecord(kStartInit, RequestId::kUse3AInfoId, true);

  m_serial_queue = init.serial_queue;
  m_3a_comm->sensor_idx = m_sensor_index;
  m_3a_comm->sensor_static_info_array = init.sensor_static_info_array;
  m_3a_comm->sensor_init_dynamic_info = init.sensor_init_dynamic_info;
  m_ae_event_handler.Init(m_sensor_index, m_debug_log, &m_mgr_black_board);
  m_af_event_handler.Init(m_sensor_index, m_debug_log, &m_mgr_black_board);
  Hal3AImp::GetMgrStaticInfo(m_sensor_index, m_3a_comm->mgr_static);

  m_3a_comm->db_path = IspTuningCustom::GET_CAMERA_DB_PATH();

  // 3A param
  {
    AAA_TRACE_D("SttMgrAdapt Init");
    m_hal3a_guard->RecordStartTime(kSttInit);
    SttMgrAdapt::Init(init, m_3a_param, &(m_3a_param.stt));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AeMgrAdapt Init");
    m_hal3a_guard->RecordStartTime(kAeInit);
    AeMgrAdapt::Init(init, m_3a_param, &(m_3a_param.ae));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AwbMgrAdapt Init");
    m_hal3a_guard->RecordStartTime(kAwbInit);
    AwbMgrAdapt::Init(init, m_3a_param, &(m_3a_param.awb));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("LscMgrAdapt Init");
    m_hal3a_guard->RecordStartTime(kLscInit);
    LscMgrAdapt::Init(init, m_3a_param, &(m_3a_param.lsc));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlashMgrAdapt Init");
    m_hal3a_guard->RecordStartTime(kFlashInit);
    FlashMgrAdapt::Init(init, m_3a_param, &(m_3a_param.flash));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlickerMgrAdapt Init");
    m_hal3a_guard->RecordStartTime(kFlkInit);
    FlickerMgrAdapt::Init(init, m_3a_param, &(m_3a_param.flicker));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AfAssistMgrAdapt Init");
    m_hal3a_guard->RecordStartTime(kAfAInit);
    AfAssistMgrAdapt::Init(init, m_3a_param, &(m_3a_param.afasst));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("ToneMgrAdapt Init");
    m_hal3a_guard->RecordStartTime(kToneInit);
    ToneMgrAdapt::Init(init, m_3a_param, &(m_3a_param.tone));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("Ai3aMgrAdapt Init");
    m_hal3a_guard->RecordStartTime(kAi3aInit);
    Ai3aMgrAdapt::Init(init, m_3a_param, &(m_3a_param.ai3a));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("SensorMgrAdapt Init");
    m_hal3a_guard->RecordStartTime(kSensorInit);
    SensorMgrAdapt::Init(init, m_3a_param, &(m_3a_param.sensor));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("IrMgrAdapt Init");
    m_hal3a_guard->RecordStartTime(kIrInit);
    IrMgrAdapt::Init(init, m_3a_param, &(m_3a_param.ir));
    AAA_TRACE_END_D;
  }
  // AF param
  {
    AAA_TRACE_D("AfMgrAdapt Init");
    m_hal3a_guard->RecordStartTime(kAfInit);
    AfMgrAdapt::Init(init, m_af_param, &(m_af_param.af));
    AAA_TRACE_END_D;
  }
  m_hal3a_guard->RecordStartTime(kMgrInit_E);
  m_hal3a_guard->intervalCheck(RequestId::kUse3AInfoId, kStartInit, 1500);
  return 0;
}
int32_t Hal3AImp::Config(const mtk_3a_config& config) {
  setTraceLevel();
  HAL_LLSI0("[%d] +", __LINE__);
  //
  m_3a_param.request_id = config.request_id;
  m_3a_param.stt_id = RequestId::kUseDefaultId;
  m_3a_param.sensor_rgbw_mode = config.sensor_rgbw_mode;
  //
  mtk_result_event event = {};
  m_hal3a_guard->RecordStartTime(kDBKeyCf);
  {
    AAA_TRACE_D("update DB key");
    CAM_IDX_QRY_COMB_ISP7 db_key;
    UpdateDBKeyByConfig(config, db_key);
    m_3a_param.db_key = db_key;
    m_af_param.db_key = db_key;
    AAA_TRACE_END_D;
  }
  m_hal3a_guard->RecordStartTime(kMgrCf_B1);
  // Mgr Config thread
  auto aaa_cfg = [&]() -> void {
    HAL_LLSI1("[config] Config on CTM +");
    m_hal3a_guard->RecordStartTime(kMgrCf_B2);
    // Mgr Pre Config
    {
      m_hal3a_guard->RecordStartTime(kAwbPreCf);
      AAA_TRACE_D("AwbMgrAdapt PreConfig");
      AwbMgrAdapt::PrepareConfigInfo(config, m_3a_param, &(m_3a_param.awb));
      AAA_TRACE_END_D;
    }
    {
      m_hal3a_guard->RecordStartTime(kAePreCf);
      AAA_TRACE_D("AeMgrAdapt PreConfig");
      AeMgrAdapt::PrepareConfigInfo(config, m_3a_param, &(m_3a_param.ae));
      AAA_TRACE_END_D;
    }
    // Mgr Config
    {
      m_hal3a_guard->RecordStartTime(kSttCf);
      AAA_TRACE_D("SttMgrAdapt Config");
      SttMgrAdapt::Config(config, m_3a_param, &(m_3a_param.stt));
      AAA_TRACE_END_D;
      AAA_TRACE_D("SttMgrAdapt GetInfo");
      SttMgrAdapt::GetInfo(m_3a_param, &(m_3a_output->stt),
        &(m_3a_output->stt_v2));
      AAA_TRACE_END_D;
    }
    {
      m_hal3a_guard->RecordStartTime(kAeCf);
      AAA_TRACE_D("AeMgrAdapt Config");
      AeMgrAdapt::Config(config, m_3a_param, &(m_3a_param.ae));
      AAA_TRACE_END_D;
      AAA_TRACE_D("AeMgrAdapt GetInfo");
      AeMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->ae));
      AAA_TRACE_END_D;
    }
    {
      m_hal3a_guard->RecordStartTime(kAwbCf);
      AAA_TRACE_D("AwbMgrAdapt Config");
      AwbMgrAdapt::Config(config, m_3a_param, &(m_3a_param.awb));
      AAA_TRACE_END_D;
      AAA_TRACE_D("AwbMgrAdapt GetInfo");
      AwbMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->awb));
      AAA_TRACE_END_D;
    }
    {
      m_hal3a_guard->RecordStartTime(kToneCf);
      AAA_TRACE_D("ToneMgrAdapt Config");
      ToneMgrAdapt::Config(config, m_3a_param, &(m_3a_param.tone));
      AAA_TRACE_END_D;
      AAA_TRACE_D("ToneMgrAdapt GetInfo");
      ToneMgrAdapt::GetInfo(m_3a_param, event,
                            &(m_3a_output->tone));
      AAA_TRACE_END_D;
    }
    {
      m_hal3a_guard->RecordStartTime(kFlashCf);
      AAA_TRACE_D("FlashMgrAdapt Config");
      FlashMgrAdapt::Config(config, m_3a_param, &(m_3a_param.flash));
      AAA_TRACE_END_D;
      AAA_TRACE_D("FlashMgrAdapt GetInfo");
      FlashMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->flash));
      AAA_TRACE_END_D;
    }
    m_hal3a_guard->RecordStartTime(kMgrCf_E2);
    HAL_LLSI1("[config] Config on CTM -");
  };
  auto aaa_cfg_thd = NSCam::CTM::CentralTaskMgr::asyncPost(
    m_serial_queue,
    NSCam::CTM::kTypePriorityDefault | NSCam::CTM::kTypeNeedFuture,
    aaa_cfg);
  // Mgr config
  {
    m_hal3a_guard->RecordStartTime(kAfCf);
    AAA_TRACE_D("AfMgrAdapt Config");
    AfMgrAdapt::Config(config, m_af_param, &(m_af_param.af));
    AAA_TRACE_END_D;
    AAA_TRACE_D("AfMgrAdapt GetInfo");
    AfMgrAdapt::GetInfo(m_af_param, event, &(m_3a_output->af));
    AAA_TRACE_END_D;
  }
  {
    m_hal3a_guard->RecordStartTime(kLscCf);
    AAA_TRACE_D("LscMgrAdapt Config");
    LscMgrAdapt::Config(config, m_3a_param, &(m_3a_param.lsc));
    AAA_TRACE_END_D;
    AAA_TRACE_D("LscMgrAdapt GetInfo");
    LscMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->lsc));
    AAA_TRACE_END_D;
  }
  {
    m_hal3a_guard->RecordStartTime(kFlkCf);
    AAA_TRACE_D("FlickerMgrAdapt Config");
    FlickerMgrAdapt::Config(config, m_3a_param, &(m_3a_param.flicker));
    AAA_TRACE_END_D;
    AAA_TRACE_D("FlickerMgrAdapt GetInfo");
    FlickerMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->flicker));
    AAA_TRACE_END_D;
  }
  {
    m_hal3a_guard->RecordStartTime(kAfACf);
    AAA_TRACE_D("AfAssistMgrAdapt Config");
    AfAssistMgrAdapt::Config(config, m_3a_param, &(m_3a_param.afasst));
    AAA_TRACE_END_D;
    AAA_TRACE_D("AfAssistMgrAdapt GetInfo");
    AfAssistMgrAdaptGetInfo(event);
    AAA_TRACE_END_D;
  }
  {
    m_hal3a_guard->RecordStartTime(kAi3aCf);
    AAA_TRACE_D("Ai3aMgrAdapt Config");
    Ai3aMgrAdapt::Config(config, m_3a_param, &(m_3a_param.ai3a));
    AAA_TRACE_END_D;
    AAA_TRACE_D("Ai3aMgrAdapt GetInfo");
    Ai3aMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->ai3a));
    AAA_TRACE_END_D;
  }
  {
    m_hal3a_guard->RecordStartTime(kSensorCf);
    AAA_TRACE_D("SensorMgrAdapt Config");
    SensorMgrAdapt::Config(config, m_3a_param, &(m_3a_param.sensor));
    AAA_TRACE_END_D;
    AAA_TRACE_D("SensorMgrAdapt GetInfo");
    SensorMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->sensor));
    AAA_TRACE_END_D;
  }
  {
    m_hal3a_guard->RecordStartTime(kIrCf);
    AAA_TRACE_D("IrMgrAdapt Config");
    IrMgrAdapt::Config(config, m_3a_param, &(m_3a_param.ir));
    AAA_TRACE_END_D;
    AAA_TRACE_D("IrMgrAdapt GetInfo");
    IrMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->ir));
    AAA_TRACE_END_D;
  }
  m_hal3a_guard->RecordStartTime(kMgrCf_E1);
  // wait AAA config thread join
  aaa_cfg_thd->get_future().wait();
  m_hal3a_guard->RecordStartTime(kCfGetInfo);
  {
    Hal3AGetInfo(m_3a_param, event, m_3a_output->hal3a);
  }
  m_hal3a_guard->RecordStartTime(kMgrCf_E);
  m_hal3a_guard->intervalCheck(RequestId::kUse3AInfoId, kStartCf, 1500);
  // Clear & set default value to data pool
  {
    AAA_TRACE_D("Set 2a data pool");
    IISP3ADataPool* pool = IISP3ADataPool::GetInstance(m_sensor_index);
    pool->clearData(kData2A);
    pool->clearData(kDataISP);
    pool->clearData(kDataAF);
    //
    Handler3AInfo handler = {};
    Read3ALastInfo(m_3a_output, handler);
    //
    data_2a data_2a_t = {};
    ConvertToData2A(handler, m_3a_param, data_2a_t);
    //
    pool->setLastData(data_2a_t);
    pool = nullptr;
    AAA_TRACE_END_D;
  }
  // reset SttBufMgr
  m_stt_buf_mgr.Reset();
  HAL_LLSI0("[%d] -", __LINE__);

  return 0;
}
int32_t Hal3AImp::Start(const mtk_3a_start& start) {
  setTraceLevel();
  HAL_LLSI0("[%d]", __LINE__);

  m_hal3a_guard->initTimerRecord(kStartStreamOn, RequestId::kUse3AInfoId, true);
  {
    AAA_TRACE_D("SttMgrAdapt Start");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "SttMgr Start timeout", TIMEOUT, TIMEOUT, "SttMgr");
    m_hal3a_guard->RecordStartTime(kSttStart);
    SttMgrAdapt::Start(start, m_3a_param, &(m_3a_param.stt));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AeMgrAdapt Start");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "AeMgr Start timeout", TIMEOUT, TIMEOUT, "AeMgr");
    m_hal3a_guard->RecordStartTime(kAeStart);
    AeMgrAdapt::Start(start, m_3a_param, &(m_3a_param.ae));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AwbMgrAdapt Start");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "AwbMgr Start timeout", TIMEOUT, TIMEOUT, "AwbMgr");
    m_hal3a_guard->RecordStartTime(kAwbStart);
    AwbMgrAdapt::Start(start, m_3a_param, &(m_3a_param.awb));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AfMgrAdapt Start");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "AfMgr Start timeout", TIMEOUT, TIMEOUT, "AfMgr");
    m_hal3a_guard->RecordStartTime(kAfStart);
    AfMgrAdapt::Start(start, m_af_param, &(m_af_param.af));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("LscMgrAdapt Start");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "LscMgr Start timeout", TIMEOUT, TIMEOUT, "LscMgr");
    m_hal3a_guard->RecordStartTime(kLscStart);
    LscMgrAdapt::Start(start, m_3a_param, &(m_3a_param.lsc));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlashMgrAdapt Start");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "FlashMgr Start timeout", TIMEOUT, TIMEOUT, "FlashMgr");
    m_hal3a_guard->RecordStartTime(kFlashStart);
    FlashMgrAdapt::Start(start, m_3a_param, &(m_3a_param.flash));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlickerMgrAdapt Start");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "FlickerMgr Start timeout", TIMEOUT, TIMEOUT, "FlickerMgr");
    m_hal3a_guard->RecordStartTime(kFlkStart);
    FlickerMgrAdapt::Start(start, m_3a_param, &(m_3a_param.flicker));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AfAssistMgrAdapt Start");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "AfAssistMgr Start timeout", TIMEOUT, TIMEOUT, "AfAssistMgr");
    m_hal3a_guard->RecordStartTime(kAfAStart);
    AfAssistMgrAdapt::Start(start, m_3a_param, &(m_3a_param.afasst));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("ToneMgrAdapt Start");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "ToneMgr Start timeout", TIMEOUT, TIMEOUT, "ToneMgr");
    m_hal3a_guard->RecordStartTime(kToneStart);
    ToneMgrAdapt::Start(start, m_3a_param, &(m_3a_param.tone));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("Ai3aMgrAdapt Start");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "Ai3aMgr Start timeout", TIMEOUT, TIMEOUT, "Ai3aMgr");
    m_hal3a_guard->RecordStartTime(kAi3aStart);
    Ai3aMgrAdapt::Start(start, m_3a_param, &(m_3a_param.ai3a));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("SensorMgrAdapt Start");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "SensorMgr Start timeout", TIMEOUT, TIMEOUT, "SensorMgr");
    m_hal3a_guard->RecordStartTime(kSensorStart);
    SensorMgrAdapt::Start(start, m_3a_param, &(m_3a_param.sensor));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("IrMgrAdapt Start");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "IrMgr Start timeout", TIMEOUT, TIMEOUT, "Hal3Av3");
    m_hal3a_guard->RecordStartTime(kIrStart);
    IrMgrAdapt::Start(start, m_3a_param, &(m_3a_param.ir));
    AAA_TRACE_END_D;
  }
  m_hal3a_guard->RecordStartTime(kMgrStreamOn_E);
  m_hal3a_guard->intervalCheck(RequestId::kUse3AInfoId, kStartStreamOn, 1500);
  // CCT server init
  getPropInt("vendor.3a.cct.enable", &m_enableCCT, 0);
  if (m_enableCCT == 1) {
    CctSvrEnt_Init(m_3a_comm->sensor_idx);
    CctSvrEnt_Ctrl(CCT_SVR_CTL_START_SERVER_THREAD);
  }
  m_ae_event_handler.reset();
  m_af_event_handler.reset();

  return 0;
}
int32_t Hal3AImp::Stop(const mtk_3a_stop& stop) {
  setTraceLevel();

  m_hal3a_guard->initTimerRecord(
          kStartStreamOff, RequestId::kUse3AInfoId, true);

  HAL_LLSI0("[%d]", __LINE__);
  {
    m_3a_output->hal3a.clearQueue();
  }
  {
    AAA_TRACE_D("AeMgrAdapt Stop");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "AeMgr Stop timeout", TIMEOUT, TIMEOUT, "AeMgr");
    m_hal3a_guard->RecordStartTime(kAeStop);
    AeMgrAdapt::Stop(stop, m_3a_param, &(m_3a_param.ae));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AwbMgrAdapt Stop");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "AwbMgr Stop timeout", TIMEOUT, TIMEOUT, "AwbMgr");
    m_hal3a_guard->RecordStartTime(kAwbStop);
    AwbMgrAdapt::Stop(stop, m_3a_param, &(m_3a_param.awb));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AfMgrAdapt Stop");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "AfMgr Stop timeout", TIMEOUT, TIMEOUT, "AfMgr");
    m_hal3a_guard->RecordStartTime(kAfStop);
    AfMgrAdapt::Stop(stop, m_af_param, &(m_af_param.af));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("LscMgrAdapt Stop");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "LscMgr Stop timeout", TIMEOUT, TIMEOUT, "LscMgr");
    m_hal3a_guard->RecordStartTime(kLscStop);
    LscMgrAdapt::Stop(stop, m_3a_param, &(m_3a_param.lsc));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlashMgrAdapt Stop");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "FlashMgr Stop timeout", TIMEOUT, TIMEOUT, "FlashMgr");
    m_hal3a_guard->RecordStartTime(kFlashStop);
    FlashMgrAdapt::Stop(stop, m_3a_param, &(m_3a_param.flash));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlickerMgrAdapt Stop");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "FlickerMgr Stop timeout", TIMEOUT, TIMEOUT, "FlickerMgr");
    m_hal3a_guard->RecordStartTime(kFlkStop);
    FlickerMgrAdapt::Stop(stop, m_3a_param, &(m_3a_param.flicker));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AfAssistMgrAdapt Stop");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "AfAssistMgr Stop timeout", TIMEOUT, TIMEOUT, "AfAssistMgr");
    m_hal3a_guard->RecordStartTime(kAfAStop);
    AfAssistMgrAdapt::Stop(stop, m_3a_param, &(m_3a_param.afasst));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("ToneMgrAdapt Stop");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "ToneMgr Stop timeout", TIMEOUT, TIMEOUT, "ToneMgr");
    m_hal3a_guard->RecordStartTime(kToneStop);
    ToneMgrAdapt::Stop(stop, m_3a_param, &(m_3a_param.tone));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("Ai3aMgrAdapt Stop");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "Ai3aMgr Stop timeout", TIMEOUT, TIMEOUT, "Ai3aMgr");
    m_hal3a_guard->RecordStartTime(kAi3aStop);
    Ai3aMgrAdapt::Stop(stop, m_3a_param, &(m_3a_param.ai3a));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("SensorMgrAdapt Stop");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "SensorMgr Stop timeout", TIMEOUT, TIMEOUT, "SensorMgr");
    m_hal3a_guard->RecordStartTime(kSensorStop);
    SensorMgrAdapt::Stop(stop, m_3a_param, &(m_3a_param.sensor));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("IrMgrAdapt Stop");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "IrMgr Stop timeout", TIMEOUT, TIMEOUT, "Hal3Av3");
    m_hal3a_guard->RecordStartTime(kIrStop);
    IrMgrAdapt::Stop(stop, m_3a_param, &(m_3a_param.ir));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("SttMgrAdapt Stop");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "SttMgr Stop timeout", TIMEOUT, TIMEOUT, "SttMgr");
    m_hal3a_guard->RecordStartTime(kSttStop);
    SttMgrAdapt::Stop(stop, m_3a_param, &(m_3a_param.stt));
    AAA_TRACE_END_D;
  }
  m_hal3a_guard->RecordStartTime(kMgrStop_E);
  m_hal3a_guard->intervalCheck(RequestId::kUse3AInfoId, kStartStreamOff, 1500);

  m_3a_param.aiseg.aiseg_output.map_ptr = NULL;
  m_af_param.aiseg.aiseg_output.map_ptr = NULL;

  // CCT server uninit
  if (m_enableCCT == 1) {
    CctSvrEnt_Ctrl(CCT_SVR_CTL_STOP_SERVER_THREAD);
    CctSvrEnt_DeInit();
  }

  return 0;
}
int32_t Hal3AImp::Pause() {
  HAL_LLSI0("[%d]", __LINE__);
  {
    AAA_TRACE_D("AeMgrAdapt Pause");
    AeMgrAdapt::Pause(m_3a_param);
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AwbMgrAdapt Pause");
    AwbMgrAdapt::Pause(m_3a_param, &(m_3a_param.awb));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AfMgrAdapt Pause");
    AfMgrAdapt::Pause(m_af_param);
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("LscMgrAdapt Pause");
    LscMgrAdapt::Pause(m_3a_param, &(m_3a_param.lsc));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlashMgrAdapt Pause");
    FlashMgrAdapt::Pause(m_3a_param, &(m_3a_param.flash));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlickerMgrAdapt Pause");
    FlickerMgrAdapt::Pause(m_3a_param, &(m_3a_param.flicker));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("ToneMgrAdapt Pause");
    ToneMgrAdapt::Pause(m_3a_param, &(m_3a_param.tone));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("Ai3aMgrAdapt Pause");
    Ai3aMgrAdapt::Pause(m_3a_param, &(m_3a_param.ai3a));
    AAA_TRACE_END_D;
  }

  return 0;
}
int32_t Hal3AImp::PrePause() {
  HAL_LLSI0("[%d] +", __LINE__);
  {
    AAA_TRACE_D("AfAssistMgrAdapt Pause");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "AfAssistMgr Pause", TIMEOUT, TIMEOUT, "AfAssistMgr");
    // wait PD algo calculation done
    AfAssistMgrAdapt::Pause(m_3a_param, &(m_3a_param.afasst));
    AAA_TRACE_END_D;
  }
  m_stt_buf_mgr.ForceReturnAllStt();
  HAL_LLSI0("[%d] -", __LINE__);

  return 0;
}
int32_t Hal3AImp::Resume() {
  HAL_LLSI0("[%d]", __LINE__);
  {
    AAA_TRACE_D("AeMgrAdapt Resume");
    AeMgrAdapt::Resume(m_3a_param);
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AwbMgrAdapt Resume");
    AwbMgrAdapt::Resume(m_3a_param, &(m_3a_param.awb));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AfMgrAdapt Resume");
    AfMgrAdapt::Resume(m_af_param);
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("LscMgrAdapt Resume");
    LscMgrAdapt::Resume(m_3a_param, &(m_3a_param.lsc));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlashMgrAdapt Resume");
    FlashMgrAdapt::Resume(m_3a_param, &(m_3a_param.flash));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlickerMgrAdapt Resume");
    FlickerMgrAdapt::Resume(m_3a_param, &(m_3a_param.flicker));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AfAssistMgrAdapt Resume");
    AfAssistMgrAdapt::Resume(m_3a_param, &(m_3a_param.afasst));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("ToneMgrAdapt Resume");
    ToneMgrAdapt::Resume(m_3a_param, &(m_3a_param.tone));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("Ai3aMgrAdapt Resume");
    Ai3aMgrAdapt::Resume(m_3a_param, &(m_3a_param.ai3a));
    AAA_TRACE_END_D;
  }
  // Reset SttBufMgr
  m_stt_buf_mgr.Reset();
  m_ae_event_handler.reset();
  m_af_event_handler.reset();
  return 0;
}
int32_t Hal3AImp::Uninit(const mtk_3a_uninit& uninit) {
  setTraceLevel();
  HAL_LLSI0("[%d]", __LINE__);
  m_hal3a_guard->initTimerRecord(kStartUninit, RequestId::kUse3AInfoId, true);

  {
    AAA_TRACE_D("SttMgrAdapt Uninit");
    m_hal3a_guard->RecordStartTime(kSttUninit);
    SttMgrAdapt::Uninit(uninit, m_3a_param, &(m_3a_param.stt));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AeMgrAdapt Uninit");
    m_hal3a_guard->RecordStartTime(kAeUninit);
    AeMgrAdapt::Uninit(uninit, m_3a_param, &(m_3a_param.ae));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AwbMgrAdapt Uninit");
    m_hal3a_guard->RecordStartTime(kAwbUninit);
    AwbMgrAdapt::Uninit(uninit, m_3a_param, &(m_3a_param.awb));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AfMgrAdapt Uninit");
    m_hal3a_guard->RecordStartTime(kAfUninit);
    AfMgrAdapt::Uninit(uninit, m_af_param, &(m_af_param.af));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("LscMgrAdapt Uninit");
    m_hal3a_guard->RecordStartTime(kLscUninit);
    LscMgrAdapt::Uninit(uninit, m_3a_param, &(m_3a_param.lsc));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlashMgrAdapt Uninit");
    m_hal3a_guard->RecordStartTime(kFlashUninit);
    FlashMgrAdapt::Uninit(uninit, m_3a_param, &(m_3a_param.flash));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlickerMgrAdapt Uninit");
    m_hal3a_guard->RecordStartTime(kFlkUninit);
    FlickerMgrAdapt::Uninit(uninit, m_3a_param, &(m_3a_param.flicker));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AfAssistMgrAdapt Uninit");
    m_hal3a_guard->RecordStartTime(kAfAUninit);
    AfAssistMgrAdapt::Uninit(uninit, m_3a_param, &(m_3a_param.afasst));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("ToneMgrAdapt Uninit");
    m_hal3a_guard->RecordStartTime(kToneUninit);
    ToneMgrAdapt::Uninit(uninit, m_3a_param, &(m_3a_param.tone));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("Ai3aMgrAdapt Uninit");
    m_hal3a_guard->RecordStartTime(kAi3aUninit);
    Ai3aMgrAdapt::Uninit(uninit, m_3a_param, &(m_3a_param.ai3a));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("SensorMgrAdapt Uninit");
    m_hal3a_guard->RecordStartTime(kSensorUninit);
    SensorMgrAdapt::Uninit(uninit, m_3a_param, &(m_3a_param.sensor));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("IrMgrAdapt Uninit");
    m_hal3a_guard->RecordStartTime(kIrUninit);
    IrMgrAdapt::Uninit(uninit, m_3a_param, &(m_3a_param.ir));
    AAA_TRACE_END_D;
  }
  m_hal3a_guard->RecordStartTime(kMgrUninit_E);
  m_hal3a_guard->intervalCheck(RequestId::kUse3AInfoId, kStartUninit, 1500);

  IISP3ADataPool* pool = IISP3ADataPool::GetInstance(m_3a_comm->sensor_idx);
  pool->clearData(kData2A);
  pool->clearData(kDataISP);
  pool->clearData(kDataAF);

  return 0;
}
// Per frame
int32_t Hal3AImp::SetParam(const mtk_3a_param& param) {
  if (!m_enable3ASetParam)
    return 0;
  bool isCritical = param.is_critical_frame;
  uint32_t _timeout = (isCritical)? 1500 : 5000;
  auto bomb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
        NSCam::Utils::ULog::MOD_HAL3A_BASIC,
        "Hal3A SetParam", 1000, _timeout, _timeout, "Hal3A");

  m_stt_buf_mgr.RegisterStt(param.stt_id);
  UpdateDBKey(param, m_3a_param.db_key);
  m_3a_param.request_id = param.request_id;
  m_3a_param.sensor_rgbw_mode = param.sensor_rgbw_mode;
  m_3a_param.skip_ae_calc = param.skip_ae_calc;
  //
  data_isp isp = {};
  IISP3ADataPool::GetInstance(m_sensor_index)->getLastData(&isp);
  if (!memcpy(m_3a_param.ccm, isp.ccm, sizeof(isp.ccm)))
    HAL_LLSE1("memcpy error");

  IISP3ADataPool::GetInstance(m_sensor_index)->getLastData(&(m_3a_param.aiseg));
  {
    m_3a_output->hal3a.ReLoadInfo();
    // 2A Group event handlesr
    m_ae_event_handler.SetUpEvent(param);
    // AF Group event handler
    m_af_event_handler.SetUpEvent(param);
  }
  //
  {
    m_hal3a_guard->RecordStartTime(kSttS);
    CRITICAL_3A_TIMEBOMB(isCritical, "SttMgr SetParams", "SttMgr");
    SttMgrAdapt::SetParams(param, m_3a_param, &(m_3a_param.stt));
  }
  {
    m_hal3a_guard->RecordStartTime(kAeS);
    CRITICAL_3A_TIMEBOMB(isCritical, "AeMgr SetParams", "AeMgr");
    AeMgrAdapt::SetParams(param, m_3a_param, &(m_3a_param.ae));
  }
  {
    m_hal3a_guard->RecordStartTime(kAwbS);
    CRITICAL_3A_TIMEBOMB(isCritical, "AwbMgr SetParams", "AwbMgr");
    AwbMgrAdapt::SetParams(param, m_3a_param, &(m_3a_param.awb));
  }
  {
    m_hal3a_guard->RecordStartTime(kLscS);
    CRITICAL_3A_TIMEBOMB(isCritical, "LscMgr SetParams", "LscMgr");
    LscMgrAdapt::SetParams(param, m_3a_param, &(m_3a_param.lsc));
  }
  {
    m_hal3a_guard->RecordStartTime(kFlashS);
    CRITICAL_3A_TIMEBOMB(isCritical, "FlashMgr SetParams", "FlashMgr");
    FlashMgrAdapt::SetParams(param, m_3a_param, &(m_3a_param.flash));
  }
  {
    m_hal3a_guard->RecordStartTime(kFlkS);
    CRITICAL_3A_TIMEBOMB(isCritical, "FlickerMgr SetParams", "FlickerMgr");
    FlickerMgrAdapt::SetParams(param, m_3a_param, &(m_3a_param.flicker));
  }
  {
    m_hal3a_guard->RecordStartTime(kAfAS);
    CRITICAL_3A_TIMEBOMB(isCritical, "AfAssistMgr SetParams", "AfAssistMgr");
    AfAssistMgrAdapt::SetParams(param, m_3a_param, &(m_3a_param.afasst));
  }
  {
    m_hal3a_guard->RecordStartTime(kToneS);
    CRITICAL_3A_TIMEBOMB(isCritical, "ToneMgr SetParams", "ToneMgr");
    ToneMgrAdapt::SetParams(param, m_3a_param, &(m_3a_param.tone));
  }
  {
    m_hal3a_guard->RecordStartTime(kAi3aS);
    CRITICAL_3A_TIMEBOMB(isCritical, "Ai3aMgr SetParams", "Ai3aMgr");
    Ai3aMgrAdapt::SetParams(param, m_3a_param, &(m_3a_param.ai3a));
  }
  {
    m_hal3a_guard->RecordStartTime(kSenS);
    CRITICAL_3A_TIMEBOMB(isCritical, "SensorMgr SetParams", "SensorMgr");
    SensorMgrAdapt::SetParams(param, m_3a_param, &(m_3a_param.sensor));
  }
  {
    m_hal3a_guard->RecordStartTime(kIrS);
    CRITICAL_3A_TIMEBOMB(isCritical, "IrMgr SetParams", "Hal3Av3");
    IrMgrAdapt::SetParams(param, m_3a_param, &(m_3a_param.ir));
  }
  {
    m_hal3a_guard->RecordStartTime(kAfG);
    CRITICAL_3A_TIMEBOMB(isCritical, "AfMgr GetLatestInfo", "AfMgr");
    AfMgrAdapt::GetLatestInfo(param, m_af_param, &(m_3a_output->af));
  }
  m_hal3a_guard->RecordStartTime(kMgrS_E);

  return 0;
}

int32_t Hal3AImp::DoCalculation(const mtk_3a_request& request) {
  AAA_TRACE_D("DoCalculation_AA");
  AAA_TRACE_D("Req(#%lx/%d)", m_3a_param.request_id,
      (uint32_t)m_3a_param.request_id);
  AAA_TRACE_D("Stt(#%lx/%d)", request.buf_info.driver_frame_id,
      (uint32_t)request.buf_info.driver_frame_id);
  //
  UpdateBufInfo(m_3a_output, request.buf_info);

  m_ae_event_handler.DoEvent(request);
  _DoCalculation(request);

  AAA_TRACE_END_D;
  AAA_TRACE_END_D;
  AAA_TRACE_END_D;

  return 0;
}

int32_t Hal3AImp::_DoCalculation(const mtk_3a_request& request) {
  m_3a_param.update_partial_result = true;
  m_3a_param.stt_id = request.buf_info.driver_frame_id;
  bool isCritical = request.is_critical_frame;

  uint32_t _timeout = (isCritical)? 1500 : 5000;
  auto bomb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
        NSCam::Utils::ULog::MOD_HAL3A_BASIC,
        "Hal3A DoCalculation", 1000, _timeout, _timeout, "Hal3A");

  mtk_result_event event = {};
  {
    Hal3AGetInfo(m_3a_param, event, m_3a_output->hal3a);
  }
  //
  {
    m_hal3a_guard->RecordStartTime(kAfAC);
    AAA_TRACE_D("AfAssistMgrAdapt Cal_GetInfo");
    CRITICAL_3A_TIMEBOMB(isCritical, "AfAssistMgr Calculate", "AfAssistMgr");
    AfAssistMgrAdapt::Calculate(request, m_3a_param, &(m_3a_param.afasst));
    AfAssistMgrAdaptGetInfo(event);
    AAA_TRACE_END_D;
  }
  // Parsing stt buffer
  {
    m_hal3a_guard->RecordStartTime(kSttC);
    AAA_TRACE_D("SttMgrAdapt Cal_GetInfo");
    CRITICAL_3A_TIMEBOMB(isCritical, "SttMgr Calculate", "SttMgr");
    SttMgrAdapt::Calculate(request, m_3a_param, &(m_3a_param.stt));
    SttMgrAdapt::GetInfo(m_3a_param, &(m_3a_output->stt),
      &(m_3a_output->stt_v2));
    AAA_TRACE_END_D;
  }
  /**************************************
   *           Mgr Caculation
   **************************************/
  // Pre-Calculate
  {
    m_hal3a_guard->RecordStartTime(kFlashPreC);
    AAA_TRACE_D("FlashMgrAdapt PreCal_GetInfo");
    CRITICAL_3A_TIMEBOMB(isCritical, "FlashMgr PreCalculate", "FlashMgr");
    FlashMgrAdapt::PreCalculate(request, m_3a_param, &(m_3a_param.flash));
    FlashMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->flash));
    AAA_TRACE_END_D;
  }
  // Calculate
  /******************************************************************
   * module calculation has order, SensorMgr -> FlickerMgr -> AeMgr
   *****************************************************************/
  {
    m_hal3a_guard->RecordStartTime(kSenC);
    AAA_TRACE_D("SensorMgrAdapt Cal_GetInfo");
    CRITICAL_3A_TIMEBOMB(isCritical, "SensorMgr Calculate", "SensorMgr");
    SensorMgrAdapt::Calculate(request, m_3a_param, &(m_3a_param.sensor));
    SensorMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->sensor));
    AAA_TRACE_END_D;
  }
  {
    m_hal3a_guard->RecordStartTime(kFlkC);
    AAA_TRACE_D("FlickerMgrAdapt Cal_GetInfo");
    CRITICAL_3A_TIMEBOMB(isCritical, "FlickerMgr Calculate", "FlickerMgr");
    FlickerMgrAdapt::Calculate(request, m_3a_param, &(m_3a_param.flicker));
    FlickerMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->flicker));
    AAA_TRACE_END_D;
  }
  {
    m_hal3a_guard->RecordStartTime(kAeC);
    AAA_TRACE_D("AeMgrAdapt Cal_GetInfo");
    CRITICAL_3A_TIMEBOMB(isCritical, "AeMgr Calculate", "AeMgr");
    AeMgrAdapt::Calculate(request, m_3a_param, &(m_3a_param.ae));
    AeMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->ae));
    AAA_TRACE_END_D;
  }
  {
    m_hal3a_guard->RecordStartTime(kToneC);
    AAA_TRACE_D("ToneMgrAdapt Cal_GetInfo");
    CRITICAL_3A_TIMEBOMB(isCritical, "ToneMgr Calculate", "ToneMgr");
    ToneMgrAdapt::Calculate(request, m_3a_param, &(m_3a_param.tone));
    ToneMgrAdapt::GetInfo(m_3a_param, event,
                          &(m_3a_output->tone));
    AAA_TRACE_END_D;
  }
  {
    m_hal3a_guard->RecordStartTime(kIrC);
    AAA_TRACE_D("IrMgrAdapt Cal_GetInfo");
    CRITICAL_3A_TIMEBOMB(isCritical, "IrMgr Calculate", "Hal3Av3");
    IrMgrAdapt::Calculate(request, m_3a_param, &(m_3a_param.ir));
    IrMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->ir));
    AAA_TRACE_END_D;
  }
  {
    m_hal3a_guard->RecordStartTime(kAwbC);
    AAA_TRACE_D("AwbMgrAdapt Cal_GetInfo");
    CRITICAL_3A_TIMEBOMB(isCritical, "AwbMgr Calculate", "AwbMgr");
    AwbMgrAdapt::Calculate(request, m_3a_param, &(m_3a_param.awb));
    AwbMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->awb));
    AAA_TRACE_END_D;
  }
  {
    m_hal3a_guard->RecordStartTime(kLscC);
    AAA_TRACE_D("LscMgrAdapt Cal_GetInfo");
    CRITICAL_3A_TIMEBOMB(isCritical, "LscMgr Calculate", "LscMgr");
    LscMgrAdapt::Calculate(request, m_3a_param, &(m_3a_param.lsc));
    LscMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->lsc));
    AAA_TRACE_END_D;
  }
  {
    m_hal3a_guard->RecordStartTime(kFlashC);
    AAA_TRACE_D("FlashMgrAdapt Cal_GetInfo");
    CRITICAL_3A_TIMEBOMB(isCritical, "FlashMgr Calculate", "FlashMgr");
    FlashMgrAdapt::Calculate(request, m_3a_param, &(m_3a_param.flash));
    FlashMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->flash));
    AAA_TRACE_END_D;
  }
  {
    m_hal3a_guard->RecordStartTime(kAi3aC);
    AAA_TRACE_D("Ai3aMgrAdapt Cal_GetInfo");
    CRITICAL_3A_TIMEBOMB(isCritical, "Ai3aMgr Calculate", "Ai3aMgr");
    Ai3aMgrAdapt::Calculate(request, m_3a_param, &(m_3a_param.ai3a));
    Ai3aMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->ai3a));
    AAA_TRACE_END_D;
  }
  // Post-Calculate
  {
    m_hal3a_guard->RecordStartTime(kAwbPostC);
    AAA_TRACE_D("AwbMgrAdapt PostCal_GetInfo");
    CRITICAL_3A_TIMEBOMB(isCritical, "AwbMgr PostCalculate", "AwbMgr");
    AwbMgrAdapt::PostCalculate(request, m_3a_param, &(m_3a_param.awb));
    AwbMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->awb));
    AAA_TRACE_END_D;
  }
  //
  m_3a_param.update_partial_result = false;
  m_hal3a_guard->RecordStartTime(kMgrC_E);
  // HQC Scenario
  {
    // if stage is HQC P2, then modify the specified stt data of P1 stage
    if (request.scenario == kCaptureP2) {
      uint64_t hqc_p1_id = request.buf_info.request_id;
      uint64_t hqc_p2_id = m_3a_param.request_id;

      IISP3ADataPool* pool = IISP3ADataPool::GetInstance(m_sensor_index);
      data_2a data_2a_t;
      if (pool->getData(hqc_p1_id, &data_2a_t) != 0) {
        CAM_ULOGM_ASSERT(false,
            "[%s] hqc_p2_id(#%#lx/#%d) fail to get data_2a of "
            "hqc_p1_id(#%#lx/#%d)!", __FUNCTION__,
            hqc_p2_id, (int32_t)hqc_p2_id, hqc_p1_id, (int32_t)hqc_p1_id);
      }

      m_scenario_hqc.ModifyP1SttInfoByPrecise2AInfo(
          hqc_p1_id, hqc_p2_id, m_3a_output, data_2a_t);
      pool->setData(hqc_p1_id, data_2a_t);
      pool = nullptr;
    }
  }

  return 0;
}

int32_t Hal3AImp::GetKeyResult(mtk_3a_key_result& key_result,
                               int32_t act) {
  if (act & k3AResult) {
    Handler3AInfo handler = {};
    Read3ALastInfo(m_3a_output, handler);
    ConvertToCalcResult(handler, m_3a_param, key_result);
    m_ae_event_handler.TearDownEvent(key_result);
    if (key_result.ae_stable && !key_result.skip_ae_calc)
      m_af_event_handler.checkAFTrigger();
  }
  if ((act & kSttDoneList) && !key_result.is_capture_end)
    m_stt_buf_mgr.GetSttDoneList(key_result);

  return 0;
}

int32_t Hal3AImp::GetPartialResult(mtk_hal3a_partial_result& partail_result,
                                   bool is_2A) {
  Handler3AInfo handler = {};
  Read3ALastInfo(m_3a_output, handler);
  return ConvertToPartialResult(handler, partail_result, is_2A);
}

int32_t Hal3AImp::GetResult(mtk_3a_result& result) {
  Handler3AInfo handler = {};
  Read3ALastInfo(m_3a_output, handler);
  ConvertToResult(handler, m_3a_param, result, false);

  return 0;
}

int32_t Hal3AImp::GetResultByEnQId(uint64_t request_id, mtk_3a_result& result,
                                   bool get_exif_result, bool isHqc) {
  Handler3AInfo handler = {};
  if (!isHqc) {
    Read3AEnQInfo(request_id, m_3a_output, handler);
  } else {
    Read3AInfo(request_id, m_3a_output, handler);
  }
  ConvertToResult(handler, m_3a_param, result, get_exif_result);

  return 0;
}

int32_t Hal3AImp::GetSettingToEnQ(uint64_t request_id,
                       const enq_policy& policy,
                       const mtk_3a_param& param,
                       const FlashCtrlPolicyOutput& flash_ctrl_policy,
                       const std::shared_ptr<mtk_camsys_info>& sp_camsys_data,
                       mtk_hal3a_setting& hal3a_setting,
                       mtk_setting_result& setting_result,
                       mtk_3a_cat_log& cat_log) {
  int32_t ret = 0;
  uint64_t enq_id = request_id;
  bool is_ready_to_enq = false;
  bool ret_2a = false;
  bool ret_af = false;

  AAA_TRACE_D("IsReadyToEnQ");
  {
    // Check Hal3A result to make sure thread 3A finished.
    ret_2a = IsReadyToEnQ<hal3a_output_ctrl>(request_id, m_3a_param,
                                m_3a_output->hal3a);
    if (!ret_2a) {
      m_3a_output->hal3a.PrintQ();
    }
    // Check AF result to make sure thread AF finished.
    ret_af = IsReadyToEnQ<af_output_ctrl>(request_id, m_af_param,
                                m_3a_output->af);
    if (!ret_af) {
      m_3a_output->af.PrintQ();
    }
    is_ready_to_enq = (ret_2a && ret_af);

    if (policy.is_initial_request) {
      CAM_ULOGM_ASSERT(is_ready_to_enq, "[%s] req(#%#lx/#%d) "
          "Initial request should not be due!",
          __FUNCTION__, request_id, (int32_t)request_id);
    }
  }
  AAA_TRACE_END_D;

  // EnQ Non-Synchronized
  if (!is_ready_to_enq) {
    if (policy.is_force_sync) {  // Cannot EnQ key-event.
      return -1;
    }

    HAL_LLSD1("req(#%#lx/%d), is_force_sync(%d) "
    "ready(all:%d, 2a:%d af:%d",
    request_id, (int32_t)request_id,
    policy.is_force_sync,
    is_ready_to_enq, ret_2a, ret_af);
  }

  bool is_non_sync_enq = (!is_ready_to_enq);

  // Camsys change
  if (sp_camsys_data) {
    AAA_TRACE_DEC("CamSysChange");
    mtk_result_event event = { .is_camsys_change = true,
                               .camsys_info = *sp_camsys_data,
                               .camsys_enq_id = request_id,
                               .is_first_n_frame_enq =
                                 policy.is_initial_request,
                               .first_n_frame_enq_id =
                                 request_id };
    ToneMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->tone));
    HAL_LLSI1("[%s] enq_id(#%lx), camsys change", __FUNCTION__, enq_id);
    AAA_TRACE_END_DEC;
  }
  //
  AAA_TRACE_DEC("GetEnQInfo");
  GetEnQInfo<hal3a_output_ctrl>(enq_id, is_non_sync_enq,
                                m_3a_param, m_3a_output->hal3a);
  GetEnQInfo<ae_output_ctrl>(enq_id, is_non_sync_enq,
                                m_3a_param, m_3a_output->ae);
  GetEnQInfo<tone_output_ctrl>(enq_id, is_non_sync_enq,
                                m_3a_param, m_3a_output->tone);
  GetEnQInfo<awb_output_ctrl>(enq_id, is_non_sync_enq,
                                m_3a_param, m_3a_output->awb);
  GetEnQInfo<af_output_ctrl>(enq_id, is_non_sync_enq,
                                m_3a_param, m_3a_output->af);
  GetEnQInfo<af_assist_output_ctrl>(enq_id, is_non_sync_enq,
                                m_3a_param, m_3a_output->afasst);
  GetEnQInfo<flicker_output_ctrl>(enq_id, is_non_sync_enq,
                                m_3a_param, m_3a_output->flicker);
  GetEnQInfo<flash_output_ctrl>(enq_id, is_non_sync_enq,
                                m_3a_param, m_3a_output->flash);
  GetEnQInfo<lsc_output_ctrl>(enq_id, is_non_sync_enq,
                                m_3a_param, m_3a_output->lsc);
  GetEnQInfo<ai3a_output_ctrl>(enq_id, is_non_sync_enq,
                                m_3a_param, m_3a_output->ai3a);
  GetEnQInfo<ir_output_ctrl>(enq_id, is_non_sync_enq,
                                m_3a_param, m_3a_output->ir);
  GetEnQInfo<sensor_output_ctrl>(enq_id, is_non_sync_enq,
                                m_3a_param, m_3a_output->sensor);
  //
  AAA_TRACE_END_DEC;
  //
  AAA_TRACE_D("Read3ALastEnQ");
  Handler3AInfo handler = {};
  Read3ALastEnQ(m_3a_output, handler);
  AAA_TRACE_END_D;

  AAA_TRACE_DEC("ConvertToSetting3A");
  // Convert To Result
  ConvertToSetting3A(handler, param, flash_ctrl_policy, hal3a_setting,
                     setting_result);
  if (param.sensor_rgbw_mode == MTK_SENSOR_RGBW_DUAL) {
    ConvertToResult_W_Part(handler, param, hal3a_setting);
  }

  // [3AHAL Customize plug-in]
#if HAL3A_CUSTOM_FLOW == 1
  mtk_3a_result_custom r_3a_result_custom ={};
  r_3a_result_custom.p_ae_output_info_custom =
      handler.ae_info->ae_output_info_custom;
  r_3a_result_custom.p_awb_output_info_custom =
      handler.awb_info->awb_output_info_custom;
  r_3a_result_custom.p_af_output_info_custom =
      handler.af_info->af_output_info_custom;
  r_3a_result_custom.p_flash_output_info_custom =
      handler.flash_info->flash_output_info_custom;
  r_3a_result_custom.p_flicker_output_info_custom =
      handler.flicker_info->flicker_output_info_custom;
  r_3a_result_custom.p_af_assist_output_info_custom =
      handler.afasst_info->af_assist_output_info_custom;
  r_3a_result_custom.p_lsc_output_info_custom =
      handler.lsc_info->lsc_output_info_custom;
  r_3a_result_custom.p_ir_output_info_custom =
      handler.ir_info->ir_output_info_custom;
  r_3a_result_custom.p_ai3a_output_info_custom =
      handler.ai3a_info->ai3a_output_info_custom;
  r_3a_result_custom.p_tone_output_info_custom =
      handler.tone_info->tone_output_info_custom;
  r_3a_result_custom.p_sensor_output_info_custom =
      handler.sensor_info->sensor_output_info_custom;
  m_hal3a_custom->convertToSetting3A(param.request_id, r_3a_result_custom,
      hal3a_setting.p_hal3a_setting_custom);
#endif

  const ae_output_ctrl::type* const ae_info = handler.ae_info;
  // Update to data pool
  {
    AAA_TRACE_D("ConvertToData2A");
    data_2a data_2a_t = {};
    ConvertToData2A(handler, m_3a_param, data_2a_t);
    AAA_TRACE_END_D;
    //
    CAT_LOGD("[CAT][3AHAL] req_id:%lu LV:%d CT:%d ISO:%d", enq_id,
        data_2a_t.ae_isp_info.isp_data.i4RealLightValue_x10,
        data_2a_t.awb_isp_info.cct,
        data_2a_t.ae_isp_info.exp_table.table[AE_EXP_MODE_NE_T].iso);
    // dump AE exposure and gain table for CAT
    // CAT format: [CAT][Data_bank] sensor_index:%d xxx:%d
    if (m_auto_test_enable) {
      char ae_table_log[512] = "";
      int32_t table_log_size = sizeof(ae_table_log);
      ae_exposure_setting_table& ae_exp_table = data_2a_t.ae_isp_info.exp_table;
      getAETableLog(&ae_exp_table, sizeof(ae_exposure_setting_table),
                    ae_table_log, table_log_size);
      CAT_LOGD("[%s] [CAT][3AHAL_ISPPOOL] sensor_index:%d enq_id:%d "
               "req_id:%d result_req_id:%d sync2aSetting_req_id:%d "
               "initial_req:%d dummy:%d skip_exp:%d due:%d ae_dummy:%d %s",
               __FUNCTION__, m_sensor_index, (int32_t)enq_id,
               (int32_t)m_3a_param.request_id,
               ae_info->ae_output_isp_info.u4RequestNum,
               cat_log.sync2aSetting_request_id,
               cat_log.is_initial_request, cat_log.dummy,
               cat_log.skip_exposure_setting, cat_log.enq_no_sync,
               ae_info->ae_update_info.bIsDummyRequest,
               ae_table_log);
    }
    //
    AAA_TRACE_END_DEC;

    AAA_TRACE_D("setData");
    m_data_pool->setData(enq_id, data_2a_t);
    AAA_TRACE_END_D;
  }

  return 0;
}

int32_t Hal3AImp::On3AFinish(uint64_t request_id) {
  std::lock_guard<std::mutex> autoLock(m_enq_lock);
  // Since subsample in stt, check nothing here.
  if (m_3a_output->stt.SetFinalToLast() != 0) {
    HAL_LLSW1("[STT](#%lx) No valid 3A result, calculation might be canceled "
        "by stream-off", request_id);
  }
  //
  if (m_3a_output->ae.SetFinalToLast() != 0) {
    m_3a_output->ae.PrintQ();
    HAL_LLSW1("[AE](#%lx) No valid 3A result, calculation might be canceled "
        "by stream-off", request_id);
  }
  if (m_3a_output->tone.SetFinalToLast() != 0) {
    m_3a_output->tone.PrintQ();
    HAL_LLSW1("[Tone](#%lx) No valid 3A result, calculation might be canceled "
        "by stream-off", request_id);
  }
  if (m_3a_output->awb.SetFinalToLast() != 0) {
    m_3a_output->awb.PrintQ();
    HAL_LLSW1("[Awb](#%lx) No valid 3A result, calculation might be canceled "
        "by stream-off", request_id);
  }
  if (m_3a_output->afasst.SetFinalToLast() != 0) {
    m_3a_output->afasst.PrintQ();
    HAL_LLSW1("[AF-Assist](#%lx) No valid 3A result, calculation might be "
        "canceled by stream-off", request_id);
  }
  if (m_3a_output->flicker.SetFinalToLast() != 0) {
    m_3a_output->flicker.PrintQ();
    HAL_LLSW1("[Flicker](#%lx) No valid 3A result, calculation might be "
        "canceled by stream-off", request_id);
  }
  if (m_3a_output->flash.SetFinalToLast() != 0) {
    m_3a_output->flash.PrintQ();
    HAL_LLSW1("[Flash](#%lx) No valid 3A result, calculation might be canceled "
        "by stream-off", request_id);
  }
  if (m_3a_output->lsc.SetFinalToLast() != 0) {
    m_3a_output->lsc.PrintQ();
    HAL_LLSW1("[Lsc](#%lx) No valid 3A result, calculation might be canceled "
        "by stream-off", request_id);
  }
  if (m_3a_output->ai3a.SetFinalToLast() != 0) {
    m_3a_output->ai3a.PrintQ();
    HAL_LLSW1("[Ai3a](#%lx) No valid 3A result, calculation might be canceled "
        "by stream-off", request_id);
  }
  if (m_3a_output->ir.SetFinalToLast() != 0) {
    m_3a_output->ir.PrintQ();
    HAL_LLSW1("[Ir](#%lx) No valid 3A result, calculation might be canceled "
        "by stream-off", request_id);
  }
  if (m_3a_output->sensor.SetFinalToLast() != 0) {
    m_3a_output->sensor.PrintQ();
    HAL_LLSW1("[Sensor](#%lx) No valid 3A result, calculation might be "
        "canceled by stream-off", request_id);
  }
  // Hal3A must be updated in the last one to guarantee data sychronization
  // when check hal3a status in enqueue flow.
  if (m_3a_output->hal3a.SetFinalToLast() != 0) {
    m_3a_output->hal3a.PrintQ();
    HAL_LLSW1("[Hal3A](#%lx) No valid 3A result, calculation might be canceled "
        "by stream-off", request_id);
  }

  return 0;
}

int32_t Hal3AImp::ExecuteAF(const mtk_3a_param& param,
                  const mtk_af_request& request, mtk_lens_result& result) {
  UpdateDBKey(param, m_af_param.db_key);
  m_af_param.request_id = param.request_id;
  //
  AfMgrAdapt::SetParams(param, m_af_param, &(m_af_param.af));
  IISP3ADataPool::GetInstance(m_sensor_index)->getLastData(&(m_af_param.aiseg));
  UpdateBufInfo(m_3a_output, request.buf_info);
  AAA_TRACE_D("AfMgrAdapt Cal_GetInfo");
  AfMgrAdapt::Calculate(request, m_af_param, &(m_af_param.af));
  AfMgrAdapt::GetInfo(m_af_param, mtk_result_event{}, &(m_3a_output->af));
  AAA_TRACE_END_D;
  ConvertToResultLens(m_af_param, result);

  return 0;
}
// AF per frame
int32_t Hal3AImp::SetParamAF(const mtk_3a_param& param) {
  if (!m_enable3ASetParam)
    return 0;
  UpdateDBKey(param, m_af_param.db_key);
  m_af_param.request_id = param.request_id;
  //
  m_af_event_handler.TimeoutHandle(param);
  AfMgrAdapt::SetParams(param, m_af_param, &(m_af_param.af));
  IISP3ADataPool::GetInstance(m_sensor_index)->getLastData(&(m_af_param.aiseg));

  return 0;
}

int32_t Hal3AImp::DoCalculationAF(const mtk_af_request& request) {
  UpdateBufInfo(m_3a_output, request.buf_info);
  // Parsing stt buffer
  {
    AAA_TRACE_D("SttMgrAdapt CustExtendCalculate");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "SttMgr CustExtendCalculate", 5000, 5000, "SttMgr");
    SttMgrAdapt::CustExtendCalculate(request, m_af_param);
    AAA_TRACE_END_D;
  }

  {
    AAA_TRACE_D("AfMgrAdapt Cal_GetInfo");
    m_af_event_handler.DoEvent(request);
    AfMgrAdapt::Calculate(request, m_af_param, &(m_af_param.af));
    AfMgrAdapt::GetInfo(m_af_param, mtk_result_event{}, &(m_3a_output->af));
    AAA_TRACE_END_D;
  }
  return 0;
}
int32_t Hal3AImp::GetResultAF(mtk_lens_result& result) {
  ConvertToResultLens(m_af_param, result);
  m_af_event_handler.TearDownEvent(result);
  return 0;
}

/******************************************************************************
 *  Public API::On-Demand
 ******************************************************************************/
int32_t Hal3AImp::FastSwitchTransform(const mtk_3a_param& param,
                                      const mtk_3a_param& last_param) {
  HAL_LLSD1("FastSwitchTransform with result(%#lx) +", last_param.request_id);
  // 3A transform
  UpdateDBKey(param, m_3a_param.db_key);
  m_3a_param.request_id = param.request_id;
  m_3a_param.transform_result_id = last_param.request_id;
  data_isp isp = {};
  IISP3ADataPool::GetInstance(m_sensor_index)->getLastData(&isp);
  if (!memcpy(m_3a_param.ccm, isp.ccm, sizeof(isp.ccm))) {
    HAL_LLSE1("memcpy error");
  }
  Hal3AGetInfo(m_3a_param, mtk_result_event{}, m_3a_output->hal3a);
  AeMgrAdapt::FastSwitchTransform(param, m_3a_param, &(m_3a_param.ae),
                                  &(m_3a_output->ae));
  AwbMgrAdapt::FastSwitchTransform(param, m_3a_param, &(m_3a_param.awb),
                                   &(m_3a_output->awb));
  LscMgrAdapt::FastSwitchTransform(param, m_3a_param, &(m_3a_param.lsc),
                                   &(m_3a_output->lsc));
  FlickerMgrAdapt::FastSwitchTransform(param, m_3a_param, &(m_3a_param.flicker),
                                       &(m_3a_output->flicker));
  AfAssistMgrAdapt::FastSwitchTransform(param, m_3a_param, &(m_3a_param.afasst),
                                        &(m_3a_output->afasst));
  ToneMgrAdapt::FastSwitchTransform(param, m_3a_param, &(m_3a_param.tone),
                                    &(m_3a_output->tone));
  Ai3aMgrAdapt::FastSwitchTransform(param, m_3a_param, &(m_3a_param.ai3a),
                                    &(m_3a_output->ai3a));
  // AF transform
  UpdateDBKey(param, m_af_param.db_key);
  m_af_param.request_id = param.request_id;
  m_af_param.transform_result_id = last_param.request_id;
  AfMgrAdapt::FastSwitchTransform(param, m_af_param, &(m_af_param.af),
                                  &(m_3a_output->af));
  HAL_LLSD1("FastSwitchTransform -");

  return 0;
}

int32_t Hal3AImp::LightWeightReConfig(const mtk_3a_config& config) {
  AAA_TRACE_D("LightWeightReConfig");
  HAL_LLSI0("[%d]", __LINE__);
  //
  {
    AAA_TRACE_D("update DB key");
    CAM_IDX_QRY_COMB_ISP7 db_key;
    UpdateDBKeyByConfig(config, db_key);
    m_3a_param.db_key = db_key;
    m_af_param.db_key = db_key;
    AAA_TRACE_END_D;
  }
  // Mgr Pre Config
  {
    AAA_TRACE_D("AwbMgrAdapt PreConfig");
    AwbMgrAdapt::PrepareConfigInfo(config, m_3a_param, &(m_3a_param.awb));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AeMgrAdapt PreConfig");
    AeMgrAdapt::PrepareConfigInfo(config, m_3a_param, &(m_3a_param.ae));
    AAA_TRACE_END_D;
  }
  // Mgr light-weight re-config
  {
    AAA_TRACE_D("AeMgrAdapt LightWeightReConfig");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "AeMgr LightWeightReConfig timeout", TIMEOUT, TIMEOUT, "AeMgr");
    AeMgrAdapt::LightWeightReConfig(config, m_3a_param, &(m_3a_param.ae));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AwbMgrAdapt LightWeightReConfig");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "AwbMgr LightWeightReConfig timeout", TIMEOUT, TIMEOUT, "AwbMgr");
    AwbMgrAdapt::LightWeightReConfig(config, m_3a_param, &(m_3a_param.awb));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AfMgrAdapt LightWeightReConfig");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "AfMgr LightWeightReConfig timeout", TIMEOUT, TIMEOUT, "AfMgr");
    AfMgrAdapt::LightWeightReConfig(config, m_af_param, &(m_af_param.af));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("LscMgrAdapt LightWeightReConfig");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "LscMgr LightWeightReConfig timeout", TIMEOUT, TIMEOUT, "LscMgr");
    LscMgrAdapt::LightWeightReConfig(config, m_3a_param, &(m_3a_param.lsc));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlashMgrAdapt LightWeightReConfig");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "FlashMgr LightWeightReConfig timeout", TIMEOUT, TIMEOUT, "FlashMgr");
    FlashMgrAdapt::LightWeightReConfig(config, m_3a_param, &(m_3a_param.flash));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlickerMgrAdapt LightWeightReConfig");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "FlickerMgr LightWeightReConfig timeout", TIMEOUT, TIMEOUT, "FlickerMgr");
    FlickerMgrAdapt::LightWeightReConfig(config, m_3a_param,
                                         &(m_3a_param.flicker));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AfAssistMgrAdapt LightWeightReConfig");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "AfAssistMgr LightWeightReConfig timeout",
                            TIMEOUT, TIMEOUT, "AfAssistMgr");
    AfAssistMgrAdapt::LightWeightReConfig(config, m_3a_param,
                                          &(m_3a_param.afasst));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("ToneMgrAdapt LightWeightReConfig");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "ToneMgr LightWeightReConfig timeout", TIMEOUT, TIMEOUT, "ToneMgr");
    ToneMgrAdapt::LightWeightReConfig(config, m_3a_param, &(m_3a_param.tone));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("Ai3aMgrAdapt LightWeightReConfig");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "Ai3aMgr LightWeightReConfig timeout", TIMEOUT, TIMEOUT, "Ai3aMgr");
    Ai3aMgrAdapt::LightWeightReConfig(config, m_3a_param, &(m_3a_param.ai3a));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("SttMgrAdapt LightWeightReConfig");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "SttMgr LightWeightReConfig timeout", TIMEOUT, TIMEOUT, "SttMgr");
    SttMgrAdapt::LightWeightReConfig(config, m_3a_param, &(m_3a_param.stt));
    AAA_TRACE_END_D;
  }
  mtk_result_event event = {};
  // Mgr GetInfo
  {
    Hal3AGetInfo(m_3a_param, event, m_3a_output->hal3a);
  }
  {
    AAA_TRACE_D("AeMgrAdapt GetInfo");
    AeMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->ae));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AwbMgrAdapt GetInfo");
    AwbMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->awb));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AfMgrAdapt GetInfo");
    AfMgrAdapt::GetInfo(m_af_param, event, &(m_3a_output->af));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("LscMgrAdapt GetInfo");
    LscMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->lsc));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlashMgrAdapt GetInfo");
    FlashMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->flash));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlickerMgrAdapt GetInfo");
    FlickerMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->flicker));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AfAssistMgrAdapt GetInfo");
    AfAssistMgrAdaptGetInfo(event);
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("ToneMgrAdapt GetInfo");
    ToneMgrAdapt::GetInfo(m_3a_param, event,
                          &(m_3a_output->tone));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("Ai3aMgrAdapt GetInfo");
    Ai3aMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->ai3a));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("SttMgrAdapt GetInfo");
    SttMgrAdapt::GetInfo(m_3a_param, &(m_3a_output->stt),
      &(m_3a_output->stt_v2));
    AAA_TRACE_END_D;
  }
  // set value to data pool
  {
    AAA_TRACE_D("Set 2a date pool");
    IISP3ADataPool* pool = IISP3ADataPool::GetInstance(m_sensor_index);
    //
    Handler3AInfo handler = {};
    Read3ALastInfo(m_3a_output, handler);
    //
    data_2a data_2a_t = {};
    ConvertToData2A(handler, m_3a_param, data_2a_t);
    //
    if (pool) {
      pool->setLastData(data_2a_t);
      pool = nullptr;
    }
    AAA_TRACE_END_D;
  }
  // reset SttBufMgr
  m_stt_buf_mgr.Reset();
  AAA_TRACE_END_D;

  return 0;
}

int32_t Hal3AImp::GetHwInitialSetting(
  const mtk_3a_config& config, mtk_hw_initial_setting& result) {
  setTraceLevel();
  AAA_TRACE_D("GetHwInitialSetting");
  {
    UpdateDBKeyByConfig(config, m_3a_param.db_key);
  }
  //
  m_3a_param.request_id = config.request_id;
  m_3a_param.stt_id = RequestId::kUseDefaultId;
  mtk_result_event event = {};
  Hal3AGetInfo(m_3a_param, event, m_3a_output->hal3a);
  AeMgrAdapt::GetInitSetting(config, m_3a_param, &(m_3a_param.ae));
  AeMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->ae));
#if 0
  AeMgrAdapt::GetCapPline(config, m_3a_param, &(result.ae_pline_table));
#endif
  //
  ae_output_ctrl::Value ae_out = {};
  const ae_output_ctrl::type* ae_info = nullptr;
  ReadLastInfo<ae_output_ctrl>(m_3a_output->ae, ae_out, ae_info);
  result.ae_exp_table = ae_info->ae_exp_table;
  result.sensor_frame_rate = ae_info->ae_update_info.u2FrameRate_x10;
  AAA_TRACE_END_D;

  return 0;
}

int32_t Hal3AImp::NotifyEventDue(const uint64_t request_id) {
  AeMgrAdapt::NotifyEventDue(m_3a_param, request_id);
  ToneMgrAdapt::NotifyEventDue(m_3a_param, request_id);

  return 0;
}

bool Hal3AImp::IsNeedHighQualityCapture() {
  int32_t is_need_hqc = 0;

  ae_adapt_Unit units_in[] = {{0, &m_3a_param, sizeof(Mgr3AParam)}};
  ae_adapt_Group group_in =
    {sizeof(units_in) / sizeof(units_in[0]), &units_in[0]};

  ae_adapt_Unit units_out[] = {{0, &is_need_hqc, sizeof(int32_t)}};
  ae_adapt_Group group_out =
    {sizeof(units_out) / sizeof(units_out[0]), &units_out[0]};

  if (AeMgrAdapt::SendAEAdaptCtrl(AEAdaptCtrl_doPrepareCapAE,
                                  &group_in, sizeof(group_in),
                                  &group_out, sizeof(group_out)))
    HAL_LLSE1("SendAEAdaptCtrl fail!");

  return (is_need_hqc > 0) ? true : false;
}

int32_t Hal3AImp::GetResultForceUpdate(uint64_t request_id,
                                       mtk_3a_result& result,
                                       bool isNeedUpdateParam,
                                       bool isUpdatePartial) {
  // force_update: If user want to force update module result,
  //               can enable force_update flag.
  // EX: Multi-cam need to update result after sync,
  //     so enable force_update flag.

  if (isNeedUpdateParam == true) {
    m_3a_param.request_id = request_id;
    HAL_LLSI1("[%d] force update request id: %lx", __LINE__,
              m_3a_param.request_id);
  }

  m_3a_param.update_partial_result = isUpdatePartial;
  mtk_result_event event = {};
  // 2A
  Hal3AGetInfo(m_3a_param, event, m_3a_output->hal3a);
  AeMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->ae));
  ToneMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->tone));
  AwbMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->awb));
  Ai3aMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->ai3a));
  LscMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->lsc));
  AfAssistMgrAdaptGetInfo(event);
  m_3a_param.update_partial_result = false;
  // AF
  AfMgrAdapt::GetInfo(m_af_param, event, &(m_3a_output->af));
  //
  Handler3AInfo handler = {};
  ReadLastInfo<hal3a_output_ctrl>(m_3a_output->hal3a, handler.hal3a_out,
                                          handler.hal3a_info);
  ReadLastInfo<ae_output_ctrl>(m_3a_output->ae, handler.ae_out,
                                          handler.ae_info);
  ReadLastInfo<tone_output_ctrl>(m_3a_output->tone, handler.tone_out,
                                          handler.tone_info);
  ReadLastInfo<awb_output_ctrl>(m_3a_output->awb, handler.awb_out,
                                          handler.awb_info);
  ReadLastInfo<ai3a_output_ctrl>(m_3a_output->ai3a, handler.ai3a_out,
                                          handler.ai3a_info);
  ReadLastInfo<af_assist_output_ctrl>(m_3a_output->afasst, handler.afasst_out,
                                          handler.afasst_info);
  ReadLastInfo<af_output_ctrl>(m_3a_output->af, handler.af_out,
                                          handler.af_info);
  //
  ConvertToResultHal3A(handler, m_3a_param, result);
  ConvertToResultAE(handler, m_3a_param, result.ae_result);
  ConvertToResultTone(handler, m_3a_param, result.tone_result);
  ConvertToResultAWB(handler, m_3a_param, result.awb_result);
  ConvertToResultAI3A(handler, m_3a_param, result.ai3a_result);
  ConvertToResultAFAsst(handler, m_3a_param, result.afasst_result);
  ConvertToResultAF(handler, m_3a_param, result.af_result);

  return 0;
}

int32_t Hal3AImp::FirstNFrameEnQ(uint64_t request_id,
                                 const mtk_3a_param& param) {
  if (!param.is_dummy_request) {
    HAL_LLSD1("call aeMgrAdapter/awbMgrAdapternew API in here!");
    AeMgrAdapt::PostConfig(param, m_3a_param, &(m_3a_param.ae));
    AwbMgrAdapt::PostConfig(param, m_3a_param, &(m_3a_param.awb));
  }

  mtk_result_event event = { .is_first_n_frame_enq = true,
                             .first_n_frame_enq_id = request_id };
  // Mgr GetInfo
  {
    Hal3AGetInfo(m_3a_param, event, m_3a_output->hal3a);
  }
  {
    AAA_TRACE_D("AeMgrAdapt GetInfo");
    AeMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->ae));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AwbMgrAdapt GetInfo");
    AwbMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->awb));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AfMgrAdapt GetInfo");
    AfMgrAdapt::GetInfo(m_af_param, event, &(m_3a_output->af));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("LscMgrAdapt GetInfo");
    LscMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->lsc));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlashMgrAdapt GetInfo");
    FlashMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->flash));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("FlickerMgrAdapt GetInfo");
    FlickerMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->flicker));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("AfAssistMgrAdapt GetInfo");
    AfAssistMgrAdaptGetInfo(event);
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("ToneMgrAdapt GetInfo");
    ToneMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->tone));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("Ai3aMgrAdapt GetInfo");
    Ai3aMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->ai3a));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("SensorMgrAdapt GetInfo");
    SensorMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->sensor));
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("IrMgrAdapt GetInfo");
    IrMgrAdapt::GetInfo(m_3a_param, event, &(m_3a_output->ir));
    AAA_TRACE_END_D;
  }

  return 0;
}

// For CCT
int32_t Hal3AImp::Enable3ASetParam(const bool enable) {
  m_enable3ASetParam = enable;
  HAL_LLSI1("[%d] Enable: %d", __LINE__, m_enable3ASetParam);

  return 0;
}
int32_t Hal3AImp::GetSensorStaticInfo(NSCam::SensorStaticInfo* info) {
  *info = m_3a_comm->sensor_static_info_array.at(m_3a_comm->sensor_idx).info;
  HAL_LLSI1("[%d] Get SensorStaticInfo", __LINE__);

  return 0;
}
// for AOV
int32_t Hal3AImp::InitAOVDbUtil() {
  const char* db_path = IspTuningCustom::GET_CAMERA_DB_PATH();

  uint8_t index = 0;
  aaa_util_param_list params;

  aaa_util_param_unit units[2];
  aaa_util_create_in_common init_cmn_awb;
  init_cmn_awb.db_id = AAA_UTIL_DB_ID_AWB;
  init_cmn_awb.map_db_path = sqlitemod::getDBPathFromInstall(db_path);
  init_cmn_awb.param_db_path =
    sqlitemod::getDBPathFromInstall<db_kIdx_awb>(db_path);
  units[index].header = AAA_UTIL_CREATE_IN_COMMON;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&init_cmn_awb);
  units[index].data_size = sizeof(init_cmn_awb);
  index++;

  aaa_util_create_in_common init_cmn_ae;
  init_cmn_ae.db_id = AAA_UTIL_DB_ID_AE;
  init_cmn_ae.map_db_path = sqlitemod::getDBPathFromInstall(db_path);
  init_cmn_ae.param_db_path =
    sqlitemod::getDBPathFromInstall<db_kIdx_ae>(db_path);
  units[index].header = AAA_UTIL_CREATE_IN_COMMON;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&init_cmn_ae);
  units[index].data_size = sizeof(init_cmn_ae);
  index++;

  params.count = index;
  params.list = &units[0];

  return aaa_util_create(m_sensor_index, &params, sizeof(params));
}

uint32_t Hal3AImp::GetAOVInitBufSize(const v1_0::mtk_aov_init& init) {
  // prepare AE/AWB DB Util inputs
  uint8_t index = 0;
  aaa_util_param_list params;
  aaa_util_param_unit units[2];
  aaa_util_param_out_info out_info;
  aaa_util_param_in_common common;
  // prepare DB key
  if (!memset(&common.db_key, 0, sizeof(common.db_key)))
    HAL_LLSE1("memset error");
  common.db_key.db_Sensor = init.sensor_static.sensor_id;
  common.db_key.db_SensorMode = init.sensor_mode;
  common.db_key.db_FPS = init.fps;
  auto isp_tuning_cust = IspTuningCustom::createInstance(
    (ESensorDev_T)init.sensor_static.dev_id, m_sensor_index, m_sensor_index);
  mtk_3a_param param = {};
  param.is_get_aov_db = true;
  param.app_mode = init.app_mode;
  CAM_IDX_QRY_COMB_ISP7 db_key = {};
  if (isp_tuning_cust) {
    isp_tuning_cust->map_param_to_mapping_info(&param, 0, 0, 0, "",
                                              EZoom_IDX_00, db_key);
  }
  common.db_key.db_Feature = db_key.eFeature;
  common.db_key.db_CustomFeature = db_key.eCustomFeature;
  common.db_key.db_SensorFeature = db_key.eSensorFeature;

  /*****************
  *** Get AE DB size
  ******************/
  // Get AE NVRAM size
  common.param_group = AAA_UTIL_PARAM_GP_AE;
  index = 0;
  units[index].header = AAA_UTIL_PARAM_IN_COMMON;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&common);
  units[index].data_size = sizeof(common);
  index++;
  units[index].header = AAA_UTIL_PARAM_OUT_INFO;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&out_info);
  units[index].data_size = sizeof(out_info);
  index++;
  params.count = index;
  params.list = &units[0];
  if (aaa_util_ctrl(m_sensor_index, AAA_UTIL_CTRL_GET_PARAM,
                      &params, sizeof(params)))
    HAL_LLSE1("Get AE NVRAM size fail!");
  m_aov_param.ae_nvram_size = out_info.param_size;

  // Get AE Pline size
  common.param_group = AAA_UTIL_PARAM_GP_AE_PLINE;
  index = 0;
  units[index].header = AAA_UTIL_PARAM_IN_COMMON;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&common);
  units[index].data_size = sizeof(common);
  index++;
  units[index].header = AAA_UTIL_PARAM_OUT_INFO;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&out_info);
  units[index].data_size = sizeof(out_info);
  index++;
  params.count = index;
  params.list = &units[0];
  if (aaa_util_ctrl(m_sensor_index, AAA_UTIL_CTRL_GET_PARAM,
                      &params, sizeof(params)))
    HAL_LLSE1("Get AE Pline size fail!");
  m_aov_param.ae_pline_size = out_info.param_size;

  /******************
  *** Get AWB DB size
  *******************/
  // Get AWB NVRAM size
  common.param_group = AAA_UTIL_PARAM_GP_AWB;
  index = 0;
  units[index].header = AAA_UTIL_PARAM_IN_COMMON;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&common);
  units[index].data_size = sizeof(common);
  index++;
  units[index].header = AAA_UTIL_PARAM_OUT_INFO;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&out_info);
  units[index].data_size = sizeof(out_info);
  index++;
  params.count = index;
  params.list = &units[0];
  if (aaa_util_ctrl(m_sensor_index, AAA_UTIL_CTRL_GET_PARAM,
                      &params, sizeof(params)))
    HAL_LLSE1("Get AWB NVRAM size fail!");
  m_aov_param.awb_nvram_size = out_info.param_size;

  // Get AWB Stat size
  common.param_group = AAA_UTIL_PARAM_GP_AWB_STAT_PARAM;
  index = 0;
  units[index].header = AAA_UTIL_PARAM_IN_COMMON;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&common);
  units[index].data_size = sizeof(common);
  index++;
  units[index].header = AAA_UTIL_PARAM_OUT_INFO;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&out_info);
  units[index].data_size = sizeof(out_info);
  index++;
  params.count = index;
  params.list = &units[0];
  if (aaa_util_ctrl(m_sensor_index, AAA_UTIL_CTRL_GET_PARAM, &params,
      sizeof(params)))
    HAL_LLSE1("Get AWB Stat_Param size fail!");
  m_aov_param.awb_stat_size = out_info.param_size;

  HAL_LLSD1("Size of ae_nvram/ae_pline/awb_nvram/awb_stat(%u/%u/%u/%u)",
            m_aov_param.ae_nvram_size, m_aov_param.ae_pline_size,
            m_aov_param.awb_nvram_size, m_aov_param.awb_stat_size);

  uint32_t aa_DB_size = m_aov_param.ae_nvram_size + m_aov_param.ae_pline_size +
                        m_aov_param.awb_nvram_size + m_aov_param.awb_stat_size;

  return (sizeof(mgr3a::mgr_aov_init_info) + aa_DB_size);
}

void Hal3AImp::GetAOVInitInfo(intptr_t p_buf, const uint32_t buf_size,
                              const v1_0::mtk_aov_init& init) {
  if (!p_buf ||
      (buf_size < (sizeof(mgr3a::mgr_aov_init_info) +
                   m_aov_param.ae_nvram_size + m_aov_param.ae_pline_size +
                   m_aov_param.awb_nvram_size + m_aov_param.awb_stat_size)) ||
      init.sensor_mode >= SENSOR_SCENARIO_ID_MAX) {
    HAL_LLSE1("Wrong input! p_buf(%ld), size(%u/%lu), sensor_mode(%u/%d)",
              p_buf, buf_size, sizeof(mgr3a::mgr_aov_init_info),
              init.sensor_mode, SENSOR_SCENARIO_ID_MAX);
    return;
  }

  mgr3a::mgr_aov_init_info* p_aov_3a_info =
    reinterpret_cast<mgr3a::mgr_aov_init_info*>(p_buf);


  /* get common info */
  p_aov_3a_info->sensor_width = init.sensor_width;
  p_aov_3a_info->sensor_height = init.sensor_height;
  p_aov_3a_info->fps = init.fps;
  p_aov_3a_info->ae_nvram_size = m_aov_param.ae_nvram_size;
  p_aov_3a_info->ae_pline_size = m_aov_param.ae_pline_size;
  p_aov_3a_info->awb_nvram_size = m_aov_param.awb_nvram_size;
  p_aov_3a_info->awb_stat_size = m_aov_param.awb_stat_size;


  /* get AE sensor info */
  const SensorStaticInfo& sensor_static = init.sensor_static;
  const SensorInitialDynamicInfo& sensor_dynamic = init.sensor_dynamic;
  const auto& sensor_dynamic_M =
    sensor_dynamic.by_sensor_mode_info[init.sensor_mode];
  p_aov_3a_info->ae_hw_cfg.min_gain = sensor_dynamic_M.min_gain;
  p_aov_3a_info->ae_hw_cfg.max_gain = sensor_dynamic_M.max_gain;
  p_aov_3a_info->ae_hw_cfg.mini_iso = sensor_dynamic.gain_iSO;
  p_aov_3a_info->ae_hw_cfg.gain_step_unit = sensor_dynamic.gain_step_unit;
  uint32_t bin_sum_ratio = 1;
  if (sensor_dynamic_M.bin_sum_ratio < 1)
    HAL_LLSE1("Get binning ratio < 1, set to 1");
  else
    bin_sum_ratio = sensor_dynamic_M.bin_sum_ratio;
  uint32_t max_bin_sum_ratio = 1;
  for (uint32_t i = 0; i < SENSOR_SCENARIO_ID_MAX; i++) {
    uint32_t bin_sum_M = sensor_dynamic.by_sensor_mode_info[i].bin_sum_ratio;
    max_bin_sum_ratio = (max_bin_sum_ratio < bin_sum_M) ?
                        bin_sum_M :
                        max_bin_sum_ratio;
  }
  p_aov_3a_info->ae_hw_cfg.iso_base =
    sensor_dynamic.gain_iSO * bin_sum_ratio / max_bin_sum_ratio;
  p_aov_3a_info->ae_hw_cfg.min_time_ns = sensor_dynamic_M.min_time_ns;
  p_aov_3a_info->ae_hw_cfg.exp_unit_ns =
    sensor_dynamic_M.line_time * sensor_dynamic_M.shutter_step;
  p_aov_3a_info->gain_tbl.cnt = sensor_dynamic.real_gain_table_size / 4;
  memcpy(&(p_aov_3a_info->gain_tbl.table), &sensor_dynamic.gain_table,
         sizeof(uint32_t) * AOV_MAX_GAIN_ANCHOR);
  p_aov_3a_info->ae_hw_cfg.max_frame_x10 =
    sensor_static.info.mode_stats[init.sensor_mode].fps;
  p_aov_3a_info->line_time = sensor_dynamic_M.line_time;
  p_aov_3a_info->fine_integ_line = sensor_dynamic_M.fine_integ_line;
  p_aov_3a_info->ae_hw_cfg.lens_fno_x100 =
    static_cast<uint32_t>(100 * init.fno);
  p_aov_3a_info->ae_hw_cfg.focus_length_x100 =
    static_cast<uint32_t>(100 * init.focal_length);

  /* get AWB OTP info */
  auto& S2aAwb = init.cal_aa.Single2A.S2aAwb;
  p_aov_3a_info->gold_gain.i4R = S2aAwb.rGoldGainu4R;
  p_aov_3a_info->gold_gain.i4G = S2aAwb.rGoldGainu4G;
  p_aov_3a_info->gold_gain.i4B = S2aAwb.rGoldGainu4B;
  p_aov_3a_info->unit_gain.i4R = S2aAwb.rUnitGainu4R;
  p_aov_3a_info->unit_gain.i4G = S2aAwb.rUnitGainu4G;
  p_aov_3a_info->unit_gain.i4B = S2aAwb.rUnitGainu4B;


  /* get AE/AWB DB */
  // prepare AE/AWB DB Util inputs
  uint8_t index = 0;
  aaa_util_param_list params;
  aaa_util_param_unit units[3];
  aaa_util_param_out_info out_info;
  aaa_util_param_in_common common;
  // prepare DB key
  if (!memset(&common.db_key, 0, sizeof(common.db_key)))
    HAL_LLSE1("memset error");
  common.db_key.db_Sensor = init.sensor_static.sensor_id;
  common.db_key.db_SensorMode = init.sensor_mode;
  common.db_key.db_FPS = init.fps;
  auto isp_tuning_cust = IspTuningCustom::createInstance(
    (ESensorDev_T)init.sensor_static.dev_id, m_sensor_index, m_sensor_index);
  mtk_3a_param param = {};
  param.is_get_aov_db = true;
  param.app_mode = init.app_mode;
  CAM_IDX_QRY_COMB_ISP7 db_key = {};
  if (isp_tuning_cust) {
    isp_tuning_cust->map_param_to_mapping_info(&param, 0, 0, 0, "",
                                                EZoom_IDX_00, db_key);
  }
  common.db_key.db_Feature = db_key.eFeature;
  common.db_key.db_CustomFeature = db_key.eCustomFeature;
  common.db_key.db_SensorFeature = db_key.eSensorFeature;

  auto& key = common.db_key;
  HAL_LLSI1("AOV DB key: Custom(%d), Flash(%d), Action(%d), Project(%d), "
            "Sensor(%d), SensorMode(%d), App(%d), FlashDevice(%d), "
            "Feature(%d), SensorFeature(%d), CustomFeature(%d, AppSize(%d) "
            "FPS(%d), Latency(%d), CameraModule(%d), YUVSize(%d), Zoom(%d)",
            key.db_Custom, key.db_Flash, key.db_Action, key.db_Project,
            key.db_Sensor, key.db_SensorMode, key.db_App, key.db_FlashDevice,
            key.db_Feature, key.db_SensorFeature, key.db_CustomFeature,
            key.db_AppSize, key.db_FPS, key.db_Latency, key.db_CameraModule,
            key.db_YUVSize, key.db_Zoom);

  // get AE NVRAM
  uint8_t *p_ae_nvram = reinterpret_cast<uint8_t*>(p_buf) +
                        sizeof(mgr3a::mgr_aov_init_info);
  common.param_group = AAA_UTIL_PARAM_GP_AE;
  index = 0;
  units[index].header = AAA_UTIL_PARAM_IN_COMMON;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&common);
  units[index].data_size = sizeof(common);
  index++;
  units[index].header = AAA_UTIL_PARAM_OUT_PARAMS;
  units[index].data_ptr = p_ae_nvram;
  units[index].data_size = m_aov_param.ae_nvram_size;
  index++;
  units[index].header = AAA_UTIL_PARAM_OUT_INFO;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&out_info);
  units[index].data_size = sizeof(out_info);
  index++;
  params.count = index;
  params.list = &units[0];
  if (aaa_util_ctrl(m_sensor_index, AAA_UTIL_CTRL_GET_PARAM, &params,
                    sizeof(params)))
    HAL_LLSE1("Get AE NVRAM fail!");

  HAL_LLSI1("AE NVRAM: param_size(%u), param_id(%d), param_id_grouplite(%d), "
            "param_id_groupparam(%d), param_id_grouppline(%d)",
            out_info.param_size, out_info.param_id, out_info.param_id_grouplite,
            out_info.param_id_groupparam, out_info.param_id_grouppline);

  // get AE Pline
  uint8_t *p_ae_pline = p_ae_nvram + m_aov_param.ae_nvram_size;
  common.param_group = AAA_UTIL_PARAM_GP_AE_PLINE;
  index = 0;
  units[index].header = AAA_UTIL_PARAM_IN_COMMON;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&common);
  units[index].data_size = sizeof(common);
  index++;
  units[index].header = AAA_UTIL_PARAM_OUT_PARAMS;
  units[index].data_ptr = p_ae_pline;
  units[index].data_size = m_aov_param.ae_pline_size;
  index++;
  units[index].header = AAA_UTIL_PARAM_OUT_INFO;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&out_info);
  units[index].data_size = sizeof(out_info);
  index++;
  params.count = index;
  params.list = &units[0];
  if (aaa_util_ctrl(m_sensor_index, AAA_UTIL_CTRL_GET_PARAM, &params,
                    sizeof(params)))
    HAL_LLSE1("Get AE Pline fail!");

  HAL_LLSI1("AE Pline: param_size(%u), param_id(%d), param_id_grouplite(%d), "
            "param_id_groupparam(%d), param_id_grouppline(%d)",
            out_info.param_size, out_info.param_id, out_info.param_id_grouplite,
            out_info.param_id_groupparam, out_info.param_id_grouppline);

  // get AWB NVRAM
  uint8_t *p_awb_nvrm = p_ae_pline + m_aov_param.ae_pline_size;
  common.param_group = AAA_UTIL_PARAM_GP_AWB;
  index = 0;
  units[index].header = AAA_UTIL_PARAM_IN_COMMON;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&common);
  units[index].data_size = sizeof(common);
  index++;
  units[index].header = AAA_UTIL_PARAM_OUT_PARAMS;
  units[index].data_ptr = p_awb_nvrm;
  units[index].data_size = m_aov_param.awb_nvram_size;
  index++;
  units[index].header = AAA_UTIL_PARAM_OUT_INFO;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&out_info);
  units[index].data_size = sizeof(out_info);
  index++;
  params.count = index;
  params.list = &units[0];
  if (aaa_util_ctrl(m_sensor_index, AAA_UTIL_CTRL_GET_PARAM, &params,
                      sizeof(params)))
    HAL_LLSE1("Get AWB NVRAM fail!");

  HAL_LLSI1("AWB NVRAM: param_size(%u), param_id(%d), param_id_grouplite(%d), "
            "param_id_groupparam(%d), param_id_grouppline(%d)",
            out_info.param_size, out_info.param_id, out_info.param_id_grouplite,
            out_info.param_id_groupparam, out_info.param_id_grouppline);

  // get AWB Stat_Param
  uint8_t *p_awb_stat = p_awb_nvrm + m_aov_param.awb_nvram_size;
  common.param_group = AAA_UTIL_PARAM_GP_AWB_STAT_PARAM;
  index = 0;
  units[index].header = AAA_UTIL_PARAM_IN_COMMON;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&common);
  units[index].data_size = sizeof(common);
  index++;
  units[index].header = AAA_UTIL_PARAM_OUT_PARAMS;
  units[index].data_ptr = p_awb_stat;
  units[index].data_size = m_aov_param.awb_stat_size;
  index++;
  units[index].header = AAA_UTIL_PARAM_OUT_INFO;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&out_info);
  units[index].data_size = sizeof(out_info);
  index++;
  params.count = index;
  params.list = &units[0];
  if (aaa_util_ctrl(m_sensor_index, AAA_UTIL_CTRL_GET_PARAM, &params,
                      sizeof(params)))
    HAL_LLSE1("Get AWB stat_Param fail!");

  HAL_LLSI1("AWB Stat: param_size(%u), param_id(%d), param_id_grouplite(%d), "
            "param_id_groupparam(%d), param_id_grouppline(%d)",
            out_info.param_size, out_info.param_id, out_info.param_id_grouplite,
            out_info.param_id_groupparam, out_info.param_id_grouppline);

  HAL_LLSI1("Common: sensor_mode(%u), app_mode/db_CustomFeature(%d/%d), "
            "fps(%u), tg_size(%u/%u), buf_ptr(%ld/%p/%p/%p/%p) "
            "AE: line_time(%u), fine_integ_line(%d), gain(%u/%u), "
            "min_iso(%u), gain_step(%u), iso_base(%u), "
            "min_time(%u), exp_unit(%u), max_frame(%u), gain_tbl_cnt(%u), "
            "lens_fno(%u), focus_length(%u). "
            "AWB: gold_gain(%d/%d/%d), unit_gain(%d/%d/%d)",
            init.sensor_mode, init.app_mode, common.db_key.db_CustomFeature,
            p_aov_3a_info->fps,
            p_aov_3a_info->sensor_width, p_aov_3a_info->sensor_height,
            p_buf, p_ae_nvram, p_ae_pline, p_awb_nvrm, p_awb_stat,
            p_aov_3a_info->line_time, p_aov_3a_info->fine_integ_line,
            p_aov_3a_info->ae_hw_cfg.min_gain,
            p_aov_3a_info->ae_hw_cfg.max_gain,
            p_aov_3a_info->ae_hw_cfg.mini_iso,
            p_aov_3a_info->ae_hw_cfg.gain_step_unit,
            p_aov_3a_info->ae_hw_cfg.iso_base,
            p_aov_3a_info->ae_hw_cfg.min_time_ns,
            p_aov_3a_info->ae_hw_cfg.exp_unit_ns,
            p_aov_3a_info->ae_hw_cfg.max_frame_x10,
            p_aov_3a_info->gain_tbl.cnt,
            p_aov_3a_info->ae_hw_cfg.lens_fno_x100,
            p_aov_3a_info->ae_hw_cfg.focus_length_x100,
            p_aov_3a_info->gold_gain.i4R,
            p_aov_3a_info->gold_gain.i4G,
            p_aov_3a_info->gold_gain.i4B,
            p_aov_3a_info->unit_gain.i4R,
            p_aov_3a_info->unit_gain.i4G,
            p_aov_3a_info->unit_gain.i4B);
}

int32_t Hal3AImp::UnInitAOVDbUtil() {
  m_aov_param = {};  // reset AOV DB param

  // destroy AE/AWB DB Util
  uint8_t index = 0;
  aaa_util_param_list params;

  aaa_util_param_unit units[1];
  index = 0;
  aaa_util_destroy_in_common cmn;
  cmn.db_id = AAA_UTIL_DB_ID_AWB;
  units[index].header = AAA_UTIL_DESTROY_IN_COMMON;
  units[index].data_ptr = reinterpret_cast<uint8_t*>(&cmn);
  units[index].data_size = sizeof(cmn);
  index++;

  params.count = index;
  params.list = &units[0];

  return aaa_util_destroy(m_sensor_index, &params, sizeof(params));
}

int32_t Hal3AImp::Sync2ASetting(const mtk_sync3a_control_info& info) {
  LscMgrAdapt::SyncSetting(info, m_3a_param, &(m_3a_param.lsc));
  return 0;
}

/******************************************************************************
 *  Private API
 ******************************************************************************/
// Life cycle
void Hal3AImp::Hal3AGetInfo(const Mgr3AParam& mgr_param,
                            const mtk_result_event& mgr_event,
                            hal3a_output_ctrl& out) {
  if (mgr_event.is_first_n_frame_enq) {
    uint64_t req_id = mgr_event.first_n_frame_enq_id;
    hal3a_output_ctrl::Key key_t = {};
    hal3a_output_ctrl::Value val_t = {};
    out.ReadFromTemp(key_t, val_t);

    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>(*val_t.sp_vec);
    auto hal3a_info = reinterpret_cast<hal3a_output_info*>(uniq_ptr->data());
    hal3a_info->request_id = req_id;
    hal3a_info->stt_id = 0;

    hal3a_output_ctrl::Key key = { .enq_id = std::nullopt,
                                 .uniq_id = req_id, .is_final = true };
    out.Write(key, std::move(uniq_ptr));
  } else {
    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
    uniq_ptr->resize(sizeof(hal3a_output_info));
    auto hal3a_info = reinterpret_cast<hal3a_output_info*>(uniq_ptr->data());
    hal3a_info->request_id = m_3a_param.request_id;
    hal3a_info->stt_id = m_3a_param.stt_id;
    hal3a_output_ctrl::Key key = { .enq_id = std::nullopt,
                          .uniq_id = mgr_param.request_id,
                          .is_final = (!mgr_param.update_partial_result) };
    out.Write(key, std::move(uniq_ptr));
  }

  return;
}

int32_t Hal3AImp::UpdateDBKeyByConfig(const mtk_3a_config& config,
                             CAM_IDX_QRY_COMB_ISP7& db_key) const {
    auto dev =
        m_3a_comm->sensor_static_info_array.at(m_sensor_index).dev_id;
    auto module_id =
        m_3a_comm->sensor_static_info_array.at(m_sensor_index).module_id;
    auto sensor_id =
        m_3a_comm->sensor_static_info_array.at(m_sensor_index).sensor_id;
    uint8_t sensor_mode = config.control_config.sensor_mode;
    auto idx_mgr = IdxMgr::createInstance(static_cast<ESensorDev_T>(dev));
    auto tuning_provider =
      mtk::isphal::v1::ITuningDataProvider::createInstance(
        m_sensor_index, dev, CAMSYS_USER_ID, sensor_id);
    auto isp_tuning_cust = IspTuningCustom::getInstance(m_sensor_index);

    // Get latest mapping info
    idx_mgr->getLatestMappingInfo(static_cast<ESensorDev_T>(dev), db_key);
    string str_factor_value;
    bool ret = NSCam::ATMsEventMgr::getInstance()->getFactor("APP_NAME",
                                                             str_factor_value);
    EZoom_T eZoom =
        (EZoom_T)tuning_provider->map_Zoom_value2index(config.zoom_ratio);
    // Update mapping info by custom
    if (isp_tuning_cust) {
      isp_tuning_cust->map_config_to_mapping_info(&config, dev, module_id,
                      sensor_mode, str_factor_value, eZoom, db_key);
    }
    // Get mapping info to latest
    idx_mgr->updateLatestMappingInfo(static_cast<ESensorDev_T>(dev),
                                     db_key);

  return 0;
}
// Per frame
int32_t Hal3AImp::UpdateDBKey(const mtk_3a_param& param,
                             CAM_IDX_QRY_COMB_ISP7& db_key) const {
    auto dev =
        m_3a_comm->sensor_static_info_array.at(m_sensor_index).dev_id;
    auto module_id =
        m_3a_comm->sensor_static_info_array.at(m_sensor_index).module_id;
    auto sensor_id =
        m_3a_comm->sensor_static_info_array.at(m_sensor_index).sensor_id;
    uint8_t sensor_mode = param.fast_switch_param.sensor_mode;
    auto idx_mgr = IdxMgr::createInstance(static_cast<ESensorDev_T>(dev));
    auto tuning_provider =
      mtk::isphal::v1::ITuningDataProvider::createInstance(
        m_sensor_index, dev, CAMSYS_USER_ID, sensor_id);
    auto isp_tuning_cust = IspTuningCustom::createInstance(
        (ESensorDev_T)dev, m_sensor_index, m_sensor_index);

    // Get latest mapping info
    idx_mgr->getLatestMappingInfo(static_cast<ESensorDev_T>(dev), db_key);
    string str_factor_value;
    bool ret = NSCam::ATMsEventMgr::getInstance()->getFactor("APP_NAME",
                                                             str_factor_value);
    EZoom_T eZoom =
        (EZoom_T)tuning_provider->map_Zoom_value2index(param.zoom_ratio);
    // Update mapping info by custom
    if (isp_tuning_cust) {
      isp_tuning_cust->map_param_to_mapping_info(&param, dev, module_id,
        sensor_mode, str_factor_value, eZoom, db_key);
    }
    // Get mapping info to latest
    idx_mgr->updateLatestMappingInfo(static_cast<ESensorDev_T>(dev),
                                     db_key);

  CAT_LOGD("[CAT][3AHAL][DBKeyIn] req_id:%lu sensor_idx:%d "
      "sensor_mode:%d face_num:%d multiexp_hdr_mode:%d "
      "zoom_ratio:%d target_size_w:%d target_size_h:%d "
      "flash_type:%d capture_intent:%d custom_00:%d "
      "tuning_feature:%ld sensor_feature:%ld custom_feature:%d "
      "custom_feature_cap:%d tuning_feature_cap:%ld",
      param.request_id, m_sensor_index,
      sensor_mode, param.face_num, param.multiexp_hdr_mode,
      param.zoom_ratio, param.target_size_w, param.target_size_h,
      param.flash_type, param.capture_intent, param.custom_00,
      param.tuning_feature, param.sensor_feature, param.custom_feature,
      param.custom_feature_cap, param.tuning_feature_cap);

  CAT_LOGD("[CAT][3AHAL][DBKeyOut] req_id:%lu sensor_idx:%d "
      "eSensorMode:%d eApp:%d "
      "eYUVSize:%d eFlash:%d eCustom:%d eFeature:%d "
      "eCustomFeature:%d eSensorFeature:%d",
      param.request_id, m_sensor_index,
      db_key.eSensorMode, db_key.eApp, db_key.eYUVSize,
      db_key.eFlash, db_key.eCustom, db_key.eFeature,
      db_key.eCustomFeature, db_key.eSensorFeature);

  return 0;
}
int32_t Hal3AImp::_UpdateDBKey(const DBKeyInput& /* param */,
                             CAM_IDX_QRY_COMB_ISP7& /* db_key */) const {
  return 0;
}
int32_t Hal3AImp::UpdateBufInfo(const std::shared_ptr<Mgr3AOutput>& _3a_output,
                                const mtk_buf_info& info) const {
  const std::shared_ptr<Mgr3AOutput>& out = _3a_output;
  // Query 3a setting id
  ae_output_ctrl::Key ae_key = {};
  ae_output_ctrl::Value ae_out = {};
  if (out->ae.ReadByEnQId(info.driver_frame_id, ae_key, ae_out) == 0) {
    const ae_output_ctrl::type* ae_info =
        reinterpret_cast<const ae_output_ctrl::type*>(ae_out.sp_vec->data());
    info.request_id = ae_key.uniq_id;
    info.ae_setting_id = ae_key.uniq_id;
    info.ae_stat_info.ae_id = ae_key.uniq_id;
    info.ae_stat_info.is_stat_invalid = (ae_key.uniq_id != info.request_id);
    info.ae_stat_info.stt_flash_state = (int32_t)info.flash_state;
    info.ae_stat_info.ae_exp_table = ae_info->ae_exp_table;
    info.ae_stat_info.ae_calc_table = ae_info->ae_calc_table;
    info.ae_stat_info.ev_compensate = ae_info->ae_output_isp_info.i4AEComp;
    info.ae_stat_info.ev_index =
        ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T].ev;
    info.ae_stat_info.aai_enable = ae_info->ae_stat_config.aai_r1_enable;
    if (!memcpy(&(info.aai_map), &(ae_info->ae_stat_config.aai_roi_map),
          sizeof(uint8_t) * MTK_CAM_UAPI_ROI_MAP_BLK_NUM))
      HAL_LLSE1("memcpy error");
    if (!memcpy(&(info.ae_stat_info.ae_zoom_win), &(ae_info->ae_zoom_win),
          sizeof(AEZOOM_WINDOW_T)))
      HAL_LLSE1("memcpy error");
    if (!memcpy(&(info.ae_stat_info.ae_aao_win), &(ae_info->ae_aao_win),
          sizeof(AEAAO_WINDOW_T)))
      HAL_LLSE1("memcpy error");
  }

  MgrOutputCtrlBase::Key key = {};
  MgrOutputCtrlBase::Value val = {};
  if (out->tone.ReadByEnQId(info.driver_frame_id, key, val) == 0) {
    info.tone_setting_id = key.uniq_id;
  }
  if (out->awb.ReadByEnQId(info.driver_frame_id, key, val) == 0) {
    info.awb_setting_id = key.uniq_id;
  }
  if (out->af.ReadByEnQId(info.driver_frame_id, key, val) == 0) {
    info.af_setting_id = key.uniq_id;
  }
  if (out->afasst.ReadByEnQId(info.driver_frame_id, key, val) == 0) {
    info.afasst_setting_id = key.uniq_id;
  }
  if (out->flicker.ReadByEnQId(info.driver_frame_id, key, val) == 0) {
    info.flicker_setting_id = key.uniq_id;
  }
  if (out->flash.ReadByEnQId(info.driver_frame_id, key, val) == 0) {
    info.flash_setting_id = key.uniq_id;
  }
  if (out->lsc.ReadByEnQId(info.driver_frame_id, key, val) == 0) {
    info.lsc_setting_id = key.uniq_id;
  }
  if (out->ai3a.ReadByEnQId(info.driver_frame_id, key, val) == 0) {
    info.ai3a_setting_id = key.uniq_id;
  }
  if (out->ir.ReadByEnQId(info.driver_frame_id, key, val) == 0) {
    info.ir_setting_id = key.uniq_id;
  }
  if (out->sensor.ReadByEnQId(info.driver_frame_id, key, val) == 0) {
    info.sensor_setting_id = key.uniq_id;
  }

  HAL_LLSD2_IF(m_debug_log, "ae(%#lx) tone(%#lx) awb(%#lx) af(%#lx) "
      "afasst(%#lx) flicker(%#lx) flash(%#lx) lsc(%#lx) ai3a(%#lx) ir(%#lx) "
      "sensor(%#lx)", info.ae_setting_id, info.tone_setting_id,
      info.awb_setting_id, info.af_setting_id, info.afasst_setting_id,
      info.flicker_setting_id, info.flash_setting_id, info.lsc_setting_id,
      info.ai3a_setting_id, info.ir_setting_id,
      info.sensor_setting_id);

  return 0;
}

void Hal3AImp::Read3ALastInfo(const std::shared_ptr<Mgr3AOutput>& _3a_output,
                              Handler3AInfo& handler) {
  ReadLastInfo<hal3a_output_ctrl>(_3a_output->hal3a, handler.hal3a_out,
                                                  handler.hal3a_info);
  ReadLastInfo<ae_output_ctrl>(_3a_output->ae, handler.ae_out,
                                                  handler.ae_info);
  ReadLastInfo<awb_output_ctrl>(_3a_output->awb, handler.awb_out,
                                                  handler.awb_info);
  ReadLastInfo<af_output_ctrl>(_3a_output->af, handler.af_out,
                                                  handler.af_info);
  ReadLastInfo<af_assist_output_ctrl>(_3a_output->afasst, handler.afasst_out,
                                                  handler.afasst_info);
  ReadLastInfo<lsc_output_ctrl>(_3a_output->lsc, handler.lsc_out,
                                                  handler.lsc_info);
  ReadLastInfo<flash_output_ctrl>(_3a_output->flash, handler.flash_out,
                                                  handler.flash_info);
  ReadLastInfo<flicker_output_ctrl>(_3a_output->flicker, handler.flicker_out,
                                                  handler.flicker_info);
  ReadLastInfo<tone_output_ctrl>(_3a_output->tone, handler.tone_out,
                                                  handler.tone_info);
  ReadLastInfo<ir_output_ctrl>(_3a_output->ir, handler.ir_out, handler.ir_info);
  ReadLastInfo<ai3a_output_ctrl>(_3a_output->ai3a, handler.ai3a_out,
                                                  handler.ai3a_info);
  ReadLastInfo<sensor_output_ctrl>(_3a_output->sensor, handler.sensor_out,
                                                  handler.sensor_info);
  ReadLastInfo<stt_output_ctrl>(_3a_output->stt, handler.stt_out,
                                                  handler.stt_info);
}

template <class T>
void Hal3AImp::ReadLastInfo(const T& ctrl,
                            typename T::Value& value_out,
                            const typename T::type*& info_out) {
  uint64_t id = 0;
  if (ctrl.ReadLast(id, value_out) != 0) {
    CAM_ULOGM_ASSERT(false, "[%s] %s ReadLast fail!", __FUNCTION__,
                     typeid(T).name());
  }
  info_out =
      reinterpret_cast<const typename T::type*>(value_out.sp_vec->data());
}

void Hal3AImp::Read3AEnQInfo(uint64_t enq_request_id,
                             const std::shared_ptr<Mgr3AOutput>& _3a_output,
                             Handler3AInfo& handler) {
  ReadEnQInfo<hal3a_output_ctrl>(enq_request_id, _3a_output->hal3a,
                                  handler.hal3a_out, handler.hal3a_info);
  ReadEnQInfo<ae_output_ctrl>(enq_request_id, _3a_output->ae, handler.ae_out,
                                  handler.ae_info);
  ReadEnQInfo<awb_output_ctrl>(enq_request_id, _3a_output->awb, handler.awb_out,
                                  handler.awb_info);
  ReadEnQInfo<af_output_ctrl>(enq_request_id, _3a_output->af, handler.af_out,
                                  handler.af_info);
  ReadEnQInfo<af_assist_output_ctrl>(enq_request_id, _3a_output->afasst,
                                  handler.afasst_out, handler.afasst_info);
  ReadEnQInfo<lsc_output_ctrl>(enq_request_id, _3a_output->lsc, handler.lsc_out,
                                  handler.lsc_info);
  ReadEnQInfo<flash_output_ctrl>(enq_request_id, _3a_output->flash,
                                  handler.flash_out, handler.flash_info);
  ReadEnQInfo<flicker_output_ctrl>(enq_request_id, _3a_output->flicker,
                                  handler.flicker_out, handler.flicker_info);
  ReadEnQInfo<tone_output_ctrl>(enq_request_id, _3a_output->tone,
                                  handler.tone_out, handler.tone_info);
  ReadEnQInfo<ir_output_ctrl>(enq_request_id, _3a_output->ir, handler.ir_out,
                                  handler.ir_info);
  ReadEnQInfo<ai3a_output_ctrl>(enq_request_id, _3a_output->ai3a,
                                  handler.ai3a_out, handler.ai3a_info);
  ReadEnQInfo<sensor_output_ctrl>(enq_request_id, _3a_output->sensor,
                                  handler.sensor_out, handler.sensor_info);
  ReadLastInfo<stt_output_ctrl>(_3a_output->stt, handler.stt_out,
                                                 handler.stt_info);
}

void Hal3AImp::Read3AInfo(uint64_t request_id,
                          const std::shared_ptr<Mgr3AOutput>& _3a_output,
                          Handler3AInfo& handler) {
  ReadQInfo<hal3a_output_ctrl>(request_id, _3a_output->hal3a,
                              handler.hal3a_out, handler.hal3a_info);
  ReadEnQInfo<ae_output_ctrl>(request_id, _3a_output->ae, handler.ae_out,
                                  handler.ae_info);
  ReadQInfo<awb_output_ctrl>(request_id, _3a_output->awb,
                              handler.awb_out, handler.awb_info);
  ReadQInfo<af_output_ctrl>(request_id, _3a_output->af, handler.af_out,
                                  handler.af_info);
  ReadQInfo<af_assist_output_ctrl>(request_id, _3a_output->afasst,
                                  handler.afasst_out, handler.afasst_info);
  ReadQInfo<lsc_output_ctrl>(request_id, _3a_output->lsc, handler.lsc_out,
                                  handler.lsc_info);
  ReadQInfo<flash_output_ctrl>(request_id, _3a_output->flash,
                                  handler.flash_out, handler.flash_info);
  ReadQInfo<flicker_output_ctrl>(request_id, _3a_output->flicker,
                                  handler.flicker_out, handler.flicker_info);
  ReadQInfo<tone_output_ctrl>(request_id, _3a_output->tone,
                                  handler.tone_out, handler.tone_info);
  ReadQInfo<ir_output_ctrl>(request_id, _3a_output->ir, handler.ir_out,
                                  handler.ir_info);
  ReadQInfo<ai3a_output_ctrl>(request_id, _3a_output->ai3a,
                                  handler.ai3a_out, handler.ai3a_info);
  ReadQInfo<sensor_output_ctrl>(request_id, _3a_output->sensor,
                                  handler.sensor_out, handler.sensor_info);
  ReadLastInfo<stt_output_ctrl>(_3a_output->stt, handler.stt_out,
                                                 handler.stt_info);
}

template <class T>
void Hal3AImp::ReadEnQInfo(uint64_t enq_request_id,
                              const T& ctrl,
                              typename T::Value& value_out,
                              const typename T::type*& info_out) {
  typename T::Key key = {};
  if (ctrl.ReadByEnQId(enq_request_id, key, value_out) != 0) {
    CAM_ULOGM_ASSERT(false, "[%s] %s ReadByEnQId(#%lx) fail!",
        __FUNCTION__, typeid(T).name(), enq_request_id);
  }
  info_out = reinterpret_cast<const typename T::type*>
             (value_out.sp_vec->data());
}

template<typename T>
void Hal3AImp::ReadQInfo(uint64_t request_id,
                         const T& ctrl,
                         typename T::Value& value_out,
                         const typename T::type*& info_out) {
  typename T::Key key = {};
  if (ctrl.ReadByUniqId(request_id, key, value_out) != 0) {
    CAM_ULOGM_ASSERT(false, "[%s] %s ReadByUniqId(#%lx) fail!",
        __FUNCTION__, typeid(T).name(), request_id);
  }
  info_out = reinterpret_cast<const typename T::type*>
             (value_out.sp_vec->data());
}

void Hal3AImp::Read3ALastEnQ(const std::shared_ptr<Mgr3AOutput>& _3a_output,
                             Handler3AInfo& handler) {
  ReadLastEnQ<hal3a_output_ctrl>(_3a_output->hal3a,
                                  handler.hal3a_out, handler.hal3a_info);
  ReadLastEnQ<ae_output_ctrl>(_3a_output->ae, handler.ae_out,
                                  handler.ae_info);
  ReadLastEnQ<awb_output_ctrl>(_3a_output->awb, handler.awb_out,
                                  handler.awb_info);
  ReadLastEnQ<af_output_ctrl>(_3a_output->af, handler.af_out,
                                  handler.af_info);
  ReadLastEnQ<af_assist_output_ctrl>(_3a_output->afasst,
                                  handler.afasst_out, handler.afasst_info);
  ReadLastEnQ<lsc_output_ctrl>(_3a_output->lsc, handler.lsc_out,
                                  handler.lsc_info);
  ReadLastEnQ<flash_output_ctrl>(_3a_output->flash,
                                  handler.flash_out, handler.flash_info);
  ReadLastEnQ<flicker_output_ctrl>(_3a_output->flicker,
                                  handler.flicker_out, handler.flicker_info);
  ReadLastEnQ<tone_output_ctrl>(_3a_output->tone,
                                  handler.tone_out, handler.tone_info);
  ReadLastEnQ<ir_output_ctrl>(_3a_output->ir, handler.ir_out,
                                  handler.ir_info);
  ReadLastEnQ<ai3a_output_ctrl>(_3a_output->ai3a,
                                  handler.ai3a_out, handler.ai3a_info);
  ReadLastEnQ<sensor_output_ctrl>(_3a_output->sensor,
                                  handler.sensor_out, handler.sensor_info);
  ReadLastInfoNoLock<stt_output_ctrl>(_3a_output->stt, handler.stt_out,
                                                 handler.stt_info);
}

template <class T>
void Hal3AImp::ReadLastEnQ(const T& ctrl,
                           typename T::Value& value_out,
                           const typename T::type*& info_out) {
  typename T::Key key = {};
  if (ctrl.ReadLastEnQ(key, value_out) != 0) {
    CAM_ULOGM_ASSERT(false, "[%s] %s ReadLastEnQ fail!",
        __FUNCTION__, typeid(T).name());
  }
  info_out = reinterpret_cast<const typename T::type*>
             (value_out.sp_vec->data());
}

template <class T>
void Hal3AImp::ReadLastInfoNoLock(const T& ctrl,
                            typename T::Value& value_out,
                            const typename T::type*& info_out) {
  typename T::Key key = {};
  if (ctrl.ReadLastNoLock(key, value_out) != 0) {
    CAM_ULOGM_ASSERT(false, "[%s] %s ReadLastNoLock fail!", __FUNCTION__,
                     typeid(T).name());
  }
  info_out =
      reinterpret_cast<const typename T::type*>(value_out.sp_vec->data());
}

void Hal3AImp::ConvertToData2A(const Handler3AInfo& handler,
                                 const Mgr3AParam& param,
                                 data_2a& data_2a_t) const {
    data_2a_t.stt_isp_info = handler.stt_info->stt_isp_info;
    data_2a_t.ae_isp_info.isp_data = handler.ae_info->ae_output_isp_info;
    data_2a_t.ae_isp_info.exp_table = handler.ae_info->ae_exp_table;
    data_2a_t.ae_isp_info.calc_table = handler.ae_info->ae_calc_table;
    data_2a_t.ae_isp_info.pipe_info = handler.ae_info->pipe_info;
    data_2a_t.awb_isp_info = handler.awb_info->awb_isp_info;
    data_2a_t.lsc_isp_info = handler.lsc_info->lsc_isp_info;
    data_2a_t.ai3a_isp_info = handler.ai3a_info->ai3a_isp_info;
    data_2a_t.ltm_isp_info = handler.tone_info->ltm_isp_info;
    data_2a_t.me_tcy_isp_info = handler.tone_info->me_tcy_isp_info;
    data_2a_t.ir_isp_info = handler.ir_info->ir_isp_info;
    data_2a_t.mapping_info = param.db_key;
}

// get working buffer size for MW
int32_t Hal3AImp::getStatBufferSize() {
  int32_t stat_size = SttMgrAdapt::GetStatSize();
  HAL_LLSD1("getStatBufferSize: %d", stat_size);
  return stat_size;
}

// Calculate offline AWB
int32_t Hal3AImp::OfflineAWB(const mtk_hal3a_offlineAWB_input& in,
                             mtk_hal3a_offlineAWB_output& out,
                             const mtk_awb_gain& offlineAWB_gain,
                             uint8_t* perframeAWB_info,
                             AWB_DEBUG_INFO_T* exif_info,
                             AWB_DEBUG_DATA_T* exif_data,
                             const mtk_3a_param &offlineAWB_3a_param,
                             NSCam::TuningUtils::NddData ndd_data) {
  offline_stat_info offlineStat_input = {};
  offline_awb_in_t offline_awb_input = {};
  offline_awb_out_t offline_awb_output = {};
  // perframeAWB_info
  auto perframe_result_ptr =
    reinterpret_cast<mtk_hal3a_awb_info*>(perframeAWB_info);
  if (perframe_result_ptr) {
    offline_awb_input.p_offline_info =
      reinterpret_cast<offline_awb_info_t*>(perframe_result_ptr->offline_wb);
  } else {
    HAL_LLSE1("OfflineAWB perframe_result_ptr is null");
  }
  // Prepare offline stat input
  // offline_stat_info
  offlineStat_input.sensor_idx = m_sensor_index;
  offlineStat_input.xsize = in.image_input->getImgSize().w;
  offlineStat_input.ysize = in.image_input->getImgSize().h;
  offlineStat_input.bytes_pixel = in.image_input->getImgBitsPerPixel()/8;
  NSCam::EImageFormat fmt =
      static_cast<NSCam::EImageFormat>(in.image_input->getImgFormat());
  offlineStat_input.bits_depth = std::atoi(IMAGE_FORMAT_TO_BITS(fmt));
  offlineStat_input.bayer_order = in.image_input->getColorArrangement();
  offlineStat_input.packed =
      !NSCam::isHalUnpackRawFormat(fmt);
  offlineStat_input.stride_size = in.image_input->getBufStridesInBytes(0);
  offlineStat_input.image =
    reinterpret_cast<MUINT8*>(in.image_input->getBufVA(0));
  offlineStat_input.format = RAW_FMT_LSB;
  // statistics buffer
  offlineStat_input.stat = in.stat;
  offlineStat_input.stat_size = in.stat_size;
  // awb_isp_info_t.current_awbgain in input hal metadata
  offlineStat_input.current_awbgain_r = offlineAWB_gain.r_x512;
  offlineStat_input.current_awbgain_g = offlineAWB_gain.g_x512;
  offlineStat_input.current_awbgain_b = offlineAWB_gain.b_x512;
  // ndd data in input hal metadata
  offlineStat_input.ndd_data = ndd_data;
  // AA Config in input hal metadata
  if (offline_awb_input.p_offline_info) {
    offlineStat_input.aa_csr = reinterpret_cast<void*>(
      reinterpret_cast<int8_t*>(offline_awb_input.p_offline_info->data) +
      offline_awb_input.p_offline_info->stt_cfg_offset);
  } else {
    HAL_LLSE1("offline_awb_input.p_offline_info is null");
  }

  HAL_LLSD1("offlineStat_input: sensor_idx:%d, raw_width:%d, "
            "raw_height:%d, bytes_per_pixel:%d, bit_depth:%d, bayer_order:%d, "
            "packed:%d, stride_size:%d, stat_size:%d, "
            "current_awbgain(%d/%d/%d), ndd_data.feature(%d)",
            offlineStat_input.sensor_idx,
            offlineStat_input.xsize, offlineStat_input.ysize,
            offlineStat_input.bytes_pixel, offlineStat_input.bits_depth,
            offlineStat_input.bayer_order, offlineStat_input.packed,
            offlineStat_input.stride_size, offlineStat_input.stat_size,
            offlineStat_input.current_awbgain_r,
            offlineStat_input.current_awbgain_g,
            offlineStat_input.current_awbgain_b,
            offlineStat_input.ndd_data.feature);
  SttMgrAdapt::OfflineStat(&offlineStat_input);

  // Prepare offline AWB input
  // statistics buffer
  offline_awb_input.stat = in.stat;
  offline_awb_input.stat_size = in.stat_size;
  // BSS AWB EXIF
  offline_awb_input.p_dbg_info = exif_info;
  offline_awb_input.p_dbg_data = exif_data;
  // DB key
  CAM_IDX_QRY_COMB_ISP7 offlineAWB_db_key;
  UpdateDBKey(offlineAWB_3a_param, offlineAWB_db_key);
  offline_awb_input.db_key.eAction = offlineAWB_db_key.eAction;
  offline_awb_input.db_key.eProject = offlineAWB_db_key.eProject;
  offline_awb_input.db_key.eSensorMode = offlineAWB_db_key.eSensorMode;
  offline_awb_input.db_key.eCustom = offlineAWB_db_key.eCustom;
  offline_awb_input.db_key.eApp = offlineAWB_db_key.eApp;
  offline_awb_input.db_key.eCameraModule = offlineAWB_db_key.eCameraModule;
  offline_awb_input.db_key.eSensorFeature = offlineAWB_db_key.eSensorFeature;
  offline_awb_input.db_key.eCustomFeature = offlineAWB_db_key.eCustomFeature;
  offline_awb_input.db_key.eCustomFeature2 =  offlineAWB_db_key.eCustomFeature2;
  offline_awb_input.db_key.eFeature = offlineAWB_db_key.eFeature;
  // DB path
  offline_awb_input.db_path = IspTuningCustom::GET_CAMERA_DB_PATH();

  AwbMgrAdapt::OfflineAWB(offline_awb_input,
                          &offline_awb_output);
  // Prepare output
  out.bss_awbgain_r = offline_awb_output.bss_awbgain.i4R;
  out.bss_awbgain_g = offline_awb_output.bss_awbgain.i4G;
  out.bss_awbgain_b = offline_awb_output.bss_awbgain.i4B;
  if (sizeof(out.bss_debug_info) ==
      sizeof(offline_awb_output.bss_debug_info)) {
    if (!memcpy(&(out.bss_debug_info), &(offline_awb_output.bss_debug_info),
           sizeof(offline_awb_output.bss_debug_info)))
      HAL_LLSE1("memcpy error");
  } else {
    HAL_LLSE1("OfflineAWB Debug Info Size Mismatch: real(%lu)/expected(%lu)",
               sizeof(offline_awb_output.bss_debug_info),
               sizeof(out.bss_debug_info));
  }
  std::string out_debug_info;
  for (int i = 0; i < 39; ++i) {
    out_debug_info += std::to_string(out.bss_debug_info[i]);
    out_debug_info += '/';
  }
  HAL_LLSD1("offlineAWB_input: stat_size:%d, "
            "offlineAWB_output: bss_awbgain(%d/%d/%d), bss_debug_info(%s)",
            in.stat_size, out.bss_awbgain_r, out.bss_awbgain_g,
            out.bss_awbgain_b, out_debug_info.c_str());
  return 0;
}

void Hal3AImp::AfAssistMgrAdaptGetInfo(const mtk_result_event& mgr_event) {
  AfAssistMgrAdapt::GetInfo(m_3a_param, mgr_event, &(m_3a_output->afasst));
  m_stt_buf_mgr.AddDoneSttToDoneList(m_3a_output);
}
/******************************************************************************
 *  Private Class
 ******************************************************************************/
void Hal3AImp::ScenarioHQC::ModifyP1SttInfoByPrecise2AInfo(
    const uint64_t hqc_p1_id, const uint64_t hqc_p2_id,
    const std::shared_ptr<Mgr3AOutput>& mgr_output,
    data_2a& p1_data_2a) {
  ae_output_ctrl::Value ae_out = {};
  if (mgr_output->ae.Read(hqc_p2_id, ae_out) != 0) {
      CAM_ULOGM_ASSERT(false,
      "[%s] hqc_p1_id(#%#lx/#%d), Fail to get ae_out of hqc_p2_id(#%#lx/#%d)!",
      __FUNCTION__, hqc_p1_id, (int32_t)hqc_p1_id, hqc_p2_id,
      (int32_t)hqc_p2_id);
  }
  const ae_output_ctrl::type* ae_info =
      reinterpret_cast<const ae_output_ctrl::type*>(ae_out.sp_vec->data());
  p1_data_2a.ae_isp_info.isp_data = ae_info->ae_output_isp_info;

  awb_output_ctrl::Value awb_out = {};
  awb_output_ctrl::Key awb_key = {.uniq_id = hqc_p2_id};
  if (mgr_output->awb.Read(awb_key, awb_out) != 0) {
      CAM_ULOGM_ASSERT(false,
      "[%s] hqc_p1_id(#%#lx/#%d), Fail to get awb_out of hqc_p2_id(#%#lx/#%d)!",
      __FUNCTION__, hqc_p1_id, (int32_t)hqc_p1_id, hqc_p2_id,
      (int32_t)hqc_p2_id);
  }
  const awb_output_ctrl::type* awb_info =
      reinterpret_cast<const awb_output_ctrl::type*>(awb_out.sp_vec->data());
  p1_data_2a.awb_isp_info.cct = awb_info->awb_isp_info.cct;
  p1_data_2a.awb_isp_info.awbgain_nopref =
    awb_info->awb_isp_info.awbgain_nopref;
  p1_data_2a.awb_isp_info.current_awbgain =
    awb_info->awb_isp_info.current_awbgain;
  p1_data_2a.awb_isp_info.fluorescent_index =
    awb_info->awb_isp_info.fluorescent_index;
  p1_data_2a.awb_isp_info.rpg = awb_info->awb_isp_info.rpg;
  p1_data_2a.awb_isp_info.pgn = awb_info->awb_isp_info.pgn;
  if (!memcpy(p1_data_2a.awb_isp_info.debug_info,
         awb_info->awb_isp_info.debug_info,
         sizeof(awb_info->awb_isp_info.debug_info)))
    HAL_LLSE1("memcpy error");

  ai3a_output_ctrl::Value ai3a_out = {};
  ai3a_output_ctrl::Key ai3a_key = {.uniq_id = hqc_p2_id};
  if (mgr_output->ai3a.Read(ai3a_key, ai3a_out) != 0) {
    CAM_ULOGM_ASSERT(false,
    "[%s] hqc_p1_id(#%#lx/#%d), Fail to get ai3a_out of hqc_p2_id(#%#lx/#%d)!",
    __FUNCTION__, hqc_p1_id, (int32_t)hqc_p1_id, hqc_p2_id,
    (int32_t)hqc_p2_id);
  }
  const ai3a_output_ctrl::type* ai3a_info =
      reinterpret_cast<const ai3a_output_ctrl::type*>
      (ai3a_out.sp_vec->data());
  p1_data_2a.ai3a_isp_info = ai3a_info->ai3a_isp_info;

  lsc_output_ctrl::Value lsc_out = {};
  lsc_output_ctrl::Key lsc_key = {.uniq_id = hqc_p2_id};
  if (mgr_output->lsc.Read(lsc_key, lsc_out) != 0) {
      CAM_ULOGM_ASSERT(false,
      "[%s] hqc_p1_id(#%#lx/#%d), Fail to get lsc_out of hqc_p2_id(#%#lx/#%d)!",
      __FUNCTION__, hqc_p1_id, (int32_t)hqc_p1_id, hqc_p2_id,
      (int32_t)hqc_p2_id);
  }
  const lsc_output_ctrl::type* lsc_info =
      reinterpret_cast<const lsc_output_ctrl::type*>(lsc_out.sp_vec->data());
  p1_data_2a.lsc_isp_info.sl2_info = lsc_info->lsc_isp_info.sl2_info;
  p1_data_2a.lsc_isp_info.tsfs_gain = lsc_info->lsc_isp_info.tsfs_gain;
  p1_data_2a.lsc_isp_info.u4AvgY = lsc_info->lsc_isp_info.u4AvgY;
  p1_data_2a.lsc_isp_info.u4LuxValue_x10000 =
      lsc_info->lsc_isp_info.u4LuxValue_x10000;
  if (!memcpy(p1_data_2a.lsc_isp_info.resultGainTable,
         lsc_info->lsc_isp_info.resultGainTable,
         sizeof(lsc_info->lsc_isp_info.resultGainTable)))
    HAL_LLSE1("memcpy error");

  ir_output_ctrl::Value ir_out = {};
  if (mgr_output->ir.Read(hqc_p2_id, ir_out) != 0) {
      CAM_ULOGM_ASSERT(false,
      "[%s] hqc_p1_id(#%#lx/#%d), Fail to get ir_out of hqc_p2_id(#%#lx/#%d)!",
      __FUNCTION__, hqc_p1_id, (int32_t)hqc_p1_id, hqc_p2_id,
      (int32_t)hqc_p2_id);
  }
  const ir_output_ctrl::type* ir_info =
      reinterpret_cast<const ir_output_ctrl::type*>(ir_out.sp_vec->data());
  p1_data_2a.ir_isp_info = ir_info->ir_isp_info;

  tone_output_ctrl::Value tone_out = {};
  tone_output_ctrl::Key tone_key = {.uniq_id = hqc_p2_id};
  if (mgr_output->tone.Read(tone_key, tone_out) != 0) {
    CAM_ULOGM_ASSERT(false,
    "[%s] hqc_p1_id(#%#lx/#%d), Fail to get tone_out of hqc_p2_id(#%#lx/#%d)!",
    __FUNCTION__, hqc_p1_id, (int32_t)hqc_p1_id, hqc_p2_id,
    (int32_t)hqc_p2_id);
  }
  const tone_output_ctrl::type* tone_info =
      reinterpret_cast<const tone_output_ctrl::type*>
      (tone_out.sp_vec->data());
  p1_data_2a.ltm_isp_info = tone_info->ltm_isp_info;
  p1_data_2a.me_tcy_isp_info = tone_info->me_tcy_isp_info;

  ae_output_isp_info_t& ae = p1_data_2a.ae_isp_info.isp_data;
  HAL_LLSI1("ReqP1(#%#lx/%d):P2(#%#lx/%d), "
      "AE: lv(%d), AWB: PGN(R:%d/G:%d/B:%d) LSC: TSFS_GAIN(%d)",
      hqc_p1_id, (int32_t)hqc_p1_id, hqc_p2_id, (int32_t)hqc_p2_id,
      ae.i4RealLightValue_x10,
      p1_data_2a.awb_isp_info.pgn.i4R,
      p1_data_2a.awb_isp_info.pgn.i4G,
      p1_data_2a.awb_isp_info.pgn.i4B,
      p1_data_2a.lsc_isp_info.tsfs_gain);
}

Hal3AImp::SttBufMgr::SttBufMgr(const uint32_t sensor_idx)
  : m_sensor_index(sensor_idx) {
  m_debug =
    NSCam::Utils::Properties::property_get_int32("vendor.hal3a.sttbufmgr.debug",
                                                 0);
  for (uint8_t i = 0; i < STT_BUF_DEPTH; i++)
    m_stt_done_list[i] = 0xffffffffffffffff;
}

void Hal3AImp::SttBufMgr::RegisterStt(uint64_t stt_num) {
  std::lock_guard<std::mutex> autoLock(m_stt_list_lock);
  if (stt_num != 0xffffffffffffffff &&
      std::find_if(m_stt_list.begin(), m_stt_list.end(), sttEqual(stt_num)) ==
      m_stt_list.end()) {
    // check if stt_num also not in m_stt_done_list
    bool is_exist = false;
    for (uint8_t i = 0; i < STT_BUF_DEPTH; i++) {
      if (stt_num == m_stt_done_list[i]) {
        is_exist = true;
        break;
      }
    }
    if (!is_exist) {
      m_stt_list.push_back({stt_num, 0});
      HAL_LLSD2_IF(m_debug, "SttBufMgr: add #%#lx into m_stt_list", stt_num);
    }
  }
}

void Hal3AImp::SttBufMgr::AddDoneSttToDoneList(
  const std::shared_ptr<Mgr3AOutput>& mgr_output) {
  std::lock_guard<std::mutex> autoLock(m_stt_list_lock);
  uint64_t id = 0;
  af_assist_output_ctrl::Value afasst_out = {};
  // get done stt from AfAssis output control queue
  if (mgr_output->afasst.ReadLast(id, afasst_out) == 0) {
    const af_assist_output_ctrl::type* afasst_info =
        reinterpret_cast<const af_assist_output_ctrl::type*>(
        afasst_out.sp_vec->data());
    uint8_t stt_done_num = (afasst_info->stt_done_num < STT_BUF_DEPTH) ?
                           afasst_info->stt_done_num : STT_BUF_DEPTH;
    for (uint8_t i = 0; i < stt_done_num; i++) {
      uint64_t stt_num = afasst_info->stt_done_list[i];
      if (std::find_if(m_stt_list.begin(), m_stt_list.end(), sttEqual(stt_num))
          != m_stt_list.end()) {
        // add stt_num into m_stt_done_list if it's in m_stt_list
        for (uint8_t j = 0; j < STT_BUF_DEPTH; j++) {
          if (m_stt_done_list[j] == 0xffffffffffffffff) {
            m_stt_done_list[j] = stt_num;
            HAL_LLSD2_IF(m_debug, "SttBufMgr: add #%#lx into m_stt_done_list",
                         stt_num);
            break;
          }
        }
        // remove stt_num from m_stt_list
        m_stt_list.remove_if(sttEqual(stt_num));
      }
    }
  } else {
    HAL_LLSW1("Get AfAssist output fail!");
  }
  if (m_debug)
    PrintAllList();
}

void Hal3AImp::SttBufMgr::GetSttDoneList(mtk_3a_key_result& result) {
  // add long-standing stt buffer into m_stt_done_list
  UpdateSttFrmCnt();
  AddLongStaySttToDoneList();

  // if must return stt and m_stt_done_list is empty, return the oldest stt
  {
    std::lock_guard<std::mutex> autoLock(m_stt_list_lock);
    if (result.must_ret_stt_buf && m_stt_done_list[0] == 0xffffffffffffffff) {
      m_stt_done_list[0] = m_stt_list.front().stt_num;
      m_stt_list.pop_front();
      HAL_LLSW0("SttBufMgr: force return stt #%#lx", m_stt_done_list[0]);
    }
  }

  // add stt buffer in m_stt_done_list into 3a key result
  std:vector<uint64_t> not_ret_list;
  {
    std::lock_guard<std::mutex> autoLock(m_stt_list_lock);
    if (m_debug)
      PrintAllList();
    for (uint8_t i = 0; i < STT_BUF_DEPTH; i++) {
      uint64_t stt_num = m_stt_done_list[i];
      if (stt_num == 0xffffffffffffffff)
        break;
      bool is_ret = false;
      for (uint8_t j = 0; j < STT_BUF_DEPTH; j++) {
        if (result.stt_done_list[j] == 0xffffffffffffffff) {
          result.stt_done_list[j] = stt_num;
          is_ret = true;
          break;
        }
      }
      if (!is_ret)
        not_ret_list.emplace_back(stt_num);
    }
  }
  if (not_ret_list.empty()) {
    ResetSttDoneList();
  } else {
    std::lock_guard<std::mutex> autoLock(m_stt_list_lock);
    for (uint8_t i = 0; i < STT_BUF_DEPTH; i++) {
      if (i < not_ret_list.size())
        m_stt_done_list[i] = not_ret_list[i];
      else
        m_stt_done_list[i] = 0xffffffffffffffff;
    }
    if (m_debug)
      PrintAllList();
  }
}

void Hal3AImp::SttBufMgr::ForceReturnAllStt() {
  std::lock_guard<std::mutex> autoLock(m_stt_list_lock);
  if (m_debug)
    PrintAllList();
  uint8_t ret_buf_cnt = 0;
  for (std::list<v1_0::mtk_3a_stt>::iterator it = m_stt_list.begin();
       it != m_stt_list.end(); it++) {
    for (uint8_t i = 0; i < STT_BUF_DEPTH; i++) {
      if (m_stt_done_list[i] == 0xffffffffffffffff) {
        m_stt_done_list[i] = it->stt_num;
        ret_buf_cnt++;
        break;
      }
    }
  }
  if (m_debug)
    PrintAllList();
  if (m_stt_list.size() > ret_buf_cnt)
    HAL_LLSE1("Not all stt buf are returned!");
  m_stt_list.clear();
}

void Hal3AImp::SttBufMgr::Reset() {
  std::lock_guard<std::mutex> autoLock(m_stt_list_lock);
  m_stt_list.clear();
  for (uint8_t i = 0; i < STT_BUF_DEPTH; i++)
    m_stt_done_list[i] = 0xffffffffffffffff;
}

void Hal3AImp::SttBufMgr::AddLongStaySttToDoneList() {
  std::lock_guard<std::mutex> autoLock(m_stt_list_lock);
  std::list<v1_0::mtk_3a_stt>::iterator it = m_stt_list.begin(), temp_it;
  while (it != m_stt_list.end()) {
    temp_it = it++;
    if (temp_it->frm_cnt >= STT_BUF_LIFETIME) {
      HAL_LLSW0("SttBufMgr: find long-standing stt #%#lx(%u)!",
                temp_it->stt_num, temp_it->frm_cnt);
      for (uint8_t j = 0; j < STT_BUF_DEPTH; j++) {
        if (m_stt_done_list[j] == 0xffffffffffffffff) {
          m_stt_done_list[j] = temp_it->stt_num;
          HAL_LLSD2_IF(m_debug, "SttBufMgr: add #%#lx(%u) into m_stt_done_list",
                       temp_it->stt_num, temp_it->frm_cnt);
          break;
        }
      }
      // remove stt_num from m_stt_list
      m_stt_list.erase(temp_it);
    }
  }
  if (m_debug)
    PrintAllList();
}

void Hal3AImp::SttBufMgr::UpdateSttFrmCnt() {
  std::lock_guard<std::mutex> autoLock(m_stt_list_lock);
  for (std::list<v1_0::mtk_3a_stt>::iterator it = m_stt_list.begin();
       it != m_stt_list.end(); it++) {
    it->frm_cnt++;
  }
}

void Hal3AImp::SttBufMgr::ResetSttDoneList() {
  std::lock_guard<std::mutex> autoLock(m_stt_list_lock);
  for (uint8_t i = 0; i < STT_BUF_DEPTH; i++) {
    m_stt_done_list[i] = 0xffffffffffffffff;
  }
}

void Hal3AImp::SttBufMgr::PrintAllList() {
  std::string stt_list_str = "";
  std::string stt_done_list_str = "";
  char buf[20] = "";
  for (std::list<v1_0::mtk_3a_stt>::iterator it = m_stt_list.begin();
       it != m_stt_list.end(); it++) {
    int32_t ret = snprintf(buf, sizeof(buf), "%#lx/", it->stt_num);
    if (ret < 0) {
      HAL_LLSW1("snprintf error(%s)", strerror(errno));
    }
    stt_list_str += std::string(buf);
  }
  for (uint8_t i = 0; i < STT_BUF_DEPTH; i++) {
    if (m_stt_done_list[i] == 0xffffffffffffffff)
    break;
    int32_t ret = snprintf(buf, sizeof(buf), "%#lx/", m_stt_done_list[i]);
    if (ret < 0) {
      HAL_LLSW1("snprintf error(%s)", strerror(errno));
    }
    stt_done_list_str += std::string(buf);
  }
  HAL_LLSD1("SttBufMgr: m_stt_list: %s m_stt_done_list: %s",
            stt_list_str.c_str(),
            stt_done_list_str.c_str());
}

int32_t Hal3AImp::PrepareCalcData(
    const v1_0::mtk_custom_calculation_data& /* custom_calc_data */) {
  HAL_LLSD1("Customize flow");
  return 0;
}

mtk_wb_remap_out Hal3AImp::GetMultiWBRemapping(mtk_wb_remap_info& remap_info,
                                   AWB_DEBUG_INFO_T* exif_info) {
  multiwb_remap_in_t in;
  in.p_dbg_info = exif_info;
  in.hdr_en = remap_info.hdr_en;
  in.sensor_idx = remap_info.sensor_idx;
  in.se_iso = remap_info.se_iso;
  in.se_shutter = remap_info.se_shutter;
  in.ne_iso = remap_info.ne_iso;
  in.ne_shutter = remap_info.ne_shutter;
  in.bit_depth = remap_info.bit_depth;
  in.bss_awbgain.i4R = remap_info.bss_awbgain_r;
  in.bss_awbgain.i4G = remap_info.bss_awbgain_g;
  in.bss_awbgain.i4B = remap_info.bss_awbgain_b;
  if (!memcpy(&(in.bss_debug_info), &(remap_info.bss_debug_info),
                            sizeof(in.bss_debug_info)))
    HAL_LLSE1("memcpy error");
  multiwb_remap_out_t out = {};
  AwbMgrAdapt::GetMultiWB_Remap_Out(&in, &out);
  mtk_wb_remap_out ret;
  if (!memcpy(&ret, &out, sizeof(ret)))
    HAL_LLSE1("memcpy error");
  return ret;
}

void Hal3AImp::getAETableLog(void* ae_exposure_table,
                             uint32_t exp_table_size,
                             char* tablelogbuffer,
                             int tablelogsize) const {
  if (ae_exposure_table != nullptr) {
    if (!memset(tablelogbuffer, 0, tablelogsize))
      HAL_LLSE1("memset error");
    char tmpString[128] = {"\0"};

    if (exp_table_size == sizeof(ae_exposure_setting_table)) {
      auto* ae_exp_table =
          reinterpret_cast<ae_exposure_setting_table*>(ae_exposure_table);

      if (snprintf(tmpString, sizeof(tmpString), "exp_cnt:%d ",
                   ae_exp_table->cnt) < 0) {
        HAL_LLSE1("snprintf error");
      }
      if (!strncat(tablelogbuffer, tmpString,
              tablelogsize - strlen(tablelogbuffer) - 1)) {
        HAL_LLSE1("strncat error");
      }
      const char* exp_mode[] = {"_vvle", "_vle", "_lle", "_le",  "_ne",
                                "_me",   "_se",  "_sse", "_vse", "_vvse"};
      for (int i = AE_EXP_MODE_VVLE_T; i < AE_EXP_MODE_MAX_T; i++) {
        if (ae_exp_table->table[i].mode <= 0)
          continue;
        if (!memset(tmpString, 0, sizeof(char) * 128))
          HAL_LLSE1("memset error");
        if (snprintf(tmpString, sizeof(tmpString),
                     "exp%s:%lu afe%s:%d isp%s:%d ", exp_mode[i],
                     ae_exp_table->table[i].exposure_ns, exp_mode[i],
                     ae_exp_table->table[i].afe_gain, exp_mode[i],
                     ae_exp_table->table[i].isp_gain) < 0) {
          HAL_LLSE1("snprintf error");
        }
        if (!strncat(tablelogbuffer, tmpString,
            tablelogsize - strlen(tablelogbuffer) - 1)) {
          HAL_LLSE1("strncat error");
        }
      }
    }
  }
}

void Hal3AImp::AeEventHandler::Init(uint32_t sensor_index, bool debug_log,
                                    Mgr3ABlackBoard* input_p_mgr_black_board) {
  m_sensor_index = sensor_index;
  m_debug_log = debug_log;
  p_mgr_black_board = input_p_mgr_black_board;
}

void Hal3AImp::AeEventHandler::SetUpEvent(const mtk_3a_param& param) {
  // AOSP AE
  // If there is a capture request, then do capture job first.
  if (param.capture_scenario != Mtk3AScenario::kNoneScenario) {
    m_cur_event.capture_scenario = param.capture_scenario;
    HAL_LLSI1("[AeEventHandler] AE cap");
    return;
  }

  bool is_ae_precap =
       (param.ae_precap_trigger == MTK_CONTROL_AE_PRECAPTURE_TRIGGER_START
                                && param.ae_mode != MTK_CONTROL_AE_MODE_OFF);
  bool is_ae_cancel =
       (param.ae_precap_trigger == MTK_CONTROL_AE_PRECAPTURE_TRIGGER_CANCEL
                                && param.ae_mode != MTK_CONTROL_AE_MODE_OFF);
  bool is_touch_af =
      (param.af_mode == MTK_CONTROL_AF_MODE_AUTO) ||
      (param.af_mode == MTK_CONTROL_AF_MODE_MACRO);
  bool is_ae_touch = (param.af_trigger == MTK_CONTROL_AF_TRIGGER_START
                      && is_touch_af);

  if (is_ae_precap) {
    HAL_LLSI1("[AeEventHandler] AE Precap");
    m_cur_event = AeEvent{.timeout_count = 30,
                          .scenario = Mtk3AScenario::kPreCapture};
  } else if (is_ae_touch) {
    HAL_LLSI1("[AeEventHandler] AE Touch");
    m_cur_event = AeEvent{.timeout_count = 30,
                          .scenario = Mtk3AScenario::kTouchAE};
  } else if (is_ae_cancel) {
    HAL_LLSI1("[AeEventHandler] AE Cancel");
    m_cur_event = AeEvent();
  } else {
    HAL_LLSD2_IF(m_debug_log, "[AeEventHandler] No action");
  }
  p_mgr_black_board->ae_scenario = m_cur_event.scenario;
}

bool Hal3AImp::AeEventHandler::DoEvent(const mtk_3a_request& request) {
  // Is there is a capture request, then do capture job first.
  if (m_cur_event.capture_scenario != Mtk3AScenario::kNoneScenario) {
    request.scenario = m_cur_event.capture_scenario;
    return true;
  }

  request.scenario = m_cur_event.scenario;
  ++m_cur_event.run_count;

  if (m_cur_event.HasTimeLimit()) {
    HAL_LLSI1("[AeEventHandler] scenario(%d) run_count(%d/%d)",
      m_cur_event.scenario, m_cur_event.run_count,
      m_cur_event.timeout_count.value());
  }
  HAL_LLSD2_IF(m_debug_log, "[AeEventHandler] scenario(%d) run_count(%d)",
      m_cur_event.scenario, m_cur_event.run_count);

  return true;
}

void Hal3AImp::AeEventHandler::TearDownEvent(mtk_3a_key_result& result) {
  // Capture task is finished. Set capture_scenario to default
  if (m_cur_event.capture_scenario != Mtk3AScenario::kNoneScenario) {
    m_cur_event.capture_scenario = Mtk3AScenario::kNoneScenario;
    return;
  }

  Mtk3AScenario old_scenario = m_cur_event.scenario;
  switch (m_cur_event.scenario) {
    case Mtk3AScenario::kPreCapture: {
      bool is_ae_stable = (result.ae_stable && !result.skip_ae_calc);
      if (is_ae_stable) {
        m_cur_event = AeEvent();
        HAL_LLSI1("[AeEventHandler] AE Precap Done");
      } else if (m_cur_event.HasTimeLimit() && m_cur_event.IsTimeout()) {
        m_cur_event = AeEvent();
        AfMgrAdapt::NotifyAFTimeout(static_cast<uint8_t>(m_sensor_index));
        HAL_LLSI1("[AeEventHandler] AE Precap Timeout");
      } else {
        HAL_LLSI1("[AeEventHandler] Wait AE Precap, ae_stable(%d) skip(%d)",
                    result.ae_stable, result.skip_ae_calc);
      }
    } break;
    case Mtk3AScenario::kTouchAE: {
      bool is_ae_stable = (result.ae_stable && !result.skip_ae_calc);
      if (is_ae_stable) {
        m_cur_event = AeEvent();
        HAL_LLSI1("[AeEventHandler] AE Touch Done");
      } else if (m_cur_event.HasTimeLimit() && m_cur_event.IsTimeout()) {
        m_cur_event = AeEvent();
        AfMgrAdapt::NotifyAFTimeout(static_cast<uint8_t>(m_sensor_index));
        HAL_LLSI1("[AeEventHandler] AE Touch Timeout");
      } else {
        HAL_LLSI1("[AeEventHandler] Wait AE Touch, ae_stable(%d) skip(%d)",
                    result.ae_stable, result.skip_ae_calc);
      }
    } break;
    default:
      HAL_LLSD2_IF(m_debug_log, "[AeEventHandler] No action(%d)",
                   m_cur_event.scenario);
      break;
  }

  // Check the end of scenario
  if (old_scenario != m_cur_event.scenario) {
    p_mgr_black_board->is_precap_ae_end =
      (old_scenario == Mtk3AScenario::kPreCapture);
    p_mgr_black_board->is_touch_ae_end =
      (old_scenario == Mtk3AScenario::kTouchAE);
  } else {
    p_mgr_black_board->is_precap_ae_end = false;
    p_mgr_black_board->is_touch_ae_end = false;
  }

  p_mgr_black_board->ae_scenario = m_cur_event.scenario;
}

void Hal3AImp::AfEventHandler::Init(uint32_t sensor_index,
               bool debug_log, Mgr3ABlackBoard* input_p_mgr_black_board) {
  m_sensor_index = sensor_index;
  m_debug_log = debug_log;
  m_cur_event = AfEvent();
  p_mgr_black_board = input_p_mgr_black_board;
}

void Hal3AImp::AfEventHandler::SetUpEvent(const mtk_3a_param& param) {
  bool is_af_trigger = param.af_trigger == MTK_CONTROL_AF_TRIGGER_START;
  bool is_af_cancel = param.af_trigger == MTK_CONTROL_AF_TRIGGER_CANCEL;
  std::lock_guard<std::mutex> lock(mLock);
  switch (param.flash_stage) {
    case 1: {  // MtkFlashStage::kPreCaptureStage
      m_af_delayed_trigger |= !!is_af_trigger;  // =1: hack af trigger to none
      if (is_af_trigger)
        HAL_LLSI1("hack af trigger to none by flash preCaptureStage");
      is_af_trigger = false;
    } break;
    case 2: {  // MtkFlashStage::kPreFlashStage
      m_af_delayed_trigger |= 2;  // =2: wait for ae stable
    } break;
    default: m_af_delayed_trigger = 0;
  }

  if (is_af_trigger) {
    HAL_LLSI1("[AfEventHandler] AF Trigger");
    m_cur_event = AfEvent{.timeout_count = 60,
                          .scenario = Mtk3AScenario::kAFTrigger};
  } else if (is_af_cancel) {
    HAL_LLSI1("[AfEventHandler] AF Cancel");
    m_cur_event = AfEvent();
  } else {
    HAL_LLSD2_IF(m_debug_log, "[AfEventHandler] No action");
  }
  p_mgr_black_board->af_scenario = m_cur_event.scenario;
}

void Hal3AImp::AfEventHandler::DoEvent(const mtk_af_request& request) {
  std::lock_guard<std::mutex> lock(mLock);
  m_cur_event.run_count++;
  request.scenario = m_cur_event.scenario;
  if (m_cur_event.HasTimeLimit()) {
    HAL_LLSI1("[AfEventHandler] scenario(%d) run_count(%d/%d)",
      m_cur_event.scenario, m_cur_event.run_count,
      m_cur_event.timeout_count.value());
  }
  HAL_LLSD2_IF(m_debug_log, "[AfEventHandler] scenario(%d) count(%d)",
      m_cur_event.scenario, m_cur_event.run_count);
}

void Hal3AImp::AfEventHandler::TimeoutHandle(const mtk_3a_param& param) {
  std::lock_guard<std::mutex> lock(mLock);
  if (m_cur_event.HasTimeLimit()) {
    if ((m_cur_event.run_count + 1) >= m_cur_event.timeout_count) {
      param.af_notify_timeout = true;
      HAL_LLSI1("[AfEventHandler] af_notify_timeout");
    }
  } else {
    HAL_LLSD2_IF(m_debug_log, "[AfEventHandler] No timeout");
  }
}

void Hal3AImp::AfEventHandler::TearDownEvent(const mtk_lens_result& result) {
  std::lock_guard<std::mutex> lock(mLock);
  switch (m_cur_event.scenario) {
    case Mtk3AScenario::kAFTrigger:
      {
        if (result.is_focus_finish) {
          m_cur_event = AfEvent();
          HAL_LLSI1("[AfEventHandler] AF Trigger Done");
        } else if (m_cur_event.HasTimeLimit() && m_cur_event.IsTimeout()) {
          m_cur_event = AfEvent();
          HAL_LLSI1("[AfEventHandler] AF Trigger Timeout");
        } else {
          HAL_LLSI1("[AfEventHandler] Wait AF Trigger, is_focus_finish(%d)",
                     result.is_focus_finish);
        }
      }
      break;
    default:
      HAL_LLSD2_IF(m_debug_log, "[AfEventHandler] No action(%d)",
          m_cur_event.scenario);
      break;
  }

  p_mgr_black_board->af_scenario = m_cur_event.scenario;
}

void Hal3AImp::AfEventHandler::checkAFTrigger() {
  std::lock_guard<std::mutex> lock(mLock);
  if (m_af_delayed_trigger == 3) {
    m_af_delayed_trigger = 0;
    m_cur_event = AfEvent{.timeout_count = 60,
                          .scenario = Mtk3AScenario::kAFTrigger};
    HAL_LLSI1("AF Delayed Trigger Start!");
  }
}
