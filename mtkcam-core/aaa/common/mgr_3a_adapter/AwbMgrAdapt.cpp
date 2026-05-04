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
#define LOG_TAG "AwbMgrAdapt"

#include "mgr_3a_adapter/AwbMgrAdapt.h"
#include <custom_awb_param_if.h>

// awb thread
#include <sys/resource.h>
#include <pthread.h>
#include <list>
#include <thread>

#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <map>
#include <algorithm>

#include "mtkcam-core/aaa/aaahal/include/IISP3ADataPool.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
// #include "mtkcam-interfaces/def/PriorityDefs.h"  // NICE_CAMERA_AWB
#include "mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h"

static bool isMainFlash(mtk::hal3a::MtkFlashType type) {
  if (type == mtk::hal3a::MtkFlashType::kMainFlash ||
      type == mtk::hal3a::MtkFlashType::kSlowSyncMainFlash ||
      type == mtk::hal3a::MtkFlashType::kAiFlashMainFlash)
    return true;
  return false;
}

int32_t AwbMgrAdapt::m_i4FlashOffMagNum = -1;  // Record mag num for flash cap
int32_t AwbMgrAdapt::aiseg_en = 0;  // AiSeg_en record by platform

static int32_t m_feature_mode;
static syncawb_mgr_awb_data m_sync_awb_data = {};
AWBSyncMgr* m_awb_sync_mgr = nullptr;
std::mutex m_sync_life_cycle_lock;
std::mutex map_lock;
std::mutex m_getresult_lock;
uint32_t m_user = 0;
static std::map<uint32_t, Awb_map_struct> Awb_map;

CAM_ULOG_DECLARE_MODULE_ID(MOD_AWB_BASIC);
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGMF("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

#define AWB_memcpy(dst, src, size)        \
  {                                       \
    void* ret = memcpy(dst, src, size);   \
    if (0 == ret) {                       \
      MY_LOGE("AWB_memcpy ERROR\n");      \
    }                                     \
  }
#define AWB_memset(ptr, value, size)      \
  {                                       \
    void* ret = memset(ptr, value, size); \
    if (0 == ret) {                       \
      MY_LOGE("AWB_memset ERROR\n");      \
    }                                     \
  }

class ThreadHelper {
 public:
  typedef std::function<void()> job_t;

  ThreadHelper() {}
  ~ThreadHelper() {}

  // priority low(0) to high(-20)
  void Start(char* p_name, int32_t priority) {
    std::lock_guard<std::mutex> lock(m_life_mutex);
    MUINT32 ret;
    if (!m_thrd_en) {
      m_want_exit = false;
      {
        std::lock_guard<std::mutex> lock(m_job_mutex);
        m_job_queue.clear();
      }
      // Create thread
      m_thrd = std::thread(&ThreadHelper::ThreadLoop, this);
      ret = pthread_setname_np(m_thrd.native_handle(), p_name);
      if (ret != 0) {
        MY_LOGE("setname_np Error(%d) msg = %s", ret, strerror(ret));
      }
      sched_param thread_param;
      int32_t policy;
      ret = pthread_getschedparam(pthread_self(), &policy, &thread_param);
      if (ret != 0) {
        MY_LOGE("getschedparam Error(%d) msg = %s", ret, strerror(ret));
      }
      thread_param.sched_priority = priority;
      ret = pthread_setschedparam(m_thrd.native_handle(), SCHED_OTHER,
        &thread_param);
      if (ret != 0) {
        MY_LOGE("setschedparam Error(%d) msg = %s", ret, strerror(ret));
      }
      thread_param.sched_priority = -10;
      ret = pthread_setschedparam(m_thrd.native_handle(), SCHED_OTHER,
        &thread_param);
      m_thrd_en = true;
      m_thrd_loop_status = true;
      MY_LOGD(
        "thrdEn:%d thrdLoopStatus:%d wantExit:%d jobQueueSize:%lu/Empty:%d\n",
        m_thrd_en, m_thrd_loop_status, m_want_exit,
        m_job_queue.size(), m_job_queue.empty());
    } else {
      MY_LOGD("AWBThread Already start");
    }
  }

  void Stop() {
    std::lock_guard<std::mutex> _lk1(m_life_mutex);
    if (m_thrd_en && m_thrd_loop_status) {
      std::lock_guard<std::mutex> _lk2(m_job_mutex);
      m_want_exit = true;
      m_job_start.notify_all();
      m_job_done.notify_all();
    }
    MY_LOGD(
      "thrdEn:%d thrdLoopStatus:%d wantExit:%d "
      "jobQueueSize:%lu/Empty:%d thrdJoinable(%d)",
      m_thrd_en, m_thrd_loop_status, m_want_exit,
      m_job_queue.size(), m_job_queue.empty(), m_thrd.joinable());
    if (m_thrd.joinable()) {
      m_thrd.join();
    }
    m_thrd_en = false;
  }

  void AddJob(job_t job) {
    std::lock_guard<std::mutex> lock(m_job_mutex);
    m_job_queue.push_back(job);
    m_job_start.notify_all();
  }

  void WaitJobDone() {
    while (true) {
      std::unique_lock<std::mutex> lock(m_job_mutex);
      // true is not waiting, false is waiting
      m_job_done.wait(lock, [&]() { return m_job_queue.empty(); });
      if (m_job_queue.empty())
        break;
      }
    }

 private:
    void* ThreadLoop() {
      struct sched_param sched_p;
      if (::sched_getparam(0, &sched_p) < 0)
        MY_LOGE("[%s:%d] sched_getparam FAILED: %s",
                  __FUNCTION__, __LINE__, strerror(errno));

      // set policy/priority
      int policy = SCHED_OTHER;
      int priority = -10;
      // set
      sched_p.sched_priority = 0;  // Note: priority must init as 0,
                                   // or won't work
      if (::sched_setscheduler(0, policy, &sched_p) < 0)
        MY_LOGE("[%s:%d] sched_setscheduler FAILED: %s",
                  __FUNCTION__, __LINE__, strerror(errno));
      if (::setpriority(PRIO_PROCESS, 0, priority) < 0)
        MY_LOGE("[%s:%d] setpriority FAILED: %s",
                  __FUNCTION__, __LINE__, strerror(errno));

      mtkcam_perfctrl_set_affinity();
      while (true) {
        // if job not exist, wait for job

        std::unique_lock<std::mutex> lock(m_job_mutex);
        // true is not waiting, false is waiting
        m_job_start.wait(lock,
          [&]() { return (m_want_exit || !m_job_queue.empty()); });

        // check thread stop
        if (m_want_exit)
          break;
        // Do job

        if (!m_job_queue.empty()) {
          auto job = m_job_queue.front();
          m_job_queue.pop_front();
          job();
        }
        m_job_done.notify_all();
      }

      m_thrd_loop_status = false;
      MY_LOGD(
          "thrdEn:%d thrdLoopStatus:%d wantExit:%d "
          "jobQueueSize:%lu/Empty:%d thrdJoinable(%d)",
          m_thrd_en, m_thrd_loop_status, m_want_exit,
          m_job_queue.size(), m_job_queue.empty(), m_thrd.joinable());
      return NULL;
    }

 private:
    std::thread m_thrd;
    std::condition_variable m_job_start;
    std::condition_variable m_job_done;
    std::mutex m_life_mutex;
    std::mutex m_job_mutex;
    std::list<job_t> m_job_queue;
    bool m_thrd_en = false;
    bool m_want_exit = false;
    bool m_thrd_loop_status = false;

    ThreadHelper(const ThreadHelper&);
    ThreadHelper& operator=(const ThreadHelper&);
};
static ThreadHelper awb_thrd[SENSOR_IDX_MAX];
static ThreadHelper aiawb_thrd[SENSOR_IDX_MAX];

bool is_mono = false;
bool is_wait_awb_thrd = false;
bool check_capture_end = false;
int32_t AwbMgrAdapt::GetStaticInfo(const uint32_t idx,
                                   awb_static_info& static_info) {
  MY_LOGD("getStaticInfo");
  return 0;
}

int32_t AwbMgrAdapt::Init(const mtk_3a_init& init,
                          const Mgr3AParam& mgr_param,
                          AwbInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& init_out = info_out->awb_init;
  MY_LOGD("init");

  init_out.sensor_idx = idx;
  init_out.sensor_dev = dev;
  init_out.is_offline = false;
  init_out.db_path = mgr_param.comm->db_path;
  {
    std::lock_guard<std::mutex> autoLock2(map_lock);
    AWB_memset(&Awb_map[idx], 0, sizeof(Awb_map_struct));
    Awb_map[idx].lock_in_sttnum = -1;
    Awb_map[idx].lock_out_sttnum = -1;
    Awb_map[idx].is_skipFlashCalc = MTRUE;
  }
  if (NULL == init_out.db_path) {
    MY_LOGE("[%s:%d] db path from mgr_param is NULL, sensor idx %d",
            __FUNCTION__, __LINE__, idx);
  }

  awb_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &init_out, sizeof(init_out)},
  };
  awb_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_Init, &group, sizeof(group), NULL, 0);

  // ++ AWB Sync
  {
    std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);
    if (m_awb_sync_mgr == nullptr)
      m_awb_sync_mgr = &(AWBSyncMgr::getInstance());
    if (m_awb_sync_mgr) {
      #ifdef STTPLATFORM_ISP7S
        m_awb_sync_mgr->create(init_out.sensor_idx);
      #else
        m_awb_sync_mgr->create();
      #endif
      m_user++;
    }
  }
  syncawb_mgr_db_path awbsync_db_path = {};
  awbsync_db_path.db_path = mgr_param.comm->db_path;
  AWBSyncMgr::getInstance().ctrl(idx, SYNC_AWB_FEATURE_SET_DB_PATH,
    reinterpret_cast<void*>(&awbsync_db_path), 0, NULL, 0);
  // ++ AWB Sync end

  auto& camcal_data_out = info_out->awb_config.camcal_data;
  auto& S2aAwb = init.cal_aa.Single2A.S2aAwb;

  camcal_data_out.gain_set_num = S2aAwb.rGainSetNum;
  camcal_data_out.gold_gain_high.i4R = S2aAwb.rGoldGainu4R;
  camcal_data_out.gold_gain_high.i4G = S2aAwb.rGoldGainu4G;
  camcal_data_out.gold_gain_high.i4B = S2aAwb.rGoldGainu4B;
  camcal_data_out.gold_gain_mid.i4R = S2aAwb.rGoldGainu4R_mid;
  camcal_data_out.gold_gain_mid.i4G = S2aAwb.rGoldGainu4G_mid;
  camcal_data_out.gold_gain_mid.i4B = S2aAwb.rGoldGainu4B_mid;
  camcal_data_out.gold_gain_low.i4R = S2aAwb.rGoldGainu4R_low;
  camcal_data_out.gold_gain_low.i4G = S2aAwb.rGoldGainu4G_low;
  camcal_data_out.gold_gain_low.i4B = S2aAwb.rGoldGainu4B_low;
  camcal_data_out.unit_gain_high.i4R = S2aAwb.rUnitGainu4R;
  camcal_data_out.unit_gain_high.i4G = S2aAwb.rUnitGainu4G;
  camcal_data_out.unit_gain_high.i4B = S2aAwb.rUnitGainu4B;
  camcal_data_out.unit_gain_mid.i4R = S2aAwb.rUnitGainu4R_mid;
  camcal_data_out.unit_gain_mid.i4G = S2aAwb.rUnitGainu4G_mid;
  camcal_data_out.unit_gain_mid.i4B = S2aAwb.rUnitGainu4B_mid;
  camcal_data_out.unit_gain_low.i4R = S2aAwb.rUnitGainu4R_low;
  camcal_data_out.unit_gain_low.i4G = S2aAwb.rUnitGainu4G_low;
  camcal_data_out.unit_gain_low.i4B = S2aAwb.rUnitGainu4B_low;


  MY_LOGD("[%d] GainSetNum(%d) golden: H(%d/%d/%d) M(%d/%d/%d) L(%d/%d/%d) "
    "unit: H(%d/%d/%d) M(%d/%d/%d) L(%d/%d/%d)", mgr_param.comm->sensor_idx,
    S2aAwb.rGainSetNum,
    S2aAwb.rGoldGainu4R, S2aAwb.rGoldGainu4G, S2aAwb.rGoldGainu4B,
    S2aAwb.rGoldGainu4R_mid, S2aAwb.rGoldGainu4G_mid, S2aAwb.rGoldGainu4B_mid,
    S2aAwb.rGoldGainu4R_low, S2aAwb.rGoldGainu4G_low, S2aAwb.rGoldGainu4B_low,
    S2aAwb.rUnitGainu4R, S2aAwb.rUnitGainu4G, S2aAwb.rUnitGainu4B,
    S2aAwb.rUnitGainu4R_mid, S2aAwb.rUnitGainu4G_mid, S2aAwb.rUnitGainu4B_mid,
    S2aAwb.rUnitGainu4R_low, S2aAwb.rUnitGainu4G_low, S2aAwb.rUnitGainu4B_low);

  {
    std::lock_guard<std::mutex> autoLock2(map_lock);
    Awb_map[idx].mock_mode = init.mock_mode;
  }
  // mock_mode = NSCam::Utils::Properties::property_get_int32
  //  ("vendor.debug.awb_mgr.mockmode.enable", 0);
  aiseg_en = NSCam::Utils::Properties::property_get_int32
    ("vendor.debug.awb.aiseg.enable", MTKCAM_AISEG_SUPPORT);
  return 0;
}

int32_t AwbMgrAdapt::LightWeightReConfig(const mtk_3a_config& config,
                        const Mgr3AParam& mgr_param,
                        AwbInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& input_out = info_out->awb_input;

  {
    std::lock_guard<std::mutex> autoLock2(map_lock);
    Awb_map[idx].is_subsample = config.is_subsample_mode;
  }
  MY_LOGD("[%d] custom sync Resume()", idx);
  awb_Unit cust_units[] = {
    {0, &idx, sizeof(idx)},
    {1, &input_out, sizeof(input_out)},
  };
  awb_Group cust_group = {sizeof(cust_units) / sizeof(*cust_units),
                          &cust_units[0]};
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_DoCustomResume, &cust_group, sizeof(cust_group), NULL, 0);

  return 0;
}

int32_t AwbMgrAdapt::PrepareConfigInfo(const mtk_3a_config& config,
                                         const Mgr3AParam& mgr_param,
                                         AwbInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& config_out = info_out->awb_config;
  auto& pre_config_out = info_out->awb_pre_config;

  // DB key
  config_out.db_sensor_id =
    mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  config_out.db_action = mgr_param.db_key.eAction;
  config_out.db_project = mgr_param.db_key.eProject;
  config_out.db_sensor_mode = mgr_param.db_key.eSensorMode;
  config_out.db_custom_00 = mgr_param.db_key.eCustom;
  config_out.db_app = mgr_param.db_key.eApp;
  config_out.db_flash = mgr_param.db_key.eFlash;
  config_out.db_camera_module = mgr_param.db_key.eCameraModule;
  config_out.db_sensor_feature = mgr_param.db_key.eSensorFeature;
  config_out.db_custom_feature = mgr_param.db_key.eCustomFeature;
  config_out.db_custom_feature2 = mgr_param.db_key.eCustomFeature2;
  config_out.db_feature = mgr_param.db_key.eFeature;
  config_out.db_yuvsize = mgr_param.db_key.eYUVSize;
  config_out.db_fps = mgr_param.db_key.eFPS;

  MY_LOGD("[DB_key] sensor_id(0x%x) action(%d) project(%d)"
   " sensor_mode(%d) custom_00(%d) app(%d) flash(%d)"
   " camera_module(%d) sensor_feature(%d) custom_feature(%d)"
   " custom_feature2(%d) feature(%d) yuvsize(%d) fps(%d)\n",
   config_out.db_sensor_id, config_out.db_action,
   config_out.db_project, config_out.db_sensor_mode,
   config_out.db_custom_00, config_out.db_app, config_out.db_flash,
   config_out.db_camera_module,
   config_out.db_sensor_feature, config_out.db_custom_feature,
   config_out.db_custom_feature2, config_out.db_feature,
   config_out.db_yuvsize, config_out.db_fps);

  awb_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &config_out, sizeof(config_out)},
    {2, &pre_config_out, sizeof(pre_config_out)},
  };
  awb_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_PrepareConfigInfo, &group, sizeof(group), NULL, 0);

  MY_LOGD("[AAO config] window num x/y(%d/%d)\n",
    pre_config_out.window_num_x, pre_config_out.window_num_y);
  {
    std::lock_guard<std::mutex> autoLock2(map_lock);
    IAwbMgr::GetInstance().AWBCtrl(idx, E_AWBCTRL_GET_MOCKMODE_STATUS,
      NULL, &Awb_map[idx].db_mock_mode);
  }

  return 0;
}

int32_t AwbMgrAdapt::Config(const mtk_3a_config& config,
                            const Mgr3AParam& mgr_param,
                            AwbInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& config_out = info_out->awb_config;

  config_out.sensor_mode = config.control_config.sensor_mode;
  {
    std::lock_guard<std::mutex> autoLock2(map_lock);
    Awb_map[idx].is_subsample = config.is_subsample_mode;
  }

  // ++ AWB Sync
  {
    std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);
    bool bRet = true;

    syncawb_mgr_init_data rAWBInitData = {};
    // rAWBInitData.cam_num = r_sync3a_config.cam_physical_numbers;
    rAWBInitData.cam_num = 3;
    rAWBInitData.is_subsample = config.is_subsample_mode;
    MY_LOGD("awbsync init +");
    m_awb_sync_mgr->init(idx, &rAWBInitData);
    MY_LOGD("awbsync init -");
    m_feature_mode = config.feature_mode;
  }
  config_out.feature_mode = config.feature_mode;
  awbsync_config_info_t awbsync_config_info;
  awbsync_config_info.db_sensor_id =
    mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  awbsync_config_info.db_action = mgr_param.db_key.eAction;
  awbsync_config_info.db_project = mgr_param.db_key.eProject;
  awbsync_config_info.db_sensor_mode = mgr_param.db_key.eSensorMode;
  awbsync_config_info.db_custom_00 = mgr_param.db_key.eCustom;
  awbsync_config_info.db_app = mgr_param.db_key.eApp;
  awbsync_config_info.db_camera_module = mgr_param.db_key.eCameraModule;
  awbsync_config_info.gain_set_num = config_out.camcal_data.gain_set_num;
  awbsync_config_info.gold_gain_high_i4R
    = config_out.camcal_data.gold_gain_high.i4R;
  awbsync_config_info.gold_gain_high_i4G
    = config_out.camcal_data.gold_gain_high.i4G;
  awbsync_config_info.gold_gain_high_i4B
    = config_out.camcal_data.gold_gain_high.i4B;
  awbsync_config_info.gold_gain_mid_i4R
    = config_out.camcal_data.gold_gain_mid.i4R;
  awbsync_config_info.gold_gain_mid_i4G
    = config_out.camcal_data.gold_gain_mid.i4G;
  awbsync_config_info.gold_gain_mid_i4B
    = config_out.camcal_data.gold_gain_mid.i4B;
  awbsync_config_info.gold_gain_low_i4R
    = config_out.camcal_data.gold_gain_low.i4R;
  awbsync_config_info.gold_gain_low_i4G
    = config_out.camcal_data.gold_gain_low.i4G;
  awbsync_config_info.gold_gain_low_i4B
    = config_out.camcal_data.gold_gain_low.i4B;
  awbsync_config_info.unit_gain_high_i4R
    = config_out.camcal_data.unit_gain_high.i4R;
  awbsync_config_info.unit_gain_high_i4G
    = config_out.camcal_data.unit_gain_high.i4G;
  awbsync_config_info.unit_gain_high_i4B
    = config_out.camcal_data.unit_gain_high.i4B;
  awbsync_config_info.unit_gain_mid_i4R
    = config_out.camcal_data.unit_gain_mid.i4R;
  awbsync_config_info.unit_gain_mid_i4G
    = config_out.camcal_data.unit_gain_mid.i4G;
  awbsync_config_info.unit_gain_mid_i4B
    = config_out.camcal_data.unit_gain_mid.i4B;
  awbsync_config_info.unit_gain_low_i4R
    = config_out.camcal_data.unit_gain_low.i4R;
  awbsync_config_info.unit_gain_low_i4G
    = config_out.camcal_data.unit_gain_low.i4G;
  awbsync_config_info.unit_gain_low_i4B
    = config_out.camcal_data.unit_gain_low.i4B;
  // ++ AWB Sync end
  config_out.aov_enable = config.aov_enable;
  config_out.ae_valid_exp = config.ae_valid_exp;
  config_out.sm_subsamples = config.control_config.subsample_count;
  config_out.ae_target_mode = config.ae_target_mode;

  // DB key
  config_out.db_sensor_id =
    mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  config_out.db_action = mgr_param.db_key.eAction;
  config_out.db_project = mgr_param.db_key.eProject;
  config_out.db_sensor_mode = mgr_param.db_key.eSensorMode;
  config_out.db_custom_00 = mgr_param.db_key.eCustom;
  config_out.db_app = mgr_param.db_key.eApp;
  config_out.db_flash = mgr_param.db_key.eFlash;
  config_out.db_camera_module = mgr_param.db_key.eCameraModule;
  config_out.db_sensor_feature = mgr_param.db_key.eSensorFeature;
  config_out.db_custom_feature = mgr_param.db_key.eCustomFeature;
  config_out.db_custom_feature2 = mgr_param.db_key.eCustomFeature2;
  config_out.db_feature = mgr_param.db_key.eFeature;
  config_out.db_yuvsize = mgr_param.db_key.eYUVSize;
  config_out.db_fps = mgr_param.db_key.eFPS;

  // for Customize
  config_out.sensor_tg_width = config.control_config.sensor_tg_width;
  config_out.sensor_tg_height = config.control_config.sensor_tg_height;
  {
    std::lock_guard<std::mutex> autoLock2(map_lock);
    awb_Unit skipFlash_units[] = {
      {0, &idx, sizeof(idx)},
      {1, &Awb_map[idx].is_skipFlashCalc,
          sizeof(Awb_map[idx].is_skipFlashCalc)},
    };
    awb_Group group =
      {sizeof(skipFlash_units) / sizeof(*skipFlash_units), &skipFlash_units[0]};
    IAwbMgr::GetInstance().SendAWBCtrl(
        AWBCtrl_GetSkipFlashCalc, &group, sizeof(group), NULL, 0);
  }

  MY_LOGD("[DB_key] sensor_id(0x%x) action(%d) project(%d) "
   "sensor_mode(%d) custom_00(%d) app(%d) flash(%d) camera_module(%d) "
   "sensor_feature(%d) custom_feature(%d) custom_feature2(%d) feature(%d) "
   "[config] is_subsample(%d) ae_target_mode(%d) ae_valid_exp(%d) "
   "tg_size(%d/%d) sm_subsamples(%d) yuvsize(%d) fps(%d) skip_flash_calc(%d)\n",
   config_out.db_sensor_id, config_out.db_action,
   config_out.db_project, config_out.db_sensor_mode,
   config_out.db_custom_00, config_out.db_app, config_out.db_flash,
   config_out.db_camera_module, config_out.db_sensor_feature,
   config_out.db_custom_feature, config_out.db_custom_feature2,
   config_out.db_feature, Awb_map[idx].is_subsample, config_out.ae_target_mode,
   config_out.ae_valid_exp, config_out.sensor_tg_width,
   config_out.sensor_tg_height, config_out.sm_subsamples,
   config_out.db_yuvsize, config_out.db_fps, Awb_map[idx].is_skipFlashCalc);

  awb_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &config_out, sizeof(config_out)},
  };
  awb_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_Config, &group, sizeof(group), NULL, 0);

  AWBSyncMgr::getInstance().config(idx, awbsync_config_info);

  return 0;
}

int32_t AwbMgrAdapt::PostConfig(const mtk_3a_param& param,
                                const Mgr3AParam& mgr_param,
                                AwbInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& input_out = info_out->awb_input;

  input_out.awb_mode = param.awb_mode;
  input_out.mwb_cct = param.mwb_cct;

  MY_LOGD("awb_mode(%d) mwb_cct(%d)", input_out.awb_mode, input_out.mwb_cct);
  awb_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &input_out, sizeof(input_out)},
  };
  awb_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_PostConfig, &group, sizeof(group), NULL, 0);


  return 0;
}

int32_t AwbMgrAdapt::Start(const mtk_3a_start& start,
                           const Mgr3AParam& mgr_param,
                           AwbInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& start_out = info_out->awb_start;
  MY_LOGD("[%d] start", idx);

  if ((Awb_map[idx].mock_mode == 1) || (Awb_map[idx].db_mock_mode == 1)) {
    return 0;
  }

  // create awb thread
  if (idx >= SENSOR_IDX_MAX) {
    MY_LOGE("Unsupport sensor Index: %d\n", idx);
    return NULL;
  }
  awb_thrd[idx].Start("AWBThread", 0);
  aiawb_thrd[idx].Start("AIAWBThread", 0);

  // AIAWB enable
  start_out.ai3a_enable = mgr_param.comm->mgr_static.ai3a_static.ai3a_enable;
  start_out.aiseg_enable = aiseg_en;

  awb_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &start_out, sizeof(start_out)},
  };
  awb_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_Start, &group, sizeof(group), NULL, 0);

  uint32_t sensor_idx = idx;
  aiawb_thrd[idx].AddJob([=]() {
    IAwbMgr::GetInstance().AWBCtrl(sensor_idx, E_AWBCTRL_AI_INIT, NULL, NULL);
  });

  return 0;
}

int32_t AwbMgrAdapt::SetParams(const mtk_3a_param& param,
                               const Mgr3AParam& mgr_param,
                               AwbInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& input_out = info_out->awb_input;
  auto& calc_out = info_out->awb_calc;
  auto& sensor_static_info = mgr_param.comm->sensor_static_info_array.at(idx);
  int32_t subsample = param.subsample_sync_info;

  if ((Awb_map[idx].mock_mode == 1) || (Awb_map[idx].db_mock_mode == 1)) {
    return 0;
  }
  mgr_param._3a_output->awb.ReLoadInfo();
  {
    std::lock_guard<std::mutex> autoLock2(map_lock);
    if ((Awb_map[idx].is_subsample == 1) && (param.subsample_sync_info == 0)) {
      if (Awb_map[idx].is_skipAWB == 0) {
        MY_LOGD("[%d] is_skipAWB(0->1)", idx);
      }
      Awb_map[idx].is_skipAWB = 1;
      return 0;
    } else {
      if (Awb_map[idx].is_skipAWB == 1) {
        MY_LOGD("[%d] is_skipAWB(1->0) is_subsample(%d) sync_info(%d)",
         idx, Awb_map[idx].is_subsample, param.subsample_sync_info);
      }
      Awb_map[idx].is_skipAWB = 0;
    }
  }

  uint64_t id = 0;
  ir_output_ctrl::Value ir_out = {};
  auto ret = mgr_param._3a_output->ir.ReadLast(id, ir_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get IR last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto ir_info = reinterpret_cast<const ir_output_info*>(ir_out.sp_vec->data());

  //
  id = 0;
  sensor_output_ctrl::Value sensor_out = {};
  ret = mgr_param._3a_output->sensor.ReadLast(id, sensor_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get sensor last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto sensor_info =
      reinterpret_cast<const sensor_output_info*>(sensor_out.sp_vec->data());

  // get color sensor info
  if (sensor_info->color_primary_facing >= 0) {
    if (sensor_info->color_info[sensor_info->color_primary_facing].enable) {
      SetColorSensorInfo(sensor_info->
          color_info[sensor_info->color_primary_facing],
          input_out.color_info[0]);
    }
  }

  if (sensor_info->color_secondary_facing >= 0) {
    if (sensor_info->color_info[sensor_info->color_secondary_facing].enable) {
      SetColorSensorInfo(sensor_info->
          color_info[sensor_info->color_secondary_facing],
          input_out.color_info[1]);
    }
  }

#if 0
  MY_LOGD("1_cs: en(%d/%d) cct/r/g/b/clear/wideband/ir_ratio/x/y/lux "
    "(%d/%d/%f/%f/%f/%f/%f/%f/%f/%f/%f)",
    sensor_info->color_info[sensor_info->color_primary_facing].enable,
    input_out.color_info[0].enable,
    input_out.color_info[0].raw.cct,
    input_out.color_info[0].raw.r,
    input_out.color_info[0].raw.g,
    input_out.color_info[0].raw.b,
    input_out.color_info[0].raw.clear,
    input_out.color_info[0].raw.wideband,
    input_out.color_info[0].raw.ir_ratio,
    input_out.color_info[0].raw.x,
    input_out.color_info[0].raw.y,
    input_out.color_info[0].raw.lux);

    MY_LOGD("2_cs: en(%d/%d) cct/r/g/b/clear/wideband/ir_ratio/x/y/lux "
    "(%d/%d/%f/%f/%f/%f/%f/%f/%f/%f/%f)",
    sensor_info->color_info[sensor_info->color_secondary_facing].enable,
    input_out.color_info[1].enable,
    input_out.color_info[1].raw.cct,
    input_out.color_info[1].raw.r,
    input_out.color_info[1].raw.g,
    input_out.color_info[1].raw.b,
    input_out.color_info[1].raw.clear,
    input_out.color_info[1].raw.wideband,
    input_out.color_info[1].raw.ir_ratio,
    input_out.color_info[1].raw.x,
    input_out.color_info[1].raw.y,
    input_out.color_info[1].raw.lux);
#endif

  calc_out.magic_num = param.request_id;
  calc_out.is_dummy_request = param.is_dummy_request;

  input_out.awb_lock = param.awb_lock;
  input_out.awb_mode = param.awb_mode;
  input_out.mwb_cct = param.mwb_cct;
  input_out.zoom_x_offset = param.prv_crop_region.left;
  input_out.zoom_y_offset = param.prv_crop_region.top;
  input_out.zoom_width =
      (param.prv_crop_region.right - param.prv_crop_region.left);
  input_out.zoom_height =
      (param.prv_crop_region.bottom - param.prv_crop_region.top);
  input_out.tg_size_w = param.fast_switch_param.tg_size.w;
  input_out.tg_size_h = param.fast_switch_param.tg_size.h;
  input_out.color_correct_mode = param.color_correct_mode;
  input_out.color_correct_gain[0] = param.color_correct_gain[0];
  input_out.color_correct_gain[1] = param.color_correct_gain[1];
  input_out.color_correct_gain[2] = param.color_correct_gain[2];
  input_out.color_correct_gain[3] = param.color_correct_gain[3];
  input_out.tonemap_mode = param.tonemap_mode;
  if (Awb_map[idx].is_subsample == 1) {
    input_out.max_fps = param.ae_max_fps / 2;
  } else {
    input_out.max_fps = param.ae_max_fps;
  }
  input_out.ae_target_mode = param.ae_target_mode;
  input_out.ae_valid_exp = param.ae_valid_exp;

  if (param.ae_exp_level.size() > 0) {
    if (param.ae_exp_level[0] == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL) {
      input_out.exp_mode = EXP_MODE_NE;
      MY_LOGD("exp mode NE: req_id(%lu)", param.request_id);
    } else if ((param.ae_exp_level[0] ==
                MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT) ||
               (param.ae_exp_level[0] ==
                MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT_SHORT)) {
      input_out.exp_mode = EXP_MODE_SE;
      MY_LOGD("exp mode SE: req_id(%lu)", param.request_id);
    } else {
      input_out.exp_mode = EXP_MODE_NUM;
      MY_LOGD("exp mode mismatch: ae_exp_level(%d) req_id(%lu)",
        param.ae_exp_level[0], param.request_id);
    }
  }

  int32_t ir_isp_mode = ir_info->ir_isp_info.isp_mode;  // 0:color, 1:mono

  input_out.is_mono =
      (sensor_static_info.info.rawFmtType == NSCam::SENSOR_RAW_MONO ?
        true : false) || ir_isp_mode;

  // get FDinfo
  input_out.fd_enable = param.is_fd_enable;
  input_out.fd_ready = param.is_fd_ready;
  MtkCameraFaceMetadata faces_t = param.faces;
  input_out.faces = reinterpret_cast<void*>(&faces_t);

  // get TNC info
  mtk::hal3a::IISP3ADataPool* pool =
      mtk::hal3a::IISP3ADataPool::GetInstance(idx);
  mtk::hal3a::data_isp data_isp_t = {};
  if (pool) {
    pool->getLastData(&data_isp_t);
  } else {
    MY_LOGE("GetISP3ADataPool is null");
  }
  pool = nullptr;
  input_out.tnc_gtm_curve_domain = data_isp_t.tnc_gtm_curve_domain;
  for (int32_t i = 0; i < TNC_GTM_SIZE; i++) {
    input_out.tnc_gtm_lftc_y[i] = data_isp_t.tnc_gtm_lftc_y[i];
  }

  // Customize, from awb vendor tag
  input_out.speed_ctrl =
      (mtk_camera_metadata_enum_awb_speed_t)param.awb_convergence_speed;
  input_out.warmstart_enable = param.awb_warmstart_enable;

  // ++ AWB Sync
  input_out.sync2a_mode = param.sync2a_mode;
  input_out.zoom_ratio = param.zoom_ratio;
  input_out.i4IsLowFps = (MTK_MULTICAM_LOW_FPS_ON == param.low_fps ||
    MTK_MULTICAM_LOW_FPS_TRANSISTION_HIGH_TO_LOW  == param.low_fps)
    ? (1) : (0);  // lowfps on and hightolow

  {
    std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);
    m_sync_awb_data.master_idx = param.master_idx;
    if (param.awb_master_idx == -1) {
      m_sync_awb_data.awb_master_idx = param.master_idx;
      input_out.awb_master_idx = param.master_idx;
      input_out.master_idx = param.master_idx;
    } else {
      m_sync_awb_data.awb_master_idx = param.awb_master_idx;
      input_out.awb_master_idx = param.awb_master_idx;
      input_out.master_idx = param.awb_master_idx;
    }
    m_sync_awb_data.sync_mode = param.sync2a_mode;
    m_sync_awb_data.fov_align_result = param.r_sync3a_control_info.fov_result;
    m_sync_awb_data.off_sync_hint = param.r_sync3a_control_info.sync3a_scenario;
    m_sync_awb_data.low_fps_hint =
      (MTK_MULTICAM_LOW_FPS_ON == param.r_sync3a_control_info.low_fps ||
      MTK_MULTICAM_LOW_FPS_TRANSISTION_HIGH_TO_LOW  ==
      param.r_sync3a_control_info.low_fps) ? (1) : (0);
    m_sync_awb_data.v_slave_idx.clear();
    for (uint32_t i = 0; i < param.r_sync3a_control_info.v_slave_idx.size();
      i++) {
      uint32_t local_sensor_idx = param.r_sync3a_control_info.v_slave_idx[i];
      if (local_sensor_idx == param.awb_master_idx) {
        m_sync_awb_data.v_slave_idx.push_back(param.master_idx);
      } else {
        m_sync_awb_data.v_slave_idx.push_back(local_sensor_idx);
      }
    }
    // get CCM info
    pool = mtk::hal3a::IISP3ADataPool::GetInstance(idx);
    data_isp_t = {};
    if (pool) {
      pool->getLastData(&data_isp_t);
    } else {
      MY_LOGE("GetISP3ADataPool is null");
    }
    pool = nullptr;
    for (int32_t i = 0; i < 9; i++) {
      m_sync_awb_data.camera_data[idx].ccm[i] = data_isp_t.ccm[i];
    }
    switch (m_feature_mode) {
      case mtk::hal3a::kMULTI_CAM_FEATURE_MODE_VSDOF:
        m_sync_awb_data.feature_type = DUAL_CAM_FEATURE_VSDOF;
        break;
      case mtk::hal3a::kMULTI_CAM_FEATURE_MODE_DENOISE:
        m_sync_awb_data.feature_type = DUAL_CAM_FEATURE_BAYER_MONO;
        break;
      case mtk::hal3a::kMULTI_CAM_FEATURE_MODE_ZOOM:
        m_sync_awb_data.feature_type = DUAL_CAM_FEATURE_WIDE_TELE;
        break;
    }
  }

  awbsync_config_info_t awbsync_config_info = {};
  awbsync_config_info.db_sensor_id =
    mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  awbsync_config_info.db_action = mgr_param.db_key.eAction;
  awbsync_config_info.db_project = mgr_param.db_key.eProject;
  awbsync_config_info.db_sensor_mode = mgr_param.db_key.eSensorMode;
  awbsync_config_info.db_custom_00 = mgr_param.db_key.eCustom;
  awbsync_config_info.db_app = mgr_param.db_key.eApp;
  AWBSyncMgr::getInstance().config(idx, awbsync_config_info);
  // ++ AWB Sync end

  // DB key
  input_out.db_sensor_id =
    mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  input_out.db_action = mgr_param.db_key.eAction;
  input_out.db_project = mgr_param.db_key.eProject;
  input_out.db_sensor_mode = mgr_param.db_key.eSensorMode;
  input_out.db_custom_00 = mgr_param.db_key.eCustom;
  input_out.db_app = mgr_param.db_key.eApp;
  input_out.db_flash = mgr_param.db_key.eFlash;
  input_out.db_camera_module = mgr_param.db_key.eCameraModule;
  input_out.db_sensor_feature = mgr_param.db_key.eSensorFeature;
  input_out.db_custom_feature = mgr_param.db_key.eCustomFeature;
  input_out.db_custom_feature2 = mgr_param.db_key.eCustomFeature2;
  input_out.db_feature = mgr_param.db_key.eFeature;
  input_out.db_yuvsize = mgr_param.db_key.eYUVSize;
  input_out.db_fps = mgr_param.db_key.eFPS;

  // flash calibration
  // int32_t setdefaultpregain = 0;
  // setdefaultpregain = NSCam::Utils::Properties::property_get_int32
  //  ("vendor.debug.awb_mgr.setdefault.enable", 0);
  input_out.set_default_pregain = param.awb_default_pregain1;

  // seamless remosaic capture2preview
  calc_out.is_seamless_cap = param.is_seamless_cap;

  // need to wait awb thread done or not
  if ((input_out.awb_mode == MTK_CONTROL_AWB_MODE_OFF) ||
      (input_out.awb_mode == MTK_CONTROL_AWB_MODE_AUTO) ||
      (input_out.is_mono == is_mono)) {
    is_wait_awb_thrd = false;
  } else {
    MY_LOGD("wait awbthrd: awb_mode(%d) mono %d->%d", input_out.awb_mode,
     is_mono, input_out.is_mono);

    is_mono = input_out.is_mono;
    is_wait_awb_thrd = true;
  }

  awb_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &input_out, sizeof(input_out)},
  };
  awb_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_SetParam, &group, sizeof(group), NULL, 0);

  // custom param for custom flow
  Cust_AWB_Flow_Input_Param_T paramForCustAWB;
  AWB_memset(&paramForCustAWB, 0, sizeof(Cust_AWB_Flow_Input_Param_T));
  // prepare custom param
  {
    paramForCustAWB.test_input = 123;
  }
  awb_Unit cust_units[] = {
    {0, &idx, sizeof(idx)},
    {1, &paramForCustAWB, sizeof(paramForCustAWB)},
  };
  awb_Group cust_group = {sizeof(cust_units) / sizeof(*cust_units),
                          &cust_units[0]};
  AAA_TRACE_D("AWBCtrl_SetCustomParam");
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_SetCustomParam, &cust_group, sizeof(cust_group), NULL, 0);
  AAA_TRACE_END_D;
  return 0;
}

int32_t AwbMgrAdapt::Calculate(const mtk_3a_request& request,
                               const Mgr3AParam& mgr_param,
                               AwbInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& comm = mgr_param.comm;
  auto& input_out = info_out->awb_input;
  auto& calc_out = info_out->awb_calc;

  {
    std::lock_guard<std::mutex> autoLock2(map_lock);
    if ((Awb_map[idx].mock_mode == 1) || (Awb_map[idx].db_mock_mode == 1)) {
      MY_LOGD("[%d][skip] mock(%d/%d)", idx,
              Awb_map[idx].mock_mode, Awb_map[idx].db_mock_mode);
      return 0;
    }

    // ignore stt when AWBLock for AIFA
    if ((-1 == Awb_map[idx].lock_in_sttnum) && (input_out.awb_lock)) {
      Awb_map[idx].lock_in_sttnum = request.buf_info.request_id;
    } else if ((-1 != Awb_map[idx].lock_in_sttnum) &&
               (-1 == Awb_map[idx].lock_out_sttnum) &&
               (!input_out.awb_lock)) {
      Awb_map[idx].lock_out_sttnum = request.buf_info.request_id;
    }
  }

  {
    std::lock_guard<std::mutex> autoLock2(map_lock);
    // Record flash off effective frame magic number
    if ((request.scenario == mtk::hal3a::kPreview) &&
        (Awb_map[idx].is_skipFlashCalc)) {
      if ((isMainFlash(request.previous_flash_type) ||
        (request.previous_flash_type == mtk::hal3a::MtkFlashType::kPreFlash)) &&
        (request.flash_status == mtk::hal3a::MtkFlashStatus::kChangeToOff)) {
        m_i4FlashOffMagNum = calc_out.magic_num;
        MY_LOGD("[%d][skip] MagicNum(%d) Flash status change to off",
          idx, calc_out.magic_num);
        Awb_map[idx].is_skipAWB = 1;
      } else if ((request.flash_status ==
                  mtk::hal3a::MtkFlashStatus::kStillOn) &&
                 (request.flash_type !=
                  mtk::hal3a::MtkFlashType::kTorchFlash)) {
        MY_LOGD("[%d][skip] MagicNum(%d) Flash still on",
                 idx, calc_out.magic_num);
        Awb_map[idx].is_skipAWB = 1;
      }
    }

    // skip AWB when remosaic capture
    if ((mgr_param.db_key.eFeature == EFeature_Capture_remosaic) ||
        (mgr_param.db_key.eFeature == EFeature_Capture_remosaic_mfnr) ||
        (mgr_param.db_key.eFeature == EFeature_Capture_remosaic_single_nr) ||
        (mgr_param.db_key.eFeature ==
         EFeature_Capture_remosaic_mfnr_single_nr)) {
      Awb_map[idx].is_skipAWB = 1;
      check_capture_end = true;
      MY_LOGD("[%d][remosaic] skipAWB(%d): eFeature(%d) scenario(%d)",
              idx, Awb_map[idx].is_skipAWB,
              mgr_param.db_key.eFeature, request.scenario);
    } else if (check_capture_end == true) {
      Awb_map[idx].is_skipAWB =
        (request.scenario == mtk::hal3a::kCaptureP2) ? 1 : 0;
      check_capture_end = false;
      MY_LOGD("[%d][check_capture_end] skipAWB(%d): eFeature(%d) scenario(%d)",
              idx, Awb_map[idx].is_skipAWB,
              mgr_param.db_key.eFeature, request.scenario);
    }
  }

  // backup & restore for flash awb
  if (((request.flash_type == mtk::hal3a::MtkFlashType::kPreFlash) ||
       (isMainFlash(request.flash_type) &&
        request.scenario == mtk::hal3a::kCaptureP1)) &&
      (request.flash_status == mtk::hal3a::MtkFlashStatus::kChangeToOn)) {
      IAwbMgr::GetInstance().AWBCtrl(idx, E_AWBCTRL_BACKUP, NULL, NULL);
      calc_out.flash_oneshot = 1;  // do oneshot
      // is_skipAWB = 1;
  } else if ((request.scenario == mtk::hal3a::kCaptureP1) ||
             (request.scenario == mtk::hal3a::kCaptureP2)) {
    calc_out.flash_oneshot = 1;  // do oneshot
  } else {
    calc_out.flash_oneshot = 0;
  }
  if ((((request.previous_flash_type == mtk::hal3a::MtkFlashType::kPreFlash) ||
        (isMainFlash(request.previous_flash_type))) &&
        (request.flash_3a_action == mtk::hal3a::MtkFlash3AAction::kRestore)) ||
       ((m_i4FlashOffMagNum > calc_out.stt_num) &&
      (mtk::hal3a::kPreview == request.scenario))) {
      IAwbMgr::GetInstance().AWBCtrl(idx, E_AWBCTRL_RESTORE, NULL, NULL);
      // is_skipAWB = 1;
  }

  // fot ITS test, capture intent must wait awb thread done
  if (request.scenario == mtk::hal3a::kCaptureP1 ||
      request.scenario == mtk::hal3a::kCaptureP2) {
    is_wait_awb_thrd = true;
  }

  // backup & restore for seamless remosaic capture2previous
  if ((calc_out.previous_is_seamless_cap == 0) &&
      (calc_out.is_seamless_cap != 0)) {
    IAwbMgr::GetInstance().AWBCtrl(idx, E_AWBCTRL_BACKUP, NULL, NULL);
    MY_LOGD("insensorzoom backup awbgain : seamlessMode(%d)->(%d)\n",
      calc_out.previous_is_seamless_cap, calc_out.is_seamless_cap);
  }
  if ((calc_out.previous_is_seamless_cap != 0) &&
      (calc_out.is_seamless_cap == 0)) {
    IAwbMgr::GetInstance().AWBCtrl(idx, E_AWBCTRL_RESTORE, NULL, NULL);
    MY_LOGD("insensorzoom restore awbgain : seamlessMode(%d)->(%d)\n",
      calc_out.previous_is_seamless_cap, calc_out.is_seamless_cap);
  }
  calc_out.previous_is_seamless_cap = calc_out.is_seamless_cap;

  AAA_TRACE_D("get_ae_output");
  uint64_t id = 0;
  ae_output_ctrl::Value ae_out = {};
  auto ret = mgr_param._3a_output->ae.ReadLast(id, ae_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get AE last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto ae_info = reinterpret_cast<const ae_output_info*>(ae_out.sp_vec->data());

  calc_out.is_capture = ((request.scenario == mtk::hal3a::kCaptureP1) ||
                         (request.scenario == mtk::hal3a::kCaptureP2));
  calc_out.ae_stable = ae_info->ae_update_info.bAEStable;
  calc_out.scene_lv = ae_info->ae_update_info.i4AOECompLVvalue;
  if (Awb_map[idx].is_subsample == 1) {
    calc_out.exposure_time = ae_info->ae_update_info.u8FrameDuration_ns / 500;
  } else {
    calc_out.exposure_time = ae_info->ae_update_info.u8FrameDuration_ns / 1000;
  }
  calc_out.ae_mid_tone_gain = ae_info->ae_update_info.u4MidToneGain;
  if (ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T].mode == 1) {
    calc_out.dgn_gain = ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T].isp_gain;
  } else {
    calc_out.dgn_gain = 4096;
    MY_LOGD("NE mode is not 1 - dgn_gain(%d)", calc_out.dgn_gain);
  }

  // for AI shutter
  calc_out.shutter = ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T].exposure_ns;
  calc_out.iso = ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T].iso;

  stt_output_ctrl::Value stt_out = {};
  ret = mgr_param._3a_output->stt.ReadLast(id, stt_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get STT last data!", __FUNCTION__, __LINE__);
    return 0;
  }

  // get aao size
  auto stt_info = reinterpret_cast<const stt_output_info*>
                  (stt_out.sp_vec->data());
  if (request.stt_buf.buf == nullptr) {
    MY_LOGE("[%s:%d] stt buf is null !", __FUNCTION__, __LINE__);
    return 0;
  }
  if (!request.stt_buf.buf->ae_awb_stats_enabled) {
    MY_LOGE("[%s:%d] aao is not enabled !", __FUNCTION__, __LINE__);
    return 0;
  }

  calc_out.stt_num = stt_info->magic_num;

  uint32_t awb_qbn = request.stt_buf.buf->ae_awb_stats.awb_qbn_acc;
  calc_out.aao_buf = NULL;
  calc_out.aao_width =
      (request.stt_buf.buf->pipeline_config.core_data_size.width >> awb_qbn);
  calc_out.aao_height =
      request.stt_buf.buf->pipeline_config.core_data_size.height;
  calc_out.sp = stt_out.sp_vec;
  calc_out.fs_sp = stt_out.sp_vec;

  // HLS
  // hdr ratio base: ISP6s is 100, ISP7 is 1000
  calc_out.hdr_ratio = stt_info->ae_stat_info.ae_calc_table.full_ratio / 10;
  calc_out.hls_raw_stat = reinterpret_cast<const void*>(stt_info->raw_stat);
  AAA_TRACE_END_D;

  // AWB Sync
  AAA_TRACE_D("AWB_sync");
  syncawb_mgr_hls_data sync_hls_data;
  sync_hls_data.sp = stt_out.sp_vec;
  AWBSyncMgr::getInstance().ctrl(idx, SYNC_AWB_FEATURE_SET_HLS_DATA,
    reinterpret_cast<void*>(&sync_hls_data), 0, NULL, 0);
  AAA_TRACE_END_D;

  if ((Awb_map[idx].is_skipAWB == 1 || calc_out.is_dummy_request == 1) ||
      ((m_i4FlashOffMagNum > calc_out.stt_num) &&
      (mtk::hal3a::kPreview == request.scenario))) {
    MY_LOGD("[%d][skip] MagicNum(%d) is_skipAWB(%d), is_dummy(%d) stt_sp(%p) "
      "addr(%p) stt_num(%d) m_i4FlashOffMagNum(%d) scenario(%d)", idx,
      calc_out.magic_num, Awb_map[idx].is_skipAWB, calc_out.is_dummy_request,
      stt_out.sp_vec.get(), stt_out.sp_vec->data(), calc_out.stt_num,
      m_i4FlashOffMagNum, request.scenario);
    calc_out.sp = NULL;
    calc_out.fs_sp = NULL;
    return 0;
  } else if ((m_i4FlashOffMagNum == calc_out.stt_num) &&
             (m_i4FlashOffMagNum > 0)) {
    MY_LOGD("MagicNum(%d) Back to AWB algo", calc_out.magic_num);
    calc_out.flash_oneshot = 1;  // one shot
    m_i4FlashOffMagNum = -1;
    is_wait_awb_thrd = true;  // wait thread done when first frame back to algo
  }

  // AI3A output
  AAA_TRACE_D("get_ai3a_output");
  GetAI3AOutput(mgr_param, calc_out);

  // get fs_buf mapping STT
  int32_t fs_id = -1;
  if (calc_out.ai3a_output.fs_output.fs_output_valid) {
    fs_id = calc_out.ai3a_output.fs_output.aao_magic_num;
    stt_output_ctrl::Key fs_key = {};
    stt_output_ctrl::Value fs_stt_out = {};
    ret = mgr_param._3a_output->stt.ReadByEnQId(fs_id, fs_key, fs_stt_out);
    if (ret != 0) {
      MY_LOGE("[%s:%d] Fail to get id = %d FS stt data!",
        __FUNCTION__, __LINE__, fs_id);
    } else {
      std::lock_guard<std::mutex> autoLock2(map_lock);
      // get latest stt when hit lock_sttnum condition
      if ((-1 != Awb_map[idx].lock_in_sttnum) &&
          (-1 != Awb_map[idx].lock_out_sttnum) &&
          (fs_id >= Awb_map[idx].lock_in_sttnum) &&
          (fs_id <= Awb_map[idx].lock_out_sttnum)) {
        MY_LOGD("[%d] MagicNum(%d) get latest FS stt data "
          "Lock range(%d/%d) fs stt(%d)", idx, calc_out.magic_num,
          Awb_map[idx].lock_in_sttnum, Awb_map[idx].lock_out_sttnum, fs_id);
      } else {
        calc_out.fs_sp = fs_stt_out.sp_vec;

        // reset lock in/out sttnum
        if ((-1 != Awb_map[idx].lock_out_sttnum) && (!input_out.awb_lock) &&
            (fs_id > Awb_map[idx].lock_out_sttnum)) {
          Awb_map[idx].lock_in_sttnum = -1;
          Awb_map[idx].lock_out_sttnum = -1;
        }
      }
    }
  }
  if (aiseg_en) {
    MY_LOGD("[%d] MagicNum(%d) [stt]aao(%p) hls(%p) w/h(%d/%d)->(%d/%d) "
      "awb_qbn(%d) [Sync] stt sp(%p) address(%p) use_count(%ld) sync_mode(%d) "
      "master_idx(%d) awb_master_idx(%d) off_sync_hint(%d) "
      "[aiseg]en(%d) req_sa/fs(%d/%d) map_size(%d) sa_buf(%p) "
      "fs_buf(%p) valid sa/fs((%d/%d)) ver sa/fs(%d/%d) [DB]feature(%d) "
      "scenario(%d) is_wait_awb_thrd(%d) previous_flash_type(%d) "
      "flash_type(%d) flash_status(%d) fs_lock_range(%d/%d) "
      "is_skipFlashCalc(%d)", idx, calc_out.magic_num,
      calc_out.aao_buf, calc_out.hls_raw_stat,
      request.stt_buf.buf->pipeline_config.core_data_size.width,
      request.stt_buf.buf->pipeline_config.core_data_size.height,
      calc_out.aao_width, calc_out.aao_height, awb_qbn,
      sync_hls_data.sp.get(), sync_hls_data.sp->data(),
      sync_hls_data.sp.use_count(), m_sync_awb_data.sync_mode,
      m_sync_awb_data.master_idx, m_sync_awb_data.awb_master_idx,
      m_sync_awb_data.off_sync_hint,
      calc_out.ai3a_output.sa_output.sa_enable,   // = fs_enable
      calc_out.ai3a_output.sa_output.sa_req_id,
      calc_out.ai3a_output.fs_output.fs_req_id,
      calc_out.ai3a_output.sa_output.sa_bufsize,  // = fs_bufsize
      calc_out.ai3a_output.sa_output.sa_buf,
      calc_out.ai3a_output.fs_output.fs_buf,
      calc_out.ai3a_output.sa_output.sa_output_valid,
      calc_out.ai3a_output.fs_output.fs_output_valid,
      calc_out.semantic_class_ver, calc_out.person_class_ver,
      mgr_param.db_key.eFeature, request.scenario, is_wait_awb_thrd,
      request.previous_flash_type, request.flash_type, request.flash_status,
      Awb_map[idx].lock_in_sttnum, Awb_map[idx].lock_out_sttnum,
      Awb_map[idx].is_skipFlashCalc);
  } else {
    MY_LOGD("[%d] MagicNum(%d) [stt]aao(%p) hls(%p) w/h(%d/%d)->(%d/%d) "
            "awb_qbn(%d) [Sync] stt sp(%p) address(%p) use_count(%ld) "
            "sync_mode(%d) master_idx(%d) awb_master_idx(%d) off_sync_hint(%d) "
            "[ai3a_info][SA]en(%d) buf(%p) valid(%d) [GA]en(%d) buf(%p) "
            "[FS]en(%d) buf(%p) valid(%d) r/g/b/y(%p/%p/%p/%p) "
            "[DB]feature(%d) scenario(%d) is_wait_awb_thrd(%d) "
            "previous_flash_type(%d) flash_type(%d) flash_status(%d) "
            "fs_lock_range(%d/%d) is_skipFlashCalc(%d)",
            idx, calc_out.magic_num, calc_out.aao_buf, calc_out.hls_raw_stat,
            request.stt_buf.buf->pipeline_config.core_data_size.width,
            request.stt_buf.buf->pipeline_config.core_data_size.height,
            calc_out.aao_width, calc_out.aao_height, awb_qbn,
            sync_hls_data.sp.get(), sync_hls_data.sp->data(),
            sync_hls_data.sp.use_count(), m_sync_awb_data.sync_mode,
            m_sync_awb_data.master_idx, m_sync_awb_data.awb_master_idx,
            m_sync_awb_data.off_sync_hint,
            calc_out.ai3a_output.sa_output.sa_enable,
            calc_out.ai3a_output.sa_output.sa_buf,
            calc_out.ai3a_output.sa_output.sa_output_valid,
            calc_out.ai3a_output.ga_output.ga_enable,
            calc_out.ai3a_output.ga_output.ga_buf,
            calc_out.ai3a_output.fs_output.fs_enable,
            calc_out.ai3a_output.fs_output.fs_buf,
            calc_out.ai3a_output.fs_output.fs_output_valid,
            calc_out.ai3a_output.fs_output.fs_r_buf,
            calc_out.ai3a_output.fs_output.fs_g_buf,
            calc_out.ai3a_output.fs_output.fs_b_buf,
            calc_out.ai3a_output.fs_output.fs_y_buf,
            mgr_param.db_key.eFeature, request.scenario,
            is_wait_awb_thrd, request.previous_flash_type,
            request.flash_type, request.flash_status,
            Awb_map[idx].lock_in_sttnum, Awb_map[idx].lock_out_sttnum,
            Awb_map[idx].is_skipFlashCalc);
  }
  AAA_TRACE_END_D;

  // AI shutter 2.0
  int32_t aimub_en = 0;
#ifdef STTPLATFORM_ISP7S
  if (mgr_param.db_key.eFeature == EFeature_Capture_aishutter2 ||
      mgr_param.db_key.eFeature == EFeature_Capture_aimotion_unblur_hdr) {
    aimub_en = 1;
  }
#else
  if (mgr_param.db_key.eFeature == EFeature_Capture_aishutter2) {
    aimub_en = 1;
  }
#endif
  if (aimub_en) {
    IAwbMgr::GetInstance().AWBCtrl(idx,
      E_AWBCTRL_SET_MULTISTAT, &calc_out, NULL);
    IAwbMgr::GetInstance().AWBCtrl(idx, E_AWBCTRL_DO_MULTIWB, &calc_out, NULL);
    MY_LOGD("AI shutter :db_key.eFeature(%d)", mgr_param.db_key.eFeature);
  } else {
    IAwbMgr::GetInstance().AWBCtrl(idx, E_AWBCTRL_RESET_MULTISTAT, NULL, NULL);
  }

  // calc info for custom flow
  Cust_AWB_Flow_Input_Calc_Param_T calcInfoForCustAWB;
  AWB_memset(&calcInfoForCustAWB, 0, sizeof(Cust_AWB_Flow_Input_Calc_Param_T));
  awb_Unit cust_units[] = {
    {0, &idx, sizeof(idx)},
    {1, &calcInfoForCustAWB, sizeof(calcInfoForCustAWB)},
  };
  awb_Group cust_group = {sizeof(cust_units) / sizeof(*cust_units),
                          &cust_units[0]};
  AAA_TRACE_D("AWBCtrl_SetCustomCalcInfo");
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_SetCustomCalcInfo, &cust_group, sizeof(cust_group), NULL, 0);
  AAA_TRACE_END_D;

  // Do Calculation
  AAA_TRACE_D("AWB_calculation");
  if (idx >= SENSOR_IDX_MAX) {
    MY_LOGE("Unsupport sensor Index: %d\n", idx);
    return NULL;
  }
  uint32_t sensor_idx = idx;
  {
    std::lock_guard<std::mutex> autoLock2(map_lock);
    IAwbMgr::GetInstance().AWBCtrl(idx, E_AWBCTRL_GET_AWBTHREAD_STATUS,
      NULL, &Awb_map[idx].awb_thrd_status);
    if (AWB_CALCULATE_DONE != Awb_map[idx].awb_thrd_status) {
      MY_LOGD("[%d] AWBThread is still in use, status(%d)",
              idx, Awb_map[idx].awb_thrd_status);
      return 0;
    }
  }
  syncawb_mgr_awb_data msync_awb_data = {};
  {
    std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);
    msync_awb_data.master_idx = m_sync_awb_data.master_idx;
    msync_awb_data.awb_master_idx = m_sync_awb_data.awb_master_idx;
    msync_awb_data.sync_mode = m_sync_awb_data.sync_mode;
    msync_awb_data.fov_align_result = m_sync_awb_data.fov_align_result;
    msync_awb_data.off_sync_hint = m_sync_awb_data.off_sync_hint;
    msync_awb_data.low_fps_hint = m_sync_awb_data.low_fps_hint;
    msync_awb_data.v_slave_idx.clear();
    for (uint32_t i = 0; i < m_sync_awb_data.v_slave_idx.size();
      i++) {
      uint32_t local_sensor_idx = m_sync_awb_data.v_slave_idx[i];
      msync_awb_data.v_slave_idx.push_back(local_sensor_idx);
      for (int32_t i = 0; i < 9; i++) {
        msync_awb_data.camera_data[local_sensor_idx].ccm[i] =
          m_sync_awb_data.camera_data[local_sensor_idx].ccm[i];
      }
    }
    for (int32_t i = 0; i < 9; i++) {
      msync_awb_data.camera_data[msync_awb_data.master_idx].ccm[i] =
        m_sync_awb_data.camera_data[m_sync_awb_data.master_idx].ccm[i];
    }
    msync_awb_data.feature_type = m_sync_awb_data.feature_type;
  }

  awb_thrd[idx].AddJob([=]() {
    // Keep aiseg sp
    if (aiseg_en) {
      auto map_sp = mgr_param.aiseg.aiseg_output.map_ptr;
    }

    awb_Unit units[] = {
      {0, const_cast<void*>(reinterpret_cast<const void*>(&sensor_idx)),
        sizeof(sensor_idx)},
      {1, const_cast<void*>(reinterpret_cast<const void*>(&calc_out)),
        sizeof(calc_out)},
    };
    awb_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAwbMgr::GetInstance().SendAWBCtrl(
        AWBCtrl_DoCalculation, &group, sizeof(group), NULL, 0);

    #ifdef STTPLATFORM_ISP7S
      MRESULT ret __attribute__((unused)) =
        m_awb_sync_mgr->main(idx, &msync_awb_data);
    #else
    MRESULT ret __attribute__((unused)) = m_awb_sync_mgr->main(&msync_awb_data);
    #endif
  });
  AAA_TRACE_END_D;

  return 0;
}

int32_t AwbMgrAdapt::PostCalculate(const mtk_3a_request& request,
                               const Mgr3AParam& mgr_param,
                               AwbInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& comm = mgr_param.comm;
  auto& post_calc_out = info_out->awb_post_calc;

  uint64_t id = 0;
  flash_output_ctrl::Value flash_out = {};
  auto ret = mgr_param._3a_output->flash.ReadLast(id, flash_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get flash last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto flash_info = reinterpret_cast<const flash_output_info*>
                    (flash_out.sp_vec->data());

  uint32_t private_size = sizeof(post_calc_out.private_info);
  if (sizeof(flash_info->awbSetting.debug_info) !=
      sizeof(post_calc_out.private_info)) {
    MY_LOGE("[%s:%d] flash multi gain size(%zu) not match "
      "awb multi gain size(%zu) !", __FUNCTION__, __LINE__,
      sizeof(flash_info->awbSetting.debug_info),
      sizeof(post_calc_out.private_info));
    private_size = std::min(sizeof(flash_info->awbSetting.debug_info),
                            sizeof(post_calc_out.private_info));
  }

  uint8_t updateAIParam = 0;
  uint8_t updateNormalParam = 0;
  updateAIParam = (flash_info->awbSetting.updateAiPreviewParams |
                  (flash_info->awbSetting.updateAiCaptureParams << 1));
  updateNormalParam = (flash_info->awbSetting.updatePreviewParams |
                      (flash_info->awbSetting.updateCaptureParams << 1));

  // postcalc info for custom flow
  Cust_AWB_Flow_Input_PostCalc_Param_T postcalcInfoForCustAWB;
  AWB_memset(&postcalcInfoForCustAWB, 0,
    sizeof(Cust_AWB_Flow_Input_PostCalc_Param_T));
  post_calc_out.custom_flash_info = &postcalcInfoForCustAWB;

  awb_Unit cust_units[] = {
    {0, &idx, sizeof(idx)},
    {1, &postcalcInfoForCustAWB, sizeof(postcalcInfoForCustAWB)},
  };
  awb_Group cust_group = {sizeof(cust_units) / sizeof(*cust_units),
                          &cust_units[0]};
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_SetCustomFlashCalcInfo, &cust_group, sizeof(cust_group), NULL, 0);

  if (updateNormalParam) {
    MY_LOGD("[%d] updateFlashgain(%d) flashAwbgain(%d/%d/%d)",
    idx, updateNormalParam,
    flash_info->awbSetting.flash_awb_gain.i4R,
    flash_info->awbSetting.flash_awb_gain.i4G,
    flash_info->awbSetting.flash_awb_gain.i4B);

    // get flash awb gain for AWB post calculate
    post_calc_out.flash_awb_gain.i4R =
      flash_info->awbSetting.flash_awb_gain.i4R;
    post_calc_out.flash_awb_gain.i4G =
      flash_info->awbSetting.flash_awb_gain.i4G;
    post_calc_out.flash_awb_gain.i4B =
      flash_info->awbSetting.flash_awb_gain.i4B;
    post_calc_out.update_flash_setting = updateNormalParam;
    AWB_memcpy(post_calc_out.private_info,
      flash_info->awbSetting.debug_info, private_size);

    awb_thrd[idx].WaitJobDone();

    awb_Unit units[] = {
      {0, &idx, sizeof(idx)},
      {1, &post_calc_out, sizeof(post_calc_out)},
    };
    awb_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAwbMgr::GetInstance().SendAWBCtrl(
        AWBCtrl_DoPostCalculation, &group, sizeof(group), NULL, 0);
  }

  if (updateAIParam) {
    MY_LOGD("[%d] updateAIFlashgain(%d) aiflashAwbgain(%d/%d/%d)",
    idx, updateAIParam,
    flash_info->awbSetting.ai_flash_awb_gain.i4R,
    flash_info->awbSetting.ai_flash_awb_gain.i4G,
    flash_info->awbSetting.ai_flash_awb_gain.i4B);

    // get flash awb gain for AWB post calculate
    post_calc_out.flash_awb_gain.i4R =
      flash_info->awbSetting.ai_flash_awb_gain.i4R;
    post_calc_out.flash_awb_gain.i4G =
      flash_info->awbSetting.ai_flash_awb_gain.i4G;
    post_calc_out.flash_awb_gain.i4B =
      flash_info->awbSetting.ai_flash_awb_gain.i4B;
    post_calc_out.update_flash_setting = updateAIParam;
    AWB_memcpy(post_calc_out.private_info,
      flash_info->awbSetting.debug_info, private_size);

    awb_thrd[idx].WaitJobDone();

    awb_Unit units[] = {
      {0, &idx, sizeof(idx)},
      {1, &post_calc_out, sizeof(post_calc_out)},
    };
    awb_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAwbMgr::GetInstance().SendAWBCtrl(
        AWBCtrl_DoPostCalculation, &group, sizeof(group), NULL, 0);
  }

  return 0;
}

int32_t AwbMgrAdapt::GetInfo(const Mgr3AParam& mgr_param,
                             const mtk_result_event& mgr_event,
                             awb_output_ctrl* const out) {
  std::lock_guard<std::mutex> autoLock(m_getresult_lock);
  auto& idx = mgr_param.comm->sensor_idx;
  auto& req_id = mgr_event.is_first_n_frame_enq ?
                 mgr_event.first_n_frame_enq_id : mgr_param.request_id;
/*
  if (mgr_event.is_first_n_frame_enq) {
    uint64_t req_id = mgr_event.first_n_frame_enq_id;
    awb_output_ctrl::Key key_t = {};
    awb_output_ctrl::Value val_t = {};
    out->ReadFromTemp(key_t, val_t);

    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>(*val_t.sp_vec);
    awb_output_ctrl::Key key = { .enq_id = std::nullopt,
                                 .uniq_id = req_id, .is_final = true };
    out->Write(key, std::move(uniq_ptr));

    return 0;
  }
*/

  if ((Awb_map[idx].mock_mode == 1) || (Awb_map[idx].db_mock_mode == 1)) {
    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
    GetMockModeResult(uniq_ptr.get());
    bool is_final = mgr_param.update_partial_result ? false : true;
    awb_output_ctrl::Key key = { .enq_id = std::nullopt,
                                 .uniq_id = req_id, .is_final = is_final };
    out->Write(key, std::move(uniq_ptr));
  } else {
    if (idx >= SENSOR_IDX_MAX) {
      MY_LOGE("Unsupport sensor Index: %d\n", idx);
      return NULL;
    }
    if (is_wait_awb_thrd == true) {
      MY_LOGD("[%d] Wait AWB thread done", idx);
      awb_thrd[idx].WaitJobDone();
      is_wait_awb_thrd = false;
    }
    AAA_TRACE_D("AWB_GetInfo");
    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
    awb_Unit units[] = {
      {0, &idx, sizeof(idx)},
      {1, uniq_ptr.get(), sizeof(uniq_ptr)},
    };
    awb_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAwbMgr::GetInstance().SendAWBCtrl(
        AWBCtrl_GetResult, &group, sizeof(group), NULL, 0);
    bool is_final = mgr_param.update_partial_result ? false : true;
    if (mgr_event.is_first_n_frame_enq)
      is_final = true;
    awb_output_ctrl::Key key = { .enq_id = std::nullopt,
                                 .uniq_id = req_id, .is_final = is_final };
    out->Write(key, std::move(uniq_ptr));
    AAA_TRACE_END_D;
  }

  return 0;
}

int32_t AwbMgrAdapt::Stop(const mtk_3a_stop& stop,
                          const Mgr3AParam& mgr_param,
                          AwbInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& stop_out = info_out->awb_stop;
  MY_LOGD("[%d] stop", idx);

  if ((Awb_map[idx].mock_mode == 1) || (Awb_map[idx].db_mock_mode == 1)) {
    return 0;
  }

  // stop awb thread
  if (idx >= SENSOR_IDX_MAX) {
    MY_LOGE("Unsupport sensor Index: %d\n", idx);
    return NULL;
  }

  awb_thrd[idx].WaitJobDone();
  awb_thrd[idx].Stop();

  int32_t aiga_init_done = 0;
  IAwbMgr::GetInstance().AWBCtrl(idx, E_AWBCTRL_GET_AIGAINIT_STATUS,
    NULL, &aiga_init_done);
  if (0 == aiga_init_done) {
    MY_LOGD("[%d] Wait AIAWB thread done", idx);
  }
  aiawb_thrd[idx].WaitJobDone();
  aiawb_thrd[idx].Stop();
  MY_LOGD("[%d] Stop AIAWB thread", idx);

  awb_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &stop_out, sizeof(stop_out)},
  };
  awb_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_Stop, &group, sizeof(group), NULL, 0);
  awb_output_ctrl& output_ctrl = mgr_param._3a_output->awb;
  output_ctrl.clearQueue();
  m_i4FlashOffMagNum = -1;
  Awb_map[idx].lock_in_sttnum = -1;
  Awb_map[idx].lock_out_sttnum = -1;

  return 0;
}

int32_t AwbMgrAdapt::Uninit(const mtk_3a_uninit& uninit,
                            const Mgr3AParam& mgr_param,
                            AwbInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& uninit_out = info_out->awb_uninit;
  int32_t i4Ret = true;
  int32_t i4AWB_Sync_Ret;
  MY_LOGD("[%d] uninit", idx);
  {
    std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);

    if (m_user > 0) {
      m_user--;

      if (m_user == 0) {  // There is no more User after decrease one User
        i4AWB_Sync_Ret = m_awb_sync_mgr->uninit();
        MY_LOGD("AWBSync uninit done, Ret(%x)", i4AWB_Sync_Ret);
        if (i4AWB_Sync_Ret == E_SYNCAWB_INSTANCE_NUM_ERROR) {
          MY_LOGD("AWBSync uninit fail");
          i4Ret = false;
        }
        Awb_map.clear();
      } else {  // There are still some users.
        MY_LOGD("Still %d users", m_user);
      }
    }
  }

  awb_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &uninit_out, sizeof(uninit_out)},
  };
  awb_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_Uninit, &group, sizeof(group), NULL, 0);
  return i4Ret;
}


int32_t AwbMgrAdapt::GetMockModeResult(std::vector<uint8_t>* const output) {
    output->resize(sizeof(awb_output_info));
    auto p = reinterpret_cast<awb_output_info*>(output->data());
    auto& config = p->awb_stat_config;

    MINT32 awbMode = 0;
    awb_gain_t default_gain = {950, 512, 900};
    MINT32 default_sat_ratio = 100;
    MINT32 default_cct = 5000;
    MINT32 scale_unit = 512;
    MINT32 mwb_max = 9000;
    MINT32 mwb_min = 2000;

    AWB_memset(&(p->awb_isp_info), 0, sizeof(awb_isp_info_t));
    p->awb_isp_info.cct = default_cct;
    p->awb_isp_info.awbgain_nopref = default_gain;
    p->awb_isp_info.sat_ratio = default_sat_ratio;
    p->awb_isp_info.current_awbgain = default_gain;
    p->awb_isp_info.pregain1 = {512, 512, 512};
    MUINT32 rCscCCM[9] = {0x200, 0, 0, 0, 0x200, 0, 0, 0, 0x200};
    AWB_memcpy(&p->awb_isp_info.csc_ccm, &rCscCCM, sizeof(rCscCCM));
    p->awb_isp_info.rpg = default_gain;
    p->awb_isp_info.pgn = default_gain;

    p->color_correct_gain[0] =
        static_cast<MFLOAT>(default_gain.i4R) / scale_unit;
    p->color_correct_gain[1] = p->color_correct_gain[2] =
        static_cast<MFLOAT>(default_gain.i4G) / scale_unit;
    p->color_correct_gain[3] =
        static_cast<MFLOAT>(default_gain.i4B) / scale_unit;

    p->scale_unit = scale_unit;
    if (p->scale_unit == 0)
      p->scale_unit = 512;

    p->mwb_max = mwb_max;
    p->mwb_min = mwb_min;

    p->awb_state = MTK_CONTROL_AWB_STATE_CONVERGED;
    p->awb_enable = 1;
    p->wb_enable = 1;

    // update config param
    // stat setting: (bit 0)stat enable (bit 1)multi-exp enable
    p->hdr_wb_method = 0;

    p->rot_setting[0] = 0;
    p->rot_setting[1] = 256;
    p->aao_stride = 4096;

    // update isp_awb_setting
    p->isp_awb_setting.gain_r = default_gain.i4R;
    p->isp_awb_setting.gain_g = default_gain.i4G;
    p->isp_awb_setting.gain_b = default_gain.i4B;
    p->isp_awb_setting_w.gain_r = 512;
    p->isp_awb_setting_w.gain_g = 512;
    p->isp_awb_setting_w.gain_b = 512;

    // update isp_awb_setting
    p->isp_awb_setting.clip = 0xFFFFFF;
    p->isp_awb_setting_w.clip = 0xFFFFFF;

    // update wb debug info
    AWB_memset(&p->debug_info, 0, sizeof(int32_t) * 39);
    AWB_memset(&p->debug_info_w, 0, sizeof(int32_t) * 39);

    // get asd info
    p->awb_rgain_x128 = (default_gain.i4R/512)*128;
    p->awb_bgain_x128 = (default_gain.i4B/512)*128;
    p->awb_rgain_d65_x128 = (default_gain.i4R/512)*128;
    p->awb_bgain_d65_x128 = (default_gain.i4B/512)*128;
    p->awb_rgain_cwf_x128 = (default_gain.i4R/512)*128;
    p->awb_bgain_cwf_x128 = (default_gain.i4B/512)*128;
    p->awb_stable = 1;

    // get deault aao awb config
    IAwbMgr::GetInstance().AWBCtrl(0, E_AWBCTRL_GET_MOCKMODEAAOCONFIG,
                                  NULL, &config);
    AWB_memcpy(&(p->awb_stat_config_w), &config,
      sizeof(mtk_cam_uapi_awb_param));

    MY_LOGD(
      "[AWBStatConfig] awb_gain(%d/%d/%d) aaoStride(%d)\n",
        p->awb_isp_info.rpg.i4R, p->awb_isp_info.rpg.i4G,
        p->awb_isp_info.rpg.i4B, p->aao_stride);

  return 0;
}

int32_t AwbMgrAdapt::Pause(const Mgr3AParam& mgr_param,
  AwbInfo* const info_out) {
  return 0;
}

int32_t AwbMgrAdapt::Resume(const Mgr3AParam& mgr_param,
  AwbInfo* const info_out) {
  return 0;
}

int32_t AwbMgrAdapt::FastSwitchTransform(const mtk_3a_param& param,
                                         const Mgr3AParam& mgr_param,
                                         AwbInfo* const info_out,
                                         awb_output_ctrl* const out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& req_id = mgr_param.request_id;

  if (idx >= SENSOR_IDX_MAX) {
    MY_LOGE("Unsupport sensor Index: %d\n", idx);
    return NULL;
  }
  if (is_wait_awb_thrd == true) {
    MY_LOGD("[%d] Wait AWB thread done", idx);
    awb_thrd[idx].WaitJobDone();
    is_wait_awb_thrd = false;
  }
  AAA_TRACE_D("AWB_FastSwitchTransform");
  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
    awb_Unit units[] = {
      {0, &idx, sizeof(idx)},
      {1, uniq_ptr.get(), sizeof(uniq_ptr)},
    };
    awb_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAwbMgr::GetInstance().SendAWBCtrl(
        AWBCtrl_GetResult, &group, sizeof(group), NULL, 0);
  out->Write(req_id, std::move(uniq_ptr));
  AAA_TRACE_END_D;

  return 0;
}

int32_t AwbMgrAdapt::GetAI3AOutput(const Mgr3AParam& mgr_param,
                                   awb_calc_info_t& info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  AWB_memset(&info_out.ai3a_output, 0, sizeof(info_out.ai3a_output));
  if (aiseg_en) {
    const aiseg_output_t& aiseg = mgr_param.aiseg.aiseg_output;
    auto map_ptr = reinterpret_cast<const aiseg_map_t*>(aiseg.map_ptr.get());
    info_out.ai3a_output.sensor_idx = idx;
    // SA
    info_out.ai3a_output.sa_output.sa_enable = aiseg.is_enabled;
    info_out.ai3a_output.sa_output.sa_req_id = aiseg.request_id;
    info_out.ai3a_output.sa_output.aao_magic_num = aiseg.request_id;
    info_out.ai3a_output.sa_output.sa_buf =
      const_cast<void*>(reinterpret_cast<const void*>(map_ptr->semantic_map));
    info_out.ai3a_output.sa_output.sa_bufsize = aiseg.map_size;
    info_out.ai3a_output.sa_output.sa_output_valid = aiseg.is_output_valid;
    info_out.semantic_class_ver = aiseg.semantic_class_ver;

    // FS
    info_out.ai3a_output.fs_output.fs_enable = aiseg.is_enabled;
    info_out.ai3a_output.fs_output.fs_req_id = aiseg.fs_req_id;
    info_out.ai3a_output.fs_output.aao_magic_num = aiseg.fs_req_id;
    info_out.ai3a_output.fs_output.fs_buf =
      const_cast<void*>(reinterpret_cast<const void*>(map_ptr->person_map));
    info_out.ai3a_output.fs_output.fs_bufsize = aiseg.map_size;
    info_out.ai3a_output.fs_output.fs_output_valid = aiseg.fs_is_output_valid;
    info_out.person_class_ver = aiseg.person_class_ver;
    info_out.ai3a_output.fs_output.fs_count = aiseg.aifs_fd_num;
    info_out.ai3a_output.fs_output.poseNum = aiseg.poseNum;
    info_out.ai3a_output.fs_output.genderNum = aiseg.genderNum;
    info_out.ai3a_output.fs_output.landmarkNum = aiseg.landmarkNum;
    info_out.ai3a_output.fs_output.fd_area_count = aiseg.fd_num;
    int32_t fs_num = std::min((int32_t)AI3A_MAX_FD_METER_AREAS,
                              (int32_t)AISEG_MAX_FD_METER_AREAS);
    for (int i = 0; i < fs_num; i++) {
      info_out.ai3a_output.fs_output.fs_fd_enable[i] =
        aiseg.fs_info[i].fs_enable;
      info_out.ai3a_output.fs_output.fd_idx[i] = aiseg.fs_info[i].fd_idx;
      info_out.ai3a_output.fs_output.fs_crop_x[i] =
        aiseg.fs_info[i].fs_area.crop_int_x;
      info_out.ai3a_output.fs_output.fs_crop_y[i] =
        aiseg.fs_info[i].fs_area.crop_int_y;
      info_out.ai3a_output.fs_output.fs_crop_x_end[i] =
        aiseg.fs_info[i].fs_area.crop_end_x;
      info_out.ai3a_output.fs_output.fs_crop_y_end[i] =
        aiseg.fs_info[i].fs_area.crop_end_y;
    }
    int32_t fd_num = std::min((int32_t)AI3A_MAX_FD_METER_AREAS,
                              (int32_t)AISEG_MAX_FD_METER_AREAS);
    AWB_memcpy(&info_out.ai3a_output.fs_output.fd_area, aiseg.fd_area,
      fd_num * sizeof(ai3a_fd_area_t));
  } else {
    uint64_t id = 0;
    ai3a_output_ctrl::Value ai3a_out = {};
    auto ret = mgr_param._3a_output->ai3a.ReadLast(id, ai3a_out);
    if (ret != 0) {
      MY_LOGE("[%s:%d] Fail to get AI3A last data!", __FUNCTION__, __LINE__);
      return ret;
    }
    auto ai3a_info =
      reinterpret_cast<const ai3a_output_info*>(ai3a_out.sp_vec->data());

    info_out.ai3a_output.sensor_idx = ai3a_info->sensor_idx;
    info_out.ai3a_output.sa_output = ai3a_info->sa_output;
    info_out.ai3a_output.ga_output = ai3a_info->ga_output;
    info_out.ai3a_output.fs_output = ai3a_info->fs_output;

    // get aao in fs_output magic num
    // id = ai3a_info->fs_output.aao_magic_num;
    // stt_output_ctrl::Value fs_stt_out = {};
    // ret = mgr_param._3a_output->stt.ReadByFrmId(id, &fs_stt_out);
    // //info_out.fs_sp = stt_out.sp_vec;
  }

  return 0;
}

int32_t AwbMgrAdapt::GetMultiWB_Remap_Out(const multiwb_remap_in_t* in,
                                          multiwb_remap_out_t* out) {
  auto& idx = in->sensor_idx;
  if ((Awb_map[idx].mock_mode == 1) || (Awb_map[idx].db_mock_mode == 1)) {
    MY_LOGD("[%d][skip]mock(%d/%d)", idx,
            Awb_map[idx].mock_mode, Awb_map[idx].db_mock_mode);
    return 0;
  }
  // get deault aao awb config
  IAwbMgr::GetInstance().AWBCtrl(idx, E_AWBCTRL_REMAP_MULTIWB,
                          const_cast<void*>(reinterpret_cast<const void*>(in)),
                          reinterpret_cast<void*>(out));

  return 0;
}

int32_t AwbMgrAdapt::SetColorSensorInfo(
                    const sensor_color_info& color_sensor,
                    awb_color_sensor_info& awb_color_sensor) {
  awb_color_sensor.enable       = color_sensor.enable;
  awb_color_sensor.raw.cct      = color_sensor.raw.cct;
  awb_color_sensor.raw.r        = color_sensor.raw.r;
  awb_color_sensor.raw.g        = color_sensor.raw.g;
  awb_color_sensor.raw.b        = color_sensor.raw.b;
  awb_color_sensor.raw.clear    = color_sensor.raw.clear;
  awb_color_sensor.raw.wideband = color_sensor.raw.wideband;
  awb_color_sensor.raw.ir_ratio = color_sensor.raw.ir_ratio;
  awb_color_sensor.raw.x        = color_sensor.raw.x;
  awb_color_sensor.raw.y        = color_sensor.raw.y;
  awb_color_sensor.raw.lux      = color_sensor.raw.lux;

  return 0;
}

bool AwbMgrAdapt::OfflineSyncAwbMain(uint32_t idx,
                        const uint32_t& request_number,
                        mtk::hal3a::mtk_sync_mgr_awb_data& r_sync3a_awb_data) {
  // Need
  // 1. Master/Slaves index
  // 2. feature mode
  // 3. CCM
  mtk::hal3a::mtk_sync_mgr_awb_data awb_data = r_sync3a_awb_data;
  MY_LOGD("[%d]+ ReqNum(#%#x/#%d) feature_mode(%d)", idx,
    request_number, request_number, awb_data.feature_mode);
  syncawb_mgr_awb_data sync_awb_data = {};
  sync_awb_data.master_idx = awb_data.master_idx;
  if (awb_data.awb_master_idx == -1) {
    sync_awb_data.awb_master_idx = awb_data.master_idx;
  } else {
    MY_LOGD("awb_master_idx is set to be %d", awb_data.awb_master_idx);
    sync_awb_data.awb_master_idx = awb_data.awb_master_idx;
  }
  sync_awb_data.sync_mode = awb_data.sync2a_mode;
  sync_awb_data.fov_align_result = awb_data.fov_result;
  sync_awb_data.off_sync_hint = awb_data.sync3a_scenario;
  sync_awb_data.low_fps_hint = (MTK_MULTICAM_LOW_FPS_ON == awb_data.low_fps ||
    MTK_MULTICAM_LOW_FPS_TRANSISTION_HIGH_TO_LOW  == awb_data.low_fps)
    ? (1) : (0);
  if (awb_data.feature_mode == mtk::hal3a::kMULTI_CAM_FEATURE_MODE_VSDOF) {
    MY_LOGD("[%d] feature_mode = VSDOF, skip CCT sync", idx);
    return 0;
  }
  switch (awb_data.feature_mode) {
    case mtk::hal3a::kMULTI_CAM_FEATURE_MODE_VSDOF:
      sync_awb_data.feature_type = DUAL_CAM_FEATURE_VSDOF;
      break;
    case mtk::hal3a::kMULTI_CAM_FEATURE_MODE_DENOISE:
      sync_awb_data.feature_type = DUAL_CAM_FEATURE_BAYER_MONO;
      break;
    case mtk::hal3a::kMULTI_CAM_FEATURE_MODE_ZOOM:
      sync_awb_data.feature_type = DUAL_CAM_FEATURE_WIDE_TELE;
      break;
  }

  // sync awb mgr
  sync_awb_data.v_slave_idx.clear();
  for (uint32_t i = 0; i < awb_data.v_slave_idx.size(); i++) {
    uint32_t local_sensor_idx = awb_data.v_slave_idx[i];
    if (local_sensor_idx == awb_data.awb_master_idx) {
      sync_awb_data.v_slave_idx.push_back(awb_data.master_idx);
    } else {
      sync_awb_data.v_slave_idx.push_back(local_sensor_idx);
    }
  }
  #ifdef STTPLATFORM_ISP7S
  MRESULT ret __attribute__((unused)) =
    m_awb_sync_mgr->main(idx,
      reinterpret_cast<const syncawb_mgr_awb_data*>(&sync_awb_data));
  #else
    MRESULT ret __attribute__((unused)) =
    m_awb_sync_mgr->
      main(reinterpret_cast<const syncawb_mgr_awb_data*>(&sync_awb_data));
  #endif

  MY_LOGD("[%d]- ReqNum(#%#x/#%d) scenario(%d)", idx, request_number,
           request_number, sync_awb_data.off_sync_hint);
  return ret;
}
