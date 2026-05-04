/********************************************************************************************
 *     Copyright [2020] <MediaTek>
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

#define LOG_TAG "top_control_data_provider_mgr"

#include <aaa/TopCtrlMgr/isp_70/TopCtrlProvider.h>

// utils
#include <aaa_types.h>
#include <isphal/utils/InstanceTemplate.h>
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOG
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <aaa_trace.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <array>
#include <deque>
#include <memory>
#include <vector>
#include <string>
#include <utility>

namespace NSIspTuning {

template <typename T>
struct INST_FOR_TCP_T {
  bool load_db = false;
  std::once_flag onceFlag;
  std::mutex instance_lock;
  std::shared_ptr<T> instance;
};

#define MY_INST INST_FOR_TCP_T<TopCtrlDataProvider>
static MY_INST gTopControlProvider;
static std::mutex g_singleton_lock_tcp;

#define ISP_FEATURE_MAPPING_SQL \
      ("SELECT FeatureID,ALGFeature_ID " \
      "FROM FeatureInfo ORDER BY FeatureID")

std::shared_ptr<TopCtrlDataProvider>
TopCtrlDataProvider::getInstance() {
  std::lock_guard<std::mutex> lock(g_singleton_lock_tcp);

  if (gTopControlProvider.instance.get() == nullptr) {
    CAM_TRACE_NAME("TopCtrlMgr_Constructor");
    gTopControlProvider.instance =
                          std::make_shared<TopCtrlDataProvider>();
  }
  return gTopControlProvider.instance;
}

TopCtrlDataProvider::TopCtrlDataProvider() {
  MTKISPHAL_LOGD("constructor for addr (%p)", this);
  this->init();
}

TopCtrlDataProvider::~TopCtrlDataProvider() {
  MTKISPHAL_LOGD("destructor for addr (%p)", this);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void*
TopCtrlDataProvider::getControl() {
  return top_ctrl_data.data();
}

top_ctrl_feature_map* TopCtrlDataProvider::get_feature_mapping_map() {
  return &feature_mapping_map;
}

top_ctrl_mapping_db* TopCtrlDataProvider::get_mapping_raw_data() {
  return &mapping_raw_data;
}

top_ctrl_id_2_row_data* TopCtrlDataProvider::get_id_2_row_mapping_table() {
  return &id_2_row_mapping_table;
}

top_ctrl_row_2_id_data* TopCtrlDataProvider::get_row_2_id_mapping_table() {
  return &row_2_id_mapping_table;
}

bool
TopCtrlDataProvider::init() {
  m_debugEnable = mtk::isphal::FORCE_GET_PROP("vendor.top.control.debug",
                                    0);  // 0: enable, 1: disable
  MTKISPHAL_LOGD("[%s] init +", __FUNCTION__);

  top_control_dimension tuning_mapping;
  {
    sqlitemod_SQLCHandle* gTopHandle = nullptr;
    std::string ab_top_ctrl_db_path
      (std::string(NSIspTuning::IspTuningCustom::GET_CAMERA_DB_PATH()) +
        "/DataSet/SQLiteModule/db/top_control_data.db");
    int err = sqlitemod_sqlchandle_allocate(&gTopHandle,
                ab_top_ctrl_db_path.c_str());
    MTKISPHAL_LOGD("[%s] read top_control_data.db: %s",
                   __FUNCTION__, ab_top_ctrl_db_path.c_str());
    if (err) {
      MTKISPHAL_LOGE("[%s] top control db allocate fail error(%d)",
        __FUNCTION__, err);
    }

// data id for debug purpose
#define ISP_TOP_DB_DATAID_SQL "SELECT DataID " \
      "FROM top_control_data ORDER BY DataID"

    sqlitemod_SQLTable data_id_info{};
    err = sqlitemod_sqlchandle_execute(gTopHandle,
            ISP_TOP_DB_DATAID_SQL, &data_id_info);

    if (err) {
      MTKISPHAL_LOGE("[%s] data id query fail err(%d)",
        __FUNCTION__, err);
    } else {
      int rows = data_id_info.rows;

      for (int i = 0; i < rows; i++) {
          int data_id = char2Int(data_id_info.data[i].data);
          id_2_row_mapping_table[data_id] = i;
          row_2_id_mapping_table[i] = data_id;
      }
    }

    sqlitemod_SQLTable data_info{};
    err = sqlitemod_sqlchandle_execute(gTopHandle,
            ISP_TOP_DB_MODULE_SQL, &data_info);

// db data
    if (err) {
      MTKISPHAL_LOGE("[%s] top control db query fail err(%d)",
        __FUNCTION__, err);
    } else {
      int rows = data_info.rows;
      int cols = data_info.cols;
      MTKISPHAL_LOGD_IF(m_debugEnable,
        "[%s] parse top control db data (r,c) = (%d, %d)",
        __FUNCTION__, rows, cols);

      for (int i = 0; i < rows; i++) {
        top_ctrl_db row_data;
        char top_result[2048] = {};
        size_t len = 0;

        for (int j = 0; j < cols; j++) {
          int module_enable = char2Int(data_info.data[i * cols + j].data);
          if (module_enable < 0) {
            row_data.set(j, 0);
          } else {
            row_data.set(j, module_enable);
          }

          if (m_debugEnable && row_data.test(j)) {
           len += snprintf(top_result + len, sizeof(top_result) - len,
           " %s:(%d)",
           strTopcontrol[j],
           row_data.test(j));
          }
        }

        if (m_debugEnable) {
          auto it = row_2_id_mapping_table.find(i);
          int data_id = i;
          if (it != row_2_id_mapping_table.end()) {
              data_id = row_2_id_mapping_table[i];
          }
          MTKISPHAL_LOGD(
            "[%s] db data id(%d) (%s)",
            __FUNCTION__, data_id, top_result);
        }
        top_ctrl_data.push_back(row_data);
      }
    }

// feature mapping
#define ISP_INFO_DB_PATH \
      ("/DataSet/SQLiteModule/db/tuning_DB/ISP_info.db")

    sqlitemod_SQLCHandle* handle_isp_info = nullptr;
    std::string ab_isp_info_db_path
      (std::string(NSIspTuning::IspTuningCustom::GET_CAMERA_DB_PATH()) +
        ISP_INFO_DB_PATH);
    err = sqlitemod_sqlchandle_allocate(&handle_isp_info,
                                        ab_isp_info_db_path.c_str());
    MTKISPHAL_LOGD("[%s] read ISP_info.db: %s",
                   __FUNCTION__, ab_isp_info_db_path.c_str());
    if (err) {
      MTKISPHAL_LOGE("[%s] db allocate fail err(%d) path(%s)",
               __FUNCTION__, err, ab_isp_info_db_path.c_str());
      return false;
    }

    sqlitemod_SQLTable feature_mapping{};
    err = sqlitemod_sqlchandle_execute(
      handle_isp_info, ISP_FEATURE_MAPPING_SQL, &feature_mapping);

    if (err) {
      MTKISPHAL_LOGE("[%s] mapping table read error(%d)",
        __FUNCTION__, err);
    } else {
      MTKISPHAL_LOGD_IF(m_debugEnable,
        "[%s] mapping table", __FUNCTION__);
      int feature_mapping_rows = feature_mapping.rows;
      int feature_mapping_cols = feature_mapping.cols;

      MTKISPHAL_LOGD_IF(m_debugEnable,
        "[%s] mapping table (r,c) = (%d, %d)",
        __FUNCTION__, feature_mapping_rows, feature_mapping_cols);

      for (int i = 0; i < feature_mapping_rows; i++) {
          int atms_feature =
            char2Int(feature_mapping.data[i * feature_mapping_cols + 0].data);
          int alg_feature =
            char2Int(feature_mapping.data[i * feature_mapping_cols + 1].data);
          MTKISPHAL_LOGD_IF(m_debugEnable,
            "[%s] mapping table (atm,algo) = (%d, %d)",
            __FUNCTION__, atms_feature, alg_feature);

          feature_mapping_map.insert(
            std::pair<int, int> (
              atms_feature, alg_feature));
      }
    }

// db data mapping
    sqlitemod_SQLTable mapping_table{};
    err = sqlitemod_sqlchandle_execute(gTopHandle,
            ISP_TOP_CONTROL_MAPPING_SQL, &mapping_table);

    if (err) {
       MTKISPHAL_LOGE("[%s] mapping table read error(%d)",
       __FUNCTION__, err);
    } else {
      int mapping_table_rows = mapping_table.rows;
      int mapping_table_cols = mapping_table.cols;

      MTKISPHAL_LOGD_IF(m_debugEnable, "[%s] mapping table (%d, %d)",
      __FUNCTION__, mapping_table_rows, mapping_table_cols);


      for (int i = 0; i < mapping_table_rows; i++) {
          int data_id =
            char2Int(mapping_table.data[
              i * mapping_table_cols + top_control_hash_factor].data);

          if (data_id < 0)
              continue;

          tuning_mapping.set(&mapping_table, mapping_table_cols, i);

          if (tuning_mapping.feature < 0 || tuning_mapping.stage < 0) {
              MTKISPHAL_LOGW("[%s] feature or stage can not dont care",
              __FUNCTION__);
              continue;
          }

          MTKISPHAL_LOGD_IF(m_debugEnable,
            "[%s] tbl%s = %d",
            __FUNCTION__,
            tuning_mapping.to_string().c_str(),
            data_id);

          mapping_raw_data.push_front(
              std::pair<top_control_dimension, int> (
              tuning_mapping, data_id));
      }
    }
    sqlitemod_sqlchandle_deallocate(&handle_isp_info);
    sqlitemod_sqlchandle_deallocate(&gTopHandle);
  }
  MTKISPHAL_LOGD("[%s] init -", __FUNCTION__);
  return true;
}

void TopCtrlDataProvider::releaseTopCtrlDB() {
  std::lock_guard<std::mutex> lock(g_singleton_lock_tcp);

  if (gTopControlProvider.instance.get()) {
    gTopControlProvider.instance = nullptr;
    MTKISPHAL_LOGD("[DB_Debug] Top Control DB has been reset.");
    gTopControlProvider.instance =
                    std::make_shared<TopCtrlDataProvider>();
  } else {
    MTKISPHAL_LOGE("[DB_Debug] Top Control DB Not initialized");
  }
  return;
}


};  // namespace NSIspTuning

