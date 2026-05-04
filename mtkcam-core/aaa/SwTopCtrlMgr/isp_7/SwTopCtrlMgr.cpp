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

#define LOG_TAG "sw_top_control_mgr"

#include <aaa/SwTopCtrlMgr/isp_7/SwTopCtrlMgr.h>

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
#include <private/aaa_utils.h>
#include <array>
#include <deque>
#include <memory>
#include <vector>
#include <string>
#include <utility>
#include <algorithm>

// DB
#include "SQLiteModule/sqlitemod_CFunction.h"
#include "SQLiteModule/sqlitemod_Handle.h"

namespace NSIspTuning {
#define MY_INST mtk::isphal::INST_T<SwTopCtrlMgr>
  static std::array<MY_INST, SENSOR_IDX_MAX> gMultiton;

static int char2Int(const char* input) {
  std::stringstream ss;
  ss << input;
  int output = 0;
  ss >> output;
  return output;
}

struct INST_DB_T {
  std::once_flag onceFlag;
  sqlitemod_SQLCHandle* handle_parameter;
};

static INST_DB_T gTopControl;

SwTopCtrlMgr* SwTopCtrlMgr::getInstance(uint32_t const sensor_idx) {
  if (sensor_idx >= SENSOR_IDX_MAX) {
    MTKISPHAL_LOGE("[%s] Unsupport sensor Index: %d\n", __FUNCTION__,
                   sensor_idx);
    return NULL;
  }

  //
  MY_INST& rSingleton = gMultiton[0];

  if (rSingleton.instance.get() != nullptr) {
    return rSingleton.instance.get();
  } else {
    std::call_once(rSingleton.onceFlag, [&] {
      CAM_TRACE_NAME("SWTopCtrlMgr_Constructor");
      rSingleton.instance = std::make_unique<SwTopCtrlMgr>(sensor_idx);
    });
    return rSingleton.instance.get();
  }
}

SwTopCtrlMgr::SwTopCtrlMgr(uint32_t const sensor_idx)
    : m_sensor_idx(sensor_idx)
    , m_debugEnable(false) {
  MTKISPHAL_LOGD("[%s] contructor", __FUNCTION__);
  this->init();
}

SwTopCtrlMgr::~SwTopCtrlMgr() {}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#define top_control_hash_factor_max 8

static void
compareRawData(const sw_top_control_dimension& input,
               const sw_top_control_dimension& raw_data,
               bool& raw_data_found) {
    int count = 0;
    raw_data_found = true;

    for (auto &elem : raw_data.query) {
        if ((static_cast<int>(elem) >= 0) &&
          (static_cast<int>(elem) != input.query[count])) {
            raw_data_found = false;
            break;
        }
        count++;
    }
    return;
}

int
SwTopCtrlMgr::searchReplaceKey(
              sw_top_control_dimension& input,
              SW_TOP_DB_MODULE module) {
  int ret = -1;
  bool hash_hit = false;
  bool raw_data_found = true;

  uint64_t qry_hash = 0;
  int i = 0;

  for (auto &elem : input.query) {
      CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_TUNING_UTIL_REQUEST,
          i < top_control_hash_factor_max,
          "[%s] hash function is designed for %d factor",
          __FUNCTION__, i);

      qry_hash +=
        static_cast<uint64_t>(elem) << (i*top_control_hash_factor_max);
      i++;
  }

  std::lock_guard<std::mutex> _l(m_lock);
  auto it = QRY2Result[module].find(qry_hash);
  if (it != QRY2Result[module].end()) {
      // hash already in QRY2Result
      ret = QRY2Result[module][qry_hash];
      hash_hit = true;
  } else {
    for (int row = 0; row < mapping_raw_data[module].size(); row++) {
      raw_data_found = true;

      // compare with input key
      compareRawData(input,
          mapping_raw_data[module][row].first,
          raw_data_found);

      // compare done
      if (raw_data_found) {
          ret = QRY2Result[module][qry_hash]
            = mapping_raw_data[module][row].second;
          break;
      }
    }
  }

  return ret;
}


void
SwTopCtrlMgr::getCtrl(void* p_out,
      int /* data_size */, SW_TOP_DB_MODULE module,
      const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& input) {
  sw_top_control_dimension tuning_mapping(input);
  int data_row = -1;

  data_row =
    searchReplaceKey(tuning_mapping, module);

  if (data_row >= 0) {
    auto it = top_ctrl_data[module][data_row];
    std::copy(it.begin(), it.end(),  reinterpret_cast<int*>(p_out));
  } else {
    auto it = top_ctrl_data[module][0];
    std::copy(it.begin(), it.end(), reinterpret_cast<int*>(p_out));
  }

  MTKISPHAL_LOGD_IF(m_debugEnable,
                    "module [%s] [%d][%d][%d][%d][%d]{%d} = %d",
                    strSwTopcontrol[module], tuning_mapping.query[0],
                    tuning_mapping.query[1],
                    tuning_mapping.query[2],
                    tuning_mapping.query[3],
                    tuning_mapping.query[4],
                    tuning_mapping.query[5],
                    data_row);
  return;
}

bool
SwTopCtrlMgr::init() {
  m_debugEnable = mtk::isphal::FORCE_GET_PROP("vendor.swtop.control.debug",
                                    0);  // 0: enable, 1: disable
  MTKISPHAL_LOGD("[%s] init +", __FUNCTION__);

  INST_DB_T& gTopHandle = gTopControl;
  std::string ab_sw_top_ctrl_db_path
      (std::string(NSIspTuning::IspTuningCustom::GET_CAMERA_DB_PATH()) +
        "/DataSet/SQLiteModule/db/sw_top_control_data.db");
  int err = sqlitemod_sqlchandle_allocate(&gTopHandle.handle_parameter,
                                          ab_sw_top_ctrl_db_path.c_str());
  MTKISPHAL_LOGD("[%s] read sw_top_control_data.db: %s",
                   __FUNCTION__, ab_sw_top_ctrl_db_path.c_str());
  if (err) {
    MTKISPHAL_LOGE("[%s] sw top control db allocate fail error(%d)",
      __FUNCTION__, err);
  }

  // db data
  for (int module = 0; module < F_SW_TOP_DB_MODULE_NUM; module++) {
    sqlitemod_SQLTable data_info{};
    err = sqlitemod_sqlchandle_execute(gTopHandle.handle_parameter,
            strSwCtrlCmd[module], &data_info);

    if (err) {
      MTKISPHAL_LOGE("[%s] sw top control db query fail err(%d)",
        __FUNCTION__, err);
    } else {
      int rows = data_info.rows;
      int cols = data_info.cols;
      MTKISPHAL_LOGD_IF(m_debugEnable,
        "[%s] parse top control db data (r,c) = (%d, %d)",
        __FUNCTION__, rows, cols);

      for (int i = 0; i < rows; i++) {
        std::vector<int> row_data(cols, 0);
        char top_result[2048] = {};
        size_t len = 0;

        for (int j = 0; j < cols; j++) {
          row_data[j] = char2Int(data_info.data[i * cols + j].data);

          if (m_debugEnable) {
           len += snprintf(top_result + len, sizeof(top_result) - len,
           " %s:(%d)",
           strSwTopcontrol[j],
           row_data[j]);
          }
        }
       top_ctrl_data[module].push_back(row_data);
      }
    }
  }

// db data mapping
  for (int module = 0; module < F_SW_TOP_DB_MODULE_NUM; module++) {
    sqlitemod_SQLTable mapping_table{};
    err = sqlitemod_sqlchandle_execute(gTopHandle.handle_parameter,
            strSwCtrlDimCmd[module], &mapping_table);

    if (err) {
       MTKISPHAL_LOGE("[%s] module:%d, sw mapping table read error(%d)",
       __FUNCTION__, module, err);
    } else {
      sw_top_control_dimension tuning_mapping;

      int mapping_table_rows = mapping_table.rows;
      int mapping_table_cols = mapping_table.cols;

      MTKISPHAL_LOGD_IF(m_debugEnable, "[%s] module:%d, mapping table (%d, %d)",
      __FUNCTION__, mapping_table_rows, mapping_table_cols, module);


      for (int i = 0; i < mapping_table_rows; i++) {
          char top_result[2048] = {};
          size_t len = 0;
          int data_id =
            char2Int(mapping_table.data[
            i * mapping_table_cols + SW_TOP_DIM_NUM].data);

          if (data_id < 0)
              continue;

          for (int dim = 0; dim < SW_TOP_DIM_NUM; dim++) {
            tuning_mapping.query[dim] =
              char2Int(
              mapping_table.data[
              i * mapping_table_cols + dim].data);

              if (m_debugEnable) {
                 len += snprintf(top_result + len, sizeof(top_result) - len,
                 "[%d]",
                 tuning_mapping.query[dim]);
              }
          }

          MTKISPHAL_LOGD_IF(m_debugEnable,
            "[%s] tbl %s = %d",
            __FUNCTION__,
            top_result,
            data_id);

          mapping_raw_data[module].push_front(
              std::pair<sw_top_control_dimension, int> (
              tuning_mapping, data_id));
      }
    }
  }

  MTKISPHAL_LOGD("[%s] init -", __FUNCTION__);
  return true;
}

};  // namespace NSIspTuning

