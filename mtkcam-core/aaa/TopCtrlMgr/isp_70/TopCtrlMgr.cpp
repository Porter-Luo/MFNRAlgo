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

#define LOG_TAG "top_control_mgr"

#include <aaa/TopCtrlMgr/isp_70/TopCtrlMgr.h>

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
#include <vector>
#include <string>
#include <utility>

namespace NSIspTuning {
typedef std::pair<size_t, uint64_t> instance_key;

struct instance_struct {
  std::mutex instance_lock;
  std::weak_ptr<TopCtrlMgr> instance;
};

struct my_hash {
  std::size_t operator()(const instance_key& ins) const {
    return ins.first ^ ins.second;
  }
};

static std::
    unordered_map<instance_key, instance_struct, my_hash>
        gMultiton;
static std::mutex g_multiton_lock;

#define ISP_FEATURE_MAPPING_SQL \
      ("SELECT FeatureID,ALGFeature_ID " \
      "FROM FeatureInfo ORDER BY FeatureID")

struct INST_DB_T {
  std::once_flag onceFlag;
  sqlitemod_SQLCHandle* handle_parameter;
};

static INST_DB_T gTopControl;

std::shared_ptr<TopCtrlMgr>
TopCtrlMgr::getInstance(uint32_t const sensor_idx,
                                             uint64_t user_id) {
  instance_struct* singleton = nullptr;
  {
    std::lock_guard<std::mutex> lock(g_multiton_lock);

    singleton = &gMultiton[std::make_pair(sensor_idx, user_id)];
  }

  std::shared_ptr<TopCtrlMgr> topCtrolInstance = nullptr;

  {
    std::lock_guard<std::mutex> lock(singleton->instance_lock);

    topCtrolInstance = singleton->instance.lock();

    if (topCtrolInstance.get() == nullptr) {
      topCtrolInstance = std::make_shared<TopCtrlMgr>(
          (int32_t const)sensor_idx, user_id);
      {
        std::lock_guard<std::mutex> lock(g_multiton_lock);

        gMultiton[std::make_pair(sensor_idx, user_id)].instance =
            topCtrolInstance;
      }

      MTKISPHAL_LOGD(
          "[%s] allocate instance for idx %u, "
          "user id %lu, addr (%p)",
          __FUNCTION__, sensor_idx, user_id, topCtrolInstance.get());
    } else {
      MTKISPHAL_LOGD("[%s] get idx %u, user id %lu, addr (%p)", __FUNCTION__,
                     sensor_idx, user_id, topCtrolInstance.get());
    }
  }

  return topCtrolInstance;
}

TopCtrlMgr::TopCtrlMgr(uint32_t const sensor_idx, uint64_t user_id)
    : m_sensor_idx(sensor_idx)
    , m_user_id(user_id)
    , m_debugEnable(false)
    , QRY2Result(TOP_LRU_CACHE_BUFFER_SIZE) {
  MTKISPHAL_LOGD("[%s] contructor. sensor_idx %u user_id %lu",
                 __FUNCTION__, m_sensor_idx, m_user_id);
  this->init();
}

TopCtrlMgr::~TopCtrlMgr() {
  MTKISPHAL_LOGD("[%s] destructor. sensor_idx %u user_id %lu",
                 __FUNCTION__, m_sensor_idx, m_user_id);
  top_control_dataprovider = nullptr;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void*
TopCtrlMgr::getControl() {
  return top_control_dataprovider->getControl();
}

static void
compareRawData(const top_control_dimension& input,
               const top_control_dimension& raw_data,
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
TopCtrlMgr::searchReplaceKey(top_control_dimension& input) {
  int ret = -1;
  bool raw_data_found = true;
  std::shared_ptr<int> search_result = nullptr;

  {
    std::lock_guard<std::mutex> _l(m_lock);
    search_result = QRY2Result.get(input);
    if (search_result) {
      ret = *search_result.get();
    }
  }

  if (!search_result) {
    auto mapping_raw_data =
      top_control_dataprovider->get_mapping_raw_data();

    for (int row = 0; row < (*mapping_raw_data).size(); row++) {
      raw_data_found = true;

      // compare with input key
      compareRawData(input,
          (*mapping_raw_data)[row].first,
          raw_data_found);

      // compare done
      if (raw_data_found) {
        {
          std::lock_guard<std::mutex> _l(m_lock);
          QRY2Result.put(input,
            (*mapping_raw_data)[row].second);
        }
        ret = (*mapping_raw_data)[row].second;
        break;
      }
    }
  }

  return ret;
}
int TopCtrlMgr::getDataId(int row) {
    int data_id = -1;
    auto row_2_id_mapping_table =
      top_control_dataprovider->get_row_2_id_mapping_table();
    auto _it = row_2_id_mapping_table->find(row);
    if (_it != row_2_id_mapping_table->end()) {
        data_id = (*row_2_id_mapping_table)[row];
    }
    return data_id;
}

int
TopCtrlMgr::getIndex(CAM_IDX_QRY_COMB_ISP7* input) {
  CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
      input != NULL,
      "[%s] top_control_dimension is NULL",
      __FUNCTION__);

  int data_id, data_row = -1;

  auto feature_mapping_map =
    top_control_dataprovider->get_feature_mapping_map();

  if (feature_mapping_map == nullptr) {
    MTKISPHAL_LOGE("[%s] feature_mapping_map is null", __FUNCTION__);
  } else {
    auto&& _itr = (*feature_mapping_map).find(input->eFeature);

    CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
        _itr != (*feature_mapping_map).end(),
        "[%s] ALGO feature not found in isp_info DB, ATMs feature(%d)",
        __FUNCTION__,
        input->eFeature);

    int algo_feature = _itr->second;
    top_control_dimension tuning_mapping(*input, algo_feature);

    data_row = data_id =
      searchReplaceKey(tuning_mapping);

    if (data_id >= 0) {
      auto id_2_row_mapping_table =
        top_control_dataprovider->get_id_2_row_mapping_table();

      auto _it = id_2_row_mapping_table->find(data_id);
      if (_it != id_2_row_mapping_table->end()) {
          data_row = (*id_2_row_mapping_table)[data_id];
      }

      if (m_debugEnable) {
        char top_result[2048] = {};
        size_t len = 0;

        len += snprintf(top_result + len, sizeof(top_result) - len,
          "%s data_id = %d, data_row = %d,",
          tuning_mapping.to_string(input->eFeature).c_str(),
          data_id, data_row);

        auto top_ctrl_data = reinterpret_cast<NSIspTuning::top_ctrl_db*>(
          top_control_dataprovider->getControl());

        if (data_row >= 0) {
          for (int module = 0; module < F_TOP_DB_MODULE_NUM; module++) {
            bool enable = top_ctrl_data[data_row].test(module);
            if (module < F_TOP_DB_MODULE_NUM &&
              top_ctrl_data[data_row].test(module)) {
                len +=
                  snprintf(top_result + len, sizeof(top_result) - len,
                  " %s:(%d)", strTopcontrol[module], enable);
              }
          }
        } else {
          len +=
            snprintf(top_result + len, sizeof(top_result) - len,
            " data not found");
        }

        MTKISPHAL_LOGD("%s", top_result);
      }
    }

    CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_TUNING_UTIL_BASIC,
      data_row >= 0,
      "[%s] TOP control not found in DB, [%d]%s",
      __FUNCTION__,
      algo_feature,
      tuning_mapping.to_string(input->eFeature).c_str());
  }

  return data_row;
}

bool
TopCtrlMgr::init() {
  m_debugEnable = mtk::isphal::FORCE_GET_PROP("vendor.top.control.debug",
                                    0);  // 0: enable, 1: disable
  MTKISPHAL_LOGD("[%s] init +", __FUNCTION__);

  int new_buffer_size = -1;
  new_buffer_size =
    mtk::isphal::FORCE_GET_PROP("vendor.debug.topctrl.buffer_size", -1);

  if (new_buffer_size != -1) {
    MTKISPHAL_LOGD("Reset TOP LRU Cache buffer size(%d)", new_buffer_size);
    QRY2Result.resetBufferSize(new_buffer_size);
  }

  top_control_dataprovider =
    TopCtrlDataProvider::getInstance();

  MTKISPHAL_LOGD("[%s] init -", __FUNCTION__);
  return true;
}

};  // namespace NSIspTuning

