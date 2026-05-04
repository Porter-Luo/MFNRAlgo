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

#define LOG_TAG "tuning_cache_mgr"

// utils
#include <aaa/TuningCacheMgr/isp_7sp/TuningCacheMgr.h>
#include <aaa_types.h>
#include <isphal/utils/InstanceTemplate.h>
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOG
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <Log_util.h>

#include <aaa_trace.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <private/aaa_utils.h>
#include <array>
#include <deque>
#include <memory>
#include <string>
#include <vector>
#include <utility>
#include <unordered_map>
#include <list>

ITuningCacheMgr* ITuningCacheMgr::getInstance(MUINT32 i4SensorIdx,
                                              uint64_t user_id) {
  return TuningCacheMgr::getInstance(i4SensorIdx, user_id);
}

typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};

#define MY_INST mtk::isphal::INST_T<TuningCacheMgr>
static std::unordered_map<myIns, MY_INST, my_hash> gMultiton;
static std::mutex g_multiton_lock;

ITuningCacheMgr* TuningCacheMgr::getInstance(MINT32 i4SensorIdx,
                                             uint64_t user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);
  MY_INST& rSingleton = gMultiton[std::make_pair(i4SensorIdx, user_id)];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<TuningCacheMgr>(i4SensorIdx,
                                                           user_id);
  });
  return rSingleton.instance.get();
}

TuningCacheMgr::TuningCacheMgr(MINT32 i4SensorIdx, uint64_t /* user_id */)
    : m_sensor_index(i4SensorIdx),
      m_i4Debug(1),
      m_bEnable(true),
      m_module_depth(50),
      m_iso_perthousand(20) {
  HAL_LLSD0("Enter TuningCacheMgr");
  memset(&m_module_info, 0, sizeof(m_module_info));
  memset(&m_module_statistic, 0, sizeof(m_module_statistic));

  for (auto module = 0; module < kTuningCache_Module_NUM; ++module) {
    p_module_buffer[module] = NULL;
    m_buffer_deque[module].clear();
  }
  for (auto rule = 0; rule < kTuningCache_Rule_NUM; ++rule) {
    m_rule_record[rule].clear();
  }

  m_i4Debug = mtk::isphal::FORCE_GET_PROP("vendor.isp.cache.debug",
                                          0);  // 0: enable, 1: disable
  m_bEnable = mtk::isphal::FORCE_GET_PROP("vendor.isp.cache.enable",
                                          1);  // 0: enable, 1: disable
  m_force_lock = mtk::isphal::FORCE_GET_PROP("vendor.isp.cache.force.lock",
                                             0);  // 0: enable, 1: disable
  m_module_depth =
      mtk::isphal::FORCE_GET_PROP("vendor.isp.cache.buffer.depth", 50);
  m_iso_perthousand =
      mtk::isphal::FORCE_GET_PROP("vendor.isp.cache.iso.perthousand", 20);
  this->init();
}

TuningCacheMgr::~TuningCacheMgr() {
  HAL_LLSD0("Exit ~TuningCacheMgr");
  uninit();
}

bool TuningCacheMgr::init() {
  HAL_LLSD0("");
  this->module_info();
  this->eNumMapping();
  return true;
}

bool TuningCacheMgr::uninit() {
  HAL_LLSD0("");
  std::lock_guard<std::mutex> lock(m_Lock);

  for (auto rule = 0; rule < kTuningCache_Rule_NUM; ++rule) {
    m_module_record[rule].clear();
    m_rule_record[rule].clear();
  }

  for (auto module = 0; module < kTuningCache_Module_NUM; ++module) {
    if (p_module_buffer[module]) {
      MTKISPHAL_LOGD("[%s] module(%d) base ptr(%p)",
        __FUNCTION__, module, p_module_buffer[module]);

      free(p_module_buffer[module]);
      p_module_buffer[module] = NULL;
      m_buffer_deque[module].clear();
    }
  }
  return true;
}

bool TuningCacheMgr::searchCacheForRead(TUNING_CACHE_KEY_ARRAY* key_array,
                                  TUNING_CACHE_SYSTEM_INFO_T* p_system_info,
                                  TUNING_CACHE_OUT_T* p_output) {
{
  p_output->modules_for_read.reset();
  p_output->modules_for_write.reset();

  const bool disableCache = (!m_bEnable) || (key_array->cache_key_size == 0);
  if (disableCache) {
    HAL_LLSD2_IF(m_i4Debug,
        "Tuning Cache disabled, disableCache(%d), m_bEnable(%d), "
        "key_array.size(%d)",
        disableCache, m_bEnable, key_array->cache_key_size);
    return true;
  } else {
    HAL_LLSD2_IF(m_i4Debug, "");
  }
  std::lock_guard<std::mutex> lock(m_Lock);

  // pointer to deque with same rule group, consist with mutiple record
  // also keep status for each rule group, so search won't be duplicate
  std::deque<TUNING_CACHE_RECORD>* record_page[kTuningCache_Rule_NUM];
  bool rule_searched_status[kTuningCache_Rule_NUM] = {false};
  bool module_searched_status[kTuningCache_Module_NUM] = {false};

  for (int i = 0; i < key_array->cache_key_size; i++) {
    int module_in_array = key_array->key_array[i].module;
    ModuleInfo* pInfo = &(m_module_info[module_in_array]);
    if ((module_in_array >= 0) &&
      (module_in_array < kTuningCache_Module_NUM)) {
      while (m_buffer_deque[pInfo->module].empty()) {
        if (p_module_buffer[pInfo->module] != NULL) {
          recycle(key_array->key_array[i]);
          if ((pInfo->ruleGroup >= 0) &&
              (pInfo->ruleGroup < kTuningCache_Rule_NUM)) {
            record_page[pInfo->ruleGroup] = NULL;
          }
        } else {
          mallocateModuleBuffer(pInfo->module);
        }
      }
    }
  }

  // interate through each module
  for (int i = 0; i < key_array->cache_key_size; i++) {
    TUNING_CACHE_KEY_T* module_key = &key_array->key_array[i];
    ModuleInfo* pInfo = &(m_module_info[module_key->module]);
    if ((pInfo->module >= 0) && (pInfo->module < kTuningCache_Module_NUM)) {
      module_searched_status[pInfo->module] = true;
    }

    if ((module_key->module >= 0) &&
        (module_key->module < kTuningCache_Module_NUM) &&
        (pInfo->dataDepth != 0) &&
        ((pInfo->ruleGroup >= 0) &&
         (pInfo->ruleGroup < kTuningCache_Rule_NUM)) &&
        ((pInfo->module >= 0) && (pInfo->module < kTuningCache_Module_NUM))) {
      HAL_LLSD2_IF(m_i4Debug, "module(%d) rule(%d) nvram_index(%d)",
                   pInfo->module, pInfo->ruleGroup, module_key->nvram_index);

      // if this group has been searched, no need to check system info again
      if (pInfo->ruleGroup == kTuningCache_Rule_ALWAYS_CACHE) {
        std::deque<TUNING_CACHE_RECORD>::iterator record;
        for (record = m_module_record[pInfo->ruleGroup].begin();
            record != m_module_record[pInfo->ruleGroup].end(); ++record) {
          // check module nvram index
          if (checkBasic(record->key, *module_key,
                         record->system_info, *p_system_info)) {
            // cache hit
            setCacheResult(pInfo, p_output, true, record->buffer_addr);
            break;
          }
        }
      } else if (record_page[pInfo->ruleGroup] != NULL &&
          checkDependencyPass(pInfo, p_output, module_searched_status)) {
        std::deque<TUNING_CACHE_RECORD>* page = record_page[pInfo->ruleGroup];
        std::deque<TUNING_CACHE_RECORD>::iterator record;
        for (record = page->begin(); record != page->end(); ++record) {
          // check module nvram index
          if (checkBasic(record->key, *module_key,
                         record->system_info, *p_system_info)) {
            // cache hit
            setCacheResult(pInfo, p_output, true, record->buffer_addr);
            break;
          }
        }
      } else if (rule_searched_status[pInfo->ruleGroup]) {
        // rule group has been searched but no record found
        HAL_LLSD2_IF(m_i4Debug,
            "module(%d) rule(%d) rule searched, no record page found",
            pInfo->module, pInfo->ruleGroup);
      } else {
        // first time search, after search, status set to true, so next module
        // won't repeat same search
        rule_searched_status[pInfo->ruleGroup] = true;
        HAL_LLSD2_IF(m_i4Debug,
            "module(%d) rule(%d) first time search empty(%d)",
            pInfo->module, pInfo->ruleGroup,
            m_rule_record[pInfo->ruleGroup].empty());

        int rule_group = pInfo->ruleGroup;

        for (auto it = m_rule_record[rule_group].begin();
          it != m_rule_record[rule_group].end(); ++it) {
          RULE_RECORD_DEQUE& deque_for_search = *it;
          if (this->checkFunc[rule_group](
                  deque_for_search[0].system_info,
                  *p_system_info) ||
              m_force_lock) {
            for (int j = 0; j < deque_for_search.size(); j++) {
              // check module nvram index
              if (checkBasic(deque_for_search[j].key,
                             *module_key,
                             deque_for_search[j].system_info,
                             *p_system_info)) {
                // cache hit
                setCacheResult(pInfo, p_output, true,
                               deque_for_search[j].buffer_addr);
                break;
              }
            }

            // record vector begin so next module do not search again
            m_rule_record[rule_group].splice(
              m_rule_record[rule_group].begin(), m_rule_record[rule_group], it);

            record_page[pInfo->ruleGroup] =
                &*(m_rule_record[rule_group].begin());
            HAL_LLSD2_IF(m_i4Debug,
                "module(%d) rule group found, record_page(%p)",
                pInfo->module, record_page[pInfo->ruleGroup]);
            break;
          }
        }
      }

      if (!p_output->modules_for_read.test(pInfo->module)) {
        void* cache_buffer_addr = NULL;

        {
          while (m_buffer_deque[pInfo->module].empty()) {
            if (p_module_buffer[pInfo->module] != NULL) {
              recycle(key_array->key_array[i]);
              if ((pInfo->ruleGroup >= 0) &&
                  (pInfo->ruleGroup < kTuningCache_Rule_NUM)) {
                record_page[pInfo->ruleGroup] = NULL;
              }
            }
          }

          if (!m_buffer_deque[pInfo->module].empty()) {
            cache_buffer_addr = m_buffer_deque[pInfo->module][0];
            m_buffer_deque[pInfo->module].pop_front();
          } else {
            // does not expect to happened!
            HAL_LLSD2_IF(m_i4Debug, "m_buffer_deque (%d) empty", pInfo->module);
            while (m_buffer_deque[pInfo->module].empty()) {
              recycle(*module_key);
              record_page[pInfo->ruleGroup] = NULL;
            }
          }
        }


        if (cache_buffer_addr) {
          TUNING_CACHE_RECORD record_for_insert = {};
          record_for_insert.key = *(module_key);
          record_for_insert.system_info = *p_system_info;
          record_for_insert.buffer_addr = cache_buffer_addr;

          if (pInfo->ruleGroup == kTuningCache_Rule_ALWAYS_CACHE) {
            m_module_record[pInfo->ruleGroup].push_back(record_for_insert);
            HAL_LLSD2_IF(m_i4Debug, "push new record to module deque, addr(%p",
                         cache_buffer_addr);
          } else if (record_page[pInfo->ruleGroup]) {
            record_page[pInfo->ruleGroup]->push_back(record_for_insert);
            HAL_LLSD2_IF(m_i4Debug, "push new record to exist deque, addr(%p)",
                         cache_buffer_addr);
          } else {
            RULE_RECORD_DEQUE new_deque_for_record;
            new_deque_for_record.push_back(record_for_insert);
            m_rule_record[pInfo->ruleGroup].push_back(new_deque_for_record);
            record_page[pInfo->ruleGroup] =
                &*(m_rule_record[pInfo->ruleGroup].rbegin());
            HAL_LLSD2_IF(m_i4Debug, "push new record to new deque, addr(%p",
                         cache_buffer_addr);
          }
        }
        setCacheResult(pInfo, p_output, false, cache_buffer_addr);
      }
    }
  }

  return true;
}
}

bool TuningCacheMgr::searchCacheForRead(
    std::deque<TUNING_CACHE_KEY_T>& key_deque,
    TUNING_CACHE_SYSTEM_INFO_T* p_system_info,
    TUNING_CACHE_OUT_T* p_output) {
  p_output->modules_for_read.reset();
  p_output->modules_for_write.reset();

  const bool disableCache = (!m_bEnable) || (0 == key_deque.size());
  if (disableCache) {
    HAL_LLSD2_IF(m_i4Debug,
        "Tuning Cache disabled, disableCache(%d), m_bEnable(%d), "
        "key_deque.size(%lu)",
        disableCache, m_bEnable, key_deque.size());
    return true;
  } else {
    HAL_LLSD2_IF(m_i4Debug, "");
  }
  std::lock_guard<std::mutex> lock(m_Lock);

  // pointer to deque with same rule group, consist with mutiple record
  // also keep status for each rule group, so search won't be duplicate
  std::deque<TUNING_CACHE_RECORD>* record_page[kTuningCache_Rule_NUM];
  bool rule_searched_status[kTuningCache_Rule_NUM] = {false};
  bool module_searched_status[kTuningCache_Module_NUM] = {false};

  std::deque<TUNING_CACHE_KEY_T>::iterator it;
  for (it = key_deque.begin(); it != key_deque.end(); ++it) {
    TUNING_CACHE_KEY_T* module_key = &*it;
    ModuleInfo* pInfo = &(m_module_info[it->module]);
    if ((pInfo->module >= 0) && (pInfo->module < kTuningCache_Module_NUM)) {
      while (m_buffer_deque[pInfo->module].empty()) {
        if (p_module_buffer[pInfo->module] != NULL) {
          recycle(*module_key);
          if ((pInfo->ruleGroup >= 0) &&
              (pInfo->ruleGroup < kTuningCache_Rule_NUM)) {
            record_page[pInfo->ruleGroup] = NULL;
          }
        } else {
          mallocateModuleBuffer(pInfo->module);
        }
      }
    }
  }

  // interate through each module
  for (it = key_deque.begin(); it != key_deque.end(); ++it) {
    TUNING_CACHE_KEY_T* module_key = &*it;
    ModuleInfo* pInfo = &(m_module_info[it->module]);
    if ((pInfo->module >= 0) && (pInfo->module < kTuningCache_Module_NUM)) {
      module_searched_status[pInfo->module] = true;
    }

    if ((module_key->module >= 0) &&
        (module_key->module < kTuningCache_Module_NUM) &&
        (pInfo->dataDepth != 0) &&
        ((pInfo->ruleGroup >= 0) &&
         (pInfo->ruleGroup < kTuningCache_Rule_NUM)) &&
        ((pInfo->module >= 0) && (pInfo->module < kTuningCache_Module_NUM))) {
      HAL_LLSD2_IF(m_i4Debug, "module(%d) rule(%d) nvram_index(%d)",
                   pInfo->module, pInfo->ruleGroup, module_key->nvram_index);

      // if this group has been searched, no need to check system info again
      if (record_page[pInfo->ruleGroup] != NULL &&
          checkDependencyPass(pInfo, p_output, module_searched_status)) {
        std::deque<TUNING_CACHE_RECORD>* page = record_page[pInfo->ruleGroup];
        std::deque<TUNING_CACHE_RECORD>::iterator record;
        for (record = page->begin(); record != page->end(); ++record) {
          // check module nvram index
          if (checkBasic(record->key, *module_key,
                         record->system_info, *p_system_info)) {
            // cache hit
            setCacheResult(pInfo, p_output, true, record->buffer_addr);
            break;
          }
        }
      } else if (rule_searched_status[pInfo->ruleGroup]) {
        // rule group has been searched but no record found
        HAL_LLSD2_IF(m_i4Debug,
            "module(%d) rule(%d) rule searched, no record page found",
            pInfo->module, pInfo->ruleGroup);
      } else {
        // first time search, after search, status set to true, so next module
        // won't repeat same search
        rule_searched_status[pInfo->ruleGroup] = true;
        HAL_LLSD2_IF(m_i4Debug,
            "module(%d) rule(%d) first time search empty(%d)",
            pInfo->module, pInfo->ruleGroup,
            m_rule_record[pInfo->ruleGroup].empty());

        int rule_group = pInfo->ruleGroup;

        for (int i = m_rule_record[rule_group].size() - 1; i >= 0; i--) {
          bool cache_hit = p_output->modules_for_read.test(pInfo->module);
          if (cache_hit)
            break;

          std::list<RULE_RECORD_DEQUE>::iterator it;
          it = std::next(m_rule_record[rule_group].begin(), i);
          RULE_RECORD_DEQUE& deque_for_search = *it;

          if (this->checkFunc[rule_group](
                  deque_for_search[0].system_info,
                  *p_system_info) ||
              m_force_lock) {
            for (int j = 0; j < deque_for_search.size(); j++) {
              // check module nvram index
              if (checkBasic(deque_for_search[j].key,
                             *module_key,
                             deque_for_search[j].system_info,
                             *p_system_info)) {
                // cache hit
                setCacheResult(pInfo, p_output, true,
                               deque_for_search[j].buffer_addr);
                break;
              }
            }

            // record vector begin so next module do not search again
            m_rule_record[rule_group].splice(
              m_rule_record[rule_group].end(), m_rule_record[rule_group], it);

            record_page[pInfo->ruleGroup] =
                &*(m_rule_record[rule_group].rbegin());
            HAL_LLSD2_IF(m_i4Debug,
                "module(%d) rule group found, record_page(%p)",
                pInfo->module, record_page[pInfo->ruleGroup]);
          }
        }
      }

      if (!p_output->modules_for_read.test(pInfo->module)) {
        void* cache_buffer_addr = NULL;

        if (!m_buffer_deque[pInfo->module].empty()) {
          cache_buffer_addr = m_buffer_deque[pInfo->module][0];
          m_buffer_deque[pInfo->module].pop_front();
        } else {
          // does not expect to happened!
          HAL_LLSD2_IF(m_i4Debug, "m_buffer_deque (%d) empty", pInfo->module);
          while (m_buffer_deque[pInfo->module].empty()) {
            recycle(*module_key);
            record_page[pInfo->ruleGroup] = NULL;
          }
        }

        if (cache_buffer_addr) {
          TUNING_CACHE_RECORD record_for_insert = {};
          record_for_insert.key = *(module_key);
          record_for_insert.system_info = *p_system_info;
          record_for_insert.buffer_addr = cache_buffer_addr;

          if (record_page[pInfo->ruleGroup]) {
            record_page[pInfo->ruleGroup]->push_back(record_for_insert);
            HAL_LLSD2_IF(m_i4Debug, "push new record to exist deque, addr(%p)",
                         cache_buffer_addr);
          } else {
            RULE_RECORD_DEQUE new_deque_for_record;
            new_deque_for_record.push_back(record_for_insert);
            m_rule_record[pInfo->ruleGroup].push_back(new_deque_for_record);
            record_page[pInfo->ruleGroup] =
                &*(m_rule_record[pInfo->ruleGroup].rbegin());
            HAL_LLSD2_IF(m_i4Debug, "push new record to new deque, addr(%p",
                         cache_buffer_addr);
          }
        }
        setCacheResult(pInfo, p_output, false, cache_buffer_addr);
      }
    }
  }

  return true;
}

void TuningCacheMgr::setCacheResult(ModuleInfo* pInfo,
                                    TUNING_CACHE_OUT_T* p_output,
                                    bool result,
                                    void* addr) {
  if ((pInfo == NULL) || (p_output == NULL))
    return;
  if ((pInfo->module < 0) || (pInfo->module >= kTuningCache_Module_NUM))
    return;

  m_module_statistic[pInfo->module].module_query_count++;
  if (result && (addr != NULL)) {
    p_output->cache_buffer_for_read[pInfo->module] = addr;
    p_output->modules_for_read.set(pInfo->module, 1);
    p_output->cache_buffer_for_write[pInfo->module] = NULL;
    p_output->modules_for_write.set(pInfo->module, 0);
    m_module_statistic[pInfo->module].module_hit_count++;
    HAL_LLSD2_IF(
      m_i4Debug, "module(%d) rule(%d) cache hit, addr(%p), rate(%.2f%%)",
      pInfo->module, pInfo->ruleGroup,
      p_output->cache_buffer_for_read[pInfo->module],
      static_cast<float>(m_module_statistic[pInfo->module].module_hit_count) /
          m_module_statistic[pInfo->module].module_query_count);
  } else {
    p_output->cache_buffer_for_read[pInfo->module] = NULL;
    p_output->modules_for_read.set(pInfo->module, 0);
    p_output->cache_buffer_for_write[pInfo->module] = addr;
    p_output->modules_for_write.set(pInfo->module, 1);
    HAL_LLSD2_IF(
      m_i4Debug, "module(%d) rule(%d) cache miss, addr(%p), rate(%.2f%%)",
      pInfo->module, pInfo->ruleGroup, addr,
      (float)m_module_statistic[pInfo->module].module_hit_count /
          m_module_statistic[pInfo->module].module_query_count);
  }
  return;
}

bool TuningCacheMgr::config(ModuleInfo _module_info) {
  CAM_TRACE_NAME("TuningCacheMgr_config");
  // fill module info
  if (!m_bEnable) {
    HAL_LLSD2_IF(m_i4Debug, "Tuning Cache disabled");
    return true;
  } else {
    HAL_LLSD2_IF(m_i4Debug, "");
  }

  std::lock_guard<std::mutex> lock(m_Lock);

  int module_id = _module_info.module;
  if (module_id < 0 || module_id >= kTuningCache_Module_NUM)
    return true;
  if (m_module_info[module_id].dataDepth == 0) {
    return true;
  } else if (m_force_lock) {
    m_module_info[module_id].dataDepth = 50;
    m_module_info[module_id].ruleGroup = kTuningCache_Rule_ISO_1;
  }

  m_module_info[module_id].module = _module_info.module;
  m_module_info[module_id].dataSize = _module_info.dataSize;

  MTKISPHAL_LOGD_IF(m_i4Debug, "[%s] module(%d) depth(%d) datasize(%d)",
                    __FUNCTION__, module_id, m_module_info[module_id].dataDepth,
                    m_module_info[module_id].dataSize);
  return true;
}

bool TuningCacheMgr::mallocateModuleBuffer(int module_id) {
  // malloc
  p_module_buffer[module_id] = malloc(m_module_info[module_id].dataSize *
                                      m_module_info[module_id].dataDepth);

  // push buffer pointer into deque
  if (p_module_buffer[module_id]) {
    MTKISPHAL_LOGD("[%s] module(%d) base ptr(%p)",
      __FUNCTION__, module_id, p_module_buffer[module_id]);
    memset(
        p_module_buffer[module_id], 0,
        m_module_info[module_id].dataSize * m_module_info[module_id].dataDepth);
    for (auto depth = 0; depth < m_module_info[module_id].dataDepth; ++depth) {
      void* ptr = static_cast<char*>(p_module_buffer[module_id]) +
                  (m_module_info[module_id].dataSize) * depth;
      m_buffer_deque[module_id].push_back(ptr);

      MTKISPHAL_LOGD_IF(m_i4Debug, "[%s] module(%d) ptr(%p)",
        __FUNCTION__, module_id, ptr);
    }
  } else {
    return false;
  }
  return true;
}

void TuningCacheMgr::deallocateModuleBuffer() {
  MTKISPHAL_LOGD_IF(m_i4Debug, "[%s]", __FUNCTION__);
  this->uninit();
}

bool TuningCacheMgr::checkDependencyPass(ModuleInfo* p_module_info,
                                         TUNING_CACHE_OUT_T* p_output,
                                         bool search_status_arr[]) {
  HAL_LLSD2_IF(m_i4Debug, "");

  if (p_module_info->moduleDependency.empty())
    return true;

  for (auto it = p_module_info->moduleDependency.begin();
       it != p_module_info->moduleDependency.end(); ++it) {
    if (*it < kTuningCache_Module_NUM && (search_status_arr[*it] != false)) {
      if (!p_output->modules_for_read.test(*it)) {
        HAL_LLSD2_IF(m_i4Debug, "check(%d) fail", *it);
        return false;
      }
    }
  }

  return true;
}

void TuningCacheMgr::recycle(TUNING_CACHE_KEY_T& key) {
  HAL_LLSD2_IF(m_i4Debug, "module(%d) for search", key.module);

  if (key.module < 0 || key.module >= kTuningCache_Module_NUM)
    return;

  int rule_group = m_module_info[key.module].ruleGroup;

  if (rule_group < 0 || rule_group >= kTuningCache_Rule_NUM)
    return;

  ModuleInfo* pInfo = &(m_module_info[key.module]);

  if (rule_group == kTuningCache_Rule_ALWAYS_CACHE) {
    while (m_buffer_deque[pInfo->module].empty()) {
      m_buffer_deque[key.module].push_back(
        m_module_record[key.module][0].buffer_addr);
      m_module_record[key.module].pop_front();
    }
  } else {
    auto page = m_rule_record[rule_group].begin();
    while (!page->empty()) {
      auto it = page->begin();
      if ((it->key.module > 0 && it->key.module < kTuningCache_Module_NUM)) {
        HAL_LLSD2_IF(m_i4Debug, "module(%d) addr(%p), size(%d)",
                     it->key.module, it->buffer_addr,
                     m_module_info[it->key.module].dataSize);

        // push addr back to module deque
        m_buffer_deque[it->key.module].push_back(it->buffer_addr);
        // memset module buffer
        memset(it->buffer_addr, 0, m_module_info[it->key.module].dataSize);
        page->pop_front();
      }
    }
    m_rule_record[rule_group].pop_front();
  }

  return;
}

inline bool TuningCacheMgr::checkBasic(
    TUNING_CACHE_KEY_T& key_in_cache,
    TUNING_CACHE_KEY_T& key_input,
    const TUNING_CACHE_SYSTEM_INFO_T& /*sys_info_cache*/,
    const TUNING_CACHE_SYSTEM_INFO_T& /*sys_info*/) {
  return ((key_in_cache.module == key_input.module) &&
          (key_in_cache.nvram_index == key_input.nvram_index));
}

int TuningCacheMgr::getEnum(std::string str) {
  if (!m_bEnable) {
    HAL_LLSD2_IF(m_i4Debug, "Tuning Cache disabled");
    return 0;
  } else {
    HAL_LLSD2_IF(m_i4Debug, "");
  }

  // find if module is registered
  auto map_it = module_enum_map.find(str);
  // module not register
  if (map_it == module_enum_map.end()) {
    return 0;
  } else {
    if ((map_it->second < 0) || (map_it->second >= kTuningCache_Module_NUM))
      return 0;
    if (m_module_info[map_it->second].dataDepth != 0)
      return map_it->second;
    else
      return 0;
  }

  return 0;
}
