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
#ifndef AAA_TUNINGCACHEMGR_ISP_7SP_TUNINGCACHEMGR_H_
#define AAA_TUNINGCACHEMGR_ISP_7SP_TUNINGCACHEMGR_H_

#include <ITuningCacheMgr.h>
#include <pthread.h>
#include <deque>
#include <list>
#include <mutex>
#include <string>
#include <vector>
#include <unordered_map>

typedef std::deque<TUNING_CACHE_RECORD> RULE_RECORD_DEQUE;
typedef std::function<bool(TUNING_CACHE_SYSTEM_INFO_T& sys_info_cache,
                           TUNING_CACHE_SYSTEM_INFO_T& sys_info)>
    CHECK_FUNC;

struct ModuleCacheResult {
  int module_hit_count;
  int module_query_count;

  ModuleCacheResult()
      : module_hit_count(0),
        module_query_count(0) {}
};
/*
struct TuningCacheStatus {
	std::deque<TUNING_CACHE_RECORD>* record_page[kTuningCache_Rule_NUM];
	bool rule_searched_status[kTuningCache_Rule_NUM];
	bool module_searched_status[kTuningCache_Module_NUM];
	TuningCacheStatus() {
	   memset(record_page, 0, sizeof(record_page));
	   memset(rule_searched_status, 0, sizeof(rule_searched_status));
	   memset(module_searched_status, 0, sizeof(module_searched_status));
	 }
};
*/
class TuningCacheMgr : public ITuningCacheMgr {
 public:
  static ITuningCacheMgr* getInstance(MINT32 i4SensorIdx, uint64_t user_id);

  virtual bool searchCacheForRead(TUNING_CACHE_KEY_ARRAY* key_array,
                                  TUNING_CACHE_SYSTEM_INFO_T* p_system_info,
                                  TUNING_CACHE_OUT_T* p_output);

  virtual bool searchCacheForRead(std::deque<TUNING_CACHE_KEY_T>& key_deque,
                                  TUNING_CACHE_SYSTEM_INFO_T* p_system_info,
                                  TUNING_CACHE_OUT_T* p_output);

  virtual bool config(ModuleInfo _module_info);
  virtual int getEnum(std::string str);

  explicit TuningCacheMgr(MINT32 i4SensorIdx, uint64_t user_id);
  virtual ~TuningCacheMgr();

 protected:
  virtual bool uninit();
  virtual bool init();
  virtual bool module_info();
  virtual bool checkBasic(TUNING_CACHE_KEY_T& key_in_cache,
                          TUNING_CACHE_KEY_T& key_input,
                          const TUNING_CACHE_SYSTEM_INFO_T& sys_info_cache,
                          const TUNING_CACHE_SYSTEM_INFO_T& sys_info);
  virtual bool checkDependencyPass(ModuleInfo* p_module_info,
                                   TUNING_CACHE_OUT_T* p_output,
                                   bool search_status_arr[]);
  virtual void recycle(TUNING_CACHE_KEY_T& key);
  virtual void eNumMapping();
  virtual void setCacheResult(ModuleInfo* p_module_info,
                              TUNING_CACHE_OUT_T* p_output,
                              bool result,
                              void* addr);
  virtual bool checkRuleAlwaysCache(TUNING_CACHE_SYSTEM_INFO_T& sys_info_cache,
                            TUNING_CACHE_SYSTEM_INFO_T& sys_info);
  virtual bool checkRuleISO(TUNING_CACHE_SYSTEM_INFO_T& sys_info_cache,
                            TUNING_CACHE_SYSTEM_INFO_T& sys_info);
  virtual bool checkRuleISO2(TUNING_CACHE_SYSTEM_INFO_T& sys_info_cache,
                             TUNING_CACHE_SYSTEM_INFO_T& sys_info);
  virtual bool checkRuleISO2_Scale(TUNING_CACHE_SYSTEM_INFO_T& sys_info_cache,
                                   TUNING_CACHE_SYSTEM_INFO_T& sys_info);
  virtual bool checkRuleCTLV(TUNING_CACHE_SYSTEM_INFO_T& sys_info_cache,
                             TUNING_CACHE_SYSTEM_INFO_T& sys_info);
  virtual bool checkRuleFaceNR(TUNING_CACHE_SYSTEM_INFO_T& sys_info_cache,
                               TUNING_CACHE_SYSTEM_INFO_T& sys_info);

 private:
  virtual bool mallocateModuleBuffer(int module_id);
  virtual void deallocateModuleBuffer();

  int m_eSensorDev;
  int m_sensor_index;
  int m_i4Debug;
  bool m_bEnable;
  bool m_force_lock;
  mutable std::mutex m_Lock;
  ModuleCacheResult m_module_statistic[kTuningCache_Module_NUM];
  int m_module_depth;
  int m_iso_perthousand;

  std::unordered_map<std::string, int> module_enum_map;
  // deque of deque stores cache records
  std::list<RULE_RECORD_DEQUE> m_rule_record[kTuningCache_Rule_NUM];

  RULE_RECORD_DEQUE m_module_record[kTuningCache_Module_NUM];
  // store module info in config stage
  ModuleInfo m_module_info[kTuningCache_Module_NUM];
  // store address from malloc in config stage
  void* p_module_buffer[kTuningCache_Module_NUM];
  // store all module's buffer address
  std::deque<void*> m_buffer_deque[kTuningCache_Module_NUM];
  // for each rule check function
  CHECK_FUNC checkFunc[kTuningCache_Rule_NUM];
};
#endif  // AAA_TUNINGCACHEMGR_ISP_7SP_TUNINGCACHEMGR_H_
