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

#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_HWBLOCK_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_HWBLOCK_H_
#include <TuningCacheMgr.h>
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
#include <Log_util.h>
#include <isphalimp/utils/Properties.h>  // property_get_int32
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#include <IspBlock.h>  // IspBlock, RefineFunctionV1_0
#include <isp_tuning_custom.h>
#include <ispblocks/IspBlockControls.h>
#include <isphalimp/utils/TuningBuffer.h>  // TuningBuffer

// meta buffer ref
#include <camsys/mtk_cam_metabuf.h>
#include <imgsys/mtk_img_metabuf.h>

// For systrace
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <errno.h>    // ENOTSUP
#include <algorithm>  // std::find
#include <cstddef>    // offsetof
#include <cstdint>    // uint32_t
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>  // std::move
#include <vector>
#include <exception>

#define MTK_ISP_USE_METABUF (1)

#define MTK_ISP_PERFRAME_LOG (0x1 << 0)

namespace mtk {
namespace isphal {
namespace v1 {

/**
 * HwBlock is a base class for derived classes to implement the control flow of
 * a hardware ISP block. Basically, the control flow of a hardware ISP block
 * should manage some registers data of the related ISP hardware. Regarding to
 * the registers, they must be continuous sub block from Mediatek's ISP register
 * structures (e.g.: dip_a_reg_t, cam_reg_t).
 *
 * HwBlock has three template arguments, where:
 *  @tparam T The structure type which describes the continuous registers,
 *      it's usually a sub block of Mediatek's ISP register structure.
 *  @tparam INDEX The offset of the start address of given T structure against
 *      the base type. Notice that, offset's unit is byte, but INDEX indicateds
 *      to the index of 32 bits register, hence offset has to be divided by 4.
 *  @tparam COUNT Register count of the given structure T.
 *  @notice It's still costs some time to create a HwBlock therefore if
 *      possible, use std::shared_ptr to shared the resource.
 */

struct dummy_reg {
  int32_t dummy;
};

struct constructHwBlock {
  uint32_t sensor_idx;
  uint64_t user_id;
  uint32_t debug_flag;
  std::string nameStr;
  uint32_t name_index;
  std::shared_ptr<NSIspTuning::IspTuningCustom> tuningCustom;
};

template <typename T,
          size_t SUB_MODULE_CNT,
          typename T_REG,
          size_t INDEX_REG,
          size_t COUNT_REG,
          typename T_PARAM,
          size_t INDEX_PARAM,
          size_t COUNT_PARAM,
          size_t INDEX_EXIF = 0,
          size_t COUNT_EXIF = 0>
class HwBlock : public IspBlock {
 public:
  static_assert(sizeof(T_REG) >= COUNT_REG * 4,
                "register counts of the given type "
                "T_REG must be greater than the given COUNT_REG");

 public:
  enum { kSubModuleCnt = SUB_MODULE_CNT };
  enum { kRegisterIndex = INDEX_REG };
  enum { kRegisterCount = COUNT_REG };
  enum { kParamIndex = INDEX_PARAM };
  enum { kParamCount = COUNT_PARAM };
  enum { kExifIndex = INDEX_EXIF };
  enum { kExifCount = COUNT_EXIF };

 public:  // constructors, destructor
  explicit HwBlock(const struct mtk::isphal::v1::constructHwBlock& config,
                   const uint32_t sub_gid)
      : m_sensor_index(config.sensor_idx),
        m_user_id(config.user_id),
        m_debug_flag(config.debug_flag),
        m_name_str(config.nameStr),
        m_name_idx(config.name_index),
        m_ispTuningCustom(config.tuningCustom),
        m_sub_gid(sub_gid) {
    this->cacheConfig();
    char debug_str[128] = "";
    int32_t module_log_en = 0;
    if (snprintf(debug_str, sizeof(debug_str),
        "vendor.isphal.hwblock.debug.enable.%s",
        m_name_str.c_str()) >= 0) {
      module_log_en = GET_PROP(debug_str, 0);
    }
    m_debug_flag = config.debug_flag || module_log_en;
  }

  explicit HwBlock(T init) {}
  virtual ~HwBlock() {}

 public:  // copyable & movable, basically, it sill costs time to move
  HwBlock(const HwBlock& rhs) = default;
  HwBlock(HwBlock&& rhs) = default;
  virtual HwBlock& operator=(const HwBlock& rhs) = default;
  virtual HwBlock& operator=(HwBlock&& rhs) {
    if (this == &rhs)
      return *this;
    m_refine_objs = std::move(rhs.m_refine_objs);
    return *this;
  }

 public:  // reimplements of IspBlock
  virtual int addRefine(RefineFunctionV1_0 refine) {
    m_refine_objs.emplace_back(std::move(refine));
    return 0;
  }

  virtual bool isEnable(const mtk::isphal::v1_0::IspBlockControl* ctrl,
                        int sub_module_idx = -1) const {
    auto& _module_vec = ctrl->module_disable[m_name_idx];

    if (sub_module_idx < 0) {
      uint32_t _disable_count = 0;

      for (int i = 0; i < kSubModuleCnt; i++) {
        if (_module_vec[i] == true) {
          _disable_count++;
        }
      }

      return (_disable_count == 0);
    } else if (sub_module_idx >= kSubModuleCnt) {
      return 0;
    } else {
      return !_module_vec[sub_module_idx];
    }
  }

  virtual int setEnable(mtk::isphal::v1_0::IspBlockControl* ctrl,
                        bool enable,
                        int sub_module_idx = -1) {
    // body of set function
    if (sub_module_idx < 0 && !enable) {
      for (int i = 0; i < kSubModuleCnt; i++) {
        ctrl->module_disable[m_name_idx][i] = 1;
      }
    } else if (sub_module_idx < 0 && enable) {
      for (int i = 0; i < kSubModuleCnt; i++) {
        ctrl->module_disable[m_name_idx][i] = 0;
      }
    } else if (sub_module_idx >= kSubModuleCnt) {
      return -1;
    } else {
      ctrl->module_disable[m_name_idx][sub_module_idx] = !enable;
    }

    return 0;
  }

  virtual int decision(TuningBuffer* /* tuning_buf */,
                       mtk::isphal::v1_0::IspBlockControl* /* ctrl */) {
    return 0;
  }

  virtual int decisionMulti(
      std::vector<mtk::isphal::TuningBuffer>& /* tuning_buf_list */,
      std::vector<mtk::isphal::v1_0::IspBlockControl*>& /* ctrl_list */) {
    return 0;
  }

  virtual int getNvram(TuningBuffer* /* tuning_buf */,
                       mtk::isphal::v1::ITuningDataProvider* /* provider */,
                       mtk::isphal::v1_0::IspBlockControl* /* ctrl */) {
    return 0;
  }

  virtual int getNvramMulti(
      std::vector<mtk::isphal::TuningBuffer>& /* tuning_buf_list */,
      mtk::isphal::v1::ITuningDataProvider* /* provider */,
      std::vector<mtk::isphal::v1_0::IspBlockControl*>& /* ctrl_list */) {
    return 0;
  }

  virtual int storeToLocal(TuningBuffer* /*tuning_buf */,
                           const void* /* nvram_data */,
                           const v1_0::IspBlockControl* /* ctrl */,
                           int sub_module_idx = -1) {
    return 0;
  }

  virtual int dumpTuningBuf(TuningBuffer* /* tuning_buf */,
                            mtk::isphal::v1_0::IspBlockControl* /* ctrl */) {
    return 0;
  }

  virtual void clearRefines() { m_refine_objs.clear(); }

  virtual int config(const mtk::isphal::v1_0::IspBlockConfig& cfg) {
    (void)cfg;
    return 0;
  }

  virtual int getSubModuleNum(std::vector<uint32_t>& list) {
    if (list.size() < m_name_idx) {
      return -1;
    } else {
      list[m_name_idx] = kSubModuleCnt;
      return 0;
    }
  }

  virtual bool prepareCacheKey(bool module_enable,
                               mtk::isphal::v1_0::IspBlockControl* ctrl,
                               NSIspTuning::IDXCACHE_STAGE stage) {
    if (m_cache_enum != 0) {
      EAction_T action = (stage == NSIspTuning::IDXCACHE_STAGE_P1)
                         ? ctrl->base->rMapping_Info.eAction
                         : ctrl->base_imgsys->rMapping_Info.eAction;
      const bool notTempSmoothStore =
        (ctrl->base->tripodOutput.storeMeta_flag == 0);
      const bool edgeLevelDisabled = (ctrl->base->edge_level == 0xFF);
      bool isTargetKey = module_enable
                         && (action != NSIspTuning::EAction_Capture)
                         && notTempSmoothStore
                         && edgeLevelDisabled;
      if (m_cache_enum == kTuningCache_Module_img_ee_d1) {
        MTKISPHAL_LOGD_IF(m_debug_flag, "edge_level(%d), edgeLevelDisabled(%d)",
          ctrl->base->edge_level, edgeLevelDisabled);
      }
      if (isTargetKey) {
        HAL_LLSUD2_IF(m_debug_flag, "");
        stage_key.module = m_cache_enum;
        stage_key.module_enable = module_enable;
        stage_key.nvram_index =
          ctrl->all_result[IDXCACHE_VALTYPE_CURRENT]->idxBase[
            ctrl->module_nvram_group[m_name_idx]];
        ctrl->cache_keys.push_back(stage_key);
      }
    }
    return 0;
  }

  virtual bool isCacheHitAndValid(TUNING_CACHE_OUT_T& cache_info,
                                  uint32_t cache_num = -1) {
    if (cache_num == -1)
        cache_num = m_cache_enum;

    if (cache_num) {
      void* addr = cache_info.cache_buffer_for_read[cache_num];
      bool cache_hit = cache_info.modules_for_read.test(cache_num);

      if (cache_hit && (addr != NULL))
        return true;
      else
        return false;
    }

    return false;
  }

  virtual bool readCache(TuningBuffer* tuning_buf,
                         mtk::isphal::v1_0::IspBlockControl* ctrl) {
    if (m_cache_enum) {
      void* addr = ctrl->cache_info.cache_buffer_for_read[m_cache_enum];
      bool cache_hit = ctrl->cache_info.modules_for_read.test(m_cache_enum);
      HAL_LLSUD2_IF(m_debug_flag, "module(%d) cache bit(%d), addr(%p)",
                    m_cache_enum, cache_hit, addr);

      if (cache_hit && (addr != NULL)) {
        this->writeCtrl(tuning_buf, ctrl, addr);
        HAL_LLSUD2_IF(m_debug_flag, "module(%d) hit", m_cache_enum);

        T_REG* _regs = getRegisters(tuning_buf);
        T_PARAM* _params = getParam(tuning_buf);
        void* _exif = getExif(ctrl);

        memcpy(_regs, addr, kRegisterCount * sizeof(uint32_t));
        memcpy(_params,
               static_cast<char*>(addr) + kRegisterCount * sizeof(uint32_t),
               kParamCount * sizeof(uint32_t));

        if (_exif)
          memcpy(_exif,
                 static_cast<char*>(addr) +
                     (kRegisterCount + kParamCount) * sizeof(uint32_t),
                 kExifCount * sizeof(uint32_t));

        return true;
      } else {
        return false;
      }
    }
    return false;
  }

  virtual bool verifyWithCache(TuningBuffer* tuning_buf,
                               mtk::isphal::v1_0::IspBlockControl* ctrl) {
    bool result = false;
    if (m_cache_enum) {
      void* addr = ctrl->cache_info.cache_buffer_for_read[m_cache_enum];
      bool cache_hit = ctrl->cache_info.modules_for_read.test(m_cache_enum);
      HAL_LLSUD2_IF(m_debug_flag, "module(%d) cache bit(%d), addr(%p)",
                    m_cache_enum, cache_hit, addr);

      if (cache_hit && (addr != NULL)) {
        T_REG*   _regs   = getRegisters(tuning_buf);
        T_PARAM* _params = getParam(tuning_buf);


        int cmp_reg   = memcmp(_regs, addr, kRegisterCount * sizeof(uint32_t));
        int cmp_param = memcmp(_params,
               static_cast<char*>(addr) + kRegisterCount * sizeof(uint32_t),
               kParamCount * sizeof(uint32_t));

        if ((cmp_reg == 0) && (cmp_param == 0)) {
          result = true;
        } else {
          HAL_LLSUD1("cmp_reg (%d), cmp_param (%d)", cmp_reg, cmp_param);

          HAL_LLSUD1(
            "[verify] hwblock (%s, %d), reg: (idx, cnt) = (%d, %d)",
              m_name_str.c_str(), m_name_idx, kRegisterIndex, kRegisterCount);

          uint32_t* p_head_addr = reinterpret_cast<uint32_t*>(addr);
          uint32_t* p_head_orig = reinterpret_cast<uint32_t*>(_regs);

          for (int i = 0; i < kRegisterCount; i++) {
            if (*p_head_addr != *p_head_orig)
              HAL_LLSUD1("%s: r idx:%d - (0x%08x) vs (0x%08x)",
                m_name_str.c_str(), i, *(p_head_addr), *(p_head_orig));

            p_head_addr++;
            p_head_orig++;
          }

          HAL_LLSUD1(
            "[verify] hwblock (%s, %d), sw: (idx, cnt) = (%d, %d)",
              m_name_str.c_str(), m_name_idx, kParamIndex, kParamCount);

          p_head_addr = reinterpret_cast<uint32_t*>(
            static_cast<char*>(addr) + kRegisterCount * sizeof(uint32_t));
          p_head_orig = reinterpret_cast<uint32_t*>(_params);

          for (int i = 0; i < kParamCount; i++) {
            if (*p_head_addr != *p_head_orig)
              HAL_LLSUD1("%s: s idx:%d - (0x%08x) vs (0x%08x)",
                m_name_str.c_str(), i, *(p_head_addr), *(p_head_orig));

            p_head_addr++;
            p_head_orig++;
          }
        }
      }
    }
    return result;
  }

  /**
   * Derived classes should update register settings according to the given
   * TuningBuffer to the internal storage (aka |m_regs|), and invoke
   * HwBlock::apply to update the final result to the given TuningBuffer.
   */
  virtual int apply(mtk::isphal::TuningBuffer* tuning_buf,
                    mtk::isphal::v1_0::IspBlockControl* ctrl) {
    if (m_debug_flag) {
      char debug_str[128] = "";
      int32_t module_log_en = 0;
      if (snprintf(debug_str, sizeof(debug_str),
          "vendor.debug.hwblock.enable.%s",
          m_name_str.c_str()) >= 0) {
        module_log_en = GET_PROP(debug_str, 0);
      }

      if (module_log_en) {
        HAL_LLSUD1("hwblock (%s, %d), reg: (idx, cnt) = (%d, %d)",
                       m_name_str.c_str(), m_name_idx, kRegisterIndex,
                       kRegisterCount);

        T_REG* _regs = getRegisters(tuning_buf);
        uint32_t* p_head = reinterpret_cast<uint32_t*>(_regs);

        for (int i = 0; i < kRegisterCount; i++) {
          HAL_LLSUD1("%s: r idx:%d - (0x%08x)", m_name_str.c_str(), i,
                         *(p_head++));
        }

        HAL_LLSUD1("hwblock %s, sw: (idx, cnt) = (%d, %d)",
                       m_name_str.c_str(), kParamIndex, kParamCount);

        T_PARAM* _params = getParam(tuning_buf);
        p_head = reinterpret_cast<uint32_t*>(_params);

        for (int i = 0; i < kParamCount; i++) {
          HAL_LLSUD1("%s: s idx:%d - (0x%08x)", m_name_str.c_str(), i,
                         *(p_head++));
        }
      }
    }

    int result = 0;
    for (const auto& itr : m_refine_objs) {
      try {
        result |= itr(m_sub_gid, tuning_buf, kRegisterIndex, kRegisterCount,
                      kParamIndex, kParamCount, ctrl);
      } catch (std::exception& e) {
        HAL_LLSUE1("refine exception: %s", e.what());
      }
    }

    this->writeCache(tuning_buf, ctrl);
    return result;
  }

  /**
   * Derived classes should update register settings according to the given
   * TuningBuffer to the internal storage (aka |m_regs|), and invoke
   * HwBlock::apply to update the final result to the given TuningBuffer.
   */
  virtual int applyMulti(
      std::vector<mtk::isphal::TuningBuffer>& tuning_buf_list,
      std::vector<mtk::isphal::v1_0::IspBlockControl*>& ctrl_list) {
    return -1;
  }

  virtual int sendcmd(mtk::isphal::v1_0::IspBlockCmd cmd,
                      intptr_t arg1,
                      intptr_t arg2,
                      size_t arg1_size = sizeof(intptr_t),
                      size_t arg2_size = sizeof(intptr_t)) {
    (void)cmd;
    (void)arg1;
    (void)arg2;
    (void)arg1_size;
    (void)arg2_size;  // avoid build warnings
    return -ENOTSUP;
  }

 protected:
  virtual void cacheConfig() {
    // temp NEED modify
    auto tuning_cache_mgr = TuningCacheMgr::getInstance(m_sensor_index,
                                                        m_user_id);
    ModuleInfo module_info = {};
    m_cache_enum = module_info.module = tuning_cache_mgr->getEnum(m_name_str);
    if (module_info.module) {
      module_info.dataSize =
          ((kRegisterCount + kParamCount + kExifCount) * sizeof(uint32_t));
      tuning_cache_mgr->config(module_info);
      HAL_LLSUD1(
          "hwblock(%s), cnt(%d) sw_cnt(%d) exif(%d) cacheeEnum(%d) "
          "datasize(%d)",
          m_name_str.c_str(), kRegisterCount, kParamCount, kExifCount,
          module_info.module, module_info.dataSize);
    }

    return;
  }

  virtual bool writeCache(mtk::isphal::TuningBuffer* tuning_buf,
                          mtk::isphal::v1_0::IspBlockControl* ctrl) {
    // auto tuning_cache_mgr = TuningCacheMgr::createInstance(m_sensor_index);
    if (m_cache_enum) {  // enum = 0, means this module does not register
                         // cacheMgr
      bool cache_hit = ctrl->cache_info.modules_for_read.test(m_cache_enum);

      if (!cache_hit) {
        void* addr = ctrl->cache_info.cache_buffer_for_write[m_cache_enum];
        bool write_bit = ctrl->cache_info.modules_for_write.test(m_cache_enum);
        if (write_bit && (addr != NULL)) {
          T_REG* _regs = getRegisters(tuning_buf);
          T_PARAM* _params = getParam(tuning_buf);
          void* _exif = getExif(ctrl);

          memcpy(addr, _regs, kRegisterCount * sizeof(uint32_t));
          memcpy(static_cast<char*>(addr) + kRegisterCount * sizeof(uint32_t),
                 _params, kParamCount * sizeof(uint32_t));

          if (_exif)
            memcpy(static_cast<char*>(addr) +
                       (kRegisterCount + kParamCount) * sizeof(uint32_t),
                   _exif, kExifCount * sizeof(uint32_t));
          HAL_LLSUD2_IF(m_debug_flag, "module(%u) size(%lu) addr(%p)",
                        m_cache_enum, kRegisterCount * sizeof(uint32_t), addr);
        }
      }
    }
    return 0;
  }

  virtual bool writeCtrl(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl,
                         void* param_ptr) {
    (void)ctrl;
    reinterpret_cast<void*>(param_ptr);
    return true;
  }

  /**
   * Check if the |idx| is in the valid range.
   *  @param idx  The index of the given register based on the structure it
   *      belongs to.
   *  @return true for yes.
   */
  inline bool inRange(size_t idx) const {
    return (idx >= kRegisterIndex) && (idx < kRegisterIndex + kRegisterCount);
  }

  /**
   * Convert the given index of the register to the array index for |m_regs|.
   *  @param regs_idx The index of the given register based on the structure
   *      it belongs to.
   *  @return The array index.
   */
  inline size_t arrayIndex(size_t regs_idx) const {
    return regs_idx - kRegisterIndex;
  }

  /**
   * Get the internal storage
   */
  inline T_REG* getRegisters(mtk::isphal::TuningBuffer* tuning_buf) {
    uint32_t* tbuf = tuning_buf->getData();

    T_REG* _regs = reinterpret_cast<T_REG*>(tbuf + kRegisterIndex);

    return _regs;
  }

  inline T_PARAM* getParam(mtk::isphal::TuningBuffer* tuning_buf) {
    uint32_t* tbuf = tuning_buf->getData();

    T_PARAM* _params = reinterpret_cast<T_PARAM*>(tbuf + kParamIndex);

    return _params;
  }

  inline const T_REG* getRegisters(
      mtk::isphal::TuningBuffer* tuning_buf) const {
    uint32_t* tbuf = tuning_buf->getData();

    T_REG* _regs = reinterpret_cast<T_REG*>(tbuf + kRegisterIndex);

    return _regs;
  }

  inline const T_PARAM* getParam(mtk::isphal::TuningBuffer* tuning_buf) const {
    uint32_t* tbuf = tuning_buf->getData();

    T_PARAM* _params = reinterpret_cast<T_PARAM*>(tbuf + kParamIndex);

    return _params;
  }

  inline void* getExif(mtk::isphal::v1_0::IspBlockControl* ctrl) const {
    void* swtag_addr = ctrl->pIspSwTags;
    if (swtag_addr == NULL)
      return NULL;
    void* module_swtag_addr = reinterpret_cast<char*>(swtag_addr) +
                              sizeof(uint32_t) * (kExifIndex + 1);
    return module_swtag_addr;
  }

  void setTopEnable(bool enable, mtk::isphal::TuningBuffer* tbuf);

  inline uint32_t getSensorIdx() { return m_sensor_index; }

  inline uint64_t getUserId() { return m_user_id; }

  inline uint32_t getDebugFlag() { return m_debug_flag; }

  inline const std::string getBlockName() { return m_name_str; }
  inline uint32_t getBlockNameIdx() { return m_name_idx; }

  inline uint32_t getCacheEnum() { return m_cache_enum; }

  inline std::shared_ptr<NSIspTuning::IspTuningCustom> getIspTuningCustom() {
    return m_ispTuningCustom;
  }

 private:
  std::vector<RefineFunctionV1_0> m_refine_objs;
  std::shared_ptr<NSIspTuning::IspTuningCustom> m_ispTuningCustom;
  uint32_t m_sensor_index;
  uint64_t m_user_id;
  uint32_t m_debug_flag;
  std::string m_name_str;
  uint32_t m_name_idx;
  uint32_t m_sub_gid;
  uint32_t m_cache_enum;
  TUNING_CACHE_KEY_T stage_key;
};

};      // namespace v1
};      // namespace isphal
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_HWBLOCK_H_
