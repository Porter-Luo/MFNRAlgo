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

#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_ISPBLOCK_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_ISPBLOCK_H_
#include <aaa_log.h>
#include <ITuningDataProvider.h>  // ITuningDataProvider
#include <ispblocks/IspBlockControls.h>
#include <isphalimp/utils/TuningBuffer.h>  // TuningBuffer

#include <cstdint>     // uint32_t
#include <functional>  // std::function
#include <string>
#include <unordered_map>
#include <vector>  // std::vector

namespace mtk {
namespace isphal {
namespace v1 {

/**
 * IspBlock is an interface class for both hardware and software modules that to
 * manage the ISP related register settings. Caller has responsibility to
 * provide the TuningBuffer instance to IspBlocks for updating the tuning data,
 * IspBlock won't keep the TuningBuffer instance internally.
 */
class IspBlock {
 public:
  /**
   * Refine function objects are for the customizations. This function object
   * would receive two arguments, the first one is TuningBuffer, refine
   * function object could update the settings to TuningBuffer, and the second
   * parameter is a constant pointer of structure IspBlockControl for the
   * reference.
   *  @param [in/out] TuningBuffer In-place buffer to both read/write.
   *  @param [in] IspBlockControl Reference table.
   *  @return Return 0 to indicates to ok.
   */
  typedef std::function<int(uint32_t,
                            TuningBuffer*,
                            size_t,
                            size_t,
                            size_t,
                            size_t,
                            const mtk::isphal::v1_0::IspBlockControl*)>
      RefineFunctionV1_0;

 public:
  IspBlock() = default;
  virtual ~IspBlock() = default;

 public:
  IspBlock(const IspBlock& rhs) = default;
  IspBlock(IspBlock&& rhs) = default;
  virtual IspBlock& operator=(const IspBlock&) = default;
  virtual IspBlock& operator=(IspBlock&&) = default;

 public:
  /**
   * Add a refine function object, refine functions would in invoked follows
   * FIFO rule.
   *  @param refine To save memory copy, if the refine function object is
   *      going to be unnecessary, caller should pass |refine| by std::move.
   *  @return 0 indicates to ok, otherwise checks return error code.
   */
  virtual int addRefine(RefineFunctionV1_0 refine) = 0;

  /**
   * Check if the current ISP block was enabled.
   *  @return True indicates to enabled, otherwise disabled (bypass).
   */
  virtual bool isEnable(const mtk::isphal::v1_0::IspBlockControl* ctrl,
                        int sub_module_idx = -1) const = 0;

  /**
   * Set the current ISP block to the given status.
   *  @param enabled  True indicates to enabled.
   *  @return 0 indicates to succeed, otherwise checks the error code.
   */
  virtual int setEnable(mtk::isphal::v1_0::IspBlockControl* ctrl,
                        bool enabled = true,
                        int sub_module_idx = -1) = 0;

  /**
   * Set the top enable bit to the given status.
   *  @param enable  True indicates to enabled.
   */
  virtual void setTopEnable(bool enable, mtk::isphal::TuningBuffer* tbuf) = 0;

  /**
   * Decision a IspBlock status (on/off).
   *  @param ctrl to decision the status
   *  @param 0 indicates to ok, otherwise checks the error code.
   */
  virtual int decision(TuningBuffer* tuning_buf,
                       mtk::isphal::v1_0::IspBlockControl* ctrl) = 0;

  /**
   * Decision a IspBlock status (on/off).
   *  @param ctrl_list to decision the status
   *  @param 0 indicates to ok, otherwise checks the error code.
   */
  virtual int decisionMulti(
      std::vector<mtk::isphal::TuningBuffer>& tuning_buf_list,
      std::vector<mtk::isphal::v1_0::IspBlockControl*>& ctrl_list) = 0;

  /**
   * prepare getNvram for TuningBuffer's content to this IspBlock.
   *  @param provider to get tuning para for this ispblock
   *  @param ctrl is additional information for nvram
   *  @param 0 indicates to ok, otherwise checks the error code.
   */
  virtual int getNvram(TuningBuffer* tuning_buf,
                       mtk::isphal::v1::ITuningDataProvider* provider,
                       mtk::isphal::v1_0::IspBlockControl* ctrl) = 0;

  virtual int getNvramMulti(
      std::vector<mtk::isphal::TuningBuffer>& tuning_buf_list,
      mtk::isphal::v1::ITuningDataProvider* provider,
      std::vector<mtk::isphal::v1_0::IspBlockControl*>& ctrl_list) = 0;

  /**
   * dump tuning data in TuningBuffer.
   *  @param provider to get tuning para for this ispblock
   *  @param ctrl is additional information for nvram
   *  @param 0 indicates to ok, otherwise checks the error code.
   */
  virtual int dumpTuningBuf(TuningBuffer* tuning_buf,
                            mtk::isphal::v1_0::IspBlockControl* ctrl) = 0;

  /**
   * Clear all refine function objects, this method always succeed.
   */
  virtual void clearRefines() = 0;

  /**
   * Config ISP blocks, some static information would be passed by this API.
   *  @param cfg  Configuration paramters.
   *  @return 0 indicates to ok, otherwise checks the error code.
   */
  virtual int config(const mtk::isphal::v1_0::IspBlockConfig& cfg) = 0;

  virtual int getSubModuleNum(std::vector<uint32_t>& list) = 0;

  virtual bool prepareCacheKey(bool module_enable,
                               mtk::isphal::v1_0::IspBlockControl* ctrl,
                               NSIspTuning::IDXCACHE_STAGE stage) = 0;

  virtual bool isCacheHitAndValid(TUNING_CACHE_OUT_T& cache_info,
                                  uint32_t cache_num = -1) = 0;

  virtual bool readCache(TuningBuffer* tuning_buf,
                         mtk::isphal::v1_0::IspBlockControl* ctrl) = 0;

  virtual bool verifyWithCache(TuningBuffer* tuning_buf,
                         mtk::isphal::v1_0::IspBlockControl* ctrl) = 0;

  /**
   * Validate ISP block by the given TuningBuffer, and also update the
   * result (including post refines).
   *  @param [in/out] tuning_buf The given Tuning buffer.
   *  @param [in/out] ISP block per-frame control structure.
   *  @return 0 for succeed.
   */
  virtual int apply(mtk::isphal::TuningBuffer* tuning_buf,
                    mtk::isphal::v1_0::IspBlockControl* ctrl) = 0;

  /**
   * Derived classes should update register settings according to the given
   * TuningBuffer to the internal storage (aka |m_regs|), and invoke
   * HwBlock::apply to update the final result to the given TuningBuffer.
   */
  virtual int applyMulti(
      std::vector<mtk::isphal::TuningBuffer>& tuning_buf_list,
      std::vector<mtk::isphal::v1_0::IspBlockControl*>& ctrl_list) = 0;

 public:  // extensions
  /**
   * Extension controls for derived classes.
   */
  virtual int sendcmd(mtk::isphal::v1_0::IspBlockCmd cmd,
                      intptr_t arg1,
                      intptr_t arg2,
                      size_t arg1_size = sizeof(intptr_t),
                      size_t arg2_size = sizeof(intptr_t)) = 0;
};

};      // namespace v1
};      // namespace isphal
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_ISPBLOCK_H_
