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

#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_ITUNINGDATAPROVIDER_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_ITUNINGDATAPROVIDER_H_

#include <ispblocks/IspBlockControls.h>       // IspBlockControl
#include <mtkcam-core/utils/mapping_mgr/idx_cache.h>  // NSIspTuning::IdxCache

#include <memory>       // std::shared_ptr
#include <type_traits>  // std::is_same

namespace mtk {
namespace isphal {
namespace v1 {

/**
 * ITuningDataProvider is an interface class but basically TuningDataProvider is
 * a version based implementations, this base class is for represent the
 * instance of version based instance. Caller should invoke
 * TuningDataProviderTypeHelper<Version>::Type to cast it when
 * TuningDataProviderTypeHelper<Version>::Valid is true.
 */
class ITuningDataProvider {
 public:
  /**
   * @V0: TuningDataProvider version 1.0
   * @V1: TuningDataProvider version 1.1
   * ...
   */
  enum Version : int {
    V0 = 0,
    V1,
    V2,
    V3,
  };

  /**
  * Feature control enum for TuningProvider
  */
  enum kTuningProviderCmd_T {
    kTuningProviderCmd_getNvram_Feature_interpolation,
    kTuningProviderCmd_CalculateMsf_with_luma_mean,
    kTuningProviderCmd_get_AOV_tuning,
    kTuningProviderCmd_get_AOV_tuning_size,
    kTuningProviderCmd_MaxNum,
  };

// ISP group based ID, describes all SubGroupId. If derived ISP block is not
// built in all pipeline, do not inherit this base class.
struct IspGroupTypeBase {
enum SubGroupId {
     SubGroupId_Undefined = 0,
     SubGroupId_R1,
     SubGroupId_R2,
     SubGroupId_R3,
     SubGroupId_R4,
     SubGroupId_R5,
     SubGroupId_R6,
     SubGroupId_R7,
     SubGroupId_R8,
     SubGroupId_R11,
     SubGroupId_R12,
     SubGroupId_O1,
     SubGroupId_O2,
     SubGroupId_O3,
     SubGroupId_O4,
     SubGroupId_O5,
     SubGroupId_O6,
     SubGroupId_T1,
     SubGroupId_T2,
     SubGroupId_T3,
     SubGroupId_T4,
     SubGroupId_T5,
     SubGroupId_T6,
     SubGroupId_T7,
     SubGroupId_T8,
     SubGroupId_T9,
     SubGroupId_D1,
     SubGroupId_D2,
     SubGroupId_D3,
     SubGroupId_P1A,
     SubGroupId_P1B,
     SubGroupId_E1A,
     SubGroupId_E1B,
     SubGroupId_E1C,
     SubGroupId_Mraw,
     SubGroupId_Mfb,
     SubGroupId_Mss,
   };

constexpr inline static size_t subGroupId2Idx(SubGroupId gid) {
     if (gid == SubGroupId_Undefined)
       return SIZE_MAX;
     return gid - 1;
}

constexpr inline static size_t subGroupId2CtrlIdx(SubGroupId gid) {
  switch (gid) {
    case SubGroupId_R1:
      return 0;
    case SubGroupId_R2:
      return 1;
    case SubGroupId_R3:
      return 2;
    case SubGroupId_T1:
      return 3;
    default:
      return 0;
  }
  return 0;
}
};

static std::shared_ptr<mtk::isphal::v1::ITuningDataProvider> createInstance(
    size_t sensor_index,
    size_t sensor_dev_id,
    uint64_t user_id = 0,
    size_t sensor_id = 0);

 public:
  /**
   * Query version info
   */
  virtual Version getVersion() const = 0;
  virtual int updateConfig(v1_0::IspBlockControl& ctrl,
                           NSIspTuning::IDXCACHE_STAGE stage);
  virtual int updateConfigBy3AStatistics(
      v1_0::IspBlockControl& ctrl,
      NSIspTuning::IDXCACHE_STAGE stage);

  virtual bool revise_ISO_env_with_minISO(int32_t minISO);

  virtual void queryTuningIdxAllModuleCamSys(
      uint32_t module_index_count,
      v1_0::IspBlockControl* ctrl,
      const NSIspTuning::IDXCACHE_STAGE& stage);
  virtual void queryTuningIdxAllModuleImgSys(
      uint32_t module_index_count,
      v1_0::IspBlockControl* ctrl,
      const NSIspTuning::IDXCACHE_STAGE& stage);

  virtual void write_scenario_recorder(
      v1_0::IspBlockControl* ctrl,
      const NSIspTuning::IDXCACHE_STAGE& stage);

  virtual bool readDataForFeature(void* p_out,
    int data_size,
    EModuleDB_T atms_module,
    const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry_with_sys_info)
    = 0;

  virtual bool readDataForFeature(void* p_out,
    int data_size,
    EModuleDB_T atms_module,
    const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry)
    = 0;

  virtual bool readDataForFeature(void* p_out,
    int data_size,
    SW_TOP_DB_MODULE module,
    const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry_with_sys_info)
    = 0;

  virtual bool readDataForFeature(void* p_out,
    int data_size,
    SW_TOP_DB_MODULE module,
    const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry)
    = 0;

  virtual void getLatestMappingInfo(
     CAM_IDX_QRY_COMB_ISP7& output)
     = 0;
  virtual void getLatestMappingInfo(
     CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& output)
     = 0;
  virtual void getStaticObcOfst(
    int& ofst_r, int& ofst_gr, int& ofst_gb, int& ofst_b)
    = 0;
  virtual void setDNGisReleaseDBEnabled(
    bool isReleaseDBEnabled)
    = 0;

  virtual int sendcmd(kTuningProviderCmd_T cmd,
    intptr_t arg1, uint32_t sizeArg1,
    intptr_t arg2, uint32_t sizeArg2)
    = 0;

  virtual EZoom_T map_Zoom_value2index(
    uint32_t const zoom_ratio_x100) const = 0;

 public:
  virtual ~ITuningDataProvider() = default;

 protected:
  ITuningDataProvider() = default;
};

/**
 * Type helper, undefined type will be 'void'.
 *  @tparam Version of ITuningDataProvider.
 */
template <int V>
struct TuningDataProviderTypeHelper {
  typedef void Type;
  enum { Valid = false };
};

};      // namespace v1
};      // namespace isphal
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_ITUNINGDATAPROVIDER_H_
