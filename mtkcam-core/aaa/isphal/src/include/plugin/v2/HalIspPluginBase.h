/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#ifndef AAA_ISPHAL_SRC_INCLUDE_PLUGIN_V2_HALISPPLUGINBASE_H_
#define AAA_ISPHAL_SRC_INCLUDE_PLUGIN_V2_HALISPPLUGINBASE_H_

#include <aaa_log.h>

#include <IHalIsp.h>
#include <IHalIspPlugin.h>

// v4l2 part
#include <isphal/TuningParam.h>

#include <deque>   // std: queue
#include <memory>  // std: unique_ptr
#include <mutex>   // std: mutex
#include <string>  // std: string
#include <tuple>   // std: tuple
#include <unordered_set>
#include <utility>  // std: pair
#include <vector>   // std: vector

namespace mtk {
namespace ispcf {

typedef std::tuple<int, int, int, int> Tup;

struct tuple_hash {
  std::size_t operator()(const Tup& tup) const {
    return (get<0>(tup)) ^ (get<1>(tup)) ^ (get<2>(tup)) ^ (get<3>(tup));
  }
};

class HalIspPluginBase : public IHalIspPlugin {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  //    Ctor/Dtor.
  explicit HalIspPluginBase(int32_t const i4SensorIdx,
                            std::unordered_set<Tup, tuple_hash>* select_method,
                            std::string plugin_name);
  explicit HalIspPluginBase(int32_t const i4SensorIdx,
                            std::unordered_set<Tup, tuple_hash>* select_method);
  HalIspPluginBase() {}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  virtual bool isMatchPluginCamSys(
    const std::tuple<int, int, int, int>& method,
    const mtk_hal3a_metaset& control_from_camsys);

  virtual bool isMatchPluginCamSysReproc(
    const std::tuple<int, int, int, int>& method,
    const mtk_halisp_metaset& control_from_camsys,
    const mtk_halisp_metaset& control_imgsys,
    const mtk::isphal::IspTuningControl& tuning_control);

  virtual bool isMatchPluginImgSys(
    const std::tuple<int, int, int, int>& method,
    const mtk_halisp_metaset& control_from_camsys,
    const mtk_halisp_metaset& control_imgsys,
    const mtk::isphal::IspTuningControl& tuning_control);

  virtual bool doImgSysPreProc(
      const mtk_halisp_metaset& control_from_camsys,
      const mtk_halisp_metaset& control_imgsys,
      const mtk::isphal::IspTuningControl& tuning_control,
      const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
      const mtk::isphal::IspTuningBufferP2& tuning_data,
      std::pair<std::string,
                std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>*
          result) {
    return true;
  }

  virtual bool doImgSysPostProc(
      const mtk_halisp_metaset& control_from_camsys,
      const mtk_halisp_metaset& control_imgsys,
      const mtk::isphal::IspTuningControl& tuning_control,
      const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
      const mtk::isphal::IspTuningBufferP2& tuning_data,
      mtk::isphal::v1_0::ExifInfoP2& exif) {
    return true;
  }

  virtual bool updateCamsysResult(uint64_t frmId,
                                  const mtk_frame_info& frame_info,
                                  ISP_CAMERA_INFO& ispCameraInfo,
                                  mtk_hal3a_metaset* result) {
    return true;
  }

  virtual bool doCamSysPostProc(
    uint64_t frmId,
    const std::vector<mtk::hal3a::v1_0::mtk_hal3a_metaset*>& requestQ,
    const isphal::IspTuningCamsysControl& tuning_control,
    isphal::IspTuningBufferP1& tuning_data) {
    return true;
  }

  virtual bool doCamSysReprocPostProc(
      const mtk_halisp_metaset& control_from_camsys,
      const mtk_halisp_metaset& control_imgsys,
      const mtk::isphal::IspTuningControl& tuning_control,
      mtk::isphal::IspTuningBufferP1& tuning_data) {
    return true;
  }

 protected:
  int32_t m_sensor_idx;
  int32_t m_recorder_enable;

 private:
  std::unordered_set<Tup, tuple_hash>* m_select_method;
  std::string m_plugin_name;
};

class HalIspPluginFactoryBase : public IHalIspPluginFactory {
 public:  //    Ctor/Dtor.
  HalIspPluginFactoryBase();
};

};      // namespace ispcf
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_PLUGIN_V2_HALISPPLUGINBASE_H_
