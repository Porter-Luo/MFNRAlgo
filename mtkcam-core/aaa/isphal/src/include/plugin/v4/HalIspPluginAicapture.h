/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
 */
/* MediaTek Inc. (C) 2021. All rights reserved.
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
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek Software")
 * have been modified by MediaTek Inc. All revisions are subject to any receiver's
 * applicable license agreements with MediaTek Inc.
 */

#ifndef AAA_ISPHAL_SRC_INCLUDE_PLUGIN_V4_HALISPPLUGINAICAPTURE_H_
#define AAA_ISPHAL_SRC_INCLUDE_PLUGIN_V4_HALISPPLUGINAICAPTURE_H_

#include <HalIspPluginBase.h>
#include <IHalIsp.h>

// v4l2 part
#include <isphal/TuningParam.h>

// for output buffer
#include <imgsys/mtk_img_metabuf.h>

#include <deque>    // std: queue
#include <mutex>    // std: mutex
#include <memory>   // std: unique_ptr
#include <utility>  // std: pair
#include <vector>   // std: vector
#include <string>   // std: string
#include <tuple>    // std: tuple

namespace mtk {
namespace ispcf {

class HalIspPluginAicapture : public HalIspPluginBase {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  //    Ctor/Dtor.
  explicit HalIspPluginAicapture(int32_t const i4SensorIdx);
  HalIspPluginAicapture() {}
  virtual ~HalIspPluginAicapture() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  virtual bool isMatchPluginImgSys(
    const std::tuple<int, int>& method,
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
      std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>* result);

  bool doAinrPreProc(
    const mtk_halisp_metaset& control_from_camsys,
    const mtk_halisp_metaset& control_imgsys,
    const mtk::isphal::IspTuningControl& tuning_control,
    const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
    const mtk::isphal::IspTuningBufferP2& tuning_data,
    std::pair<std::string,
      std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>* result);

  bool doAihdrPreProc(
    const mtk_halisp_metaset& control_from_camsys,
    const mtk_halisp_metaset& control_imgsys,
    const mtk::isphal::IspTuningControl& tuning_control,
    const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
    const mtk::isphal::IspTuningBufferP2& tuning_data,
    std::pair<std::string,
      std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>* result);

  bool doAIMUBHDRPreProc(
    const mtk_halisp_metaset& control_from_camsys,
    const mtk_halisp_metaset& control_imgsys,
    const mtk::isphal::IspTuningControl& tuning_control,
    const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
    const mtk::isphal::IspTuningBufferP2& tuning_data,
    std::pair<std::string,
      std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>* result);

  bool doAIMUBLDRPreProc(
    const mtk_halisp_metaset& control_from_camsys,
    const mtk_halisp_metaset& control_imgsys,
    const mtk::isphal::IspTuningControl& tuning_control,
    const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
    const mtk::isphal::IspTuningBufferP2& tuning_data,
    std::pair<std::string,
      std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>* result);

  virtual bool doImgSysPostProc(
    const mtk_halisp_metaset& control_from_camsys,
    const mtk_halisp_metaset& control_imgsys,
    const mtk::isphal::IspTuningControl& tuning_control,
    const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
    const mtk::isphal::IspTuningBufferP2& tuning_data,
    mtk::isphal::v1_0::ExifInfoP2& exif,
    const mtk::isphal::v1_0::IspImgSysControl& imgsys_info);

  bool doAinrPostProc(
    const mtk_halisp_metaset& control_from_camsys,
    const mtk_halisp_metaset& control_imgsys,
    const mtk::isphal::IspTuningControl& tuning_control,
    const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
    const mtk::isphal::IspTuningBufferP2& tuning_data);

  bool doAihdrPostProc(
    const mtk_halisp_metaset& control_from_camsys,
    const mtk_halisp_metaset& control_imgsys,
    const mtk::isphal::IspTuningControl& tuning_control,
    const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
    const mtk::isphal::IspTuningBufferP2& tuning_data);

  bool doAIMUBHDRPostProc(
    const mtk_halisp_metaset& control_from_camsys,
    const mtk_halisp_metaset& control_imgsys,
    const mtk::isphal::IspTuningControl& tuning_control,
    const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
    const mtk::isphal::IspTuningBufferP2& tuning_data);

  bool doAIMUBLDRPostProc(
    const mtk_halisp_metaset& control_from_camsys,
    const mtk_halisp_metaset& control_imgsys,
    const mtk::isphal::IspTuningControl& tuning_control,
    const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
    const mtk::isphal::IspTuningBufferP2& tuning_data);

  bool doAICapLscPostProc(
    const mtk_halisp_metaset& control_from_camsys,
    const mtk_halisp_metaset& control_imgsys,
    const mtk::isphal::IspTuningControl& tuning_control,
    const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
    const mtk::isphal::IspTuningBufferP2& tuning_data,
    const mtk::isphal::v1_0::IspImgSysControl& imgsys_info);

 private:
  bool m_had_hist = false;
  mtk_img_uapi_meta_raw_stats_cfg m_meta_buffer = {};
  mtk::isphal::v1_0::SpecialBitInfo m_bit_info;
};

class HalIspPluginAicaptureFactory : public HalIspPluginFactoryBase {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  virtual std::shared_ptr<IHalIspPlugin>
    createPlugin(int32_t sensor_idx);
};

};      // namespace ispcf
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_PLUGIN_V4_HALISPPLUGINAICAPTURE_H_
