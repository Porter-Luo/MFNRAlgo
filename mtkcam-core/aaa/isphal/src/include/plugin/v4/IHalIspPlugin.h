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

#ifndef AAA_ISPHAL_SRC_INCLUDE_PLUGIN_V4_IHALISPPLUGIN_H_
#define AAA_ISPHAL_SRC_INCLUDE_PLUGIN_V4_IHALISPPLUGIN_H_

// For meta data
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>

// For meta data set
#include <isphal/TuningParam.h>
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h>
#include <mtkcam-interfaces/isphal/IHalISPAdapter.h>
#include <mtkcam-interfaces/isphal/IspTuningMeta.h>

// std c++
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace mtk {
namespace ispcf {

enum kISPPLUGIN_BUF_T {
  kISPPLUGIN_UNKNOWN_BUF = 0,
  kISPPLUGIN_LTM_BUF,
  kISPPLUGIN_BIT_INFO,
  kISPPLUGIN_C3D_TBL_CUSTOM
};

typedef struct {
  mtk::isphal::v1_0::IspPerframeControl* cam_info;
  mtk::isphal::v1_0::IspReadOnlyControl* cam_info_3a;
} ISP_CAMERA_INFO;

class IHalIspPlugin {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

 public:
  virtual bool isMatchPluginCamSys(
      const std::tuple<int, int>& method,
      const mtk_hal3a_metaset& control_from_camsys) = 0;

  virtual bool isMatchPluginCamSysReproc(
      const std::tuple<int, int>& method,
      const mtk_halisp_metaset& control_from_camsys,
      const mtk_halisp_metaset& control_imgsys,
      const mtk::isphal::IspTuningControl& tuning_control) = 0;

  virtual bool isMatchPluginImgSys(
      const std::tuple<int, int>& method,
      const mtk_halisp_metaset& control_from_camsys,
      const mtk_halisp_metaset& control_imgsys,
      const mtk::isphal::IspTuningControl& tuning_control) = 0;

  virtual bool doImgSysPreProc(
      const mtk_halisp_metaset& control_from_camsys,
      const mtk_halisp_metaset& control_imgsys,
      const mtk::isphal::IspTuningControl& tuning_control,
      const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
      const mtk::isphal::IspTuningBufferP2& tuning_data,
      std::pair<std::string,
                std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>*
          result) = 0;

  virtual bool doImgSysPostProc(
      const mtk_halisp_metaset& control_from_camsys,
      const mtk_halisp_metaset& control_imgsys,
      const mtk::isphal::IspTuningControl& tuning_control,
      const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
      const mtk::isphal::IspTuningBufferP2& tuning_data,
      mtk::isphal::v1_0::ExifInfoP2& exif,
      const mtk::isphal::v1_0::IspImgSysControl& imgsys_info) = 0;

  virtual bool updateCamsysResult(uint64_t frmId,
                                  const mtk_frame_info& frame_info,
                                  ISP_CAMERA_INFO& ispCameraInfo,
                                  mtk_hal3a_metaset* result) = 0;

  virtual bool doCamSysPostProc(
      uint64_t frmId,
      const std::vector<mtk::hal3a::v1_0::mtk_hal3a_metaset*>& requestQ,
      const isphal::IspTuningCamsysControl& tuning_control,
      isphal::IspTuningBufferP1& tuning_data) = 0;

  virtual bool doCamSysReprocPostProc(
      const mtk_halisp_metaset& control_from_camsys,
      const mtk_halisp_metaset& control_imgsys,
      const mtk::isphal::IspTuningControl& tuning_control,
      mtk::isphal::IspTuningBufferP1& tuning_data) = 0;

 protected:
  IHalIspPlugin() = default;

  /**
   * Copy and move an instance were forbidden since the IHalIspPlugin was
   * always managed by std::unique_ptr<T>
   */
  IHalIspPlugin(const IHalIspPlugin&) = delete;
  IHalIspPlugin(IHalIspPlugin&&) = delete;

 public:
  virtual ~IHalIspPlugin() = default;
};

class IHalIspPluginFactory {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

 public:
  virtual std::shared_ptr<IHalIspPlugin>
    createPlugin(int32_t sensor_idx) = 0;

 protected:
  IHalIspPluginFactory() = default;

 public:
  virtual ~IHalIspPluginFactory() = default;
};


};      // namespace ispcf
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_PLUGIN_V4_IHALISPPLUGIN_H_
