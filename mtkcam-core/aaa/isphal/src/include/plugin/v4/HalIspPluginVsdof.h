/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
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

#ifndef AAA_ISPHAL_SRC_INCLUDE_PLUGIN_V4_HALISPPLUGINVSDOF_H_
#define AAA_ISPHAL_SRC_INCLUDE_PLUGIN_V4_HALISPPLUGINVSDOF_H_

#include <HalIspPluginBase.h>
#include <IHalIsp.h>

// v4l2 part
#include <isphal/TuningParam.h>

// for output buffer
#include <imgsys/mtk_img_metabuf.h>

#include <ITuningDataProvider.h>
#include <BasicModule/auto/isp/isp_db_Type.h>

#include <deque>    // std: queue
#include <mutex>    // std: mutex
#include <memory>   // std: unique_ptr
#include <utility>  // std: pair
#include <vector>   // std: vector
#include <string>   // std: string

namespace mtk {
namespace ispcf {

class HalIspPluginVsdof : public HalIspPluginBase {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  //    Ctor/Dtor.
  explicit HalIspPluginVsdof(int32_t const i4SensorIdx);
  virtual ~HalIspPluginVsdof();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  virtual bool doImgSysPreProc(
      const mtk_halisp_metaset& control_from_camsys,
      const mtk_halisp_metaset& control_imgsys,
      const mtk::isphal::IspTuningControl& tuning_control,
      const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
      const mtk::isphal::IspTuningBufferP2& tuning_data,
      std::pair<std::string,
                std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>*
          result);

  virtual bool doImgSysPostProc(
    const mtk_halisp_metaset& control_from_camsys,
    const mtk_halisp_metaset& control_imgsys,
    const mtk::isphal::IspTuningControl& tuning_control,
    const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
    const mtk::isphal::IspTuningBufferP2& tuning_data,
    mtk::isphal::v1_0::ExifInfoP2& exif,
    const mtk::isphal::v1_0::IspImgSysControl& imgsys_info);

 private:
  bool doFePostProc(const uint32_t stage,
                    mtk_img_uapi_regmap_raw_dfe& fe);
  bool doWpePostProc(const uint32_t stage,
                     mtk_img_uapi_regmap_raw_wpe& wpe_a,
                     mtk_img_uapi_regmap_raw_wpe& wpe_b,
                     mtk_img_uapi_regmap_raw_wpe& wpe_c);
  bool doDvsPostProc(const uint32_t stage, const uint32_t action,
                     mtk_img_uapi_regmap_raw_dvs& dvs);
  bool doDvpPostProc(const uint32_t stage, const uint32_t action,
                     mtk_img_uapi_regmap_raw_dvp& dvp);
  bool doDvgfPostProc(const uint32_t stage, const uint32_t action,
                      mtk_img_uapi_regmap_raw_dvgf& dvgf);
  bool doBokF0PostProc(const uint32_t stage,
                       const mtk::isphal::v1_0::IspImgSysControl& imgsys_info,
                       mtk_img_uapi_regmap_raw_bok& bok);
  bool doBokF1PostProc(const uint32_t stage,
                       const mtk::isphal::v1_0::IspImgSysControl& imgsys_info,
                       mtk_img_uapi_regmap_raw_bok& bok);

  void getBokKernel(const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry,
                    std::vector<int32_t>& params, const size_t tableIndex);
  void getBokRankWei(const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry,
                     std::vector<int32_t>& params, const size_t tableIndex);

  void retrieveDbParams(
      const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry,
      const NSIspTuning::EModuleDB_T dbKey,
      const size_t dbSize,
      void* dbParams);

 private:
  bool m_had_hist;
  bool m_had_bfme;
  bool m_had_db;
  bool m_logEn;
  //
  double m_bok_f1_gamma = 50;
  double m_bok_f0_gamma = 10;
  int32_t m_bok_kernel_shape = -1;
  //
  int64_t m_first_frame_feature_hint = -1;
};

class HalIspPluginVsdofFactory : public HalIspPluginFactoryBase {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  virtual std::shared_ptr<IHalIspPlugin>
    createPlugin(int32_t sensor_idx);
};


};      // namespace ispcf
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_PLUGIN_V4_HALISPPLUGINVSDOF_H_
