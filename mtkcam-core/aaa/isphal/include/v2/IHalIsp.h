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

#ifndef AAA_ISPHAL_INCLUDE_V2_IHALISP_H_
#define AAA_ISPHAL_INCLUDE_V2_IHALISP_H_

#include <mtkcam-interfaces/isphal/IHalISPAdapter.h>
#include <isphal/IHalIspFactory.h>     // IHalIspFactory
#include <isphal/utils/VersionInfo.h>  // mtk::isphal::Version
#include <isphal/TuningParam.h>
#include <ispblocks/IspBlockControls.h>

#include <memory>  // std::shared_ptr

namespace mtk {
namespace isphal {
namespace v1 {
/**
 * IHalISP is a reentrant and thread-safe. Caller has no need to deal with data
 * racing problems and memory barriers.
 * Creating IHalIsp directly has been forbidden, caller must invoke
 * IHalIsp::createInstance() to create an instance.
 */
class IHalIsp : public mtk::isphal::IHalIspFactory {
 public:
  /**
   * Create the latest IHalISP instance.
   *  @param[in] sensor_dev Sensor device unique ID.
   *  @param[in] sensor index of the given |sensor_dev|.
   *  @return The instance of IHalIsp.
   */
  static std::shared_ptr<v1::IHalIsp> createInstance(size_t sensor_dev,
                                                     size_t sensor_idx,
                                                     uint64_t user_id);

 public:  // v1.0
  /**
   * Get 3A info from data pool with 3A request number/
   *  @param sensor_idx The configurations that how ISP hal to prepare
   *      P1 ISP settings.
   *  @param magic_num The P1 ISP settings and other outputs.
   *  @param subsample_count The sub-sample count. (Not used now)
   *  @param cam_info_3a The buffer to save LSC/CAC info from 3A.
   *  @param cam_info The buffer to save other info from 3A.
   *  @param i4DbCheckLogEn Log debug adb for CAT check db mapping key.
   *  @return Returns 0 for ok, otherwise checks GNU error code.
   */
  virtual bool get3AResult(size_t sensor_idx,
                           uint64_t magic_num,
                           int32_t subsample_count,
                           mtk::isphal::v1_0::IspReadOnlyControl* cam_info_3a,
                           mtk::isphal::v1_0::IspBlockControl* cam_info,
                           int32_t i4DbCheckLogEn) = 0;
  /**
   * Prepare ISP settings for Mediatek P1 ISP driver according to the
   * configurations of |tuning_param|.
   *  @param tuning_param The configurations that how ISP hal to prepare
   *      P1 ISP settings.
   *  @param p_return The P1 ISP settings and other outputs.
   *  @return Returns 0 for ok, otherwise checks GNU error code.
   */
  virtual int getCamSysMetaTuning(
      mtk::isphal::v1_0::TuningParamP1* tuning_param,
      mtk::isphal::v1_0::ReturnParamP1* p_return) = 0;

  /**
   * Trigger dump in camsys
   * configurations of |tuning_param|.
   *  @param tuning_param The configurations that how ISP hal to prepare
   *      P1 ISP settings.
   *  @param p_return The P1 ISP settings and other outputs.
   *  @return Returns 0 for ok, otherwise checks GNU error code.
   */
  virtual int dump4CamSysModule(
      mtk::isphal::v1_0::TuningParamP1* tuning_param,
      mtk::isphal::v1_0::ReturnParamP1* p_return) = 0;

  /**
   * Report status of camsys
   * configurations of |tuning_param|.
   *  @param tuning_param The configurations that how ISP hal to prepare
   *      P1 ISP settings.
   *  @param p_return The P1 ISP settings and other outputs.
   *  @return Returns 0 for ok, otherwise checks GNU error code.
   */
  virtual int reportStatus4CamSys(
      mtk::isphal::v1_0::TuningParamP1* tuning_param,
      mtk::isphal::v1_0::ReturnParamP1* p_return) = 0;

  /**
   * Prepare ISP settings for Mediatek P2 ISP driver according to the given
   * configurations of |tuning_param|.
   *  @return Returns 0 for ok, otherwise checks GNU error code.
   */
  virtual int getImgSysMetaTuning(
      mtk::isphal::v1_0::TuningParamDip* tuning_param,
      mtk::isphal::v1_0::ReturnParamDip* p_retrun) = 0;

  /**
   * Receive ISP controls from Mediatek middleware and do corresponding handle
   *  @param [in] eISPCtrl: control code
   *  @param [in] iArg1: input1
   *  @param [in] iArg2: input2
   *  @return 0 for ok, otherwise checks POSIX error code. Basically, if the
   *         control is not support, returns -ENOTSUP.
   */
  virtual int sendIspCtrl(mtk::isphal::v1_0::kISPCtrl_HalIsp_T eISPCtrl,
                          intptr_t iArg1,
                          uint32_t sizeArg1,
                          intptr_t iArg2,
                          uint32_t sizeArg2) = 0;

  virtual bool queryISPBufferInfo(mtk_isp_buf_info* bufferInfo) = 0;

  virtual bool setFDInfo2Ctrl(mtk::isphal::v1_0::IspPerframeControl& rP1CamInfo,
       void* prFaces) = 0;


 protected:
  IHalIsp() = default;

  /**
   * Copy and move an instance were forbidden since the IHalIsp was always
   * managed by std::unique_ptr<T>
   */
  IHalIsp(const IHalIsp&) = delete;
  IHalIsp(IHalIsp&&) = delete;

 public:
  virtual ~IHalIsp() = default;
};  // class HalIspImp

};      // namespace v1
};      // namespace isphal
};      // namespace mtk
#endif  // AAA_ISPHAL_INCLUDE_V2_IHALISP_H_
