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
#ifndef AAA_INCLUDE_ICAMSYSSETTINGSTORAGE_H_
#define AAA_INCLUDE_ICAMSYSSETTINGSTORAGE_H_

#include <aaa_hal_metabuf.h>

#include <functional>
#include <memory>

#include "mtkcam-core/aaa/include/ICamSysSettingStorage.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/MetaData.h"
#include "aaa_hal_policy/PolicyStruct.h"
using NSCam::camsys::pipemgr::isp7::mtk_cam_front_end_setting;

namespace mtk {
namespace hal3a {

struct CamSysSetting : v1_0::mtk_3a_raw_metaes {
  uint64_t request_id = 0;
  uint64_t setting_id = 0;
  uint64_t result_id = 0;
  uint64_t stats_aao_number = 0;
  bool is_initial_request = false;
  // mtk_hal3a_setting
  mtk_cam_uapi_meta_mraw_stats_cfg mraw_meta[VC_MAX_NUM] = {};
  mtk_cam_front_end_setting driver_setting = {};
  NSCam::MRect ai3ao_crop = {};
  //
  FlashCtrlPolicyOutput flash_ctrl_policy = {};
};

class ICamSysSettingStorage {
 protected:
  virtual ~ICamSysSettingStorage() {}

 public:
  static std::shared_ptr<ICamSysSettingStorage> GetInstance(
                                        const uint32_t sensor_idx);

  virtual void SetUp() = 0;
  virtual void TearDown() = 0;
  virtual void Write(std::function<void(CamSysSetting& setting)> func) = 0;
  virtual void Read(const uint64_t request_id, bool need_sync,
      uint8_t prev_step,
      std::function<void(const CamSysSetting& setting)> func) const = 0;
  virtual bool HasBufferToRead() const = 0;
};  // ICamSysSettingStorage

}  // namespace hal3a
}  // namespace mtk

#endif  // AAA_INCLUDE_ICAMSYSSETTINGSTORAGE_H_
