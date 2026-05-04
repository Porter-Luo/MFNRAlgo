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
#ifndef AAA_UTILS_CAMSYSSETTINGSTORAGE_H_
#define AAA_UTILS_CAMSYSSETTINGSTORAGE_H_

#include <mutex>
#include <functional>
#include <vector>

#include "mtkcam-core/aaa/include/ICamSysSettingStorage.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/MetaData.h"
#include "aaa_hal_policy/PolicyStruct.h"

using NSCam::camsys::pipemgr::isp7::mtk_cam_front_end_setting;
using mtk::hal3a::CamSysSetting;
using std::mutex;
using std::vector;

namespace mtk {
namespace hal3a {

class CamSysSettingStorage : public ICamSysSettingStorage {
 public:
  explicit CamSysSettingStorage(uint32_t sensor_idx);
  virtual ~CamSysSettingStorage() {}

  enum Stage {
    kNone = 0,
    kSetUp,
  };
  static const uint8_t kBufferSize = 4;

  virtual void SetUp();
  virtual void TearDown();
  virtual void Write(std::function<void(CamSysSetting& setting)> func);
  virtual void Read(const uint64_t request_id, bool need_sync,
      uint8_t prev_step,
      std::function<void(const CamSysSetting& setting)> func) const;
  virtual bool HasBufferToRead() const;

 private:
  struct WriteIdx {
    int8_t idx = 0;
    mutable mutex lock = {};
  };

  struct CamSysSetting_t {
    CamSysSetting setting = {};
    uint64_t request_id = 0;
    bool is_valid = false;
  };

  bool m_has_buffer_to_read = false;
  bool m_is_writing = false;
  mutable bool m_is_reading = false;
  uint32_t m_sensor_index = 0;
  CamSysSettingStorage::Stage m_stage = kNone;
  mutable mutex m_life_lock = {};
  WriteIdx write_idx = {};
  vector<CamSysSetting_t> v_ring_buffer = {};
};

}  // namespace hal3a
}  // namespace mtk

#endif  // AAA_UTILS_CAMSYSSETTINGSTORAGE_H_
