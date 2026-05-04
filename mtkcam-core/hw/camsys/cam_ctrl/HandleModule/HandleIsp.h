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

#ifndef HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLEISP_H_
#define HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLEISP_H_

#include <memory>
#include <unordered_map>
#include <vector>

#include "../HandleModule/Handle_Settle.h"
#include "../Including/Unitization.h"
#include "../../../../hw/camsys/cam_ctrl/EquipUtility/StorageBuffer.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class Handle_Isp {
 public:
  Handle_Isp() = default;
  virtual ~Handle_Isp() = default;
};

/******************************************************************************
 *
 ******************************************************************************/
class HandleIspCfg {
 public:
  HandleIspCfg() = default;
  virtual ~HandleIspCfg() = default;

 public:
  uint32_t subsample_count = 1;
  uint32_t sensor_mode = 0;
  uint32_t sensor_w = 0;
  uint32_t sensor_h = 0;
  uint32_t ctrl_stage = 0;
  uint32_t ctrl_action = 0;
  NSCam::IMetadata appMeta;
  NSCam::IMetadata halMeta;
  bool isExternalIsp = false;
  uint32_t mMaxVhdrExpNum = 0;
};

/******************************************************************************
 *
 ******************************************************************************/
class HandleIspReCfg {
 public:
  HandleIspReCfg() = default;
  virtual ~HandleIspReCfg() = default;

 public:
  int32_t seamless_sensor_mode = (-1);
  uint32_t target_sensor_w = 0;
  uint32_t target_sensor_h = 0;
  NSCam::IMetadata appMeta;
  NSCam::IMetadata halMeta;
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
template <class _Base_, class _Module_ISP_>
class HandleIsp : public virtual _Base_ {
 public:
  HandleIsp() = default;
  HandleIsp(const char* str, LogInfo const& rLog, uint32_t sensor_id) {
    HANDLE_SETUP(rLog, str, "CAMSYS=HAL_ISP");
    mSensorID = sensor_id;
    mspISP.reset();
    getModuleImpInstance();
  }
  virtual ~HandleIsp() { putModuleImpInstance(); }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  HandleIsp API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  virtual void init(void) { LL3(); }
  virtual void uninit(void) { LL3(); }
  //
  virtual void config([[maybe_unused]] HandleIspCfg const& rIspCfg) { LL3(); }
  virtual void reConfig([[maybe_unused]] HandleIspReCfg const& rIspReCfg) {
    LL3();
  }
  //
  virtual void createInitTuning(void) { LL3(); }
  //
  virtual void getTuningResultant(
      [[maybe_unused]] int32_t sensorId,
      [[maybe_unused]] jobid_t const& reqID,
      [[maybe_unused]] mtk_halisp_metaset const& prevStageCtrlMeta,
      [[maybe_unused]] mtk_halisp_metaset const& thisStageCtrlMeta,
      [[maybe_unused]] mtk::isphal::IspTuningBufferP1& tuning_data,
      [[maybe_unused]] mtk_halisp_metaset& resultMeta) {
    LL3();
  }
  virtual void getTuning(
      [[maybe_unused]] std::vector<jobid_t> const& reqID,
      [[maybe_unused]] uint64_t aaaFrmId,
      [[maybe_unused]] std::vector<mtk_hal3a_metaset*> const& requestQ,
      [[maybe_unused]] mtk::isphal::IspTuningCamsysControl const& ctrl,
      [[maybe_unused]] mtk::isphal::IspTuningBufferP1& tuning_data) {
    LL3();
  }
  virtual void getResult(
      [[maybe_unused]] std::vector<jobid_t> const& reqID,
      [[maybe_unused]] std::vector<mtk_hal3a_metaset*>& requestQ,
      [[maybe_unused]] std::shared_ptr<StorageBuffer::Subscriber>& spSubAao) {
    LL3();
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  LogInfo mLog;

 private:  // the following member MUST NOT be usable/visible in derived class
  int32_t mSensorID = -1;
  //
  // std::unique_ptr<_Module_ISP_>//_Module_ISP_*
  //                     mspISP = nullptr;
  std::shared_ptr<_Module_ISP_> mspISP = nullptr;
  HandleIspCfg mIspCfg;
  HandleIspReCfg mIspReCfg;
  mtk_isp_config mCfgData;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member. (Specific Operation) (Individually Implementation)
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:  // the following member MUST NOT be usable/visible in derived class
  virtual void getModuleImpInstance(void) { LL3(); }
  virtual void putModuleImpInstance(void) { LL3(); }
};

typedef HandleIsp<Handle_Settle, Handle_Isp> HandleIsp_T;

class HandleIspOffline : public HandleIsp_T {
 public:
  HandleIspOffline(const char* str,
                   LogInfo const& rLog,
                   const std::vector<int32_t>& sensorIdList);
  ~HandleIspOffline();
  void getTuningResultant(int32_t sensorId,
                          jobid_t const& reqID,
                          mtk_halisp_metaset const& prevStageCtrlMeta,
                          mtk_halisp_metaset const& thisStageCtrlMeta,
                          mtk::isphal::IspTuningBufferP1& tuning_data,
                          mtk_halisp_metaset& resultMeta) override;

 private:
  mtk::ispcf::IHalISPAdapter* findIsp(int32_t sensorId);

 private:
  std::unordered_map<int32_t, std::shared_ptr<mtk::ispcf::IHalISPAdapter>>
      mIspMap;
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
typedef HandleIsp<HandleIsp_T, mtk::ispcf::IHalISPAdapter> HandleIsp_HAL_T;
/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleIsp_HAL_T::getModuleImpInstance(void);
template <>
void HandleIsp_HAL_T::putModuleImpInstance(void);
template <>
void HandleIsp_HAL_T::config(HandleIspCfg const& rIspCfg);
template <>
void HandleIsp_HAL_T::reConfig(HandleIspReCfg const& rIspReCfg);
template <>
void HandleIsp_HAL_T::getTuning(std::vector<jobid_t> const& reqID,
                                uint64_t aaaFrmId,
                                std::vector<mtk_hal3a_metaset*> const& requestQ,
                                mtk::isphal::IspTuningCamsysControl const& ctrl,
                                mtk::isphal::IspTuningBufferP1& tuning_data);
template <>
void HandleIsp_HAL_T::getResult(
    std::vector<jobid_t> const& reqID,
    std::vector<mtk_hal3a_metaset*>& requestQ,
    std::shared_ptr<StorageBuffer::Subscriber>& spSubAao);

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLEISP_H_
