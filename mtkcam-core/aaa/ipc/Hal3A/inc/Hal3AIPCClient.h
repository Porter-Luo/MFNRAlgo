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
#ifndef AAA_IPC_HAL3A_INC_HAL3AIPCCLIENT_H_
#define AAA_IPC_HAL3A_INC_HAL3AIPCCLIENT_H_

// #define USE_FAKE_MTK_IPC
// #define HAL3A_DEBUG_NO_IPC

#include <Hal3AIPCCommon.h>
#include <IIPCClient.h>
#include <IPCClientFactory.h>
#include <IPCClientShmMgr.h>
#include <IPCCommon.h>
#include <Runner.h>
#include <aaa_hal/IHal3A.h>
#include <mutex>
#include <thread>
#include <vector>
#include <memory>
#ifdef USE_FAKE_MTK_IPC
#include <IPCServerFactory.h>
#endif
#include <IPCLog.h>
#include "mtkcam-core/aaahal/aaa_hal_ctrl/aaa_hal_ctrl_def.h"

namespace mtk {
namespace ipc {

#ifdef USE_FAKE_MTK_IPC
using IPCServerFactory = NSCam::ipc::wrapper::IPCServerFactory;
#endif

// For debugging purpose
#define IPC_HAL3A_DIRECT_CALL_PROPERTY "vendor.debug.ipc.hal3a.direct"
enum HAL3A_IPC_FUNC_MASK {
  /* if bit is 1, don't create Hal3A instance on server side. */
  HAL3A_IPC_FUNC_MASK_CREATE = (1 << 0),  // 1 << 0  => 1
  /* if bit is 1, call Init() on client side. */
  HAL3A_IPC_FUNC_MASK_INIT = (1 << 1),  // 1 << 1  => 2
  /* if bit is 1, call Config() on client side. */
  HAL3A_IPC_FUNC_MASK_CONFIG = (1 << 2),  // 1 << 1  => 4
  /* if bit is 1, call Start() on client side. */
  HAL3A_IPC_FUNC_MASK_START = (1 << 3),  // 1 << 2  => 8
  /* if bit is 1, call Stop() on client side. */
  HAL3A_IPC_FUNC_MASK_STOP = (1 << 4),  // 1 << 3  => 16
  /* if bit is 1, call Unint() on client side. */
  HAL3A_IPC_FUNC_MASK_UNINIT = (1 << 5),  // 1 << 1  => 32
  /* if bit is 1, call SetParam() on client side. */
  HAL3A_IPC_FUNC_MASK_SET_PARAM = (1 << 6),  // 1 << 4  => 65
  /* if bit is 1, call DoCalculation() on client side. */
  HAL3A_IPC_FUNC_MASK_DO_CALCULATION = (1 << 7),  // 1 << 5  => 128
  /* if bit is 1, call GetResult() on client side. */
  HAL3A_IPC_FUNC_MASK_GET_RESULT = (1 << 8),  // 1 << 6  => 256
  /* if bit is 1, call Send3ACtrl() on client side. */
  HAL3A_IPC_FUNC_MASK_SEND_3A_CTRL = (1 << 9),  // 1 << 7  => 512
  /* if bit is 1, call Enable3ASetParam() on client side. */
  HAL3A_IPC_FUNC_MASK_ENABLE_3A_SET_PARAM = (1 << 10),  // 1 << 8  => 1024
  /* if bit is 1, call GetSensorStaticInfo() on client side. */
  HAL3A_IPC_FUNC_MASK_GET_SENSOR_STATIC_INFO = (1 << 11),  // 1 << 9  => 2048
};

#define AAO_BUF_SIZE MTK_CAM_UAPI_AAO_MAX_BUF_SIZE

using IPCClientShmMgr = NSCam::ipc::wrapper::IPCClientShmMgr;
using IPCClientFactory = NSCam::ipc::wrapper::IPCClientFactory;
using IIPCClient = NSCam::ipc::wrapper::IIPCClient;

class Hal3AIPCClient : public mtk::hal3a::IHal3A {
 public:
  static IHal3A* getInstance(int32_t const i4SensorOpenIndex);
  static int32_t GetStaticInfo(const uint32_t idx,
                               mtk::hal3a::mtk_hal3a_static_info& info);

  explicit Hal3AIPCClient(const int32_t i4SensorIdx);
  virtual ~Hal3AIPCClient();

  // V1_0
  /**
   * @brief Do 3A transform without statistics
   * @param [in] param: current 3A control params
   * @param [in] last_param: last 3A control params
   * @return
   */
  virtual int32_t FastSwitchTransform(
    const mtk::hal3a::v1_0::mtk_3a_param& param,
    const mtk::hal3a::v1_0::mtk_3a_param& last_param);
  virtual int32_t LightWeightReConfig(
      const mtk::hal3a::v1_0::mtk_3a_config& config);
  virtual int32_t GetHwInitialSetting(
      const mtk::hal3a::v1_0::mtk_3a_config& config,
      mtk::hal3a::v1_0::mtk_hw_initial_setting& result);
  virtual int32_t Init(const mtk::hal3a::v1_0::mtk_3a_init& init);
  virtual int32_t Config(const mtk::hal3a::v1_0::mtk_3a_config& config);
  virtual int32_t Start(const mtk::hal3a::v1_0::mtk_3a_start& start);
  virtual int32_t Stop(const mtk::hal3a::v1_0::mtk_3a_stop& stop);
  virtual int32_t PrePause() { return 0; }
  virtual int32_t Pause();
  virtual int32_t Resume();
  virtual int32_t Uninit(const mtk::hal3a::v1_0::mtk_3a_uninit& uninit);
  // virtual int32_t SetParam(const mtk::hal3a::v1_0::mtk_3a_param& param);
  virtual int32_t DoCalculation(
      const mtk::hal3a::v1_0::mtk_3a_request& request);
  virtual int32_t GetResult(mtk::hal3a::v1_0::mtk_3a_result& result);
  virtual int32_t GetKeyResult(
      mtk::hal3a::v1_0::mtk_3a_key_result& /* key_result */,
      int32_t /* act */) {
    return 0;
  }
  virtual int32_t GetSettingToEnQ(
    uint64_t /* request_id */,
    const mtk::hal3a::enq_policy& /* policy */,
    const mtk_3a_param& /* param */,
    const FlashCtrlPolicyOutput& /* flash_ctrl_policy */,
    const std::shared_ptr<hal3a::mtk_camsys_info>& /* camsys_data */,
    mtk::hal3a::v1_0::mtk_hal3a_setting& /* hal3a_setting */,
    mtk::hal3a::v1_0::mtk_setting_result& /* setting_result */,
    mtk::hal3a::v1_0::mtk_3a_cat_log& /* cat_log */) { return 0; }
  virtual int32_t GetResultByEnQId(uint64_t /* request_id */,
                                   mtk_3a_result& /* result */) { return 0; }
  virtual int32_t On3AFinish(uint64_t /* request_id */) { return 0; }
  virtual int32_t SetParamAF(
      const mtk::hal3a::v1_0::mtk_3a_param& /* param */) { return 0; }
  virtual int32_t DoCalculationAF(
      const mtk::hal3a::v1_0::mtk_af_request& /* request */) { return 0; }
  virtual int32_t GetResultAF(
    mtk::hal3a::v1_0::mtk_lens_result& /* result */) { return 0; }
  virtual int32_t NotifyEventDue(const uint64_t /* request_id */) { return 0; }
  /*
   * Only for build pass, no need to implement for ipc.
   */
  virtual bool IsNeedHighQualityCapture() { return 0; }
  /**
   * @brief multi-cam sync module to update data
   * @param [out] result: module fill result after sync
   * @param [in] isNeedUpdateParam: hack request_id of m_3a_param at offline sync
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t GetResultForceUpdate(const uint64_t /* request_id */,
      mtk::hal3a::v1_0::mtk_3a_result& /* result */,
      bool /* isNeedUpdateParam = 0 */,
      bool /* isUpdatePartial = false */) {
    return 0;
  }

  virtual int32_t Enable3ASetParam(const bool enable);
  virtual int32_t GetSensorStaticInfo(NSCam::SensorStaticInfo* info);
  /**
   * @brief init AOV AE/AWB DB Util
   * @param
   * @return
   * - error code of AW/AWB DB Util init
   */
  virtual int32_t InitAOVDbUtil();
  /**
   * @brief get AOV init info buffer size
   * @param [in] sensor_info: static sensor info
   * @return
   * - AOV init info buffer size
   */
  virtual uint32_t GetAOVInitBufSize(const hal3a::v1_0::mtk_aov_init& init);
  /**
   * @brief get AOV init info
   * @param [in] init_input: input params needed for getting AOV init info
   * @param [in] buf_size: AOV init info buffer size
   * @param [out] p_buf: AOV init info buffer pointer
   * @return
   */
  virtual void GetAOVInitInfo(intptr_t p_buf, const uint32_t buf_size,
                              const hal3a::v1_0::mtk_aov_init& init);
  /**
   * @brief destroy AE/AWB DB Util
   * @param
   * @return
   */
  virtual int32_t UnInitAOVDbUtil();
  /**
   * @brief Prepare calculation data before run sttBufferCore.
   * @param [in] customer structure
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t PrepareCalcData(
      const hal3a::v1_0::mtk_custom_calculation_data& /* custom_calc_data */) {
    IPC_LOGE("Unimplemented function");
    return 0;
  }
  virtual int32_t Set2aDataToLastPool() {
    IPC_LOGE("Unimplemented function");
    return 0;
  }
  virtual int32_t Set2aDataToPool(
      const mtk::hal3a::v1_0::mtk_3a_request& /* request */) {
    IPC_LOGE("Unimplemented function");
    return 0;
  }
  virtual int32_t Sync2ASetting(
      const mtk::hal3a::mtk_sync3a_control_info& info) {
    IPC_LOGE("Unimplemented function");
    return 0;
  }

  // V2_0
  virtual int32_t Config(const mtk::hal3a::v2_0::mtk_3a_config& /* config */) {
    IPC_LOGE("Unimplemented function");
    return 0;
  }

  virtual int32_t DoCalculation(
      const mtk::hal3a::v2_0::mtk_3a_request& /* request */) {
    IPC_LOGE("Unimplemented function");
    return 0;
  }
  virtual int32_t GetResult(mtk::hal3a::v2_0::mtk_3a_result* const /* result */,
                            const bool& /* force_update = false */) {
    IPC_LOGE("Unimplemented function");
    return 0;
  }
  virtual mtk::hal3a::v1_0::mtk_wb_remap_out GetMultiWBRemapping(
          hal3a::mtk_wb_remap_info& /*r_wb_remap_info*/,
          AWB_DEBUG_INFO_T* /*info*/) {
    return mtk::hal3a::v1_0::mtk_wb_remap_out();
  }
  virtual int32_t getStatBufferSize() {
    IPC_LOGE("Unimplemented function");
    return 0;
  }
  virtual int32_t OfflineAWB(const hal3a::mtk_hal3a_offlineAWB_input& /*in*/,
                             hal3a::mtk_hal3a_offlineAWB_output& /*out*/,
                             const hal3a::mtk_awb_gain& /*offlineAWB_gain*/,
                             uint8_t* /*perframeAWB_info*/,
                             AWB_DEBUG_INFO_T* /*exif_info*/,
                             AWB_DEBUG_DATA_T* /*exif_data*/,
                             const mtk_3a_param& /*offlineAWB_3a_param*/,
                             NSCam::TuningUtils::NddData /*ndd_data*/) {
    IPC_LOGE("Unimplemented function");
    return 0;
  }

 protected:
  virtual int32_t _init();
  virtual int32_t _GetStaticInfo(const uint32_t idx,
                                 mtk::hal3a::mtk_hal3a_static_info& info);
  virtual void PrintInitInput(const mtk::hal3a::v1_0::mtk_3a_init& init);
  virtual void PrintConfigInput(const mtk::hal3a::v1_0::mtk_3a_config& config);
  virtual void PrintDoCalculationInput(
      const mtk::hal3a::v1_0::mtk_3a_request& request);
  virtual void PrintGetResultOutput(
      mtk::hal3a::v1_0::mtk_3a_result* const result);

 private:
  virtual int32_t allocateDynamicShm(const char* name,
                                     IPC_SHM_TYPE shmType,
                                     uint32_t size);
  virtual int32_t getDynamicShm(int32_t sensorIdx,
                                const char* name,
                                IPC_SHM_TYPE shmType,
                                int32_t fd,
                                void* targetAddr,
                                uint32_t targetSize,
                                bool& outShmChanged,
                                ShmMemInfo& outShmInfo);

#ifdef USE_FAKE_MTK_IPC
  void StopIPCServer();
  void IPCServerThreadLoop();
#endif

  bool m_bInited;
  IPC_USER m_IPCUser;
  int32_t m_i4SensorIdx;
  IPCClientShmMgr::Identifier m_Id;
  IPCClientShmMgr* m_pShmMgr;
  IIPCClient* m_pIPCClient;
  std::mutex m_Mutex;

  uint32_t m_RawSttBufAAOSize;
  uint32_t m_RawSttBufAAHOSize;
  uint32_t m_RawSttBufLTMSOSize;
  uint32_t m_RawSttBufFLKOSize;
  uint32_t m_RawSttBufTSFOSize;

  uint32_t m_AEMeteringTableSize;
  uint32_t m_AEPlineAnchorSize;
  uint32_t m_AEClusiveRoiSize;
  uint32_t m_AEManualareaRoiSize;
  uint32_t m_LTMAlgoDataSize;
  uint32_t m_METCYInBufferSize;
  uint32_t m_METCYFstBufferSize;

  int32_t m_DbgLog;
  int32_t m_DbgLogExeTime;
  int32_t m_DbgDirectCall;

#ifdef USE_FAKE_MTK_IPC
  std::thread m_IPCServerThread;
  std::mutex m_IPCServerMutex;
  std::condition_variable m_IPCServerCV;
  bool m_ServerRunning;
#endif

  mtk::hal3a::IHal3A* m_Hal3A;
};

}  // namespace ipc
}  // namespace mtk

#endif  // AAA_IPC_HAL3A_INC_HAL3AIPCCLIENT_H_
