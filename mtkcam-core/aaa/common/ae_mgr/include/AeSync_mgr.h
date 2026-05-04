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

/********************************************************************************************
 * LEGAL DISCLAIMER
 *
 * (Header of MediaTek Software/Firmware Release or Documentation)
 *
 * BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND
 *AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 *RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
 *"AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 *EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 *MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER
 *DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE SOFTWARE OF
 *ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR SUPPLIED WITH THE
 *MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY
 *WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 *ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S SPECIFICATION OR TO CONFORM TO
 *A PARTICULAR STANDARD OR OPEN FORUM.
 *
 * BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE WITH
 *THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ************************************************************************************************/
#ifndef AAA_COMMON_AE_MGR_INCLUDE_AESYNC_MGR_H_
#define AAA_COMMON_AE_MGR_INCLUDE_AESYNC_MGR_H_

#include <ae_mgr/common_types.h>
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/ISync3AData.h>  // for Sync2AMode
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <ae_mgr_if.h>
#include <ae_sync_if.h>
#include <custom_ae_algo_if.h>
#include <atomic>
#include <map>
#include <mutex>
#include <string>
#include <vector>

/* input: each cam config info */
typedef struct {
  int32_t i4SensorIdx;
  int32_t i4SensorType;
  bool is_subsample_mode;
} AESYNC_CAM_CONFIG_PARAM_T;

/* input: each cam perframe info */
typedef struct {
  int32_t i4SensorIdx;
  int32_t i4Sync2AMode;
  bool bIsFrameSync;
  bool bIsWorking;
  bool bIsLowFps;
  // refer to enum Mtk3ASync3AScenario in ISync3AData.h
  int32_t i4SyncTiming;
  // for assign fov align info for slave
  // common perframe info should be updated before cam perframe info
  std::vector<mtk::hal3a::fov_align_result> fov_align_info;
} AESYNC_CAM_PERFRAME_PARAM_T;

/* input: common perframe info */
typedef struct {
  int32_t i4MasterSensorIdx;  // sensor index for viewing
  int32_t i4MasterSensorIdxForAE;  // sensor index for AE sync algo
  int32_t i4ZoomRatio;
  // for sync3A, AE sync flow may be actived but actually not be executed
  MBOOL bNoSync;
  AE_SYNC_APP_TYPE AppType;
} AESYNC_CTRL_PARAM_T;

/* member: each cam info */
typedef struct {
  int32_t i4Sync2AMode;
  bool bIsWorking;
  bool bIsLowFps;
  // refer to enum Mtk3ASync3AScenario in ISync3AData.h
  int32_t i4SyncTiming;
  bool bIsSubsampleMode;
  DUALCAM_AE_PARAM_T rAEParam;
} AESYNC_CAM_PARAM_T;

/* AESync mgr ctrl enum */
typedef enum {
  SET_DEVICE_CONFIG_INFO = 0x1,
  SET_DEVICE_PERFRAME_INFO,
  SET_CTRL_INFO
} AESYNC_CTRL_TYPE_T;

/* member: for updating sync direction when 1st online sync */
typedef struct {
  int32_t i4MasterIdx;
  int32_t i4LastSyncTiming;
  int32_t i4LastZoomRatio;
  int32_t i4LastEVIdx;
  bool bReadyToCheck;
} AESYNC_UPDATE_SYNC_DIRECTION_T;

namespace NS3Av3 {
/*******************************************************************************
 *
 *******************************************************************************/
class AESyncMgr {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:  ////    Disallowed.
  //  Copy constructor is disallowed.
  AESyncMgr(AESyncMgr const&);
  //  Copy-assignment operator is disallowed.
  AESyncMgr& operator=(AESyncMgr const&);

 public:  ////
  AESyncMgr();
  ~AESyncMgr();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static AESyncMgr& getInstance();
  int32_t init(int32_t i4SensorIdx);
  int32_t uninit();
  int32_t main(int32_t i4SensorIdx);
  int32_t ctrl(AESYNC_CTRL_TYPE_T id,
               void* in,
               uint32_t in_size,
               void* out,
               uint32_t out_size);
  //+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data member
  //+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  void pack_ae_sync_unit(ae_sync_unit* unit,
                         int32_t cam_id,
                         uint32_t header,
                         uint32_t size,
                         void* ptr,
                         uint32_t& cnt,
                         uint32_t max_cnt,
                         const std::string& unit_type);
  uint32_t get_cam_num(int32_t i4Sync2AMode,
    std::map<int32_t, AESYNC_CAM_PARAM_T> camInfo);
  void update_sync_direction(int32_t i4SensorIdx, int32_t *masterIdx,
    std::map<int32_t, AESYNC_CAM_PARAM_T> camInfo);
  const char* get_Sync2AMode(int32_t mode);
  void printExpTableLog(int32_t i4SensorIdx, ae_exp_setting_tbl* ae_exp_table,
    ae_calc_setting_tbl* ae_calc_table);
  std::atomic<int32_t> m_Users;
  mutable std::mutex m_Lock;
  mutable std::mutex m_copyCtrlInfoLock;
  std::map<int32_t, AESYNC_CAM_PARAM_T> m_mCamInfo;
  AESYNC_CTRL_PARAM_T m_rCtrlInfo;
  AESYNC_UPDATE_SYNC_DIRECTION_T m_rSyncDirInfo;
  int32_t m_i4AESyncLogLevel;
  int32_t m_i4DgbLogI;
  ICustomAeSyncAlgo m_pICustomAeAlgo;
  /* AE algo type decision */
  MINT32 m_i4CustomFlow;
};

};      //  namespace NS3Av3
#endif  // AAA_COMMON_AE_MGR_INCLUDE_AESYNC_MGR_H_
