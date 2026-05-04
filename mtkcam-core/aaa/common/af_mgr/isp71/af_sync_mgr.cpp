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
#define LOG_TAG "af_sync_mgr"

#include <af_sync_mgr.h>
#include <af_mgr_if.h>

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AfSyncMgr& AfSyncMgr::getInstance() {
  static AfSyncMgr singleton;
  return singleton;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AfSyncMgr::AfSyncMgr() {
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AfSyncMgr::~AfSyncMgr() {}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void AfSyncMgr::main(const uint32_t& sensor_idx,
                     const af_sync_ctrl_param& sync_af_param) {
  af_sync_ctrl_param af_data = sync_af_param;
  af_SyncInfo sCamInfo = {};
  uint32_t i = 0;
  uint32_t i4Master = 0, i4Slave = 0;
  int32_t action_pos = 0;
  bool isOffline = (af_data.sync3a_scenario &
                    mtk::hal3a::kSYNC3A_SCENARIO_OFFLINE_SYNC) ==
                    mtk::hal3a::kSYNC3A_SCENARIO_OFFLINE_SYNC;
  i4Master = af_data.master_idx;

  for (i = 0; i < af_data.v_slave_idx.size(); i++) {
    i4Slave = af_data.v_slave_idx[i];
    if (sensor_idx == i4Slave) {  // Use slave thread to do syncAF
      memset(&sCamInfo, 0, sizeof(sCamInfo));
      switch (af_data.feature_mode) {
        case mtk::hal3a::kMULTI_CAM_FEATURE_MODE_VSDOF:
          sCamInfo.sync_mode = 1;
          break;
        case mtk::hal3a::kMULTI_CAM_FEATURE_MODE_DENOISE:
          sCamInfo.sync_mode = 2;
          break;
        case mtk::hal3a::kMULTI_CAM_FEATURE_MODE_ZOOM:
          sCamInfo.sync_mode = 3;
          sCamInfo.sync_status = AF_SYNC_STATUS_INITLENS;
          break;
        default:
          sCamInfo.sync_mode = 0;
          break;
      }
      if (isOffline) {
        sCamInfo.sync_mode = 3;
        sCamInfo.sync_status = AF_SYNC_STATUS_INITLENS;
      }

      int32_t flag = 1;
      af_Unit units[] = {
        {0, &flag, sizeof(flag)},
        {1, &action_pos, sizeof(action_pos)},
        {2, &sCamInfo, sizeof(sCamInfo)},
        {3, &action_pos, sizeof(action_pos)},
      };
      af_Group group = {sizeof(units) / sizeof(*units), &units[0]};
      IAfMgr::GetInstance(i4Slave).SendAFCtrl(AFCtrl_AfSync,
        &group, sizeof(group), NULL, 0);
      flag = 2;
      IAfMgr::GetInstance(i4Master).SendAFCtrl(AFCtrl_AfSync,
        &group, sizeof(group), NULL, 0);
      flag = 3;
      IAfMgr::GetInstance(i4Slave).SendAFCtrl(AFCtrl_AfSync,
        &group, sizeof(group), NULL, 0);
      flag = 4;
      IAfMgr::GetInstance(i4Master).SendAFCtrl(AFCtrl_AfSync,
        &group, sizeof(group), NULL, 0);
    }
  }
}
