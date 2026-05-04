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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#include "../../../feature/common/fwmvp/FWMVP_Common.h"

#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>

#define ILOG_MODULE_TAG FWMVP_Common
#define ILOG_TRACE 0
#include <mtkcam-core/feature/utils/log/ILogHeader.h>
CAM_ULOG_DECLARE_MODULE_ID(MOD_FWMVP);
#include <mtkcam-core/feature/utils/p2/P2Trace.h>

#include <tuple>
#include <vector>

namespace NSCam {
namespace FWMVP {

int LOG_LEVEL = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.fwmvp.log", 1);

bool setSize(MTKHwme* fwmvp, const MmapSize& mmapSize) {
  bool ret = true;
  MEMVP_INIT_PARAM_STRUCT initInfo;
  initInfo.FW_ME_MVP_L0IMGWD = mmapSize.L0_width;
  initInfo.FW_ME_MVP_L0IMGHT = mmapSize.L0_height;
  initInfo.FW_ME_MVP_IN_MMAP_STRIDE   = mmapSize.in_stride;
  initInfo.FW_ME_MVP_OUT_MMAP_STRIDE0 = mmapSize.out_stride0;
  initInfo.FW_ME_MVP_OUT_MMAP_STRIDE1 = mmapSize.out_stride1;
  initInfo.FW_ME_MVP_OUT_MMAP_STRIDE2 = mmapSize.out_stride2;
  CAT_LOGD("[CAT][MCNR] FWMVP:1 fw_mvp_l0_wd:%d fw_mvp_l0_ht:%d",
          initInfo.FW_ME_MVP_L0IMGWD, initInfo.FW_ME_MVP_L0IMGHT);

  MRESULT result = fwmvp->HwmeInit(&initInfo, NULL);
  if (result != S_HWME_OK) {
    MY_LOGE("fwmvp: HwmeInit failed: (%dx%d)", initInfo.FW_ME_MVP_L0IMGWD,
            initInfo.FW_ME_MVP_L0IMGHT);
    ret = false;
  }
  return ret;
}

bool setInput(MTKHwme* fwmvp, const MmapAddr& inAddr) {
  bool ret = true;
  MEMVP_SET_PROC_INFO_STRUCT inInfo;
  inInfo.mv_x = inAddr.addr_x;
  inInfo.mv_y = inAddr.addr_y;
  CAT_LOGD("[CAT][MCNR] FWMVP:1 mv_x_valid:%d mv_y_valid:%d",
           (inInfo.mv_x != NULL), (inInfo.mv_y != NULL));
  MRESULT result =
      fwmvp->HwmeFeatureCtrl(HWME_FEATURE_SET_PROC_INFO, &inInfo, NULL);
  if (result != S_HWME_OK) {
    MY_LOGE("fwmvp: HwmeFeatureCtrl(SET_PROC_INFO) failed: mv(%p,%p)",
            inInfo.mv_x, inInfo.mv_y);
    ret = false;
  }
  return ret;
}

bool run(MTKHwme* fwmvp,
         const std::vector<MmapAddr>& outAddr) {
  bool ret = true;
  int outputNum = outAddr.size();
  if (0 >= outputNum || outputNum > MAX_FWMVP_OUT) {
    MY_LOGE("exceeds max output size: %d", MAX_FWMVP_OUT);
    return false;
  }

  const auto& out_0 = outAddr[0];
  const auto& out_1 = (outputNum >= 2)? outAddr[1] : MmapAddr();
  const auto& out_2 = (outputNum >= 3)? outAddr[2] : MmapAddr();

  MEMVP_PROC_OUT_STRUCT outInfo;
  outInfo.dsmap_x0 = out_0.addr_x;
  outInfo.dsmap_y0 = out_0.addr_y;
  outInfo.dsmap_x1 = out_1.addr_x;
  outInfo.dsmap_y1 = out_1.addr_y;
  outInfo.dsmap_x2 = out_2.addr_x;
  outInfo.dsmap_y2 = out_2.addr_y;

  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "FWMVP:algo");
  MRESULT result = fwmvp->HwmeMain(NULL, &outInfo);
  if (result != S_HWME_OK) {
    MY_LOGE("fwmvp: HwmeMain failed(%d): ds0(%p,%p) ds1(%p,%p) ds2(%p,%p)",
            result, outInfo.dsmap_x0, outInfo.dsmap_y0, outInfo.dsmap_x1,
            outInfo.dsmap_y1, outInfo.dsmap_x2, outInfo.dsmap_y2);
    ret = false;
  }
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  return ret;
}

}  // namespace FWMVP
}  // namespace NSCam

