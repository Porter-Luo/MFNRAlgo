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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#include <mtkcam-core/feature/utils/p2/P2Data.h>

#define LOG_TAG "MtkCam/P2Data"
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#define MY_LOGD(s, ...) CAM_ULOGMD("[%s]" s, __FUNCTION__, ##__VA_ARGS__)

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_PROC_COMMON);
namespace NSCam {
namespace Feature {
namespace P2Util {

const P2ConfigInfo P2ConfigInfo::Dummy;
const P2SensorInfo P2SensorInfo::Dummy;
const P2FrameData P2FrameData::Dummy;
const P2SensorData P2SensorData::Dummy;

P2ConfigInfo::P2ConfigInfo() {}

P2ConfigInfo::P2ConfigInfo(const ILog& log) : mLog(log) {}

P2SensorInfo::P2SensorInfo() {}

P2SensorInfo::P2SensorInfo(const ILog& log,
                           const MUINT32& id,
                           const CameraInfo& cameraInfo)
    : mLog(log),
      mSensorID(id),
      mPlatInfo(P2PlatInfo::getInstance(id)),
      mCameraInfo(cameraInfo) {
  mActiveArray.p.x = cameraInfo.activeArray[0];
  mActiveArray.p.y = cameraInfo.activeArray[1];
  mActiveArray.s.w = cameraInfo.activeArray[2];
  mActiveArray.s.h = cameraInfo.activeArray[3];

  MY_LOGD("Sensor(%d) Active array(%d,%d)(%dx%d)", mSensorID, mActiveArray.p.x,
          mActiveArray.p.y, mActiveArray.s.w, mActiveArray.s.h);
}

P2FrameData::P2FrameData() {}

P2FrameData::P2FrameData(const ILog& log) : mLog(log) {}

P2SensorData::P2SensorData() {}


bool P2Res::setCostLevel(RESGID gid, int currCostL, int prevCostL) {
#define UPDATE_RES_COST(resCost, curr, pre)     \
  do {                                          \
    resCost.mCurrCostL = curr;                  \
    resCost.mPrevCostL = pre;                   \
    resCost.mCostLevelChange = (curr != pre);   \
  } while (0)

  if (gid == RESGID_A) {
    UPDATE_RES_COST(mCostGpA, currCostL, prevCostL);
    return true;
  } else if (gid == RESGID_B) {
    UPDATE_RES_COST(mCostGpB, currCostL, prevCostL);
    return true;
  } else {
    return false;
  }

#undef UPDATE_RES_COST
}

}  // namespace P2Util
}  // namespace Feature
}  // namespace NSCam
