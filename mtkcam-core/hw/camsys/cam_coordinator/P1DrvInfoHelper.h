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

#ifndef HW_CAMSYS_CAM_COORDINATOR_P1DRVINFOHELPER_H_
#define HW_CAMSYS_CAM_COORDINATOR_P1DRVINFOHELPER_H_
//
#include <unordered_map>
#include <mutex>
#include <memory>
#include <vector>
//
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/def/ImageDesc.h"
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {
class P1DrvInfoHelper {
 public:
  P1DrvInfoHelper();
  ~P1DrvInfoHelper();

 public:
  static auto convertRawFormatToPipeFormat(
                      ImageDescRawType const& rawFormat)
                      -> pipemgr::isp7::RawFormat;
  static auto convertBinToPipeBin(
                      camcoordinator::Bin const binFlag)
                      -> pipemgr::isp7::BinSwitch;
  static auto revertBinToCoordinatorBin(
                      pipemgr::isp7::BinSwitch const binSwitch)
                      -> camcoordinator::Bin;
  // check current image format if raw format or not.
  static auto isRawBayerImageFormat(
                      uint32_t const& format)
                      -> bool;
  static auto queryTotalRawNum()
                      -> uint32_t;
  static auto queryMetaFormat(
                      pipemgr::isp7::NodeId drvNodeId,
                      uint32_t &dataformat,
                      uint32_t &buffersize)
                      -> bool;
  static auto queryMetaFormat(
                      const uint32_t sensorId,
                      const uint32_t scenario,
                      const uint32_t pipelineSchema,
                      uint32_t& dataformat,
                      uint32_t& buffersize)
                      -> bool;
  static auto queryBufferDepth(
                      uint32_t &depth)
                      -> bool;
  static auto convertSensorRawFormatToDriver(
                      MUINT16 const imageFormat,
                      uint32_t& convertedFormat)
                      -> bool;
  static auto convertRawFormatToUnpackFormat(
                      MUINT16 const imageFormat,
                      uint32_t& convertedFormat)
                      -> bool;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_CAM_COORDINATOR_P1DRVINFOHELPER_H_
