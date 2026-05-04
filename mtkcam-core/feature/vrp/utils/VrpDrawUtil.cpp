/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#include <string>
#include "../inc/utils/VrpDrawUtil.h"
#define LOG_TAG "VRP-DRAW"
#include "../inc/utils/VrpLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_VRP_P2A);
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"

namespace NSCam {
namespace Vrp {

VrpDrawUtil::VrpDrawUtil() {
  bool needDraw = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.vrp.draw", 0);
  setEnable(needDraw);
  LOGI("needDraw: %d", needDraw);
}

VrpDrawUtil::~VrpDrawUtil() {
}

void VrpDrawUtil::draw(
  mcam::IImageBuffer* imgbuf,
  IMetadata* halMeta,
  IMetadata* outHalMeta,
  IMetadata* appMeta
) {
  if (!isEnableDraw() || imgbuf == nullptr ||
      isHalUfbcFormat(static_cast<EImageFormat>(imgbuf->getImgFormat())) ||
      isHalAfbcFormat(static_cast<EImageFormat>(imgbuf->getImgFormat())))
     return;

  DrawIDData drawIDData;
  int frameNum = 0;
  if (!IMetadata::getEntry<MINT32>(
        halMeta, MTK_PIPELINE_FRAME_NUMBER, frameNum)) {
    LOGD("cannot get MTK_PIPELINE_FRAME_NUMBER");
  }

  P2Res p2Res;
  IMetadata::IEntry costInfo =
    outHalMeta->entryFor(MTK_POSTPROC_MCNR_COST_INFO);
  if (!costInfo.isEmpty()) {
    int currCostLevel = costInfo.itemAt(0, Type2Type<MINT32>());
    int prevCostLevel = costInfo.itemAt(1, Type2Type<MINT32>());
    p2Res.setCostLevel(RESGID_A, currCostLevel, prevCostLevel);
  }

  mDrawIDMgr.fill(drawIDData, frameNum,  halMeta, appMeta);
  mDrawIDMgr.draw(drawIDData, P2DrawIDMgr::TYPE_DISP, imgbuf, true, &p2Res);
}

};  // namespace Vrp
};  // namespace NSCam
