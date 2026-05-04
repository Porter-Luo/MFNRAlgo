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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#include "pipeline/hwnode/p2/P2_DrawIDPlugin.h"

#include <algorithm>
#include <string>
#include <vector>
#include <utility>

#include "P2_DebugControl.h"
#define P2_CLASS_TAG DrawIDPlugin
#define P2_TRACE TRACE_P2_DRAWID_PLUGIN
#include "P2_LogHeader.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_PROC_COMMON);

namespace P2 {

P2DrawIDPlugin::P2DrawIDPlugin() {
  TRACE_FUNC_ENTER();
  mDrawIDMgr = std::make_unique<P2DrawIDMgr>();
  TRACE_FUNC_EXIT();
}

P2DrawIDPlugin::~P2DrawIDPlugin() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MBOOL P2DrawIDPlugin::onPlugin(const P2Img* img) {
  TRACE_FUNC_ENTER();
  const auto& p2Dbg = img->getP2Debug();
  if (p2Dbg && isValid(img) && img->getDir() & IO_DIR_OUT &&
      (img->getID() == OUT_YUV || img->getID() == OUT_JPEG_YUV)) {
    std::vector<mcam::IImageBuffer*> buffers = img->getIImageBufferPtrs();
    MBOOL drawTS = buffers.size() > 1;
    char imgType = img->isDisplay() ?
                  NSCam::Feature::P2Util::P2DrawIDMgr::TYPE_DISP :
                  img->isRecord() ?
                    NSCam::Feature::P2Util::P2DrawIDMgr::TYPE_REC :
                      NSCam::Feature::P2Util::P2DrawIDMgr::TYPE_DEFAULT;
    MUINT32 sID = img->getSensorData().mSensorID;
    const DrawIDData& data = p2Dbg->mDrawDataMap[sID];
    for (mcam::IImageBuffer* ptr : buffers) {
      if (ptr) {
        TRACE_FUNC("draw + img(type: %c)", imgType);
        mDrawIDMgr->draw(
          data, imgType, ptr, drawTS, p2Dbg->mP2Res.get());
        TRACE_FUNC("draw -");
      } else {
        MY_LOGW("invalid ptr=NULL img=%p", img);
      }
    }
  }
  TRACE_FUNC_EXIT();
  return MFALSE;
}

MBOOL P2DrawIDPlugin::isEnabled() const {
  return (mDrawIDMgr != NULL) ? mDrawIDMgr->isEnabled() : MFALSE;
}

}  // namespace P2
