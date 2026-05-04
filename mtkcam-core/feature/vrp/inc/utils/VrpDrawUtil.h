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

#ifndef FEATURE_VRP_INC_UTILS_VRPDRAWUTIL_H_
#define FEATURE_VRP_INC_UTILS_VRPDRAWUTIL_H_

#include "mtkcam-core/feature/utils/p2/P2DrawIDMgr.h"
#include "mtkcam-core/feature/utils/p2/P2Data.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"

using NSCam::Feature::P2Util::P2DrawIDMgr;
using NSCam::Feature::P2Util::P2Res;
using NSCam::Feature::P2Util::DrawIDData;
using NSCam::Feature::P2Util::RESGID_A;

namespace NSCam {
namespace Vrp {

typedef union _draw_ctrl {
  struct {
    unsigned int unique : 1;
    unsigned int magic_num : 1;
    unsigned int iso : 1;
    unsigned int lv : 1;
    unsigned int dac : 1;
    unsigned int img_type : 1;
    unsigned int flk : 1;
    unsigned int expnum : 1;
    unsigned int exp : 1;
    unsigned int cost : 1;
    unsigned int tripod : 1;
    unsigned int db_scenario : 1;
    unsigned int reserve : 23;
  } en_bit;

  unsigned int en;
} draw_ctrl;

struct CostLevelCount {
  int mL0 = 0;
  int mL1 = 0;
  int mL2 = 0;
  int mL3 = 0;
};

class VrpDrawUtil {
 public:
  VrpDrawUtil();
  ~VrpDrawUtil();
  void draw(mcam::IImageBuffer* imgbuf,
            IMetadata* halMeta,
            IMetadata* outHalMeta,
            IMetadata* appMeta);
  bool isEnableDraw() { return mDrawIDMgr.isEnabled(); }
  void setEnable(bool enable) { mDrawIDMgr.setEnable(enable); }

 private:
  P2DrawIDMgr mDrawIDMgr;
  draw_ctrl mDrawCtrl;
};

};  // namespace Vrp
};  // namespace NSCam
#endif  // FEATURE_VRP_INC_UTILS_VRPDRAWUTIL_H_
