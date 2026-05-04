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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_P2DRAWIDMGR_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_P2DRAWIDMGR_H_


#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/std/DebugDrawID.h>
#include "P2Data.h"
#include <string>
#include <memory>
#include <vector>


namespace NSCam {
namespace Feature {
namespace P2Util {

class P2DrawIDMgr {
 public:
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
      unsigned int tsf_mv : 1;
      // unsigned int custom : CUSTOM_MAX;
      unsigned int pd_info : 1;
      unsigned int hdr_mode : 1;
      unsigned int name : 1;
      unsigned int reserve : 16;
    } en_bit;

    unsigned int en;
  } draw_ctrl;

  struct CostLevelCount {
    int mL0 = 0;
    int mL1 = 0;
    int mL2 = 0;
    int mL3 = 0;
  };
  enum Type : char {
    TYPE_DEFAULT = 'x',
    TYPE_DISP = 'd',
    TYPE_REC = 'r'
  };

  P2DrawIDMgr();
  ~P2DrawIDMgr();
  static void fill(DrawIDData& drawIDData, MINT32 mwframeNo,
                   IMetadata* halMeta, IMetadata* p1AppMeta);
  void draw(const DrawIDData& drawIDData, const char imgType,
            mcam::IImageBuffer* ptr, MBOOL drawTS = MFALSE,
            P2Res* p2res = NULL);
  void setEnable(MBOOL value);
  void setName(std::string name);
  MBOOL isEnabled() const;

 private:
  DebugDrawID* mDrawIDUtil = NULL;
  draw_ctrl mDrawCtrl;
  unsigned mlinePixel = 3;
  unsigned mOffsetX;
  unsigned mOffsetY;
  CostLevelCount mGpACount;
  CostLevelCount mGpBCount;
  MBOOL mIsEnable = MFALSE;
  std::string mName = "";
};

}  // namespace P2Util
}  // namespace Feature
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_P2DRAWIDMGR_H_
