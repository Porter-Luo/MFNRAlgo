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

#ifndef HW_IMGSTREAM_INC_DRV_COMMON_HW_CTRLMETA_H_
#define HW_IMGSTREAM_INC_DRV_COMMON_HW_CTRLMETA_H_

#include <stdint.h>

#include <sstream>
#include <string>

#include "mtkcam-core/hw/imgstream/IImgStreamDef.h"

#include "IApudcUtil.h"
#include "RequestInfo.h"

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 * struct ctrl_meta_t buffer layout
 ******************************************************************************/
size_t  getCtrlMetaSizeInBytes();
void*   getCtrlMetaCommonPart(void* ctrlmeta);
void*   getCtrlMetaDlTable(void* ctrlmeta);


/******************************************************************************
 *
 ******************************************************************************/
struct HandleCtrlMetaParams {
  void*                   pCtrlMeta = nullptr;
  const FrameParams&      frameParams;
  uint32_t                frameIndex;
  uint32_t                totalFrames;
  RequestInfo*            pReqInfo = nullptr;
  ImgInitParam*           pUserParam = nullptr;
  const EIGHTCC&          userid;
  uint64_t                imgstm_inst_value;
  NSCam::NSApuDcUtil::AlgoInfo*
                          pApuAlgoInf = nullptr;
};

struct HandleCtrlmetaParams {
  HandleCtrlMetaParams    params;
  int                     v4l2ModeSel;
  uint32_t                ctrlmetaOffset;
  VNDescBuf*              pCMDescBuf = nullptr;
  void*                   pBufInfo = nullptr;  // struct buf_info*
};

static inline std::string toString(const HandleCtrlMetaParams& o) {
  std::ostringstream oss;
  oss << '{';
  oss << " .frameIndex=" << o.frameIndex
      << " .totalFrames=" << o.totalFrames
      << " }";
  return oss.str();
}

bool HandleCtrlMeta(const HandleCtrlMetaParams& args);
bool handleCtrlmeta(const HandleCtrlmetaParams& args);


/******************************************************************************
 *
 ******************************************************************************/
struct HandleCtrlmetaFromUserParams {
  /**
   * The IImageBuffer pointer to control metadata sent from user(s).
   */
  mcam::IImageBuffer* imgbuf;

  /**
   * struct buf_info*, whose content is filled in this function.
   */
  void*               pBufInfo = nullptr;
};
bool handleCtrlmetaFromUser(const HandleCtrlmetaFromUserParams& args);


}   // namespace NSImgStream
}   // namespace NSCam

#endif  // HW_IMGSTREAM_INC_DRV_COMMON_HW_CTRLMETA_H_
