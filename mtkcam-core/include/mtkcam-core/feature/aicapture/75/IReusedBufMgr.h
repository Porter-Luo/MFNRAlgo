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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_75_IREUSEDBUFMGR_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_75_IREUSEDBUFMGR_H_

#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>

#include <memory>
#include <string>
#include <vector>

namespace NSCam {
namespace aicapture {

class IReusedBuf {
 public:
  class ICookie {
   public:
    virtual void notify();
    virtual void wait();
    virtual ~ICookie() {}
  };  // ICookie

 public:
  virtual size_t size_in_byte();

  /* TODO(MTK) design for timeout machanism */
  virtual MBOOL waitAvailable() = 0;
  virtual std::shared_ptr<mcam::IImageBuffer> getBuf() = 0;
  virtual ~IReusedBuf() {}
};  // IReusedBuf

class IReusedBufMgr {
 public:
  using Cookie = IReusedBuf::ICookie;

 public:
  struct Param {
    std::string name;
    MUINT32 w;
    MUINT32 h;
    MUINT32 fmt;
    MUINT32 pixel_align = 0;
    MUINT32 byte_align = 0;
  };

 public:
  static std::shared_ptr<IReusedBufMgr> create();
  virtual std::shared_ptr<Cookie> recycleBuf(mcam::IImageBuffer* buf) = 0;
  virtual MBOOL getBuf(std::vector<const Param> &params,
                       std::vector<std::shared_ptr<IReusedBuf>> &bufs) = 0;

  virtual ~IReusedBufMgr() {}
};  // IReusedBufMgr

};  // namespace aicapture
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_75_IREUSEDBUFMGR_H_
