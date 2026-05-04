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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_76_IBUF_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_76_IBUF_H_

#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>

#include <memory>
#include <string>

namespace NSCam {
namespace aicapture {

class IBuf {
 public:
  struct Param {
    std::string name;
    MUINT32 w;
    MUINT32 h;
    MUINT32 fmt;
    MUINT32 pixel_align;
    MUINT32 byte_align;
    MBOOL need_va;
    MBOOL need_early_map;
    Param(const char* _name, MUINT32 _w, MUINT32 _h, MUINT32 _fmt)
        : name(_name)
        , w(_w)
        , h(_h)
        , fmt(_fmt)
        , need_early_map(MTRUE)
        , pixel_align(0)
        , byte_align(0)
        , need_va(MTRUE)
    {}
    Param(const char* _name, MSize _size, MUINT32 _fmt)
        : name(_name)
        , w(_size.w)
        , h(_size.h)
        , fmt(_fmt)
        , need_early_map(MTRUE)
        , pixel_align(0)
        , byte_align(0)
        , need_va(MFALSE)
    {}
  };

 public:
    // create IBuf without buffer allocation
    static std::shared_ptr<IBuf> create(struct Param &param);
    // create IBuf with buffer allocation
    static std::shared_ptr<IBuf> alloc(struct Param &param);

 public:
    // do buffer allocation
    virtual MBOOL alloc() = 0;
    // do buffer re-allocation
    virtual MBOOL realloc(const mcam::IImageBuffer* buf_in) = 0;
    // block until buf allocated
    virtual std::shared_ptr<mcam::IImageBuffer> get() = 0;
    // unlock the buf when free
    virtual MBOOL free() = 0;

 public:
    virtual ~IBuf() {}
};  // class IBuf

};  // namespace aicapture
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_76_IBUF_H_
