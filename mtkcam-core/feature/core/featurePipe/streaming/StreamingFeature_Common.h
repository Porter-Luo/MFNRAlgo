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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATURE_COMMON_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATURE_COMMON_H_

#include <memory>
#include <vector>

#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "MtkHeader.h"

#include "featurePipe/core/include/FatImageBufferPool.h"
#include "featurePipe/core/include/FormatUtil.h"
#include "featurePipe/core/include/GraphicBufferPool.h"
#include "featurePipe/core/include/ImageBufferPool.h"
#include "featurePipe/core/include/SecureBufferPool.h"
#include "featurePipe/core/include/SharedBufferPool.h"

#include "DebugControl.h"
#include "StreamingFeatureData.h"
#include "NextIO_Type.h"

#define SUPPORT_HAL3

#ifdef SUPPORT_HAL3
#define BOOL_SUPPORT_HAL3 (true)
#else
#define BOOL_SUPPORT_HAL3 (false)
#endif

#define VR_WIDTH_8K 7680
#define VR_HEIGHT_8K 4320
#define UHD_VR_WIDTH 3840
#define UHD_VR_HEIGHT 2160
#define FHD_VR_WIDTH 1920
#define FHD_VR_HEIGHT 1080
#define MAX_FULL_WIDTH 4608   // (3840x1.2)
#define MAX_FULL_HEIGHT 2612  // (2176x1.2)
#define DS_IMAGE_WIDTH 320
#define DS_IMAGE_HEIGHT 320
#define MAX_WARP_WIDTH 320
#define MAX_WARP_HEIGHT 320

#define MAX_FULL_SIZE (MSize(MAX_FULL_WIDTH, MAX_FULL_HEIGHT))
#define DS_IMAGE_SIZE (MSize(DS_IMAGE_WIDTH, DS_IMAGE_HEIGHT))
#define MAX_WARP_SIZE (MSize(MAX_WARP_WIDTH, MAX_WARP_HEIGHT))

#define IMG2O_CROP_GROUP 1
#define WDMAO_CROP_GROUP 2
#define WROTO_CROP_GROUP 3

#define PORTID_IN 0
#define PORTID_OUT 1

#define MPoint_STR "%d,%d"
#define MPoint_ARG(p) p.x, p.y
#define MSize_STR "%dx%d"
#define MSize_ARG(s) s.w, s.h
#define MRectF_STR "(%.3fx%.3f)@(%.3f,%.3f)"
#define MRectF_ARG(r) r.s.w, r.s.h, r.p.x, r.p.y

#define MCropRect_STR "(%dx%d)@(%d,%d)"
#define MCropRect_ARG(r) r.s.w, r.s.h, r.p_integral.x, r.p_integral.y
#define MCropF_STR "(%.3fx%.3f)@(%.3f,%.3f)"
#define MCropF_ARG(r) r.s.w, r.s.h, r.p.x, r.p.y
#define MTransF_STR "Offset(%.3f,%.3f) Scale(%.3f,%.3f)"
#define MTransF_ARG(o, s) o.x, o.y, s.w, s.h
#define MSizeF_STR "(%.2fx%.2f)"
#define MSizeF_ARG(s) s.w, s.h
#define MPointF_STR "(%.2f,%.2f)"
#define MPointF_ARG(p) p.x, p.y

#define SFP_ABS(x, y) ((x) > (y) ? (x) - (y) : (y) - (x))

#define SLAVE_POOL_ID 99

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class FrameInInfo {
 public:
  MSize inSize;
  MINT64 timestamp = 0;
};

const char* Fmt2Name(MINT fmt);
MBOOL useMDPHardware();
MBOOL isGrallocFormat(MINT fmt);

MSize toValid(const MSize& size, const MSize& def);
NSCam::EImageFormat toValid(const NSCam::EImageFormat fmt,
                            const NSCam::EImageFormat def);

const char* toPortName(unsigned index);

MBOOL copyImageBuffer(mcam::IImageBuffer* src, mcam::IImageBuffer* dst);

MBOOL existOutBuffer(const SFPIO::GroupOutMap& groupOut, IO_TYPE target);

const char* toStr(GID gid);
GID toGID(SFPIO::GroupID sfpid);
SFPIO::GroupID toSFPOutID(GID gid);


MSize calcDsImgSize(const MSize& src);

MUINT32 allocate(const char* prefix,
                 const std::shared_ptr<IBufferPool>& pool,
                 MUINT32 count);

MBOOL isFHD(const MSize& size);
MBOOL is4K2K(const MSize& size);
MBOOL is8K4K(const MSize& size);
MBOOL isValid(const MSize& size);
MBOOL isValid(const MSizeF& size);
MBOOL isValidCrop(const MSizeF& inputSize, const MRectF& crop);

MVOID accumulateUnion(MRectF& dst, const MRectF& src);
MVOID accumulateUnion(MRectF& dst, const SFPIO::Out& img);

MUINT32 align(MUINT32 val, MUINT32 bits);
MSize align(const MSize& size, MUINT32 bits);

MBOOL syncCache(const BasicImg& img, mcam::CacheCtrl ctrl);
MBOOL syncCache(const ImgBuffer& img, mcam::CacheCtrl ctrl);

MBOOL refineROI(const char* name, MRectF& roi);

MRectF applyViewRatio(const MRectF& src, const MSize& size);

bool toPPIO(const NextIO& next, PPIO& ppio);
bool toPPIO(const NextIOList& list, PPIO& ppio);
PPUtil::PQTccsoPtr acquireTccso(NextIO& io, const char* user);
PPUtil::PQTccsoPtr acquireTccso(NextIOList& list, const char* user);

void prepareTccso(PPIO& ppio, NextIOList& list, const char* user);
void prepareTccso(PPIO& ppio, NextIO& io, const char* user);

MVOID prepareHandleDataInfo(const NextIDList& nextID,
                           HandleDataInfo& handleDataInfo);

mcam::IImageBuffer* getFirst(const std::vector<mcam::IImageBuffer*>& bufs);

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATURE_COMMON_H_
