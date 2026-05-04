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


#ifndef INCLUDE_MTKCAM_CORE_FEATURE_HDR10_HDR10P_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_HDR10_HDR10P_H_

#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBufferOps.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/custom/feature/hdr10/camera_custom_hdr10p.h>

#include <algorithm>
#include <vector>
#include <sstream>

#include "PQHDR10PLUSImpl.h"

#include "MTKHdr10p.h"

using mcam::Utils::hdr10p::IHdr10pBufferHelper;
using CameraHdrInfo =
        mcam::Utils::hdr10p::CameraHdrInfo;
using CameraHdr10pDynamicMetadata =
        mcam::Utils::hdr10p::CameraHdr10pDynamicMetadata;

using NSCam::hdr10::Hdr10pCustom;
// TO-DO(MTK): remove
#undef max
#undef min

namespace NSCam {
namespace hdr10 {

#define HIST_NUM 105

struct TccsoInfo {
  uint32_t tcc_rgb_max_var = 0;
  uint32_t r_max_var = 0;
  uint32_t g_max_var = 0;
  uint32_t b_max_var = 0;
  uint64_t tcc_max_rgb_sum_lsb = 0;
  uint64_t tcc_max_rgb_sum_msb = 0;
  uint64_t maxrgb_sum = 0;
  uint32_t average_maxrgb = 0;
};

class Hdr10MetaHelper {
 public:
  // needSWLib, set true if need VSS
  explicit Hdr10MetaHelper(bool needSWLib = false);
  ~Hdr10MetaHelper();
  void init();
  bool updateHDR10pMetadata(mcam::IImageBuffer* tccso,
                            mcam::IImageBuffer* dst,
                            int64_t dynamicRangeProfile,
                            IMetadata* appMeta = nullptr);
  bool applyHDR10pVSS(mcam::IImageBuffer* src,
                      mcam::IImageBuffer* dst,
                      mcam::IImageBuffer* tccso,
                      int64_t dynamicRangeProfile);

 protected:
  TccsoInfo extractTccsoInfo(mcam::IImageBuffer* dst,
                             mcam::IImageBuffer* tccso);

  CameraHdrInfo prepareBasicMetadata();

  CameraHdrInfo prepareStaticMetadata(TccsoInfo& tccsoInfo);

  CameraHdr10pDynamicMetadata prepareDynamicMetadata(TccsoInfo& tccsoInfo,
                                                   mcam::IImageBuffer* tccso);

  void toCamHDRMeta(__Dynamic_MetaData__& src,
                    CameraHdr10pDynamicMetadata& dst);

  void toSWStaticMeta(CameraHdrInfo& src, DHDR10P_COLORDESC_T& dst);

  void toSWDynamicMeta(CameraHdr10pDynamicMetadata* src,
                    DHDR10P_DYNAMIC_METADATA_T* dst);

  inline void dumpTCCSO(uint32_t* tccso);

  inline void dumpStaticMeta(CameraHdrInfo& staticMeta,
                            const char* label);

  inline void dumpDynamicMeta(CameraHdr10pDynamicMetadata* dynamicMeta,
                            const char* label);

  inline void dumpDynamicMeta(__Dynamic_MetaData__& dynamicMeta,
                            const char* label);

  void dumpBuffer(mcam::IImageBuffer* buf, const char* prefix);

  int32_t pixelToNit(int32_t pixel);

  inline float interpolation(
          float l, float r, float ref_l, float ref_r, float t) {
    if (ref_l == ref_r)
        return l;
    return (l + (r - l) * (t - ref_l) / (ref_r - ref_l));
  }

 private:
  static const int32_t nits[HIST_NUM];
  static const int32_t pixelValues[HIST_NUM];
  // for profile B meta generation
  CPQHDR10PLUSFW hdrFW;
  int mLogLevel = 0;
  int mNeedDump = 0;
  int mDebugCustomMeta = 0;
  MTKHdr10p* mHdr10pLib = nullptr;
  bool mNeedSWLib = false;
  Hdr10pCustom hdr10pCustom;
};

inline bool isHdrStandard(int64_t profile) {
  if (profile == MTK_REQUEST_AVAILABLE_DYNAMIC_RANGE_PROFILES_MAP_HLG10 ||
      profile == MTK_REQUEST_AVAILABLE_DYNAMIC_RANGE_PROFILES_MAP_HDR10 ||
      profile == MTK_REQUEST_AVAILABLE_DYNAMIC_RANGE_PROFILES_MAP_HDR10_PLUS) {
    return true;
  }
  return false;
}

inline bool isHDR10p(int64_t profile) {
  if (profile == MTK_REQUEST_AVAILABLE_DYNAMIC_RANGE_PROFILES_MAP_HDR10_PLUS) {
    return true;
  }
  return false;
}

inline bool isHDR10(int64_t profile) {
  if (profile == MTK_REQUEST_AVAILABLE_DYNAMIC_RANGE_PROFILES_MAP_HDR10) {
    return true;
  }
  return false;
}

inline bool isHLG(int64_t profile) {
  if (profile == MTK_REQUEST_AVAILABLE_DYNAMIC_RANGE_PROFILES_MAP_HLG10) {
    return true;
  }
  return false;
}

inline bool isDolbyVision(int64_t profile) {
  if (profile == MTK_REQUEST_AVAILABLE_DYNAMIC_RANGE_PROFILES_MAP_DOLBY_VISION_10B_HDR_OEM) {
    return true;
  }
  return false;
}
}  // namespace hdr10
}  // namespace NSCam
#endif  // INCLUDE_MTKCAM_CORE_FEATURE_HDR10_HDR10P_H_
