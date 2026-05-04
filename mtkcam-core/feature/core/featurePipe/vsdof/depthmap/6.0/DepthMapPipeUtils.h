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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_DEPTHMAPPIPEUTILS_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_DEPTHMAPPIPEUTILS_H_

#include "MaskGen.h"
#include "NNRotate.h"
#include "rotateMMap.h"
#include "powerSaving.h"

#include "./isp_tuning.h"
#include "./hardware/dpe_drv.h"

#include "mtkcam-core/hw/imgstream/IImgStream.h"
#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapPipe.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"

#include "6.0/DepthMapPipeType.h"
#include "6.0/DepthMapRequest.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

template <typename T>
inline MBOOL tryGetMetadata(IMetadata* pMetadata, MUINT32 const tag, T& rVal) {
  if (pMetadata == NULL) {
    return MFALSE;
  }
  //
  IMetadata::IEntry entry = pMetadata->entryFor(tag);
  if (!entry.isEmpty()) {
    rVal = entry.itemAt(0, Type2Type<T>());
    return MTRUE;
  }
  return MFALSE;
}

template <typename T>
inline MINT32 updateEntry(IMetadata* metadata,
                          MUINT32 const tag,
                          T const& value) {
  IMetadata::IEntry entry(tag);
  entry.push_back(value, Type2Type<T>());
  return metadata->update(tag, entry);
}

template <typename T>
inline MINT32 trySetMetadata(IMetadata* metadata,
                             MUINT32 const tag,
                             T const& data) {
  if (metadata == NULL) {
    return MFALSE;
  }
  return updateEntry(metadata, tag, data);
}

// adb command wrapper
inline MINT32 GETPROP(const char* key, int32_t value = 0) {
  return NSCam::Utils::Properties::property_get_int32(key, value);
};
inline int32_t SETPROP(const char* key, const char* value) {
  return NSCam::Utils::Properties::property_set(key, value);
};

inline bool queryFEOBufferSize(const MSize& feSize,
                               const uint32_t& block,
                               MSize& feoSize) {
  const auto blockSize = StereoSettingProvider::fefmBlockSize(block);
  if (blockSize == 0) {
    return false;
  }
  feoSize.w = feSize.w / blockSize * 40;
  feoSize.h = feSize.h / blockSize;
  return true;
}

inline bool queryFMOBufferSize(const MSize& feoSize, MSize& fmoSize) {
  fmoSize.w = feoSize.w / 40 * 2;
  fmoSize.h = feoSize.h;
  return true;
}

class DepthMapPipeNode;

// Container class for the callback operations
class CookieStore {
 public:
  CookieStore(const RequestPtr req, DepthMapPipeNode& node)
      : mReq(req), mNode(node) {}
  ~CookieStore() {}

 public:
  // use const to prevent from changing the pointer
  const RequestPtr mReq;
  // use reference to prevent from releasing mNode
  DepthMapPipeNode& mNode;
};

// Generate input/output port, crop info, ... in config level
class Generator {
 private:
  MBOOL checkValid();
  MVOID debug(NSImgStream::ImgParams& rImgParam);

 public:
  Generator(MUINT32 frameID,
            NSImgStream::IMG_SCENARIO_PATH scenPath);
  //
  MVOID addCrop(const MRect& cropRegion, NSImgStream::CropInfo& cropInfo);
  //
  MVOID addInput(NSImgStream::IMG_PORT portIdx);
  //
  MVOID addOutput(NSImgStream::IMG_PORT portIdx,
                  MINT32 transform = 0,
                  const MRect& cropRegion = MRect(MPoint(0, 0), MSize(0, 0)));
  //
  MVOID addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID id,
                      const NSImgStream::ExtraParamStruct& param =
                          NSImgStream::ExtraParamStruct());
  //
  MBOOL generate(NSImgStream::ImgParams& rImgParam);

 private:
  MUINT32 miFrameID;
  NSImgStream::FrameParams mPass2EnqueFrame;
};

// Fill the corresponding input/output buffer, ... in request level
class Filler {
 public:
  Filler(DepthMapPipeNodeID nodeId,
         NSImgStream::ImgParams& target,
         const RequestPtr& pReq);
  //
  MVOID setInput(MUINT frameID,
                 NSImgStream::IMG_PORT portIdx,
                 mcam::IImageBuffer* pImgBuf);
  //
  MVOID setInput(MUINT frameID,
                 NSImgStream::IMG_PORT portIdx,
                 mcam::IImageBuffer* pImgBuf,
                 const MRect& cropRegion);
  //
  MVOID setOutput(MUINT frameID,
                  NSImgStream::IMG_PORT portIdx,
                  mcam::IImageBuffer* pImgBuf,
                  const MRect& cropRegion,
                  const int32_t& transform = 0);
  //
  MVOID setCrop(const MRect& cropRegion, NSImgStream::CropInfo& cropInfo);
  //
  void setRegDump(const uint32_t frameID,
                  const RequestPtr& request,
                  const uint32_t stage,
                  const uint32_t sensorID,
                  const bool bMain);
  //
  MVOID delInput(MUINT frameID, NSImgStream::IMG_PORT portIdx);
  //
  MVOID delOutput(MUINT frameID, NSImgStream::IMG_PORT portIdx);
  //
  MVOID setExtraParam(MUINT frameID,
                      NSImgStream::IMG_EXTRA_PARAM_ID id,
                      const NSImgStream::ExtraParamStruct& param);
  //
  MVOID setCtrlMeta(MUINT frameID,
                    mcam::IImageBuffer* pCtrlMetaBuf);
  //
  MVOID setSRZInfo(MUINT frameID, NSImgStream::SRZInfo& srzInfo);
  //
  void setPQInfo(const MUINT frameID, const NSImgStream::PQPortInfo pqInfo);
  //
  void setWPEInfo(const uint32_t& frameID,
                  const MSize& outSize,
                  const NSImgStream::WPE_MODE& WPEMode,
                  const NSImgStream::IMG_EXTRA_PARAM_ID& extraID,
                  const bool& bIsMVMap = false);
  //
  void setMVFrameInfo(const uint32_t& frameID,
                      const MSize& meL0Size,
                      const NSImgStream::IMG_EXTRA_PARAM_ID& extraID);
  //
  MBOOL validate();

 private:
  NSImgStream::ImgParams& mTargetImgParam;
  DepthMapPipeNodeID mNodeID;
  MBOOL mbSuccess;

  friend class ImgParamTemplateProvider;
};

/**
 * @brief ALgo's warp map/main 1 mask generator
 */
class AlgoSWUtil {
 public:
  struct GetGridInfo {
    GetGridInfo(mcam::IImageBuffer* dstWMap,
                MSize inSize,
                MSize rzSize,
                MRect cropRegion,
                MSize rotSize,
                MINT32 rotAngle,
                MINT32 isForward,
                MSize dpeContentSize);
    mcam::IImageBuffer* m_dstWMap = nullptr;
    const MSize m_srcImgSize;
    const MSize m_rzImgSize;
    const MRect m_cropRegion;
    const MSize m_rotSize;
    const MINT32 m_rotAngle;
    const MINT32 m_isForward;
    const MSize m_dpeContentSize;
  };
  static bool getGrid(const GetGridInfo& gridInfo);

 public:
  struct GetMaskInfo {
    GetMaskInfo(mcam::IImageBuffer* dstMaskImg,
                const StereoHAL::StereoArea maskArea_nonslant,
                const StereoHAL::StereoArea maskArea,
                const MINT32 rotAngle);
    mcam::IImageBuffer* dstMaskImg = nullptr;
    const StereoHAL::StereoArea maskArea_nonslant;
    const StereoHAL::StereoArea maskArea;
    const MINT32 rotAngle;
  };
  static MBOOL geneMain1Mask(const GetMaskInfo& maskInfo);

 public:
  struct NNRotInfo {
    NNRotInfo(mcam::IImageBuffer* srcImg,
              mcam::IImageBuffer* dstImg,
              const StereoHAL::StereoArea srcArea,
              const StereoHAL::StereoArea dstArea,
              MINT32 rotAngle,
              MUINT32 boundValue);
    mcam::IImageBuffer* srcImg;
    mcam::IImageBuffer* dstImg;
    const StereoHAL::StereoArea srcArea;
    const StereoHAL::StereoArea dstArea;
    MINT32 rotAngle;
    MUINT32 boundValue;
  };
  static bool runNNRotate(const NNRotInfo& rotInfo);

 public:
  struct NNRzInfo {
    NNRzInfo(mcam::IImageBuffer* const srcImg,
             mcam::IImageBuffer* const dstImg,
             const MSize srcSize,
             const MSize dstSize);
    mcam::IImageBuffer* m_pSrcImg = nullptr;
    mcam::IImageBuffer* m_pDstImg = nullptr;
    int32_t m_in_width;
    int32_t m_in_height;
    int32_t m_out_width;
    int32_t m_out_height;
    int32_t m_content_width;
    int32_t m_content_height;
    // const value
    const int32_t m_rot_angle = 0;
    const uint32_t m_bound_value = 255;
  };
  static bool runNNResize(const NNRzInfo& rzInfo);

  struct MMRotInfo {
    MMRotInfo(mcam::IImageBuffer* const srcWMap,
              mcam::IImageBuffer* const dstWMap,
              const int32_t rotAngle,
              const StereoHAL::StereoArea imgArea);
    mcam::IImageBuffer* m_pSrcWMap = nullptr;
    mcam::IImageBuffer* m_pDstWMap = nullptr;
    int32_t m_in_wmap_width = 0;
    int32_t m_in_wmap_height = 0;
    int32_t m_in_wmap_stride = 0;
    int32_t m_out_wmap_width = 0;
    int32_t m_out_wmap_height = 0;
    int32_t m_out_wmap_stride = 0;
    int32_t m_rot_angle = 0;
    int32_t m_img_width = 0;
    int32_t m_img_height = 0;
    int32_t m_img_padding = 0;
  };
  static bool runMMRotate(const MMRotInfo& rotInfo);

  struct PSInfo {
    PSInfo(mcam::IImageBuffer* const meWMap,
           const MSize meL0Size,
           const MSize meWMapSize,
           const int32_t meWMapStride,
           const int32_t meWMapPrecision,
           const MSize imgContentSize,
           const int32_t xThSingleMag,
           const int32_t yThSingleMag,
           const int32_t xThAvg,
           const int32_t yThAvg);
    mcam::IImageBuffer* m_pMeWMap = nullptr;
    int32_t m_me_l0_width = 0;
    int32_t m_me_l0_height = 0;
    int32_t m_me_wmap_width = 0;
    int32_t m_me_wmap_height = 0;
    int32_t m_me_wmap_stride = 0;
    int32_t m_me_wmap_precision = 0;
    int32_t m_img_content_width = 0;
    int32_t m_img_content_height = 0;
    int32_t m_xth_single_mag = 0;
    int32_t m_yth_single_mag = 0;
    int32_t m_xth_avg = 0;
    int32_t m_yth_avg = 0;
  };
  static bool runPowerSaving(const PSInfo& psInfo);
};

void setDpeRegDump(const NodeID_T& nodeID,
                   const RequestPtr& data,
                   DPEParamV4L2& param,
                   const uint32_t stage,
                   const uint32_t sensorID);

bool isNeedDebugParam();

/**
 * @brief ImgParams debug function
 */
MVOID debugImgParams(const NSImgStream::ImgParams& rInputImgParam);

/**
 * @class TimeThreshold
 * @brief Profile the living time and logging when meet the threshold
 **/
#define TIME_THREHOLD(time, ...)                           \
  char buf[128];                                           \
  if (std::snprintf(buf, sizeof(buf), __VA_ARGS__) >= 0) { \
    TimeThreshold thre(time, buf);                         \
  }

class TimeThreshold {
 public:
  static const int LOG_LEN = 1024;
  TimeThreshold() = delete;
  /**
   * @param [in] threshold time in ms
   * @param [in] fmt logging string
   */
  TimeThreshold(int threshold, const char* fmt);

  ~TimeThreshold();

 public:
  Timer m_timer;
  int miThreshold;
  char mLog[LOG_LEN] = {};
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_DEPTHMAPPIPEUTILS_H_
