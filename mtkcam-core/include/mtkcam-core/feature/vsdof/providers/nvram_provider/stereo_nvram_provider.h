/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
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

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ******************************************************************************/
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_PROVIDERS_NVRAM_PROVIDER_STEREO_NVRAM_PROVIDER_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_PROVIDERS_NVRAM_PROVIDER_STEREO_NVRAM_PROVIDER_H_

#include <camera_custom_nvram.h>
#include <MTKStereoKernel.h>

#include <memory>
#include <sstream>
#include <string>

namespace StereoHAL {

using FRAME_NUM_T = int32_t;
using REQUEST_NUM_T = int32_t;
using SENSOR_ID_T = int32_t;

struct DISPARITY_SAMPLE_T {
  // The struct stores the data of the camera with wider native FoV
  // Position of matched feature point, on sensor coordinates
  float _x = 0;
  float _y = 0;
  // Disparity magnitude of matched feature point, on sensor coordinates
  float _disparityMagnitude = 0;

  DISPARITY_SAMPLE_T() : _x(0), _y(0), _disparityMagnitude(0) {}

  std::string toStr() const {
    std::ostringstream oss;
    oss << ".x="                   << _x                   << " "
        << ".y="                   << _y                   << " "
        << ".disparityMagnitude="  << _disparityMagnitude;
    return oss.str();
  }
};

struct N3D_INFO_TO_SAT {
  SENSOR_ID_T _source = -1;
  SENSOR_ID_T _target = -1;

  // The following data are valid or not. True means valid
  bool _isValid = false;

  // True if N3D learning for this pair is completed
  bool _isLearningCompleted = false;

  // Homography matrix type calulated by N3D
  // 0 for spec, 1 for calib, 2 for learn, 3 for frame
  int32_t _homographyType = -1;

  // -1 means it is unimportant
  FRAME_NUM_T _frameNo = -1;
  REQUEST_NUM_T _requestNo = -1;

  // Rectification matrix
  float _homographyList[9] = { 0 };
  static_assert(
    sizeof(_homographyList) ==
    sizeof(N3D_TO_SAT_IMG_ALIGN_PARAMS_STRUCT::homography_ForRowMajorVectors),
           "homography size mismatch");

  // Feature point and disparity, of the camera with wider native FoV
  float _disparityDirection[2] = { 0 };
  static_assert(
    sizeof(_disparityDirection) ==
    sizeof(N3D_TO_SAT_IMG_ALIGN_PARAMS_STRUCT::disparity_direction_XY),
           "disparityDirection size mismatch");
  DISPARITY_SAMPLE_T _disparitySamples[N3D_TO_SAT_MAX_NUM_DISPARITY_SAMPLES];
  static_assert(
    sizeof(_disparitySamples) ==
    sizeof(N3D_TO_SAT_IMG_ALIGN_PARAMS_STRUCT::disparity_samples),
           "disparitySamples size mismatch");
  size_t _disparitySampleSize = 0;

  std::string toStr() const {
    std::ostringstream oss;
    oss << ".source="               << _source              << " "
        << ".target="               << _target              << " "
        << ".isValid="              << _isValid             << " "
        << ".isLearningCompleted="  << _isLearningCompleted << " "
        << ".homographyType="       << _homographyType      << " "
        << ".frameNo="              << _frameNo             << " "
        << ".requestNo="            << _requestNo           << " ";
    oss << ".homographyList={";
    for (size_t i = 0; i < 9; ++i) {
      oss << _homographyList[i];
      if (i + 1 < 9) {
        oss << " ";
      }
    }
    oss << "} ";

    oss << ".disparityDirection={";
    for (size_t i = 0; i < 2; ++i) {
      oss << _disparityDirection[i];
      if (i + 1 < 2) {
        oss << " ";
      }
    }
    oss << "} ";

    oss << ".disparitySampleSize=" << _disparitySampleSize << " "
        << ".disparitySamples={";
    for (size_t i = 0; i < _disparitySampleSize; i++) {
      oss << "[" << i << "]={" << _disparitySamples[i].toStr() << "}";
      if (i + 1 < _disparitySampleSize) {
        oss << " ";
      }
    }
    oss << "}";
    return oss.str();
  }
};

struct LearnInfoQueryParam {
  const FRAME_NUM_T _frameNo = -1;  // user specify
  N3D_INFO_TO_SAT _n3dInfo;         // queried result
  // TODO(MTK): static assert if size mis-match

  explicit LearnInfoQueryParam(const FRAME_NUM_T frameNo)
    : _frameNo(frameNo) {}

  LearnInfoQueryParam() = delete;

  LearnInfoQueryParam(const LearnInfoQueryParam& rhs) = delete;
  LearnInfoQueryParam& operator=(const LearnInfoQueryParam& rhs) = delete;

  std::string toStr() const {
    std::ostringstream oss;
    oss << ".frameNo="  << _frameNo          << " "
        << ".n3dInfo={" << _n3dInfo.toStr()  << "}";
    return oss.str();
  }
};

class IStereoNvRamProvider {
 public:
  static std::shared_ptr<IStereoNvRamProvider> getInstance();

  virtual bool getLearnInfo(LearnInfoQueryParam& query) const = 0;

  virtual bool setLearnInfo(const FRAME_NUM_T frameNo,
                            const N3D_INFO_TO_SAT& src) = 0;

 protected:
  IStereoNvRamProvider() = default;
  virtual ~IStereoNvRamProvider() = default;
};

}  // namespace StereoHAL

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_PROVIDERS_NVRAM_PROVIDER_STEREO_NVRAM_PROVIDER_H_
