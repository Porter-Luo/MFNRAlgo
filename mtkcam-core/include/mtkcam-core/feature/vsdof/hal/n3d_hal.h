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
/* MediaTek Inc. (C) 2010. All rights reserved.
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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_HAL_N3D_HAL_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_HAL_N3D_HAL_H_

#include <sstream>
#include <string>
#include <vector>
#include <memory>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"

namespace StereoHAL {

#define MAX_GEO_LEVEL (3)
#define WPE_PLANE_COUNT (3)

//======================================================================
//                              Init Params
//======================================================================
enum class ENUM_N3D_MODE {
  E_WARPING  = 1,
  E_LEARNING = 2,
  E_DEFAULT  = (E_WARPING | E_LEARNING)
};
static const std::string toN3dModeStr(const ENUM_N3D_MODE& m) {
  switch (m) {
    case ENUM_N3D_MODE::E_WARPING:         return "WARPING";
    case ENUM_N3D_MODE::E_LEARNING:        return "LEARNING";
    case ENUM_N3D_MODE::E_DEFAULT:         return "WARPING+LEARNING";
    default:                               return "ERROR";
  }
}

enum class ENUM_N3D_GROUP {
  E_SINGLE   = 1,
  E_MULTIPLE = 2
};
static const std::string toN3dGroupStr(const ENUM_N3D_GROUP& m) {
  switch (m) {
    case ENUM_N3D_GROUP::E_SINGLE:          return "SINGLE";
    case ENUM_N3D_GROUP::E_MULTIPLE:        return "MULTIPLE";
    default:                                return "ERROR";
  }
}

enum class ENUM_N3D_INIT_TYPE {
  E_DEFAULT_INIT = 0,
  E_LAZY_INIT = 1
};
static const std::string toN3dInitTypeStr(const ENUM_N3D_INIT_TYPE& m) {
  switch (m) {
    case ENUM_N3D_INIT_TYPE::E_DEFAULT_INIT:        return "DEFAULT_INIT";
    case ENUM_N3D_INIT_TYPE::E_LAZY_INIT:           return "LAZY_INIT";
    default:                                        return "ERROR";
  }
}

struct N3D_OIS_INFO_T {
  bool isOISOn = false;
  mcam::IImageBuffer* oisGrid = nullptr;
};

struct N3D_HAL_INIT_PARAM_COMMON {
  ENUM_N3D_MODE eMode            = ENUM_N3D_MODE::E_DEFAULT;
  ENUM_N3D_GROUP eGroup          = ENUM_N3D_GROUP::E_SINGLE;
  ENUM_N3D_INIT_TYPE eInitType   = ENUM_N3D_INIT_TYPE::E_DEFAULT_INIT;
  ENUM_STEREO_SCENARIO eScenario = eSTEREO_SCENARIO_UNKNOWN;
};

struct N3D_HAL_INIT_PARAM : public N3D_HAL_INIT_PARAM_COMMON {
  uint32_t warpMapAuxiBufCount = 0;
};
static const std::string toN3dInitParamStr(const N3D_HAL_INIT_PARAM& m) {
  std::ostringstream oss;
  oss << "Mode("      << toN3dModeStr(m.eMode)            << ") "
      << "Group("     << toN3dGroupStr(m.eGroup)          << ") "
      << "Type("      << toN3dInitTypeStr(m.eInitType)    << ") "
      << "Scen("      << toStereoScenarioStr(m.eScenario) << ") "
      << "WarpCount(" << m.warpMapAuxiBufCount            << ")";
  return oss.str();
}

//======================================================================
//                              Input Params
//======================================================================
struct N3D_HAL_IN_PARAM_COMMON {
  uint32_t frameNumber[2] = {0};  // 0: main1, 1:main2
  uint32_t requestNumber = 0;
  float previewCropRatio = 1.0f;
  NSCam::MRect p1CropMain1 = NSCam::MRect();
  NSCam::MSize p1OutSizeMain1 = NSCam::MSize();
  NSCam::MRect p1CropMain2 = NSCam::MRect();
  NSCam::MSize p1OutSizeMain2 = NSCam::MSize();

  NSCam::IMetadata *pHalMeta = nullptr;
  NSCam::TuningUtils::FILE_DUMP_NAMING_HINT* dumpHint = NULL;
};

struct N3D_HAL_IN_PARAM_WARPING : public N3D_HAL_IN_PARAM_COMMON {
  N3D_OIS_INFO_T oisInfoMain1;
  N3D_OIS_INFO_T oisInfoMain2;
};

struct N3D_HAL_IN_PARAM_LEARNING : public N3D_HAL_IN_PARAM_COMMON {
  mcam::IImageBuffer* geoDataMain1[MAX_GEO_LEVEL] = {NULL};        // FE
  mcam::IImageBuffer* geoDataMain2[MAX_GEO_LEVEL] = {NULL};        // FE
  mcam::IImageBuffer* geoDataLeftToRight[MAX_GEO_LEVEL] = {NULL};  // FM
  mcam::IImageBuffer* geoDataRightToLeft[MAX_GEO_LEVEL] = {NULL};  // FM
};

struct N3D_HAL_IN_PARAM_CONVERGENCE : public N3D_HAL_IN_PARAM_COMMON {
  void* data = nullptr;
  size_t len = 0;
};

//======================================================================
//                              Output Params
//======================================================================
struct N3D_HAL_OUT_PARAM_COMMON {
  MFLOAT distance = 0;
  MFLOAT convOffset = 0;
};

struct N3D_HAL_OUT_PARAM_WARPING : public N3D_HAL_OUT_PARAM_COMMON {
  mcam::IImageBuffer* warpMapMain2 = nullptr;
};

//======================================================================
//                              N3D HAL
//======================================================================
class N3D_HAL {
 public:
  virtual ~N3D_HAL() {}

  static std::shared_ptr<N3D_HAL> createInstance(
      const N3D_HAL_INIT_PARAM& initParam);
  static std::shared_ptr<N3D_HAL> createInstance();

  virtual void init(const N3D_HAL_INIT_PARAM& initParam) = 0;

  virtual bool getWarpMapMain2(const N3D_HAL_IN_PARAM_WARPING& in,
                               N3D_HAL_OUT_PARAM_WARPING& out) = 0;

  virtual bool runN3DLearning(const N3D_HAL_IN_PARAM_LEARNING& in) = 0;

  virtual void setConvergence(const N3D_HAL_IN_PARAM_CONVERGENCE& in) = 0;

  virtual bool isInfLearningDone(const N3D_HAL_IN_PARAM_COMMON& in) = 0;

 protected:
  N3D_HAL() {}
};

}  // namespace StereoHAL

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_HAL_N3D_HAL_H_
