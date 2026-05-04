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

#ifndef INCLUDE_MTKCAM_CORE_PIPELINE_UTILS_P1_P1NDDUTILS_H_
#define INCLUDE_MTKCAM_CORE_PIPELINE_UTILS_P1_P1NDDUTILS_H_

#include <stdio.h>
#include <string>
#include <unordered_map>
#include <vector>

#include "mtkcam-interfaces/hw/camsys/P1_dma.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-core/pipeline/utils/P1/Type.h"
#include "tuning_mapping/cam_idx_struct_ext.h"

using NSCam::TuningUtils::eCategory;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::INdd;
using NSCam::TuningUtils::IOdtUtils;
using NSCam::TuningUtils::NddData;
using NSIspTuning::EFeature_T;
using NSIspTuning::EStage_T;

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

#ifndef _CAM_ULOG_DECLARE_MODULE_ID__MOD_P1NODE_H_
#define _CAM_ULOG_DECLARE_MODULE_ID__MOD_P1NODE_H_
CAM_ULOG_DECLARE_MODULE_ID(MOD_P1NODE_BASIC);
#endif

#undef MY_LOGW
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)

static const std::unordered_map<uint16_t, eModule> nddDumpMap = {
  {NSCam::camsys::p1dma::FULL_RAW, eModule::kIMGO},
  {NSCam::camsys::p1dma::YUV_R1, eModule::kYUVO_R1},
  {NSCam::camsys::p1dma::YUV_R2, eModule::kYUVO_R2},
  {NSCam::camsys::p1dma::YUV_R3, eModule::kYUVO_R3},
  {NSCam::camsys::p1dma::YUV_R4, eModule::kYUVO_R4},
  {NSCam::camsys::p1dma::YUV_R5, eModule::kYUVO_R5},
  {NSCam::camsys::p1dma::ME, eModule::kDRZS4NO_R3},
  {NSCam::camsys::p1dma::FE, eModule::kP1_FE},
  {NSCam::camsys::p1dma::DEPTH, eModule::kP1_DEPTH},
  {NSCam::camsys::p1dma::AI_TRACKING, eModule::kRZH1N2TO_R3},
  {NSCam::camsys::p1dma::DRZB2N_R1, eModule::kDRZB2NO_R1},
  {NSCam::camsys::p1dma::FD, eModule::kRZH1N2TO_R1}
};

static const std::vector<std::vector<std::vector<eModule>>> vhdrModuleMap = {
  /* default*/
  {
    {}
  },
  /*1 max exp*/
  {
    {},
    /*1 valid*/
    {eModule::kIMGO_E1}
  },
  /*2 max exp*/
  {
    {},
    {eModule::kIMGO_E1},
    {eModule::kIMGO_E1, eModule::kIMGO_E2}
  },
  /*3 max exp*/
  {
    {},
    {eModule::kIMGO_E1},
    {eModule::kIMGO_E1, eModule::kIMGO_E2},
    {eModule::kIMGO_E1, eModule::kIMGO_E2, eModule::kIMGO_E3}
  }
};

static const std::vector<TuningUtils::eSensorFeatureMode>
  sensorFeatureByExp = {
  TuningUtils::eSensorFeatureMode::kINVALID,
  TuningUtils::eSensorFeatureMode::kRCFG_1EXP_NE,
  TuningUtils::eSensorFeatureMode::kSTG_2EXP_NE_SE,
  TuningUtils::eSensorFeatureMode::kSTG_3EXP_NE_ME_SE
};

static const std::vector<TuningUtils::eExpOdr> expOdrByIndex = {
  TuningUtils::eExpOdr::kE1,
  TuningUtils::eExpOdr::kE2,
  TuningUtils::eExpOdr::kE3
};

static EStage_T mStage = EStage_T::EStage_P1;
class NDDUtil {
 public:
  struct NDDparam {
    TuningUtils::eSensorId sensorId;
    mcam::IImageBuffer* buf;
    IMetadata* meta;
    VHDR_TYPE vhdrType;
    std::vector<TuningUtils::eSensorExp>& vecExp;
    std::vector<MINT32>& vecBufferIdx;
    int validNum;
    int maxExp;
    int sub_idx;
    uint16_t dma;
    int cell;
    bool IsImgo = false;
    int sensorMode;
  };
  NDDUtil() = default;
  ~NDDUtil() = default;

  static bool processNDD(const NDDparam& param, const EStage_T& eStage,
      TuningUtils::INddCloneListener* listener) {
    NddData data;
    INdd* ins = INdd::getInstance();
    eCategory category;
    ins->query_ndd_info(*param.meta, category, data);
    data.sensorId = param.sensorId;
    data.stage = eStage;
    data.batchfid = param.sub_idx;
    data.sensorMode = param.sensorMode;
    if (param.cell > 0) {
      data.cell = param.cell;
    }
    // notify disabled module for vhdr
    auto maxVhdrNum = vhdrModuleMap.size() - 1;
    int idx = param.sub_idx;
    if (param.maxExp > 1) {
      // disable unused exposure
      if (maxVhdrNum > param.validNum) {
        int disableId = -1;
        for (int i = param.validNum; i < maxVhdrNum; ++i) {
          disableId = queryModuleIDByExp(maxVhdrNum, maxVhdrNum, i);
          if (disableId != -1) {
            ins->notify_disable(data, category,
              static_cast<eModule>(disableId));
          }
        }
      }
      // disable normal IMGO
      ins->notify_disable(data, category, eModule::kIMGO);
      // for Stagger, use sub_idx since each buffer exposure is same as vecExp
      // for MStream/LBMF, buffer exposure we enqued to driver is always NE-SE,
      // however the real exposure might be NE-SE or SE-NE,
      // thus we need to use the first buffer as NE when 1 exp
      // and map the buffer exposure by the value that
      // stored in vecBufferIdx when 2 exp
      if (param.vhdrType == TYPE_MSTREAM || param.vhdrType == TYPE_LBMF) {
        if (param.validNum == 1) {  // MStream/LBMF 1 exp
          if (param.sub_idx > 0) {
            MY_LOGW("sub_idx > 0 when MStream/LBMF 1 exp");
            return false;
          }
        } else {  // MStream/LBMF 2 exp
           if (param.sub_idx < param.vecBufferIdx.size()) {
            idx = param.vecBufferIdx[param.sub_idx];
           }
        }
      }
      // only validNum > 1 need to provide sensorExp
      if (param.validNum > 1 &&
          param.vhdrType != TYPE_DCG_SENSOR_MERGE_12BIT &&
          param.vhdrType != TYPE_DCG_SENSOR_MERGE_14BIT) {
        if (idx < param.vecExp.size()) {
          data.sensorExp = param.vecExp[idx];
        } else {
          if (param.vecExp.size() == 0) {
            MY_LOGW("Exp size = 0");
          }
          return false;
        }
      }
      data.hdrMode = querySensorFeature(param);
      data.expOdr = queryExpOdrByIndex(idx);
    }
    int moduleId = queryModuleIDByDma(param, idx);
    if (moduleId != -1) {
      if (param.IsImgo) {
        NDD_DUMP(category, static_cast<eModule>(moduleId), data, param.buf,
                 listener);
      } else {
        NDD_DUMP(category, static_cast<eModule>(moduleId), data, param.buf);
      }
      return true;
    }
    MY_LOGW("moduleId = -1");
    return false;
  }
  static bool queryDmaByNodeID(const int32_t in, uint16_t& out);
  static bool queryIsNDDEnable(void) {
    auto ins = INdd::getInstance();
    return (ins && ins->is_enable_ndd());
  }
  static EStage_T getDumpStage(void) { return mStage; }

 private:
  static int queryModuleIDByDma(const NDDparam&, int);
  static int queryModuleIDByExp(int, int, int);
  static TuningUtils::eSensorFeatureMode querySensorFeature(const NDDparam&);
  static TuningUtils::eExpOdr queryExpOdrByIndex(int);
};

inline bool NDDUtil::queryDmaByNodeID(const int32_t in, uint16_t& out) {
  for (auto map : nddDumpMap) {
    if (in == NSCam::camsys::p1dma::mapStreamPort(map.first)) {
      out = map.first;
      return true;
    }
  }
  return false;
}

inline int NDDUtil::queryModuleIDByDma(const NDDparam& rParam, int idx) {
  if (rParam.maxExp > 1 && rParam.dma == camsys::p1dma::FULL_RAW) {
    return queryModuleIDByExp(rParam.maxExp, rParam.validNum, idx);
  } else {
    auto it = nddDumpMap.find(rParam.dma);
    if (it != nddDumpMap.end()) {
      return static_cast<int>(it->second);
    } else {
      return -1;
    }
  }
}

inline int NDDUtil::queryModuleIDByExp(int maxN, int validN, int index) {
  if (maxN >= vhdrModuleMap.size()) {
    return -1;
  }
  if (validN >= vhdrModuleMap[maxN].size()) {
    return -1;
  }
  if (index >= vhdrModuleMap[maxN][validN].size()) {
    return -1;
  }
  return static_cast<int>(vhdrModuleMap[maxN][validN][index]);
}

inline TuningUtils::eSensorFeatureMode
  NDDUtil::querySensorFeature(const NDDparam& rParam) {
  if (rParam.validNum >= sensorFeatureByExp.size()) {
    return TuningUtils::eSensorFeatureMode::kINVALID;
  }
  if (rParam.vhdrType == TYPE_VHDR_OFF) {
    return TuningUtils::eSensorFeatureMode::kRCFG_1EXP_NE;
  } else if (rParam.vhdrType == TYPE_STAGGER) {
    return sensorFeatureByExp[rParam.validNum];
  } else if (rParam.vhdrType == TYPE_FUS_OFF) {
    return TuningUtils::eSensorFeatureMode::kOFF;
  // assume MStream is either 1 exp or 2 exp
  } else if (rParam.vhdrType == TYPE_MSTREAM) {
    if (rParam.vecExp[0] == TuningUtils::eSensorExp::kSHTEXP) {
      return TuningUtils::eSensorFeatureMode::kMS_2EXP_SE_NE;
    } else {
      return TuningUtils::eSensorFeatureMode::kMS_2EXP_NE_SE;
    }
  } else if (rParam.vhdrType == TYPE_DCG_SENSOR_MERGE_12BIT ||
    rParam.vhdrType == TYPE_DCG_SENSOR_MERGE_14BIT) {
    if (rParam.validNum == 1) {
      if (rParam.vhdrType == TYPE_DCG_SENSOR_MERGE_12BIT) {
        return TuningUtils::eSensorFeatureMode::kDCG_2EXP_DCG12;
      } else if (rParam.vhdrType == TYPE_DCG_SENSOR_MERGE_14BIT) {
        return TuningUtils::eSensorFeatureMode::kDCG_2EXP_DCG14;
      }
    }
  } else if (rParam.vhdrType == TYPE_DCG_AP_MERGE) {
    if (rParam.validNum == 2) {
      return TuningUtils::eSensorFeatureMode::kDCG_2EXP_HCG_LCG;
    }
  } else if (rParam.vhdrType == TYPE_LBMF) {
    if (rParam.validNum == 2) {
      if (rParam.vecExp[0] == TuningUtils::eSensorExp::kSHTEXP) {
        return TuningUtils::eSensorFeatureMode::kLBMF_2EXP_SE_NE;
      } else {
        return TuningUtils::eSensorFeatureMode::kLBMF_2EXP_NE_SE;
      }
    }
  }
  return TuningUtils::eSensorFeatureMode::kINVALID;
}

inline TuningUtils::eExpOdr NDDUtil::queryExpOdrByIndex(int sub_idx) {
  if (sub_idx >= expOdrByIndex.size()) {
    return TuningUtils::eExpOdr::kINVALID;
  }
  return expOdrByIndex[sub_idx];
}

class ODTUtil {
 public:
  struct ODTparam {
    MINT32 sensorId;
    std::vector<std::string>& vFilePath;
    VHDR_TYPE vhdrType;
    int maxExp;
    MINT32 frameNo;
    RGBW_TYPE rgbwType;
    MINT32 sensorMode;
    int featureMode;
    std::vector<MINT32> vecBufferIdx;
  };
  ODTUtil() = default;
  ~ODTUtil() = default;
  static MINT32 getFilePath(ODTparam& param, const EStage_T& eStage) {
    auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(param.sensorId);
    if (odt && odt->is_enable()) {
      MINT32 odtExpNum = 0;
      NSCam::TuningUtils::mtk_tuning_cfg_info info;
      if (param.maxExp > 1) {
        // 1. count IMGO files
        std::vector<std::string> vImgoFilePath;
        for (int i = 0; i < param.maxExp; ++i) {
          int moduleId = queryModuleIDByExp(param.maxExp, i);
          if (moduleId != -1) {
            info = odt->get_cfg_info(param.frameNo,
                                     static_cast<eModule>(moduleId),
                                     eStage);
          }
          if (info.error == TuningUtils::kOK) {
            vImgoFilePath.emplace_back(info.file_path);
            param.sensorMode = static_cast<MINT32>(info.imgInfo.sensorMode);
            param.featureMode = info.imgInfo.featureMode;
            if (param.featureMode == static_cast<int32_t>
                (TuningUtils::eSensorFeatureMode::kRCFG_1EXP_NE)) {
              param.vhdrType = TYPE_VHDR_OFF;
            } else if (param.featureMode == static_cast<int32_t>
                (TuningUtils::eSensorFeatureMode::kSTG_2EXP_NE_SE) ||
                param.featureMode == static_cast<int32_t>
                (TuningUtils::eSensorFeatureMode::kSTG_3EXP_NE_ME_SE)) {
              param.vhdrType = TYPE_STAGGER;
            } else if (param.featureMode == static_cast<int32_t>
                (TuningUtils::eSensorFeatureMode::kOFF)) {
              param.vhdrType = TYPE_FUS_OFF;
            } else if (param.featureMode == static_cast<int32_t>
                (TuningUtils::eSensorFeatureMode::kMS_2EXP_SE_NE) ||
                param.featureMode == static_cast<int32_t>
                (TuningUtils::eSensorFeatureMode::kMS_2EXP_NE_SE)) {
              param.vhdrType = TYPE_MSTREAM;
              if (param.featureMode == static_cast<int32_t>
                  (TuningUtils::eSensorFeatureMode::kMS_2EXP_SE_NE)) {
                param.vecBufferIdx = {1, 0};
              } else if (param.featureMode == static_cast<int32_t>
                  (TuningUtils::eSensorFeatureMode::kMS_2EXP_NE_SE)) {
                param.vecBufferIdx = {0, 1};
              }
            } else if (param.featureMode == static_cast<int32_t>
                (TuningUtils::eSensorFeatureMode::kDCG_2EXP_DCG12)) {
              param.vhdrType = TYPE_DCG_SENSOR_MERGE_12BIT;
            } else if (param.featureMode == static_cast<int32_t>
                (TuningUtils::eSensorFeatureMode::kDCG_2EXP_DCG14)) {
              param.vhdrType = TYPE_DCG_SENSOR_MERGE_14BIT;
            } else if (param.featureMode == static_cast<int32_t>
                (TuningUtils::eSensorFeatureMode::kDCG_2EXP_HCG_LCG)) {
              param.vhdrType = TYPE_DCG_AP_MERGE;
            } else if (param.featureMode == static_cast<int32_t>
                (TuningUtils::eSensorFeatureMode::kLBMF_2EXP_SE_NE) ||
                param.featureMode == static_cast<int32_t>
                (TuningUtils::eSensorFeatureMode::kLBMF_2EXP_NE_SE)) {
              param.vhdrType = TYPE_LBMF;
              if (param.featureMode == static_cast<int32_t>
                  (TuningUtils::eSensorFeatureMode::kLBMF_2EXP_SE_NE)) {
                param.vecBufferIdx = {1, 0};
              } else if (param.featureMode == static_cast<int32_t>
                  (TuningUtils::eSensorFeatureMode::kLBMF_2EXP_NE_SE)) {
                param.vecBufferIdx = {0, 1};
              }
            }
          }
        }
        odtExpNum = vImgoFilePath.size();
        // 2. emplace IMGO file path into vFilePath
        if (param.vhdrType == TYPE_MSTREAM || param.vhdrType == TYPE_LBMF) {
          param.vFilePath.resize(param.maxExp, "");
          if (odtExpNum == param.maxExp) {  // MStream/LBMF 2 exp
            for (int i = 0; i < odtExpNum; ++i) {
              auto idx = param.vecBufferIdx[i];
              if (idx < param.vFilePath.size()) {
                param.vFilePath[idx] = vImgoFilePath[i];
              }
            }
          } else if (odtExpNum == 1) {  // MStream/LBMF 1 exp
            param.vFilePath[0] = vImgoFilePath[0];
          }
        } else {
          for (int i = 0; i < odtExpNum; ++i) {
            switch (param.rgbwType) {
              case TYPE_NORMAL:
                param.vFilePath.push_back(vImgoFilePath[i]);
                break;
              case TYPE_BAYER:
                param.vFilePath[2 * i] = vImgoFilePath[i];
                break;
              case TYPE_W:
                param.vFilePath[2 * i + 1] = vImgoFilePath[i];
                break;
              default:
                break;
            }
          }
        }
      } else {
        info = odt->get_cfg_info(param.frameNo,
                                 eModule::kIMGO,
                                 eStage);
        if (info.error == TuningUtils::kOK) {
          param.vFilePath.push_back(info.file_path);
          ++odtExpNum;
        } else {
          param.vFilePath.push_back("");
        }
      }
      return odtExpNum;
    }
    return -1;
  }

 private:
  static int queryModuleIDByExp(int, int);
};

inline int ODTUtil::queryModuleIDByExp(int maxN, int index) {
  if (maxN >= vhdrModuleMap.size()) {
    return -1;
  }
  if (index >= vhdrModuleMap[maxN][maxN].size()) {
    return -1;
  }
  return static_cast<int>(vhdrModuleMap[maxN][maxN][index]);
}

};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_PIPELINE_UTILS_P1_P1NDDUTILS_H_
