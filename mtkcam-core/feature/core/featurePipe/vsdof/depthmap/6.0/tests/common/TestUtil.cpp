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

#define LOG_TAG "DepthMapPipe/test/TestUtil"

#include "6.0/tests/common/TestUtil.h"

#include <isphal/IspControls.h>

#include <inttypes.h>
#include <time.h>

#include <algorithm>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

#include "gtest/gtest.h"
#include "mtkcam-interfaces/feature/stereo/StereoCamEnum.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/feature/utils/MTKFeatureMapper.h"
#include "mtkcam-interfaces/thirdparty/mtk/mtk_streaming_feature_type.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"

#include "CamGraph.h"
#include "SyncUtil.h"

#include "6.0/utils/Log.h"
#include "6.0/DepthMapRequest.h"
#include "6.0/DepthMapPipeType.h"
#include "6.0/tests/common/ImgParamSetting.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

using IImageBufferPtr = std::shared_ptr<IImageBuffer>;
using DepthParamPtr = std::shared_ptr<NSDepthMap::FeaturePipeParam>;

IImageBufferPtr createBuffer(
    const mcam::IImageBufferAllocator::ImgParam imgParam,
    const char* name,
    const uint32_t usage) {
  TRACE_FUNC_ENTER();
  IImageBufferPtr pImgBuf =
    mcam::IImageBufferAllocator::alloc(LOG_TAG, name, imgParam);
  pImgBuf->lockBuf(LOG_TAG, usage);
  TRACE_FUNC_EXIT();
  return pImgBuf;
}

void readMetaFromFile(std::shared_ptr<IMetadata>& meta,
                      const std::string& path) {
  auto readFromBinary = [](char* buf, size_t size, const char* name) -> void {
    std::ifstream ifs(name, std::ios::in | std::ios_base::binary);
    if (!ifs.is_open()) {
      std::cout << "readFromBinary fail: open file(" << name
                << ") fail" << std::endl;
      return;
    }

    // get length of file:
    ifs.seekg(0, std::ios::end);
    int length = ifs.tellg();
    ifs.seekg(0, std::ios::beg);

    ifs.read(buf, size);
    ifs.close();
    std::cout << "readFromBinary: open file(" << name << ")" << std::endl;
    return;
  };

  auto getBufSize = [](const char* name) -> int {
    if (strlen(name) == 0) {
      std::cout << "cannot get filename" << std::endl;
      return 0;
    }

    char buf[512];
    char *substr = NULL;
    int cnt = 0;
    int size = 0;

    snprintf(buf, sizeof(buf), "%s", name);

    char* token;
    char* rest = buf;
    while ((token = strtok_r(rest, "_.", &rest))) {
      if (cnt == 1) {
        size = std::atoi(token);
        break;
      } else {
        cnt++;
      }
    }
    return size;
  };

  size_t size = getBufSize(path.c_str());
  std::unique_ptr<char[]> chunk(new char[size]);
  readFromBinary(reinterpret_cast<char*>(chunk.get()), size, path.c_str());
  meta->unflatten(chunk.get(), size);
  std::cout << "unflatten size:" << size << "\n";
}

template<typename T>
inline void setEntry(IMetadata* const _pMeta,
                     const int32_t _tag,
                     const T& _data) {
  IMetadata::IEntry entry(_tag);
  entry.push_back(_data, Type2Type<T>());
  _pMeta->update(_tag, entry);
}

template<typename T>
inline void setMemory(IMetadata* const _pMeta,
                      const int32_t _tag,
                      const T& _data) {
  IMetadata::Memory rTmp;
  rTmp.resize(sizeof(T));
  ::memcpy(rTmp.editArray(), &_data, sizeof(T));

  IMetadata::IEntry entry(_tag);
  entry.push_back(rTmp, Type2Type<IMetadata::Memory>());
  _pMeta->update(_tag, entry);
}

inline void updateTuningFeature(IMetadata* const _pMeta,
                                const bool isPhysical,
                                const EMappingScenario scenario,
                                const ESensorCombination sensor,
                                const char* tag) {
  auto pMapper = MTKFeatureMapper::getInstance();
  pMapper->updateMtkTuningFeatureIndex(
    _pMeta, isPhysical, scenario, sensor, tag);
}

void prepareMetadata(const DepthParamPtr& param,
                     const std::shared_ptr<DepthEnquePack>& pack) {
  std::string _appMetaStr = "";
  std::string _halMetaStr = "";

  parseFileName(_appMetaStr, _halMetaStr);
  std::cout << "appMetaStr:" << _appMetaStr << " "
            << "halMetaStr:" << _halMetaStr << "\n";

  auto pAppIn = std::make_shared<IMetadata>();
  readMetaFromFile(pAppIn, _appMetaStr);
  {
    setEntry(pAppIn.get(), MTK_CONTROL_HAL_ZOOM_RATIO, pack->mZoomRatio);
    param->pushMetadata(BID_META_IN_APP, pAppIn.get());
  }
  // update feature mask
  MINT64 featureMask =
    NSCam::NSPipelinePlugin::MTK_STREAMING_FEATURE_PREVIEW |
    NSCam::NSPipelinePlugin::MTK_STREAMING_FEATURE_VSDOF;
  auto pHalIn1 = std::make_shared<IMetadata>();
  readMetaFromFile(pHalIn1, _halMetaStr);
  {
    setEntry(pHalIn1.get(), MTK_FEATURE_STREAMING, featureMask);
    updateTuningFeature(pHalIn1.get(), false,
                        eMappingScenario_Preview,
                        eSensorComb_BayerBayer, LOG_TAG);

    param->pushMetadata(BID_META_IN_HAL_MAIN1, pHalIn1.get());
  }
  auto pHalIn2 = std::make_shared<IMetadata>();
  readMetaFromFile(pHalIn2, _halMetaStr);
  {
    setEntry(pHalIn2.get(), MTK_FEATURE_STREAMING, featureMask);
    updateTuningFeature(pHalIn2.get(), false,
                        eMappingScenario_Preview,
                        eSensorComb_BayerBayer, LOG_TAG);

    param->pushMetadata(BID_META_IN_HAL_MAIN2, pHalIn2.get());
  }
  auto pP1RetIn = std::make_shared<IMetadata>();
  {
    param->pushMetadata(BID_META_IN_P1_RETURN, pP1RetIn.get());
  }
  auto pAppOut = std::make_shared<IMetadata>();
  {
    param->pushMetadata(BID_META_OUT_APP, pAppOut.get());
  }
  auto pHalOut = std::make_shared<IMetadata>();
  {
    param->pushMetadata(BID_META_OUT_HAL, pHalOut.get());
  }

  {
    pack->mInput.mAppIn = pAppIn;
    pack->mInput.mHalIn1 = pHalIn1;
    pack->mInput.mHalIn2 = pHalIn2;
    pack->mInput.mP1RetIn = pP1RetIn;
    pack->mOutput.mAppOut = pAppOut;
    pack->mOutput.mHalOut = pHalOut;
  }
}

void parseFileName(std::string& app, std::string& hal) {
  std::string fileFolder = "/vendor/bin/testdata/";
  std::string fileList = fileFolder + "files.txt";
  std::ifstream ifs(fileList, std::ios::in);
  std::string str;
  while (ifs >> str) {
    if (str.find("AppMeta") != std::string::npos) {
      app = fileFolder + str;
    } else if (str.find("HalMeta") != std::string::npos) {
      hal = fileFolder + str;
    }
  }
  return;
}

void createImageBuffers(const StereoHAL::ENUM_STEREO_SCENARIO scenario,
                        IImageBufferPtr& pMain1FE,
                        IImageBufferPtr& pMain2FE,
                        IImageBufferPtr& pMain1Depth,
                        IImageBufferPtr& pMain2Depth) {
  using ImgParam = mcam::IImageBufferAllocator::ImgParam;
  const MUINT usage = mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
                      mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                      mcam::eBUFFER_USAGE_SW_WRITE_OFTEN;
  // create ImgParam
  ImgParam imgParam_FE1 = getImgParam_FEMain1(scenario);
  ImgParam imgParam_FE2 = getImgParam_FEMain2(scenario);
  ImgParam imgParam_Depth1 = getImgParam_DepthMain1(scenario);
  ImgParam imgParam_Depth2 = getImgParam_DepthMain2(scenario);
  // create empty image buffer
  pMain1FE = createBuffer(imgParam_FE1, "FE1", usage);
  pMain2FE = createBuffer(imgParam_FE2, "FE2", usage);
  pMain1Depth = createBuffer(imgParam_Depth1, "DEPTH1", usage);
  pMain2Depth = createBuffer(imgParam_Depth2, "DEPTH2", usage);
}

void prepareInputBuffer(const DepthParamPtr& request,
                        const std::shared_ptr<DepthEnquePack>& pack) {
  // create empty buffer
  IImageBufferPtr main1FE, main2FE, main1Depth, main2Depth;
  createImageBuffers(pack->mScenario, main1FE, main2FE, main1Depth, main2Depth);

  // prepare input buffers
  request->pushImageBuffer(NSDepthMap::PBID_IN_DEPTH1,
                           {main1Depth.get(), MRect()});
  request->pushImageBuffer(NSDepthMap::PBID_IN_DEPTH1_PRE,
                           {main1Depth.get(), MRect()});
  request->pushImageBuffer(NSDepthMap::PBID_IN_DEPTH2,
                           {main2Depth.get(), MRect()});
  request->pushImageBuffer(NSDepthMap::PBID_IN_FE1,
                           {main1FE.get(), MRect()});
  request->pushImageBuffer(NSDepthMap::PBID_IN_FE2,
                           {main2FE.get(), MRect()});

  // set input buffer to enque pack to control lifecycle
  pack->mInput.mFE1 = main1FE;
  pack->mInput.mFE2 = main2FE;
  pack->mInput.mDepth1 = main1Depth;
  pack->mInput.mDepth2 = main2Depth;
}

void prepareOutputBuffer(const DepthParamPtr& request,
                         const std::shared_ptr<DepthEnquePack>& pack) {
  using ImgParam = mcam::IImageBufferAllocator::ImgParam;
  // create empty buffer
  IImageBufferPtr buffer;
  ImgParam imgParam_DMBG = getImgParam_DMBG(pack->mScenario);
  buffer = createBuffer(imgParam_DMBG, "DMBG",
                        mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                        mcam::eBUFFER_USAGE_SW_WRITE_OFTEN);
  // prepare output buffers
  request->pushImageBuffer(NSDepthMap::PBID_OUT_DEPTHMAP,
                           {buffer.get(), MRect()});
  request->pushImageBuffer(NSDepthMap::PBID_OUT_DMBG,
                           {buffer.get(), MRect()});

  // set input buffer to enque pack to control lifecycle
  pack->mOutput.mDMBG = buffer;
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
