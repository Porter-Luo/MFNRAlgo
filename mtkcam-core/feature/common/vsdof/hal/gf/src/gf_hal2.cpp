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
/* MediaTek Inc. (C) 2021. All rights reserved.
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
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "GF_HAL2"

#include "internal/gf_hal_imp.h"

#include <af_param.h>

#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "mtkcam-core/feature/vsdof/providers/tuning_provider/stereo_tuning_provider.h"
#include "mtkcam-core/nvram/INvBufUtil.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_aaa_info_provider.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "internal/common/stereo_dp_util.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_VSDOF_HAL);

namespace StereoHAL {

GF2_HAL::GF2_HAL() : GF_HAL_COMMON() {
  MY_LOGI("ctor, this:%p", this);
}

GF2_HAL::~GF2_HAL() {
  // Delete working buffer
  if (_initInfo.pTuningInfo) {
    delete _initInfo.pTuningInfo;
    _initInfo.pTuningInfo = nullptr;
  }

  if (_pGfDrv) {
    AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                            "Delete MTKGF");
    _pGfDrv->Reset();
    _pGfDrv->destroyInstance(_pGfDrv);
    _pGfDrv = nullptr;
  }

  MY_LOGI("dtor, this:%p", this);
}

bool GF2_HAL::GF2Run(const GF2_IN_DATA& inData, GF2_OUT_DATA& outData) {
  GF_HAL_COMMON::setParam(inData);

  __setGFParams(inData, outData);
  __runGF();

  return true;
}

void GF2_HAL::init(const GF_HAL_INIT_DATA& initData, FastLogger* const logger) {
  GF_HAL_COMMON::init(initData, logger);
  const auto pSize = IStereoSizeProvider::getInstance();

  __bOutputDepthmap = initData.outputDepthmap;
  __ringBufCountList = initData.ringBufCountList;
  DMBG_SIZE = pSize->getBufferSize(E_DMBG, _eScenario, false),

  _pGfDrv = MTKGF::createInstance(DRV_GF_OBJ_SW);
  CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_VSDOF_HAL, _pGfDrv != nullptr,
                  "GF instance is NULL!");

  //=== Init sizes ===
  _initInfo.inputWidth = DMBG_SIZE.w;
  _initInfo.inputHeight = DMBG_SIZE.h;
  _initInfo.outputWidth = DMBG_SIZE.w;
  _initInfo.outputHeight = DMBG_SIZE.h;

  //=== Init tuning info ===
  _initInfo.pTuningInfo = new GFTuningInfo();
  std::vector<MINT32> tuningTable;
  std::vector<MINT32> dispCtrlPoints;
  std::vector<MINT32> blurGainTable;
  std::vector<std::pair<std::string, int>> tuningParamsList;
  StereoTuningProvider::getGFTuningInfo(
      _initInfo.pTuningInfo->coreNumber, tuningTable, dispCtrlPoints,
      blurGainTable, tuningParamsList, _eScenario);
  _initInfo.pTuningInfo->clrTblSize = tuningTable.size();
  _initInfo.pTuningInfo->clrTbl = NULL;
  if (_initInfo.pTuningInfo->clrTblSize > 0) {
    // GF will copy this array, so we do not need to delete
    // _initInfo.pTuningInfo->clrTbl, since tuningTable is a local variable
    // Coverity reviewed
    _initInfo.pTuningInfo->clrTbl = &tuningTable[0];
  }
  _initInfo.pTuningInfo->ctrlPointNum = dispCtrlPoints.size();
  _initInfo.pTuningInfo->dispCtrlPoints = NULL;
  _initInfo.pTuningInfo->blurGainTable = NULL;
  if (_initInfo.pTuningInfo->ctrlPointNum > 0) {
    // Coverity reviewed
    _initInfo.pTuningInfo->dispCtrlPoints = &dispCtrlPoints[0];
    _initInfo.pTuningInfo->blurGainTable = &blurGainTable[0];
  }
#ifdef GF_CUSTOM_PARAM
  std::vector<GFTuningParam> tuningParams;
  for (auto& param : tuningParamsList) {
    tuningParams.push_back(
        {const_cast<char*>(param.first.c_str()), param.second});
  }

  if (!_isAFSupported) {
    tuningParams.push_back({const_cast<char*>("gf.is_ff"), 1});
  }

  _initInfo.pTuningInfo->NumOfParam = tuningParams.size();
  _initInfo.pTuningInfo->params = &tuningParams[0];
#endif

  if (!__bOutputDepthmap) {
    _initInfo.gfMode = GF_MODE_VR_2P;
  } else {
    _initInfo.gfMode = GF_MODE_DPP;
  }
  _initInfo.stage = AFTER_DVP;

  // Init _initInfo.cam
  {
    _initInfo.cam.baseline = StereoSettingProvider::getStereoBaseline();
    _initInfo.cam.focalLength = initData.focalLenght;
    _initInfo.cam.fNumber = initData.aperture;
    _initInfo.cam.sensorWidth = initData.sensorPhysicalWidth;

    NSCam::IHalSensorList* pSensorList = NSCam::IHalSensorList::get();
    if (NULL == pSensorList) {
      MY_LOGE("Cannot get sensor list");
      return;
    }

    NSCam::IHalSensor* pIHalSensor =
        pSensorList->createSensor(LOG_TAG, _sensorIndex);
    int err = 0;
    if (NULL == pIHalSensor) {
      MY_LOGE("Cannot get hal sensor of sensor %d", _sensorIndex);
      err = 1;
    } else {
      SensorCropWinInfo sensorCropInfo;
      ::memset(&sensorCropInfo, 0, sizeof(sensorCropInfo));
      int32_t main1DevIdx = pSensorList->querySensorDevIdx(_sensorIndex);
      err = pIHalSensor->sendCommand(
          main1DevIdx, NSCam::SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
          (MUINTPTR)&_main1SensorScenario, (MUINTPTR)&sensorCropInfo, 0);
      pIHalSensor->destroyInstance(LOG_TAG);

      _initInfo.cam.pixelArrayW = sensorCropInfo.full_w;
      _initInfo.cam.sensorSizeW = sensorCropInfo.w0_size;
      _initInfo.cam.sensorScaleW = sensorCropInfo.scale_w;
    }

    MUINT32 junkStride;
    NSCam::MSize szMain1RRZO;
    NSCam::MRect tgCrop;
    pSize->getPass1Size({eSTEREO_SENSOR_MAIN1,
                         NSCam::eImgFmt_FG_BAYER10,
                         STEREO_DMA_PORT::YUV_R1,
                         _eScenario,
                         _basePreviewCropRatio},
                         // below are outputs
                         tgCrop, szMain1RRZO, junkStride);
    _initInfo.cam.rrzUsageW = tgCrop.s.w;

    _initInfo.cam.renderWidth = pSize->getP1YuvSize().w;
  }

  {
    AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                            "Init MTKGF");
    _pGfDrv->Init(reinterpret_cast<void*>(&_initInfo), NULL);
    // Get working buffer size
    _pGfDrv->FeatureCtrl(GF_FEATURE_GET_WORKBUF_SIZE, NULL,
                         &_initInfo.workingBuffSize);
  }

  // Allocate working buffer and set to GF
  if (_initInfo.workingBuffSize > 0) {
    _workingBuffer = StereoDpUtil::allocImageBuffer(
                       LOG_TAG, "GF2_HAL_WORKING_BUFFER", NSCam::eImgFmt_Y8,
                       NSCam::MSize(_initInfo.workingBuffSize, 1));
    if (_workingBuffer) {
      _initInfo.workingBuffAddr = reinterpret_cast<uint8_t*>(
                                    _workingBuffer->getBufVA(0));
      _initInfo.workingBuffFd = _workingBuffer->getPlaneFD(0);
      MY_LOGI("[GF_HAL2] Alloc %d bytes for GF working buffer",
              _initInfo.workingBuffSize);
      _pGfDrv->FeatureCtrl(GF_FEATURE_SET_WORKBUF_ADDR, &_initInfo, NULL);
    } else {
      MY_LOGE("Cannot create GF working buffer of size %d",
              _initInfo.workingBuffSize);
    }
  }

  _logInitInfo();
}

void GF2_HAL::__setGFParams(const GF2_IN_DATA& gf2Param,
                            GF2_OUT_DATA& gf2Output) {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "GF2 Set Proc");

  _procInfo.frame.sn = gf2Param.ndd_timestamp;
  _procInfo.frame.id = _requestNumber;

  // gf1Output
  if (nullptr == gf2Param.gf1Output ||
      0 == gf2Param.gf1Output->getBufVA(0)) {
    MY_LOGE("Need GF1 output");
    return;
  }

  __pDVGFParam = reinterpret_cast<DVGFParams*>(gf2Param.gf1Output->getBufVA(0));

  size_t numOfInBuffer = 0;
  size_t numOfOutBuffer = 0;

  auto SetInImage = [&](const GF2_INPUT_ENUM id __unused,
                        const GF_BUFFER_TYPE_ENUM algType,
                        mcam::IImageBuffer* const buffer,
                        const ENUM_GF_BUFFER_TYPE haltype) {
    __pDVGFParam->bufferInInfo[numOfInBuffer].type = algType;
    __pDVGFParam->bufferInInfo[numOfInBuffer].format =
      buffer->getImgFormat() == NSCam::eImgFmt_NV12 ? GF_IMAGE_NV12
                                                    : GF_IMAGE_YONLY;
    __pDVGFParam->bufferInInfo[numOfInBuffer].width = buffer->getImgSize().w;
    __pDVGFParam->bufferInInfo[numOfInBuffer].height = buffer->getImgSize().h;
    __pDVGFParam->bufferInInfo[numOfInBuffer].stride =
      buffer->getBufStridesInPixel(0);
    __pDVGFParam->bufferInInfo[numOfInBuffer].planeAddr0 =
      reinterpret_cast<PEL*>(buffer->getBufVA(0));
    if (buffer->getPlaneCount() > 1) {
      __pDVGFParam->bufferInInfo[numOfInBuffer].planeAddr1 =
      reinterpret_cast<PEL*>(buffer->getBufVA(1));
    }
    // xPU solution requirement
    __pDVGFParam->bufferInInfo[numOfInBuffer].fd = buffer->getPlaneFD(0);
    __pDVGFParam->bufferInInfo[numOfInBuffer].offset =
        buffer->getPlaneOffsetInBytes(0);
    __pDVGFParam->bufferInInfo[numOfInBuffer].ringBufNum =
        __ringBufCountList[haltype];
    numOfInBuffer++;
  };

  auto SetOutImage = [&](const GF2_OUTPUT_ENUM id __unused,
                         const GF_BUFFER_TYPE_ENUM algType,
                         mcam::IImageBuffer* const buffer,
                         const ENUM_GF_BUFFER_TYPE haltype) {
    __pDVGFParam->bufferOutInfo[numOfOutBuffer].type = algType;
    __pDVGFParam->bufferOutInfo[numOfOutBuffer].format =
      buffer->getImgFormat() == NSCam::eImgFmt_NV12 ? GF_IMAGE_NV12
                                                    : GF_IMAGE_YONLY;
    __pDVGFParam->bufferOutInfo[numOfOutBuffer].width = buffer->getImgSize().w;
    __pDVGFParam->bufferOutInfo[numOfOutBuffer].height = buffer->getImgSize().h;
    __pDVGFParam->bufferOutInfo[numOfOutBuffer].stride =
      buffer->getBufStridesInPixel(0);
    __pDVGFParam->bufferOutInfo[numOfOutBuffer].planeAddr0 =
      reinterpret_cast<PEL*>(buffer->getBufVA(0));
    // xPU solution requirement
    __pDVGFParam->bufferOutInfo[numOfOutBuffer].fd = buffer->getPlaneFD(0);
    __pDVGFParam->bufferOutInfo[numOfOutBuffer].offset =
      buffer->getPlaneOffsetInBytes(0);
    __pDVGFParam->bufferOutInfo[numOfOutBuffer].ringBufNum =
      __ringBufCountList[haltype];
    numOfOutBuffer++;
  };

  // guidedImage
  SetInImage(GF2_INPUT_GUIDE, GF_BUFFER_TYPE_DS,
             gf2Param.guidedImage, E_BUFFER_GUIDE_IMG);

  // dmwMap
  SetInImage(GF2_INPUT_DVP_DEPTH, GF_BUFFER_TYPE_DEPTH,
             gf2Param.dmwMap, E_BUFFER_DVP_DEPTH);

  // confidenceMap
  SetInImage(GF2_INPUT_DVP_CFM, GF_BUFFER_TYPE_CONF_REPT_FLAT,
             gf2Param.confidenceMap, E_BUFFER_DVP_CFM);

  // blurmap
  if (gf2Output.dmbg) {
    SetOutImage(GF2_OUTPUT_BLURMAP, GF_BUFFER_TYPE_BMAP,
                gf2Output.dmbg, E_BUFFER_BLURMAP);
  } else if (gf2Output.depthMap) {
    SetOutImage(GF2_OUTPUT_BLURMAP, GF_BUFFER_TYPE_DMAP,
                gf2Output.depthMap, E_BUFFER_BLURMAP);
  }

  __pDVGFParam->numOfInBuffer = numOfInBuffer;
  __pDVGFParam->numOfOutBuffer = numOfOutBuffer;

  _pGfDrv->FeatureCtrl(GF_FEATURE_SET_GF2_PARAMS, __pDVGFParam, NULL);

  _logProcInfo("");
}

void GF2_HAL::__runGF() {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "Run GF2");
  //================================
  //  Run GF
  //================================
  _pGfDrv->Main();

  _logResultInfo();
  // _dumpResultInfo();
  _dumpWorkingBuffer();
}

};  // namespace StereoHAL
