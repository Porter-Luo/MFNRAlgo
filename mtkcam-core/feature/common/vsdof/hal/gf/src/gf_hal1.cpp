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
#define LOG_TAG "GF_HAL1"

#include "internal/gf_hal_imp.h"

#include <af_param.h>

#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "mtkcam-core/feature/vsdof/providers/tuning_provider/stereo_tuning_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_aaa_info_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_fd_info_provider.h"
#include "mtkcam-interfaces/utils/hw/HwTransform.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#include "internal/stereo_nvram_provider_imp.h"
#include "internal/common/stereo_dp_util.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_VSDOF_HAL);

namespace StereoHAL {

size_t GF_HAL::getGF1OutputBufferSize() {
  auto s = IStereoSizeProvider::getInstance()->getBufferSize(E_GF1OUT);
  return s.size.w;
}

GF1_HAL::GF1_HAL() : GF_HAL_COMMON() {
  __pNvRamMgr = IStereoNvRamProvider::getInstance();
  __p3aInfoProvider = IStereo3AInfoProvider::getInstance();
  __pFDInfoProvider = IStereoFDInfoProvider::getInstance();
  __pOTInfoProvider = IStereoOTInfoProvider::getInstance();

  MY_LOGI("ctor, this:%p", this);
}

GF1_HAL::~GF1_HAL() {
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

bool GF1_HAL::GF1Run(const GF1_IN_DATA& inData, GF1_OUT_DATA& outData) {
  GF_HAL_COMMON::setParam(inData);
  ::memset(&_procInfo, 0, sizeof(_procInfo));
  ::memset(&_resultInfo, 0, sizeof(_resultInfo));

  __setGFParams(inData, outData);
  __runGF(outData);
  return true;
}

void GF1_HAL::init(const GF_HAL_INIT_DATA& initData, FastLogger* const logger) {
  GF_HAL_COMMON::init(initData, logger);

  __n3d = N3D_HAL::createInstance();

  const auto pSizeProvider = IStereoSizeProvider::getInstance();

  // Calculate Histogram Offset
  {
    // (128*2 + 1) ==> 260 (16 bytes aligned)
    const auto histSize = pSizeProvider->getBufferSize(E_HISTOGRAM, _eScenario);
    __histogramOffset = histSize.size.w - 260;
    MY_LOGD("Histogram: %zu + %d", __histogramOffset, histSize.size.w);
  }

  DMBG_SIZE = pSizeProvider->getBufferSize(E_DMBG, _eScenario);
  _depthInputArea = pSizeProvider->getBufferSize(E_NOC, _eScenario);

  int32_t main2Idx;
  StereoSettingProvider::getStereoSensorIndex(_sensorIndex, main2Idx);
  auto pStaticInfo = __p3aInfoProvider->getAFStaticInfo(_sensorIndex);
  if (pStaticInfo) {
    _isAFSupported = pStaticInfo->is_af;
  }

  MY_LOGD("Min P1 Crop Ratio %f", _MIN_P1_CROP_RATIO);
  __initAFWinTransform();
  __initFDDomainTransform();

  _pGfDrv = MTKGF::createInstance(DRV_GF_OBJ_SW);
  CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_VSDOF_HAL, _pGfDrv != nullptr,
                  "GF instance is NULL!");

  //=== Init sizes ===
  _initInfo.inputWidth = _depthInputArea.size.w;
  _initInfo.inputHeight = _depthInputArea.size.h;
  _initInfo.outputWidth = _depthInputArea.size.w;
  _initInfo.outputHeight = _depthInputArea.size.h;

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
  // Coverity reviewed
  _initInfo.pTuningInfo->params = &tuningParams[0];
#endif

  _initInfo.gfMode = GF_MODE_VR_2P;
  _initInfo.stage = AFTER_DVS;

  // rotate angle and rotate back size
  _initInfo.degree = _moduleRot;
  _initInfo.widthNoRot = DMBG_SIZE.w;
  _initInfo.heightNoRot = DMBG_SIZE.h;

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
    pSizeProvider->getPass1Size({eSTEREO_SENSOR_MAIN1,
                                 NSCam::eImgFmt_FG_BAYER10,
                                 STEREO_DMA_PORT::YUV_R1,
                                 _eScenario,
                                 _basePreviewCropRatio},
                                 // below are outputs
                                 tgCrop,
                                 szMain1RRZO,
                                 junkStride);
    _initInfo.cam.rrzUsageW = tgCrop.s.w;
    _initInfo.cam.renderWidth = pSizeProvider->getP1YuvSize().w;
  }

  {
    // Read from N3D tuning
    TUNING_PAIR_LIST_T tuningParams;
    StereoTuningProvider::getN3DTuningInfo(_eScenario, tuningParams);
    for (auto& tuning : tuningParams) {
      if (tuning.first == "n3d.c_offset") {
        _initInfo.cOffset = tuning.second;
        break;
      }
    }
  }

  if (_eScenario == eSTEREO_SCENARIO_RECORD) {
    // Read from VAIDEPTH tuning
    TUNING_PAIR_LIST_T tuningParams;
    MUINT32 coreNum;
    StereoTuningProvider::getVideoAIDepthTuningInfo(coreNum, tuningParams);
    for (auto& tuning : tuningParams) {
      if (tuning.first == "videoaidepth.shiftOffset") {
        _initInfo.dOffset = tuning.second;
        break;
      }
    }
  }

  if (__loadConvergence()) {
    MY_LOGD_IF(LOG_ENABLED, "Convergence data loaded");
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
                       LOG_TAG, "GF1_HAL_WORKING_BUFFER", NSCam::eImgFmt_Y8,
                       NSCam::MSize(_initInfo.workingBuffSize, 1));
    if (_workingBuffer) {
      _initInfo.workingBuffAddr = reinterpret_cast<uint8_t*>(
                                    _workingBuffer->getBufVA(0));
      _initInfo.workingBuffFd = _workingBuffer->getPlaneFD(0);
      MY_LOGI("[GF_HAL1] Alloc %d bytes for GF working buffer",
               _initInfo.workingBuffSize);
      _pGfDrv->FeatureCtrl(GF_FEATURE_SET_WORKBUF_ADDR, &_initInfo, NULL);
    } else {
      MY_LOGE("Cannot create GF working buffer of size %d",
              _initInfo.workingBuffSize);
    }
  }

  _logInitInfo();
}

void GF1_HAL::__setGFParams(const GF1_IN_DATA& gf1Param,
                            GF1_OUT_DATA& outData) {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "Set Proc");

  if (gf1Param.focalLensFactor > 0) {
    _procInfo.fb = gf1Param.focalLensFactor;
  } else {
    MY_LOGD("Invalid FB: %f, ignored", gf1Param.focalLensFactor);
  }
  __updateZoomParam(gf1Param.previewCropRatio, _procInfo);
  _procInfo.frame.sn = gf1Param.ndd_timestamp;
  _procInfo.frame.id = _requestNumber;
  _procInfo.afInfo.touchTrigger = false;
  NSCam::MPoint focusPoint;
  NSCam::MRect focusRect;

  FDInfoQueryParam fdQuery(_frameNumber);
  __pFDInfoProvider->getFDInfo(fdQuery);
  if (fdQuery._faceInfo.number_of_faces == 0) {
    _procInfo.faceNum = 0;
  } else {
    _procInfo.faceNum = fdQuery._faceInfo.number_of_faces;
    int MAX_FD_INDEX = std::min(__GF_MAX_FD_COUNT, _procInfo.faceNum);
    for (size_t f = 0; f < MAX_FD_INDEX; ++f) {
      __facesToFDinfo(&fdQuery._faceInfo, _procInfo.face[f], f);
    }
  }

  auto pAFInfo = __p3aInfoProvider->getAFInfo({_sensorIndex, _frameNumber});
  if (_isAFSupported) {
    if (!pAFInfo) {
      MY_LOGE("Cannot get AF info for sensor %d, frame %d", _sensorIndex,
              _frameNumber);
      return;
    }

    const bool IS_AF_STABLE = pAFInfo->is_af_stable;
    MY_LOGD_IF(LOG_ENABLED, "frame %d, AF stable %d, scenario %d",
               gf1Param.frameNumber, IS_AF_STABLE, _eScenario);
    _procInfo.afInfo.touchTrigger = IS_AF_STABLE;
    __updateDACInfo(pAFInfo, _procInfo.dacInfo);
    focusRect = __getAFRect(pAFInfo);
    focusPoint.x = focusRect.p.x + focusRect.s.w / 2;
    focusPoint.y = focusRect.p.y + focusRect.s.h / 2;

    // Convert from TG to GF domain
    auto& transParam = __getAFTransformParam(1.0f / _previewCropRatio);
    _procInfo.afInfo.pdCoverage.x = pAFInfo->pdCoverage.w * transParam.scaleW;
    _procInfo.afInfo.pdCoverage.y = pAFInfo->pdCoverage.h * transParam.scaleH;
    _procInfo.afInfo.pdGridNum.x  = pAFInfo->pdGridNum.w;
    _procInfo.afInfo.pdGridNum.y  = pAFInfo->pdGridNum.h;
    _procInfo.afInfo.pdLable = const_cast<PD_LABEL_T*>(&pAFInfo->pdLable[0]);
    __pdLabel_Size = pAFInfo->pdLableSize;
  } else {  // FF
    focusPoint = __lastTouchPoint;
    auto touchPoint =
        __getTouchPoint(NSCam::MPoint(gf1Param.touchPosX, gf1Param.touchPosY));
    __validateAFPoint(touchPoint);
    auto updateTouchPos = [&]() {
      focusPoint = touchPoint;
      __lastTouchPoint = touchPoint;
    };
    // Case 1: Trigger when ROI change
    if (__lastTouchPoint.x != touchPoint.x ||
        __lastTouchPoint.y != touchPoint.y) {
      MY_LOGD_IF(LOG_ENABLED, "Update Touch Point (%d, %d) -> (%d, %d)",
                 __lastTouchPoint.x, __lastTouchPoint.y,
                 touchPoint.x, touchPoint.y);
      updateTouchPos();
    } else {
      __hasFace = _procInfo.faceNum > 0;
      if (__hasFace) {
        focusPoint.x = focusRect.p.x + focusRect.s.w / 2;
        focusPoint.y = focusRect.p.y + focusRect.s.h / 2;
      }
    }
    // Always trigger for FF
    _procInfo.afInfo.touchTrigger = true;
  }

  {
    _procInfo.afInfo.touch.x = focusPoint.x;
    _procInfo.afInfo.touch.y = focusPoint.y;
    if (_isAFSupported) {
      _procInfo.afInfo.afType = static_cast<GF_AF_TYPE_ENUM>(pAFInfo->roi_type);
      _procInfo.afInfo.box0.x = focusRect.p.x;
      _procInfo.afInfo.box0.y = focusRect.p.y;
      _procInfo.afInfo.box1.x = focusRect.p.x + focusRect.s.w - 1;
      _procInfo.afInfo.box1.y = focusRect.p.y + focusRect.s.h - 1;
    } else {
      if (__hasFace) {
        _procInfo.afInfo.afType = GF_AF_FD;
      } else {
        _procInfo.afInfo.afType = GF_AF_AP;
      }
      _procInfo.afInfo.box0.x = focusPoint.x;
      _procInfo.afInfo.box0.y = focusPoint.y;
      _procInfo.afInfo.box1.x = focusPoint.x;
      _procInfo.afInfo.box1.y = focusPoint.y;
    }
  }

  // get object tracking info
  OTInfoQueryParam otQuery(eOTInfoRequest::REQ_GET_TRACKING, _frameNumber);
  __pOTInfoProvider->getOTInfo(otQuery);
  if (otQuery._trackingInfo.fTrustValue != 0) {
    // ROI
    __OTToGFPoint(otQuery._trackingInfo.i4TrackingBox[0],
                  otQuery._trackingInfo.i4TrackingBox[1],
                  _procInfo.object.box0.x, _procInfo.object.box0.y);
    __OTToGFPoint(otQuery._trackingInfo.i4TrackingBox[2],
                  otQuery._trackingInfo.i4TrackingBox[3],
                  _procInfo.object.box1.x, _procInfo.object.box1.y);
    // type
    auto __type = otQuery._trackingInfo.i4ObjType;
    _procInfo.object.type =
      static_cast<OBJ_CATEGORY_ENUM>(static_cast<int>(__type));
    // Conf
    _procInfo.object.conf = (otQuery._trackingInfo.fTrustValue) * 100;
    // frame number
    _procInfo.object.frame.id = otQuery._trackingInfo.i4FrameNum;
    // serial number
    _procInfo.object.frame.sn = otQuery._trackingInfo.u8image_timestamp;
  }

  {
    N3D_HAL_IN_PARAM_COMMON infLearningInfo;
    infLearningInfo.frameNumber[0]   = _frameNumber;
    infLearningInfo.frameNumber[1]   = _frameNumber;
    infLearningInfo.requestNumber    = _requestNumber;
    infLearningInfo.previewCropRatio = _previewCropRatio;
    _procInfo.inf_learn = __n3d->isInfLearningDone(infLearningInfo);
  }
  _procInfo.dof = StereoTuningProvider::getGFDoFValue(gf1Param.dofLevel,
                                                      _eScenario);

  auto size = gf1Param.nocMap->getImgSize();
  MY_LOGE_IF(
      (size.w != _depthInputArea.size.w || size.h != _depthInputArea.size.h),
      "Size mismatch: buffer size %dx%d, depth size %dx%d", size.w, size.h,
      _depthInputArea.size.w, _depthInputArea.size.h);

  size_t numOfInBuffer = 0;
  auto SetInImage = [&](const GF1_INPUT_ENUM id __unused,
                        const GF_BUFFER_TYPE_ENUM type,
                        mcam::IImageBuffer* const buffer) {
    if (buffer) {
      _procInfo.bufferInInfo[numOfInBuffer].type = type;
      _procInfo.bufferInInfo[numOfInBuffer].format =
        buffer->getImgFormat() == NSCam::eImgFmt_NV12 ? GF_IMAGE_NV12
                                                      : GF_IMAGE_YONLY;
      _procInfo.bufferInInfo[numOfInBuffer].width = buffer->getImgSize().w;
      _procInfo.bufferInInfo[numOfInBuffer].height = buffer->getImgSize().h;
      _procInfo.bufferInInfo[numOfInBuffer].stride =
        buffer->getBufStridesInPixel(0);
      _procInfo.bufferInInfo[numOfInBuffer].planeAddr0 =
        reinterpret_cast<PEL*>(buffer->getBufVA(0));
      if (buffer->getPlaneCount() > 1) {
        _procInfo.bufferInInfo[numOfInBuffer].planeAddr1 =
        reinterpret_cast<PEL*>(buffer->getBufVA(1));
      }
      numOfInBuffer++;
    }
  };

  size_t numOfOutBuffer = 0;
  auto SetOutImage = [&](const GF1_OUTPUT_ENUM id __unused,
                         mcam::IImageBuffer* const buffer) {
    if (buffer) {
      _procInfo.bufferOutInfo[numOfOutBuffer].planeAddr0 =
        reinterpret_cast<PEL*>(buffer->getBufVA(0));
      numOfOutBuffer++;
    }
  };

  // NOC
  SetInImage(GF1_INPUT_DVS_DEPTH, GF_BUFFER_TYPE_DEPTH,
             gf1Param.nocMap);
  // CONF
  SetInImage(GF1_INPUT_DVS_CFM, GF_BUFFER_TYPE_CONF_REPT_FLAT,
             gf1Param.confidenceMap);
  // MY_S
  SetInImage(GF1_INPUT_GUIDE, GF_BUFFER_TYPE_DS_PADDING,
             gf1Param.guidedImage);
  // HISTO (128 + 128 + 1)
  auto pHistogramAddr = reinterpret_cast<uint32_t*>(
                          gf1Param.histogramMap->getBufVA(0));
  pHistogramAddr += __histogramOffset;
  _procInfo.dvsHist = pHistogramAddr;
  pHistogramAddr += 128;
  _procInfo.dvsHistW = pHistogramAddr;
  pHistogramAddr += 128;
  _procInfo.dvsValidPixNum = *pHistogramAddr;

  // OIS
  SetInImage(GF1_INPUT_DPEI_DEPTH_WMAP, GF_BUFFER_TYPE_WMAP_DPEI,
             gf1Param.oisCancelMap);
  SetInImage(GF1_INPUT_AI_DEPTH_WMAP, GF_BUFFER_TYPE_WMAP_DPEO,
             gf1Param.oisRestoreMap);

  // DVGF
  SetOutImage(GF1_OUTPUT_DVGF, outData.dvgf);

  _procInfo.numOfInBuffer = numOfInBuffer;
  _procInfo.numOfOutBuffer = numOfOutBuffer;

  _logProcInfo("");
  _pGfDrv->FeatureCtrl(GF_FEATURE_SET_PROC_INFO, &_procInfo, NULL);
}

void GF1_HAL::__runGF(GF1_OUT_DATA& outData) {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG, "Run GF");
  //================================
  //  Run GF
  //================================
  _pGfDrv->FeatureCtrl(GF_FEATURE_STATISTICS, NULL, NULL);

  //================================
  //  Get result
  //================================
  ::memset(&_resultInfo, 0, sizeof(_resultInfo));
  {
    AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                            "Get Result");
    _pGfDrv->FeatureCtrl(GF_FEATURE_GET_RESULT, NULL, &_resultInfo);
  }
  //================================
  //  Log and Dump
  //================================
  {
    _pDVGFParam = reinterpret_cast<DVGFParams*>(outData.dvgf->getBufVA(0));
    _logResultInfo();
    _dumpResultInfo();
    _dumpWorkingBuffer();
    _pDVGFParam = nullptr;
  }

  // hwgf info
  {
    const auto _ptr = reinterpret_cast<DVGFParams*>(outData.dvgf->getBufVA(0));
    outData.hwgfRegVec.resize(DVGF_REG_NUM);
    for (size_t i = 0; i < outData.hwgfRegVec.size(); ++i) {
      outData.hwgfRegVec[i] = (*_ptr).hwgf[i];
    }
  }

  // bokeh af info
  GF_INFO_TO_AF bokehAFInfo;
  {
    bokehAFInfo.enable      = _resultInfo.bokehAf.enable;
    bokehAFInfo.dac         = _resultInfo.bokehAf.dac;
    bokehAFInfo.conf        = _resultInfo.bokehAf.conf;
    bokehAFInfo.topLeft     = __GFToAFPoint(_resultInfo.bokehAf.box0);
    bokehAFInfo.rightBottom = __GFToAFPoint(_resultInfo.bokehAf.box1);

    _p3AAssist->setBokehAFInfo(bokehAFInfo);
  }

  // bokeh ot info
  GF_INFO_TO_OT bokehOTInfo;
  {
    const auto topLeft     = __GFToOTPoint(_resultInfo.otTrigger.box0);
    const auto rightBottom = __GFToOTPoint(_resultInfo.otTrigger.box1);
    const auto roi = NSCam::MRect(topLeft,
                                  NSCam::MSize(rightBottom.x, rightBottom.y));
    bokehOTInfo._frameNo = _frameNumber;
    bokehOTInfo._triggerRoi = roi;
    if (_resultInfo.otTrigger.trigger == 0) {
      bokehOTInfo._status = eGFInfoStatus::STATUS_NEUTRAL;
    } else if (_resultInfo.otTrigger.trigger == 1) {
      bokehOTInfo._status = eGFInfoStatus::STATUS_TURN_ON;
    } else if (_resultInfo.otTrigger.trigger == 2) {
      bokehOTInfo._status = eGFInfoStatus::STATUS_TURN_OFF;
    }

    __pOTInfoProvider->setOTInfo(_frameNumber, bokehOTInfo);
  }

  MY_LOGD_IF(LOG_ENABLED,
             "BokehAFInfo: enable %d, dac %d, conf %d, roi (%d, %d, %d, %d) "
             "BokehOTInfo: %s",
              bokehAFInfo.enable,
              bokehAFInfo.dac, bokehAFInfo.conf,
              bokehAFInfo.topLeft.x, bokehAFInfo.topLeft.y,
              bokehAFInfo.rightBottom.x, bokehAFInfo.rightBottom.y,
              bokehOTInfo.toStr().c_str());

  // TODO(MTK): Should avoid using N3D instance from GF instance
  // per-frame set Convergence value to N3D hal
  {
    N3D_HAL_IN_PARAM_CONVERGENCE convergenceInfo;
    convergenceInfo.frameNumber[0]   = _frameNumber;
    convergenceInfo.frameNumber[1]   = _frameNumber;
    convergenceInfo.requestNumber    = _requestNumber;
    convergenceInfo.previewCropRatio = _previewCropRatio;
    convergenceInfo.data             = _resultInfo.nvram;
    convergenceInfo.len              = sizeof(_resultInfo.nvram);
    __n3d->setConvergence(convergenceInfo);
  }
}

void GF1_HAL::__initAFWinTransform() {
  float baseRatio = 1.0f / StereoSettingProvider::getBasePreviewCropRatio();
  auto& param = __getAFTransformParam(baseRatio);
  MY_LOGI("AF Transform for %.2fx: offset(%d, %d), scale(%f, %f)",
          baseRatio, param.offsetX, param.offsetY, param.scaleW, param.scaleH);
}

void GF1_HAL::__initFDDomainTransform() {
  float baseRatio = 1.0f / StereoSettingProvider::getBasePreviewCropRatio();
  auto& param = __getFDTransformParam(baseRatio);
  MY_LOGI("FD Transform for %.2fx: offset(%d, %d), scale(%f, %f)", baseRatio,
          param.offsetX, param.offsetY, param.scaleW, param.scaleH);
}

NSCam::MPoint GF1_HAL::__AFToGFPoint(const NSCam::MPoint& ptAF) {
  auto& param = __getAFTransformParam(1.0f / _previewCropRatio);
  auto out = NSCam::MPoint((ptAF.x - param.offsetX) * param.scaleW,
                           (ptAF.y - param.offsetY) * param.scaleH);
  if (out.x < 0 || out.y < 0) {
    MY_LOGW("correct negative point from (%d,%d)", out.x, out.y);
    out.x = (out.x > 0) ? out.x : 0;
    out.y = (out.y > 0) ? out.y : 0;
  }
  MY_LOGI("CropRatio: %.2f AFTransformParam: "
          "Scale(%.2f, %.2f) Offset(%d, %d) In(%d, %d), Out(%d, %d)",
           _previewCropRatio,
           param.scaleW, param.scaleH, param.offsetX, param.offsetY,
           ptAF.x, ptAF.y, out.x, out.y);
  return out;
}

NSCam::MPoint GF1_HAL::__GFToAFPoint(const GFCoord& ptGF) {
  auto& param = __getAFTransformParam(1.0f / _previewCropRatio);
  return NSCam::MPoint(ptGF.x/param.scaleW + param.offsetX,
                       ptGF.y/param.scaleH + param.offsetY);
}

NSCam::MPoint GF1_HAL::__GFToOTPoint(const GFCoord& ptGF) {
  // GF-domain -> TG-domain
  const auto& tgParam = __getOTTransformParam(1.0f / _previewCropRatio);
  const NSCam::MRect tgCrop(
      NSCam::MPoint(tgParam.offsetX, tgParam.offsetY),
      NSCam::MSize(DMBG_SIZE.w / tgParam.scaleW,
                   DMBG_SIZE.h / tgParam.scaleH));
  const NSCam::MPoint tgOut(ptGF.x/tgParam.scaleW + tgParam.offsetX,
                            ptGF.y/tgParam.scaleH + tgParam.offsetY);
  // TG-domain -> ActiveArray-domain
  NSCam::MPoint activeOut;
  NSCamHW::HwMatrix tgToActiveMatrix;
  NSCamHW::HwTransHelper hwTransHelper(_sensorIndex);
  hwTransHelper.getMatrixToActive(_main1SensorScenario, tgToActiveMatrix);
  tgToActiveMatrix.transform(tgOut, activeOut);

  MY_LOGD_IF(LOG_ENABLED, "In(%d, %d) "
             "TG: Scale(%.2f, %.2f) Crop(%d, %d, %d, %d) Out(%d, %d) "
             "Active: Out(%d, %d)",
              ptGF.x, ptGF.y,
              tgParam.scaleW, tgParam.scaleH,
              tgParam.offsetX, tgParam.offsetY,
              tgCrop.s.w, tgCrop.s.h,
              tgOut.x, tgOut.y,
              activeOut.x, activeOut.y);

  return activeOut;
}

NSCam::MRect GF1_HAL::__getAFRect(const AF_INFO_TO_VSDOF* afInfo) {
  auto topLeft = __AFToGFPoint(NSCam::MPoint(afInfo->roi_left,
                                             afInfo->roi_top));
  auto bottomRight = __AFToGFPoint(NSCam::MPoint(afInfo->roi_right,
                                                 afInfo->roi_bottom));

  auto focusRect = NSCam::MRect(topLeft,
                                NSCam::MSize(bottomRight.x - topLeft.x + 1,
                                             bottomRight.y - topLeft.y + 1));

  // Handle out-of-range, center point will not change, but size will
  if (focusRect.p.x < 0) {
    focusRect.s.w -= -focusRect.p.x * 2;
    focusRect.p.x = 0;
  }

  if (focusRect.p.y < 0) {
    focusRect.s.h -= -focusRect.p.y * 2;
    focusRect.p.y = 0;
  }

  int offset = focusRect.p.x + focusRect.s.w - DMBG_SIZE.w;
  if (offset > 0) {
    focusRect.s.w -= offset;
  }

  offset = focusRect.p.y + focusRect.s.h - DMBG_SIZE.h;
  if (offset > 0) {
    focusRect.s.h -= offset;
  }
  if (focusRect.s.w < 0 || focusRect.s.h < 0) {
    MY_LOGW("correct negative size from (%dx%d)",
      focusRect.s.w, focusRect.s.h);
    focusRect.s.w = (focusRect.s.w > 0) ? focusRect.s.w : 1;
    focusRect.s.h = (focusRect.s.h > 0) ? focusRect.s.h : 1;
  }

  MY_LOGI("AF ROI (%d %d) (%d %d) center (%d, %d), "
          "GF (%d %d) (%d %d) center (%d, %d), "
          "Focus (%d, %d), %dx%d center (%d, %d)",
          afInfo->roi_left, afInfo->roi_top,
          afInfo->roi_right, afInfo->roi_bottom,
          (afInfo->roi_left + afInfo->roi_right) / 2,
          (afInfo->roi_top + afInfo->roi_bottom) / 2,
          topLeft.x, topLeft.y, bottomRight.x, bottomRight.y,
          (topLeft.x + bottomRight.x) / 2,
          (topLeft.y + bottomRight.y) / 2,
          focusRect.p.x, focusRect.p.y, focusRect.s.w, focusRect.s.h,
          focusRect.p.x + focusRect.s.w / 2,
          focusRect.p.y + focusRect.s.h / 2);

  return focusRect;
}

NSCam::MPoint GF1_HAL::__getTouchPoint(NSCam::MPoint ptIn) {
  NSCam::MPoint ptResult;

  ptResult.x = (ptIn.x + 1000.0f) / 2000.0f * DMBG_SIZE.w;
  ptResult.y = (ptIn.y + 1000.0f) / 2000.0f * DMBG_SIZE.h;

  return ptResult;
}

bool GF1_HAL::__validateAFPoint(NSCam::MPoint& ptIn) {
  bool ret = true;
  if (ptIn.x < 0) {
    MY_LOGW("Invalid AF point: (%d, %d)", ptIn.x, ptIn.y);
    ptIn.x = 0;
    ret = false;
  } else if (ptIn.x >= DMBG_SIZE.w) {
    MY_LOGW("Invalid AF point: (%d, %d)", ptIn.x, ptIn.y);
    ptIn.x = DMBG_SIZE.w - 1;
    ret = false;
  }

  if (ptIn.y < 0) {
    MY_LOGW("Invalid AF point: (%d, %d)", ptIn.x, ptIn.y);
    ptIn.y = 0;
    ret = false;
  } else if (ptIn.y >= DMBG_SIZE.h) {
    MY_LOGW("Invalid AF point: (%d, %d)", ptIn.x, ptIn.y);
    ptIn.y = DMBG_SIZE.h - 1;
    ret = false;
  }

  return ret;
}

void GF1_HAL::__updateDACInfo(const AF_INFO_TO_VSDOF* afInfo,
                              GFDacInfo& dacInfo) {
  dacInfo.min = afInfo->dac_min;
  dacInfo.max = afInfo->dac_max;
  dacInfo.cur = afInfo->cur_dac;
}

void GF1_HAL::__facePointToGFPoint(int inX, int inY, int& outX, int& outY) {
  NSCam::MPoint pt(inX, inY);
  auto& param = __getFDTransformParam(1.0f / _previewCropRatio);
  pt.x = (pt.x - param.offsetX) * param.scaleW;
  pt.y = (pt.y - param.offsetY) * param.scaleH;
  outX = pt.x;
  outY = pt.y;

  MY_LOGD_IF(LOG_ENABLED, "CropRatio: %.2f FDTransformParam: "
             "scaleW(%.2f) scaleH(%.2f) offsetX(%d) offsetY(%d)"
             " In(%d, %d), Out(%d, %d), RotOut(%d, %d)",
             _previewCropRatio,
             param.scaleW, param.scaleH, param.offsetX, param.offsetY,
             inX, inY, pt.x, pt.y, outX, outY);
}

void GF1_HAL::__facesToFDinfo(const MtkCameraFaceMetadata* const fd,
                              GFFdInfo& fdInfo,
                              size_t fdIndex) {
  if (NULL == fd || fdIndex >= __GF_MAX_FD_COUNT) {
    return;
  }

  fdInfo.conf = fd->faces[fdIndex].score;
  fdInfo.rip = fd->fld_rip[fdIndex];
  fdInfo.rop = fd->fld_rop[fdIndex];
  fdInfo.visiblePercent = fd->visible_percent[fdIndex];

  __facePointToGFPoint(fd->faces[fdIndex].rect[0], fd->faces[fdIndex].rect[1],
                       fdInfo.box0.x, fdInfo.box0.y);

  __facePointToGFPoint(fd->faces[fdIndex].rect[2], fd->faces[fdIndex].rect[3],
                       fdInfo.box1.x, fdInfo.box1.y);

  __facePointToGFPoint(fd->leyex0[fdIndex], fd->leyey0[fdIndex], fdInfo.eyeL0.x,
                       fdInfo.eyeL0.y);
  __facePointToGFPoint(fd->leyex1[fdIndex], fd->leyey1[fdIndex], fdInfo.eyeL1.x,
                       fdInfo.eyeL1.y);
  __facePointToGFPoint(fd->reyex0[fdIndex], fd->reyey0[fdIndex], fdInfo.eyeR0.x,
                       fdInfo.eyeR0.y);
  __facePointToGFPoint(fd->reyex1[fdIndex], fd->reyey1[fdIndex], fdInfo.eyeR1.x,
                       fdInfo.eyeR1.y);

  __facePointToGFPoint(fd->nosex[fdIndex], fd->nosex[fdIndex], fdInfo.nose.x,
                       fdInfo.nose.y);

  __facePointToGFPoint(fd->mouthx0[fdIndex], fd->mouthy0[fdIndex],
                       fdInfo.mouth0.x, fdInfo.mouth0.y);
  __facePointToGFPoint(fd->mouthx1[fdIndex], fd->mouthy1[fdIndex],
                       fdInfo.mouth1.x, fdInfo.mouth1.y);
}

void GF1_HAL::__OTToGFPoint(const int& inX, const int& inY,
                            int& outX, int& outY) {
  auto& param = __getOTTransformParam(1.0f / _previewCropRatio);
  outX = (inX - param.offsetX) * param.scaleW;
  outY = (inY - param.offsetY) * param.scaleH;

  MY_LOGD_IF(LOG_ENABLED, "CropRatio: %.2f OTTransformParam: "
             "Scale(%.2f, %.2f) Offset(%d, %d) In(%d, %d), Out(%d, %d)",
             _previewCropRatio,
             param.scaleW, param.scaleH, param.offsetX, param.offsetY,
             inX, inY, outX, outY);
}

GF1_HAL::CoordTransformParam& GF1_HAL::__getFDTransformParam(
    float main1RoomRatio) {
  auto it = __fdTransformMap.find(main1RoomRatio);
  if (it != __fdTransformMap.end()) {
    return it->second;
  }

  NSCam::MRect tgCrop;
  IStereoSizeProvider::getInstance()->getPass1ActiveArrayCrop(
      eSTEREO_SENSOR_MAIN1, tgCrop, true, 1.0f / main1RoomRatio);
  __fdTransformMap.emplace(main1RoomRatio,
                           CoordTransformParam(tgCrop, DMBG_SIZE));
  return __fdTransformMap[main1RoomRatio];
}

GF1_HAL::CoordTransformParam& GF1_HAL::__getAFTransformParam(
    float main1RoomRatio) {
  auto it = __afTransformMap.find(main1RoomRatio);
  if (it != __afTransformMap.end()) {
    return it->second;
  }

  NSCam::MRect tgCrop;
  IStereoSizeProvider::getInstance()->getPass1ActiveArrayCrop(
      eSTEREO_SENSOR_MAIN1, tgCrop, true, 1.0f / main1RoomRatio);
  __afTransformMap.emplace(main1RoomRatio,
                           CoordTransformParam(tgCrop, DMBG_SIZE));
  return __afTransformMap[main1RoomRatio];
}

GF1_HAL::CoordTransformParam& GF1_HAL::__getOTTransformParam(
    float main1RoomRatio) {
  auto it = __otTransformMap.find(main1RoomRatio);
  if (it != __otTransformMap.end()) {
    return it->second;
  }

  NSCam::MRect tgCrop;
  IStereoSizeProvider::getInstance()->getPass1ActiveArrayCrop(
      eSTEREO_SENSOR_MAIN1, tgCrop, true, 1.0f / main1RoomRatio);
  __otTransformMap.emplace(main1RoomRatio,
                           CoordTransformParam(tgCrop, DMBG_SIZE));
  return __otTransformMap[main1RoomRatio];
}

void GF1_HAL::__updateZoomParam(float zoomRatio, GFProcInfo& procInfo) {
  procInfo.zoomRatioP1 = 1.0f;
  procInfo.zoomRatioP2 = 1.0f;

  if (zoomRatio < 0.0f || zoomRatio > 1.0f) {
    MY_LOGW("Invalid preview crop ratio %f", zoomRatio);
    return;
  }

  if (zoomRatio >= _MIN_P1_CROP_RATIO) {
    procInfo.zoomRatioP1 = 1.0f / zoomRatio;
  } else {
    procInfo.zoomRatioP1 = 1.0f / _MIN_P1_CROP_RATIO;
    procInfo.zoomRatioP2 = _MIN_P1_CROP_RATIO / zoomRatio;
  }
  // per-frame updates preview crop ratio
  _previewCropRatio = zoomRatio;

  MY_LOGD_IF(LOG_ENABLED, "MIN_P1_CROP_RATIO: %.2f CropRatio: %.2f "
             "zoomRatioP1: %.2f zoomRatioP2: %.2f",
             _MIN_P1_CROP_RATIO, _previewCropRatio,
             procInfo.zoomRatioP1, procInfo.zoomRatioP2);
}

bool GF1_HAL::__loadConvergence() {
  int32_t main1DevIdx = 0, main2DevIdx = 0;
  StereoSettingProvider::getStereoSensorDevIndex(main1DevIdx, main2DevIdx);
  if (main1DevIdx < 0 || main2DevIdx < 0) {
    MY_LOGE("Invalid main1Id: %d main2Id: %d from getStereoSensorDevIndex",
            main1DevIdx, main2DevIdx);
  }

  static NVRAM_CAMERA_GEOMETRY_STRUCT* pNvramData;
  // read nvram buffer from StereoNvRamMgr
  if (!static_cast<StereoNvRamProviderImp*>(__pNvRamMgr.get())
        ->_readNvRamBuffer(CAMERA_NVRAM_DATA_GEOMETRY,
                           main1DevIdx,
                           (void*&)pNvramData)) {
    return false;
  }
  MY_LOGD_IF(LOG_ENABLED, "NVRAM(%p)", pNvramData);

  const size_t CONV_SIZE = sizeof(_initInfo.nvram);
  MUINT8* convAddr =
      reinterpret_cast<MUINT8*>(&(pNvramData->StereoNvramData.StereoData[0]))
      + sizeof(pNvramData->StereoNvramData.StereoData) - CONV_SIZE;
  ::memcpy(_initInfo.nvram, convAddr, CONV_SIZE);

  return true;
}

};  // namespace StereoHAL
