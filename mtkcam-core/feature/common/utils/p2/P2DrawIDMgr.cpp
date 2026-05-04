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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#include <mtkcam-core/feature/utils/p2/P2DrawIDMgr.h>
#define ILOG_MODULE_TAG P2Util
#include <mtkcam-core/feature/utils/log/ILogHeader.h>
#include <mtkcam-core/feature/utils/p2/P2Util.h>
#include <mtkcam-core/feature/utils/p2/P2UtilHeader.h>
#include <mtkcam-interfaces/thirdparty/mtk/mtk_streaming_feature_type.h>
#include <utility>
#include <vector>
#include <memory>
#include <string>

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_PROC_COMMON);

namespace NSCam {
namespace Feature {
namespace P2Util {

#define PROPERTY_VALUE_MAX 1024

P2DrawIDMgr::P2DrawIDMgr(/* args */) {
  mDrawIDUtil = DebugDrawID::createInstance();
  mlinePixel = NSP2Util::property_get_int32("vendor.debug.cam.drawid.size", 3);
  setEnable(mDrawIDUtil->needDraw());

  char property_buf[PROPERTY_VALUE_MAX];
  NSP2Util::property_get("debug.cam.draw.ctrl", property_buf, "");
  std::string property_str(property_buf);
  for_each(property_str.begin(), property_str.end(),
           [](char& c) { c = toupper(c); });
  mDrawCtrl.en = 0;
  if (property_str.find("UNIQUE") != std::string::npos)
    mDrawCtrl.en_bit.unique = 1;
  if (property_str.find("MAGIC") != std::string::npos)
    mDrawCtrl.en_bit.magic_num = 1;
  if (property_str.find("ISO") != std::string::npos)
    mDrawCtrl.en_bit.iso = 1;
  if (property_str.find("LV") != std::string::npos)
    mDrawCtrl.en_bit.lv = 1;
  if (property_str.find("DAC") != std::string::npos)
    mDrawCtrl.en_bit.dac = 1;
  if (property_str.find("TYPE") != std::string::npos)
    mDrawCtrl.en_bit.img_type = 1;
  if (property_str.find("FLK") != std::string::npos)
    mDrawCtrl.en_bit.flk = 1;
  if (property_str.find("EXPNUM") != std::string::npos)
    mDrawCtrl.en_bit.expnum = 1;
  if (property_str.find("EXP") != std::string::npos)
    mDrawCtrl.en_bit.exp = 1;
  if (property_str.find("COST") != std::string::npos)
    mDrawCtrl.en_bit.cost = 1;
  if (property_str.find("TRIPOD") != std::string::npos)
    mDrawCtrl.en_bit.tripod = 1;
  if (property_str.find("SCENARIO") != std::string::npos)
    mDrawCtrl.en_bit.db_scenario = 1;
  if (property_str.find("PDINFO") != std::string::npos)
    mDrawCtrl.en_bit.pd_info = 1;
  if (property_str.find("HDR") != std::string::npos)
    mDrawCtrl.en_bit.hdr_mode = 1;
  if (property_str.find("NAME") != std::string::npos)
    mDrawCtrl.en_bit.name = 1;


  // if (property_str.find("VNR") != std::string::npos)
  //   mDrawCtrl.en_bit.custom |= toBitwise(ECustomDraw::VNR);

  int tripodEn =
    NSP2Util::property_get_int32("vendor.debug.cam.drawid.tripod_en", 0);
  if (1 == tripodEn) {
    mDrawCtrl.en_bit.tripod = 1;
  }
  int scenarioEn =
    NSP2Util::property_get_int32("vendor.debug.cam.drawid.sceneario_en", 0);
  if (1 == scenarioEn) {
    mDrawCtrl.en_bit.db_scenario = 1;
  }
  int tsf_mv_en =
    NSP2Util::property_get_int32("vendor.debug.cam.drawid.tsf_mv_en", 0);
  if (1 == tsf_mv_en) {
    mDrawCtrl.en_bit.tsf_mv = 1;
  }

  mOffsetX =
    NSCam::Utils::Properties::property_get_int32("debug.cam.drawid.x", 0);
  mOffsetY =
    NSCam::Utils::Properties::property_get_int32("debug.cam.drawid.y", 0);
}

P2DrawIDMgr::~P2DrawIDMgr() {
  if (mDrawIDUtil) {
    mDrawIDUtil->destroyInstance();
    mDrawIDUtil = NULL;
  }
}

void P2DrawIDMgr::fill(DrawIDData& drawIDData, MINT32 mwframeNo,
                       IMetadata* halMeta, IMetadata* p1AppMeta) {
  drawIDData.mMWFrameNo = mwframeNo;

  // P1 HAL
  IMetadata::getEntry<MINT32>(halMeta,
      MTK_PIPELINE_UNIQUE_KEY, drawIDData.mMWUniqueKey, 0);
  IMetadata::getEntry<MINT32>(halMeta,
      MTK_REAL_LV, drawIDData.mLV, 0);
  IMetadata::getEntry<MINT32>(halMeta,
      MTK_3A_AF_LENS_POSITION, drawIDData.mLensPosition, 0);
  IMetadata::getEntry<MINT32>(halMeta,
      MTK_3A_PD_INFO, drawIDData.mPDInfo, 0);
  IMetadata::getEntry<MINT32>(halMeta,
      MTK_3A_FLICKER_RESULT, drawIDData.mFlickerResult, 0);
  IMetadata::getEntry<MINT32>(halMeta,
    MTK_3A_FLICKER_RATIO, drawIDData.mFlickerRatio, 0);
  IMetadata::getEntry<MINT32>(halMeta,
    MTK_3A_FLICKER_FREQUENCY, drawIDData.mFlickerFrequency, 0);
  IMetadata::getEntry<MINT32>(halMeta,
    MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM, drawIDData.mValidExpNum, 0);
  MINT64 featureMask = 0;
  IMetadata::getEntry<MINT64>(halMeta, MTK_FEATURE_STREAMING, featureMask, 0);
  if (!drawIDData.mValidExpNum &&
      (featureMask & NSCam::NSPipelinePlugin::MTK_STREAMING_FEATURE_VHDR)) {
    MINT32 vhdrRes = 0;
    if (IMetadata::getEntry<MINT32>(
        p1AppMeta, MTK_HDR_FEATURE_VHDR_RESULT, vhdrRes, 0)) {
      drawIDData.mValidExpNum = 2;
    } else {
      drawIDData.mValidExpNum = 1;
    }
  }
  IMetadata::getEntry<MINT32>(halMeta,
    MTK_HDR_FEATURE_HDR_HAL_MODE, drawIDData.mHDRHalMode, 0);

  // update EXP ISO
  MINT32 hdrISO = 0;
  IMetadata::getEntry<MINT32>(halMeta, MTK_3A_AE_HDR_MIXED_ISO, hdrISO, 0);
  MINT32 realISO = 0;
  MBOOL isoGet = tryGet<MINT32>(p1AppMeta, MTK_SENSOR_SENSITIVITY, realISO);
  drawIDData.mISO = (hdrISO != 0) ? hdrISO : realISO;
  MBOOL expGet = tryGet<MINT64>(p1AppMeta,
        MTK_SENSOR_EXPOSURE_TIME, drawIDData.mEXP);

  MY_LOGD("hdrISO(%d), realISO(%d), finalISO(%d), EXP(%" PRId64 ")"
               " isoGet(%d) expGet(%d)",
               hdrISO, realISO, drawIDData.mISO,
               drawIDData.mEXP, isoGet, expGet);

  IMetadata::getEntry<MUINT8>(halMeta,
      MTK_HAL_ISP_TRIPOD_MODE, drawIDData.mTripodMode, 0);
  IMetadata::getEntry<MINT32>(halMeta,
      MTK_HAL_ISP_TRIPOD_MAX_GYRO_MV, drawIDData.mMaxGyroMv, 0);
  int ret = IMetadata::getEntry<IMetadata::Memory>(
      halMeta, MTK_HAL_ISP_DB_SCENARIO, drawIDData.mDbScenario);
  IMetadata::getEntry<MFLOAT>(halMeta,
      MTK_ISP_TSF_MV_SUM_X, drawIDData.tsf_mv_sum_x, 0);
  IMetadata::getEntry<MFLOAT>(halMeta,
      MTK_ISP_TSF_MV_SUM_Y, drawIDData.tsf_mv_sum_y, 0);
}

void P2DrawIDMgr::draw(const DrawIDData& drawIDData, const char imgType,
                       mcam::IImageBuffer* ptr, MBOOL drawTS, P2Res* p2res) {
#define DRAW_STR(str) mDrawIDUtil->draw(str,                          \
                    offset_x, offset_y += mlinePixel * maskH + 10,  \
                    reinterpret_cast<char*>(ptr->getBufVA(0)),      \
                    ptr->getImgSize().w, ptr->getImgSize().h,       \
                    ptr->getBufStridesInBytes(0),                   \
                    ptr->getBufSizeInBytes(0), mlinePixel);

  if (isHalAfbcFormat(static_cast<EImageFormat>(ptr->getImgFormat())) ||
      isHalUfbcFormat(static_cast<EImageFormat>(ptr->getImgFormat()))) {
    return;
  }

  if (mDrawCtrl.en) {
    unsigned offset_x = mOffsetX ? mOffsetX : 100;
    unsigned offset_y = mOffsetY ? mOffsetY : 100;

    unsigned maskH = 5; /* Reference : DebugDrawID module */

    if (mDrawCtrl.en_bit.name) {
      DRAW_STR("NAME" + mName);
    }
    if (mDrawCtrl.en_bit.unique) {
      DRAW_STR("UNI" + std::to_string(drawIDData.mMWUniqueKey));
    }
    if (mDrawCtrl.en_bit.magic_num) {
      DRAW_STR("NUM" + std::to_string(drawIDData.mMWFrameNo));
    }

    if (mDrawCtrl.en_bit.dac) {
      DRAW_STR(
        "DAC" + std::to_string(drawIDData.mLensPosition));
    }

    if (mDrawCtrl.en_bit.lv) {
      DRAW_STR("LV" + std::to_string(drawIDData.mLV));
    }

    if (mDrawCtrl.en_bit.iso) {
      DRAW_STR("ISO" + std::to_string(drawIDData.mISO));
    }

    if (mDrawCtrl.en_bit.exp) {
      MINT32 exp = (MINT32) (drawIDData.mEXP/1000);
      DRAW_STR("EXP" + std::to_string(exp));
    }

    if (mDrawCtrl.en_bit.img_type) {
      DRAW_STR("TYPE " + std::to_string(imgType));
    }

    if (mDrawCtrl.en_bit.flk) {
      DRAW_STR(
          "FLK"+ std::to_string(drawIDData.mFlickerResult));
      DRAW_STR(
          "ACDC"+ std::to_string(drawIDData.mFlickerRatio));
      DRAW_STR("FREQ" +
          std::to_string(drawIDData.mFlickerFrequency));
    }

    if (mDrawCtrl.en_bit.expnum) {
      DRAW_STR("ValidExp" +
          std::to_string(drawIDData.mValidExpNum));
    }

    if (mDrawCtrl.en_bit.tsf_mv) {
      if (drawIDData.tsf_mv_sum_x < 0) {
        DRAW_STR("SUMX N" + std::to_string((int32_t)drawIDData.tsf_mv_sum_x));
      } else {
        DRAW_STR("SUMX " + std::to_string((int32_t)drawIDData.tsf_mv_sum_x));
      }

      if (drawIDData.tsf_mv_sum_y < 0) {
        DRAW_STR("SUMY N" + std::to_string((int32_t)drawIDData.tsf_mv_sum_y));
      } else {
        DRAW_STR("SUMY " + std::to_string((int32_t)drawIDData.tsf_mv_sum_y));
      }
    }

    if (mDrawCtrl.en_bit.cost && p2res) {
      int showResGpB = (imgType == TYPE_REC) &&
                      (p2res->mCostGpB.mCurrCostL >= 0);
      std::string groupStr = showResGpB ? "GroupB" : "GroupA";
      auto resCost = showResGpB ? p2res->mCostGpB :
                                  p2res->mCostGpA;
      int currCostLevel = resCost.mCurrCostL;
      int prevCostLevel = resCost.mPrevCostL;
      bool levelChange = resCost.mCostLevelChange;
      // update cost level count
      if ((imgType == TYPE_REC) && (p2res->mCostGpB.mCurrCostL >= 0)) {
        if (currCostLevel == 0) mGpBCount.mL0++;
        else if (currCostLevel == 1) mGpBCount.mL1++;
        else if (currCostLevel == 2) mGpBCount.mL2++;
        else if (currCostLevel == 3) mGpBCount.mL3++;
      } else if (imgType == TYPE_DISP) {
        if (currCostLevel == 0) mGpACount.mL0++;
        else if (currCostLevel == 1) mGpACount.mL1++;
        else if (currCostLevel == 2) mGpACount.mL2++;
        else if (currCostLevel == 3) mGpACount.mL3++;
      }
      int countL0 = showResGpB ? mGpBCount.mL0 : mGpACount.mL0;
      int countL1 = showResGpB ? mGpBCount.mL1 : mGpACount.mL1;
      int countL2 = showResGpB ? mGpBCount.mL2 : mGpACount.mL2;
      int countL3 = showResGpB ? mGpBCount.mL3 : mGpACount.mL3;
      DRAW_STR(groupStr);
      DRAW_STR("CostLevel " + std::to_string(currCostLevel));
      DRAW_STR("Level0 count " + std::to_string(countL0));
      DRAW_STR("Level1 count " + std::to_string(countL1));
      DRAW_STR("Level2 count " + std::to_string(countL2));
      DRAW_STR("Level3 count " + std::to_string(countL3));

      if (levelChange) {
        std::string str = "CostLevelChange " +
                          std::to_string(prevCostLevel);
        str.append(" to " + std::to_string(currCostLevel));
        DRAW_STR(str);
      }
    }

    if (mDrawCtrl.en_bit.db_scenario) {
      std:string scenario_name;
      if (drawIDData.mDbScenario.array()) {
        char meta_string[1024];
        void *ret = memcpy(meta_string,
                      reinterpret_cast<const char *>(
                        drawIDData.mDbScenario.array()),
                      sizeof(meta_string));
        scenario_name.assign(meta_string);
        MY_LOGW("screen scenario(%s)", scenario_name.c_str());
      } else {
        scenario_name = "error_no_scenario";
      }

      std::string delimiter = ",";
      std::string token;
      size_t pos = 0;

      pos = scenario_name.find(delimiter);
      while (pos != std::string::npos) {
        token = scenario_name.substr(0, pos);
        mDrawIDUtil->draw(token,
                          offset_x, offset_y += mlinePixel * maskH + 10,
                          reinterpret_cast<char*>(ptr->getBufVA(0)),
                          ptr->getImgSize().w, ptr->getImgSize().h,
                          ptr->getBufStridesInBytes(0),
                          ptr->getBufSizeInBytes(0), mlinePixel);
        scenario_name.erase(0, pos + delimiter.length());
        pos = scenario_name.find(delimiter);
      }
      mDrawIDUtil->draw(scenario_name,
                        offset_x, offset_y += mlinePixel * maskH + 10,
                        reinterpret_cast<char*>(ptr->getBufVA(0)),
                        ptr->getImgSize().w, ptr->getImgSize().h,
                        ptr->getBufStridesInBytes(0),
                        ptr->getBufSizeInBytes(0), mlinePixel);
    }
    if (mDrawCtrl.en_bit.tripod) {
      std::string tripodString = (drawIDData.mTripodMode == 0) ?
                                  "TRIPOD OFF" : "TRIPOD ON";
      mDrawIDUtil->draw(tripodString,
                        offset_x, offset_y += mlinePixel * maskH + 10,
                        reinterpret_cast<char*>(ptr->getBufVA(0)),
                        ptr->getImgSize().w, ptr->getImgSize().h,
                        ptr->getBufStridesInBytes(0),
                        ptr->getBufSizeInBytes(0), mlinePixel);

      std::string maxGyroMvString =
        "MV " + std::to_string(drawIDData.mMaxGyroMv);
      mDrawIDUtil->draw(maxGyroMvString,
                        offset_x, offset_y += mlinePixel * maskH + 10,
                        reinterpret_cast<char*>(ptr->getBufVA(0)),
                        ptr->getImgSize().w, ptr->getImgSize().h,
                        ptr->getBufStridesInBytes(0),
                        ptr->getBufSizeInBytes(0), mlinePixel);
    }

    if (drawTS) {
      mDrawIDUtil->draw((MUINT32)(ptr->getTimestamp() / 1000000), 5,
                        offset_x, offset_y += mlinePixel * maskH + 10,
                        reinterpret_cast<char*>(ptr->getBufVA(0)),
                        ptr->getImgSize().w, ptr->getImgSize().h,
                        ptr->getBufStridesInBytes(0),
                        ptr->getBufSizeInBytes(0));
    }

    if (mDrawCtrl.en_bit.pd_info) {
      DRAW_STR("PD " + std::to_string(drawIDData.mPDInfo));
    }

    if (mDrawCtrl.en_bit.hdr_mode) {
      DRAW_STR("HDRM " + std::to_string(drawIDData.mHDRHalMode));
    }
  } else {
    mDrawIDUtil->draw(drawIDData.mMWFrameNo,
                      reinterpret_cast<char*>(ptr->getBufVA(0)),
                      ptr->getImgSize().w, ptr->getImgSize().h,
                      ptr->getBufStridesInBytes(0),
                      ptr->getBufSizeInBytes(0));

    if (drawTS) {
      mDrawIDUtil->draw((MUINT32)(ptr->getTimestamp() / 1000000), 5, 100,
                        100, reinterpret_cast<char*>(ptr->getBufVA(0)),
                        ptr->getImgSize().w, ptr->getImgSize().h,
                        ptr->getBufStridesInBytes(0),
                        ptr->getBufSizeInBytes(0));
    }
  }
#undef DRAW_STR
}

void P2DrawIDMgr::setEnable(MBOOL value) {
  mIsEnable = value;
}

void P2DrawIDMgr::setName(std::string name) {
  mName = name;
}

MBOOL P2DrawIDMgr::isEnabled() const {
  return mIsEnable;
}

}  // namespace P2Util
}  // namespace Feature
}  // namespace NSCam

