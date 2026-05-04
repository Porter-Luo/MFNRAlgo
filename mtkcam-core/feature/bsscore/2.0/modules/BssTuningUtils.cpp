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
#include <mtkcam-core/feature/bsscore/2.0/modules/BssTuningUtils.h>

#define LOG_TAG "BssCore/TuningUtils"

#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <custom/debug_exif/dbg_exif_param.h>
#include <BasicModule/auto/isp/isp_db_Type.h>

#include <fstream>
#include <vector>
#include <memory>
#include <algorithm>
#include <string>
#include <MTKBss.h>

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_BSS);
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)

#define __DEBUG  // enable debug
#ifdef __DEBUG
#define FUNCTION_SCOPE                                                       \
  auto __scope_logger__ = [](char const* f) -> std::shared_ptr<const char> { \
    MY_LOGD("(%d)[%s] + ", ::gettid(), f);                                   \
    return std::shared_ptr<const char>(                                      \
        f, [](char const* p) { MY_LOGD("(%d)[%s] -", ::gettid(), p); });     \
  }(__FUNCTION__)
#else
#define FUNCTION_SCOPE
#endif  // __DEBUG

#define MY_DBG_COND(level) __builtin_expect(mDebugLevel >= level, false)
#define MY_LOGD3(...)       \
  do {                      \
    if (MY_DBG_COND(3))     \
      MY_LOGD(__VA_ARGS__); \
  } while (0)

#define BUFFER_USAGE                                                       \
  mcam::eBUFFER_USAGE_SW_READ_OFTEN | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN | \
      mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE

#define MFLLBSS_FILE_PATH_LEN_MAX 512
#define MFLLBSS_DUMP_PATH "/data/vendor/camera_dump/"
#define MFLLBSS_DUMP_FD_FILENAME "fd-data.log"
#define MFLLBSS_DUMP_BSS_PARAM_FILENAME "bss-param.bin"
#define MFLLBSS_DUMP_BSS_IN_FILENAME "bss-in.bin"
#define MFLLBSS_DUMP_BSS_OUT_FILENAME "bss-out.bin"


std::shared_ptr<BSScore::IBssTuningUtils>
    BSScore::IBssTuningUtils::createInstance(MINT32 SensorIndex,
                                              BSScore::BssMode bssMode) {
  return std::make_shared<BSScore::BssTuningUtils>(SensorIndex, bssMode);
}

BSScore::BssTuningUtils::BssTuningUtils(MINT32 SensorIndex,
                                        BSScore::BssMode bssMode) {
  mSensorIndex = SensorIndex;
  mbssMode = bssMode;
  mEnableBSSOrdering = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.bss.enable", 1);
  mDebugLevel =
      NSCam::Utils::Properties::property_get_int32("vendor.mfll.log_level", -1);
  mDebugLevel = std::max(NSCam::Utils::Properties::property_get_int32(
                             "vendor.debug.camera.bss.log", mDebugLevel),
                         mDebugLevel);
  mOdtUtils = NSCam::TuningUtils::IOdtUtils::getInstance(mSensorIndex);
}

MVOID BSScore::BssTuningUtils::dumpBssInputData2File(
    RequestPtr& firstRequest,
    IBSS_PARAM_STRUCT& bss_param,
    IBSS_INPUT_DATA_G& bss_input,
    IBSS_OUTPUT_DATA& bssOutData,
    std::shared_ptr<isp_bss_Param> dbParam,
    std::vector<RequestPtr>& doBssRequests,
    IBss* pIBss) {
  FUNCTION_SCOPE;

  NSCam::IMetadata* pHalMeta = firstRequest->pHalMeta;
  NSCam::IMetadata* pAppMeta = firstRequest->pAppMeta;

  // dump info
  MINT32 uniqueKey = 0;
  if (!NSCam::IMetadata::getEntry<MINT32>(pHalMeta, MTK_PIPELINE_UNIQUE_KEY,
                                          uniqueKey)) {
    MY_LOGW("get MTK_PIPELINE_UNIQUE_KEY failed, set to 0");
  }

  // lambda: dump binary
  auto dump2Binary = [this](MINT32 uniqueKey, const char* buf, size_t size,
                            std::string fn) -> bool {
    char filepath[MFLLBSS_FILE_PATH_LEN_MAX] = {0};
    int err = snprintf(filepath, sizeof(filepath) - 1,
             "%s/%09d-%04d-%04d-"
             "%s",
             MFLLBSS_DUMP_PATH, uniqueKey, 0, 0, fn.c_str());
    if (err < 0) {
      MY_LOGW("dump2Binary: snprintf fail");
      return false;
    }
    std::ofstream ofs(filepath, std::ofstream::binary);
    if (!ofs.is_open()) {
      MY_LOGW("dump2Binary: open file(%s) fail", filepath);
      return false;
    }
    ofs.write(buf, size);
    ofs.close();
    return true;
  };

  if (NSCam::Utils::Properties::
        property_get_int32("vendor.mfll.dump.raw", -1) == 1 ||
      NSCam::Utils::Properties::
        property_get_int32("vendor.mfll.dump.sim", -1) == 1) {
    dump2Binary(uniqueKey, (const char*)(&bss_param),
                sizeof(struct IBSS_PARAM_STRUCT),
                MFLLBSS_DUMP_BSS_PARAM_FILENAME);
    dump2Binary(uniqueKey, (const char*)(&bss_input),
                sizeof(struct IBSS_INPUT_DATA_G), MFLLBSS_DUMP_BSS_IN_FILENAME);
    dump2Binary(uniqueKey, (const char*)(&bssOutData),
                sizeof(struct IBSS_OUTPUT_DATA), MFLLBSS_DUMP_BSS_OUT_FILENAME);

    // dump FD info
    char filepath[MFLLBSS_FILE_PATH_LEN_MAX] = {0};
    int err = snprintf(filepath, sizeof(filepath) - 1,
             "%s/%09d-%04d-%04d-"
             "%s",
             MFLLBSS_DUMP_PATH, uniqueKey, 0, 0, MFLLBSS_DUMP_FD_FILENAME);
    if (err < 0) {
      MY_LOGW("%s: snprintf fail", __FUNCTION__);
      return;
    }

    // dump txt
    std::ofstream ofs(filepath, std::ofstream::out);
    if (!ofs.is_open()) {
      MY_LOGW("%s: open file(%s) fail", __FUNCTION__, filepath);
      return;
    }

#define MFLLBSS_WRITE_TO_FILE(pre, val) ofs << pre << " = " << val << std::endl
#define MFLLBSS_WRITE_ARRAY_TO_FILE(pre, array, size) \
  do {                                                \
    ofs << pre << " = ";                              \
    for (int i = 0; i < size; i++) {                  \
      if (i != size - 1)                              \
        ofs << array[i] << ",";                       \
      else                                            \
        ofs << array[i] << std::endl;                 \
    }                                                 \
    if (size == 0)                                    \
      ofs << std::endl;                               \
  } while (0)
#define MFLLBSS_WRITE_ARRAY_TO_FILE_CAST(pre, array, size)  \
  do {                                                      \
    ofs << pre << " = ";                                    \
    for (int i = 0; i < size; i++) {                        \
      if (i != size - 1)                                    \
        ofs << static_cast<int32_t>(array[i]) << ",";       \
      else                                                  \
        ofs << static_cast<int32_t>(array[i]) << std::endl; \
    }                                                       \
    if (size == 0)                                          \
      ofs << std::endl;                                     \
  } while (0)
#define MFLLBSS_WRITE_ARRAY_2D_TO_FILE(pre, array, M, N) \
  do {                                                   \
    ofs << pre << " = ";                                 \
    for (int i = 0; i < M; i++) {                        \
      ofs << "{";                                        \
      for (int j = 0; j < N; j++) {                      \
        ofs << array[i][j];                              \
        if (j != N - 1)                                  \
          ofs << ",";                                    \
      }                                                  \
      if (i != M - 1)                                    \
        ofs << "},";                                     \
      else                                               \
        ofs << "}" << std::endl;                         \
    }                                                    \
    if (M == 0)                                          \
      ofs << std::endl;                                  \
  } while (0)

    for (int f = 0; f < MAX_FRAME_NUM; f++) {
      MFLLBSS_WRITE_TO_FILE("FD frame ", f);
      IBssFaceMetadata* facedata = bss_input.Face[f];

      if (facedata == nullptr)
        continue;

      MFLLBSS_WRITE_TO_FILE("number_of_faces", facedata->number_of_faces);

      // MtkCameraFace
      MFLLBSS_WRITE_ARRAY_TO_FILE("faces->rect", facedata->faces->rect, 4);
      MFLLBSS_WRITE_TO_FILE("faces->score", facedata->faces->score);
      MFLLBSS_WRITE_TO_FILE("faces->id", facedata->faces->id);
      MFLLBSS_WRITE_ARRAY_TO_FILE("faces->left_eye", facedata->faces->left_eye,
                                  2);
      MFLLBSS_WRITE_ARRAY_TO_FILE("faces->right_eye",
                                  facedata->faces->right_eye, 2);
      MFLLBSS_WRITE_ARRAY_TO_FILE("faces->mouth", facedata->faces->mouth, 2);

      // MtkFaceInfo
      MFLLBSS_WRITE_TO_FILE("posInfo->rop_dir", facedata->posInfo->rop_dir);
      MFLLBSS_WRITE_TO_FILE("posInfo->rip_dir", facedata->posInfo->rip_dir);

      MFLLBSS_WRITE_ARRAY_TO_FILE("faces_type", facedata->faces_type, 15);
      MFLLBSS_WRITE_ARRAY_2D_TO_FILE("motion", facedata->motion, 15, 2);
      MFLLBSS_WRITE_TO_FILE("ImgWidth", facedata->ImgWidth);
      MFLLBSS_WRITE_TO_FILE("ImgHeight", facedata->ImgHeight);
      MFLLBSS_WRITE_ARRAY_TO_FILE("leyex0", facedata->leyex0, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("leyey0", facedata->leyey0, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("leyex1", facedata->leyex1, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("leyey1", facedata->leyey1, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("reyex0", facedata->reyex0, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("reyey0", facedata->reyey0, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("reyex1", facedata->reyex1, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("reyey1", facedata->reyey1, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("nosex", facedata->nosex, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("nosey", facedata->nosey, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("mouthx0", facedata->mouthx0, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("mouthy0", facedata->mouthy0, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("mouthx1", facedata->mouthx1, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("mouthy1", facedata->mouthy1, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("leyeux", facedata->leyeux, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("leyeuy", facedata->leyeuy, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("leyedx", facedata->leyedx, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("leyedy", facedata->leyedy, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("reyeux", facedata->reyeux, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("reyeuy", facedata->reyeuy, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("reyedx", facedata->reyedx, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("reyedy", facedata->reyedy, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("fa_cv", facedata->fa_cv, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("fld_rip", facedata->fld_rip, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("fld_rop", facedata->fld_rop, 15);
      MFLLBSS_WRITE_ARRAY_2D_TO_FILE("YUVsts", facedata->YUVsts, 15, 5);
      MFLLBSS_WRITE_ARRAY_TO_FILE_CAST("fld_GenderLabel",
                                       facedata->fld_GenderLabel, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("fld_GenderInfo", facedata->fld_GenderInfo,
                                  15);
      MFLLBSS_WRITE_TO_FILE("timestamp", facedata->timestamp);
      // MtkCNNFaceInfo
      MFLLBSS_WRITE_TO_FILE("CNNFaces.PortEnable",
                            facedata->CNNFaces.PortEnable);
      MFLLBSS_WRITE_TO_FILE("CNNFaces.IsTrueFace",
                            facedata->CNNFaces.IsTrueFace);
      MFLLBSS_WRITE_TO_FILE("CNNFaces.CnnResult0",
                            facedata->CNNFaces.CnnResult0);
      MFLLBSS_WRITE_TO_FILE("CNNFaces.CnnResult1",
                            facedata->CNNFaces.CnnResult1);
    }

#undef MFLLBSS_WRITE_TO_FILE
#undef MFLLBSS_WRITE_ARRAY_TO_FILE
#undef MFLLBSS_WRITE_ARRAY_TO_FILE_CAST
#undef MFLLBSS_WRITE_ARRAY_2D_TO_FILE

    ofs.close();
  }

  auto bssProvider = BSSCore::IBssProvider::createInstance();
  auto bssFlow = BSSCore::BssFlow_Normal;
  if (bssProvider != nullptr) {
    bssFlow = bssProvider->queryBssFlow(doBssRequests[0]->pAppMeta);
  } else {
    MY_LOGE("Creating bssProvider failed.");
  }

  setMainReqInfo(doBssRequests[0]->requestNo);

  // NDD2.0
  pHalMeta = doBssRequests[bssOutData.originalOrder[0]]->pHalMeta;
  NSCam::TuningUtils::NddData data;
  NSCam::TuningUtils::INdd* ins = NSCam::TuningUtils::INdd::getInstance();
  NSCam::TuningUtils::eCategory category;
  ins->query_ndd_info(*pHalMeta, category, data);
  data.stage = NSIspTuning::EStage_T::EStage_BSS;
  data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(mSensorIndex);
  int main_feature = data.feature;

  if (bssFlow == BSSCore::BssFlow_Isp_Hidl_Left ||
      bssFlow == BSSCore::BssFlow_Engine) {
    hackReqNoForNDD(data.requestNo);
  }

  eModule port = eModule::kBSS_PARAM;
  MY_LOGD3(
      "NDD2.0: BSS_PARAM port(%d) feature(%d) ts(%d) Req(%d) Frame(%d) "
      "stage(%d)",
      port, data.feature, data.timestamp, data.requestNo, data.frameNo,
      data.stage);
  NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
            reinterpret_cast<void*>(&bss_param), sizeof(IBSS_PARAM_STRUCT));

  // ========================================================================
  port = eModule::kBSS_DATAG;

  MY_LOGD3(
      "NDD2.0: BSS_DATAG data port(%d) feature(%d) ts(%d) Req(%d) "
      "Frame(%d) stage(%d)",
      port, data.feature, data.timestamp, data.requestNo, data.frameNo,
      data.stage);
  NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
            reinterpret_cast<void*>(&bss_input), sizeof(IBSS_INPUT_DATA_G));
  // ========================================================================
  port = eModule::kBSS_OUT;

  MY_LOGD3(
      "NDD2.0: BSS_OUT data port(%d) feature(%d) ts(%d) Req(%d) "
      "Frame(%d) stage(%d)",
      port, data.feature, data.timestamp, data.requestNo, data.frameNo,
      data.stage);
  NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
            reinterpret_cast<void*>(&bssOutData), sizeof(IBSS_OUTPUT_DATA));

  // ========================================================================
  port = eModule::kBSS_TUNING;
  MY_LOGD3(
      "NDD2.0: BSS_TUNING port(%d) feature(%d) ts(%d) Req(%d) Frame(%d) "
      "stage(%d)",
      port, data.feature, data.timestamp, data.requestNo, data.frameNo,
      data.stage);
  NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
            (void*)(dbParam.get()), sizeof(isp_bss_Param));

  // ========================================================================
  if (pIBss != nullptr) {
    port = eModule::kBSS_GM;
    IPASS_BSS_VerInfo verInfo;
    pIBss->BssFeatureCtrl(IBSS_FTCTRL_GET_VERSION, NULL, &verInfo);
    char ver[15] = {'.'};
    size_t offset = 0;
    memcpy(&ver[offset], verInfo.rMainVer, strlen(verInfo.rMainVer));
    offset += strlen(verInfo.rMainVer);
    ver[offset] = ',';
    offset++;
    memcpy(&ver[offset], verInfo.rSubVer, strlen(verInfo.rSubVer));
    offset += strlen(verInfo.rSubVer);
    ver[offset] = ',';
    offset++;
    memcpy(&ver[offset], verInfo.rPatchVer, strlen(verInfo.rPatchVer));
    offset += strlen(verInfo.rPatchVer);
    ver[offset] = '\0';

    MY_LOGD3(
        "NDD2.0: BSS_GM port(%d) feature(%d) ts(%d) Req(%d) Frame(%d) "
        "stage(%d), ver(%s), ver length(%zu)",
        port, data.feature, data.timestamp, data.requestNo, data.frameNo,
        data.stage, ver, strlen(ver));
    NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
              (void*)(&ver), strlen(ver));
  }
  // ========================================================================
  vector<uint32_t> bss_order;
  for (size_t i = 0; i < doBssRequests.size(); i++) {
    NSCam::IMetadata* pHalMeta = doBssRequests[i]->pHalMeta;
    ins->query_ndd_info(*pHalMeta, category, data);
    if (bssFlow == BSSCore::BssFlow_Isp_Hidl_Left ||
        bssFlow == BSSCore::BssFlow_Engine) {
      hackReqNoForNDD(data.requestNo);
      data.feature = main_feature;
    }

    pHalMeta = mEnableBSSOrdering
                    ? doBssRequests[bssOutData.originalOrder[i]]->pHalMeta
                    : doBssRequests[i]->pHalMeta;
    int32_t timestamp = 0, reqNo = 0, frameNo = 0;
    ins->query_uniquekey(*pHalMeta, timestamp, reqNo, frameNo);
    bss_order.push_back(frameNo);

    port = eModule::kBSS_IN;
    MY_LOGD3(
        "NDD2.0: BSS_IN img port(%d) feature(%d) ts(%d) Req(%d) "
        "Frame(%d) stage(%d) VA(%p)", port, data.feature, data.timestamp,
        data.requestNo, data.frameNo, data.stage,
        reinterpret_cast<void*>(doBssRequests[i]->pInBufRsz->getBufVA(0)));
    NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
              doBssRequests[i]->pInBufRsz);

    if (bss_input.Face[i] != nullptr) {
      port = eModule::kBSS_FD_INFO;
      MY_LOGD3(
          "NDD2.0: BSS_FD_INFO port(%d) feature(%d) ts(%d) Req(%d) "
          "Frame(%d) stage(%d)",
          port, data.feature, data.timestamp, data.requestNo, data.frameNo,
          data.stage);
      NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                reinterpret_cast<void*>(bss_input.Face[i]),
                sizeof(IBssFaceMetadata));
    } else {
      MY_LOGD3("bss_input.Face[%zu] is null, create dummy for dump", i);
      IBssFaceMetadata dummy_facedata;
      port = eModule::kBSS_FD_INFO;
      MY_LOGD3(
          "NDD2.0: BSS_FD_INFO port(%d) feature(%d) ts(%d) Req(%d) "
          "Frame(%d) stage(%d)",
          port, data.feature, data.timestamp, data.requestNo, data.frameNo,
          data.stage);
      NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                reinterpret_cast<void*>(&dummy_facedata),
                sizeof(IBssFaceMetadata));

      IBssFace dummy_faces[15];
      port = eModule::kBSS_FACES;
      MY_LOGD3(
          "NDD2.0: BSS_FACES data port(%d) feature(%d) ts(%d) Req(%d) "
          "Frame(%d) stage(%d)",
          port, data.feature, data.timestamp, data.requestNo, data.frameNo,
          data.stage);
      NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                reinterpret_cast<void*>(dummy_faces), sizeof(IBssFace) * 15);

      IBssFaceInfo dummy_posInfo[15];
      port = eModule::kBSS_POS;
      MY_LOGD3(
          "NDD2.0: BSS_POS data port(%d) feature(%d) ts(%d) Req(%d) "
          "Frame(%d) stage(%d)",
          port, data.feature, data.timestamp, data.requestNo, data.frameNo,
          data.stage);
      NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                reinterpret_cast<void*>(dummy_posInfo),
                sizeof(IBssFaceInfo) * 15);
      continue;
    }

    if (bss_input.Face[i]->faces != nullptr) {
      port = eModule::kBSS_FACES;
      MY_LOGD3(
          "NDD2.0: BSS_FACES data port(%d) feature(%d) ts(%d) Req(%d) "
          "Frame(%d) stage(%d)",
          port, data.feature, data.timestamp, data.requestNo, data.frameNo,
          data.stage);
      NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                reinterpret_cast<void*>(bss_input.Face[i]->faces),
                sizeof(IBssFace) * 15);
    } else {
      MY_LOGD3("bss_input.Face[i]->faces is null");
    }

    if (bss_input.Face[i]->posInfo != nullptr) {
      port = eModule::kBSS_POS;
      MY_LOGD3(
          "NDD2.0: BSS_POS data port(%d) feature(%d) ts(%d) Req(%d) "
          "Frame(%d) stage(%d)",
          port, data.feature, data.timestamp, data.requestNo, data.frameNo,
          data.stage);
      NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                reinterpret_cast<void*>(bss_input.Face[i]->posInfo),
                sizeof(IBssFaceInfo) * 15);
    } else {
      MY_LOGD3("bss_input.Face[i]->posInfo is null");
    }
  }
  if (data.feature == EFeature_Capture_mfnr ||
      data.feature == EFeature_Capture_mfnr_single_nr ||
      data.feature == EFeature_Capture_remosaic_mfnr ||
      data.feature == EFeature_Capture_remosaic_mfnr_single_nr)
    ins->force_frame_order(mSensorIndex, bss_order);
}

MVOID BSScore::BssTuningUtils::hackReqNoForNDD(int &requestNo) {
  // Hack NDD data because of multiple requests under ISP HIDL
  if (mMainRequestNo != -1) {
    MY_LOGD("Hack the sub requests data: "
        ", requestNo(%d -> %d)", requestNo, mMainRequestNo);
    requestNo = mMainRequestNo;
  } else {
    mMainRequestNo = requestNo;
    MY_LOGE("cannot get MainReqNo, set to:%d", mMainRequestNo);
  }
}

MBOOL BSScore::BssTuningUtils::loadBinaryFromOdt(void* buf,
                                          size_t size,
                                          EStage_T stage,
                                          eModule port,
                                          const char* port_name,
                                          int index) {
  NSCam::TuningUtils::mtk_tuning_cfg_info info;

  info = mOdtUtils->get_cfg_info(port, stage, index);
  if (info.error == NSCam::TuningUtils::kOK) {
    // read file with info.file_path
    MY_LOGD("Stage:%d Load %s size:%zu, from (%s)", stage, port_name, size,
            info.file_path.c_str());
    if (!readFromBinary(info.file_path.c_str(), reinterpret_cast<char*>(buf),
                        size)) {
      MY_LOGW("Stage:%d Fail to load %s from (%s)", stage, port_name,
              info.file_path.c_str());
      return MFALSE;
    }
  } else {
    MY_LOGE("Odtutils get %s info failed", port_name);
    return MFALSE;
  }
  return MTRUE;
}

MBOOL BSScore::BssTuningUtils::readFromBinary(const char* filepath,
                                       char* buf,
                                       size_t size) {
  std::ifstream ifs(filepath, std::ofstream::binary);
  if (!ifs.is_open()) {
    MY_LOGW("%s: open file(%s) fail", __FUNCTION__, filepath);
    return MFALSE;
  }
  // get length of file:
  ifs.seekg(0, ifs.end);
  int length = ifs.tellg();
  ifs.seekg(0, ifs.beg);

  if (length != size) {
    MY_LOGE("%s: (%s) file size(%d) != input Size(%zu)", __FUNCTION__, filepath,
            length, size);
    return MFALSE;
  }
  ifs.read(buf, size);
  ifs.close();
  return MTRUE;
}

MBOOL BSScore::BssTuningUtils::loadImageFromOdt(mcam::IImageBuffer* pOdtBuf,
                                         EStage_T stage,
                                         eModule port,
                                         int index) {
  MBOOL result = MFALSE;
  if (pOdtBuf == nullptr) {
    MY_LOGE("ODT buffer is null!!, skip ODT");
    return result;
  }
  NSCam::TuningUtils::mtk_tuning_cfg_info info;
  info = mOdtUtils->get_cfg_info(port, stage, index);
  if (info.error == NSCam::TuningUtils::kOK) {
    // Open file with info.file_path
    MY_LOGD("Stage:%d Load port %d from (%s)", stage, port,
            info.file_path.c_str());
    mcam::IImageBuffer* buf = pOdtBuf;
    buf->unlockBuf("BSS");
    if (!buf->loadFromFile(info.file_path.c_str())) {
      MY_LOGW("Stage:%d Fail to load port %d from (%s)", stage, port,
              info.file_path.c_str());
    } else {
      result = MTRUE;
    }
    buf->lockBuf("BSS", BUFFER_USAGE);
    buf->syncCache();
    return result;
  } else {
    MY_LOGW("Odt get info failed, stage:%d port:%d, index:%d", stage, port,
            index);
    return result;
  }
  return result;
}

MVOID BSScore::BssTuningUtils::setScenarioInfo(NSCam::IMetadata* pHalMeta,
                                        ExecResultInput& resultParam) {
  MINT32 magicNo = 0;
  if (!NSCam::IMetadata::getEntry<MINT32>(
          pHalMeta, MTK_P1NODE_PROCESSOR_MAGICNUM, magicNo)) {
    MY_LOGD("%s: cannot get MagicNo", __FUNCTION__);
  }

  NSCam::TuningUtils::scenariorecorder::UserStaticInfo& staticInfo =
      resultParam.staticInfo;
  staticInfo.sensorId = mSensorIndex;
  staticInfo.moduleId = NSCam::Utils::ULog::MOD_PHASED_OUT;
  resultParam.stageId = NSIspTuning::EStage_BSS;
  resultParam.magicNum = magicNo;
  resultParam.decisionType =
      NSCam::TuningUtils::scenariorecorder::DECISION_FEATURE;
  resultParam.writeToHeadline = false;
  resultParam.isCapture = true;
}

MVOID BSScore::BssTuningUtils::writeTuningLog(
                      const std::vector<RequestPtr> &doBssRequests,
                      const IBSS_OUTPUT_DATA &bssOutData,
                      int frameNumToSkip,
                      const std::vector<MINT32> &vNewOrdering,
                      NSCam::IMetadata* pHalMeta,
                      std::chrono::milliseconds duration) {
  ExecResultInput resultParam;
  setScenarioInfo(pHalMeta, resultParam);

  std::stringstream sstream;
  if (mbssMode == BSScore::BssMode_Restore) {
    sstream << "BSS Restore time: " << duration.count() << "ms, frame order: ";
  } else {
    sstream << "BSS execute time: " << duration.count() << "ms, frame order: ";
  }

  for (int i = 0; (i + frameNumToSkip) < doBssRequests.size(); i++) {
    sstream << "F" << doBssRequests[bssOutData.originalOrder[i]]->frameNo
            << " ";
  }
  if (frameNumToSkip > 0) {
    sstream << ",Skip Frame: ";

    for (int i = vNewOrdering.size() - frameNumToSkip;
          i < doBssRequests.size(); i++) {
      sstream << "F" << doBssRequests[bssOutData.originalOrder[i]]->frameNo
              << " ";
    }
  }
  MY_LOGI("%s", sstream.str().c_str());
  WRITE_EXECUTION_LOG_INTO_FILE(pHalMeta, resultParam, "%s",
                                sstream.str().c_str());

  if (mbssMode == BSScore::BssMode_Restore) {
    if (mEnableBSSOrdering == 0) {
      WRITE_EXECUTION_LOG_INTO_FILE(
          pHalMeta, resultParam,
          "RestoreBss DisEnable BSS order, golden frame:%d",
          doBssRequests[bssOutData.originalOrder[0]]->frameNo);
    }
    if (doBssRequests.size() - frameNumToSkip < 2) {
      WRITE_EXECUTION_LOG_INTO_FILE(
          pHalMeta, resultParam,
          "RestoreBss Drop to 1 after BSS!! go to Single Capture!!");
    }
  } else {
    if (mEnableBSSOrdering == 0) {
      WRITE_EXECUTION_LOG_INTO_FILE(
          pHalMeta, resultParam, "DisEnable BSS order, golden frame:%d",
          doBssRequests[bssOutData.originalOrder[0]]->frameNo);
    }
    if (doBssRequests.size() - frameNumToSkip < 2) {
      WRITE_EXECUTION_LOG_INTO_FILE(
          pHalMeta, resultParam,
          "Drop to 1 after BSS!! go to Single Capture!!");
    }
  }
}

MVOID BSScore::BssTuningUtils::generateNDDHintFromMetadata(
    NSCam::TuningUtils::FILE_DUMP_NAMING_HINT& hint,
    const NSCam::IMetadata* pMetadata) {
  // dump info
  MINT32 uniqueKey = 0;
  MINT32 frameNum = 0;
  MINT32 requestNo = 0;

  if (!NSCam::IMetadata::getEntry<MINT32>(
          pMetadata, MTK_FEATURE_MULTIFRAME_UNIQUE_KEY, uniqueKey)) {
    MY_LOGW("get MTK_FEATURE_MULTIFRAME_UNIQUE_KEY failed, set to 0");
  }
  if (!NSCam::IMetadata::getEntry<MINT32>(pMetadata, MTK_PIPELINE_FRAME_NUMBER,
                                          frameNum)) {
    MY_LOGW("get MTK_PIPELINE_FRAME_NUMBER failed, set to 0");
  }
  if (!NSCam::IMetadata::getEntry<MINT32>(
          pMetadata, MTK_PIPELINE_REQUEST_NUMBER, requestNo)) {
    MY_LOGW("get MTK_PIPELINE_REQUEST_NUMBER failed, set to 0");
  }
  if (NSCam::IMetadata::getEntry<MINT32>(
          pMetadata, MTK_PIPELINE_DUMP_UNIQUE_KEY, uniqueKey)) {
    MY_LOGD("get MTK_PIPELINE_DUMP_UNIQUE_KEY, update uniqueKey to %d",
            uniqueKey);
    if (NSCam::IMetadata::getEntry<MINT32>(
            pMetadata, MTK_PIPELINE_DUMP_FRAME_NUMBER, frameNum)) {
      MY_LOGD("get MTK_PIPELINE_DUMP_FRAME_NUMBER, update frameNum to %d",
              frameNum);
    }
    if (NSCam::IMetadata::getEntry<MINT32>(
            pMetadata, MTK_PIPELINE_DUMP_REQUEST_NUMBER, requestNo)) {
      MY_LOGD("get MTK_PIPELINE_DUMP_REQUEST_NUMBER, update requestNo to %d",
              requestNo);
    }
  }

  hint.UniqueKey = uniqueKey;
  hint.RequestNo = requestNo;
  hint.FrameNo = frameNum;
}

MBOOL BSScore::BssTuningUtils::queryIsOdt() {
  return  (mOdtUtils && mOdtUtils->is_enable());
}
