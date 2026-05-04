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
#include <mtkcam-core/feature/bsscore/1.6/include/IBssTuningUtils.h>
#include <mtkcam-core/feature/bsscore/1.6/modules/BssFdHelper.h>

#define LOG_TAG "BssCore/FdHelper"

#include <custom/debug_exif/dbg_exif_param.h>
#include <mtkcam-interfaces/utils/TuningUtils/CommonRule.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileReadRule.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/std/Misc.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <fstream>
#include <algorithm>
#include <memory>
#include <vector>

#define MFLLBSS_FILE_PATH_LEN_MAX 512
#define FD_TOLERENCE 600000000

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

#define CHECK_OBJECT(x)              \
  do {                               \
    if (x == nullptr) {              \
      MY_LOGE("Null %s Object", #x); \
      return;                        \
    }                                \
  } while (0)

#ifdef MY_LIKELY
#undef MY_LIKELY
#endif
#define MY_LIKELY(x) __builtin_expect(!!(x), 1)

#define __TRANS_FD_TO_NOR(value, max) \
  (((value * 2000) + (max / 2)) / max - 1000)
#define FUNC_TRANS_FD_TO_NOR(value, max) (value = __TRANS_FD_TO_NOR(value, max))

template <typename T>
inline MBOOL tryGetMetadata(const NSCam::IMetadata* pMetadata,
                            MUINT32 const tag,
                            T& rVal) {
  if (pMetadata == NULL) {
    MY_LOGW("pMetadata == NULL");
    return MFALSE;
  }
  //
  NSCam::IMetadata::IEntry entry = pMetadata->entryFor(tag);
  if (!entry.isEmpty()) {
    rVal = entry.itemAt(0, NSCam::Type2Type<T>());
    return MTRUE;
  }
  return MFALSE;
}

std::shared_ptr<BSScore::IBssFdHelper> BSScore::IBssFdHelper::createInstance(
    MINT32 SensorIndex) {
  return std::make_shared<BSScore::BssFdHelper>(SensorIndex);
}

BSScore::BssFdHelper::BssFdHelper(MINT32 SensorIndex) : mDebugLevel(0) {
  mDebugLevel =
      NSCam::Utils::Properties::property_get_int32("vendor.mfll.log_level", -1);
  mDebugLevel = std::max(NSCam::Utils::Properties::property_get_int32(
                             "vendor.debug.camera.bss.log", mDebugLevel),
                         mDebugLevel);
  mDebugLoadIn = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.dumpin.en", -1);
  MY_LOGD("mDebugLoadIn=%d", mDebugLoadIn);

  mSensorIndex = SensorIndex;
  mOdtUtils = NSCam::TuningUtils::IOdtUtils::getInstance(mSensorIndex);
}

MVOID BSScore::BssFdHelper::prepareFdDataForExecute(
    const std::vector<RequestPtr>& rvRequests,
    IBSS_INPUT_DATA_G& bss_input,
    vector<MTKBSSFDInfo>& bss_fddata,
    BSS_DATATYPE* pBssData) {
  FUNCTION_SCOPE;

  MINT32 idx = 0;
  std::vector<int64_t> timestamps(rvRequests.size(), 0);
  NSCam::MSize imgSize;

  MY_LOGD("appendBSSInput for (%zu) frames", rvRequests.size());
  for (size_t idx = 0; idx < rvRequests.size(); idx++) {
    const RequestPtr& request = rvRequests[idx];

    MY_LOGD("idx(%zu) reqNo(%d) frameNo(%d)", idx, request->requestNo,
            request->frameNo);

    NSCam::IMetadata* pHalMeta = request->pHalMeta;
    NSCam::IMetadata* pAppMeta = request->pAppMeta;

    {
      struct T {
        int64_t val;
        MBOOL result;
        T() : val(-1), result(MFALSE) {}
      } timestamp;

      struct R {
        NSCam::MRect val;
        MBOOL result;
        R() : val(0, 0), result(MFALSE) {}
      } p1ScalarRgn;

#if MTK_CAM_DISPAY_FRAME_CONTROL_ON
      timestamp.result = NSCam::IMetadata::getEntry<int64_t>(
          pHalMeta, MTK_P1NODE_FRAME_START_TIMESTAMP, timestamp.val);
#else
      timestamp.result = NSCam::IMetadata::getEntry<int64_t>(
          pAppMeta, MTK_SENSOR_TIMESTAMP, timestamp.val);
#endif

      MY_LOGD3("%s: Get timestamp -> %d, timestamp->: %" PRIi64, __FUNCTION__,
               timestamp.result, timestamp.val);

      timestamps[idx] = timestamp.val;

      p1ScalarRgn.result = NSCam::IMetadata::getEntry<NSCam::MRect>(
          pHalMeta, MTK_P1NODE_SCALAR_CROP_REGION, p1ScalarRgn.val);

      MY_LOGD3("%s: Get p1ScalarRgn -> %d, p1ScalarRgn->: (%d, %d)",
               __FUNCTION__, p1ScalarRgn.result, p1ScalarRgn.val.s.w,
               p1ScalarRgn.val.s.h);

      imgSize = p1ScalarRgn.val.s;
    }

    auto pInBufRsz = request->pInBufRsz;

    if (pInBufRsz != NULL) {
      bss_input.apbyBssInImg[idx] =
          reinterpret_cast<MUINT8*>(pInBufRsz->getBufVA(0));
    } else {
      CHECK_OBJECT(pInBufRsz);
    }

    MY_LOGD("gmv(%d,%d) pBuf(%p) ts(%lld)", bss_input.gmv[idx].x,
            bss_input.gmv[idx].y, bss_input.apbyBssInImg[idx], timestamps[idx]);
  }

  /* set fd info */
  auto bssTuningUtils = BSScore::IBssTuningUtils::createInstance(mSensorIndex);
  {
    auto bssProvider = BSSCore::IBssProvider::createInstance();
    auto bssFlow = BSSCore::BssFlow_Normal;
    if (bssProvider != nullptr) {
      bssFlow = bssProvider->queryBssFlow(rvRequests[0]->pAppMeta);
    } else {
      MY_LOGE("Creating bssProvider failed.");
    }

    // 1.1 create IFDContainer instance
    // 1.2 reload face data for on-device tuning
    if (mDebugLoadIn == 2 && !timestamps.empty()) {
      NSCam::IFDContainer::eFDContainer_Opt fdOPT =
          NSCam::IFDContainer::eFDContainer_Opt_Write;
      MY_LOGD("Face data load in: fdOPT:0x%d", fdOPT);
      auto fdWriter = NSCam::IFDContainer::createInstance(LOG_TAG, fdOPT);

      // read in each faceinfo and write to FD container
      for (size_t idx = 0; idx < timestamps.size(); idx++) {
        MY_LOGD("Load face(%zu)", idx);

        FD_DATATYPE loadIn;
        // reload from file
        {
          NSCam::TuningUtils::FileReadRule rule;
          char filepath[MFLLBSS_FILE_PATH_LEN_MAX] = {0};

          // load
          rule.getFile_FD_DATA(idx, "EIspProfile_MFNR_Before_Blend", filepath,
                               sizeof(filepath) - 1, "BssCore");

          MY_LOGD("Load face info file path: %s", filepath);
          if (!bssTuningUtils->readFromBinary(filepath,
                                              reinterpret_cast<char*>(&loadIn),
                                              sizeof(FD_DATATYPE))) {
            MY_LOGE("Load face(%zu) fail", idx);
            continue;
          }

          // validate
          if (loadIn.sensorId < 0) {
            MY_LOGD("Load face(%zu) is invalid, original face info is null",
                    idx);
            continue;
          }
          // pre-processing
          loadIn.facedata.timestamp = timestamps[idx];
          loadIn.facedata.gmData = nullptr;  // don't use it
        }
        FD_DATATYPE* fdData = fdWriter->editLock(timestamps[idx]);
        if (fdData != NULL) {
          memcpy(fdData, &loadIn, sizeof(FD_DATATYPE));

          fdWriter->editUnlock(fdData);
        } else {
          MY_LOGE("%s: get container FD buffer null", __FUNCTION__);
        }
      }
    }

    // 1.3 reload face data with ODT
    if (mOdtUtils && mOdtUtils->is_enable() && !timestamps.empty()) {
      NSCam::IFDContainer::eFDContainer_Opt fdOPT =
          NSCam::IFDContainer::eFDContainer_Opt_Write;
      MY_LOGD("Face data load in: fdOPT:0x%d", fdOPT);
      auto fdWriter = NSCam::IFDContainer::createInstance(LOG_TAG, fdOPT);

      // read in each faceinfo and write to FD container
      for (size_t idx = 0; idx < timestamps.size(); idx++) {
        MY_LOGD("Load face(%zu)", idx);

        FD_DATATYPE loadIn;
        /* ODT BSS_FD_MAIN */
        {
          if (bssTuningUtils->loadBinaryFromOdt(
                  reinterpret_cast<void*>(&loadIn), sizeof(FD_DATATYPE),
                  EStage_T::EStage_BSS, eModule::kBSS_FD_MAIN, "BSS_FD_MAIN",
                  idx)) {
            // validate
            if (loadIn.sensorId < 0) {
              MY_LOGD("Load face(%zu) is invalid, original face info is null",
                      idx);
              continue;
            }
            // pre-processing
            loadIn.facedata.timestamp = timestamps[idx];
            loadIn.facedata.gmData = nullptr;  // don't use it
          }
        }
        FD_DATATYPE* fdData = fdWriter->editLock(timestamps[idx]);
        if (fdData != NULL) {
          memcpy(fdData, &loadIn, sizeof(FD_DATATYPE));

          fdWriter->editUnlock(fdData);
        } else {
          MY_LOGE("%s: get container FD buffer null", __FUNCTION__);
        }
      }
    }

    // read FD data from FDContainer
    NSCam::IFDContainer::eFDContainer_Opt fdOPT =
        NSCam::IFDContainer::eFDContainer_Opt_Read;
    MY_LOGD("fdOPT:0x%d", fdOPT);

    // 2.1 query fd info by timestamps, fdData must be return after use
    auto fdReader = NSCam::IFDContainer::createInstance(LOG_TAG, fdOPT);
    vector<FD_DATATYPE> fdData_clone;
    fdData_clone.resize(timestamps.size());
    vector<FD_DATATYPE*> fdData;
    fdData.resize(timestamps.size());

    for (size_t i = 0; i < fdData.size(); i++) {
      auto data =
          fdReader->queryLock(timestamps[i] - FD_TOLERENCE, timestamps[i]);
      MY_LOGD3("query timestamp:%" PRId64 " to %" PRId64 "",
               timestamps[i] - FD_TOLERENCE, timestamps[i]);
      if (!data.empty()) {
        for (int k = 0; k < data.size(); k++)
          MY_LOGD3("timestamp[%d]:%" PRId64 "", k, data[k]->facedata.timestamp);

        fdData_clone[i] = *data.back();
        fdData[i] = &fdData_clone[i];
      }
      if (NSCam::Utils::Properties::property_get_int32(
              "vendor.mfll.bss_fd_dump", -1) == 1)
        fdReader->dumpInfo();
      fdReader->queryUnlock(data);
    }

    // 2.2 dump face data for on-device tuning
    {
      if (MY_LIKELY(fdData.size() == rvRequests.size())) {
        // lambda: dump binary
        auto dump2Binary = [this](const char* filepath, const char* buf,
                                  size_t size) -> bool {
          std::ofstream ofs(filepath, std::ofstream::binary);
          if (!ofs.is_open()) {
            MY_LOGW("dump2Binary: open file(%s) fail", filepath);
            return false;
          }
          ofs.write(buf, size);
          ofs.close();
          return true;
        };

        // dump fd binary for each frame
        for (size_t idx = 0; idx < rvRequests.size(); idx++) {
          const RequestPtr& request = rvRequests[idx];
          NSCam::IMetadata* pHalMeta = request->pHalMeta;

          if (pHalMeta == nullptr) {
            MY_LOGE("HalMeta is not found");
            continue;
          }

          if (NSCam::Utils::Properties::property_get_int32(
                  "vendor.mfll.dump.raw", -1) == 1 ||
              NSCam::Utils::Properties::property_get_int32(
                  "vendor.mfll.dump.sim", -1) == 1) {
            // hint for NDD
            NSCam::TuningUtils::FILE_DUMP_NAMING_HINT hint;
            memset(&hint, 0, sizeof(NSCam::TuningUtils::FILE_DUMP_NAMING_HINT));
            bssTuningUtils->generateNDDHintFromMetadata(hint, pHalMeta);
            hint.IspProfile = EIspProfile_MFNR_Before_Blend;
            extract_by_SensorOpenId(&hint, mSensorIndex);

            // filename for NDD
            char filepath[MFLLBSS_FILE_PATH_LEN_MAX] = {0};
            genFileName_FD_data(filepath, sizeof(filepath), &hint, LOG_TAG);
            MY_LOGD("Face data dump(%zu) to %s", idx, filepath);

            // dump fd if fdinfo exist or dump dummy one
            FD_DATATYPE dummyFd;
            if (fdData[idx])
              dump2Binary(filepath, (const char*)(fdData[idx]),
                          sizeof(FD_DATATYPE));
            else
              dump2Binary(filepath, (const char*)(&dummyFd),
                          sizeof(FD_DATATYPE));
          }

          if (idx == 0)
            bssTuningUtils->setMainReqInfo(request->requestNo);

          NSCam::TuningUtils::NddData data;
          NSCam::TuningUtils::INdd* ins =
              NSCam::TuningUtils::INdd::getInstance();
          NSCam::TuningUtils::eCategory category;
          ins->query_ndd_info(*pHalMeta, category, data);
          data.stage = NSIspTuning::EStage_T::EStage_BSS;
          data.sensorId =
              static_cast<NSCam::TuningUtils::eSensorId>(mSensorIndex);

          eModule port = eModule::kBSS_FD_MAIN;
          FD_DATATYPE dummyFd;

          if (bssFlow == BSSCore::BssFlow_Isp_Hidl_Left ||
              bssFlow == BSSCore::BssFlow_Engine) {
            bssTuningUtils->hackReqNoForNDD(data.requestNo);
          }

          MY_LOGD3(
              "NDD2.0: BSS_FD_MAIN port(%d) feature(%d) ts(%d) Req(%d) "
              "Frame(%d) stage(%d)",
              port, data.feature, data.timestamp, data.requestNo, data.frameNo,
              data.stage);
          NDD_DUMP(
              NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
              reinterpret_cast<void*>(fdData[idx] ? fdData[idx] : &dummyFd),
              sizeof(FD_DATATYPE));
        }
      } else {
        MY_LOGE(
            "%s: query fdData size is not sync. input_ts(%zu), query(%zu), "
            "expect(%zu)",
            __FUNCTION__, timestamps.size(), fdData.size(), rvRequests.size());
      }
    }

    // 3. fill fd info to MTKBssFDInfo
    {
      if (MY_LIKELY(fdData.size() == rvRequests.size())) {
        bss_fddata.resize(fdData.size());
        for (size_t idx = 0; idx < fdData.size(); idx++) {
          if (fdData[idx] != nullptr && imgSize.w > 0 && imgSize.h > 0) {
            bss_fddata[idx].parser(*fdData[idx]);
            bss_input.Face[idx] = &bss_fddata[idx].facedata;
            MY_LOGD("bss_input.Face[%zu].number_of_faces: %d", idx,
                    bss_input.Face[idx]->number_of_faces);
            MY_LOGD("face rect (%d, %d) (%d, %d)",
                    bss_input.Face[idx]->faces->rect[0],
                    bss_input.Face[idx]->faces->rect[1],
                    bss_input.Face[idx]->faces->rect[2],
                    bss_input.Face[idx]->faces->rect[3]);
            FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->faces->rect[0],
                                 imgSize.w);
            FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->faces->rect[1],
                                 imgSize.h);
            FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->faces->rect[2],
                                 imgSize.w);
            FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->faces->rect[3],
                                 imgSize.h);
            for (int i = 0; i < bss_input.Face[idx]->number_of_faces && i < 15;
                 i++) {
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->leyex0[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->leyey0[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->leyex1[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->leyey1[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->reyex0[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->reyey0[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->reyex1[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->reyey1[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->nosex[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->nosey[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->mouthx0[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->mouthy0[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->mouthx1[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->mouthy1[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->leyeux[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->leyeuy[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->leyedx[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->leyedy[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->reyeux[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->reyeuy[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->reyedx[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->reyedy[i], imgSize.h);
            }
          } else {
            bss_input.Face[idx] = nullptr;
            MY_LOGD("fdData query from FDcontainer is null");
          }
        }
      } else {
        MY_LOGE(
            "%s: query fdData size is not sync. input_ts(%zu), query(%zu), "
            "expect(%zu)",
            __FUNCTION__, timestamps.size(), fdData.size(), rvRequests.size());
      }
    }

    // push FD_DATATYPE to BssContainer
    // 4.1 push FD_DATATYPE to bss container
    {
      MY_LOGD("Write FD_DATATYPE to BssContainerInfo");
      if (pBssData != nullptr) {
        for (size_t idx = 0; idx < fdData.size() && idx < MAX_FRAME_NUM;
             idx++) {
          // bssData->fdData[idx] = *fdData[idx];
          if (fdData[idx] != nullptr) {
            pBssData->fdData.push_back(*fdData[idx]);
          } else {
            FD_DATATYPE dummyFd;
            pBssData->fdData.push_back(dummyFd);
          }
        }
      }
    }
  }
}

MVOID BSScore::BssFdHelper::reloadFdDataForRestore(
    const std::vector<RequestPtr>& doBssRequests,
    IBSS_INPUT_DATA_G& bssInData,
    const BSS_DATATYPE* bssData) {
  vector<int64_t> timestamps(doBssRequests.size(), 0);
  NSCam::MSize imgSize;
  vector<MTKBSSFDInfo> bssFdData;

  struct T {
    int64_t val;
    MBOOL result;
    T() : val(-1), result(MFALSE) {}
  } timestamp;

  struct R {
    NSCam::MRect val;
    MBOOL result;
    R() : val(0, 0), result(MFALSE) {}
  } p1ScalarRgn;

  for (size_t idx = 0; idx < doBssRequests.size(); idx++) {
    NSCam::IMetadata* pAppMeta = doBssRequests[idx]->pAppMeta;
    NSCam::IMetadata* pHalMeta = doBssRequests[idx]->pHalMeta;

#if MTK_CAM_DISPAY_FRAME_CONTROL_ON
    timestamp.result = NSCam::IMetadata::getEntry<int64_t>(
        pHalMeta, MTK_P1NODE_FRAME_START_TIMESTAMP, timestamp.val);
#else
    timestamp.result = NSCam::IMetadata::getEntry<int64_t>(
        pAppMeta, MTK_SENSOR_TIMESTAMP, timestamp.val);
#endif

    MY_LOGD3("%s:=========================", __FUNCTION__);
    MY_LOGD3("%s: Get timestamp -> %d, timestamp->: %" PRIi64, __FUNCTION__,
             timestamp.result, timestamp.val);
    MY_LOGD3("%s:=========================", __FUNCTION__);

    timestamps[idx] = timestamp.val;

    p1ScalarRgn.result = NSCam::IMetadata::getEntry<NSCam::MRect>(
        pHalMeta, MTK_P1NODE_SCALAR_CROP_REGION, p1ScalarRgn.val);

    MY_LOGD3("%s:=========================", __FUNCTION__);
    MY_LOGD3("%s: Get p1ScalarRgn -> %d, p1ScalarRgn->: (%d, %d)", __FUNCTION__,
             p1ScalarRgn.result, p1ScalarRgn.val.s.w, p1ScalarRgn.val.s.h);
    MY_LOGD3("%s:=========================", __FUNCTION__);

    imgSize = p1ScalarRgn.val.s;
  }

  NSCam::IFDContainer::eFDContainer_Opt fdOPT =
      NSCam::IFDContainer::eFDContainer_Opt_Read;
  MY_LOGD("fdOPT:0x%d", fdOPT);

  // 2.1 query fd info by timestamps, fdData must be return after use
  auto fdReader = NSCam::IFDContainer::createInstance(LOG_TAG, fdOPT);
  vector<FD_DATATYPE> fdData_clone;
  fdData_clone.resize(timestamps.size());
  vector<FD_DATATYPE*> fdData;
  fdData.resize(timestamps.size());

  for (size_t i = 0; i < fdData.size(); i++) {
    auto data =
        fdReader->queryLock(timestamps[i] - FD_TOLERENCE, timestamps[i]);
    MY_LOGD3("query timestamp:%" PRId64 " to %" PRId64 "",
             timestamps[i] - FD_TOLERENCE, timestamps[i]);
    if (!data.empty()) {
      for (int k = 0; k < data.size(); k++)
        MY_LOGD3("timestamp[%d]:%" PRId64 "", k, data[k]->facedata.timestamp);

      fdData_clone[i] = *data.back();
      fdData[i] = &fdData_clone[i];
    }
    if (NSCam::Utils::Properties::property_get_int32("vendor.mfll.bss_fd_dump",
                                                     -1) == 1)
      fdReader->dumpInfo();
    fdReader->queryUnlock(data);
  }

  // 3. fill fd info to bss fd info
  {
    if (MY_LIKELY(fdData.size() == doBssRequests.size())) {
      bssFdData.resize(fdData.size());
      for (size_t idx = 0; idx < fdData.size(); idx++) {
        if (fdData[idx] != nullptr && imgSize.w > 0 && imgSize.h > 0) {
          bssFdData[idx].parser(*fdData[idx]);
          bssInData.Face[idx] = &bssFdData[idx].facedata;
          MY_LOGD("bssInData.Face[idx].number_of_faces: %d",
                  bssInData.Face[idx]->number_of_faces);
          MY_LOGD("face rect (%d, %d) (%d, %d)",
                  bssInData.Face[idx]->faces->rect[0],
                  bssInData.Face[idx]->faces->rect[1],
                  bssInData.Face[idx]->faces->rect[2],
                  bssInData.Face[idx]->faces->rect[3]);
          FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->faces->rect[0], imgSize.w);
          FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->faces->rect[1], imgSize.h);
          FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->faces->rect[2], imgSize.w);
          FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->faces->rect[3], imgSize.h);
          for (int i = 0; i < bssInData.Face[idx]->number_of_faces && i < 15;
               i++) {
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->leyex0[i], imgSize.w);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->leyey0[i], imgSize.h);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->leyex1[i], imgSize.w);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->leyey1[i], imgSize.h);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->reyex0[i], imgSize.w);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->reyey0[i], imgSize.h);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->reyex1[i], imgSize.w);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->reyey1[i], imgSize.h);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->nosex[i], imgSize.w);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->nosey[i], imgSize.h);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->mouthx0[i], imgSize.w);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->mouthy0[i], imgSize.h);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->mouthx1[i], imgSize.w);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->mouthy1[i], imgSize.h);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->leyeux[i], imgSize.w);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->leyeuy[i], imgSize.h);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->leyedx[i], imgSize.w);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->leyedy[i], imgSize.h);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->reyeux[i], imgSize.w);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->reyeuy[i], imgSize.h);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->reyedx[i], imgSize.w);
            FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->reyedy[i], imgSize.h);
          }
        } else {
          bssInData.Face[idx] = nullptr;
          MY_LOGD("%s: fdData query from FDcontainer is null", __FUNCTION__);
        }
      }
    } else {
      MY_LOGE(
          "%s: query fdData size is not sync. input_ts(%zu), query(%zu), "
          "expect(%zu)",
          __FUNCTION__, timestamps.size(), fdData.size(), doBssRequests.size());
    }
  }
}
