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
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "StereoTuningProviderKernel"

#include "internal/kernel/stereo_tuning_provider_kernel.h"

#include <camera_custom_stereo.h>  // For DEFAULT_STEREO_TUNING

#include <string.h>
#include <fstream>
#include <memory>
#include <string>
#include <utility>

#if (1 == HAS_STEREO_TUNING)
#include "internal/hw_dpe_tuning.h"
#include "internal/hw_fe_tuning.h"
#include "internal/hw_fm_tuning.h"
#include "internal/hw_bokeh_tuning.h"
#include "internal/sw_n3d_tuning.h"
#include "internal/sw_gf_tuning.h"
#include "internal/sw_ps_tuning.h"
#include "internal/sw_video_aidepth_tuning.h"
#endif  // (1==HAS_STEREO_TUNING)

#include "mtkcam-interfaces/utils/LogicalCam/ILogicalCamInfoProvider.h"
#include "mtkcam-interfaces/utils/json/MtkcamJSONConvertor.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "internal/kernel/stereo_setting_provider_kernel.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

#define TUNING_HEADER_SDCARD_PATH "/sdcard/camera_custom_stereo_tuning.h"
#define TUNING_HEADER_VENDOR_PATH \
  "/data/vendor/camera_dump/camera_custom_stereo_tuning.h"

#if defined(__func__)
#undef __func__
#endif
#define __func__ __FUNCTION__

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __func__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __func__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%s] WRN(%5d):" fmt, __func__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __func__, __FILE__, __LINE__, ##arg)

#define MY_LOGD_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGD(arg);                \
  }
#define MY_LOGI_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGI(arg);                \
  }
#define MY_LOGW_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGW(arg);                \
  }
#define MY_LOGE_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGE(arg);                \
  }

StereoTuningProviderKernel* StereoTuningProviderKernel::getInstance() {
  static StereoTuningProviderKernel kernel;
  return &kernel;
}

StereoTuningProviderKernel::StereoTuningProviderKernel()
    : __IS_TUNING_ENABLED(StereoHAL::GETPROP(PROPERTY_ENABLE_TUNING, 0)),
      __IS_EXPORT_ENABLED(StereoHAL::GETPROP(PROPERTY_EXPORT_TUNING, 0)),
      __logger(NSCam::Utils::ULog::MOD_MULTICAM_PROVIDER,
               LOG_TAG,
               PERPERTY_TUNING_PROVIDER_LOG) {
  __logger.setSingleLineMode(0);

  __init();

  MY_LOGI("ctor, this:%p", this);
}

StereoTuningProviderKernel::~StereoTuningProviderKernel() {
  __tuningHolderMap.clear();
  MY_LOGI("dtor this:%p", this);
}

void StereoTuningProviderKernel::logSettings() {
  for (auto const& element : __tuningHolderMap) {
    if (element.second) {
      element.second->log(__logger);
    }
  }
}

bool StereoTuningProviderKernel::getTuningParams(
    StereoHAL::ENUM_STEREO_TUNING tuningID,
    StereoHAL::TuningQuery_T& param) {
  const auto holder = __tuningHolderMap[tuningID];
  if (NULL == holder) {
    MY_LOGE("Cannot get holder of %s",
            StereoHAL::STEREO_TUNING_NAME[(MUINT32)tuningID]);
    return false;
  }

  return holder->retrieveTuningParams(param);
}

void StereoTuningProviderKernel::__init() {
#if (1 == HAS_STEREO_TUNING)
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_MULTICAM_PROVIDER, LOG_TAG,
                          "init");

  //  Init __tuningHolderMap
  //  We'll Parse and save json in parsed order for saving to files
  //  However, parsing in order will be 2~3 times slower, we only do it when
  //  customization is enabled
  _JSON_TYPE loadedJson;
  int status = 0;
  {
    AutoProfileUtil profile(NSCam::Utils::ULog::MOD_MULTICAM_PROVIDER, LOG_TAG,
                            "Parse logical cam tuning");
    auto pConvertor = MtkcamJSONConvertor::createInstance();
    status = pConvertor->getJSONData(E_STEREO_TUNING, loadedJson);
    if (!status) {
      MY_LOGE("Load stereo tuning failed");
      return;
    }
  }

  if ((__IS_TUNING_ENABLED || __IS_EXPORT_ENABLED) &&
      status & E_MTKCAM_JSON_PARSE_FROM_DEFAULT) {
    __saveTuningToFile(loadedJson);
  }

  // Use whole file as tuning param
  _JSON_TYPE tuningJson;
  {
    tuningJson = std::move(loadedJson);
    MY_LOGI("Init tuning parameters with whole document");
  }

  //  Create std::map
  {
    AutoProfileUtil profile(NSCam::Utils::ULog::MOD_MULTICAM_PROVIDER, LOG_TAG,
                            "Init HW/SW Tunings");

    // Legacy Hw Tuning
    __tuningHolderMap[StereoHAL::E_TUNING_HW_DPE] =
      std::make_shared<HW_DPETuning>(tuningJson);
    __tuningHolderMap[StereoHAL::E_TUNING_HW_FE] =
      std::make_shared<HW_FETuning>(tuningJson);
    __tuningHolderMap[StereoHAL::E_TUNING_HW_FM] =
      std::make_shared<HW_FMTuning>(tuningJson);
    __tuningHolderMap[StereoHAL::E_TUNING_HW_BOKEH] =
      std::make_shared<HW_BOKEHTuning>(tuningJson);

    // SW Tuning
    __tuningHolderMap[StereoHAL::E_TUNING_SW_N3D] =
      std::make_shared<SW_N3DTuning>(tuningJson);
    __tuningHolderMap[StereoHAL::E_TUNING_SW_GF] =
      std::make_shared<SW_GFTuning>(tuningJson);
    __tuningHolderMap[StereoHAL::E_TUNING_SW_PS] =
      std::make_shared<SW_PSTuning>(tuningJson);
    __tuningHolderMap[StereoHAL::E_TUNING_SW_VIDEO_AIDEPTH] =
      std::make_shared<SW_VIDEO_AIDEPTHTuning>(tuningJson);
  }
#endif  // #if (1==HAS_STEREO_TUNING)
  MY_LOGI("this:%p", this);
}

void StereoTuningProviderKernel::__saveTuningToFile(
    const _JSON_TYPE& loadedJson) {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_MULTICAM_PROVIDER, LOG_TAG,
                          "saveTuningToFile");

  //  Save to json
  std::string s = loadedJson.dump(4);

  //  Only save to JSON when it does not exist
  if (__IS_TUNING_ENABLED) {
    struct stat st;
    bool isSdcardFileExist = (stat(STEREO_TUNING_FILE_SDCARD_PATH, &st) == 0);
    bool isVendorFileExist = (stat(STEREO_TUNING_FILE_VENDOR_PATH, &st) == 0);
    if (!isSdcardFileExist && !isVendorFileExist) {
      FILE* fp = fopen(STEREO_TUNING_FILE_SDCARD_PATH, "w");
      if (fp) {
        MY_LOGE_IF(fwrite(s.c_str(), 1, s.length(), fp) == 0, "Write failed");

        MY_LOGE_IF(fflush(fp), "Flush failed");
        MY_LOGE_IF(fclose(fp), "Close failed");
      } else {
        fp = fopen(STEREO_TUNING_FILE_VENDOR_PATH, "w");
        if (fp) {
          MY_LOGE_IF(fwrite(s.c_str(), 1, s.length(), fp) == 0, "Write failed");
          MY_LOGE_IF(fflush(fp), "Flush failed");
          MY_LOGE_IF(fclose(fp), "Close failed");
        }
      }
    }
  }

  if (__IS_EXPORT_ENABLED) {
    auto openFlags = std::ofstream::out | std::ofstream::trunc;
    std::ofstream ofs;
    ofs.open(TUNING_HEADER_SDCARD_PATH, openFlags);
    if (!ofs.good()) {
      ofs.close();
      ofs.open(TUNING_HEADER_VENDOR_PATH, openFlags);
    }

    if (ofs.good()) {
      // Write copy right
      ofs << "/* Copyright Statement:\n"
             " *\n"
             " * This software/firmware and related documentation (\"MediaTek "
             "Software\") are\n"
             " * protected under relevant copyright laws. The information "
             "contained herein\n"
             " * is confidential and proprietary to MediaTek Inc. and/or its "
             "licensors.\n"
             " * Without the prior written permission of MediaTek inc. and/or "
             "its licensors,\n"
             " * any reproduction, modification, use or disclosure of MediaTek "
             "Software,\n"
             " * and information contained herein, in whole or in part, shall "
             "be strictly\n"
             " * prohibited.\n"
             " */\n"
             "/* MediaTek Inc. (C) 2020. All rights reserved.\n"
             " *\n"
             " * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY "
             "ACKNOWLEDGES AND AGREES\n"
             " * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS (\"MEDIATEK "
             "SOFTWARE\")\n"
             " * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE "
             "PROVIDED TO RECEIVER ON\n"
             " * AN \"AS-IS\" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND "
             "ALL WARRANTIES,\n"
             " * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED "
             "WARRANTIES OF\n"
             " * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR "
             "NONINFRINGEMENT.\n"
             " * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH "
             "RESPECT TO THE\n"
             " * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, "
             "INCORPORATED IN, OR\n"
             " * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO "
             "LOOK ONLY TO SUCH\n"
             " * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER "
             "EXPRESSLY\n"
             " * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO "
             "OBTAIN FROM ANY\n"
             " * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK "
             "SOFTWARE. MEDIATEK\n"
             " * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE "
             "RELEASES MADE TO\n"
             " * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR "
             "STANDARD OR OPEN\n"
             " * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S "
             "ENTIRE AND\n"
             " * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE "
             "RELEASED HEREUNDER\n"
             " * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE "
             "MEDIATEK SOFTWARE AT\n"
             " * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE "
             "PAID BY RECEIVER\n"
             " * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.\n"
             " *\n"
             " * The following software/firmware and/or related documentation "
             "(\"MediaTek\n"
             " * Software\") have been modified by MediaTek Inc. All revisions "
             "are subject to\n"
             " * any receiver's applicable license agreements with MediaTek "
             "Inc.\n"
             " */\n"
             "\n"
             "/****************************************************************"
             "***************\n"
             " *     LEGAL DISCLAIMER\n"
             " *\n"
             " *     (Header of MediaTek Software/Firmware Release or "
             "Documentation)\n"
             " *\n"
             " *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY "
             "ACKNOWLEDGES\n"
             " *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS "
             "(\"MEDIATEK\n"
             " *SOFTWARE\") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES "
             "ARE PROVIDED TO\n"
             " *BUYER ON AN \"AS-IS\" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS "
             "ANY AND ALL\n"
             " *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO "
             "THE IMPLIED\n"
             " *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR "
             "PURPOSE OR\n"
             " *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY "
             "WHATSOEVER WITH\n"
             " *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED "
             "BY, INCORPORATED\n"
             " *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES "
             "TO LOOK ONLY TO\n"
             " *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. "
             "MEDIATEK SHALL ALSO\n"
             " *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES "
             "MADE TO BUYER'S\n"
             " *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN "
             "FORUM.\n"
             " *\n"
             " *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE "
             "AND CUMULATIVE\n"
             " *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED "
             "HEREUNDER WILL BE, AT\n"
             " *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE "
             "AT ISSUE, OR\n"
             " *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY "
             "BUYER TO MEDIATEK\n"
             " *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.\n"
             " *\n"
             " *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED "
             "IN ACCORDANCE\n"
             " *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS "
             "CONFLICT OF LAWS\n"
             " *PRINCIPLES.\n"
             " ****************************************************************"
             "**************/\n"
             "#ifndef CAMERA_CUSTOM_STEREO_TUNING_H_\n"
             "#define CAMERA_CUSTOM_STEREO_TUNING_H_\n"
             "const char *DEFAULT_STEREO_TUNING =\n";

      // Write JSON line-by-line
      // Replace " by \"
      std::ostringstream oss;
      oss << std::quoted(s);
      s = oss.str();

      // Add " before head & "\n after tail
      std::string line;
      std::stringstream ss(s);
      size_t pos = 0;

      // First line should not have insert operation
      if (std::getline(ss, line, '\n')) {
        pos = line.find_first_not_of(' ');
        line.append("\"\n");
        ofs << line;
      }

      while (std::getline(ss, line, '\n')) {
        // A single } means the last line of the json format
        if (line.compare(0, 1, "}") == 0) {
          ofs << "\"}\";\n";
          break;
        }

        pos = line.find_first_not_of(' ');
        line.insert(pos, "\"");
        line.append("\"\n");
        ofs << line;
      }

      ofs << "#endif  // CAMERA_CUSTOM_STEREO_TUNING_H_\n";
      ofs.close();
    }
  }
}
