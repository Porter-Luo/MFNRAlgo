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
#define LOG_TAG "N3D_HAL_KERNEL"

#include "internal/n3d_hal_kernel.h"

#include <fstream>
#include <iomanip>
#include <string>

#include "mtkcam-interfaces/utils/json/MtkcamJSONData.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_VSDOF_HAL);

typedef MtkcamJSONData _JSON_TYPE;

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __FUNCTION__, __FILE__, __LINE__, ##arg)

#define MY_LOGE_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGE(arg);                \
  }

namespace StereoHAL {

void N3D_HAL_KERNEL::__dumpNdd(
    NSCam::IMetadata* const pHalMeta,
    const NSCam::TuningUtils::eModule module, void* const buffer,
    const size_t size) {
  NSCam::TuningUtils::INdd* pNdd = NSCam::TuningUtils::INdd::getInstance();
  if (pHalMeta && pNdd && pNdd->is_enable_ndd()) {
    MY_LOGD("Dump N3D module %d, masterID %d, buffer %p, size %zu",
             module, __sensorIndex[0], buffer, size);
    NSCam::TuningUtils::NddData data;
    NSCam::TuningUtils::eCategory category =
        NSCam::TuningUtils::eCategory::kSTREAMING;
    pNdd->query_ndd_info(*pHalMeta, category, data);
    data.stage = EStage_N3D;
    data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(
                                __sensorIndex[0]);
    NDD_DUMP(NSCam::TuningUtils::eCategory::kSTREAMING,
             module, data, buffer, size);
  }
}

void N3D_HAL_KERNEL::__dumpNdd(NSCam::IMetadata* const pHalMeta,
                               const NSCam::TuningUtils::eModule module,
                               const std::string str) {
  __dumpNdd(pHalMeta, module,
            reinterpret_cast<void*>(const_cast<char*>(str.c_str())),
            str.size());
}

void N3D_HAL_KERNEL::__dumpNvRam(const std::string& prefix,
                                 const ENUM_NVRAM_DIRECTION direction) {
  if (__dumpHint == nullptr || __nvramGeoData == nullptr) {
    return;
  }
  std::lock_guard<std::mutex> _l(__nvramDumpLock);
  NSCam::TuningUtils::eModule nddModule;
  std::string bufName;
  if (direction == ENUM_NVRAM_DIRECTION::E_INPUT) {
    nddModule = NSCam::TuningUtils::eModule::kN3D_NVRAM_IN;
    bufName = "N3D_NVRAM_IN_" + prefix;
  } else {
    nddModule = NSCam::TuningUtils::eModule::kN3D_NVRAM_OUT;
    bufName = "N3D_NVRAM_OUT_" + prefix;

    __updateNvRam();
  }

  if (__DUMP_DUAL_NDD) {
    __dumpNdd(__pHalMeta, nddModule,
              __nvramGeoData->StereoNvramData.StereoData,
              sizeof(MUINT32) * MTK_STEREO_KERNEL_NVRAM_LENGTH);
  } else {
    char dumpPath[PATH_MAX] = {0};
    genFileName_VSDOF_BUFFER(dumpPath, PATH_MAX, __dumpHint, bufName.c_str());
    FILE* fpNVRAM = NULL;
    fpNVRAM = fopen(dumpPath, "wb");
    if (fpNVRAM) {
      MY_LOGE_IF(fwrite(__nvramGeoData->StereoNvramData.StereoData, 1,
                        sizeof(MUINT32) * MTK_STEREO_KERNEL_NVRAM_LENGTH,
                        fpNVRAM) == 0,
                 "Write failed");
      MY_LOGE_IF(fflush(fpNVRAM), "Flush failed");
      MY_LOGE_IF(fclose(fpNVRAM), "Close failed");
      fpNVRAM = NULL;
    } else {
      MY_LOGE("Cannot dump NVRAM to %s, error: %s", dumpPath, strerror(errno));
    }
  }
}

void N3D_HAL_KERNEL::__dumpN3DLog(const std::string& prefix) {
  if (__dumpHint == nullptr) {
    return;
  }

  char dumpPath[PATH_MAX] = {0};
  if (__DUMP_DUAL_NDD) {
    NSCam::TuningUtils::INdd* pNdd = NSCam::TuningUtils::INdd::getInstance();
    if (__pHalMeta && pNdd && pNdd->is_enable_ndd()) {
      NSCam::TuningUtils::NddData data;
      NSCam::TuningUtils::eCategory category =
        NSCam::TuningUtils::eCategory::kSTREAMING;
      pNdd->query_ndd_info(*__pHalMeta, category, data);
      data.sensorId =
        static_cast<NSCam::TuningUtils::eSensorId>(__sensorIndex[0]);
      data.stage = NSIspTuning::EStage_N3D;
      if (pNdd->query_file_path(category,
                                NSCam::TuningUtils::eModule::kN3D_LOG,
                                data,
                                dumpPath) != 0) {
        MY_LOGE("Cannot get N3D_LOG path");
      }
    }
  } else {
    std::string fileName = "N3D_LOG_" + prefix;
    genFileName_VSDOF_BUFFER(dumpPath, PATH_MAX, __dumpHint,
                             fileName.c_str());
  }

  FILE* fp = fopen(dumpPath, "wb");
  if (NULL == fp) {
    MY_LOGE("Cannot dump N3D log to %s, error: %s", dumpPath,
            strerror(errno));
    return;
  }
  MRESULT err = 0;
  err = __pStereoDrv->StereoKernelFeatureCtrl(
          STEREO_KERNEL_FEATURE_DEBUG, fp,
          reinterpret_cast<void*>(const_cast<char*>("XXX_DEBUG_INFO")));
  if (err) {
    MY_LOGE("DEBUG Failed, error %d", err);
  }
  MY_LOGE_IF(fflush(fp), "Flush failed");
  MY_LOGE_IF(fclose(fp), "Close failed");
  fp = NULL;
}

void N3D_HAL_KERNEL::__dumpN3DInitConfig(const std::string& prefix) {
  if (__dumpHint == nullptr) {
    return;
  }

  if (0 == __initInfoJSON.size()) {
    // 21 is 1st level entry count
    _JSON_TYPE initInfoJson(VALUE_TYPE_OBJECT);
    initInfoJson.reserve(21);

    // mode
    initInfoJson["group"]    = __KERNEL_KEY;
    initInfoJson["scenario"] = __eScenario;
    initInfoJson["n3d_mode"] = __algoInitInfo.n3d_mode;

    // iio_main
    initInfoJson["iio_main"]["inp_w"] = __algoInitInfo.iio_main.inp_w;
    initInfoJson["iio_main"]["inp_h"] = __algoInitInfo.iio_main.inp_h;
    initInfoJson["iio_main"]["out_w"] = __algoInitInfo.iio_main.out_w;
    initInfoJson["iio_main"]["out_h"] = __algoInitInfo.iio_main.out_h;
    initInfoJson["iio_main"]["src_w"] = __algoInitInfo.iio_main.src_w;
    initInfoJson["iio_main"]["src_h"] = __algoInitInfo.iio_main.src_h;
    initInfoJson["iio_main"]["wpe_w"] = __algoInitInfo.iio_main.wpe_w;
    initInfoJson["iio_main"]["wpe_h"] = __algoInitInfo.iio_main.wpe_h;
    initInfoJson["iio_main"]["wpe_img_rotate_type"] =
        __algoInitInfo.iio_main.wpe_img_rotate_type;

    initInfoJson["iio_auxi"]["inp_w"] = __algoInitInfo.iio_auxi.inp_w;
    initInfoJson["iio_auxi"]["inp_h"] = __algoInitInfo.iio_auxi.inp_h;
    initInfoJson["iio_auxi"]["out_w"] = __algoInitInfo.iio_auxi.out_w;
    initInfoJson["iio_auxi"]["out_h"] = __algoInitInfo.iio_auxi.out_h;
    initInfoJson["iio_auxi"]["src_w"] = __algoInitInfo.iio_auxi.src_w;
    initInfoJson["iio_auxi"]["src_h"] = __algoInitInfo.iio_auxi.src_h;
    initInfoJson["iio_auxi"]["wpe_w"] = __algoInitInfo.iio_auxi.wpe_w;
    initInfoJson["iio_auxi"]["wpe_h"] = __algoInitInfo.iio_auxi.wpe_h;
    initInfoJson["iio_auxi"]["wpe_img_rotate_type"] =
        __algoInitInfo.iio_auxi.wpe_img_rotate_type;

    initInfoJson["geo_info"] = __algoInitInfo.geo_info;

    initInfoJson["geo_img"] = _JSON_TYPE(VALUE_TYPE_ARRAY);
    initInfoJson["geo_img"].reserve(MAX_GEO_LEVEL);
    for (int level = 0; level < MAX_GEO_LEVEL; level++) {
      STEREO_KERNEL_GEO_INFO_STRUCT& geoInfo = __algoInitInfo.geo_img[level];
      if (0 == geoInfo.size) {
        break;
      }

      initInfoJson["geo_img"][level]["size"] = geoInfo.size;

      initInfoJson["geo_img"][level]["img_main"]["width"] =
          geoInfo.img_main.width;
      initInfoJson["geo_img"][level]["img_main"]["height"] =
          geoInfo.img_main.height;
      initInfoJson["geo_img"][level]["img_main"]["depth"] =
          geoInfo.img_main.depth;
      initInfoJson["geo_img"][level]["img_main"]["stride"] =
          geoInfo.img_main.stride;
      initInfoJson["geo_img"][level]["img_main"]["format"] =
          geoInfo.img_main.format;
      initInfoJson["geo_img"][level]["img_main"]["act_width"] =
          geoInfo.img_main.act_width;
      initInfoJson["geo_img"][level]["img_main"]["act_height"] =
          geoInfo.img_main.act_height;
      initInfoJson["geo_img"][level]["img_main"]["offset_x"] =
          geoInfo.img_main.offset_x;
      initInfoJson["geo_img"][level]["img_main"]["offset_y"] =
          geoInfo.img_main.offset_y;
      initInfoJson["geo_img"][level]["img_main"]["rot_width"] =
          geoInfo.img_main.rot_width;
      initInfoJson["geo_img"][level]["img_main"]["rot_height"] =
          geoInfo.img_main.rot_height;

      initInfoJson["geo_img"][level]["img_auxi"]["width"] =
          geoInfo.img_auxi.width;
      initInfoJson["geo_img"][level]["img_auxi"]["height"] =
          geoInfo.img_auxi.height;
      initInfoJson["geo_img"][level]["img_auxi"]["depth"] =
          geoInfo.img_auxi.depth;
      initInfoJson["geo_img"][level]["img_auxi"]["stride"] =
          geoInfo.img_auxi.stride;
      initInfoJson["geo_img"][level]["img_auxi"]["format"] =
          geoInfo.img_auxi.format;
      initInfoJson["geo_img"][level]["img_auxi"]["act_width"] =
          geoInfo.img_auxi.act_width;
      initInfoJson["geo_img"][level]["img_auxi"]["act_height"] =
          geoInfo.img_auxi.act_height;
      initInfoJson["geo_img"][level]["img_auxi"]["offset_x"] =
          geoInfo.img_auxi.offset_x;
      initInfoJson["geo_img"][level]["img_auxi"]["offset_y"] =
          geoInfo.img_auxi.offset_y;
      initInfoJson["geo_img"][level]["img_auxi"]["rot_width"] =
          geoInfo.img_auxi.rot_width;
      initInfoJson["geo_img"][level]["img_auxi"]["rot_height"] =
          geoInfo.img_auxi.rot_height;
    }

    initInfoJson["fov_main.h"] = __algoInitInfo.fov_main[0];
    initInfoJson["fov_main.v"] = __algoInitInfo.fov_main[1];

    initInfoJson["fov_auxi.h"] = __algoInitInfo.fov_auxi[0];
    initInfoJson["fov_auxi.v"] = __algoInitInfo.fov_auxi[1];
    initInfoJson["baseline"] = __algoInitInfo.baseline;

    initInfoJson["system_cfg"] = __algoInitInfo.system_cfg;
    initInfoJson["system_cfg(binary)"] =
        std::bitset<32>(__algoInitInfo.system_cfg).to_string();
    initInfoJson["module_angle"] = __algoInitInfo.module_angle;
    initInfoJson["dpe_convergence_offset"] =
        __algoInitInfo.dpe_convergence_offset;
    initInfoJson["warpMapAuxiBufCount"] =
        __algoInitInfo.warpMapAuxiBufCount;

    initInfoJson["af_init_main"]["dac_mcr"] =
        __algoInitInfo.af_init_main.dac_mcr;
    initInfoJson["af_init_main"]["dac_inf"] =
        __algoInitInfo.af_init_main.dac_inf;
    initInfoJson["af_init_main"]["dac_str"] =
        __algoInitInfo.af_init_main.dac_str;
    initInfoJson["af_init_main"]["dist_mcr"] =
        __algoInitInfo.af_init_main.dist_mcr;
    initInfoJson["af_init_main"]["dist_inf"] =
        __algoInitInfo.af_init_main.dist_inf;

    initInfoJson["af_init_auxi"]["dac_mcr"] =
        __algoInitInfo.af_init_auxi.dac_mcr;
    initInfoJson["af_init_auxi"]["dac_inf"] =
        __algoInitInfo.af_init_auxi.dac_inf;
    initInfoJson["af_init_auxi"]["dac_str"] =
        __algoInitInfo.af_init_auxi.dac_str;
    initInfoJson["af_init_auxi"]["dist_mcr"] =
        __algoInitInfo.af_init_auxi.dist_mcr;
    initInfoJson["af_init_auxi"]["dist_inf"] =
        __algoInitInfo.af_init_auxi.dist_inf;

    initInfoJson["flow_main"]["pixel_array_width"] =
        __algoInitInfo.flow_main.pixel_array_width;
    initInfoJson["flow_main"]["pixel_array_height"] =
        __algoInitInfo.flow_main.pixel_array_height;
    initInfoJson["flow_main"]["sensor_offset_x0"] =
        __algoInitInfo.flow_main.sensor_offset_x0;
    initInfoJson["flow_main"]["sensor_offset_y0"] =
        __algoInitInfo.flow_main.sensor_offset_y0;
    initInfoJson["flow_main"]["sensor_size_w0"] =
        __algoInitInfo.flow_main.sensor_size_w0;
    initInfoJson["flow_main"]["sensor_size_h0"] =
        __algoInitInfo.flow_main.sensor_size_h0;
    initInfoJson["flow_main"]["sensor_scale_w"] =
        __algoInitInfo.flow_main.sensor_scale_w;
    initInfoJson["flow_main"]["sensor_scale_h"] =
        __algoInitInfo.flow_main.sensor_scale_h;
    initInfoJson["flow_main"]["sensor_offset_x1"] =
        __algoInitInfo.flow_main.sensor_offset_x1;
    initInfoJson["flow_main"]["sensor_offset_y1"] =
        __algoInitInfo.flow_main.sensor_offset_y1;
    initInfoJson["flow_main"]["sensor_size_w1"] =
        __algoInitInfo.flow_main.sensor_size_w1;
    initInfoJson["flow_main"]["sensor_size_h1"] =
        __algoInitInfo.flow_main.sensor_size_h1;
    initInfoJson["flow_main"]["tg_offset_x"] =
        __algoInitInfo.flow_main.tg_offset_x;
    initInfoJson["flow_main"]["tg_offset_y"] =
        __algoInitInfo.flow_main.tg_offset_y;
    initInfoJson["flow_main"]["tg_size_w"] = __algoInitInfo.flow_main.tg_size_w;
    initInfoJson["flow_main"]["tg_size_h"] = __algoInitInfo.flow_main.tg_size_h;
    initInfoJson["flow_main"]["rrz_offset_x"] =
        __algoInitInfo.flow_main.rrz_offset_x;
    initInfoJson["flow_main"]["rrz_offset_y"] =
        __algoInitInfo.flow_main.rrz_offset_y;
    initInfoJson["flow_main"]["rrz_usage_width"] =
        __algoInitInfo.flow_main.rrz_usage_width;
    initInfoJson["flow_main"]["rrz_usage_height"] =
        __algoInitInfo.flow_main.rrz_usage_height;
    initInfoJson["flow_main"]["rrz_out_width"] =
        __algoInitInfo.flow_main.rrz_out_width;
    initInfoJson["flow_main"]["rrz_out_height"] =
        __algoInitInfo.flow_main.rrz_out_height;

    initInfoJson["flow_auxi"]["pixel_array_width"] =
        __algoInitInfo.flow_auxi.pixel_array_width;
    initInfoJson["flow_auxi"]["pixel_array_height"] =
        __algoInitInfo.flow_auxi.pixel_array_height;
    initInfoJson["flow_auxi"]["sensor_offset_x0"] =
        __algoInitInfo.flow_auxi.sensor_offset_x0;
    initInfoJson["flow_auxi"]["sensor_offset_y0"] =
        __algoInitInfo.flow_auxi.sensor_offset_y0;
    initInfoJson["flow_auxi"]["sensor_size_w0"] =
        __algoInitInfo.flow_auxi.sensor_size_w0;
    initInfoJson["flow_auxi"]["sensor_size_h0"] =
        __algoInitInfo.flow_auxi.sensor_size_h0;
    initInfoJson["flow_auxi"]["sensor_scale_w"] =
        __algoInitInfo.flow_auxi.sensor_scale_w;
    initInfoJson["flow_auxi"]["sensor_scale_h"] =
        __algoInitInfo.flow_auxi.sensor_scale_h;
    initInfoJson["flow_auxi"]["sensor_offset_x1"] =
        __algoInitInfo.flow_auxi.sensor_offset_x1;
    initInfoJson["flow_auxi"]["sensor_offset_y1"] =
        __algoInitInfo.flow_auxi.sensor_offset_y1;
    initInfoJson["flow_auxi"]["sensor_size_w1"] =
        __algoInitInfo.flow_auxi.sensor_size_w1;
    initInfoJson["flow_auxi"]["sensor_size_h1"] =
        __algoInitInfo.flow_auxi.sensor_size_h1;
    initInfoJson["flow_auxi"]["tg_offset_x"] =
        __algoInitInfo.flow_auxi.tg_offset_x;
    initInfoJson["flow_auxi"]["tg_offset_y"] =
        __algoInitInfo.flow_auxi.tg_offset_y;
    initInfoJson["flow_auxi"]["tg_size_w"] = __algoInitInfo.flow_auxi.tg_size_w;
    initInfoJson["flow_auxi"]["tg_size_h"] = __algoInitInfo.flow_auxi.tg_size_h;
    initInfoJson["flow_auxi"]["rrz_offset_x"] =
        __algoInitInfo.flow_auxi.rrz_offset_x;
    initInfoJson["flow_auxi"]["rrz_offset_y"] =
        __algoInitInfo.flow_auxi.rrz_offset_y;
    initInfoJson["flow_auxi"]["rrz_usage_width"] =
        __algoInitInfo.flow_auxi.rrz_usage_width;
    initInfoJson["flow_auxi"]["rrz_usage_height"] =
        __algoInitInfo.flow_auxi.rrz_usage_height;
    initInfoJson["flow_auxi"]["rrz_out_width"] =
        __algoInitInfo.flow_auxi.rrz_out_width;
    initInfoJson["flow_auxi"]["rrz_out_height"] =
        __algoInitInfo.flow_auxi.rrz_out_height;

    __initInfoJSON = initInfoJson.dump(4);
  }

  if (__DUMP_DUAL_NDD) {
    __dumpNdd(__pHalMeta, NSCam::TuningUtils::eModule::kN3D_INIT_INFO,
              __initInfoJSON);
  } else {
    char dumpPath[PATH_MAX];
    std::string fileName = "N3D_INIT_INFO_" + prefix + ".json";
    genFileName_VSDOF_BUFFER(dumpPath, PATH_MAX, __dumpHint,
                             fileName.c_str());
    FILE* fp = fopen(dumpPath, "wb");
    if (fp) {
      MY_LOGE_IF(fwrite(__initInfoJSON.c_str(), 1,
                 __initInfoJSON.size(), fp) == 0, "Write failed");
      MY_LOGE_IF(fflush(fp), "Flush failed");
      MY_LOGE_IF(fclose(fp), "Close failed");
      fp = NULL;
    } else {
      MY_LOGE("Cannot dump N3D init info to %s, error: %s", dumpPath,
               strerror(errno));
    }
  }
}

void N3D_HAL_KERNEL::__dumpN3DRuntimeConfig(const std::string& prefix) {
  if (__dumpHint == nullptr) {
    return;
  }

  // 9 is 1st level entry count
  _JSON_TYPE procInfoJson(VALUE_TYPE_OBJECT);
  procInfoJson.reserve(9);

  procInfoJson["group"]          = __KERNEL_KEY;
  procInfoJson["scenario"]       = __eScenario;
  procInfoJson["frame_number"]   = __algoProcInfo.frame_number;
  procInfoJson["request_number"] = __algoProcInfo.request_number;
  procInfoJson["runtime_cfg"]    = __algoProcInfo.runtime_cfg;

  procInfoJson["rrz_proc_main"]["rrz_offset_x"] =
      __algoProcInfo.rrz_proc_main.rrz_offset_x;
  procInfoJson["rrz_proc_main"]["rrz_offset_y"] =
      __algoProcInfo.rrz_proc_main.rrz_offset_y;
  procInfoJson["rrz_proc_main"]["rrz_usage_width"] =
      __algoProcInfo.rrz_proc_main.rrz_usage_width;
  procInfoJson["rrz_proc_main"]["rrz_usage_height"] =
      __algoProcInfo.rrz_proc_main.rrz_usage_height;
  procInfoJson["rrz_proc_main"]["rrz_out_width"] =
      __algoProcInfo.rrz_proc_main.rrz_out_width;
  procInfoJson["rrz_proc_main"]["rrz_out_height"] =
      __algoProcInfo.rrz_proc_main.rrz_out_height;
  procInfoJson["rrz_proc_auxi"]["rrz_offset_x"] =
      __algoProcInfo.rrz_proc_auxi.rrz_offset_x;
  procInfoJson["rrz_proc_auxi"]["rrz_offset_y"] =
      __algoProcInfo.rrz_proc_auxi.rrz_offset_y;
  procInfoJson["rrz_proc_auxi"]["rrz_usage_width"] =
      __algoProcInfo.rrz_proc_auxi.rrz_usage_width;
  procInfoJson["rrz_proc_auxi"]["rrz_usage_height"] =
      __algoProcInfo.rrz_proc_auxi.rrz_usage_height;
  procInfoJson["rrz_proc_auxi"]["rrz_out_width"] =
      __algoProcInfo.rrz_proc_auxi.rrz_out_width;
  procInfoJson["rrz_proc_auxi"]["rrz_out_height"] =
      __algoProcInfo.rrz_proc_auxi.rrz_out_height;

  procInfoJson["af_main"]["dac_i"]    = __algoProcInfo.af_main.dac_i;
  procInfoJson["af_main"]["dac_v"]    = __algoProcInfo.af_main.dac_v;
  procInfoJson["af_main"]["dac_inf"]  = __algoProcInfo.af_main.dac_inf;
  procInfoJson["af_main"]["dac_mcr"]  = __algoProcInfo.af_main.dac_mcr;

  procInfoJson["af_auxi"]["dac_i"]    = __algoProcInfo.af_auxi.dac_i;
  procInfoJson["af_auxi"]["dac_v"]    = __algoProcInfo.af_auxi.dac_v;
  procInfoJson["af_auxi"]["dac_inf"]  = __algoProcInfo.af_auxi.dac_inf;
  procInfoJson["af_auxi"]["dac_mcr"]  = __algoProcInfo.af_auxi.dac_mcr;

  std::string str = procInfoJson.dump(4);
  if (__DUMP_DUAL_NDD) {
    __dumpNdd(__pHalMeta, NSCam::TuningUtils::eModule::kN3D_PROC_INFO, str);
  } else {
    char dumpPath[PATH_MAX];
    std::string fileName = "N3D_PROC_INFO_" + prefix + ".json";
    genFileName_VSDOF_BUFFER(dumpPath, PATH_MAX, __dumpHint,
                             fileName.c_str());
    std::ofstream of(dumpPath);
    of << str;
  }
}

void N3D_HAL_KERNEL::__dumpN3DRuntimeResult(const std::string& prefix) {
  if (__dumpHint == nullptr) {
    return;
  }

  // 5 is 1st level entry count
  _JSON_TYPE json(VALUE_TYPE_OBJECT);
  json.reserve(5);

  json["group"]    = __KERNEL_KEY;
  json["scenario"] = __eScenario;

  {
    std::ostringstream oss;
    for (size_t i = 0; i < 7; ++i) {
      oss << __algoResultInfo.out_n[i] << " ";
    }
    json["out_n"] = oss.str();
  }

  {
    std::ostringstream oss;
    for (size_t i = 0; i < 7; ++i) {
      oss << __algoResultInfo.out_p[i] << " ";
    }
    json["out_p"] = oss.str();
  }

  const auto& toSat = __algoResultInfo.n3dToSat_dataParams;
  json["n3dToSat_dataParams"]["validity"] = toSat.validity;
  json["n3dToSat_dataParams"]["sensorID_Source"] = toSat.sensorID_Source;
  json["n3dToSat_dataParams"]["sensorID_Target"] = toSat.sensorID_Target;
  json["n3dToSat_dataParams"]["is_learning_completed"] =
      toSat.is_learning_completed;

  const auto& toSatImage = toSat.image_alignment_params;
  json["n3dToSat_dataParams"]["image_alignment_params"]["frame_number"] =
      toSatImage.frame_number;
  json["n3dToSat_dataParams"]["image_alignment_params"]["request_number"] =
      toSatImage.request_number;
  json["n3dToSat_dataParams"]["image_alignment_params"]["homography_type"] =
      toSatImage.homography_type;

  {
    std::ostringstream oss;
    for (size_t i = 0; i < 9; ++i) {
      oss << toSatImage.homography_ForRowMajorVectors[i];
      if (i + 1 < 9) {
        oss << " ";
      }
    }
    json["n3dToSat_dataParams"]["image_alignment_params"]
        ["homography_ForRowMajorVectors"] = oss.str().c_str();
  }

  {
    std::ostringstream oss;
    for (size_t i = 0; i < 2; ++i) {
      oss << toSatImage.disparity_direction_XY[i];
      if (i + 1 < 9) {
        oss << " ";
      }
    }
    json["n3dToSat_dataParams"]["image_alignment_params"]
        ["disparity_direction_XY"] = oss.str().c_str();
  }

  {
    json["n3dToSat_dataParams"]["image_alignment_params"]
        ["num_disparity_samples"] = toSatImage.num_disparity_samples;
    //
    for (size_t i = 0; i < toSatImage.num_disparity_samples; ++i) {
      if (i >= N3D_TO_SAT_MAX_NUM_DISPARITY_SAMPLES) {
        break;
      }
      std::ostringstream oss;
      oss << toSatImage.disparity_samples[i].x                   << " "
          << toSatImage.disparity_samples[i].y                   << " "
          << toSatImage.disparity_samples[i].disparity_magnitude;
      json["n3dToSat_dataParams"]["image_alignment_params"]
          ["disparity_samples"][std::to_string(i)] = oss.str().c_str();
    }
  }

  if (__DUMP_DUAL_NDD) {
    // TODO(MTK): consider ndd dump
  } else {
    std::string str = json.dump(4);
    char dumpPath[PATH_MAX];
    std::string fileName = "N3D_RESULT_INFO_" + prefix + ".json";
    genFileName_VSDOF_BUFFER(dumpPath, PATH_MAX, __dumpHint,
                             fileName.c_str());
    std::ofstream of(dumpPath);
    of << str;
  }
}

};  // namespace StereoHAL
