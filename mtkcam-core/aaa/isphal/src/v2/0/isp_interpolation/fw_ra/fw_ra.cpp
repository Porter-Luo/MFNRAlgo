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

#define LOG_TAG "fw_ra"

#include "fw_ra/fw_ra.h"
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOG
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <tuning_mapping/cam_idx_struct_ext.h>

#include <stdio.h>
#include <stdlib.h>
#include <iostream>
#include <string>

typedef enum {
  RA_ERROR_MODE = -1,
  RA_AE_LOCK_MODE = 0,
  RA_SUPERNIGHT_MODE = 1,
  RA_FLASH_MODE = 2,
  RA_SKIP_MODE = 3,
  RA_FIX_MODE = 4,
  RA_KEEP_MODE = 5,
  RA_LV_MODE = 6,
  RA_ISO_MODE = 7
} LSC_RA_MODE;

typedef enum {
  EXIF_ERROR_MODE = -1,
  EXIF_LVRA_MODE = 0,
  EXIF_ISORA_MODE = 1,
} EXIF_MODE;

// functions in FW_RA
typedef struct {
  isp_fwra_out get_ra_main(FW_RA_INPUT_INFO_T isp_info);
  CAMERA_MODE check_camera_mode(FW_RA_INPUT_INFO_T isp_info);
  LSC_RA_MODE check_ra_mode(FW_RA_INPUT_INFO_T isp_info);
  void RA_init(unsigned int RA_init_mode,
               IMGSENSOR_SENSOR_IDX sensor_dev,
               CAMERA_MODE camera_mode);
  double RA_smooth_and_update_buf(const double rto,
                                  const unsigned int RA_incremental_step,
                                  CAMERA_MODE camera_mode,
                                  IMGSENSOR_SENSOR_IDX sensor_dev);
  double Get_last_RA(CAMERA_MODE camera_mode, IMGSENSOR_SENSOR_IDX sensor_dev);
  double Get_last_RA_with_RAKeep(unsigned int RAKeepLastFrame,
                                 IMGSENSOR_SENSOR_IDX sensor_dev,
                                 CAMERA_MODE camera_mode);
  void reset_skip_cnt(LSC_RA_MODE RA_MODE, IMGSENSOR_SENSOR_IDX sensor_dev);
  int ratioMappingByEV(unsigned int i4Rto, double i4EV);
  void printf_info(EXIF_MODE exif_mode,
                   FW_RA_INPUT_INFO_T isp_info,
                   isp_fwra_out ra_result,
                   IMGSENSOR_SENSOR_IDX sensor_dev,
                   CAMERA_MODE camera_mode,
                   bool vra_en);
  void check_framecnt();
  int Get_RA_buf_index(CAMERA_MODE camera_mode,
                       IMGSENSOR_SENSOR_IDX sensor_dev,
                       int num);
  int Get_total_RA_num_index(CAMERA_MODE camera_mode,
                             IMGSENSOR_SENSOR_IDX sensor_devm);
  void Update_RA_buf(const double rto,
                     CAMERA_MODE camera_mode,
                     IMGSENSOR_SENSOR_IDX sensor_dev,
                     int num);
  void Update_total_RA_num(CAMERA_MODE camera_mode,
                           IMGSENSOR_SENSOR_IDX sensor_dev);
  int Get_RA_buf_num(CAMERA_MODE camera_mode, IMGSENSOR_SENSOR_IDX sensor_dev);
  isp_fwra_out get_swra_hwra_values(int SWHW_switch,
                                    int VRA_EN,
                                    double rto,
                                    IMGSENSOR_SENSOR_IDX sensor_dev);
  int AVGY_RA_mapping(int AVGY_mapping[10], int RA_mapping[10], int LumaValue);
  int find_index(int AVGY_mapping[10], int RA_mapping[10], int LumaValue);
  double professional_RA_smooth_and_update_buf(
      const double rto,
      const unsigned int RA_incremental_step,
      const unsigned int sensor_dev);

  // int check_dev(int sensor_dev);

  int fgLogEn = 0;
  int fgForceRAfix = 0;
  int fgForceVRAMode = 0;
  int fgRA_swhw_switch = 0;
  int fgRAForceProfession = 0;
} FW_RA;

// lsc global variables
// need to be defined in isp_tuning_custom.h
#define MAX_RA_BUF 5
#define MAX_DEV 15
#define CRTL_PNTS 10
#define MAX_CAM_MODE 3

static unsigned int RA_skip_counter[MAX_DEV] = {0};
static int
    total_RA_num_frames_common[MAX_DEV * MAX_CAM_MODE + MAX_CAM_MODE + 1] = {0};
static double RA_Buffer_common[MAX_DEV * MAX_CAM_MODE * MAX_RA_BUF] = {0};
static int professional_total_RA_num_frames_common[MAX_DEV] = {0};
static double professional_RA_Buffer_common[MAX_DEV * MAX_RA_BUF] = {0};
static FW_RA RA_core = {};
EXIF_MODE exif_mode = EXIF_LVRA_MODE;

// external functions
isp_fwra_out get_ra_main(FW_RA_INPUT_INFO_T isp_info, SW_RA_EXIF* p_exif) {
  // RA Exif copy
  isp_fwra_out ra_result = RA_core.get_ra_main(isp_info);
  if (p_exif != nullptr && exif_mode == EXIF_LVRA_MODE) {
    memcpy(p_exif, &(isp_info.lv_inerp_setting), sizeof(isp_fwra_Param));
  } else if (p_exif != nullptr && exif_mode == EXIF_ISORA_MODE) {
    memcpy(p_exif, &(isp_info.iso_inerp_setting), sizeof(isp_fwra_Param));
  }
  return ra_result;
}

CAMERA_MODE FW_RA::check_camera_mode(FW_RA_INPUT_INFO_T isp_info) {
  switch (isp_info.camera_mode) {
    case 0: {
      return CamMode_Preview;
      break;
    }
    case 1: {
      return CamMode_Video;
      break;
    }
    case 2: {
      return CamMode_Capture;
      break;
    }
    default: {
      return CamMode_Preview;
      break;
    }
  }
}

int FW_RA::find_index(int AVGY_mapping[10], int RA_mapping[10], int LumaValue) {
  int map_index = 0;
  int min_diff = 10000;
  int diff;

  for (int i = 0; i < 10; i++) {
    diff = abs(LumaValue - AVGY_mapping[i]);
    if (diff < min_diff) {
      map_index = i;
      min_diff = diff;
    }
    MTKISPHAL_LOGD_IF(
        fgLogEn,
        "[%s][AVGY_RA_mapping]professional mode: AVGY(%d) map to RA(%d)\n",
        __FUNCTION__, AVGY_mapping[i], RA_mapping[i]);
  }

  return map_index;
}

int FW_RA::AVGY_RA_mapping(int AVGY_mapping[10],
                           int RA_mapping[10],
                           int LumaValue) {
  int map_index = find_index(AVGY_mapping, RA_mapping, LumaValue);
  MTKISPHAL_LOGD_IF(fgLogEn,
                    "[%s][AVGY_RA_mapping]professional mode: LumaValue(%d), "
                    "Idx(%d), ra(%d)\n",
                    __FUNCTION__, LumaValue, map_index, RA_mapping[map_index]);

  return RA_mapping[map_index];
}

isp_fwra_out FW_RA::get_ra_main(FW_RA_INPUT_INFO_T isp_info) {
  fgLogEn = mtk::isphal::GET_PROP("vendor.debug.ra.log.enable", 0);
  fgForceVRAMode = mtk::isphal::GET_PROP("vendor.debug.ra.VRAMode", -1);
  fgForceRAfix = mtk::isphal::GET_PROP("vendor.debug.ra.fix", -1);
  fgRA_swhw_switch = mtk::isphal::GET_PROP("vendor.debug.swra.hwra.en", 0);
  fgRAForceProfession = mtk::isphal::GET_PROP("vendor.debug.profession.en", 0);

  check_framecnt();
  isp_fwra_out ra_result;
  double rto = 16;
  bool enVRA = isp_info.tsf_en && isp_info.en_setting.LSC_EN_TBL[3];
  if (fgForceVRAMode > 0)
    enVRA = fgForceVRAMode;

  bool enProfession = (isp_info.lv_inerp_setting.FW_RA_reserved0 == 1);
  if (fgRAForceProfession > 0)
    enProfession = fgRAForceProfession;

  // Check camera_mode
  CAMERA_MODE camera_mode = check_camera_mode(isp_info);

  // compute RA if RA is not fixed
  if (fgForceRAfix >= 0) {
    MTKISPHAL_LOGD_IF(fgLogEn, "[%s]Fix RA. Return RA = %d", __FUNCTION__,
                      fgForceRAfix);
    rto = fgForceRAfix;

    if (enProfession == 1) {
      MTKISPHAL_LOGD_IF(fgLogEn,
                        "[%s][dev:%d,cam_mode:%d]Professional mode: "
                        "AVGY(%d /255).",
                        __FUNCTION__, isp_info.sensor_dev, camera_mode,
                        isp_info.AVGY);
    }
    // return static_cast<int>(fgForceRAfix);
  } else if (enProfession == 1) {
    MTKISPHAL_LOGD_IF(fgLogEn, "[%s]FWRA profession mode on.\n", __FUNCTION__);
    // mapping tbl
    int AVGY_mapping[10] = {isp_info.lv_inerp_setting.FW_RA_reserved1,
                            isp_info.lv_inerp_setting.FW_RA_reserved2,
                            isp_info.lv_inerp_setting.FW_RA_reserved3,
                            isp_info.lv_inerp_setting.FW_RA_reserved4,
                            isp_info.lv_inerp_setting.FW_RA_reserved5,
                            isp_info.lv_inerp_setting.FW_RA_reserved6,
                            isp_info.lv_inerp_setting.FW_RA_reserved7,
                            isp_info.lv_inerp_setting.FW_RA_reserved8,
                            isp_info.lv_inerp_setting.FW_RA_reserved9,
                            isp_info.lv_inerp_setting.FW_RA_reserved10};

    int RA_mapping[10] = {isp_info.lv_inerp_setting.FW_RA_reserved11,
                          isp_info.lv_inerp_setting.FW_RA_reserved12,
                          isp_info.lv_inerp_setting.FW_RA_reserved13,
                          isp_info.lv_inerp_setting.FW_RA_reserved14,
                          isp_info.lv_inerp_setting.FW_RA_reserved15,
                          isp_info.lv_inerp_setting.FW_RA_reserved16,
                          isp_info.lv_inerp_setting.FW_RA_reserved17,
                          isp_info.lv_inerp_setting.FW_RA_reserved18,
                          isp_info.lv_inerp_setting.FW_RA_reserved19,
                          isp_info.lv_inerp_setting.FW_RA_reserved20};

    int AvgLuma = isp_info.AVGY;
    int incremental_smooth_step = isp_info.lv_inerp_setting.FW_RA_reserved21;

    int professional_ra = AVGY_RA_mapping(AVGY_mapping, RA_mapping, AvgLuma);
    rto = professional_RA_smooth_and_update_buf(
        professional_ra, incremental_smooth_step, isp_info.sensor_dev);

    MTKISPHAL_LOGD_IF(
        fgLogEn,
        "[%s][dev:%d,cam_mode:%d]Professional mode: total_RA_num_frames_(%d)\n",
        __FUNCTION__, isp_info.sensor_dev, camera_mode,
        professional_total_RA_num_frames_common[isp_info.sensor_dev]);

    MTKISPHAL_LOGD_IF(fgLogEn,
                      "[%s][dev:%d,cam_mode:%d]Professional mode: "
                      "AVGY(%d /255).RA smooth step(%d). Return ra = %.3f\n",
                      __FUNCTION__, isp_info.sensor_dev, camera_mode,
                      isp_info.AVGY,
                      isp_info.lv_inerp_setting.FW_RA_RA_incremental_step, rto);

    exif_mode = EXIF_LVRA_MODE;
  } else {
    // transform FW_RA_INPUT_INFO_T settings into
    // senarios' ATMs_LIKE_SETTINGS_T
    RA_init(isp_info.lv_inerp_setting.FW_RA_init_mode, isp_info.sensor_dev,
            camera_mode);
    LSC_RA_MODE RA_MODE = check_ra_mode(isp_info);

    // 1: error mode, 0: AE lock,1: super night mode, 2: flash,
    // 3: RA skip, 4: RA fix, 5: Keep last frame, 6: LV-RA, 7: ISO-RA

    if (RA_MODE == static_cast<int>(RA_ERROR_MODE)) {
      // ERROR mode
      rto = 32;
      MTKISPHAL_LOGD_IF(fgLogEn,
                        "[%s][dev:%d,cam_mode:%d]RA_MODE(%d) error! please "
                        "check if the RA settings "
                        "are correct. Return ra = %.3f.\n",
                        __FUNCTION__, isp_info.sensor_dev, camera_mode, RA_MODE,
                        rto);
      exif_mode = EXIF_ERROR_MODE;

    } else if (RA_MODE == static_cast<int>(RA_AE_LOCK_MODE)) {
      // AE lock mode
      // do not update to RA buffer
      rto = Get_last_RA(camera_mode, isp_info.sensor_dev);

      MTKISPHAL_LOGD_IF(fgLogEn,
                        "[%s][dev:%d,cam_mode:%d]RA_MODE(%d) for camera "
                        "mode(%d):AE lock RA lock "
                        "mode. Return ra = %.3f.\n",
                        __FUNCTION__, isp_info.sensor_dev, camera_mode, RA_MODE,
                        camera_mode, rto);
      exif_mode = EXIF_LVRA_MODE;

    } else if (RA_MODE == static_cast<int>(RA_SUPERNIGHT_MODE)) {
      // super night mode mode
      // do not update to RA buffer
      rto = ratioMappingByEV(isp_info.lv_inerp_setting.FW_RA_rto, isp_info.ev);
      MTKISPHAL_LOGD_IF(fgLogEn,
                        "[%s][dev:%d,cam_mode:%d]RA_MODE(%d): Super RA night "
                        "mode. ra after iso "
                        "interpolating(%d), ev(%d). Return ra = %.3f.\n",
                        __FUNCTION__, isp_info.sensor_dev, camera_mode, RA_MODE,
                        isp_info.lv_inerp_setting.FW_RA_rto, isp_info.ev, rto);
      exif_mode = EXIF_LVRA_MODE;

    } else if (RA_MODE == static_cast<int>(RA_FLASH_MODE)) {
      // flash mode
      // do not update to RA buffer
      rto = 32;
      MTKISPHAL_LOGD_IF(fgLogEn,
                        "[%s][dev:%d,cam_mode:%d]RA_MODE(%d):flash RA mode. "
                        "Return ra = %.3f\n",
                        __FUNCTION__, isp_info.sensor_dev, camera_mode, RA_MODE,
                        rto);
      exif_mode = EXIF_LVRA_MODE;

    } else if (RA_MODE == static_cast<int>(RA_SKIP_MODE)) {
      // RA skip mode
      // do not update to RA buffer
      RA_skip_counter[isp_info.sensor_dev]++;
      rto = Get_last_RA(camera_mode, isp_info.sensor_dev);

      Update_RA_buf(rto, camera_mode, isp_info.sensor_dev,
                    Get_RA_buf_num(camera_mode, isp_info.sensor_dev));
      Update_total_RA_num(camera_mode, isp_info.sensor_dev);
      MTKISPHAL_LOGD_IF(fgLogEn,
                        "[%s][dev:%d,cam_mode:%d]RA_MODE(%d):Skip RA mode"
                        "(skip no.%d of %d frames). Return ra = %.3f\n",
                        __FUNCTION__, isp_info.sensor_dev, camera_mode, RA_MODE,
                        RA_skip_counter[isp_info.sensor_dev],
                        isp_info.lv_inerp_setting.FW_RA_RASkipNFrames, rto);
      exif_mode = EXIF_LVRA_MODE;

    } else if (RA_MODE == static_cast<int>(RA_FIX_MODE)) {
      // RA fix mode
      rto = isp_info.lv_inerp_setting.FW_RA_RAfix;
      // update RA buffer without smooth
      Update_RA_buf(rto, camera_mode, isp_info.sensor_dev,
                    Get_RA_buf_num(camera_mode, isp_info.sensor_dev));
      Update_total_RA_num(camera_mode, isp_info.sensor_dev);

      MTKISPHAL_LOGD_IF(fgLogEn,
                        "[%s][dev:%d,cam_mode:%d]RA_MODE(%d): RA fix mode. "
                        "Return ra = %.3f\n",
                        __FUNCTION__, isp_info.sensor_dev, camera_mode, RA_MODE,
                        rto);
      exif_mode = EXIF_LVRA_MODE;

    } else if (RA_MODE == static_cast<int>(RA_KEEP_MODE)) {
      // RA keep mode
      rto = Get_last_RA_with_RAKeep(
          isp_info.lv_inerp_setting.FW_RA_RAKeepLastFrame, isp_info.sensor_dev,
          camera_mode);
      // update RA buffer without smooth
      Update_RA_buf(rto, camera_mode, isp_info.sensor_dev,
                    Get_RA_buf_num(camera_mode, isp_info.sensor_dev));
      Update_total_RA_num(camera_mode, isp_info.sensor_dev);
      MTKISPHAL_LOGD_IF(fgLogEn,
                        "[%s][dev:%d,cam_mode:%d]RA_MODE(%d): RA keep mode. "
                        "Return ra = %.3f\n",
                        __FUNCTION__, isp_info.sensor_dev, camera_mode, RA_MODE,
                        rto);
      exif_mode = EXIF_LVRA_MODE;

    } else if (RA_MODE == static_cast<int>(RA_LV_MODE)) {
      // LV-RA mapping mode
      // update RA buffer and smooth
      if (enVRA) {
        // judge if the cam is main
        // if is main use smallest smooth kernel
        if (isp_info.sensor_dev == IMGSENSOR_SENSOR_IDX_MAIN) {
          rto = RA_smooth_and_update_buf(
              isp_info.lv_inerp_setting.FW_RA_rto,
              isp_info.lv_inerp_setting.FW_RA_RA_incremental_step, camera_mode,
              IMGSENSOR_SENSOR_IDX_MAIN);
          // isp_info.sensor_dev

          MTKISPHAL_LOGD_IF(fgLogEn,
                            "[%s][VRA mode on][dev:%d,cam_mode:%d][VRA on: "
                            "NVRAM(%d), ADB(%d)]"
                            "RA_MODE(%d): LV-RA mapping mode. "
                            "ra after lv interpolating(%d), "
                            "RA smooth step(%d). Return ra = %.3f\n",
                            __FUNCTION__, isp_info.sensor_dev, camera_mode,
                            isp_info.en_setting.LSC_EN_TBL[3], fgForceVRAMode,
                            RA_MODE, isp_info.lv_inerp_setting.FW_RA_rto,
                            isp_info.lv_inerp_setting.FW_RA_RA_incremental_step,
                            rto);
        } else {
          rto = Get_last_RA(camera_mode, IMGSENSOR_SENSOR_IDX_MAIN);

          MTKISPHAL_LOGD_IF(fgLogEn,
                            "[%s][VRA mode on][dev:%d,cam_mode:%d][VRA on: "
                            "NVRAM(%d), ADB(%d)]"
                            "Return latest RA of main:(%.3f)\n",
                            __FUNCTION__, isp_info.sensor_dev, camera_mode,
                            isp_info.en_setting.LSC_EN_TBL[3], fgForceVRAMode,
                            rto);
        }

      } else {
        rto = RA_smooth_and_update_buf(
            isp_info.lv_inerp_setting.FW_RA_rto,
            isp_info.lv_inerp_setting.FW_RA_RA_incremental_step, camera_mode,
            isp_info.sensor_dev);
        MTKISPHAL_LOGD_IF(fgLogEn,
                          "[%s][dev:%d,cam_mode:%d]RA_MODE(%d): "
                          "LV-RA mapping mode. ra after lv interpolating(%d), "
                          "RA smooth step(%d). Return ra = %.3f\n",
                          __FUNCTION__, isp_info.sensor_dev, camera_mode,
                          RA_MODE, isp_info.lv_inerp_setting.FW_RA_rto,
                          isp_info.lv_inerp_setting.FW_RA_RA_incremental_step,
                          rto);
      }

      exif_mode = EXIF_LVRA_MODE;

    } else if (RA_MODE == static_cast<int>(RA_ISO_MODE)) {
      // ISO-RA mode
      // update RA buffer and smooth
      if (enVRA) {
        // judge if the cam is main
        if (isp_info.sensor_dev == IMGSENSOR_SENSOR_IDX_MAIN) {
          // use smallest smooth kernel
          rto = RA_smooth_and_update_buf(
              isp_info.iso_inerp_setting.FW_RA_rto,
              isp_info.lv_inerp_setting.FW_RA_RA_incremental_step, camera_mode,
              IMGSENSOR_SENSOR_IDX_MAIN);

          MTKISPHAL_LOGD_IF(fgLogEn,
                            "[%s][VRA mode on][dev:%d,cam_mode:%d][VRA on: "
                            "NVRAM(%d), ADB(%d)]"
                            "RA_MODE(%d): ISO-RA mapping mode. "
                            "ra after iso interpolating(%d), "
                            "RA smooth step(%d). Return ra = %.3f\n",
                            __FUNCTION__, isp_info.sensor_dev, camera_mode,
                            isp_info.en_setting.LSC_EN_TBL[3], fgForceVRAMode,
                            RA_MODE, isp_info.iso_inerp_setting.FW_RA_rto,
                            isp_info.lv_inerp_setting.FW_RA_RA_incremental_step,
                            rto);

        } else {
          rto = Get_last_RA(camera_mode, IMGSENSOR_SENSOR_IDX_MAIN);

          MTKISPHAL_LOGD_IF(fgLogEn,
                            "[%s][VRA mode on][dev:%d,cam_mode:%d][VRA on: "
                            "NVRAM(%d), ADB(%d)]"
                            "Return latest RA of main:(%.3f)\n",
                            __FUNCTION__, isp_info.sensor_dev, camera_mode,
                            isp_info.en_setting.LSC_EN_TBL[3], fgForceVRAMode,
                            rto);
        }

      } else {
        rto = RA_smooth_and_update_buf(
            isp_info.iso_inerp_setting.FW_RA_rto,
            isp_info.iso_inerp_setting.FW_RA_RA_incremental_step, camera_mode,
            isp_info.sensor_dev);

        MTKISPHAL_LOGD_IF(
            fgLogEn,
            "[%s][dev:%d,cam_mode:%d]RA_MODE(%d): "
            "ISO-RA mapping mode. ra after iso interpolating(%d), "
            "RA smooth step(%d). Return ra = %.3f\n",
            __FUNCTION__, isp_info.sensor_dev, camera_mode, RA_MODE,
            isp_info.iso_inerp_setting.FW_RA_rto,
            isp_info.iso_inerp_setting.FW_RA_RA_incremental_step, rto);
      }

      exif_mode = EXIF_ISORA_MODE;

    } else {
      // ERROR mode
      rto = 32;
      MTKISPHAL_LOGD_IF(fgLogEn,
                        "[%s][dev:%d,,cam_mode:%d]RA_MODE(%d) error! please "
                        "check if the RA settings "
                        "are correct. Return ra = %.3f\n",
                        __FUNCTION__, isp_info.sensor_dev, camera_mode, RA_MODE,
                        rto);
      exif_mode = EXIF_ERROR_MODE;
    }

    reset_skip_cnt(RA_MODE, isp_info.sensor_dev);
  }

  // Deal with enables
  ra_result =
      get_swra_hwra_values(fgRA_swhw_switch, enVRA, rto, isp_info.sensor_dev);

  if (enProfession < 1) {
    printf_info(exif_mode, isp_info, ra_result, isp_info.sensor_dev,
                camera_mode, enVRA);
  }

  return ra_result;
}

isp_fwra_out FW_RA::get_swra_hwra_values(int SWHW_switch,
                                         int VRA_EN,
                                         double rto,
                                         IMGSENSOR_SENSOR_IDX sensor_dev) {
  isp_fwra_out ra_result;

  if (SWHW_switch == 0) {
    // SWRA_en and HWRA_en follow the settings of ATMs
    switch (VRA_EN) {
      case 0: {
        // VRA disabled
        ra_result.hw_ra_val = static_cast<int>(rto + 0.5);
        ra_result.sw_ra_val = static_cast<int>(rto + 0.5);
        break;
      }
      case 1: {
        // VRA enabled
        ra_result.hw_ra_val = 32;
        ra_result.sw_ra_val = static_cast<int>(rto + 0.5);
        break;
      }
      default: {
        ra_result.hw_ra_val = 32;
        ra_result.sw_ra_val = 32;
        break;
      }
    }
  } else if (SWHW_switch == 1) {
    // 1: Force SWRA = 32 and HWRA = val
    ra_result.hw_ra_val = static_cast<int>(rto + 0.5);
    ra_result.sw_ra_val = 32;
    MTKISPHAL_LOGD_IF(fgLogEn, "[%s]fgRA_swhw_switch(%d) hwra(%d) swra(%d)",
                      __FUNCTION__, SWHW_switch, ra_result.hw_ra_val,
                      ra_result.sw_ra_val);
  } else if (SWHW_switch == 2) {
    // 2: Force SWRA_en = val and HWRA_en = 32
    ra_result.hw_ra_val = 32;
    ra_result.sw_ra_val = static_cast<int>(rto + 0.5);
    MTKISPHAL_LOGD_IF(fgLogEn,
                      "[%s]fgRA_swhw_switch(%d) force hwra = 32 and swra(%d)",
                      __FUNCTION__, SWHW_switch, ra_result.sw_ra_val);
  } else if (SWHW_switch == 3) {
    // 3: Force SWRA_en = 32 and HWRA_en = 32
    ra_result.hw_ra_val = static_cast<int>(rto + 0.5);
    ra_result.sw_ra_val = static_cast<int>(rto + 0.5);
    MTKISPHAL_LOGD_IF(fgLogEn,
                      "[%s]fgRA_swhw_switch(%d). Force hwra = swra = %d",
                      __FUNCTION__, SWHW_switch, ra_result.sw_ra_val);
  } else if (SWHW_switch == 4) {
    // 3: Force SWRA_en = 32 and HWRA_en = 32
    ra_result.hw_ra_val = 32;
    ra_result.sw_ra_val = 32;
    MTKISPHAL_LOGD_IF(fgLogEn,
                      "[%s]fgRA_swhw_switch(%d). Force hwra = swra = 32",
                      __FUNCTION__, SWHW_switch);
  } else {
    ra_result.hw_ra_val = 32;
    ra_result.sw_ra_val = 32;
    MTKISPHAL_LOGD_IF(
        fgLogEn, "[%s]Error: fgRA_swhw_switch(%d) hwra(%d) swra(%d)",
        __FUNCTION__, SWHW_switch, ra_result.hw_ra_val, ra_result.sw_ra_val);
  }

  return ra_result;
}

void FW_RA::reset_skip_cnt(LSC_RA_MODE RA_MODE,
                           IMGSENSOR_SENSOR_IDX sensor_dev) {
  if (RA_MODE == (unsigned int)RA_SKIP_MODE) {
    MTKISPHAL_LOGD_IF(fgLogEn, "[%s]dev(%d),RA skip counter = %d\n",
                      __FUNCTION__, sensor_dev, RA_skip_counter[sensor_dev]);
  } else {
    RA_skip_counter[sensor_dev] = 0;
    /*MTKISPHAL_LOGD_IF(fgLogEn,
        "[%s]dev(%d),RA skip counter reset = %d\n",
        __FUNCTION__, sensor_dev,RA_skip_counter[sensor_dev]);*/
  }
}

LSC_RA_MODE FW_RA::check_ra_mode(FW_RA_INPUT_INFO_T isp_info) {
  LSC_RA_MODE ra_mode = RA_ERROR_MODE;
  isp_fwra_Param isp_info_lv = isp_info.lv_inerp_setting;
  isp_fwra_Param isp_info_iso = isp_info.iso_inerp_setting;

  if (isp_info_lv.FW_RA_RASkipNFrames > 10) {
    MTKISPHAL_LOGD_IF(
        fgLogEn,
        "[%s][PARAM_OUT_OF_BOUND]RASkipNFrames: [lv-RA]%d,[iso-RA]%d. Please "
        "check if RASkipNFrames setting is incorrect.\n",
        __FUNCTION__, isp_info_lv.FW_RA_RASkipNFrames,
        isp_info_iso.FW_RA_RASkipNFrames);
    return static_cast<LSC_RA_MODE>(ra_mode);
  } else if (isp_info_lv.FW_RA_RAfix > 32) {
    MTKISPHAL_LOGD_IF(fgLogEn,
                      "[%s][PARAM_OUT_OF_BOUND]RAfix:[lv-RA]%d,[iso-RA]%d. "
                      "Please check if RAfix setting is incorrect.\n",
                      __FUNCTION__, isp_info_lv.FW_RA_RAfix,
                      isp_info_iso.FW_RA_RAfix);
    return static_cast<LSC_RA_MODE>(ra_mode);
  } else if (isp_info_lv.FW_RA_init_mode > 3) {
    MTKISPHAL_LOGD_IF(
        fgLogEn,
        "[%s][PARAM_OUT_OF_BOUND]RA_init_mode: [lv-RA]%d,[iso-RA]%d. Please "
        "check if RA_init_mode setting is incorrect.\n",
        __FUNCTION__, isp_info_lv.FW_RA_init_mode,
        isp_info_iso.FW_RA_init_mode);
    return static_cast<LSC_RA_MODE>(ra_mode);
  }

  // Check input param
  if (isp_info_lv.FW_RA_AElock != isp_info_iso.FW_RA_AElock) {
    MTKISPHAL_LOGD_IF(
        fgLogEn,
        "[%s][PARAM_INCORRESPONDENCE]AElock: [lv-RA]%d,[iso-RA]%d. Please "
        "check if AElock setting is incorrect.\n",
        __FUNCTION__, isp_info_lv.FW_RA_AElock, isp_info_iso.FW_RA_AElock);
    // return ra_mode = RA_ERROR_MODE;
  } else if (isp_info_lv.FW_RA_SupernightRAMode !=
             isp_info_iso.FW_RA_SupernightRAMode) {
    MTKISPHAL_LOGD_IF(fgLogEn,
                      "[%s][PARAM_LV_ISO_INCORRESPONDENCE]SupernightRAMode: "
                      "[lv-RA]%d,[iso-RA]%d. Please check if SupernightRAMode "
                      "setting is incorrect.\n",
                      __FUNCTION__, isp_info_lv.FW_RA_SupernightRAMode,
                      isp_info_iso.FW_RA_SupernightRAMode);
    // return ra_mode = RA_ERROR_MODE;
  } else if (isp_info_lv.FW_RA_FlashRAMode != isp_info_iso.FW_RA_FlashRAMode) {
    MTKISPHAL_LOGD_IF(
        fgLogEn,
        "[%s][PARAM_LV_ISO_INCORRESPONDENCE]FlashRAMode: [lv-RA]%d,[iso-RA]%d. "
        "Please check if FlashRAMode setting is incorrect.\n",
        __FUNCTION__, isp_info_lv.FW_RA_FlashRAMode,
        isp_info_iso.FW_RA_FlashRAMode);
    // return ra_mode = RA_ERROR_MODE;
  } else if (isp_info_lv.FW_RA_RASkipNFrames !=
             isp_info_iso.FW_RA_RASkipNFrames) {
    MTKISPHAL_LOGD_IF(fgLogEn,
                      "[%s][PARAM_LV_ISO_INCORRESPONDENCE]RASkipNFrames: "
                      "[lv-RA]%d,[iso-RA]%d. Please check if RASkipNFrames "
                      "setting is incorrect.\n",
                      __FUNCTION__, isp_info_lv.FW_RA_RASkipNFrames,
                      isp_info_iso.FW_RA_RASkipNFrames);
    // return ra_mode = RA_ERROR_MODE;
  } else if (isp_info_lv.FW_RA_RAfix != isp_info_iso.FW_RA_RAfix) {
    MTKISPHAL_LOGD_IF(fgLogEn,
                      "[%s][PARAM_LV_ISO_INCORRESPONDENCE]RAfix:[lv-RA]%d,[iso-"
                      "RA]%d. Please check if RAfix setting is incorrect.\n",
                      __FUNCTION__, isp_info_lv.FW_RA_RAfix,
                      isp_info_iso.FW_RA_RAfix);
    // return ra_mode = RA_ERROR_MODE;
  } else if (isp_info_lv.FW_RA_RAKeepLastFrame !=
             isp_info_iso.FW_RA_RAKeepLastFrame) {
    MTKISPHAL_LOGD_IF(
        fgLogEn,
        "[%s][PARAM_LV_ISO_INCORRESPONDENCE]RAKeepLastFrame:[lv-RA]%d,[iso-RA]%"
        "d. Please check if RAKeepLastFrame setting is incorrect.\n",
        __FUNCTION__, isp_info_lv.FW_RA_RAKeepLastFrame,
        isp_info_iso.FW_RA_RAKeepLastFrame);
    // return ra_mode = RA_ERROR_MODE;
  } else if (isp_info_lv.FW_RA_LV_RA_en != isp_info_iso.FW_RA_LV_RA_en) {
    MTKISPHAL_LOGD_IF(
        fgLogEn,
        "[%s][PARAM_LV_ISO_INCORRESPONDENCE]LV_RA_en: [lv-RA]%d,[iso-RA]%d. "
        "Please check if LV_RA_en setting is incorrect.\n",
        __FUNCTION__, isp_info_lv.FW_RA_LV_RA_en, isp_info_iso.FW_RA_LV_RA_en);
    // return ra_mode = RA_ERROR_MODE;
  } else if (isp_info_lv.FW_RA_RA_incremental_step !=
             isp_info_iso.FW_RA_RA_incremental_step) {
    MTKISPHAL_LOGD_IF(fgLogEn,
                      "[%s][PARAM_LV_ISO_INCORRESPONDENCE]RA_incremental_step: "
                      "[lv-RA]%d,[iso-RA]%d. Please check if "
                      "RA_incremental_step setting is incorrect.\n",
                      __FUNCTION__, isp_info_lv.FW_RA_RA_incremental_step,
                      isp_info_iso.FW_RA_RA_incremental_step);
    // return ra_mode = RA_ERROR_MODE;
  } else if (isp_info_lv.FW_RA_init_mode != isp_info_iso.FW_RA_init_mode) {
    MTKISPHAL_LOGD_IF(fgLogEn,
                      "[%s][PARAM_LV_ISO_INCORRESPONDENCE]RA_init_mode: "
                      "[lv-RA]%d,[iso-RA]%d. Please check if RA_init_mode "
                      "setting is incorrect.\n",
                      __FUNCTION__, isp_info_lv.FW_RA_init_mode,
                      isp_info_iso.FW_RA_init_mode);
    // return ra_mode = RA_ERROR_MODE;
  }

  // Check RA mode
  // 1: error mode, 0: AE lock,1: super night mode, 2: flash,
  // 3: RA skip, 4: RA fix, 5: Keep last frame, 6: LV-RA mapping, 7: ISO-RA
  // mapping priority 1
  if (isp_info_lv.FW_RA_AElock == 1 && (isp_info.AE_force_lock == 1)) {
    ra_mode = RA_AE_LOCK_MODE;
  } else if (isp_info_lv.FW_RA_SupernightRAMode ==
             1) {  // && (isp_info.super_night_en == 1)) {
    // priority 2
    ra_mode = RA_SUPERNIGHT_MODE;
  } else if (isp_info_lv.FW_RA_FlashRAMode ==
             1) {  //&& (isp_info.is_flash == 1)) {
    // priority 3
    ra_mode = RA_FLASH_MODE;
  } else if (isp_info_lv.FW_RA_RASkipNFrames > 0 &&
             RA_skip_counter[isp_info.sensor_dev] <
                 isp_info_lv.FW_RA_RASkipNFrames) {
    // priority 4
    ra_mode = RA_SKIP_MODE;
  } else if (isp_info_lv.FW_RA_RAfix > 0) {
    // priority 5
    ra_mode = RA_FIX_MODE;
  } else if (isp_info_lv.FW_RA_RAKeepLastFrame > 0) {
    // priority 6
    ra_mode = RA_KEEP_MODE;
  } else if (isp_info_lv.FW_RA_LV_RA_en > 0) {
    // priority 7
    ra_mode = RA_LV_MODE;
  } else {
    // priority 8
    ra_mode = RA_ISO_MODE;
  }

  return ra_mode;
}

double FW_RA::Get_last_RA_with_RAKeep(unsigned int RAKeepLastFrame,
                                      IMGSENSOR_SENSOR_IDX sensor_dev,
                                      CAMERA_MODE camera_mode) {
  int* total_RA_num_frames_ = 0;
  double rto = 32;
  double* RA_Buffer_ = NULL;

  if (RAKeepLastFrame > 0) {
    total_RA_num_frames_ = total_RA_num_frames_common +
                           Get_total_RA_num_index(camera_mode, sensor_dev);
    RA_Buffer_ =
        RA_Buffer_common + Get_RA_buf_index(camera_mode, sensor_dev, 0);

    switch (RAKeepLastFrame) {
      case 1:  // preview
      {
        MTKISPHAL_LOGD_IF(fgLogEn, "[%s]Keep RA: use last preview RA",
                          __FUNCTION__);
        break;
      }
      case 2:  // video
      {
        MTKISPHAL_LOGD_IF(fgLogEn, "[%s]Keep RA: use last video RA",
                          __FUNCTION__);
        break;
      }
      case 3:  // capture
      {
        MTKISPHAL_LOGD_IF(fgLogEn, "[%s]Keep RA: use last capture RA",
                          __FUNCTION__);

        break;
      }
      default: {
        MTKISPHAL_LOGD_IF(fgLogEn, "[%s]RAKeepLastFrame is not designed!\n",
                          __FUNCTION__);
        return rto;
        break;
      }
    }

    if (*total_RA_num_frames_ > 0) {
      int idx = *total_RA_num_frames_ % MAX_RA_BUF;
      idx = (idx - 1) < 0 ? MAX_RA_BUF - 1 : idx - 1;
      rto = RA_Buffer_[idx];
      MTKISPHAL_LOGD_IF(fgLogEn,
                        "[%s]RA_Buffer_[%d](%.3f), total_RA_num_frames_(%d)\n",
                        __FUNCTION__, idx, rto, *total_RA_num_frames_);
    } else {
      rto = 32;
      MTKISPHAL_LOGD_IF(fgLogEn, "[%s]total_RA_num_frames_ = 0. Use RA = 32\n",
                        __FUNCTION__);
    }
  }

  return rto;
}

double FW_RA::Get_last_RA(CAMERA_MODE camera_mode,
                          IMGSENSOR_SENSOR_IDX sensor_dev) {
  int* total_RA_num_frames_ = 0;
  double rto = 32;
  double* RA_Buffer_ = NULL;

  total_RA_num_frames_ = total_RA_num_frames_common +
                         Get_total_RA_num_index(camera_mode, sensor_dev);
  RA_Buffer_ = RA_Buffer_common + Get_RA_buf_index(camera_mode, sensor_dev, 0);

  switch (camera_mode) {
    case CAMERA_MODE::CamMode_Preview:  // preview
    {
      MTKISPHAL_LOGD_IF(fgLogEn,
                        "[%s][dev %d]Get Latest RA: use last preview RA",
                        __FUNCTION__, sensor_dev);
      break;
    }
    case CAMERA_MODE::CamMode_Video:  // video
    {
      MTKISPHAL_LOGD_IF(fgLogEn, "[%s][dev %d]Get Latest RA: use last video RA",
                        __FUNCTION__, sensor_dev);
      break;
    }
    case CAMERA_MODE::CamMode_Capture:  // capture
    {
      MTKISPHAL_LOGD_IF(fgLogEn,
                        "[%s][dev %d]Get Latest RA: use last capture RA",
                        __FUNCTION__, sensor_dev);

      break;
    }
    default: {
      MTKISPHAL_LOGD_IF(fgLogEn,
                        "[%s][dev %d]camera_mode(%d)is not designed!\n",
                        __FUNCTION__, camera_mode, sensor_dev);
      return rto;
      break;
    }
  }

  if (*total_RA_num_frames_ > 0) {
    int idx = *total_RA_num_frames_ % MAX_RA_BUF;
    idx = (idx - 1) < 0 ? MAX_RA_BUF - 1 : idx - 1;

    rto = RA_Buffer_common[Get_RA_buf_index(camera_mode, sensor_dev, idx)];
    MTKISPHAL_LOGD_IF(fgLogEn,
                      "[%s]RA_Buffer_[%d](%.3f), total_RA_num_frames_(%d)\n",
                      __FUNCTION__, idx, rto, *total_RA_num_frames_);
  } else {
    rto = 32;
    MTKISPHAL_LOGD_IF(fgLogEn, "[%s]total_RA_num_frames_ = 0. Use RA = 32\n",
                      __FUNCTION__);
  }

  return rto;
}

void FW_RA::RA_init(unsigned int RA_init_mode,
                    IMGSENSOR_SENSOR_IDX sensor_dev,
                    CAMERA_MODE camera_mode) {
  // init buffer
  if (RA_init_mode > 0) {
    // CamMode_Preview = 0, CamMode_Video = 1, CamMode_Capture = 2,
    // 1 : pre, 2 : vid, 3 : cap
    switch (RA_init_mode) {
      case 1: {
        for (int i = 0; i < MAX_RA_BUF; i++) {
          RA_Buffer_common[Get_RA_buf_index(CamMode_Preview, sensor_dev, i)] =
              0;
          total_RA_num_frames_common[Get_total_RA_num_index(CamMode_Preview,
                                                            sensor_dev)] = 0;
        }
        MTKISPHAL_LOGD_IF(fgLogEn,
                          "[%s][dev:%d,cam_mode:%d]Init Preview RA Buffer.\n",
                          __FUNCTION__, sensor_dev, camera_mode);
        break;
      }
      case 2: {
        for (int i = 0; i < MAX_RA_BUF; i++) {
          RA_Buffer_common[Get_RA_buf_index(CamMode_Video, sensor_dev, i)] = 0;
          total_RA_num_frames_common[Get_total_RA_num_index(CamMode_Video,
                                                            sensor_dev)] = 0;
        }
        MTKISPHAL_LOGD_IF(fgLogEn,
                          "[%s][dev:%d,cam_mode:%d]Init Video RA Buffer.\n",
                          __FUNCTION__, sensor_dev, camera_mode);
        break;
      }
      case 3: {
        for (int i = 0; i < MAX_RA_BUF; i++) {
          RA_Buffer_common[Get_RA_buf_index(CamMode_Capture, sensor_dev, i)] =
              0;
          total_RA_num_frames_common[Get_total_RA_num_index(CamMode_Capture,
                                                            sensor_dev)] = 0;
        }
        MTKISPHAL_LOGD_IF(fgLogEn,
                          "[%s][dev:%d,cam_mode:%d]Init Capture RA Buffer.\n",
                          __FUNCTION__, sensor_dev, camera_mode);
        break;
      }
      default:
        break;
    }
  }
}
int FW_RA::Get_total_RA_num_index(CAMERA_MODE camera_mode,
                                  IMGSENSOR_SENSOR_IDX sensor_dev) {
  return sensor_dev * MAX_CAM_MODE + camera_mode;
}

int FW_RA::Get_RA_buf_index(CAMERA_MODE camera_mode,
                            IMGSENSOR_SENSOR_IDX sensor_dev,
                            int num) {
  return sensor_dev * MAX_RA_BUF * MAX_CAM_MODE + camera_mode * MAX_RA_BUF +
         num;
}

int FW_RA::Get_RA_buf_num(CAMERA_MODE camera_mode,
                          IMGSENSOR_SENSOR_IDX sensor_dev) {
  // num < MAX_BUF
  return (total_RA_num_frames_common[Get_total_RA_num_index(camera_mode,
                                                            sensor_dev)] %
          MAX_RA_BUF);
}

void FW_RA::Update_RA_buf(const double rto,
                          CAMERA_MODE camera_mode,
                          IMGSENSOR_SENSOR_IDX sensor_dev,
                          int num) {
  RA_Buffer_common[Get_RA_buf_index(camera_mode, sensor_dev, num)] = rto;
  MTKISPHAL_LOGD_IF(
      fgLogEn, "[%s]RA[%d(dev:%d,cam_mode:%d)](%.3f)\n", __FUNCTION__,
      Get_RA_buf_index(camera_mode, sensor_dev, num), sensor_dev, camera_mode,
      RA_Buffer_common[Get_RA_buf_index(camera_mode, sensor_dev, num)]);
}

void FW_RA::Update_total_RA_num(CAMERA_MODE camera_mode,
                                IMGSENSOR_SENSOR_IDX sensor_dev) {
  total_RA_num_frames_common[Get_total_RA_num_index(camera_mode, sensor_dev)]++;
  MTKISPHAL_LOGD_IF(
      fgLogEn, "[%s]total_RA_num_frames_[%d(dev:%d,cam_mode:%d)](%d)\n",
      __FUNCTION__, Get_total_RA_num_index(camera_mode, sensor_dev), sensor_dev,
      camera_mode, total_RA_num_frames_common[Get_total_RA_num_index(
                       camera_mode, sensor_dev)]);
}

double FW_RA::professional_RA_smooth_and_update_buf(
    const double rto,
    const unsigned int RA_incremental_step,
    const unsigned int sensor_dev) {
  // record current iso in ISO buffer
  int idx = 0;
  int* total_RA_num_frames_ = NULL;
  double prev_rto = 16.0;      // init prev_rto
  double smoothed_rto = 16.0;  // init Rto
  double* RA_Buffer_ = NULL;

  total_RA_num_frames_ = &professional_total_RA_num_frames_common[sensor_dev];
  RA_Buffer_ = &professional_RA_Buffer_common[sensor_dev * MAX_RA_BUF];

  MTKISPHAL_LOGD_IF(fgLogEn, "[%s]Professional total_RA_num_frames_(%d)\n",
                    __FUNCTION__, *total_RA_num_frames_);

  int buffer_num =
      (MAX_RA_BUF > *total_RA_num_frames_) ? *total_RA_num_frames_ : MAX_RA_BUF;

  for (int i = 0; i < buffer_num; i++) {
    MTKISPHAL_LOGD_IF(fgLogEn, "[%s]Professional RA = %d(%.3f)\n", __FUNCTION__,
                      i, RA_Buffer_[i]);
  }

  idx = (*total_RA_num_frames_) % MAX_RA_BUF;

  if (RA_incremental_step > 0 && RA_incremental_step <= 255) {
    double ra_step = RA_incremental_step / 255.0 * 32.0;

    if (*total_RA_num_frames_ == 0) {
      smoothed_rto = rto;
      MTKISPHAL_LOGD_IF(fgLogEn,
                        "[%s][Professional RA smooth disabled]rto(%.3f)\n",
                        __FUNCTION__, smoothed_rto);
    } else {
      // Obtain previous RA and ISO
      int prev_frame = idx - 1;
      if (prev_frame < 0)
        prev_frame = MAX_RA_BUF - 1;
      // for(int i = 0; i < prev_frame; i++) printf("RA[%d] = %d", i,
      // RA_Buffer_[i]);

      prev_rto = *(RA_Buffer_ + prev_frame);

      if (prev_rto > 32) {
        MTKISPHAL_LOGD_IF(
            fgLogEn,
            "[%s][Professional RA smooth incorrect]previous rto(%.3f)\n",
            __FUNCTION__, prev_rto);
        prev_rto = 32;
      } else if (prev_rto < 0) {
        MTKISPHAL_LOGD_IF(
            fgLogEn,
            "[%s][Professional RA smooth incorrect]previous rto(%.3f)\n",
            __FUNCTION__, prev_rto);
        prev_rto = 0;
      }

      // incremental smoothed
      if (rto == prev_rto) {
        smoothed_rto = rto;
      } else if (rto > prev_rto) {
        smoothed_rto =
            prev_rto +
            ((ra_step < (rto - prev_rto)) ? ra_step : (rto - prev_rto));
      } else if (rto < prev_rto) {
        smoothed_rto =
            prev_rto -
            ((ra_step < (prev_rto - rto)) ? ra_step : (prev_rto - rto));
      }
      MTKISPHAL_LOGD_IF(
          fgLogEn,
          "[%s][Professional RA smooth enabled]frm(%d),orig rto (%.3f), "
          "prev_rto(%.3f),RA_incremental_step(%d),RA step(%.3f), "
          "smoothed ratio(%.3f)\n",
          __FUNCTION__, *total_RA_num_frames_, rto, prev_rto,
          RA_incremental_step, ra_step, smoothed_rto);
    }
  } else {
    MTKISPHAL_LOGD_IF(
        fgLogEn,
        "[%s][Professional RA smooth disabled][frm idx(%d)] orig rto (%.3f), "
        "prev_rto(%.3f),RA_incremental_step(%d), smoothed ratio(%.3f)\n",
        __FUNCTION__, *total_RA_num_frames_, rto, prev_rto, RA_incremental_step,
        smoothed_rto);
    smoothed_rto = rto;
  }

  // update buffer
  professional_total_RA_num_frames_common[sensor_dev]++;
  professional_RA_Buffer_common[sensor_dev * MAX_RA_BUF + idx] = smoothed_rto;

  return smoothed_rto;
}
double FW_RA::RA_smooth_and_update_buf(const double rto,
                                       const unsigned int RA_incremental_step,
                                       CAMERA_MODE camera_mode,
                                       IMGSENSOR_SENSOR_IDX sensor_dev) {
  // record current iso in ISO buffer
  int idx = 0;
  int* total_RA_num_frames_ = NULL;
  double prev_rto = 16.0;      // init prev_rto
  double smoothed_rto = 16.0;  // init Rto
  double* RA_Buffer_ = NULL;

  total_RA_num_frames_ = total_RA_num_frames_common +
                         Get_total_RA_num_index(camera_mode, sensor_dev);
  RA_Buffer_ = RA_Buffer_common + Get_RA_buf_index(camera_mode, sensor_dev, 0);

  MTKISPHAL_LOGD_IF(
      fgLogEn, "[%s][dev:%d,cam_mode:%d]total_RA_num_frames_(%d)\n",
      __FUNCTION__, sensor_dev, camera_mode, *total_RA_num_frames_);

  int buffer_num =
      (MAX_RA_BUF > *total_RA_num_frames_) ? *total_RA_num_frames_ : MAX_RA_BUF;

  for (int i = 0; i < buffer_num; i++) {
    MTKISPHAL_LOGD_IF(fgLogEn, "[%s][dev:%d,cam_mode:%d]RA%d(%.3f)\n",
                      __FUNCTION__, sensor_dev, camera_mode, i, RA_Buffer_[i]);
  }

  idx = (*total_RA_num_frames_) % MAX_RA_BUF;

  if (RA_incremental_step > 0 && RA_incremental_step <= 255) {
    double ra_step = RA_incremental_step / 255.0 * 32.0;

    if (*total_RA_num_frames_ == 0) {
      smoothed_rto = rto;
      MTKISPHAL_LOGD_IF(fgLogEn, "[%s][RA smooth disabled]rto(%.3f)\n",
                        __FUNCTION__, smoothed_rto);
    } else {
      // Obtain previous RA and ISO
      int prev_frame = idx - 1;
      if (prev_frame < 0)
        prev_frame = MAX_RA_BUF - 1;
      // for(int i = 0; i < prev_frame; i++) printf("RA[%d] = %d", i,
      // RA_Buffer_[i]);

      prev_rto = RA_Buffer_[prev_frame];

      if (prev_rto > 32) {
        MTKISPHAL_LOGD_IF(fgLogEn,
                          "[%s][RA smooth incorrect]previous rto(%.3f)\n",
                          __FUNCTION__, prev_rto);
        prev_rto = 32;
      } else if (prev_rto < 0) {
        MTKISPHAL_LOGD_IF(fgLogEn,
                          "[%s][RA smooth incorrect]previous rto(%.3f)\n",
                          __FUNCTION__, prev_rto);
        prev_rto = 0;
      }

      // incremental smoothed
      if (rto == prev_rto) {
        smoothed_rto = rto;
      } else if (rto > prev_rto) {
        smoothed_rto =
            prev_rto +
            ((ra_step < (rto - prev_rto)) ? ra_step : (rto - prev_rto));
      } else if (rto < prev_rto) {
        smoothed_rto =
            prev_rto -
            ((ra_step < (prev_rto - rto)) ? ra_step : (prev_rto - rto));
      }
      MTKISPHAL_LOGD_IF(fgLogEn,
                        "[%s][RA smooth enabled]frm(%d),orig rto (%.3f), "
                        "prev_rto(%.3f),RA_incremental_step(%d),RA step(%.3f), "
                        "smoothed ratio(%.3f)\n",
                        __FUNCTION__, *total_RA_num_frames_, rto, prev_rto,
                        RA_incremental_step, ra_step, smoothed_rto);
    }
  } else {
    MTKISPHAL_LOGD_IF(
        fgLogEn,
        "[%s][RA smooth disabled][frm idx(%d)] orig rto (%.3f), "
        "prev_rto(%.3f),RA_incremental_step(%d), smoothed ratio(%.3f)\n",
        __FUNCTION__, *total_RA_num_frames_, rto, prev_rto, RA_incremental_step,
        smoothed_rto);
    smoothed_rto = rto;
  }

  // update buffer
  Update_RA_buf(smoothed_rto, camera_mode, sensor_dev, idx);
  Update_total_RA_num(camera_mode, sensor_dev);

  return smoothed_rto;
}

int FW_RA::ratioMappingByEV(unsigned int i4Rto, double i4EV) {
#define LERP(x, lo_x, lo_y, hi_x, hi_y) \
  (((hi_x) - (x)) * (lo_y) + ((x) - (lo_x)) * (hi_y)) / ((hi_x) - (lo_x))

#define kMappingTableSize (CRTL_PNTS)
  double adTBL_EV[kMappingTableSize] = {0.0};
  double fTBL_RA[kMappingTableSize] = {0.0};

  static const double adTBL_EV_default[kMappingTableSize] = {-8, -7, -6, -5, -4,
                                                             -2, -1, 0,  1,  2};
  static const double fTBL_RA_default[kMappingTableSize] = {
      0, 0, 0, 0, 0, 0.2, 0.35, 0.5, 0.8, 1};

  memcpy(adTBL_EV, adTBL_EV_default, sizeof(double) * kMappingTableSize);
  memcpy(fTBL_RA, fTBL_RA_default, sizeof(double) * kMappingTableSize);

  int i = 0;
  double final_fTBL_RA = 1;

  if (i4EV < adTBL_EV[0]) {
    final_fTBL_RA = fTBL_RA[0];
  } else if (i4EV >= adTBL_EV[CRTL_PNTS - 1]) {
    final_fTBL_RA = fTBL_RA[CRTL_PNTS - 1];
  } else {
    for (i = 1; i < kMappingTableSize - 1; ++i) {
      // i = max index when all other i4EV >= adTBL_EV[i]
      if (i4EV < adTBL_EV[i])
        break;
    }
    final_fTBL_RA =
        LERP((double)i4EV, (double)adTBL_EV[i - 1], (double)fTBL_RA[i - 1],
             (double)adTBL_EV[i], (double)fTBL_RA[i]);
  }

  return static_cast<int>((static_cast<double>(i4Rto)) * final_fTBL_RA);
}

void FW_RA::printf_info(EXIF_MODE exif_mode,
                        FW_RA_INPUT_INFO_T isp_info,
                        isp_fwra_out ra_result,
                        IMGSENSOR_SENSOR_IDX sensor_dev,
                        CAMERA_MODE camera_mode,
                        bool vra_en) {
  MTKISPHAL_LOGD_IF(
      fgLogEn,
      "[EV param]ATMs_index(%d), AE_force_lock(%d), is_flash(%d), "
      "super_night_en(%d), camera_mode(%d), ev(%d)\n",
      isp_info.ATMs_index, isp_info.AE_force_lock, isp_info.is_flash,
      isp_info.super_night_en, isp_info.camera_mode, isp_info.ev);

  if (exif_mode == EXIF_LVRA_MODE) {
    MTKISPHAL_LOGD_IF(
        fgLogEn,
        "[ATMs][lv]aelock(%d), supernightramode(%d), flashramode(%d), "
        "raskipnframes(%d), rafix(%d), rakeeplastframe(%d)\n",
        isp_info.lv_inerp_setting.FW_RA_AElock,
        isp_info.lv_inerp_setting.FW_RA_SupernightRAMode,
        isp_info.lv_inerp_setting.FW_RA_FlashRAMode,
        isp_info.lv_inerp_setting.FW_RA_RASkipNFrames,
        isp_info.lv_inerp_setting.FW_RA_RAfix,
        isp_info.lv_inerp_setting.FW_RA_RAKeepLastFrame);
    MTKISPHAL_LOGD_IF(fgLogEn,
                      "lv_ra_en(%d), ra_incremental_step(%d), "
                      "rasmoothkernel(%d), init_mode(%d), rto(%d)\n",
                      isp_info.lv_inerp_setting.FW_RA_LV_RA_en,
                      isp_info.lv_inerp_setting.FW_RA_RA_incremental_step,
                      isp_info.lv_inerp_setting.FW_RA_RASmoothKernel,
                      isp_info.lv_inerp_setting.FW_RA_init_mode,
                      isp_info.lv_inerp_setting.FW_RA_rto);
  } else {
    MTKISPHAL_LOGD_IF(
        fgLogEn,
        "[ATMs][iso]aelock(%d), supernightramode(%d), flashramode(%d), "
        "raskipnframes(%d), rafix(%d), rakeeplastframe(%d)\n",
        isp_info.iso_inerp_setting.FW_RA_AElock,
        isp_info.iso_inerp_setting.FW_RA_SupernightRAMode,
        isp_info.iso_inerp_setting.FW_RA_FlashRAMode,
        isp_info.iso_inerp_setting.FW_RA_RASkipNFrames,
        isp_info.iso_inerp_setting.FW_RA_RAfix,
        isp_info.iso_inerp_setting.FW_RA_RAKeepLastFrame);
    MTKISPHAL_LOGD_IF(fgLogEn,
                      "lv_ra_en(%d), ra_incremental_step(%d), "
                      "rasmoothkernel(%d), init_mode(%d), rto(%d)\n",
                      isp_info.iso_inerp_setting.FW_RA_LV_RA_en,
                      isp_info.iso_inerp_setting.FW_RA_RA_incremental_step,
                      isp_info.iso_inerp_setting.FW_RA_RASmoothKernel,
                      isp_info.iso_inerp_setting.FW_RA_init_mode,
                      isp_info.iso_inerp_setting.FW_RA_rto);
  }

  MTKISPHAL_LOGD_IF(
      fgLogEn,
      "[FRAME[buf idx:%d]:%d]dev(%d)camera_mode(%d)vra(%d)HWRA(%d)SWRA(%d)\n",
      Get_total_RA_num_index(camera_mode, sensor_dev),
      total_RA_num_frames_common[Get_total_RA_num_index(camera_mode,
                                                        sensor_dev)],
      sensor_dev, isp_info.camera_mode, vra_en, ra_result.hw_ra_val,
      ra_result.sw_ra_val);
}

void FW_RA::check_framecnt() {
  for (int sensor_dev = 0; sensor_dev < MAX_DEV; sensor_dev++) {
    for (int camera_mode = 0; camera_mode < MAX_CAM_MODE; camera_mode++) {
      if (total_RA_num_frames_common[sensor_dev * MAX_CAM_MODE + camera_mode] >
          65535)
        total_RA_num_frames_common[sensor_dev * MAX_CAM_MODE + camera_mode] = 0;
      else if (total_RA_num_frames_common[sensor_dev * MAX_CAM_MODE +
                                          camera_mode] < 0)
        total_RA_num_frames_common[sensor_dev * MAX_CAM_MODE + camera_mode] = 0;
    }
  }
}
