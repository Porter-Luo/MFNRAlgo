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
/* MediaTek Inc. (C) 2010. All rights reserved.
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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION,
TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE
LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "test_metadata"

#include <common/include/Log.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/metastore/IMetadataProvider.h>
#include "../Hal3AFlowCtrl/v1.0/metadata_helper/MetadataHelper.h"

using mtk::hal3a::v1_0::mtk_hal3a_metaset;
using mtk::hal3a::v1_0::mtk_hal3a_perfrminfo;
using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_3a_result;
using mtk::hal3a::mtk_3a_setup_info;
using mtk::hal3a::MetadataHelper;
using mtk::hal3a::UPDATE_ENTRY_SINGLE;

using NSCam::IHalSensor;
using NSCam::IHalSensorList;
using NSCam::IHalLogicalDeviceList;
using NSCam::IMetadata;
using NSCam::IMetadataProvider;

IHalSensor* gSensorHalObj = 0;
static int32_t gSensorId = 0;

void prepareSensor() {
  MTKAAA_LOGD("MAKE_HalSensorList\n");
  IHalSensorList* const pHalSensorList = IHalSensorList::get();
  pHalSensorList->searchSensors();
  MTKAAA_LOGD("MAKE_HalLogicalDeviceList\n");
  IHalLogicalDeviceList* const pLogicalDeviceList = MAKE_HalLogicalDeviceList();
  pLogicalDeviceList->searchDevices();

  gSensorHalObj = pHalSensorList->createSensor("tester", gSensorId);
  uint32_t sensorArray[1] = {(uint32_t)gSensorId};
  gSensorHalObj->powerOn("tester", 1, &sensorArray[0]);
}

void closeSensor() {
  uint32_t sensorArray[1] = {(uint32_t)gSensorId};
  gSensorHalObj->powerOff("tester", 1, &sensorArray[0]);
  gSensorHalObj->destroyInstance("tester");
  gSensorHalObj = NULL;
}

/*******************************************************************************
*  Main Function
********************************************************************************/
int main(int argc, char** argv) {
  printf("start\n");
  MetadataHelper r_meta_helper;
  IMetadata r_static_meta;

  mtk_hal3a_metaset r_input_metaset;
  mtk_hal3a_metaset r_output_metaset;
  mtk_3a_param r_output_param;

  // common tag
  uint8_t control_mode = 2;
  uint8_t scene_mode = 2;
  uint8_t capture_intent = 2;
  // ae tag
  uint8_t ae_lock = 1;
  uint8_t ae_mode = 2;
  uint8_t ae_precap_trigger = 2;
  uint8_t ae_anti_banding_mode = 2;
  int64_t sensor_frame_duration = 60;
  int64_t sensor_exposure = 15000;
  int32_t sensor_sensitivity = 150;
  int32_t ae_exp_index = 1;
  int32_t ae_min_fps = 15;
  int32_t ae_max_fps = 15;
  uint8_t black_level_lock = 1;
  // awb tag
  uint8_t awb_lock = 1;
  uint8_t awb_mode = 2;
  uint8_t color_correct_mode;
  float color_correct_gain[4];
  float color_correct_mat[9];
  // af tag
  uint8_t af_mode = 1;
  uint8_t af_trigger = 2;
  float af_focus_distance = 3;
  // flash
  uint8_t strobe_mode = 3;
  // shading
  uint8_t shading_mode = 2;
  uint8_t shadingmap_mode = 2;
  uint8_t tonemap_mode = 2;

  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_CONTROL_MODE, control_mode);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_CONTROL_SCENE_MODE,
                      scene_mode);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_CONTROL_CAPTURE_INTENT,
                      capture_intent);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_CONTROL_AE_LOCK, ae_lock);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_CONTROL_AE_MODE, ae_mode);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta,
                      MTK_CONTROL_AE_PRECAPTURE_TRIGGER, ae_precap_trigger);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_CONTROL_AE_ANTIBANDING_MODE,
                      ae_anti_banding_mode);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_SENSOR_FRAME_DURATION,
                      sensor_frame_duration);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_SENSOR_EXPOSURE_TIME,
                      sensor_exposure);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_SENSOR_SENSITIVITY,
                      sensor_sensitivity);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta,
                      MTK_CONTROL_AE_EXPOSURE_COMPENSATION, ae_exp_index);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_BLACK_LEVEL_LOCK,
                      black_level_lock);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_CONTROL_AWB_LOCK, awb_lock);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_CONTROL_AWB_MODE, awb_mode);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_CONTROL_AF_MODE, af_mode);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_CONTROL_AF_TRIGGER,
                      af_trigger);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_LENS_FOCUS_DISTANCE,
                      af_focus_distance);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_FLASH_MODE, strobe_mode);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_SHADING_MODE, shading_mode);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta,
                      MTK_STATISTICS_LENS_SHADING_MAP_MODE, shadingmap_mode);
  UPDATE_ENTRY_SINGLE(&r_input_metaset.appMeta, MTK_TONEMAP_MODE, tonemap_mode);

  MTKAAA_LOGD("open sensor\n");
  prepareSensor();

  MTKAAA_LOGD("create IMetadataProvider\n");
  android::sp<IMetadataProvider> pMetadataProvider =
      IMetadataProvider::create(gSensorId);
  MTKAAA_LOGD("create IMetadataProvider(%p)\n", pMetadataProvider.get());

  if (pMetadataProvider.get()) {
    r_static_meta = pMetadataProvider->getMtkStaticCharacteristics();

    mtk_3a_setup_info r_3a_setup_info(0, 0, 1000, 1000);
    r_meta_helper.setupStaticMeta(r_3a_setup_info, r_static_meta);
    MTKAAA_LOGD("get static metadata\n");
  }

  r_meta_helper.convertToRequest(r_input_metaset, &r_output_metaset,
                                 &r_output_param);

  mtk_3a_result result;
  r_meta_helper.convertToMetaset(result, &r_output_metaset);

  /**************************************************
   *            Print log
   **************************************************/
  char ae_debug_log[200];
  int32_t ae_debug_length = snprintf(
      ae_debug_log, sizeof(ae_debug_log),
      "AE(L:%d,M:%d,R:%d/%d/%d/%d/"
      "%d,Trig:%d,E:%lld,S:%d,D:%d,Idx:%d,Step:%d,Fps:%d/%d)",
      r_output_param.ae_lock, r_output_param.ae_mode,
      r_output_param.ae_region.count, r_output_param.ae_region.areas[0].left,
      r_output_param.ae_region.areas[0].top,
      r_output_param.ae_region.areas[0].right,
      r_output_param.ae_region.areas[0].bottom,
      r_output_param.ae_precap_trigger, r_output_param.sensor_exposure,
      r_output_param.sensor_sensitivity, r_output_param.sensor_frame_duration,
      r_output_param.ae_exp_index, r_output_param.ae_exp_step,
      r_output_param.ae_min_fps, r_output_param.ae_max_fps);

  char af_debug_log[200];
  int32_t af_debug_length = snprintf(
      af_debug_log, sizeof(af_debug_log),
      "AF(M:%d,R:%d/%d/%d/%d/%d,Trig:%d,Dst:%f)", r_output_param.af_mode,
      r_output_param.af_region.count, r_output_param.af_region.areas[0].left,
      r_output_param.af_region.areas[0].top,
      r_output_param.af_region.areas[0].right,
      r_output_param.af_region.areas[0].bottom, r_output_param.af_trigger,
      r_output_param.af_focus_distance);

  char awb_debug_log[200];
  int32_t awb_debug_length = snprintf(
      awb_debug_log, sizeof(awb_debug_log),
      "AWB(L:%d,M:%d,CCM:%d,CCG:%f/%f/%f/%f,CCMat:%f/%f/%f/%f/%f/%f/%f/%f/%f)",
      r_output_param.awb_lock, r_output_param.awb_mode,
      r_output_param.color_correct_mode, r_output_param.color_correct_gain[0],
      r_output_param.color_correct_gain[1],
      r_output_param.color_correct_gain[2],
      r_output_param.color_correct_gain[3], r_output_param.color_correct_mat[0],
      r_output_param.color_correct_mat[1], r_output_param.color_correct_mat[2],
      r_output_param.color_correct_mat[3], r_output_param.color_correct_mat[4],
      r_output_param.color_correct_mat[5], r_output_param.color_correct_mat[6],
      r_output_param.color_correct_mat[7], r_output_param.color_correct_mat[8]);

  char common_debug_log[200];
  int32_t common_debug_length = snprintf(
      common_debug_log, sizeof(common_debug_log),
      "CMN(Req:%d,Repeat:%d,Exif:%d,Zoom:%d,Dummy:%d/%d/%d,Crop:%d/%d/%d/"
      "%d,CropN:%d/%d/%d/%d)",
      r_output_param.request_id, r_output_param.repeat_tag,
      r_output_param.get_exif, r_output_param.zoom_ratio, r_input_metaset.dummy,
      r_output_param.dummy_before_capture, r_output_param.dummy_after_capture,
      r_output_param.prv_crop_region.left, r_output_param.prv_crop_region.top,
      r_output_param.prv_crop_region.right,
      r_output_param.prv_crop_region.bottom,
      r_output_param.prv_crop_normalize_region.left,
      r_output_param.prv_crop_normalize_region.top,
      r_output_param.prv_crop_normalize_region.right,
      r_output_param.prv_crop_normalize_region.bottom);

  MTKAAA_LOGD("[%s] %s %s %s %s", __FUNCTION__, common_debug_log, ae_debug_log,
              af_debug_log, awb_debug_log);

  closeSensor();
  MTKAAA_LOGD("close sensor\n");

  printf("end\n");
  return 0;
}
