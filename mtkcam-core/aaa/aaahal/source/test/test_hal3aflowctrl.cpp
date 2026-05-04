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
#define LOG_TAG "test_hal3aflowctrl"

#include <cutils/properties.h>
#include <memory>

#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AFlowCtrl.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-core/aaa/aaahal/source/Hal3A/utils/property_utils.h"
#include "mtkcam-android/utils/LogicalCam/IHalLogicalDeviceList.h"
#include "v1.0/metadata_helper/MetadataHelper.h"
#include "common/include/Log.h"

using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_3a_result;
using mtk::hal3a::v1_0::mtk_hal3a_config;
using mtk::hal3a::v1_0::mtk_hal3a_metaset;
using mtk::hal3a::v1_0::mtk_hal3a_setting;
using mtk::hal3a::v1_0::mtk_hal3a_sof_info;

using mtk::hal3a::IHal3ACb;
using mtk::hal3a::IHal3AFlowCtrl;
using mtk::hal3a::IPeripheralController;

using mtk::hal3a::mtk_3a_setup_info;
using mtk::hal3a::QUERY_ENTRY_SINGLE;
using mtk::hal3a::UPDATE_ENTRY_SINGLE;

using NSCam::IHalLogicalDeviceList;
using NSCam::IHalSensor;
using NSCam::IHalSensorList;
using NSCam::IMetadata;

IHalSensor* gSensorHalObj = 0;
static int32_t gSensorId = 0;
std::shared_ptr<IHal3AFlowCtrl> m_hal3a_flow;

// input
mtk_hal3a_metaset m_trig_with_preflash_metaset;
mtk_hal3a_metaset m_trig_with_torch_metaset;
mtk_hal3a_metaset m_ae_trig_metaset;
mtk_hal3a_metaset m_af_trig_metaset;
mtk_hal3a_metaset m_capture_metaset;
mtk_hal3a_metaset m_default_metaset;
mtk_cam_uapi_meta_raw_stats_0 m_stt_buffer;
mtk_cam_uapi_meta_raw_stats_1 m_af_buffer;
mtk_cam_uapi_meta_raw_stats_0* m_p_stt_buffer = nullptr;
mtk_cam_uapi_meta_raw_stats_1* m_p_af_buffer = nullptr;

// output
mtk_hal3a_setting m_output_setting;
mtk_hal3a_metaset m_output_metaset;

class Hal3ACbImp : public IHal3ACb {
 public:
  Hal3ACbImp() = default;
  virtual ~Hal3ACbImp() = default;

  virtual void doNotifyCb(IHal3ACb::ECb_T eId,
                          intptr_t i4Arg1,
                          intptr_t i4Arg2,
                          intptr_t i4Arg3);
};

void Hal3ACbImp::doNotifyCb(IHal3ACb::ECb_T eId,
                            intptr_t i4Arg1,
                            intptr_t i4Arg2,
                            intptr_t i4Arg3) {
  switch (eId) {
    case IHal3ACb::eID_NOTIFY_3A_FINISH:
      MTKAAA_LOGD("eID_NOTIFY_3A_FINISH : %d", i4Arg1, i4Arg2, i4Arg3);
      break;
    case IHal3ACb::eID_NOTIFY_AF_FINISH:
      MTKAAA_LOGD("eID_NOTIFY_AF_FINISH : %d", i4Arg1, i4Arg2, i4Arg3);
      break;
  }
  return;
}

void prepareInput() {
  // default
  UPDATE_ENTRY_SINGLE(&m_default_metaset.appMeta, MTK_CONTROL_AE_MODE,
                      (uint8_t)MTK_CONTROL_AE_MODE_ON_AUTO_FLASH);
  UPDATE_ENTRY_SINGLE(&m_default_metaset.appMeta, MTK_FLASH_MODE,
                      (uint8_t)MTK_FLASH_MODE_OFF);
  UPDATE_ENTRY_SINGLE(&m_default_metaset.appMeta, MTK_FLASH_MODE,
                      (uint8_t)MTK_FLASH_MODE_OFF);
  UPDATE_ENTRY_SINGLE(&m_default_metaset.appMeta, MTK_CONTROL_CAPTURE_INTENT,
                      (uint8_t)MTK_CONTROL_CAPTURE_INTENT_PREVIEW);

  // ae trigger
  UPDATE_ENTRY_SINGLE(&m_ae_trig_metaset.appMeta,
                      MTK_CONTROL_AE_PRECAPTURE_TRIGGER,
                      (uint8_t)MTK_CONTROL_AE_PRECAPTURE_TRIGGER_START);

  // af trigger
  UPDATE_ENTRY_SINGLE(&m_af_trig_metaset.appMeta, MTK_CONTROL_AF_TRIGGER,
                      (uint8_t)MTK_CONTROL_AF_TRIGGER_START);

  // ae af trigger with pre-flash
  UPDATE_ENTRY_SINGLE(&m_trig_with_preflash_metaset.appMeta,
                      MTK_CONTROL_AE_MODE,
                      (uint8_t)MTK_CONTROL_AE_MODE_ON_ALWAYS_FLASH);
  UPDATE_ENTRY_SINGLE(&m_trig_with_preflash_metaset.appMeta,
                      MTK_CONTROL_AE_PRECAPTURE_TRIGGER,
                      (uint8_t)MTK_CONTROL_AE_PRECAPTURE_TRIGGER_START);
  UPDATE_ENTRY_SINGLE(&m_trig_with_preflash_metaset.appMeta,
                      MTK_CONTROL_AF_TRIGGER,
                      (uint8_t)MTK_CONTROL_AF_TRIGGER_START);

  // ae af trigger with torch
  UPDATE_ENTRY_SINGLE(&m_trig_with_torch_metaset.appMeta, MTK_CONTROL_AE_MODE,
                      (uint8_t)MTK_CONTROL_AE_MODE_ON);
  UPDATE_ENTRY_SINGLE(&m_trig_with_torch_metaset.appMeta,
                      MTK_CONTROL_AE_PRECAPTURE_TRIGGER,
                      (uint8_t)MTK_CONTROL_AE_PRECAPTURE_TRIGGER_START);
  UPDATE_ENTRY_SINGLE(&m_trig_with_torch_metaset.appMeta,
                      MTK_CONTROL_AF_TRIGGER,
                      (uint8_t)MTK_CONTROL_AF_TRIGGER_START);
  UPDATE_ENTRY_SINGLE(&m_trig_with_torch_metaset.appMeta, MTK_FLASH_MODE,
                      (uint8_t)MTK_FLASH_MODE_TORCH);

  // capture with flash
  UPDATE_ENTRY_SINGLE(&m_capture_metaset.appMeta, MTK_CONTROL_CAPTURE_INTENT,
                      (uint8_t)MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE);
  UPDATE_ENTRY_SINGLE(&m_capture_metaset.appMeta, MTK_CONTROL_AE_MODE,
                      (uint8_t)MTK_CONTROL_AE_MODE_ON);
  UPDATE_ENTRY_SINGLE(&m_capture_metaset.appMeta, MTK_FLASH_MODE,
                      (uint8_t)MTK_FLASH_MODE_SINGLE);
}

void testPreviewFlow() {
  MTKAAA_LOGD("[%s] + \n", __FUNCTION__);

  MTKAAA_LOGD("VSirq\n");
  // AE trigger
  m_hal3a_flow->setControl(0, m_ae_trig_metaset);
  m_hal3a_flow->setSttBuffer(1, m_p_stt_buffer);
  m_hal3a_flow->setSttBuffer(1, m_p_af_buffer);
  usleep(1000);
  m_hal3a_flow->getSetting(0, &m_output_setting);
  m_hal3a_flow->getResult(0, &m_output_metaset);
  usleep(33000);

  MTKAAA_LOGD("VSirq\n");
  // AE trigger
  m_hal3a_flow->setControl(1, m_af_trig_metaset);
  m_hal3a_flow->setSttBuffer(1, m_p_stt_buffer);
  m_hal3a_flow->setSttBuffer(1, m_p_af_buffer);
  usleep(1000);
  m_hal3a_flow->getSetting(1, &m_output_setting);
  m_hal3a_flow->getResult(1, &m_output_metaset);
  usleep(33000);

  uint64_t stats_number = 0;
  // AE,AF converge
  for (int i = 2; i <= 201; i++) {
    MTKAAA_LOGD("VSirq\n");
    m_hal3a_flow->setControl(i, m_default_metaset);
    stats_number = (i > 3) ? (i - 3) : 1;
    m_hal3a_flow->setSttBuffer(stats_number, m_p_stt_buffer);
    m_hal3a_flow->setSttBuffer(stats_number, m_p_af_buffer);
    usleep(1000);
    m_hal3a_flow->getSetting(i, &m_output_setting);
    m_hal3a_flow->getResult(i, &m_output_metaset);
    usleep(33000);
  }

  MTKAAA_LOGD("[%s] - \n", __FUNCTION__);
}

void testCaptureFlow() {
  MTKAAA_LOGD("[%s] + \n", __FUNCTION__);
  for (int i = 0; i < 4; i++) {
    MTKAAA_LOGD("VSirq\n");
    m_hal3a_flow->setControl(i, m_default_metaset);
    auto stats_number = (i > 3) ? (i - 3) : 1;
    m_hal3a_flow->setSttBuffer(stats_number, m_p_stt_buffer);
    m_hal3a_flow->setSttBuffer(stats_number, m_p_af_buffer);
    usleep(1000);
    m_hal3a_flow->getSetting(i, &m_output_setting);
    m_hal3a_flow->getResult(i, &m_output_metaset);
    usleep(33000);
  }

  // AE,AF trigger
  MTKAAA_LOGD("VSirq\n");
  m_hal3a_flow->setControl(4, m_trig_with_preflash_metaset);
  m_hal3a_flow->setSttBuffer(1, m_p_stt_buffer);
  m_hal3a_flow->setSttBuffer(1, m_p_af_buffer);
  usleep(1000);
  m_hal3a_flow->getSetting(4, &m_output_setting);
  m_hal3a_flow->getResult(4, &m_output_metaset);
  usleep(33000);
  // Check pre flash state
  {
    uint8_t ae_state = 0;
    uint8_t af_state = 0;
    uint8_t flash_state = 0;
    QUERY_ENTRY_SINGLE(m_output_metaset.appMeta, MTK_CONTROL_AE_STATE,
                       &ae_state);
    QUERY_ENTRY_SINGLE(m_output_metaset.appMeta, MTK_CONTROL_AF_STATE,
                       &af_state);
    QUERY_ENTRY_SINGLE(m_output_metaset.appMeta, MTK_FLASH_STATE, &flash_state);
    MTKAAA_ASSERT(ae_state == MTK_CONTROL_AE_STATE_PRECAPTURE);
    bool af_chk = (af_state == MTK_CONTROL_AF_STATE_ACTIVE_SCAN ||
                   af_state == MTK_CONTROL_AF_STATE_FOCUSED_LOCKED ||
                   af_state == MTK_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED);
    MTKAAA_ASSERT(af_chk);
    MTKAAA_ASSERT(flash_state == MTK_FLASH_STATE_FIRED);
    // check history flash state
    for (int i = 3; i > 1; --i) {
      uint8_t flash_state = 0;
      m_hal3a_flow->getSetting(i, &m_output_setting);
      m_hal3a_flow->getResult(i, &m_output_metaset);
      QUERY_ENTRY_SINGLE(m_output_metaset.appMeta, MTK_FLASH_STATE,
                         &flash_state);
      MTKAAA_ASSERT(flash_state == MTK_FLASH_STATE_PARTIAL);
    }
  }

  // AE,AF converge
  for (int i = 5; i <= 200; i++) {
    MTKAAA_LOGD("VSirq\n");
    m_hal3a_flow->setControl(i, m_default_metaset);
    auto stats_number = (i > 3) ? (i - 3) : 1;
    m_hal3a_flow->setSttBuffer(stats_number, m_p_stt_buffer);
    m_hal3a_flow->setSttBuffer(stats_number, m_p_af_buffer);
    usleep(1000);
    m_hal3a_flow->getSetting(i, &m_output_setting);
    m_hal3a_flow->getResult(i, &m_output_metaset);
    usleep(33000);
    uint8_t ae_state = 0;
    QUERY_ENTRY_SINGLE(m_output_metaset.appMeta, MTK_CONTROL_AE_STATE,
                       &ae_state);
    MTKAAA_ASSERT(ae_state == MTK_CONTROL_AE_STATE_PRECAPTURE);
  }
  // Check converge state
  {
    uint8_t ae_state = 0;
    uint8_t af_state = 0;
    QUERY_ENTRY_SINGLE(m_output_metaset.appMeta, MTK_CONTROL_AE_STATE,
                       &ae_state);
    QUERY_ENTRY_SINGLE(m_output_metaset.appMeta, MTK_CONTROL_AF_STATE,
                       &af_state);
    MTKAAA_ASSERT(ae_state == MTK_CONTROL_AE_STATE_CONVERGED);
    bool af_chk = (af_state == MTK_CONTROL_AF_STATE_FOCUSED_LOCKED ||
                   af_state == MTK_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED);
    MTKAAA_ASSERT(af_chk);
  }

  // capture start
  for (int i = 201; i <= 203; i++) {
    MTKAAA_LOGD("VSirq\n");
    m_hal3a_flow->setControl(i, m_capture_metaset);
    auto stats_number = (i > 3) ? (i - 3) : 1;
    m_hal3a_flow->setSttBuffer(stats_number, m_p_stt_buffer);
    m_hal3a_flow->setSttBuffer(stats_number, m_p_af_buffer);
    usleep(33000);
  }

  // capture end
  for (int i = 204; i <= 206; i++) {
    MTKAAA_LOGD("VSirq\n");
    m_hal3a_flow->setControl(i, m_default_metaset);
    auto stats_number = (i > 3) ? (i - 3) : 1;
    m_hal3a_flow->setSttBuffer(stats_number, m_p_stt_buffer);
    m_hal3a_flow->setSttBuffer(stats_number, m_p_af_buffer);
    usleep(1000);
    m_hal3a_flow->getSetting(i, &m_output_setting);
    m_hal3a_flow->getResult(i, &m_output_metaset);
    usleep(33000);
  }

  // capture reuslt
  for (int i = 201; i <= 203; i++) {
    MTKAAA_LOGD("get capture result (%#x)\n", i);
    m_hal3a_flow->getSetting(i, &m_output_setting);
    m_hal3a_flow->getResult(i, &m_output_metaset);
    // check frame of partial flash
  }

  MTKAAA_LOGD("[%s] - \n", __FUNCTION__);
}

void prepareSensor() {
  MTKAAA_LOGD("MAKE_HalSensorList\n");
  IHalSensorList* const pHalSensorList = IHalSensorList::get();
  pHalSensorList->searchSensors();
  MTKAAA_LOGD("MAKE_HalLogicalDeviceList\n");
  IHalLogicalDeviceList* const pLogicalDeviceList = MAKE_HalLogicalDeviceList();
  pLogicalDeviceList->searchDevices();

  gSensorHalObj = pHalSensorList->createSensor(LOG_TAG, gSensorId);
  uint32_t sensorArray[1] = {(uint32_t)gSensorId};
  gSensorHalObj->powerOn(LOG_TAG, 1, &sensorArray[0]);
}

void closeSensor() {
  uint32_t sensorArray[1] = {(uint32_t)gSensorId};
  gSensorHalObj->powerOff(LOG_TAG, 1, &sensorArray[0]);
  gSensorHalObj->destroyInstance("tester");
  gSensorHalObj = NULL;
}

/*******************************************************************************
 *  Main Function
 ********************************************************************************/
int main(int argc, char** argv) {
  printf("start\n");
  uint32_t sensor_id = 1;
  uint32_t sensor_idx = 0;

  int32_t prop = 0;
  getPropInt("vendor.test_hal3a.nullstt", &prop, 0);
  if (prop == 1) {
    MTKAAA_LOGD("use null stt\n");
    m_p_stt_buffer = nullptr;
    m_p_af_buffer = nullptr;
  } else {
    m_p_stt_buffer = &m_stt_buffer;
    m_p_af_buffer = &m_af_buffer;
  }

  MTKAAA_LOGD("open sensor\n");
  prepareSensor();

  // init
  m_hal3a_flow = IHal3AFlowCtrl::createInstance(sensor_idx);

  std::unique_ptr<IPeripheralController> p_peripheral_controller =
      IPeripheralController::CreateInstance(sensor_id, sensor_idx);

  if (m_hal3a_flow && p_peripheral_controller) {
    // start preview
    Hal3ACbImp r_hal3a_cb;
    m_hal3a_flow->attachCb(IHal3ACb::eID_NOTIFY_3A_FINISH, &r_hal3a_cb);
    m_hal3a_flow->attachCb(IHal3ACb::eID_NOTIFY_AF_FINISH, &r_hal3a_cb);

    IPeripheralController* peripheral_controller =
        p_peripheral_controller.get();
    p_peripheral_controller->Init();

    p_peripheral_controller->Start();
    mtk_hal3a_config r_3a_config;
    r_3a_config.p_peripheral_controller = p_peripheral_controller.get();
    m_hal3a_flow->config(r_3a_config);
    m_hal3a_flow->streamOn();

    // start test
    prepareInput();
    testPreviewFlow();
    testCaptureFlow();

    // stop preview
    m_hal3a_flow->streamOff();
    m_hal3a_flow->detachCb(IHal3ACb::eID_NOTIFY_3A_FINISH, &r_hal3a_cb);
    m_hal3a_flow->detachCb(IHal3ACb::eID_NOTIFY_AF_FINISH, &r_hal3a_cb);
    p_peripheral_controller->Stop();

    // uninit
    p_peripheral_controller->Uninit();
  }

  closeSensor();
  MTKAAA_LOGD("close sensor\n");

  printf("end\n");
  return 0;
}
