/*
 * Copyright (C) 2020 MediaTek Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#define LOG_TAG "SALMgr_ut"

#define UNUSED(x) (void)(x)
#define USE_GTEST

#include "sal_mgr_v2_0/SALMgr.h"
#include <mtkcam-interfaces/utils/debug/Properties.h>

#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#ifdef USE_GTEST
#include "gtest/gtest.h"
#endif

#define TIMESTRING_L 256
#define CTIMER_STRING_L 26
#define TIMEVAL_USEC_L 6

// TODO(MTK): define a meaningful MOD name
CAM_ULOG_DECLARE_MODULE_ID(MOD_IMGSENSOR_BASIC)

#ifdef USE_GTEST
class SALMgr : public testing::Test
#else
class SALMgr
#endif
{
  int Lunch_ccd();

 public:
  static void SetUpTestCase() { LOGD("test start \n"); }

  static void TearDownTestCase() { LOGD("test end \n"); }

  ~SALMgr();
};

#ifdef USE_GTEST
SALMgr::~SALMgr() {
  LOGD("%s", __FUNCTION__);
}
#endif

TEST_F(SALMgr, SingleStreamWithTestPattern) {
  int capture_num = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.capnum", 10);
  int default_shutter = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.shutter", 10000);
  int default_gain = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.gain", 1147 * 4);
  int default_sensorScen = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.sensorscen",
    SENSOR_SCENARIO_ID_NORMAL_CAPTURE);

  MGR_SAL* pTEST1 = new MGR_SAL();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithSensor1+\n");

  std::thread main([=]() {
    struct SALVideoNodeInfo imgoInfo;
    memset(&imgoInfo, 0, sizeof(imgoInfo));
    std::vector<struct SALVideoNodeInfo> streamInfos;
    struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE_SENSOR1);

    imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
    imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.stride = 0;
    imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG10;
    imgoInfo.request_fd = 0;
    imgoInfo.channelId = CHANNEL_ID_IMG0;
    streamInfos.push_back(imgoInfo);

    pTEST1->Int(1);  // do one time only
    pTEST1->mSensorMode = TEST_PATTERN;
    pTEST1->m_num_buffers = SAL_BUF_NUM;
    pTEST1->m_capture_num = capture_num;
    pTEST1->hasdumpbuf = 1;

    pPipe1->sensorInfo.id = MAIN_CAM;
    pPipe1->sensorInfo.size.w = pTEST1->testmdlSize().w;
    pPipe1->sensorInfo.size.h = pTEST1->testmdlSize().h;
    pPipe1->sensorInfo.sensorMode = TEST_PATTERN;
    pPipe1->sensorInfo.sensorScenario = default_sensorScen;

    pTEST1->ConfigPipe(pPipe1, streamInfos);
    pTEST1->ConfigSensor(pPipe1);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe1);
    pTEST1->AllocateStreamBuffers(pPipe1);
    pTEST1->SetupStreamBuffer(pPipe1);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

    for (int i = 0; i < MAX_EXPOSURE_NUM; i++)
      exp_table[i] = {};
    exp_table[L_EXPOSURE].shutter = default_shutter;
    exp_table[L_EXPOSURE].gain = default_gain;
    pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                            exp_table, IMMEDIATEMODE);

    pTEST1->StreamOn(pPipe1);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
        exp_table[j] = {};
      exp_table[L_EXPOSURE].shutter =
        default_shutter + (default_shutter / pTEST1->m_capture_num) * i;
            exp_table[L_EXPOSURE].gain =
        default_gain + (default_gain / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          buf_pair_vec idx_vec;
          void* vaddr;
          idx_vec = pTEST1->DeqBuf(pPipe1);
          if (idx_vec.size() != 0) {
            LOGD("[test]UT:info.channelId(%d)", idx_vec[0].first->channelId);
            LOGD("[test]UT:va(%p)", idx_vec[0].first->mapped[0]);
            vaddr = pTEST1->GetBufVa(pPipe1, idx_vec,
                              imgoInfo.channelId);
            if (vaddr != NULL)
              LOGD("vaddr:%p\n", vaddr);
            pTEST1->UpdateRequestFDs(idx_vec);
          }
        } else {
          usleep(3000);
        }
      }
    });
    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent(pPipe1);  // wait sof
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
        exp_table[j] = {};
      exp_table[L_EXPOSURE].shutter =
        default_shutter + (default_shutter / pTEST1->m_capture_num) * i;
            exp_table[L_EXPOSURE].gain =
        default_gain + (default_gain / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    LOGD("[test]End loop");
    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff(pPipe1);

    pTEST1->FreeStreamBuffers(pPipe1);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIon();
    pTEST1->Deint();
    pTEST1->TimerStop();
    delete pPipe1;
    pPipe1 = NULL;
  });
  main.join();
  pTEST1->SetTimerTimeout(12000);

  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(SALMgr, SingleStreamWithSensor1) {
  int capture_num = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.capnum", 10);
  int default_shutter = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.shutter", 10000);
  int default_gain = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.gain", 1147 * 4);
  int default_sensorScen = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.sensorscen",
    SENSOR_SCENARIO_ID_NORMAL_CAPTURE);

  MGR_SAL* pTEST1 = new MGR_SAL();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithSensor1+\n");

  std::thread main([=]() {
    struct SALVideoNodeInfo imgoInfo;
    memset(&imgoInfo, 0, sizeof(imgoInfo));
    std::vector<struct SALVideoNodeInfo> streamInfos;
    struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE_SENSOR1);

    imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
    imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.stride = 0;
    imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG10;
    imgoInfo.request_fd = 0;
    imgoInfo.channelId = CHANNEL_ID_IMG0;
    streamInfos.push_back(imgoInfo);

    pTEST1->Int(1);  // do one time only
    pTEST1->mSensorMode = NORMAL;
    pTEST1->m_num_buffers = SAL_BUF_NUM;
    pTEST1->m_capture_num = capture_num;
    pTEST1->hasdumpbuf = 1;

    pPipe1->sensorInfo.id = MAIN_CAM;
    pPipe1->sensorInfo.size.w = pTEST1->testmdlSize().w;
    pPipe1->sensorInfo.size.h = pTEST1->testmdlSize().h;
    pPipe1->sensorInfo.sensorMode = NORMAL;
    pPipe1->sensorInfo.sensorScenario = default_sensorScen;

    pTEST1->ConfigPipe(pPipe1, streamInfos);
    pTEST1->ConfigSensor(pPipe1);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe1);
    pTEST1->AllocateStreamBuffers(pPipe1);
    pTEST1->SetupStreamBuffer(pPipe1);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

    for (int i = 0; i < MAX_EXPOSURE_NUM; i++)
      exp_table[i] = {};
    exp_table[L_EXPOSURE].shutter = default_shutter;
    exp_table[L_EXPOSURE].gain = default_gain;
    pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                            exp_table, IMMEDIATEMODE);

    pTEST1->StreamOn(pPipe1);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
        exp_table[j] = {};
      exp_table[L_EXPOSURE].shutter =
        default_shutter + (default_shutter / pTEST1->m_capture_num) * i;
            exp_table[L_EXPOSURE].gain =
        default_gain + (default_gain / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          buf_pair_vec idx_vec;
          void* vaddr;
          idx_vec = pTEST1->DeqBuf(pPipe1);
          if (idx_vec.size() != 0) {
            LOGD("[test]UT:info.channelId(%d)", idx_vec[0].first->channelId);
            LOGD("[test]UT:va(%p)", idx_vec[0].first->mapped[0]);
            vaddr = pTEST1->GetBufVa(pPipe1, idx_vec,
                              imgoInfo.channelId);
            if (vaddr != NULL)
              LOGD("vaddr:%p\n", vaddr);
            pTEST1->UpdateRequestFDs(idx_vec);
          }
        } else {
          usleep(3000);
        }
      }
    });
    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent(pPipe1);  // wait sof
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
        exp_table[j] = {};
      exp_table[L_EXPOSURE].shutter =
        default_shutter + (default_shutter / pTEST1->m_capture_num) * i;
      exp_table[L_EXPOSURE].gain =
        default_gain + (default_gain / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    LOGD("[test]End loop");
    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff(pPipe1);

    pTEST1->FreeStreamBuffers(pPipe1);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIon();
    pTEST1->Deint();
    pTEST1->TimerStop();
    delete pPipe1;
    pPipe1 = NULL;
  });
  main.join();
  pTEST1->SetTimerTimeout(12000);

  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(SALMgr, SingleStreamWithSensor2) {
  int capture_num = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.capnum", 10);
  int default_shutter = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.shutter", 10000);
  int default_gain = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.gain", 1147 * 4);
  int default_sensorScen = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.sensorscen",
    SENSOR_SCENARIO_ID_NORMAL_CAPTURE);

  MGR_SAL* pTEST1 = new MGR_SAL();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithSensor1+\n");

  std::thread main([=]() {
    struct SALVideoNodeInfo imgoInfo;
    memset(&imgoInfo, 0, sizeof(imgoInfo));
    std::vector<struct SALVideoNodeInfo> streamInfos;
    struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE_SENSOR2);

    imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
    imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.stride = 0;
    imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG10;
    imgoInfo.request_fd = 0;
    imgoInfo.channelId = CHANNEL_ID_IMG0;
    streamInfos.push_back(imgoInfo);

    pTEST1->Int(1);  // do one time only
    pTEST1->mSensorMode = NORMAL;
    pTEST1->m_num_buffers = SAL_BUF_NUM;
    pTEST1->m_capture_num = capture_num;
    pTEST1->hasdumpbuf = 1;

    pPipe1->sensorInfo.id = SUB_CAM;
    pPipe1->sensorInfo.size.w = pTEST1->testmdlSize().w;
    pPipe1->sensorInfo.size.h = pTEST1->testmdlSize().h;
    pPipe1->sensorInfo.sensorMode = NORMAL;
    pPipe1->sensorInfo.sensorScenario = default_sensorScen;

    pTEST1->ConfigPipe(pPipe1, streamInfos);
    pTEST1->ConfigSensor(pPipe1);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe1);
    pTEST1->AllocateStreamBuffers(pPipe1);
    pTEST1->SetupStreamBuffer(pPipe1);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

    for (int i = 0; i < MAX_EXPOSURE_NUM; i++)
      exp_table[i] = {};
    exp_table[L_EXPOSURE].shutter = default_shutter;
    exp_table[L_EXPOSURE].gain = default_gain;
    pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                            exp_table, IMMEDIATEMODE);

    pTEST1->StreamOn(pPipe1);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
        exp_table[j] = {};
      exp_table[L_EXPOSURE].shutter =
        default_shutter + (default_shutter / pTEST1->m_capture_num) * i;
            exp_table[L_EXPOSURE].gain =
        default_gain + (default_gain / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          buf_pair_vec idx_vec;
          void* vaddr;
          idx_vec = pTEST1->DeqBuf(pPipe1);
          if (idx_vec.size() != 0) {
            LOGD("[test]UT:info.channelId(%d)", idx_vec[0].first->channelId);
            LOGD("[test]UT:va(%p)", idx_vec[0].first->mapped[0]);
            vaddr = pTEST1->GetBufVa(pPipe1, idx_vec,
                              imgoInfo.channelId);
            if (vaddr != NULL)
              LOGD("vaddr:%p\n", vaddr);
            pTEST1->UpdateRequestFDs(idx_vec);
          }
        } else {
          usleep(3000);
        }
      }
    });
    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent(pPipe1);  // wait sof
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
        exp_table[j] = {};
      exp_table[L_EXPOSURE].shutter =
        default_shutter + (default_shutter / pTEST1->m_capture_num) * i;
            exp_table[L_EXPOSURE].gain =
        default_gain + (default_gain / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    LOGD("[test]End loop");
    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff(pPipe1);

    pTEST1->FreeStreamBuffers(pPipe1);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIon();
    pTEST1->Deint();
    pTEST1->TimerStop();
    delete pPipe1;
    pPipe1 = NULL;
  });
  main.join();
  pTEST1->SetTimerTimeout(12000);

  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(SALMgr, SingleStreamWithSensor3) {
  int capture_num = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.capnum", 10);
  int default_shutter = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.shutter", 10000);
  int default_gain = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.gain", 1147 * 4);
  int default_sensorScen = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.sensorscen",
    SENSOR_SCENARIO_ID_NORMAL_CAPTURE);

  MGR_SAL* pTEST1 = new MGR_SAL();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithSensor1+\n");

  std::thread main([=]() {
    struct SALVideoNodeInfo imgoInfo;
    memset(&imgoInfo, 0, sizeof(imgoInfo));
    std::vector<struct SALVideoNodeInfo> streamInfos;
    struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE_SENSOR3);

    imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
    imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.stride = 0;
    imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG10;
    imgoInfo.request_fd = 0;
    imgoInfo.channelId = CHANNEL_ID_IMG0;
    streamInfos.push_back(imgoInfo);

    pTEST1->Int(1);  // do one time only
    pTEST1->mSensorMode = NORMAL;
    pTEST1->m_num_buffers = SAL_BUF_NUM;
    pTEST1->m_capture_num = capture_num;
    pTEST1->hasdumpbuf = 1;

    pPipe1->sensorInfo.id = MAIN2_CAM;
    pPipe1->sensorInfo.size.w = pTEST1->testmdlSize().w;
    pPipe1->sensorInfo.size.h = pTEST1->testmdlSize().h;
    pPipe1->sensorInfo.sensorMode = NORMAL;
    pPipe1->sensorInfo.sensorScenario = default_sensorScen;

    pTEST1->ConfigPipe(pPipe1, streamInfos);
    pTEST1->ConfigSensor(pPipe1);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe1);
    pTEST1->AllocateStreamBuffers(pPipe1);
    pTEST1->SetupStreamBuffer(pPipe1);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

    for (int i = 0; i < MAX_EXPOSURE_NUM; i++)
      exp_table[i] = {};
    exp_table[L_EXPOSURE].shutter = default_shutter;
    exp_table[L_EXPOSURE].gain = default_gain;
    pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                            exp_table, IMMEDIATEMODE);

    pTEST1->StreamOn(pPipe1);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
        exp_table[j] = {};
      exp_table[L_EXPOSURE].shutter =
        default_shutter + (default_shutter / pTEST1->m_capture_num) * i;
            exp_table[L_EXPOSURE].gain =
        default_gain + (default_gain / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          buf_pair_vec idx_vec;
          void* vaddr;
          idx_vec = pTEST1->DeqBuf(pPipe1);
          if (idx_vec.size() != 0) {
            LOGD("[test]UT:info.channelId(%d)", idx_vec[0].first->channelId);
            LOGD("[test]UT:va(%p)", idx_vec[0].first->mapped[0]);
            vaddr = pTEST1->GetBufVa(pPipe1, idx_vec,
                              imgoInfo.channelId);
            if (vaddr != NULL)
              LOGD("vaddr:%p\n", vaddr);
            pTEST1->UpdateRequestFDs(idx_vec);
          }
        } else {
          usleep(3000);
        }
      }
    });
    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent(pPipe1);  // wait sof
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
        exp_table[j] = {};
      exp_table[L_EXPOSURE].shutter =
        default_shutter + (default_shutter / pTEST1->m_capture_num) * i;
            exp_table[L_EXPOSURE].gain =
        default_gain + (default_gain / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    LOGD("[test]End loop");
    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff(pPipe1);

    pTEST1->FreeStreamBuffers(pPipe1);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIon();
    pTEST1->Deint();
    pTEST1->TimerStop();
    delete pPipe1;
    pPipe1 = NULL;
  });
  main.join();
  pTEST1->SetTimerTimeout(12000);

  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(SALMgr, SingleStreamWithSensor5) {
  int capture_num = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.capnum", 10);
  int default_shutter = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.shutter", 10000);
  int default_gain = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.gain", 1147 * 4);
  int default_sensorScen = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.sensorscen",
    SENSOR_SCENARIO_ID_NORMAL_CAPTURE);

  MGR_SAL* pTEST1 = new MGR_SAL();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithSensor1+\n");

  std::thread main([=]() {
    struct SALVideoNodeInfo imgoInfo;
    memset(&imgoInfo, 0, sizeof(imgoInfo));
    std::vector<struct SALVideoNodeInfo> streamInfos;
    struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE_SENSOR5);

    imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
    imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.stride = 0;
    imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG10;
    imgoInfo.request_fd = 0;
    imgoInfo.channelId = CHANNEL_ID_IMG0;
    streamInfos.push_back(imgoInfo);

    pTEST1->Int(1);  // do one time only
    pTEST1->mSensorMode = NORMAL;
    pTEST1->m_num_buffers = SAL_BUF_NUM;
    pTEST1->m_capture_num = capture_num;
    pTEST1->hasdumpbuf = 1;

    pPipe1->sensorInfo.id = MAIN3_CAM;
    pPipe1->sensorInfo.size.w = pTEST1->testmdlSize().w;
    pPipe1->sensorInfo.size.h = pTEST1->testmdlSize().h;
    pPipe1->sensorInfo.sensorMode = NORMAL;
    pPipe1->sensorInfo.sensorScenario = default_sensorScen;

    pTEST1->ConfigPipe(pPipe1, streamInfos);
    pTEST1->ConfigSensor(pPipe1);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe1);
    pTEST1->AllocateStreamBuffers(pPipe1);
    pTEST1->SetupStreamBuffer(pPipe1);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

    for (int i = 0; i < MAX_EXPOSURE_NUM; i++)
      exp_table[i] = {};
    exp_table[L_EXPOSURE].shutter = default_shutter;
    exp_table[L_EXPOSURE].gain = default_gain;
    pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                            exp_table, IMMEDIATEMODE);

    pTEST1->StreamOn(pPipe1);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
        exp_table[j] = {};
      exp_table[L_EXPOSURE].shutter =
        default_shutter + (default_shutter / pTEST1->m_capture_num) * i;
            exp_table[L_EXPOSURE].gain =
        default_gain + (default_gain / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          buf_pair_vec idx_vec;
          void* vaddr;
          idx_vec = pTEST1->DeqBuf(pPipe1);
          if (idx_vec.size() != 0) {
            LOGD("[test]UT:info.channelId(%d)", idx_vec[0].first->channelId);
            LOGD("[test]UT:va(%p)", idx_vec[0].first->mapped[0]);
            vaddr = pTEST1->GetBufVa(pPipe1, idx_vec,
                              imgoInfo.channelId);
            if (vaddr != NULL)
              LOGD("vaddr:%p\n", vaddr);
            pTEST1->UpdateRequestFDs(idx_vec);
          }
        } else {
          usleep(3000);
        }
      }
    });
    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent(pPipe1);  // wait sof
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
        exp_table[j] = {};
      exp_table[L_EXPOSURE].shutter =
        default_shutter + (default_shutter / pTEST1->m_capture_num) * i;
            exp_table[L_EXPOSURE].gain =
        default_gain + (default_gain / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    LOGD("[test]End loop");
    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff(pPipe1);

    pTEST1->FreeStreamBuffers(pPipe1);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIon();
    pTEST1->Deint();
    pTEST1->TimerStop();
    delete pPipe1;
    pPipe1 = NULL;
  });
  main.join();
  pTEST1->SetTimerTimeout(12000);

  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(SALMgr, SingleStreamWithStagger2) {
  int capture_num = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.capnum", 10);
  int default_shutter = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.shutter", 10000);
  int default_gain = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.gain", 1147 * 4);
  int default_sensorScen = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.sensorscen",
    SENSOR_SCENARIO_ID_CUSTOM4);

  MGR_SAL* pTEST1 = new MGR_SAL();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithStagger2+\n");

  std::thread main([=]() {
    struct SALVideoNodeInfo NE_imgoInfo;
    struct SALVideoNodeInfo SE_imgoInfo;
    memset(&NE_imgoInfo, 0, sizeof(NE_imgoInfo));
    memset(&SE_imgoInfo, 0, sizeof(SE_imgoInfo));
    std::vector<struct SALVideoNodeInfo> streamInfos;
    struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE_SENSOR1);

    NE_imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    NE_imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    NE_imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
    NE_imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
    NE_imgoInfo.stride = 0;
    NE_imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
    NE_imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG10;
    NE_imgoInfo.request_fd = 0;
    NE_imgoInfo.channelId = CHANNEL_ID_IMG0;
    streamInfos.push_back(NE_imgoInfo);

    SE_imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    SE_imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    SE_imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
    SE_imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
    SE_imgoInfo.stride = 0;
    SE_imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
    SE_imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG10;
    SE_imgoInfo.request_fd = 0;
    SE_imgoInfo.channelId = CHANNEL_ID_IMG1;
    streamInfos.push_back(SE_imgoInfo);

    pTEST1->Int(1);  // do one time only
    pTEST1->mSensorMode = NORMAL;
    pTEST1->m_num_buffers = SAL_BUF_NUM;
    pTEST1->m_capture_num = capture_num;
    pTEST1->hasdumpbuf = 1;

    pPipe1->sensorInfo.id = MAIN_CAM;
    pPipe1->sensorInfo.size.w = pTEST1->testmdlSize().w;
    pPipe1->sensorInfo.size.h = pTEST1->testmdlSize().h;
    pPipe1->sensorInfo.sensorMode = NORMAL;
    pPipe1->sensorInfo.sensorScenario = default_sensorScen;

    pTEST1->ConfigPipe(pPipe1, streamInfos);
    pTEST1->ConfigSensor(pPipe1);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe1);
    pTEST1->AllocateStreamBuffers(pPipe1);
    pTEST1->SetupStreamBuffer(pPipe1);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

    for (int i = 0; i < MAX_EXPOSURE_NUM; i++)
      exp_table[i] = {};
    exp_table[L_EXPOSURE].shutter = default_shutter;
    exp_table[L_EXPOSURE].gain = default_gain * 2;
    exp_table[M_EXPOSURE].shutter = default_shutter;
    exp_table[M_EXPOSURE].gain = default_gain;
    pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                            exp_table, IMMEDIATEMODE);

    pTEST1->StreamOn(pPipe1);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
        exp_table[j] = {};
      exp_table[L_EXPOSURE].shutter = default_shutter + default_shutter * i;
      exp_table[L_EXPOSURE].gain = default_gain * 2;
      exp_table[M_EXPOSURE].shutter = default_shutter + default_shutter * i;
      exp_table[M_EXPOSURE].gain = default_gain;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          buf_pair_vec idx_vec;
          void* vaddr;
          idx_vec = pTEST1->DeqBuf(pPipe1);
          if (idx_vec.size() != 0) {
            LOGD("[test]UT:info.channelId(%d)", idx_vec[0].first->channelId);
            LOGD("[test]UT:va(%p)", idx_vec[0].first->mapped[0]);
            vaddr = pTEST1->GetBufVa(pPipe1, idx_vec,
                              NE_imgoInfo.channelId);
            if (vaddr != NULL)
              LOGD("vaddr:%p\n", vaddr);
            vaddr = pTEST1->GetBufVa(pPipe1, idx_vec,
                              SE_imgoInfo.channelId);
            if (vaddr != NULL)
              LOGD("vaddr:%p\n", vaddr);
            pTEST1->UpdateRequestFDs(idx_vec);
          }
        } else {
          usleep(3000);
        }
      }
    });
    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent(pPipe1);  // wait sof
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
        exp_table[j] = {};
      exp_table[L_EXPOSURE].shutter = default_shutter + default_shutter * i;
      exp_table[L_EXPOSURE].gain = default_gain * 2;
      exp_table[M_EXPOSURE].shutter = default_shutter + default_shutter * i;
      exp_table[M_EXPOSURE].gain = default_gain;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    LOGD("[test]End loop");
    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff(pPipe1);

    pTEST1->FreeStreamBuffers(pPipe1);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIon();
    pTEST1->Deint();
    pTEST1->TimerStop();
    delete pPipe1;
    pPipe1 = NULL;
  });
  main.join();
  pTEST1->SetTimerTimeout(12000);

  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(SALMgr, SingleStreamWithRGBW) {
  int capture_num = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.capnum", 10);
  int default_shutter = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.shutter", 10000);
  int default_gain = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.gain", 1147 * 4);
  //  for imx866 case
  int default_sensorScen = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.sensorscen",
    SENSOR_SCENARIO_ID_CUSTOM1);

  MGR_SAL* pTEST1 = new MGR_SAL();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithRGBW+\n");

  std::thread main([=]() {
    struct SALVideoNodeInfo bayer_imgoInfo;
    struct SALVideoNodeInfo w_imgoInfo;
    memset(&bayer_imgoInfo, 0, sizeof(bayer_imgoInfo));
    memset(&w_imgoInfo, 0, sizeof(w_imgoInfo));
    std::vector<struct SALVideoNodeInfo> streamInfos;
    struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE_SENSOR1);

    bayer_imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    bayer_imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    bayer_imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
    bayer_imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
    bayer_imgoInfo.stride = 0;
    bayer_imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
    bayer_imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG10;
    bayer_imgoInfo.request_fd = 0;
    bayer_imgoInfo.channelId = CHANNEL_ID_IMG0;
    streamInfos.push_back(bayer_imgoInfo);

    w_imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    w_imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    w_imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
    w_imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
    w_imgoInfo.stride = 0;
    w_imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
    w_imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG10;
    w_imgoInfo.request_fd = 0;
    w_imgoInfo.channelId = CHANNEL_ID_RAW_W0;
    streamInfos.push_back(w_imgoInfo);

    pTEST1->Int(1);  // do one time only
    pTEST1->mSensorMode = NORMAL;
    pTEST1->m_num_buffers = SAL_BUF_NUM;
    pTEST1->m_capture_num = capture_num;
    pTEST1->hasdumpbuf = 1;

    pPipe1->sensorInfo.id = MAIN_CAM;
    pPipe1->sensorInfo.size.w = pTEST1->testmdlSize().w;
    pPipe1->sensorInfo.size.h = pTEST1->testmdlSize().h;
    pPipe1->sensorInfo.sensorMode = NORMAL;
    pPipe1->sensorInfo.sensorScenario = default_sensorScen;

    pTEST1->ConfigPipe(pPipe1, streamInfos);
    pTEST1->ConfigSensor(pPipe1);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe1);
    pTEST1->AllocateStreamBuffers(pPipe1);
    pTEST1->SetupStreamBuffer(pPipe1);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

    for (int i = 0; i < MAX_EXPOSURE_NUM; i++)
      exp_table[i] = {};
    exp_table[L_EXPOSURE].shutter = default_shutter;
    exp_table[L_EXPOSURE].gain = default_gain;
    pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                            exp_table, IMMEDIATEMODE);

    pTEST1->StreamOn(pPipe1);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
        exp_table[j] = {};
      exp_table[L_EXPOSURE].shutter =
        default_shutter + (default_shutter / pTEST1->m_capture_num) * i;
            exp_table[L_EXPOSURE].gain =
        default_gain + (default_gain / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          buf_pair_vec idx_vec;
          void* vaddr;
          idx_vec = pTEST1->DeqBuf(pPipe1);
          if (idx_vec.size() != 0) {
            LOGD("[test]UT:info.channelId(%d)", idx_vec[0].first->channelId);
            LOGD("[test]UT:va(%p)", idx_vec[0].first->mapped[0]);
            vaddr = pTEST1->GetBufVa(pPipe1, idx_vec,
                              bayer_imgoInfo.channelId);
            if (vaddr != NULL)
              LOGD("vaddr:%p\n", vaddr);
            vaddr = pTEST1->GetBufVa(pPipe1, idx_vec,
                              w_imgoInfo.channelId);
            if (vaddr != NULL)
              LOGD("vaddr:%p\n", vaddr);
            pTEST1->UpdateRequestFDs(idx_vec);
          }
        } else {
          usleep(3000);
        }
      }
    });
    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent(pPipe1);  // wait sof
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
        exp_table[j] = {};
      exp_table[L_EXPOSURE].shutter =
        default_shutter + (default_shutter / pTEST1->m_capture_num) * i;
            exp_table[L_EXPOSURE].gain =
        default_gain + (default_gain / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    LOGD("[test]End loop");
    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff(pPipe1);

    pTEST1->FreeStreamBuffers(pPipe1);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIon();
    pTEST1->Deint();
    pTEST1->TimerStop();
    delete pPipe1;
    pPipe1 = NULL;
  });
  main.join();
  pTEST1->SetTimerTimeout(12000);

  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(SALMgr, SingleStreamWithRGBWStagger2) {
  int capture_num = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.capnum", 10);
  int default_shutter = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.shutter", 10000);
  int default_gain = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.gain", 1147 * 4);
  //  for imx866 case
  int default_sensorScen = NSCam::Utils::Properties::
    property_get_int32("vendor.camera.salmgr.sensorscen",
    SENSOR_SCENARIO_ID_CUSTOM3);

  MGR_SAL* pTEST1 = new MGR_SAL();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithRGBW+\n");

  std::thread main([=]() {
    struct SALVideoNodeInfo NE_bayer_imgoInfo;
    struct SALVideoNodeInfo SE_bayer_imgoInfo;
    struct SALVideoNodeInfo NE_w_imgoInfo;
    struct SALVideoNodeInfo SE_w_imgoInfo;
    memset(&NE_w_imgoInfo, 0, sizeof(NE_w_imgoInfo));
    memset(&SE_w_imgoInfo, 0, sizeof(SE_w_imgoInfo));
    memset(&NE_bayer_imgoInfo, 0, sizeof(NE_bayer_imgoInfo));
    memset(&SE_bayer_imgoInfo, 0, sizeof(SE_bayer_imgoInfo));
    std::vector<struct SALVideoNodeInfo> streamInfos;
    struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE_SENSOR1);

    NE_bayer_imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    NE_bayer_imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    NE_bayer_imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
    NE_bayer_imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
    NE_bayer_imgoInfo.stride = 0;
    NE_bayer_imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
    NE_bayer_imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG10;
    NE_bayer_imgoInfo.request_fd = 0;
    NE_bayer_imgoInfo.channelId = CHANNEL_ID_IMG0;
    streamInfos.push_back(NE_bayer_imgoInfo);

    SE_bayer_imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    SE_bayer_imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    SE_bayer_imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
    SE_bayer_imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
    SE_bayer_imgoInfo.stride = 0;
    SE_bayer_imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
    SE_bayer_imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG10;
    SE_bayer_imgoInfo.request_fd = 0;
    SE_bayer_imgoInfo.channelId = CHANNEL_ID_IMG1;
    streamInfos.push_back(SE_bayer_imgoInfo);

    NE_w_imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    NE_w_imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    NE_w_imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
    NE_w_imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
    NE_w_imgoInfo.stride = 0;
    NE_w_imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
    NE_w_imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG10;
    NE_w_imgoInfo.request_fd = 0;
    NE_w_imgoInfo.channelId = CHANNEL_ID_RAW_W0;
    streamInfos.push_back(NE_w_imgoInfo);

    SE_w_imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    SE_w_imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    SE_w_imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
    SE_w_imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
    SE_w_imgoInfo.stride = 0;
    SE_w_imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
    SE_w_imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG10;
    SE_w_imgoInfo.request_fd = 0;
    SE_w_imgoInfo.channelId = CHANNEL_ID_RAW_W1;
    streamInfos.push_back(SE_w_imgoInfo);

    pTEST1->Int(1);  // do one time only
    pTEST1->mSensorMode = NORMAL;
    pTEST1->m_num_buffers = SAL_BUF_NUM;
    pTEST1->m_capture_num = capture_num;
    pTEST1->hasdumpbuf = 1;

    pPipe1->sensorInfo.id = MAIN_CAM;
    pPipe1->sensorInfo.size.w = pTEST1->testmdlSize().w;
    pPipe1->sensorInfo.size.h = pTEST1->testmdlSize().h;
    pPipe1->sensorInfo.sensorMode = NORMAL;
    pPipe1->sensorInfo.sensorScenario = default_sensorScen;

    pTEST1->ConfigPipe(pPipe1, streamInfos);
    pTEST1->ConfigSensor(pPipe1);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe1);
    pTEST1->AllocateStreamBuffers(pPipe1);
    pTEST1->SetupStreamBuffer(pPipe1);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

    for (int i = 0; i < MAX_EXPOSURE_NUM; i++)
      exp_table[i] = {};
    exp_table[L_EXPOSURE].shutter = default_shutter;
    exp_table[L_EXPOSURE].gain = default_gain * 2;
    exp_table[M_EXPOSURE].shutter = default_shutter;
    exp_table[M_EXPOSURE].gain = default_gain;
    pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                            exp_table, IMMEDIATEMODE);

    pTEST1->StreamOn(pPipe1);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
        exp_table[j] = {};
      exp_table[L_EXPOSURE].shutter = default_shutter + default_shutter * i;
      exp_table[L_EXPOSURE].gain = default_gain * 2;
      exp_table[M_EXPOSURE].shutter = default_shutter + default_shutter * i;
      exp_table[M_EXPOSURE].gain = default_gain;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          buf_pair_vec idx_vec;
          void* vaddr;
          idx_vec = pTEST1->DeqBuf(pPipe1);
          if (idx_vec.size() != 0) {
            LOGD("[test]UT:info.channelId(%d)", idx_vec[0].first->channelId);
            LOGD("[test]UT:va(%p)", idx_vec[0].first->mapped[0]);
            vaddr = pTEST1->GetBufVa(pPipe1, idx_vec,
                              NE_bayer_imgoInfo.channelId);
            if (vaddr != NULL)
              LOGD("vaddr:%p\n", vaddr);
            vaddr = pTEST1->GetBufVa(pPipe1, idx_vec,
                              NE_w_imgoInfo.channelId);
            if (vaddr != NULL)
              LOGD("vaddr:%p\n", vaddr);
            vaddr = pTEST1->GetBufVa(pPipe1, idx_vec,
                              SE_w_imgoInfo.channelId);
            if (vaddr != NULL)
              LOGD("vaddr:%p\n", vaddr);
            vaddr = pTEST1->GetBufVa(pPipe1, idx_vec,
                              SE_w_imgoInfo.channelId);
            if (vaddr != NULL)
              LOGD("vaddr:%p\n", vaddr);
            pTEST1->UpdateRequestFDs(idx_vec);
          }
        } else {
          usleep(3000);
        }
      }
    });
    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent(pPipe1);  // wait sof
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      for (int j = 0; j < MAX_EXPOSURE_NUM; j++)
        exp_table[j] = {};
      exp_table[L_EXPOSURE].shutter = default_shutter + default_shutter * i;
      exp_table[L_EXPOSURE].gain = default_gain * 2;
      exp_table[M_EXPOSURE].shutter = default_shutter + default_shutter * i;
      exp_table[M_EXPOSURE].gain = default_gain;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    LOGD("[test]End loop");
    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff(pPipe1);

    pTEST1->FreeStreamBuffers(pPipe1);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIon();
    pTEST1->Deint();
    pTEST1->TimerStop();
    delete pPipe1;
    pPipe1 = NULL;
  });
  main.join();
  pTEST1->SetTimerTimeout(12000);

  delete pTEST1;
  pTEST1 = NULL;
}

