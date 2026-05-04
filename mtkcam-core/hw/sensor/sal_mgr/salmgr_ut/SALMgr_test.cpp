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

#include "sal_mgr/SALMgr.h"

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>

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
CAM_ULOG_DECLARE_MODULE_ID(MOD_PHASED_OUT)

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

#if 0
#ifdef USE_GTEST
TEST_F(SALMgr, SingleStream1)
#else
int main()
#endif
{
  MGR_SAL* pTEST1 = new MGR_SAL();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStream1+\n");

#ifdef USE_GTEST
  std::thread main([=]() {
#endif
    int media_index;
    int requestfd_idx = 0;

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE1);
    pPipe1->rawUsage = NO_RAW;
    pPipe1->svUsage = SINGLE_CAMSV;

    pTEST1->Int();  // do one time only
    pTEST1->mSensorMode = TEST_PATTERN;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_capture_num = 6;
    pTEST1->staggerExposureNums = 1;
    pTEST1->hasdumpbuf = 1;

    pPipe1->sensorInfo.id = MAIN_CAM;
    pPipe1->sensorInfo.size.w = pTEST1->testmdlSize().w;
    pPipe1->sensorInfo.size.h = pTEST1->testmdlSize().h;
    pPipe1->sensorInfo.sensorMode = NORMAL;
    pPipe1->sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;

    pTEST1->ConfigPipe(pPipe1);
    pTEST1->ConfigSensor(pPipe1);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe1);
    pTEST1->AllocateStreamBuffers(pPipe1);
    pTEST1->SetupStreamBuffer(pPipe1);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event
#if 1

    pTEST1->StreamOn(pPipe1);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST1->DeqBuf(pPipe1);
          LOGD("buffer_index:%d\n", buffer_index);
          if (buffer_index != -1) {
            pTEST1->ReInitRequestFD(buffer_index);
          }
        } else {
          usleep(3000);
        }
      }
    });
    for (int i = 0; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent(pPipe1);  // wait sof
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff(pPipe1);
#endif
    pTEST1->FreeStreamBuffers(pPipe1);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIon();
    pTEST1->Deint();
    pTEST1->TimerStop();
    delete pPipe1;
    pPipe1 = NULL;
#ifdef USE_GTEST
  });
  main.join();
  pTEST1->SetTimerTimeout(12000);
#endif
  delete pTEST1;
  pTEST1 = NULL;

#ifndef USE_GTEST
  return 0;
#endif
}
#endif

TEST_F(SALMgr, SingleStreamWithTestmodel1) {
  MGR_SAL* pTEST1 = new MGR_SAL();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithTestmodel1+\n");

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
    struct SALVideoNodeInfo imgoInfo;
    std::vector<struct SALVideoNodeInfo> streamInfos;
    int exp_num = 1;

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE2);
    pPipe1->rawUsage = NO_RAW;
    pPipe1->svUsage = SINGLE_CAMSV;

    imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    imgoInfo.width = SAL_WIN_SIZE_X;
    imgoInfo.height = SAL_WIN_SIZE_Y;
    imgoInfo.stride = 0;
    imgoInfo.sizeimage = SAL_WIN_SIZE_X * SAL_WIN_SIZE_Y;
    imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG14;
    imgoInfo.request_fd = 0;
    imgoInfo.mPrvIMemInfo = NULL;
    streamInfos.push_back(imgoInfo);

    pTEST1->Int();  // do one time only
    pTEST1->mSensorMode = TEST_PATTERN;
    pTEST1->m_num_buffers = 1;
    pTEST1->m_capture_num = 10;
    pTEST1->staggerExposureNums = exp_num;
    pTEST1->hasdumpbuf = 1;

    pPipe1->sensorInfo.id = SUB_CAM;
    pPipe1->sensorInfo.size.w = pTEST1->testmdlSize().w;
    pPipe1->sensorInfo.size.h = pTEST1->testmdlSize().h;
    pPipe1->sensorInfo.sensorMode = TEST_PATTERN;
    pPipe1->sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;

    pTEST1->ConfigPipe(pPipe1, streamInfos);
    pTEST1->ConfigSensor(pPipe1);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe1);
    pTEST1->AllocateStreamBuffers(pPipe1);
    pTEST1->SetupStreamBuffer(pPipe1);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

    pTEST1->StreamOn(pPipe1);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          void* vaddr;
          buffer_index = pTEST1->DeqBuf(pPipe1);
          LOGD("buffer_index:%d\n", buffer_index);
          if (buffer_index != -1) {
            vaddr = pTEST1->GetBufVa(pPipe1, buffer_index,
                              NODE_ID_SV_MAIN_STREAM);
            if (vaddr != NULL) {
              LOGD("vaddr:%p\n", vaddr);
            }
            pTEST1->UpdateRequestFDs(buffer_index);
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
  MGR_SAL* pTEST1 = new MGR_SAL();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithSensor1+\n");

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
    struct SALVideoNodeInfo imgoInfo;
    std::vector<struct SALVideoNodeInfo> streamInfos;
    int exp_num = 1;
    struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE1);
    pPipe1->rawUsage = NO_RAW;
    pPipe1->svUsage = SINGLE_CAMSV;

    imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
    imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.stride = 0;
    imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG10;
    imgoInfo.request_fd = 0;
    imgoInfo.mPrvIMemInfo = NULL;
    streamInfos.push_back(imgoInfo);

    pTEST1->Int();  // do one time only
    pTEST1->mSensorMode = NORMAL;
    pTEST1->m_num_buffers = 1;
    pTEST1->m_capture_num = 10;
    pTEST1->staggerExposureNums = exp_num;
    pTEST1->hasdumpbuf = 1;

    pPipe1->sensorInfo.id = MAIN_CAM;
    pPipe1->sensorInfo.size.w = pTEST1->testmdlSize().w;
    pPipe1->sensorInfo.size.h = pTEST1->testmdlSize().h;
    pPipe1->sensorInfo.sensorMode = NORMAL;
    pPipe1->sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;

    pTEST1->ConfigPipe(pPipe1, streamInfos);
    pTEST1->ConfigSensor(pPipe1);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe1);
    pTEST1->AllocateStreamBuffers(pPipe1);
    pTEST1->SetupStreamBuffer(pPipe1);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

    exp_table[L_EXPOSURE].shutter = 1233;
    exp_table[L_EXPOSURE].gain = 1147;
    pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                            exp_table, IMMEDIATEMODE);

    pTEST1->StreamOn(pPipe1);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      exp_table[L_EXPOSURE].shutter = 1233 + (1233 / pTEST1->m_capture_num) * i;
      exp_table[L_EXPOSURE].gain = 1147 + (1147 / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          void* vaddr;
          buffer_index = pTEST1->DeqBuf(pPipe1);
          LOGD("buffer_index:%d\n", buffer_index);
          if (buffer_index != -1) {
            vaddr = pTEST1->GetBufVa(pPipe1, buffer_index,
                              NODE_ID_SV_MAIN_STREAM);
            if (vaddr != NULL) {
              LOGD("vaddr:%p\n", vaddr);
            }
            pTEST1->UpdateRequestFDs(buffer_index);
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
      exp_table[L_EXPOSURE].shutter = 1233 + (1233 / pTEST1->m_capture_num) * i;
      exp_table[L_EXPOSURE].gain = 1147 + (1147 / pTEST1->m_capture_num) * i;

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
  MGR_SAL* pTEST1 = new MGR_SAL();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithSensor2+\n");

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
    struct SALVideoNodeInfo imgoInfo;
    std::vector<struct SALVideoNodeInfo> streamInfos;
    int exp_num = 1;
    struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

    PipeDepolymemt* pPipe2 = new PipeDepolymemt(PIPE2);
    pPipe2->rawUsage = NO_RAW;
    pPipe2->svUsage = SINGLE_CAMSV;

    imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
    imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.stride = 0;
    imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG10;
    imgoInfo.request_fd = 0;
    imgoInfo.mPrvIMemInfo = NULL;
    streamInfos.push_back(imgoInfo);

    pTEST1->Int();  // do one time only
    pTEST1->mSensorMode = NORMAL;
    pTEST1->m_num_buffers = 1;
    pTEST1->m_capture_num = 10;
    pTEST1->staggerExposureNums = exp_num;
    pTEST1->hasdumpbuf = 1;

    pPipe2->sensorInfo.id = SUB_CAM;
    pPipe2->sensorInfo.size.w = pTEST1->testmdlSize().w;
    pPipe2->sensorInfo.size.h = pTEST1->testmdlSize().h;
    pPipe2->sensorInfo.sensorMode = NORMAL;
    pPipe2->sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;

    pTEST1->ConfigPipe(pPipe2, streamInfos);
    pTEST1->ConfigSensor(pPipe2);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe2);
    pTEST1->AllocateStreamBuffers(pPipe2);
    pTEST1->SetupStreamBuffer(pPipe2);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe2);  // set vsync(sof) event

    exp_table[L_EXPOSURE].shutter = 1233;
    exp_table[L_EXPOSURE].gain = 1147;
    pTEST1->QueSensorCtrl(pPipe2, V4L2_CID_MTK_STAGGER_AE_CTRL,
                            exp_table, IMMEDIATEMODE);

    pTEST1->StreamOn(pPipe2);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      exp_table[L_EXPOSURE].shutter = 1233 + (1233 / pTEST1->m_capture_num) * i;
      exp_table[L_EXPOSURE].gain = 1147 + (1147 / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe2, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe2);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          void* vaddr;
          buffer_index = pTEST1->DeqBuf(pPipe2);
          LOGD("buffer_index:%d\n", buffer_index);
          if (buffer_index != -1) {
            vaddr = pTEST1->GetBufVa(pPipe2, buffer_index,
                              NODE_ID_SV_MAIN_STREAM);
            if (vaddr != NULL) {
              LOGD("vaddr:%p\n", vaddr);
            }
            pTEST1->UpdateRequestFDs(buffer_index);
          }
        } else {
          usleep(3000);
        }
      }
    });
    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent(pPipe2);  // wait sof
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      exp_table[L_EXPOSURE].shutter = 1233 + (1233 / pTEST1->m_capture_num) * i;
      exp_table[L_EXPOSURE].gain = 1147 + (1147 / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe2, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe2);
      pTEST1->QueueRequestFD();
    }
    LOGD("[test]End loop");
    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff(pPipe2);

    pTEST1->FreeStreamBuffers(pPipe2);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIon();
    pTEST1->Deint();
    pTEST1->TimerStop();
    delete pPipe2;
    pPipe2 = NULL;
  });
  main.join();
  pTEST1->SetTimerTimeout(12000);

  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(SALMgr, SingleStreamWithSensor3) {
  MGR_SAL* pTEST1 = new MGR_SAL();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithSensor3+\n");

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
    struct SALVideoNodeInfo imgoInfo;
    std::vector<struct SALVideoNodeInfo> streamInfos;
    int exp_num = 1;
    struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

    PipeDepolymemt* pPipe3 = new PipeDepolymemt(PIPE3);
    pPipe3->rawUsage = NO_RAW;
    pPipe3->svUsage = SINGLE_CAMSV;

    imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
    imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.stride = 0;
    imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG10;
    imgoInfo.request_fd = 0;
    imgoInfo.mPrvIMemInfo = NULL;
    streamInfos.push_back(imgoInfo);

    pTEST1->Int();  // do one time only
    pTEST1->mSensorMode = NORMAL;
    pTEST1->m_num_buffers = 1;
    pTEST1->m_capture_num = 10;
    pTEST1->staggerExposureNums = exp_num;
    pTEST1->hasdumpbuf = 1;

    pPipe3->sensorInfo.id = MAIN2_CAM;
    pPipe3->sensorInfo.size.w = pTEST1->testmdlSize().w;
    pPipe3->sensorInfo.size.h = pTEST1->testmdlSize().h;
    pPipe3->sensorInfo.sensorMode = NORMAL;
    pPipe3->sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;

    pTEST1->ConfigPipe(pPipe3, streamInfos);
    pTEST1->ConfigSensor(pPipe3);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe3);
    pTEST1->AllocateStreamBuffers(pPipe3);
    pTEST1->SetupStreamBuffer(pPipe3);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe3);  // set vsync(sof) event

    exp_table[L_EXPOSURE].shutter = 1233;
    exp_table[L_EXPOSURE].gain = 1147;
    pTEST1->QueSensorCtrl(pPipe3, V4L2_CID_MTK_STAGGER_AE_CTRL,
                            exp_table, IMMEDIATEMODE);

    pTEST1->StreamOn(pPipe3);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      exp_table[L_EXPOSURE].shutter = 1233 + (1233 / pTEST1->m_capture_num) * i;
      exp_table[L_EXPOSURE].gain = 1147 + (1147 / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe3, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe3);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          void* vaddr;
          buffer_index = pTEST1->DeqBuf(pPipe3);
          LOGD("buffer_index:%d\n", buffer_index);
          if (buffer_index != -1) {
            vaddr = pTEST1->GetBufVa(pPipe3, buffer_index,
                              NODE_ID_SV_MAIN_STREAM);
            if (vaddr != NULL) {
              LOGD("vaddr:%p\n", vaddr);
            }
            pTEST1->UpdateRequestFDs(buffer_index);
          }
        } else {
          usleep(3000);
        }
      }
    });
    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent(pPipe3);  // wait sof
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      exp_table[L_EXPOSURE].shutter = 1233 + (1233 / pTEST1->m_capture_num) * i;
      exp_table[L_EXPOSURE].gain = 1147 + (1147 / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe3, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe3);
      pTEST1->QueueRequestFD();
    }
    LOGD("[test]End loop");
    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff(pPipe3);

    pTEST1->FreeStreamBuffers(pPipe3);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIon();
    pTEST1->Deint();
    pTEST1->TimerStop();
    delete pPipe3;
    pPipe3 = NULL;
  });
  main.join();
  pTEST1->SetTimerTimeout(12000);

  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(SALMgr, SingleStreamWithSensor5) {
  MGR_SAL* pTEST1 = new MGR_SAL();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithSensor5+\n");

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
    struct SALVideoNodeInfo imgoInfo;
    std::vector<struct SALVideoNodeInfo> streamInfos;
    int exp_num = 1;
    struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

    PipeDepolymemt* pPipe5 = new PipeDepolymemt(PIPE5);
    pPipe5->rawUsage = NO_RAW;
    pPipe5->svUsage = SINGLE_CAMSV;

    imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    imgoInfo.width = SAL_WIN_SIZE_X_SENSOR;
    imgoInfo.height = SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.stride = 0;
    imgoInfo.sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR;
    imgoInfo.pixelformat = V4L2_PIX_FMT_SGRBG10;
    imgoInfo.request_fd = 0;
    imgoInfo.mPrvIMemInfo = NULL;
    streamInfos.push_back(imgoInfo);

    pTEST1->Int();  // do one time only
    pTEST1->mSensorMode = NORMAL;
    pTEST1->m_num_buffers = 1;
    pTEST1->m_capture_num = 10;
    pTEST1->staggerExposureNums = exp_num;
    pTEST1->hasdumpbuf = 1;

    pPipe5->sensorInfo.id = MAIN3_CAM;
    pPipe5->sensorInfo.size.w = pTEST1->testmdlSize().w;
    pPipe5->sensorInfo.size.h = pTEST1->testmdlSize().h;
    pPipe5->sensorInfo.sensorMode = NORMAL;
    pPipe5->sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;

    pTEST1->ConfigPipe(pPipe5, streamInfos);
    pTEST1->ConfigSensor(pPipe5);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe5);
    pTEST1->AllocateStreamBuffers(pPipe5);
    pTEST1->SetupStreamBuffer(pPipe5);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe5);  // set vsync(sof) event

    exp_table[L_EXPOSURE].shutter = 1233;
    exp_table[L_EXPOSURE].gain = 1147;
    pTEST1->QueSensorCtrl(pPipe5, V4L2_CID_MTK_STAGGER_AE_CTRL,
                            exp_table, IMMEDIATEMODE);

    pTEST1->StreamOn(pPipe5);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      exp_table[L_EXPOSURE].shutter = 1233 + (1233 / pTEST1->m_capture_num) * i;
      exp_table[L_EXPOSURE].gain = 1147 + (1147 / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe5, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe5);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          void* vaddr;
          buffer_index = pTEST1->DeqBuf(pPipe5);
          LOGD("buffer_index:%d\n", buffer_index);
          if (buffer_index != -1) {
            vaddr = pTEST1->GetBufVa(pPipe5, buffer_index,
                              NODE_ID_SV_MAIN_STREAM);
            if (vaddr != NULL) {
              LOGD("vaddr:%p\n", vaddr);
            }
            pTEST1->UpdateRequestFDs(buffer_index);
          }
        } else {
          usleep(3000);
        }
      }
    });
    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent(pPipe5);  // wait sof
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      exp_table[L_EXPOSURE].shutter = 1233 + (1233 / pTEST1->m_capture_num) * i;
      exp_table[L_EXPOSURE].gain = 1147 + (1147 / pTEST1->m_capture_num) * i;

      pTEST1->QueSensorCtrl(pPipe5, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe5);
      pTEST1->QueueRequestFD();
    }
    LOGD("[test]End loop");
    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff(pPipe5);

    pTEST1->FreeStreamBuffers(pPipe5);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIon();
    pTEST1->Deint();
    pTEST1->TimerStop();
    delete pPipe5;
    pPipe5 = NULL;
  });
  main.join();
  pTEST1->SetTimerTimeout(12000);

  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(SALMgr, SingleStreamWithStagger3) {
  MGR_SAL* pTEST1 = new MGR_SAL();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithStagger3+\n");

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
    struct SALVideoNodeInfo imgoInfo;
    struct SALVideoNodeInfo yuvo1Info;
    struct SALVideoNodeInfo metaStatCfgInfo;
    struct SALVideoNodeInfo metaStat0Info;
    struct SALVideoNodeInfo metaStat1Info;
    struct SALVideoNodeInfo metaStat2Info;
    std::vector<struct SALVideoNodeInfo> streamInfos;
    int exp_num = 3;
    struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE1);
    pPipe1->rawUsage = SINGLE_RAW;
    pPipe1->svUsage = NO_CAMSV;

    // raw imgo
    imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
    imgoInfo.width = SAL_WIN_SIZE_X_3EXP_SENSOR;
    imgoInfo.height = SAL_WIN_SIZE_Y_3EXP_SENSOR;
    imgoInfo.stride = 0;  // need query
    imgoInfo.sizeimage = SAL_WIN_SIZE_X_3EXP_SENSOR *
                     SAL_WIN_SIZE_Y_3EXP_SENSOR * 3 * 3;  // need query
    imgoInfo.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    imgoInfo.request_fd = 0;
    imgoInfo.mPrvIMemInfo = NULL;
    streamInfos.push_back(imgoInfo);
#if 0
    // raw yuvo1
    yuvo1Info.memory_type = V4L2_MEMORY_DMABUF;
    yuvo1Info.nodeId = NODE_ID_YUVO_1;
    yuvo1Info.width = SAL_WIN_SIZE_X_3EXP_SENSOR;
    yuvo1Info.height = SAL_WIN_SIZE_Y_3EXP_SENSOR;
    yuvo1Info.stride = 800;  // need query
    yuvo1Info.sizeimage = SAL_WIN_SIZE_X_3EXP_SENSOR *
                     SAL_WIN_SIZE_Y_3EXP_SENSOR * 3;  // need query
    yuvo1Info.pixelformat = V4L2_PIX_FMT_MTISP_NV12_10P;
    yuvo1Info.crop = {
                .left = 0,
                .top = 0,
                .width = SAL_WIN_SIZE_X_3EXP_SENSOR,
                .height = SAL_WIN_SIZE_Y_3EXP_SENSOR,
              };
    streamInfos.push_back(yuvo1Info);

    // raw metaStatCfg
    metaStatCfgInfo.memory_type = V4L2_MEMORY_DMABUF;
    metaStatCfgInfo.nodeId = NODE_ID_META_STATS_CFG;
    metaStatCfgInfo.sizeimage = 200 * SZ_1K;
    metaStatCfgInfo.pixelformat = V4L2_META_FMT_MTISP_PARAMS;
    streamInfos.push_back(metaStatCfgInfo);

    // raw metaStat0
    metaStat0Info.memory_type = V4L2_MEMORY_DMABUF;
    metaStat0Info.nodeId = NODE_ID_META_STATS_0;
    metaStat0Info.sizeimage = 900 * SZ_1K;
    metaStat0Info.pixelformat = V4L2_META_FMT_MTISP_3A;
    streamInfos.push_back(metaStat0Info);

    // raw metaStat1
    metaStat1Info.memory_type = V4L2_MEMORY_DMABUF;
    metaStat1Info.nodeId = NODE_ID_META_STATS_1;
    metaStat1Info.sizeimage = 900 * SZ_1K;
    metaStat1Info.pixelformat = V4L2_META_FMT_MTISP_AF;
    streamInfos.push_back(metaStat1Info);

    // raw metaStat2
    metaStat2Info.memory_type = V4L2_MEMORY_DMABUF;
    metaStat2Info.nodeId = NODE_ID_META_STATS_2;
    metaStat2Info.sizeimage = 700 * SZ_1K;
    metaStat2Info.pixelformat = V4L2_META_FMT_MTISP_LCS;
    streamInfos.push_back(metaStat2Info);
#endif

    pTEST1->Int();  // do one time only
    pTEST1->mSensorMode = NORMAL;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_capture_num = 10;
    pTEST1->staggerExposureNums = exp_num;
    pTEST1->hasdumpbuf = 1;

    pPipe1->sensorInfo.id = MAIN_CAM;
    pPipe1->sensorInfo.size.w = pTEST1->testmdlSize().w;
    pPipe1->sensorInfo.size.h = pTEST1->testmdlSize().h;
    pPipe1->sensorInfo.sensorMode = NORMAL;
    pPipe1->sensorInfo.fps = 30;
    // IMX766 for 3 stagger
    pPipe1->sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_CUSTOM10;

    pTEST1->ConfigPipe(pPipe1, streamInfos);
    pTEST1->ConfigSensor(pPipe1);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe1);
    pTEST1->AllocateStreamBuffers(pPipe1);
    pTEST1->SetupStreamBuffer(pPipe1);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

    /* imx766 shutter format: [(24 + 12n) * 1000] + 6555 */
    exp_table[L_EXPOSURE].shutter = 918555;
    exp_table[L_EXPOSURE].gain = 1147 * 8;
    exp_table[M_EXPOSURE].shutter = 918555;
    exp_table[M_EXPOSURE].gain = 1147 * 4;
    exp_table[S_EXPOSURE].shutter = 918555;
    exp_table[S_EXPOSURE].gain = 1147;
    pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                            exp_table, IMMEDIATEMODE);

    pTEST1->StreamOn(pPipe1);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      exp_table[L_EXPOSURE].shutter = 918555 + 12000 * i;
      exp_table[L_EXPOSURE].gain = 1147 * 8;
      exp_table[M_EXPOSURE].shutter = 918555 + 12000 * i;
      exp_table[M_EXPOSURE].gain = 1147 * 4;
      exp_table[S_EXPOSURE].shutter = 918555 + 12000 * i;
      exp_table[S_EXPOSURE].gain = 1147;
      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          void* vaddr;
          buffer_index = pTEST1->DeqBuf(pPipe1);
          LOGD("buffer_index:%d\n", buffer_index);
          if (buffer_index != -1) {
            vaddr = pTEST1->GetBufVa(pPipe1, buffer_index,
                              NODE_ID_MAIN_STREAM);
            if (vaddr != NULL) {
              LOGD("vaddr:%p\n", vaddr);
            }
            pTEST1->UpdateRequestFDs(buffer_index);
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
      exp_table[L_EXPOSURE].shutter = 918555 + 12000 * i;
      exp_table[L_EXPOSURE].gain = 1147 * 8;
      exp_table[M_EXPOSURE].shutter = 918555 + 12000 * i;
      exp_table[M_EXPOSURE].gain = 1147 * 4;
      exp_table[S_EXPOSURE].shutter = 918555 + 12000 * i;
      exp_table[S_EXPOSURE].gain = 1147;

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
  MGR_SAL* pTEST1 = new MGR_SAL();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithStagger2+\n");

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
    struct SALVideoNodeInfo imgoInfo;
    struct SALVideoNodeInfo yuvo1Info;
    struct SALVideoNodeInfo metaStatCfgInfo;
    struct SALVideoNodeInfo metaStat0Info;
    struct SALVideoNodeInfo metaStat1Info;
    struct SALVideoNodeInfo metaStat2Info;
    std::vector<struct SALVideoNodeInfo> streamInfos;
    int exp_num = 2;
    struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE1);
    pPipe1->rawUsage = SINGLE_RAW;
    pPipe1->svUsage = NO_CAMSV;

    // raw imgo
    imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
    imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
    imgoInfo.width = SAL_WIN_SIZE_X_3EXP_SENSOR;
    imgoInfo.height = SAL_WIN_SIZE_Y_3EXP_SENSOR;
    imgoInfo.stride = 0;  // need query
    imgoInfo.sizeimage = SAL_WIN_SIZE_X_3EXP_SENSOR *
                     SAL_WIN_SIZE_Y_3EXP_SENSOR * 3 * 3;  // need query
    imgoInfo.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    imgoInfo.request_fd = 0;
    imgoInfo.mPrvIMemInfo = NULL;
    streamInfos.push_back(imgoInfo);
#if 0
    // raw yuvo1
    yuvo1Info.memory_type = V4L2_MEMORY_DMABUF;
    yuvo1Info.nodeId = NODE_ID_YUVO_1;
    yuvo1Info.width = SAL_WIN_SIZE_X_3EXP_SENSOR;
    yuvo1Info.height = SAL_WIN_SIZE_Y_3EXP_SENSOR;
    yuvo1Info.stride = 800;  // need query
    yuvo1Info.sizeimage = SAL_WIN_SIZE_X_3EXP_SENSOR *
                     SAL_WIN_SIZE_Y_3EXP_SENSOR * 3;  // need query
    yuvo1Info.pixelformat = V4L2_PIX_FMT_MTISP_NV12_10P;
    yuvo1Info.crop = {
                .left = 0,
                .top = 0,
                .width = SAL_WIN_SIZE_X_3EXP_SENSOR,
                .height = SAL_WIN_SIZE_Y_3EXP_SENSOR,
              };
    streamInfos.push_back(yuvo1Info);

    // raw metaStatCfg
    metaStatCfgInfo.memory_type = V4L2_MEMORY_DMABUF;
    metaStatCfgInfo.nodeId = NODE_ID_META_STATS_CFG;
    metaStatCfgInfo.sizeimage = 200 * SZ_1K;
    metaStatCfgInfo.pixelformat = V4L2_META_FMT_MTISP_PARAMS;
    streamInfos.push_back(metaStatCfgInfo);

    // raw metaStat0
    metaStat0Info.memory_type = V4L2_MEMORY_DMABUF;
    metaStat0Info.nodeId = NODE_ID_META_STATS_0;
    metaStat0Info.sizeimage = 900 * SZ_1K;
    metaStat0Info.pixelformat = V4L2_META_FMT_MTISP_3A;
    streamInfos.push_back(metaStat0Info);

    // raw metaStat1
    metaStat1Info.memory_type = V4L2_MEMORY_DMABUF;
    metaStat1Info.nodeId = NODE_ID_META_STATS_1;
    metaStat1Info.sizeimage = 900 * SZ_1K;
    metaStat1Info.pixelformat = V4L2_META_FMT_MTISP_AF;
    streamInfos.push_back(metaStat1Info);

    // raw metaStat2
    metaStat2Info.memory_type = V4L2_MEMORY_DMABUF;
    metaStat2Info.nodeId = NODE_ID_META_STATS_2;
    metaStat2Info.sizeimage = 700 * SZ_1K;
    metaStat2Info.pixelformat = V4L2_META_FMT_MTISP_LCS;
    streamInfos.push_back(metaStat2Info);
#endif

    pTEST1->Int();  // do one time only
    pTEST1->mSensorMode = NORMAL;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_capture_num = 10;
    pTEST1->staggerExposureNums = exp_num;
    pTEST1->hasdumpbuf = 1;

    pPipe1->sensorInfo.id = MAIN_CAM;
    pPipe1->sensorInfo.size.w = pTEST1->testmdlSize().w;
    pPipe1->sensorInfo.size.h = pTEST1->testmdlSize().h;
    pPipe1->sensorInfo.sensorMode = NORMAL;
    pPipe1->sensorInfo.fps = 30;
    // IMX766 for 2 stagger
    pPipe1->sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_CUSTOM4;

    pTEST1->ConfigPipe(pPipe1, streamInfos);
    pTEST1->ConfigSensor(pPipe1);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe1);
    pTEST1->AllocateStreamBuffers(pPipe1);
    pTEST1->SetupStreamBuffer(pPipe1);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

    /* imx766 shutter format: [(24 + 12n) * 1000] + 6555 */
    exp_table[L_EXPOSURE].shutter = 918555;
    exp_table[L_EXPOSURE].gain = 1147 * 4;
    exp_table[S_EXPOSURE].shutter = 918555;
    exp_table[S_EXPOSURE].gain = 1147;
    pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                            exp_table, IMMEDIATEMODE);

    pTEST1->StreamOn(pPipe1);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      exp_table[L_EXPOSURE].shutter = 918555 + 12000 * i;
      exp_table[L_EXPOSURE].gain = 1147 * 4;
      exp_table[S_EXPOSURE].shutter = 918555 + 12000 * i;
      exp_table[S_EXPOSURE].gain = 1147;
      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                              exp_table, NORMALMODE);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          void* vaddr;
          buffer_index = pTEST1->DeqBuf(pPipe1);
          LOGD("buffer_index:%d\n", buffer_index);
          if (buffer_index != -1) {
            vaddr = pTEST1->GetBufVa(pPipe1, buffer_index,
                              NODE_ID_MAIN_STREAM);
            if (vaddr != NULL) {
              LOGD("vaddr:%p\n", vaddr);
            }
            pTEST1->UpdateRequestFDs(buffer_index);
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
      exp_table[L_EXPOSURE].shutter = 918555 + 12000 * i;
      exp_table[L_EXPOSURE].gain = 1147 * 4;
      exp_table[S_EXPOSURE].shutter = 918555 + 12000 * i;
      exp_table[S_EXPOSURE].gain = 1147;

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

