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
#define LOG_TAG "p1_test_v1_ut"

#include "v4l2_test/p1_test_v1.h"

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

#include "./meta_default.h"
#include "./ut_utils.h"

#define TIMESTRING_L 256
#define CTIMER_STRING_L 26
#define TIMEVAL_USEC_L 6

// TODO(MTK): define a meaningful MOD name
CAM_ULOG_DECLARE_MODULE_ID(MOD_DRV_COMMON)

#define USE_GTEST
#ifdef USE_GTEST
class P1Test : public testing::Test
#else
class P1Test
#endif
{
  int Lunch_ccd();

 public:
  static void SetUpTestCase() { LOGD("test start \n"); }

  static void TearDownTestCase() { LOGD("test end \n"); }
};

auto TEST_P1::readInputMeta(mtk_cam_uapi_meta_raw_stats_cfg* meta_config) {
  auto fname = dump_prefix + sstr("tuning_P1_3_3.meta");
  LOGD("fname %s", fname.c_str());
  auto addr = meta_config;
  auto size = sizeof(*meta_config);
  BinaryReader(fname).read(addr, size);

  return nullptr;
}

p1WinSize TEST_P1::testmdlSize() {
  if (mSensorMode == TEST_PATTERN)
    return p1WinSize{P1_WIN_SIZE_X, P1_WIN_SIZE_Y};
  else if (subsample_ratio == 4)
    return p1WinSize{P1_WIN_SIZE_X_120FPS_SENSOR, P1_WIN_SIZE_Y_120FPS_SENSOR};
  else if (subsample_ratio == 8)
    return p1WinSize{P1_WIN_SIZE_X_240FPS_SENSOR, P1_WIN_SIZE_Y_240FPS_SENSOR};
  else if (staggerExposureNums == 3)
    return p1WinSize{P1_WIN_SIZE_X_3EXP_SENSOR, P1_WIN_SIZE_Y_3EXP_SENSOR};
  else
    return p1WinSize{P1_WIN_SIZE_X_SENSOR, P1_WIN_SIZE_Y_SENSOR};
}

void TEST_P1::ConfigStreamBuffer(PipeDepolymemt* pipe) {
  for (struct p1VideoNodeInfo& info : pipe->m_node_infos) {
    QueryCap(info);
    QueryFormats(info);
    SetSubdevPadFormat(pipe, info);
    SetFormat(info);
  }
}
void TEST_P1::SetupStreamBuffer(PipeDepolymemt* pipe) {
  for (struct p1VideoNodeInfo& info : pipe->m_node_infos) {
    if (info.nodeId == NODE_ID_META_STATS_CFG)
      MetaInConfig(info);
    if (info.nodeId == NODE_ID_RZH1N2TO_1 ||
        info.nodeId == NODE_ID_RZH1N2TO_2 || info.nodeId == NODE_ID_DRZS4NO_2)
      ImgSetCrop(info);
    SetupBuffers(info);
  }
}

void TEST_P1::MetaInConfig(struct p1VideoNodeInfo& info) {
  int i;

  LOGD("mapped.size:%d", info.mapped.size());
  for (i = 0; i < info.mapped.size(); i++) {
    if (info.mapped[i])
      loadMetaConfig(
          (struct mtk_cam_uapi_meta_raw_stats_cfg*)(intptr_t)info.mapped[i]);
  }
}

void TEST_P1::loadMetaConfig(mtk_cam_uapi_meta_raw_stats_cfg* meta_config) {
  memset(meta_config, 0, sizeof(*meta_config));

  /* STATS_0 */
  set_default_ae_awb(meta_config, testmdlSize().w, testmdlSize().h);
  set_default_ltms(meta_config);
  set_default_flk(meta_config, testmdlSize().w, testmdlSize().h);
  set_default_tsf(meta_config);
  /* STATS_1 */
  set_default_af(meta_config, testmdlSize().w, testmdlSize().h);
  /*main path*/
  set_default_bpc_rN(meta_config, 1);
  set_default_obc_rN(meta_config, 1);
  if (staggerExposureNums) {
    LOGD("UT: set_default_fus\n");
    set_default_fus(meta_config);
  }
  set_default_cac(meta_config);
  set_default_dgn(meta_config);
  // set_default_lsc(meta_config);
  set_default_wb(meta_config);
  set_default_hlr(meta_config);
  set_default_ltm(meta_config);
  /* yuv */
  set_default_dm(meta_config, testmdlSize().w, testmdlSize().h);
  set_default_ccm_rN(meta_config, 1);
  set_default_ccm_rN(meta_config, 2);
  set_default_ccm_rN(meta_config, 3);
  set_default_ggm_rN(meta_config, 1);
  set_default_ggm_rN(meta_config, 2);
  set_default_ggm_rN(meta_config, 3);
  set_default_g2c_rN(meta_config, 1);
  set_default_g2c_rN(meta_config, 2);
  set_default_g2c_rN(meta_config, 3);
}
int TEST_P1::Lunch_ccd() {
  auto handle = dlopen("libccd.so", RTLD_NOW);

  if (!handle) {
    LOGE("dlerror: %s", dlerror());
    return -1;
  }

  auto fn_init = (void (*)(void))dlsym(handle, "ccd_init");
  if (!fn_init) {
    LOGE("dlerror: %s", dlerror());
    return -1;
  }

  (*fn_init)();

  LOGD("[TEMP] sleep 500ms to wait ccd ready...");
  std::this_thread::sleep_for(std::chrono::milliseconds(500));

  return 0;
}

/* if V4L2_META_FMT_MTISP_PARAMS hasn't been defined, workaround it */
#ifndef V4L2_META_FMT_MTISP_PARAMS
#warning "V4L2_META_FMT_MTISP_PARAMS is supposed to be defined"

template <int a, int b, int c, int d>
struct FourCC {
  static constexpr const unsigned int value =
      (((((d << 8) | c) << 8) | b) << 8) | a;
};

#define V4L2_META_FMT_MTISP_PARAMS FourCC<'M', 'T', 'f', 'p'>::value

#endif

inline std::string FormatToString(int32_t format) {
  return std::string(reinterpret_cast<char*>(&format), 4);
}

inline char* CurrentTime(char* time_string) {
  time_t current_time;
  char cTimeString[CTIMER_STRING_L];
  struct timeval tv;

  current_time = time(NULL);
  gettimeofday(&tv, NULL);

  ctime_r(&current_time, cTimeString);
  snprintf(time_string, (CTIMER_STRING_L + TIMEVAL_USEC_L) * sizeof(char),
           "%.19s.%d", cTimeString, tv.tv_usec);
  return time_string;
}

TEST_P1::TEST_P1(struct p1_info p1info) {
  LOGD(
      "=============================== P1 start "
      "===============================\n");
  m_num_buffers = p1info.num_buffers;
  hasdumpbuf = p1info.dumpbuf;
}

int TEST_P1::VideoNodeSubscribeevent(std::shared_ptr<MediaEntity> Entity,
                                     int event) {
  int status = 0;

  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(Entity_desc);
  string devname = videonode->Name();
  string task_name;

  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->Subscribeevent";
  LOGD("==%s==", task_name.c_str());
  status = videonode->SubscribeEvent(event);
  if (status < 0) {
    LOGE("VideoNodeSubscribeevent %s Error, (err = %d)\n", devname.c_str(),
         status);
  }
  LOGD("VideoNodeSubscribeevent %s success, event(%x)", devname.c_str(), event);
  return status;
}
int TEST_P1::VideoNodeDeqeventReqDrained(std::shared_ptr<MediaEntity> Entity) {
  int status = 0;
  int poll_status;
  char time_string[256];
  struct pollfd pfd = {0, 0, 0};
  string task_name;

  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(Entity_desc);

  struct v4l2_event event;
  poll_status = videonode->Poll(33, &pfd);
  LOGD("VideoNodeDeqeventReqDrained poll_status(%d)\n", poll_status);
  switch (poll_status) {
    case 0: {
      LOGD("VideoNodeDeqevent timeout");
      status = -1;
      return status;
    } break;
    case -1: {
      LOGD("VideoNodeDeqevent errno(0x%x)", errno);
      status = -1;
      return status;
    } break;
    default: {
      if (pfd.revents & POLLPRI) {
        status = videonode->DequeueEvent(&event);
        if (status < 0)
          LOGE("VideoNodeDeqeventReqDrained Error, (err = %d)", status);
        LOGD("VideoNodeDeqeventReqDrained success, event(%x)\n", event);

        switch (event.type) {
          case V4L2_EVENT_REQUEST_DRAINED: {
            LOGD("V4L2_EVENT_REQUEST_DRAINED %s\n", CurrentTime(time_string));
          } break;
          default:
            break;
        }
      } else {
        status = -1;
        // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR) <<task_name <<" :no
        // POLLPRI found";
        return status;
      }
    } break;
  }
  return 0;
}

int TEST_P1::VideoNodeDeqevent(std::shared_ptr<MediaEntity> Entity) {
  int status = 0;
  int poll_status;
  char time_string[256];
  struct pollfd pfd = {0, 0, 0};
  string task_name;

  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(Entity_desc);

  string devname = videonode->Name();
  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->Deqevent";
  LOGD("==%s==", task_name.c_str());
  struct v4l2_event event;
  poll_status = videonode->Poll(33, &pfd);
  LOGD("VideoNodeDeqevent %s poll_status(%d)\n", devname.c_str(), poll_status);
  switch (poll_status) {
    case 0: {
      LOGD("VideoNodeDeqevent timeout");
      status = -1;
      // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR) <<task_name <<" :poll FD
      // timeout";
      return status;
    } break;
    case -1: {
      LOGD("VideoNodeDeqevent errno(0x%x)", errno);
      status = -1;
      // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR) <<task_name <<" :error";
      return status;
    } break;
    default: {
      if (pfd.revents & POLLPRI) {
        status = videonode->DequeueEvent(&event);
        if (status < 0)
          LOGE("VideoNodeDeqevent %s Error, (err = %d)", devname.c_str(),
               status);

        // LOGD("VideoNodeDeqevent %s success, event(%x)\n", devname.c_str(),
        // event);

        switch (event.type) {
          case V4L2_EVENT_FRAME_SYNC: {
            // LOGD("V4L2_EVENT_FRAME_SYNC frame_number(%d) %s\n",
            // event.u.frame_sync.frame_sequence, CurrentTime(time_string));
          } break;
          default:
            break;
        }
      } else {
        status = -1;
        // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR) <<task_name <<" :no
        // POLLPRI found";
        return status;
      }
    } break;
  }
  return 0;
}

int TEST_P1::VideoNodeUnsubscribeevent(std::shared_ptr<MediaEntity> Entity,
                                       int event) {
  int status = 0;

  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(Entity_desc);
  string task_name;

  string devname = videonode->Name();
  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->UnsubscribeEvent";
  LOGD("==== %s VideoNodeUnsubscribeevent", devname.c_str());
  status = videonode->UnsubscribeEvent(event);
  if (status < 0) {
    LOGE("VideoNodeUnsubscribeevent %s Error, (err = %d)", devname.c_str(),
         status);
  }
  LOGD("VideoNodeUnsubscribeevent %s success, event(%x)\n", devname.c_str(),
       event);
  return 0;
}

enum v4l2_buf_type TEST_P1::VideoNodeGetBufType(
    std::shared_ptr<MediaEntity> Entity) {
  std::shared_ptr<V4L2VideoNode> videonode;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);

  return videonode->GetBufferType();
}

int TEST_P1::SubVideoNodeQueryFormats(
    unsigned int pad,
    std::shared_ptr<MediaEntity> Entity,
    map<unsigned int, std::vector<SizeRange>> formats) {
  std::shared_ptr<V4L2Subdevice> videonode;
  struct media_entity_desc entity;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(entity);

  if (pad >= entity.pads) {
    LOGE("SubVideoNodeQueryFormats : Invalid pad: %u", pad);
    return -1;
  }

  for (unsigned int code : videonode->enumPadCodes(pad)) {
    std::vector<SizeRange> sizes = videonode->enumPadSizes(pad, code);
    if (sizes.empty()) {
      LOGE("%s : code %d, videonode->enumPadSizes failed", __FUNCTION__, code);
      return -1;
    }
    formats.insert(std::make_pair(code, sizes));
  }
  if (formats.size() == 0) {
    LOGE("%s : pad %d, videonode->enumPadCodes failed", __FUNCTION__, pad);
    return -1;
  }
  return 0;
}

int TEST_P1::SubVideoNodeEnumSetFrameIntervals(
    std::shared_ptr<MediaEntity> Entity,
    struct v4l2_subdev_format& Format) {
  std::shared_ptr<V4L2Subdevice> subvideonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_subdev_frame_interval frame_intervals;
  std::vector<v4l2_fract> intervals;
  int status;
  string task_name;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)subvideonode);
  Entity->getEntityDesc(Entity_desc);

  task_name = Entity_desc.name;
  task_name = task_name + " :subvideonode->SubVideoNodeEnumFrameIntervals";
  LOGD("==%s==", task_name.c_str());
  intervals = subvideonode->enumFrameIntervals(
      Format.format.code, Format.format.width, Format.format.height);
  for (int i = 0; i < intervals.size(); i++) {
    LOGD("[%s] i=%d, frameinterval %d/%d", __FUNCTION__, i,
         intervals[i].numerator, intervals[i].denominator);
    if (subsample_ratio == 0 &&
        (intervals[i].denominator / intervals[i].numerator) == 30) {
      frame_intervals.pad = 0;
      frame_intervals.interval.numerator = intervals[i].numerator;
      frame_intervals.interval.denominator = intervals[i].denominator;
      LOGD("[%s] result i=%d, frameinterval %d/%d", __FUNCTION__, i,
           frame_intervals.interval.numerator,
           frame_intervals.interval.denominator);
      break;
    }
  if (subsample_ratio == 4 &&
        (intervals[i].denominator / intervals[i].numerator) == 120) {
      frame_intervals.pad = 0;
      frame_intervals.interval.numerator = intervals[i].numerator;
      frame_intervals.interval.denominator = intervals[i].denominator;
      LOGD("[%s] result i=%d, frameinterval %d/%d", __FUNCTION__, i,
           frame_intervals.interval.numerator,
           frame_intervals.interval.denominator);
      break;
    }
  }
  status = subvideonode->SetFrameInterval(frame_intervals);
  LOGD("[%s:%d] which=%d format: code=0x%x, w=%d, h=%d", __FUNCTION__,
       Format.pad, Format.which, Format.format.code, Format.format.width,
       Format.format.height);

  return 0;
}

int TEST_P1::SubVideoNodeSetFormat(std::shared_ptr<MediaEntity> Entity,
                                   struct v4l2_subdev_format& Format) {
  std::shared_ptr<V4L2Subdevice> subvideonode;
  struct media_entity_desc Entity_desc;
  int status, w, h, code;
  string task_name;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)subvideonode);
  Entity->getEntityDesc(Entity_desc);

  task_name = Entity_desc.name;
  task_name = task_name + " :subvideonode->SetFormat";
  LOGD("==%s==", task_name.c_str());
  status = subvideonode->SetFormat(Format);
  if (status < 0 && Format.which == V4L2_SUBDEV_FORMAT_ACTIVE) {
    LOGE("%s : set format failed", __FUNCTION__);
    return status;
  }

  status = subvideonode->GetPadFormat(Format.pad, &w, &h, &code, Format.which);
  if (status < 0 && Format.which == V4L2_SUBDEV_FORMAT_ACTIVE) {
    LOGE("%s : get pad format failed", __FUNCTION__);
    return status;
  }
  Format.format.width = w;
  Format.format.height = h;
  Format.format.code = code;
  LOGD("[%s:%d] which=%d format:w=%d, h=%d, code=0x%x", __FUNCTION__,
       Format.pad, Format.which, w, h, code);

  return 0;
}

int TEST_P1::SubVideoNodeGetFormat(std::shared_ptr<MediaEntity> Entity,
                                   struct v4l2_subdev_format& Format) {
  std::shared_ptr<V4L2Subdevice> subvideonode;
  struct media_entity_desc Entity_desc;
  int status, w, h, code;
  string task_name;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)subvideonode);
  Entity->getEntityDesc(Entity_desc);

  task_name = Entity_desc.name;
  task_name = task_name + " :subvideonode->getFormat";
  LOGD("==%s==", task_name.c_str());
  status = subvideonode->GetPadFormat(Format.pad, &w, &h, &code, Format.which);
  if (status < 0) {
    LOGE("%s : get pad foramt failed", __FUNCTION__);
    return status;
  }
  Format.format.width = w;
  Format.format.height = h;
  Format.format.code = code;
  LOGD("[%s:%d] which=%d format:w=%d, h=%d, code=0x%x", __FUNCTION__,
       Format.pad, Format.which, w, h, code);

  return 0;
}

int TEST_P1::SubVideoNodeGetControl(std::shared_ptr<MediaEntity> Entity,
                                    int control_id,
                                    int* control_value) {
  std::shared_ptr<V4L2Subdevice> subvideonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_control control = {};
  int status;
  string task_name;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)subvideonode);
  Entity->getEntityDesc(Entity_desc);

  task_name = Entity_desc.name;
  task_name = task_name + " :subvideonode->GetControl";
  status = subvideonode->GetControl(control_id, control_value);
  if (status < 0) {
    LOGE("%s : GetControl :0x%x with value : %d failed error:%s", __FUNCTION__,
         control_id, *control_value, strerror(errno));
    return status;
  }
  LOGD("==%s==id:0x%x, get control value:%d", task_name.c_str(), control_id,
       *control_value);
  return 0;
}
int TEST_P1::SubVideoNodeSetControl(std::shared_ptr<MediaEntity> Entity,
                                    int control_id,
                                    int control_value,
                                    int request_fd) {
  std::shared_ptr<V4L2Subdevice> subvideonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_queryctrl query_ctrl;
  struct v4l2_control control = {};
  int status;
  string task_name;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)subvideonode);
  Entity->getEntityDesc(Entity_desc);
  task_name = Entity_desc.name;
  task_name = task_name + " :subvideonode->QueryControl";
  LOGD("==%s==", task_name.c_str());
  query_ctrl.id = control_id;
  status = subvideonode->QueryControl(&query_ctrl);
  if (status < 0) {
    LOGE("%s : QueryControl :0x%x failed error:%s", __FUNCTION__, query_ctrl.id,
         strerror(errno));
    return status;
  }
  LOGD("QueryControl ID : 0x%x, default value: %d\n", query_ctrl.id,
       query_ctrl.default_value);
  LOGD("QueryControl Value range : %d to %d, Value step :%d\n",
       query_ctrl.minimum, query_ctrl.maximum, query_ctrl.step);

  task_name = Entity_desc.name;
  task_name = task_name + " :subvideonode->SetControl";
  LOGD("==%s==id:0x%x, value:%d", task_name.c_str(), control_id, control_value);
  status = subvideonode->SetControl(control_id, control_value, request_fd);
  if (status < 0) {
    LOGE("%s : SetControl :0x%x with value : %d failed error:%s", __FUNCTION__,
         control_id, control_value, strerror(errno));
    return status;
  }
  return 0;
}

int TEST_P1::SubVideoNodeSetHDRControl(std::shared_ptr<MediaEntity> Entity,
                                       int control_id,
                                       int me_shutter,
                                       int me_gain,
                                       int request_fd) {
  std::shared_ptr<V4L2Subdevice> subvideonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_ext_control control = {};
  struct mtk_hdr_ae ae_ctrl;
  int status;
  string task_name;
  int exp_step = 200;
  int gain_step = 16;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)subvideonode);
  Entity->getEntityDesc(Entity_desc);
  task_name = Entity_desc.name;
  task_name = task_name + " :subvideonode->SetHDRControl";
  LOGD("==%s==id:0x%x, value:%d/%d", task_name.c_str(), control_id, me_shutter,
       me_gain);

  ae_ctrl.exposure.le_exposure = me_shutter + exp_step;
  ae_ctrl.exposure.me_exposure = me_shutter;
  ae_ctrl.exposure.se_exposure = me_shutter - exp_step;
  ae_ctrl.gain.le_gain = me_gain + gain_step;
  ae_ctrl.gain.me_gain = me_gain;
  ae_ctrl.gain.se_gain = me_gain - gain_step;

  control.id = control_id;
  control.size = sizeof(ae_ctrl);
  control.ptr = &ae_ctrl;
  // SetControl(struct v4l2_ext_control* ext_control, int request_fd)
  status = subvideonode->SetControl(&control, request_fd);
  if (status < 0) {
    // EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) <<task_name;
    LOGE("%s : SetControl :0x%x with exp/gain:%d/%d failed error:%s",
         __FUNCTION__, control_id, me_shutter, me_gain, strerror(errno));
    return status;
  }
  return 0;
}

int TEST_P1::SubVideoNodeSetHighFPSControl(std::shared_ptr<MediaEntity> Entity,
                                       int control_id,
                                       int shutter,
                                       int gain,
                                       int request_fd) {
  std::shared_ptr<V4L2Subdevice> subvideonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_ext_control control = {};
  struct mtk_highfps_ae ae_ctrl;
  int status;
  string task_name;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)subvideonode);
  Entity->getEntityDesc(Entity_desc);
  task_name = Entity_desc.name;
  task_name = task_name + " :subvideonode->SetHighFPSControl";
  LOGD("==%s==id:0x%x, value:%d/%d", task_name.c_str(), control_id, shutter,
       gain);

  ae_ctrl.shutter = shutter;
  ae_ctrl.gain = gain;

  control.id = control_id;
  control.size = sizeof(ae_ctrl);
  control.ptr = &ae_ctrl;
  // SetControl(struct v4l2_ext_control* ext_control, int request_fd)
  status = subvideonode->SetControl(&control, request_fd);
  if (status < 0) {
    // EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) <<task_name;
    LOGE("%s : SetControl :0x%x with exp/gain:%d/%d failed error:%s",
         __FUNCTION__, control_id, shutter, gain, strerror(errno));
    return status;
  }
  return 0;
}

int TEST_P1::VideoNodeQueryCap(std::shared_ptr<MediaEntity> Entity) {
  int status = 0;
  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_capability cap;
  string task_name;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(Entity_desc);

  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->QueryCap";

  LOGD("==%s==", task_name.c_str());
  CLEAR(cap);
  status = videonode->QueryCap(&cap);
  if (status < 0) {
    LOGE("QueryCap Error");
    return status;
  }
  LOGD("cap.device_caps : 0x%08x", cap.device_caps);
  LOGD("cap.capabilities : 0x%08x", cap.capabilities);

  return status;
}

int TEST_P1::VideoNodeQueryFormats(std::shared_ptr<MediaEntity> Entity) {
  int status = 0;
  int i = 0;
  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_fmtdesc fmtdesc;
  string task_name;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(Entity_desc);

  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->QueryFormat";
  LOGD("==%s==", task_name.c_str());

  CLEAR(fmtdesc);
  for (i = 0;; i++) {
    fmtdesc.index = i;
    fmtdesc.type = videonode->GetBufferType();

    status = videonode->QueryFormat(&fmtdesc);
    LOGD("query index:%d, status:%d", i, status);
    if (status < 0)
      break;
    LOGD("pixelformat : %d", fmtdesc.pixelformat);
  }
  if (i == 0) {
    LOGE("QueryFormat Error");
    return status;
  }

  // TBD: VIDIOC_ENUM_FRAMESIZES

  return status;
}

int TEST_P1::VideoNodeSetFormat(std::shared_ptr<MediaEntity> Entity,
                                V4L2Format& v4l2_fmt) {
  int status = 0;
  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_fmtdesc fmtdesc;
  string task_name;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(Entity_desc);
  enum v4l2_buf_type buffer_type = videonode->GetBufferType();

  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->TryFormat";
  LOGD("==%s==", task_name.c_str());
  if (v4l2_type_is_meta(buffer_type)) {
    LOGD("size: %d, request_fd:%d", v4l2_fmt.SizeImage(0),
         v4l2_fmt.RequestFd());
  } else {
    LOGD("width: %d, height: %d, request_fd:%d num_plane:%d", v4l2_fmt.Width(),
         v4l2_fmt.Height(), v4l2_fmt.RequestFd(), v4l2_fmt.NumPlane());
  }
  status = videonode->TryFormat(&v4l2_fmt);
  if (status < 0) {
    LOGE("TryFormat Error");
    return status;
  }

  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->SetFormat";
  LOGD("==%s==", task_name.c_str());
  if (v4l2_type_is_meta(buffer_type)) {
    LOGD("size: %d, request_fd:%d", v4l2_fmt.SizeImage(0),
         v4l2_fmt.RequestFd());
  } else {
    LOGD("size: %d, width: %d, height: %d, request_fd:%d num_plane:%d",
         v4l2_fmt.SizeImage(0), v4l2_fmt.Width(), v4l2_fmt.Height(),
         v4l2_fmt.RequestFd(), v4l2_fmt.NumPlane());
  }
  status = videonode->SetFormat(v4l2_fmt);
  if (status < 0) {
    LOGE("SetFormat Error");
    return status;
  }

  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->GetFormat";
  LOGD("==%s==", task_name.c_str());
  V4L2Format fmt;
  status = videonode->GetFormat(&fmt);
  if (status < 0) {
    LOGE("GetFormat Error");
    return status;
  }

  if (!v4l2_type_is_meta(buffer_type)) {
    for (int i = 0; i < v4l2_fmt.NumPlane(); i++) {
      LOGD("[plane%d] width: %d, height: %d, size %d", i, fmt.Width(),
           fmt.Height(), fmt.SizeImage(i));
      LOGD("[plane%d] bpl: %d, fourcc: %s, field: %d", i, fmt.BytesPerLine(i),
           FormatToString(fmt.PixelFormat()).c_str(), fmt.Field());
    }
  } else {
    LOGD("size %d, fourcc: %s, field: %d", fmt.SizeImage(0),
         FormatToString(fmt.PixelFormat()).c_str(), fmt.Field());
  }

  return status;
}

int TEST_P1::VideoNodeSetCrop(std::shared_ptr<MediaEntity> videoDevEntity,
                              struct v4l2_selection& crop) {
  int status = 0;
  std::shared_ptr<V4L2VideoNode> videoNode;
  struct media_entity_desc entityDesc;
  std::string entityName;
  int32_t request_fd = crop.reserved[0];

  LOGD("%s\n", __FUNCTION__);

  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  videoDevEntity->getEntityDesc(entityDesc);

  entityName = entityDesc.name;
  entityName = entityName + " :videoNode->SetSelection";
  LOGD("==%s==", entityName.c_str());
  LOGD("x/y/w/h/fd: %d/%d/%d/%d/%d", crop.r.left, crop.r.top, crop.r.width,
       crop.r.height, request_fd);
  status = videoNode->SetSelection(crop);
  if (status < 0) {
    LOGE("SetCrop Error:%d", status);
    return status;
  }

  return status;
}

int TEST_P1::VideoNodeBufRelease(std::shared_ptr<MediaEntity> Entity,
                                 enum v4l2_memory memory_type) {
  int status = 0;
  int i = 0;
  string task_name;

  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(Entity_desc);

  string devname = videonode->Name();
  LOGD("videonode name %s ", devname.c_str());

  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->ReleaseBuffers";
  LOGD("==%s==", task_name.c_str());
  status = videonode->RequestBuffers(0, memory_type);
  if (status < 0) {
    LOGD("ReleaseBuffers Error");
  }

  return status;
}

int TEST_P1::VideoNodeStart(std::shared_ptr<MediaEntity> Entity) {
  int status = 0;
  char time_string[256];
  string task_name;

  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(Entity_desc);

  string devname = videonode->Name();
  LOGD("videonode name %s", devname.c_str());
  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->StreamOn";
  LOGD("==%s==", task_name.c_str());
  status = videonode->Start();
  if (status < 0) {
    LOGE("Start Error");
  }
  return status;
}

int TEST_P1::VideoNodePutFrame(std::shared_ptr<MediaEntity> Entity,
                               V4L2Buffer& buffer) {
  int status = 0;

  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(Entity_desc);
  string devname = videonode->Name();
  char time_string[256];
  string task_name;

  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->PutFrame";
#if 0
  LOGD("==%s==", task_name.c_str(), CurrentTime(time_string));
  LOGD("   index   %d ", buffer.Index());
  LOGD("   type    %d ", buffer.Type());
  LOGD("   bytesused   %d ", buffer.BytesUsed(0));
  LOGD("   flags       0x%08x ", buffer.Flags());
  LOGD("   length: %d ", buffer.Length(0));
  LOGD("   requestFd: 0x%x", buffer.RequestFd());
#endif
  status = videonode->PutFrame(&buffer);
  if (status < 0) {
    LOGE("PutFrame Error");
  }
  return status;
}

int TEST_P1::VideoNodeGrabFrame(std::shared_ptr<MediaEntity> Entity,
                                V4L2Format& v4l2_fmt,
                                vector<void*> mapped) {
  char time_string[256];
  int ret;
  int poll_status;
  int status = 0;
  string task_name;
  string hub;
  string node_name;
  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_event event;
  struct pollfd pfd = {0, 0, 0};

  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(Entity_desc);
  string devname = videonode->Name();
  string rawname;
  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->GrabFrame";
  LOGD("==%s==", task_name.c_str());

  LOGD("[Wait] P1 isp done to dqbuf!! %s", CurrentTime(time_string));

  V4L2Buffer outbuf;
  poll_status = videonode->Poll(33, &pfd);
  LOGD("VideoNodeGrabFrame %s poll_status(%d)\n", devname.c_str(), poll_status);
  switch (poll_status) {
    case 0: {
      LOGE("VideoNodeGrabFrame timeout");
      status = -1;
      // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR) <<task_name <<" :poll FD
      // timeout";
      return status;
    } break;
    case -1: {
      LOGE("VideoNodeGrabFrame errno(0x%x)", errno);
      status = -1;
      // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR) <<task_name <<" :error";
      // return status;
    } break;
    default: {
      if ((pfd.revents & POLLIN) | (pfd.revents & POLLOUT)) {
        LOGD("VideoNodeGrabFrame start");
      } else {
        LOGE("VideoNodeGrabFrame errno(0x%x)", errno);
        status = -1;
        // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR) <<task_name <<" :no
        // POLLIN found"; return status;
      }
    } break;
  }

  int outbuf_index = videonode->GrabFrame(&outbuf);
  // EXPECT_GE(outbuf_index, 0) <<task_name;

  if (outbuf_index < 0) {
    LOGE("GrabFrame Error");
    return outbuf_index;
  }
  task_name = Entity_desc.name;
  hub = task_name.substr(0, 13);        // todo
  node_name = task_name.substr(14, 4);  // todo
  if (hub.compare(hub_name) == 0)
    rawname = "cam0";
  else if (hub_name.compare(sec_hub_name) == 0)
    rawname = "cam1";
  else
    rawname = "non";

  LOGD("dqbuf index = %d %s", outbuf_index, CurrentTime(time_string));

  if (hasdumpbuf) {
    // dump file
    task_name = Entity_desc.name;
    task_name = task_name + " :dump file";
    LOGD("==%s==", task_name.c_str());
    char filename[256];
    static int tmpFileCounter = 0;
    if (outbuf_index >= 0) {
      struct stat st = {0};
      char* vaddr = reinterpret_cast<char*>(mapped[outbuf_index]);
      LOGD("map va %p value %d %d", mapped[outbuf_index], vaddr[0], vaddr[1]);

      enum v4l2_buf_type buffer_type = videonode->GetBufferType();

      if (stat(SAVE_PATH, &st) == -1) {
        LOGD("creating path: %s\n", SAVE_PATH);
        mkdir(SAVE_PATH, 0777);
      }
      if (!v4l2_type_is_meta(buffer_type))
        snprintf(filename, sizeof(filename),
                 SAVE_PATH "p1_%s_%s_%d_%d_%dx%d_%d_4cc_0x%x_%s.raw",
                 node_name.c_str(), rawname.c_str(), tmpFileCounter,
                 outbuf_index, v4l2_fmt.Width(), v4l2_fmt.Height(),
                 v4l2_fmt.BytesPerLine(0), v4l2_fmt.PixelFormat(),
                 node_name.c_str());
      else
        snprintf(filename, sizeof(filename), SAVE_PATH "p1_%s_%d_%d_%d.raw",
                 node_name.c_str(), tmpFileCounter, outbuf_index,
                 v4l2_fmt.SizeImage(0));
      LOGD("P1 %s: %d saveBufToFile to %s\n", node_name.c_str(), outbuf_index,
           filename);
      if (saveBufToFile(filename,
                        reinterpret_cast<unsigned char*>(mapped[outbuf_index]),
                        v4l2_fmt.SizeImage(0)) == FALSE) {
        LOGE("P1 %s: fail saveBufToFile\n", node_name.c_str());
      }
      /* ToDo:YM for stagger test*/
      if ((!v4l2_type_is_meta(buffer_type)) && (outbuf.NumPlane() > 1)) {
        for (int i = 0; i < outbuf.NumPlane(); i++) {
          LOGD("[AfterDeQ] plane%d fd:%d offset:%d sizeofimage:%d", i,
               outbuf.Fd(i), outbuf.DataOffset(i), v4l2_fmt.SizeImage(i));
          if (i > 0) {
            if (i == 1)
              rawname = "sub1";
            else if (i == 2)
              rawname = "sub2";
            else if (i == 3)
              rawname = "sub3";
            else if (i == 4)
              rawname = "sub4";
            else if (i == 5)
              rawname = "sub5";
            else if (i == 6)
              rawname = "sub6";
            else if (i == 7)
              rawname = "sub7";
            snprintf(filename, sizeof(filename),
                     SAVE_PATH "p1_%s_%s_%d_%d_%dx%d_%d_4cc_0x%x_%s.raw",
                     node_name.c_str(), rawname.c_str(), tmpFileCounter,
                     outbuf_index, v4l2_fmt.Width(), v4l2_fmt.Height(),
                     v4l2_fmt.BytesPerLine(0), v4l2_fmt.PixelFormat(),
                     node_name.c_str());
            if (saveBufToFile(
                    filename,
                    reinterpret_cast<unsigned char*>(mapped[outbuf_index]) +
                        outbuf.DataOffset(i),
                    v4l2_fmt.SizeImage(i)) == FALSE) {
              LOGE("P1 %s: fail saveBufToFile\n", node_name.c_str());
            }
          }
        }
      }
    }
    tmpFileCounter++;
  }
  return outbuf_index;
}

int TEST_P1::VideoNodeUnmapMem(std::shared_ptr<MediaEntity> Entity,
                               vector<void*> addr) {
  int status = 0;

  std::shared_ptr<V4L2VideoNode> videonode;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  string devname = videonode->Name();
  LOGD("videonode name %s", devname.c_str());

  for (int bufindex = 0; bufindex < m_num_buffers; bufindex++) {
    LOGD("==== %s UnapMemory", devname.c_str());
    LOGD("Unmap index %d, VA %p", bufindex, addr[bufindex]);
    status = videonode->UnmapMemory(bufindex, addr);
    if (status < 0)
      LOGE("UnapMemory Error");
  }

  LOGD("VideoNodeUnmapMem end");
  return status;
}

int TEST_P1::VideoNodeStop(std::shared_ptr<MediaEntity> Entity) {
  int status = 0;
  string task_name;

  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(Entity_desc);
  string devname = videonode->Name();
  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->StreamOff";
  LOGD("videonode name %s", devname.c_str());

  LOGD("==== %s Stop(stream off)", devname.c_str());
  status = videonode->Stop();
  if (status < 0) {
    LOGE("videonode Stop Error");
  }
  return status;
}

void TEST_P1::SetTimerTimeout(int delay) {
  clock_t start;
  clock_t end;
  timer_timeout = false;

  start = clock();
  LOGD("Timer start to run \n");
  do {
    if (this->timer_clear) {
      LOGD("Timer stop normally \n");
      return;
    }
    end = clock();
  } while (((end - start) / (CLOCKS_PER_SEC / 1000)) < delay);

  timer_timeout = true;
  LOGD("Timer timout \n");
  // ASSERT_FALSE(timer_timeout) <<" test timeout";
}

void TEST_P1::TimerStop() {
  this->timer_clear = true;
}

int TEST_P1::StreamOff(PipeDepolymemt* pipe) {
  int plane = 0;

  for (struct p1VideoNodeInfo& info : pipe->m_node_infos) {
    if (info.memory_type == V4L2_MEMORY_MMAP) {
      VideoNodeUnmapMem(info.entity, info.mapped);
    }
    VideoNodeStop(info.entity);
    VideoNodeBufRelease(info.entity, info.memory_type);
  }
  VideoNodeUnsubscribeevent(entityMapper_[pipe->mPipeId].entityStreamHub,
                            V4L2_EVENT_ALL);  // todo need check sensor id

  return 0;
}

int TEST_P1::StreamOn(PipeDepolymemt* pipe) {
  int status = -1;

  for (struct p1VideoNodeInfo& info : pipe->m_node_infos) {
    VideoNodeStart(info.entity);
  }

  return 0;
}

int TEST_P1::AllocateRequestFDs(void) {
  int requestFd = 0;
  int status = 0;

  // initialize request FD pool
  for (int i = 0; i < m_num_buffers; i++) {
    if (mtkV4l2Cam_->allocateRequest(mdev_index, requestFd) >= 0) {
      struct p1_requestFD request;
      request.FD = requestFd;
      request.in_use = false;
      requestfd_pool.requestFDs.push_back(request);
    } else {
      status = -1;
      // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR)
      // <<"mtkV4l2Cam_->allocateRequest()";
      return status;
    }
  }

  requestfd_pool.requestFD_index = 0;
  pthread_mutex_init(&(requestfd_pool.request_lock), NULL);
  p_requestfd_pool = &requestfd_pool;

  return status;
}

int TEST_P1::QueueRequestFD() {
  int status;

  pthread_mutex_lock(&(p_requestfd_pool->request_lock));
  if (!(IsRequestFDAvailable())) {
    // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR) <<"Queue request FD
    // failed, FD : "
    //                            <<p_requestfd_pool->requestFDs[p_requestfd_pool->requestFD_index].FD
    //                            <<" is not available";
    pthread_mutex_unlock(&(p_requestfd_pool->request_lock));
    return -1;
  }
  status = mtkV4l2Cam_->queueRequest(
      mdev_index,
      p_requestfd_pool->requestFDs[p_requestfd_pool->requestFD_index].FD);
  if (status < 0) {
    // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR) <<"Queue request FD
    // failed, FD : "
    //                            <<p_requestfd_pool->requestFDs[p_requestfd_pool->requestFD_index].FD;
    pthread_mutex_unlock(&(p_requestfd_pool->request_lock));
    return status;
  }

  p_requestfd_pool->requestFDs[p_requestfd_pool->requestFD_index].in_use = true;
  IncreaseRequestFDIndex();
  enqueued_request_num++;
  pthread_mutex_unlock(&(p_requestfd_pool->request_lock));

  return 0;
}

int TEST_P1::ReInitRequestFD(int request_fd_index) {
  int status;
  int request_fd;

  pthread_mutex_lock(&(p_requestfd_pool->request_lock));
  request_fd = requestfd_pool.requestFDs[request_fd_index].FD;
  status = mtkV4l2Cam_->reInitRequest(mdev_index, request_fd);
  // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR) <<"ReInit request FD failed,
  // FD : "
  //                            <<request_fd;
  requestfd_pool.requestFDs[request_fd_index].in_use = false;

  enqueued_request_num--;
  pthread_mutex_unlock(&(p_requestfd_pool->request_lock));

  return 0;
}

bool TEST_P1::IsRequestFDAvailable() {
  int status;

  if (p_requestfd_pool->requestFDs[p_requestfd_pool->requestFD_index].in_use ==
      true)
    return false;

  return true;
}

int TEST_P1::IncreaseRequestFDIndex() {
  int status;

  p_requestfd_pool->requestFD_index++;
  if (p_requestfd_pool->requestFD_index == m_num_buffers)
    p_requestfd_pool->requestFD_index = 0;

  return 0;
}

int TEST_P1::CloseRequestFDs() {
  for (int i = 0; i < m_num_buffers; i++) {
    close(p_requestfd_pool->requestFDs[p_requestfd_pool->requestFD_index].FD);
  }
  return 0;
}

int TEST_P1::RequestFD(int request_fd_index) {
  int fd;

  fd = p_requestfd_pool->requestFDs[request_fd_index].FD;
  LOGD("RequestFD idx:%d fd:%d", request_fd_index, fd);

  return fd;
}

int TEST_P1::CurrentBufferIndex() {
  return p_requestfd_pool->requestFD_index;
}

int TEST_P1::QueBuf(PipeDepolymemt* pipe) {
  int status;
  int buffer_idx = 0;
  int requestFd = 0;

  // VideoNodePutFrame
  buffer_idx = p_requestfd_pool->requestFD_index;
  requestFd = RequestFD(buffer_idx);
  if (!(IsRequestFDAvailable())) {
    // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR) <<"QueBuf failed, FD : "
    //                            <<requestFd <<" is not available";
    return -1;
  }
  LOGD("[QueBuf] index = %d", buffer_idx);

  for (struct p1VideoNodeInfo& info : pipe->m_node_infos) {
    info.bufpool[buffer_idx].SetRequestFd(requestFd);
    if (staggerExposureNums | subsample_ratio) {
      for (int i = 0; i < info.bufpool[buffer_idx].NumPlane(); i++) {
        info.bufpool[buffer_idx].SetFd(info.dma_fd.at(buffer_idx), i);
      }
    }
    VideoNodePutFrame(info.entity, info.bufpool[buffer_idx]);
    if (info.bufpool[buffer_idx].Fd(0) ==
        0)  // todo: patch, bufpool fd will be set to zero after qbuf before
            // streamon
      info.bufpool[buffer_idx].SetFd(info.dma_fd.at(buffer_idx), 0);
    /* TODO(MTK): check if m_node_infos bufpood.Fd is updated or not */
  }

  return 0;
}

int TEST_P1::QueStaggerSensorCtrl(PipeDepolymemt* pipe,
                                  int control_id,
                                  int exp_me,
                                  int gain_me) {
  int status;
  int buffer_idx = 0;
  int requestFd = 0;
  int pipeId = pipe->mPipeId;
  // VideoNodePutFrame
  buffer_idx = p_requestfd_pool->requestFD_index;
  requestFd = RequestFD(buffer_idx);
  if (!(IsRequestFDAvailable())) {
    // EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) <<"QueBuf failed, FD : "
    //                            <<requestFd <<" is not available";
    return -1;
  }
  LOGD("[QueStaggerSensorCtrl] index = %d", buffer_idx);
  SubVideoNodeSetHDRControl(entityMapper_[pipeId].entitySensor, control_id,
                            exp_me, gain_me, requestFd);
  return 0;
}

int TEST_P1::QueHighFPSSensorCtrl(PipeDepolymemt* pipe,
                                  int control_id,
                                  int exp_me,
                                  int gain_me) {
  int status;
  int buffer_idx = 0;
  int requestFd = 0;
  int pipeId = pipe->mPipeId;
  // VideoNodePutFrame
  buffer_idx = p_requestfd_pool->requestFD_index;
  requestFd = RequestFD(buffer_idx);
  if (!(IsRequestFDAvailable())) {
    // EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) <<"QueBuf failed, FD : "
    //                            <<requestFd <<" is not available";
    return -1;
  }
  LOGD("[QueHighFPSSensorCtrl] index = %d", buffer_idx);
  SubVideoNodeSetHighFPSControl(entityMapper_[pipeId].entitySensor, control_id,
                            exp_me, gain_me, requestFd);
  return 0;
}

int TEST_P1::QueSensorCtrl(PipeDepolymemt* pipe,
                           int control_id,
                           int control_value) {
  int status;
  int buffer_idx = 0;
  int requestFd = 0;
  int pipeId = pipe->mPipeId;
  // VideoNodePutFrame
  buffer_idx = p_requestfd_pool->requestFD_index;
  requestFd = RequestFD(buffer_idx);
  if (!(IsRequestFDAvailable())) {
    // EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) <<"QueBuf failed, FD : "
    //                            <<requestFd <<" is not available";
    return -1;
  }
  LOGD("[QueSensorCtrl] index = %d", buffer_idx);
  SubVideoNodeSetControl(entityMapper_[pipeId].entitySensor, control_id,
                         control_value, requestFd);
  return 0;
}

int TEST_P1::DeqBuf(PipeDepolymemt* pipe) {
  int retry_allocate = 0;
  int status;
  int idx = 0;
  int requestFd = 0;

  for (struct p1VideoNodeInfo& info : pipe->m_node_infos) {
    idx = VideoNodeGrabFrame(info.entity, info.v4l2_format, info.mapped);
  }

  return idx;
}

int TEST_P1::ProcEgnSubscribeEvent(PipeDepolymemt* pipe) {
  int status = -1;

  status = VideoNodeSubscribeevent(entityMapper_[pipe->mPipeId].entityStreamHub,
                                   V4L2_EVENT_FRAME_SYNC);
  return status;
}

int TEST_P1::ProcEgnDequeueEvent(PipeDepolymemt* pipe) {
  int status = -1;

  status = VideoNodeDeqevent(entityMapper_[pipe->mPipeId].entityStreamHub);
  return status;
}

int TEST_P1::QueryCap(struct p1VideoNodeInfo& info) {
  int status = -1;

  status = VideoNodeQueryCap(info.entity);
  if (status != 0) {
    return -1;
  }

  return 0;
}

int TEST_P1::QueryFormats(struct p1VideoNodeInfo& info) {
  int status = -1;

  status = VideoNodeQueryFormats(info.entity);
  if (status != 0) {
    return -1;
  }

  return 0;
}
int TEST_P1::SetSubdevPadFormat(PipeDepolymemt* pipe,
                                struct p1VideoNodeInfo& info) {
  int status = -1;
  int pipeId = pipe->mPipeId;
  struct v4l2_subdev_format subdev_fmt;

  // set pad format
  if (info.nodeId == NODE_ID_MAIN_STREAM) {
    subdev_fmt.pad = HUB_IMGO_PAD;
  } else if (info.nodeId == NODE_ID_YUVO_1) {
    subdev_fmt.pad = HUB_YUVO1_PAD;
  } else {
    return 0;
  }
  subdev_fmt.which = V4L2_SUBDEV_FORMAT_ACTIVE;
  subdev_fmt.format.width = info.width;
  subdev_fmt.format.height = info.height;
  status = SetSubdevFormat(entityMapper_[pipeId].entityStreamHub, subdev_fmt);
  if (status < 0)
    return status;
  return 0;
}

int TEST_P1::SetFormat(struct p1VideoNodeInfo& info) {
  int status = -1;
  int planeinx = 0;
  std::shared_ptr<MediaEntity> entity;
  V4L2Format* fmt;
  int is_meta = (info.nodeId == NODE_ID_META_STATS_CFG) ||
                (info.nodeId == NODE_ID_META_STATS_0) ||
                (info.nodeId == NODE_ID_META_STATS_1) ||
                (info.nodeId == NODE_ID_META_STATS_2);

  entity = info.entity;
  fmt = &info.v4l2_format;
  fmt->SetType(VideoNodeGetBufType(entity));
  fmt->SetSizeImage(info.width * info.height, planeinx);
  if (!is_meta) {
    fmt->SetPixelFormat(info.pixelformat);
    fmt->SetWidth(info.width);
    fmt->SetHeight(info.height);
    fmt->SetBytesPerLine(info.width, planeinx);
  }
  if (info.request_fd > 0)
    fmt->SetRequestFd(info.request_fd);

  status = VideoNodeSetFormat(entity, *fmt);
  if (status != 0) {
    return -1;
  }
  info.sizeimage = 0;
  for (int i = 0; i < fmt->NumPlane(); i++)
    info.sizeimage += fmt->SizeImage(i);
  return 0;
}

int TEST_P1::ImgSetCrop(struct p1VideoNodeInfo& info) {
  LOGD("%s", __FUNCTION__);
  int status = -1;
  struct v4l2_selection crop;
  int buffer_idx = 0;
  int requestFd = 0;

  if (p_requestfd_pool) {
    buffer_idx = p_requestfd_pool->requestFD_index;
    requestFd = RequestFD(buffer_idx);
    if (!(IsRequestFDAvailable())) {
      // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR) <<"ImgSetCrop failed, FD
      // : "
      //                            <<requestFd <<" is not available";
      return -1;
    }
  }

  crop.r.left = info.crop.left;
  crop.r.top = info.crop.top;
  crop.r.width = info.crop.width;
  crop.r.height = info.crop.height;
  if (requestFd > 0)
    crop.reserved[0] = requestFd;
  status = VideoNodeSetCrop(info.entity, crop);
  if (status != 0) {
    return -1;
  }

  return status;
}

int TEST_P1::SetupBuffers(struct p1VideoNodeInfo& info) {
  enum v4l2_memory memory_type = info.memory_type;
  int status = 0;
  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_fmtdesc fmtdesc;
  string task_name;
  std::shared_ptr<MediaEntity> Entity = info.entity;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(Entity_desc);

  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->RequestBuffers";
  LOGD("==%s==", task_name.c_str());
  int numbuf = videonode->RequestBuffers(m_num_buffers, memory_type);
  if (numbuf < m_num_buffers) {
    // EXPECT_EQ(numbuf, m_num_buffers) <<task_name;
    LOGD("[WARNING] %s  got less buffers than requested! %d < %d",
         Entity_desc.name, numbuf, m_num_buffers);
  }
  for (int bufindex = 0; bufindex < m_num_buffers; bufindex++) {
    V4L2Buffer buf;

    task_name = Entity_desc.name;
    task_name = task_name + " :videonode->QueryBuffer";
    LOGD("==%s==", task_name.c_str());

    status = videonode->QueryBuffer(bufindex, memory_type, &buf);
    if (status < 0) {
      LOGE("QueryBuffer Error");
      return status;
    }
    buf.SetFd(info.dma_fd.at(bufindex), 0);
    info.bufpool.push_back(buf);

    if (memory_type == V4L2_MEMORY_MMAP) {
      task_name = Entity_desc.name;
      task_name = task_name + " :videonode->MapMemory";
      LOGD("==%s==", task_name.c_str());

      status = videonode->MapMemory(bufindex, PROT_READ | PROT_WRITE,
                                    MAP_SHARED, &info.mapped);
      if (status < 0) {
        LOGE("MapMemory Error");
        return status;
      }
      LOGD("Map index %d, VA %p, length %d", bufindex, info.mapped[bufindex],
           buf.Length(0));
    }
  }

  return status;
}

int TEST_P1::SetSubdevFormat(std::shared_ptr<MediaEntity> entitysenIf,
                             struct v4l2_subdev_format& Format) {
  map<unsigned int, std::vector<SizeRange>> formats;
  std::map<unsigned int, std::vector<SizeRange>>::iterator itEntities;
  vector<SizeRange> sizes;
  int status;
  int i;

#ifdef QUERY_AND_CHECK_SUBDEV_FORMAT  // Bypass temporarily
  status = SubVideoNodeQueryFormats(Format.pad, entitysenIf, formats);
  if (status != 0) {
    return -1;
  }
  itEntities = formats.find(Format.format.code);
  if (itEntities != formats.end()) {
    sizes = itEntities->second;
  } else {
    LOGE("%s : unsupported format code : %d", __FUNCTION__, Format.format.code);
    return -1;
  }

  for (i = 0; i < sizes.size(); i++) {
    if (Format.format.width < sizes[i].min.width ||
        Format.format.height < sizes[i].min.height) {
      continue;
    }
    if (Format.format.width > sizes[i].max.width ||
        Format.format.height > sizes[i].max.height) {
      continue;
    }
    break;
  }
  if (i >= sizes.size()) {
    LOGE("%s : unsupported format %d x %d", __FUNCTION__, Format.format.width,
         Format.format.height);
    return -1;
  }
#endif
  status = SubVideoNodeSetFormat(entitysenIf, Format);
  if (status < 0) {
    return status;
  }
  LOGD("%s : set format code: %d, %d x %d", __FUNCTION__, Format.format.code,
       Format.format.width, Format.format.height);

  return 0;
}

int TEST_P1::SetSensorControl(int control_id,
                              int control_value,
                              std::shared_ptr<MediaEntity> entity) {
  int status;
  int requestFd = 0;

  requestFd =
      p_requestfd_pool->requestFDs[p_requestfd_pool->requestFD_index].FD;

  if (!(IsRequestFDAvailable())) {
    return -1;
  }

  status = SubVideoNodeSetControl(entity, control_id, control_value, requestFd);
  if (status != 0) {
    return -1;
  }
  LOGD("%s : set control %d with value %d", __FUNCTION__, control_id,
       control_value);

  return 0;
}

int TEST_P1::SetSenifControl(int control_id,
                             int control_value,
                             std::shared_ptr<MediaEntity> entity) {
  struct v4l2_control control;
  int status;
  int requestFd = 0;

  status = SubVideoNodeSetControl(entity, control_id, control_value, requestFd);
  if (status != 0) {
    return -1;
  }
  LOGD("%s : set control %d with value %d", __FUNCTION__, control_id,
       control_value);

  return 0;
}

int TEST_P1::ConfigSensor(PipeDepolymemt* pipe) {
  int status;
  int requestFd = 0;
  int pipeId = pipe->mPipeId;
  struct v4l2_subdev_format fmt;
  SensorControl control;

  // check if no sensor

  control.id = V4L2_CID_TEST_PATTERN;
  control.request_fd = 0;  // todo: immediate mode, check PipeMgr::setControl
  if (mSensorMode == TEST_PATTERN) {
    if (staggerExposureNums > 1)
      control.value = 2;
    else
      control.value = 1;
  } else {
    control.value = 0;
  }
  status = SubVideoNodeSetControl(entityMapper_[pipeId].entitySenIf, control.id,
                                  control.value, requestFd);
  if (status != 0) {
    return -1;
  }
  LOGD("%s : set control %d with value %d", __FUNCTION__, control.id,
       control.value);

  // link setup
  if (mSensorMode != TEST_PATTERN) {
    LOGD("setup link sensor->seninf");
    status = mtkV4l2Cam_->setupLink(
        mdev_index, entitySet_[pipeId].sensor_name.c_str(),
        entitySet_[pipeId].seninf_name.c_str(), &entitySet_[pipeId]);
    if (status < 0) {
      LOGE("setupLink Error %s->%s", entitySet_[pipeId].sensor_name.c_str(),
           entitySet_[pipeId].seninf_name.c_str());
      return status;
    }
  }

  // link setup
  LOGD("enable link seninf->hub");
  status = mtkV4l2Cam_->enableLink(mdev_index,
                                   entitySet_[pipeId].seninf_name.c_str(),
                                   entitySet_[pipeId].hub_name.c_str());
  if (status < 0) {
    LOGE("enableLink Error %s->%s", entitySet_[pipeId].seninf_name.c_str(),
         entitySet_[pipeId].hub_name.c_str());
    return status;
  }

  // format negotiation
  fmt.which = V4L2_SUBDEV_FORMAT_ACTIVE;
  fmt.format.width = testmdlSize().w;   // 4000 todo: change to sensorInfo
  fmt.format.height = testmdlSize().h;  // 3000
  if (mSensorMode == TEST_PATTERN)
    fmt.format.code = MEDIA_BUS_FMT_SGRBG10_1X10;
  else
    fmt.format.code = MEDIA_BUS_FMT_SRGGB10_1X10;
  fmt.format.field = V4L2_FIELD_NONE;

  if (mSensorMode != TEST_PATTERN) {
    // sensor
    fmt.pad = 0;
    status = SetSubdevFormat(entityMapper_[pipeId].entitySensor, fmt);
    if (status < 0)
      return status;
  }

  // seninf
  fmt.pad = 0;
  status = SetSubdevFormat(entityMapper_[pipeId].entitySenIf, fmt);
  if (status != 0) {
    return -1;
  }

  fmt.pad = 1;
  status = SetSubdevFormat(entityMapper_[pipeId].entitySenIf, fmt);
  if (status != 0) {
    return -1;
  }

  // set stream hub format with seninf
  fmt.pad = 0;
  status = SetSubdevFormat(entityMapper_[pipeId].entityStreamHub, fmt);
  if (status < 0)
    return status;

  // todo: set stream hub format with each video nodes
  return 0;
}

int TEST_P1::ConfigRes(PipeDepolymemt* pipe) {
  int pipeId = pipe->mPipeId;

  // setting raising clk first priority for resource control
  SubVideoNodeSetControl(entityMapper_[pipeId].entityStreamHub,
                         V4L2_CID_MTK_CAM_RESOURCE_PLAN_POLICY, STRAT_DEFAULT,
                         0);  // RPQ
  SubVideoNodeSetControl(entityMapper_[pipeId].entityStreamHub,
                         V4L2_CID_MTK_CAM_BIN_LIMIT, pipe->binSwitch, 0);
  SubVideoNodeSetControl(entityMapper_[pipeId].entityStreamHub,
                         V4L2_CID_MTK_CAM_USED_ENGINE_LIMIT, pipe->rawUsage, 0);
  SubVideoNodeSetControl(entityMapper_[pipeId].entityStreamHub,
                         V4L2_CID_MTK_CAM_FRZ_LIMIT, pipe->frzRatio, 0);
  if (staggerExposureNums == 2)
    SubVideoNodeSetControl(entityMapper_[pipeId].entityStreamHub,
                           V4L2_CID_MTK_CAM_FEATURE, 1,
                           0);  // exposure 2 LE -> SE
  else if (staggerExposureNums == 3)
    SubVideoNodeSetControl(entityMapper_[pipeId].entityStreamHub,
                           V4L2_CID_MTK_CAM_FEATURE, 3,
                           0);  // exposure 2 LE -> SE
  else if (subsample_ratio == 2)
    SubVideoNodeSetControl(entityMapper_[pipeId].entityStreamHub,
                           V4L2_CID_MTK_CAM_FEATURE, 1 << 4,
                           0);  // 60fps
  else if (subsample_ratio == 4)
    SubVideoNodeSetControl(entityMapper_[pipeId].entityStreamHub,
                           V4L2_CID_MTK_CAM_FEATURE, 2 << 4,
                           0);  // 120fps
  else if (subsample_ratio == 8)
    SubVideoNodeSetControl(entityMapper_[pipeId].entityStreamHub,
                           V4L2_CID_MTK_CAM_FEATURE, 3 << 4,
                           0);  // 240fps
  else
    SubVideoNodeSetControl(entityMapper_[pipeId].entityStreamHub,
                           V4L2_CID_MTK_CAM_FEATURE, 0,
                           0);  // 240fps
  return 0;
}

int TEST_P1::ConfigPipe(PipeDepolymemt* pipe) {
  int infoNum;
  int pipeId = pipe->mPipeId;
  int status = 0;
  string entityName;

  // load video nodes info
  switch (pipeId) {
    case PIPE1:
      if (mSensorMode == TEST_PATTERN)
        infoNum = sizeof(gP1MainNodeInfos) /
                  sizeof(struct p1VideoNodeInfo);
      else if (subsample_ratio == 4)
        infoNum =
            sizeof(gP1MainNodewith120fpsSensorInfos) /
            sizeof(struct p1VideoNodeInfo);
      else if (subsample_ratio == 8)
        infoNum =
            sizeof(gP1MainNodewith240fpsSensorInfos) /
            sizeof(struct p1VideoNodeInfo);
      else if (staggerExposureNums == 3)
        infoNum =
            sizeof(gP1MainNodewith3ExpSensorInfos) /
            sizeof(struct p1VideoNodeInfo);
      else
        infoNum =
            sizeof(gP1MainNodewithSensorInfos) / sizeof(struct p1VideoNodeInfo);
      for (int i = 0; i < infoNum; i++)
        if (mSensorMode == TEST_PATTERN)
          pipe->m_node_infos.push_back(gP1MainNodeInfos[i]);
        else if (subsample_ratio == 4)
          pipe->m_node_infos.push_back(gP1MainNodewith120fpsSensorInfos[i]);
        else if (subsample_ratio == 8)
          pipe->m_node_infos.push_back(gP1MainNodewith240fpsSensorInfos[i]);
        else if (staggerExposureNums == 3)
          pipe->m_node_infos.push_back(gP1MainNodewith3ExpSensorInfos[i]);
        else
          pipe->m_node_infos.push_back(gP1MainNodewithSensorInfos[i]);
      break;
    case PIPE2:
      infoNum =
          sizeof(gP1MainSreamOnlyNodeInfos) / sizeof(struct p1VideoNodeInfo);
      LOGD("infoNum %d\n", infoNum);
      for (int i = 0; i < infoNum; i++)
        pipe->m_node_infos.push_back(gP1MainSreamOnlyNodeInfos[i]);
      break;
    default:
      break;
  }

  // set and link video nodes entity
  for (struct p1VideoNodeInfo& info : pipe->m_node_infos) {
    switch (info.nodeId) {
      case NODE_ID_MAIN_STREAM:
        info.entity = entityMapper_[pipeId].entityMainStream;
        entityName =
            entitySet_[pipeId]
                .imgo_sink_name;  // check if pipeId = 1, it should get
                                  // entityName sec_imgo_sink_name !!!!!
        break;
      case NODE_ID_YUVO_1:
        info.entity = entityMapper_[pipeId].entityYuv1Stream;
        entityName = entitySet_[pipeId].yuvo1_sink_name;
        break;
      case NODE_ID_YUVO_2:
        info.entity = entityMapper_[pipeId].entityYuv2Stream;
        entityName = entitySet_[pipeId].yuvo2_sink_name;
        break;
      case NODE_ID_YUVO_3:
        info.entity = entityMapper_[pipeId].entityYuv3Stream;
        entityName = entitySet_[pipeId].yuvo3_sink_name;
        break;
      case NODE_ID_YUVO_4:
        info.entity = entityMapper_[pipeId].entityYuv4Stream;
        entityName = entitySet_[pipeId].yuvo4_sink_name;
        break;
      case NODE_ID_YUVO_5:
        info.entity = entityMapper_[pipeId].entityYuv5Stream;
        entityName = entitySet_[pipeId].yuvo5_sink_name;
        break;
      case NODE_ID_RZH1N2TO_1:
        info.entity = entityMapper_[pipeId].entityCrz1Stream;
        entityName = entitySet_[pipeId].rzh1n2to1_sink_name;
        break;
      case NODE_ID_META_STATS_CFG:
        info.entity = entityMapper_[pipeId].entityMetain;
        entityName = entitySet_[pipeId].tuning_source_name;
        break;
      case NODE_ID_META_STATS_0:
        info.entity = entityMapper_[pipeId].entityMetaout0;
        entityName = entitySet_[pipeId].tuning_sink1_name;
        break;
      case NODE_ID_META_STATS_1:
        info.entity = entityMapper_[pipeId].entityMetaout1;
        entityName = entitySet_[pipeId].tuning_sink2_name;
        break;
      case NODE_ID_META_STATS_2:
        info.entity = entityMapper_[pipeId].entityMetaout2;
        entityName = entitySet_[pipeId].tuning_sink3_name;
        break;
      default:
        break;
    }
    LOGD("nodeId:%d, w:%d h:%d size:%d entityName:%s\n", info.nodeId,
         info.width, info.height, info.sizeimage, entityName.c_str());

    // only setupLink entities in config, ex gP1MainNodeInfos
    if (info.nodeId == NODE_ID_META_STATS_CFG) {  // for V4L2_TYPE_IS_OUTPUT
                                                  // type, include meta_in/raw_i
      status = mtkV4l2Cam_->setupLink(mdev_index, entityName.c_str(),
                                      entitySet_[pipeId].hub_name.c_str(),
                                      &entitySet_[pipeId]);
    } else {
      status = mtkV4l2Cam_->setupLink(mdev_index,
                                      entitySet_[pipeId].hub_name.c_str(),
                                      entityName.c_str(), &entitySet_[pipeId]);
    }
    if (status < 0) {
      LOGE("setupLink Error %s->%s", entityName.c_str(),
           entitySet_[pipeId].hub_name.c_str());
      return status;
    }
  }
  return 0;
}

int TEST_P1::SetupLinks(bool store_only) {
  int status;
  status = mtkV4l2Cam_->setupLinks(mdev_index, store_only);
  if (status < 0) {
    LOGE("setupLinks Error");
    return status;
  }

  return status;
}

#if 1
int TEST_P1::EnableLink(const char* src_name, const char* sink_name) {
  int status = 0;

  status = mtkV4l2Cam_->enableLink(mdev_index, src_name, sink_name);
  if (status < 0) {
    LOGE("enableLink Error %s->%s", src_name, sink_name);
    return status;
  }

  return status;
}
#endif

int TEST_P1::DisableLink(const char* src_name, const char* sink_name) {
  int status;
  status = mtkV4l2Cam_->disableLink(mdev_index, src_name, sink_name);
  if (status < 0) {
    LOGE("disableLink Error");
    return status;
  }

  return status;
}

int TEST_P1::CloseMediadev() {
  int status;
  status = mtkV4l2Cam_->resetAllLinks(mdev_index);
  if (status < 0)
    LOGE("resetAllLinks Error");

  status = mtkV4l2Cam_->closeMediaDevice(mdev_index);
  if (status < 0)
    LOGE("closeMediaDevice Error");

  return status;
}

int TEST_P1::ResetMediadev() {
  int status;
  status = mtkV4l2Cam_->resetAllLinks(mdev_index);
  if (status < 0)
    LOGE("resetAllLinks Error");

  return status;
}

int TEST_P1::InitIon() {
  int ret;
  ret = ion_init(ionInfo);

  return ret;
}

void TEST_P1::UnInitIon() {
  ion_uninit(ionInfo);
}

/* each of "m_num_buffers" buffers */

int TEST_P1::AllocateStreamBuffers(PipeDepolymemt* pipe) {
  int ret = 0;
  int i;
  int handle_fd = -1;
  void* va = nullptr;

  for (struct p1VideoNodeInfo& info : pipe->m_node_infos) {
    for (i = 0; i < m_num_buffers; i++) {
      ret = ion_alloc(ionInfo, handle_fd, va, info.sizeimage);
      if (ret < 0)
        return ret;
      info.dma_fd.push_back(handle_fd);
      info.mapped.push_back(reinterpret_cast<void*>(va));
      LOGD("ion_alloc_fd: nodeId:%d handle_fd:%d va:0x%x size:%d\n",
           info.nodeId, handle_fd, va, info.sizeimage);
    }
  }
  return 0;
}

int TEST_P1::FreeStreamBuffers(PipeDepolymemt* pipe) {
  for (struct p1VideoNodeInfo& info : pipe->m_node_infos) {
    for (int i = 0; i < m_num_buffers; i++) {
      ion_free(ionInfo, info.dma_fd[i], info.mapped[i], info.sizeimage);
    }
  }
  return 0;
}

int TEST_P1::Int() {
  int status = 0;

  m_enflags = META_IN_EN | META_OUT_0_EN | META_OUT_1_EN | META_OUT_2_EN |
              YUVO1_EN | YUVO2_EN | YUVO3_EN | YUVO4_EN | YUVO5_EN |
              RZH1N2TO1_EN;

  if (!mtkV4l2Cam_) {
    LOGD("%s\n", __FUNCTION__);

    status = Lunch_ccd();
    if (status < 0) {
      LOGE("CCD launch fail");
      return status;
    }

    mtkV4l2Cam_ = new MtkCameraV4L2API();

    for (int i = 0; i < STREAM_NUM; i++) {
      entityMapper_[i] = {
          nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
          nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
      };
    }
    m_mediaEntity.clear();
    requestfd_pool.requestFDs.clear();
    status = mtkV4l2Cam_->openMediaDevice(
        mdev_index, entitySet_[STREAM_NUM].mdev_name, m_enflags);
    if (status < 0) {
      LOGW("open media device fail(%d)", status);
      return status;
    }
    status = mtkV4l2Cam_->getMediaEntities(mdev_index, m_mediaEntity,
                                           &entitySet_[STREAM_NUM]);
    if (status < 0 || m_mediaEntity.size() == 0) {
      LOGE("collect all media entities fail(%d)", status);
    }

    for (int i = 0; i < m_mediaEntity.size(); i++) {
      const char* name = m_mediaEntity[i]->getName();
      uint32_t sensorId = MAIN_CAM;

      // stream 1
      if (std::strcmp(name, entitySet_[STREAM_NUM].sensor_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sensor_name.c_str());
        entityMapper_[sensorId].entitySensor = m_mediaEntity[i];
      } else if (std::strcmp(name,
                             entitySet_[STREAM_NUM].seninf_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].seninf_name.c_str());
        entityMapper_[sensorId].entitySenIf = m_mediaEntity[i];
      } else if (std::strcmp(
                     name, entitySet_[STREAM_NUM].tuning_source_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].tuning_source_name.c_str());
        entityMapper_[sensorId].entityMetain = m_mediaEntity[i];
      } else if (std::strcmp(
                     name, entitySet_[STREAM_NUM].tuning_sink1_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].tuning_sink1_name.c_str());
        entityMapper_[sensorId].entityMetaout0 = m_mediaEntity[i];
      } else if (std::strcmp(
                     name, entitySet_[STREAM_NUM].tuning_sink2_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].tuning_sink2_name.c_str());
        entityMapper_[sensorId].entityMetaout1 = m_mediaEntity[i];
      } else if (std::strcmp(
                     name, entitySet_[STREAM_NUM].tuning_sink3_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].tuning_sink3_name.c_str());
        entityMapper_[sensorId].entityMetaout2 = m_mediaEntity[i];
      } else if (std::strcmp(name,
                             entitySet_[STREAM_NUM].imgo_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].imgo_sink_name.c_str());
        entityMapper_[sensorId].entityMainStream = m_mediaEntity[i];
      } else if (std::strcmp(name,
                             entitySet_[STREAM_NUM].yuvo1_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].yuvo1_sink_name.c_str());
        entityMapper_[sensorId].entityYuv1Stream = m_mediaEntity[i];
      } else if (std::strcmp(name,
                             entitySet_[STREAM_NUM].yuvo2_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].yuvo2_sink_name.c_str());
        entityMapper_[sensorId].entityYuv2Stream = m_mediaEntity[i];
      } else if (std::strcmp(name,
                             entitySet_[STREAM_NUM].yuvo3_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].yuvo3_sink_name.c_str());
        entityMapper_[sensorId].entityYuv3Stream = m_mediaEntity[i];
      } else if (std::strcmp(name,
                             entitySet_[STREAM_NUM].yuvo4_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].yuvo4_sink_name.c_str());
        entityMapper_[sensorId].entityYuv4Stream = m_mediaEntity[i];
      } else if (std::strcmp(name,
                             entitySet_[STREAM_NUM].yuvo5_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].yuvo5_sink_name.c_str());
        entityMapper_[sensorId].entityYuv5Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].rzh1n2to1_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].rzh1n2to1_sink_name.c_str());
        entityMapper_[sensorId].entityCrz1Stream = m_mediaEntity[i];
      } else if (std::strcmp(name, entitySet_[STREAM_NUM].hub_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s", entitySet_[STREAM_NUM].hub_name.c_str());
        entityMapper_[sensorId].entityStreamHub = m_mediaEntity[i];
      }

      // stream 2
      sensorId = SUB_CAM;
      if (std::strcmp(name, entitySet_[STREAM_NUM].sec_sensor_name.c_str()) ==
          0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_sensor_name.c_str());
        entityMapper_[sensorId].entitySensor = m_mediaEntity[i];
      } else if (std::strcmp(name,
                             entitySet_[STREAM_NUM].sec_seninf_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_seninf_name.c_str());
        entityMapper_[sensorId].entitySenIf = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_tuning_source_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_tuning_source_name.c_str());
        entityMapper_[sensorId].entityMetain = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_tuning_sink1_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_tuning_sink1_name.c_str());
        entityMapper_[sensorId].entityMetaout0 = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_tuning_sink2_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_tuning_sink2_name.c_str());
        entityMapper_[sensorId].entityMetaout1 = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_tuning_sink3_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_tuning_sink3_name.c_str());
        entityMapper_[sensorId].entityMetaout2 = m_mediaEntity[i];
      } else if (std::strcmp(
                     name, entitySet_[STREAM_NUM].sec_imgo_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_imgo_sink_name.c_str());
        entityMapper_[sensorId].entityMainStream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_yuvo1_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_yuvo1_sink_name.c_str());
        entityMapper_[sensorId].entityYuv1Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_yuvo2_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_yuvo2_sink_name.c_str());
        entityMapper_[sensorId].entityYuv2Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_yuvo3_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_yuvo3_sink_name.c_str());
        entityMapper_[sensorId].entityYuv3Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_yuvo4_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_yuvo4_sink_name.c_str());
        entityMapper_[sensorId].entityYuv4Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_yuvo5_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_yuvo5_sink_name.c_str());
        entityMapper_[sensorId].entityYuv5Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_rzh1n2to1_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_rzh1n2to1_sink_name.c_str());
        entityMapper_[sensorId].entityCrz1Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name, entitySet_[STREAM_NUM].sec_hub_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_hub_name.c_str());
        entityMapper_[sensorId].entityStreamHub = m_mediaEntity[i];
      }
    }
  }
  return 0;
}

int TEST_P1::Deint() {
  delete mtkV4l2Cam_;
  mtkV4l2Cam_ = NULL;

  return 0;
}

#ifdef USE_GTEST
TEST_F(P1Test, SingleStream1)
#else
int main()
#endif
{
  TEST_P1* pTEST1 = new TEST_P1();  // do one time only, singleton, todo: change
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

    pTEST1->Int();  // do one time only
    pTEST1->mSensorMode = TEST_PATTERN;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_capture_num = 6;
    pTEST1->hasdumpbuf = 1;
    pTEST1->ConfigPipe(pPipe1);
    pTEST1->ConfigRes(pPipe1);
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
          pTEST1->ReInitRequestFD(buffer_index);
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

TEST_F(P1Test, SingleStreamWithSensor1) {
  TEST_P1* pTEST1 = new TEST_P1();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithSensor1+\n");

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE1);

    pTEST1->Int();  // do one time only
    pTEST1->mSensorMode = NORMAL;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_capture_num = 10;
    pTEST1->hasdumpbuf = 0;
    pTEST1->ConfigPipe(pPipe1);
    pTEST1->ConfigRes(pPipe1);
    pTEST1->ConfigSensor(pPipe1);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe1);
    pTEST1->AllocateStreamBuffers(pPipe1);
    pTEST1->SetupStreamBuffer(pPipe1);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

    pTEST1->StreamOn(pPipe1);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_ANALOGUE_GAIN,
                            64 + (64 / pTEST1->m_capture_num) * i);
      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_EXPOSURE,
                            1233 + (1233 / pTEST1->m_capture_num) * i);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST1->DeqBuf(pPipe1);
          pTEST1->ReInitRequestFD(buffer_index);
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
      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_ANALOGUE_GAIN,
                            64 + (64 / pTEST1->m_capture_num) * i);
      pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_EXPOSURE,
                            1233 + (1233 / pTEST1->m_capture_num) * i);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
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
TEST_F(P1Test, SingleStreamWith120fpsSensor1) {
  TEST_P1* pTEST1 = new TEST_P1();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWith120fpsSensor1+\n");

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE1);

    pTEST1->Int();  // do one time only
    pTEST1->mSensorMode = NORMAL;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_capture_num = 700;
    pTEST1->hasdumpbuf = 0;
    pTEST1->subsample_ratio = 4;
    pTEST1->ConfigPipe(pPipe1);
    pTEST1->ConfigRes(pPipe1);
    pTEST1->ConfigSensor(pPipe1);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe1);
    pTEST1->AllocateStreamBuffers(pPipe1);
    pTEST1->SetupStreamBuffer(pPipe1);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

    pTEST1->StreamOn(pPipe1);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->QueHighFPSSensorCtrl(pPipe1, V4L2_CID_MTK_SHUTTER_GAIN_SYNC,
                            500,
                            64 + (256 / pTEST1->m_capture_num) * i);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST1->DeqBuf(pPipe1);
          pTEST1->ReInitRequestFD(buffer_index);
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
      pTEST1->QueHighFPSSensorCtrl(pPipe1, V4L2_CID_MTK_SHUTTER_GAIN_SYNC,
                            700,
                            64 + (128 / pTEST1->m_capture_num) * i);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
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
TEST_F(P1Test, SingleStreamWith240fpsSensor1) {
  TEST_P1* pTEST1 = new TEST_P1();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWith240fpsSensor1+\n");

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE1);

    pTEST1->Int();  // do one time only
    pTEST1->mSensorMode = NORMAL;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_capture_num = 500;
    pTEST1->hasdumpbuf = 0;
    pTEST1->subsample_ratio = 8;
    pTEST1->ConfigPipe(pPipe1);
    pTEST1->ConfigRes(pPipe1);
    pTEST1->ConfigSensor(pPipe1);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe1);
    pTEST1->AllocateStreamBuffers(pPipe1);
    pTEST1->SetupStreamBuffer(pPipe1);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

    pTEST1->StreamOn(pPipe1);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->QueHighFPSSensorCtrl(pPipe1, V4L2_CID_MTK_SHUTTER_GAIN_SYNC,
                            800,
                            64 + (256 / pTEST1->m_capture_num) * i);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST1->DeqBuf(pPipe1);
          pTEST1->ReInitRequestFD(buffer_index);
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
      pTEST1->QueHighFPSSensorCtrl(pPipe1, V4L2_CID_MTK_SHUTTER_GAIN_SYNC,
                            800,
                            64 + (256 / pTEST1->m_capture_num) * i);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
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

TEST_F(P1Test, SingleStreamWithStaggerSensor1) {
  TEST_P1* pTEST1 = new TEST_P1();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithStaggerSensor1+\n");

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE1);

    pTEST1->Int();  // do one time only
    pTEST1->mSensorMode = NORMAL;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_capture_num = 5;
    pTEST1->hasdumpbuf = 1;
    pTEST1->staggerExposureNums = 3;
    pTEST1->ConfigPipe(pPipe1);
    pTEST1->ConfigRes(pPipe1);
    pTEST1->ConfigSensor(pPipe1);

    pTEST1->InitIon();
    pTEST1->ConfigStreamBuffer(pPipe1);
    pTEST1->AllocateStreamBuffers(pPipe1);
    pTEST1->SetupStreamBuffer(pPipe1);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

    pTEST1->StreamOn(pPipe1);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      if (0)
        pTEST1->QueStaggerSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                                     1500 + (1233 / pTEST1->m_capture_num) * i,
                                     128 + (64 / pTEST1->m_capture_num) * i);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST1->DeqBuf(pPipe1);
          pTEST1->ReInitRequestFD(buffer_index);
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
      if (0)
        pTEST1->QueStaggerSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                                     1500 + (1233 / pTEST1->m_capture_num) * i,
                                     128 + (64 / pTEST1->m_capture_num) * i);
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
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

TEST_F(P1Test, SingleStreamWithStaggerPattern) {
  TEST_P1* pTEST1 = new TEST_P1();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithStaggerPattern+\n");

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE1);

    pTEST1->Int();  // do one time only
    pTEST1->mSensorMode = TEST_PATTERN;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_capture_num = 4;
    pTEST1->hasdumpbuf = 1;
    pTEST1->staggerExposureNums = 2;
    pTEST1->ConfigPipe(pPipe1);
    pTEST1->ConfigRes(pPipe1);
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
          buffer_index = pTEST1->DeqBuf(pPipe1);
          pTEST1->ReInitRequestFD(buffer_index);
        } else {
          usleep(3000);
        }
      }
    });
    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      pTEST1->ProcEgnDequeueEvent(pPipe1);  // wait sof
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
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

#ifndef USE_GTEST
  return 0;
#endif
}
TEST_F(P1Test, SingleStreamWithStagger3Pattern) {
  TEST_P1* pTEST1 = new TEST_P1();  // do one time only, singleton, todo: change
                                    // to getInstance
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  LOGD("SingleStreamWithStaggerPattern+\n");

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;

    PipeDepolymemt* pPipe1 = new PipeDepolymemt(PIPE1);

    pTEST1->Int();  // do one time only
    pTEST1->mSensorMode = TEST_PATTERN;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_capture_num = 5;
    pTEST1->hasdumpbuf = 1;
    pTEST1->staggerExposureNums = 3;
    pTEST1->ConfigPipe(pPipe1);
    pTEST1->ConfigRes(pPipe1);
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
          buffer_index = pTEST1->DeqBuf(pPipe1);
          pTEST1->ReInitRequestFD(buffer_index);
        } else {
          usleep(3000);
        }
      }
    });
    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      pTEST1->ProcEgnDequeueEvent(pPipe1);  // wait sof
      pTEST1->QueBuf(pPipe1);
      pTEST1->QueueRequestFD();
    }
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

#ifndef USE_GTEST
  return 0;
#endif
}
