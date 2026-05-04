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
#define LOG_TAG "SALMgr"

#define UNUSED(x) (void)(x)

#include "sal_mgr/SALMgr.h"

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <video/mtk_camera-v4l2-controls.h>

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
CAM_ULOG_DECLARE_MODULE_ID(MOD_IMGSENSOR_BASIC)

int sensorIdToRawId(int sensor_id) {
  switch (sensor_id) {
  case MAIN_CAM:
    return 0;
  case SUB_CAM:
    return 1;
  case MAIN2_CAM:
    return 2;
  case SUB2_CAM:
    return 0;
  case MAIN3_CAM:
    return 0;
  default:
    LOGD("%s: wrong sendor_id %d", __func__, sensor_id);
    return -1;
  }
}

int sensorIdToSvId(int sensor_id) {
  switch (sensor_id) {
  case MAIN_CAM:
    return 0;
  case SUB_CAM:
    return 1;
  case MAIN2_CAM:
    return 2;
  case SUB2_CAM:
    return 3;
  case MAIN3_CAM:
    return 4;
  default:
    LOGD("%s: wrong sendor_id %d", __func__, sensor_id);
    return -1;
  }
}

auto MGR_SAL::readInputMeta(mtk_cam_uapi_meta_raw_stats_cfg* meta_config) {
  auto fname = dump_prefix + sstr("tuning_SAL_3_3.meta");
  LOGD("fname %s", fname.c_str());
  auto addr = meta_config;
  auto size = sizeof(*meta_config);
  BinaryReader(fname).read(addr, size);

  return nullptr;
}

SALWinSize MGR_SAL::testmdlSize() {
  if (mSensorMode == TEST_PATTERN)
    return SALWinSize{SAL_WIN_SIZE_X, SAL_WIN_SIZE_Y};
  else if (subsample_ratio == 4)
    return SALWinSize{SAL_WIN_SIZE_X_120FPS_SENSOR,
                                                SAL_WIN_SIZE_Y_120FPS_SENSOR};
  else if (subsample_ratio == 8)
    return SALWinSize{SAL_WIN_SIZE_X_240FPS_SENSOR,
                                                SAL_WIN_SIZE_Y_240FPS_SENSOR};
  else if (staggerExposureNums == 3)
    return SALWinSize{SAL_WIN_SIZE_X_3EXP_SENSOR, SAL_WIN_SIZE_Y_3EXP_SENSOR};
  else
    return SALWinSize{SAL_WIN_SIZE_X_SENSOR, SAL_WIN_SIZE_Y_SENSOR};
}

void MGR_SAL::ConfigStreamBuffer(PipeDepolymemt* pipe) {
  for (struct SALVideoNodeInfo& info : pipe->m_node_infos) {
    QueryCap(info);
    QueryFormats(info);
    SetSubdevPadFormat(pipe, info);
    SetFormat(info);
  }
}
void MGR_SAL::SetupStreamBuffer(PipeDepolymemt* pipe) {
  std::string name;
  std::string dev_prefix;

  /* Need to setup buf for all video device which linking to subdev */
  if (pipe->rawUsage == SINGLE_RAW)
    dev_prefix = "mtk-cam raw-" +
              std::to_string(sensorIdToRawId(pipe->sensorInfo.id));
  else if (pipe->svUsage == SINGLE_CAMSV)
    dev_prefix = "mtk-cam camsv-" +
              std::to_string(sensorIdToSvId(pipe->sensorInfo.id));

  for (int i = 0; i < m_mediaEntity.size(); i++) {
    if (m_mediaEntity[i]->getName() == NULL) {
      LOGE("mediaEntity name is NULL");
    } else {
      name.assign(m_mediaEntity[i]->getName()
                    ? m_mediaEntity[i]->getName() : "");
    }

    // Find mediaEntity in Graph
    if (name.find(dev_prefix) != std::string::npos && name != dev_prefix) {
      struct SALVideoNodeInfo videoNodeInfo;
      bool IsSetup = false;

      for (struct SALVideoNodeInfo& info : pipe->m_node_infos) {
        // If it's user enque vdev, use info from user
        if (info.entity->getName() == NULL) {
          LOGE("info.entity name is NULL");
        } else {
          if (name == (info.entity->getName() ? info.entity->getName() : "")) {
            LOGD("find enque dev ==%s==", name.c_str());
            SetupBuffers(info);
            IsSetup = true;
            break;
          }
        }
      }

      if (!IsSetup) {
        videoNodeInfo.memory_type = V4L2_MEMORY_DMABUF;
        videoNodeInfo.entity = m_mediaEntity[i];
        SetupBuffers(videoNodeInfo);
      }
    }
  }
}

void MGR_SAL::MetaInConfig(struct SALVideoNodeInfo& info) {
  int i;

  LOGD("mapped.size:%lu", info.mapped.size());
  for (i = 0; i < info.mapped.size(); i++) {
    if (info.mapped[i])
      loadMetaConfig(
          (struct mtk_cam_uapi_meta_raw_stats_cfg*)(intptr_t)info.mapped[i]);
  }
}

void MGR_SAL::loadMetaConfig(mtk_cam_uapi_meta_raw_stats_cfg* meta_config) {
  memset(meta_config, 0, sizeof(*meta_config));
#if 0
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
  if (staggerExposureNums > 1) {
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
#endif
}
int MGR_SAL::Lunch_ccd() {
  if (LIKELY(mIsCCDLaunched)) {
    LOGD("CCD has been launched, do nothing");
    return 0;
  }

  ccd_handle = dlopen("libccd.so", RTLD_NOW);
  int ret;

  if (!ccd_handle) {
    LOGE("dlerror: %s", dlerror());
    return -1;
  }

  auto fn_init = (void (*)(void))dlsym(ccd_handle, "ccd_init");
  if (!fn_init) {
    LOGE("dlerror: %s", dlerror());
    ret = dlclose(ccd_handle);
    return -1;
  }

  (*fn_init)();

  mIsCCDLaunched = true;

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

inline std::string FormatToString(int format) {
  return std::string(reinterpret_cast<char*>(&format), 4);
}

inline char* CurrentTime(char* time_string) {
  time_t current_time;
  char cTimeString[CTIMER_STRING_L];
  struct timeval tv;
  int ret;

  current_time = time(NULL);
  if (current_time < 0)
    LOGD("Get current_time error %d\n", (int)current_time);
  gettimeofday(&tv, NULL);

  ctime_r(&current_time, cTimeString);
  ret = snprintf(time_string, (CTIMER_STRING_L + TIMEVAL_USEC_L) * sizeof(char),
           "%.19s.%lu", cTimeString, tv.tv_usec);
  if (ret < 0)
    LOGD("snprintf error: %d\n", ret);

  return time_string;
}

MGR_SAL::MGR_SAL(struct sal_info salinfo) {
  LOGD(
      "=============================== SAL start "
      "===============================\n");
  m_num_buffers = salinfo.num_buffers;
  hasdumpbuf = salinfo.dumpbuf;
  mtkV4l2Cam_ = NULL;
  m_enflags = 0;
  m_capture_num = 0;
  mSensorMode = NORMAL;
  mdev_index = 0;
  planeinx = 0;
  timer_clear = 0;
  timer_timeout = 0;
  test_is_running = 0;
  enqueued_request_num = 0;
  staggerExposureNums = 0;
  subsample_ratio = 0;
  p_requestfd_pool = NULL;
}

int MGR_SAL::VideoNodeSubscribeevent(std::shared_ptr<MediaEntity> Entity,
                                     int event) {
  int status = 0;

  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  if (videonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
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
int MGR_SAL::VideoNodeDeqeventReqDrained(std::shared_ptr<MediaEntity> Entity) {
  int status = 0;
  int poll_status;
  char time_string[256];
  struct pollfd pfd = {0, 0, 0};
  string task_name;

  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  if (videonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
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

int MGR_SAL::VideoNodeDeqevent(std::shared_ptr<MediaEntity> Entity) {
  int status = 0;
  int poll_status;
  char time_string[256];
  struct pollfd pfd = {0, 0, 0};
  string task_name;

  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  if (videonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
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

int MGR_SAL::VideoNodeUnsubscribeevent(std::shared_ptr<MediaEntity> Entity,
                                       int event) {
  int status = 0;

  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  if (videonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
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

enum v4l2_buf_type MGR_SAL::VideoNodeGetBufType(
    std::shared_ptr<MediaEntity> Entity) {
  std::shared_ptr<V4L2VideoNode> videonode;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  if (videonode == NULL) {
    LOGE("getDevice failed");
    return V4L2_BUF_TYPE_VIDEO_CAPTURE;  // todo: error handling
  }

  return videonode->GetBufferType();
}

int MGR_SAL::SubVideoNodeQueryFormats(
    unsigned int pad,
    std::shared_ptr<MediaEntity> Entity,
    map<unsigned int, std::vector<SizeRange>> formats) {
  std::shared_ptr<V4L2Subdevice> videonode;
  struct media_entity_desc entity;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  if (videonode == NULL) {
    LOGE("getDevice failed");
    return -1;
  }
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

int MGR_SAL::SubVideoNodeEnumSetFrameIntervals(
    std::shared_ptr<MediaEntity> Entity,
    struct v4l2_subdev_format& Format) {
  std::shared_ptr<V4L2Subdevice> subvideonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_subdev_frame_interval frame_intervals;
  std::vector<v4l2_fract> intervals;
  int status;
  string task_name;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)subvideonode);
  if (subvideonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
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

  return status;
}

int MGR_SAL::SubVideoNodeSetFormat(std::shared_ptr<MediaEntity> Entity,
                                   struct v4l2_subdev_format& Format) {
  std::shared_ptr<V4L2Subdevice> subvideonode;
  struct media_entity_desc Entity_desc;
  int status, w = 0, h = 0, code = 0;
  string task_name;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)subvideonode);
  if (subvideonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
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

int MGR_SAL::SubVideoNodeGetFormat(std::shared_ptr<MediaEntity> Entity,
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

int MGR_SAL::SubVideoNodeGetControl(std::shared_ptr<MediaEntity> Entity,
                                    int control_id,
                                    int* control_value) {
  std::shared_ptr<V4L2Subdevice> subvideonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_control control = {};
  int status;
  string task_name;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)subvideonode);
  if (subvideonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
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
int MGR_SAL::SubVideoNodeSetControl(std::shared_ptr<MediaEntity> Entity,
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
  if (subvideonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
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
  LOGD("==%s==id:0x%x, value:%d request_fd:%d", task_name.c_str(),
          control_id, control_value, request_fd);

  if (control_id == V4L2_CID_MTK_CAM_FEATURE) {
    status =
        subvideonode->SetControl(static_cast<int>(control_id),
                              static_cast<int64_t>(control_value), request_fd);
  } else {
    status =
        subvideonode->SetControl(static_cast<int>(control_id),
                              static_cast<int>(control_value), request_fd);
  }

  if (status < 0) {
    LOGE("%s : SetControl :0x%x with value : %d failed error:%s", __FUNCTION__,
         control_id, control_value, strerror(errno));
    return status;
  }
  return 0;
}

int MGR_SAL::SubVideoNodeSetHDRControl(std::shared_ptr<MediaEntity> Entity,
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
  if (subvideonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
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
    // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR) <<task_name;
    LOGE("%s : SetControl :0x%x with exp/gain:%d/%d failed error:%s",
         __FUNCTION__, control_id, me_shutter, me_gain, strerror(errno));
    return status;
  }
  return 0;
}

int MGR_SAL::setExposure(std::shared_ptr<MediaEntity> Entity,
                                       int control_id,
                                       struct ExposureTable exp_table[],
                                       int request_fd) {
  std::shared_ptr<V4L2Subdevice> subvideonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_ext_control control = {};
  struct mtk_hdr_ae ae_ctrl;
  int status;
  string task_name;
  int exp_num = 1;
  int exp_order[MAX_EXPOSURE_NUM] = {0};
  int exp_cnt;

  if (staggerExposureNums == 3) {  // todo: expand other cases
    exp_order[L_EXPOSURE] = 1;
    exp_order[M_EXPOSURE] = 1;
    exp_order[S_EXPOSURE] = 1;
    exp_num = staggerExposureNums;
  } else if (staggerExposureNums == 2) {
    exp_order[L_EXPOSURE] = 1;
    exp_order[M_EXPOSURE] = 1;
    exp_num = staggerExposureNums;
  } else {
    exp_order[L_EXPOSURE] = 1;
  }

  Entity->getDevice((std::shared_ptr<V4L2Device>&)subvideonode);
  if (subvideonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
  Entity->getEntityDesc(Entity_desc);
  task_name = Entity_desc.name;
  task_name = task_name + " :subvideonode->SetHighFPSControl";

  LOGD("==%s==id:0x%x, request_fd:%d", task_name.c_str(),
          control_id, request_fd);

  for (int exp = 0; exp < MAX_EXPOSURE_NUM; exp++) {
    if (exp_order[exp] == 0)
      continue;
    LOGD("exp:%d value:%d/%d", exp,
      exp_table[exp].shutter, exp_table[exp].gain);
    switch (exp) {
      case L_EXPOSURE:
        ae_ctrl.exposure.le_exposure = exp_table[exp].shutter;
        ae_ctrl.gain.le_gain = exp_table[exp].gain;
        break;
      case M_EXPOSURE:
        ae_ctrl.exposure.me_exposure = exp_table[exp].shutter;
        ae_ctrl.gain.me_gain = exp_table[exp].gain;
        break;
      case S_EXPOSURE:
        ae_ctrl.exposure.se_exposure = exp_table[exp].shutter;
        ae_ctrl.gain.se_gain = exp_table[exp].gain;
        break;
      case SS_EXPOSURE:
        ae_ctrl.exposure.sse_exposure = exp_table[exp].shutter;
        ae_ctrl.gain.sse_gain = exp_table[exp].gain;
        break;
      case SSS_EXPOSURE:
        ae_ctrl.exposure.ssse_exposure = exp_table[exp].shutter;
        ae_ctrl.gain.ssse_gain = exp_table[exp].gain;
        break;
      default:
        LOGE("Not defined multi-exposure order:%d", exp);
        return -1;
    }
  }

  control.id = control_id;
  control.size = sizeof(ae_ctrl);
  control.ptr = &ae_ctrl;

  status = subvideonode->SetControl(&control, request_fd);
  if (status < 0) {
    // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR) <<task_name;
    LOGE("%s : SetControl :0x%x failed error:%s",
         __FUNCTION__, control_id, strerror(errno));
    return status;
  }
  return 0;
}

int MGR_SAL::VideoNodeQueryCap(std::shared_ptr<MediaEntity> Entity) {
  int status = 0;
  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_capability cap;
  string task_name;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  if (videonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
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

int MGR_SAL::VideoNodeQueryFormats(std::shared_ptr<MediaEntity> Entity) {
  int status = 0;
  int i = 0;
  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_fmtdesc fmtdesc;
  string task_name;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  if (videonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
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

int MGR_SAL::VideoNodeSetFormat(std::shared_ptr<MediaEntity> Entity,
                                V4L2Format& v4l2_fmt) {
  int status = 0;
  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_fmtdesc fmtdesc;
  string task_name;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  if (videonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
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
    LOGD("size:%d, width:%d, height:%d, stride:%d, request_fd:%d, num_plane:%d",
         v4l2_fmt.SizeImage(0), v4l2_fmt.Width(), v4l2_fmt.Height(),
         v4l2_fmt.BytesPerLine(0), v4l2_fmt.RequestFd(), v4l2_fmt.NumPlane());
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

int MGR_SAL::SubdevSetControl(std::shared_ptr<MediaEntity> subDevEntity,
                            struct v4l2_ext_control* ext_control,
                            int requestFd) {
  std::shared_ptr<V4L2Subdevice> subDevice;
  struct media_entity_desc entityDesc;
  std::string entityName;
  int status = 0;

  subDevEntity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  if (subDevice == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
  subDevEntity->getEntityDesc(entityDesc);

  entityName = entityDesc.name;
  entityName = entityName + " :videoNode->SetControl";
  LOGD("==%s==", entityName.c_str());

  status = subDevice->SetControl(ext_control, requestFd);
  if (status < 0) {
    LOGE("SubdevSetControl Error");
    return status;
  }

  return status;
}

int MGR_SAL::VideoNodeBufRelease(std::shared_ptr<MediaEntity> Entity,
                                 enum v4l2_memory memory_type) {
  int status = 0;
  int i = 0;
  string task_name;

  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  if (videonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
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

int MGR_SAL::VideoNodeStart(std::shared_ptr<MediaEntity> Entity) {
  int status = 0;
  char time_string[256];
  string task_name;

  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  if (videonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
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

int MGR_SAL::VideoNodePutFrame(std::shared_ptr<MediaEntity> Entity,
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

  LOGD("==%s==", task_name.c_str());
  LOGD("   index   %d ", buffer.Index());
  LOGD("   type    %d ", buffer.Type());
  LOGD("   bytesused   %d ", buffer.BytesUsed(0));
  LOGD("   flags       0x%08x ", buffer.Flags());
  LOGD("   length: %d ", buffer.Length(0));
  LOGD("   requestFd: 0x%x", buffer.RequestFd());

  status = videonode->PutFrame(&buffer);
  if (status < 0) {
    LOGE("PutFrame Error");
  }
  return status;
}

int MGR_SAL::VideoNodeGrabFrame(std::shared_ptr<MediaEntity> Entity,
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
  int poll_loop_cnt = 10;
  vector<string> split_words{};
  int pos = 0;
  string space_delimiter = " ";
  struct mtk_cam_uapi_meta_camsv_stats_0 *sv_stats0;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  if (videonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
  Entity->getEntityDesc(Entity_desc);
  string devname = videonode->Name();
  string rawname;
  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->GrabFrame";
  LOGD("==%s==", task_name.c_str());

  LOGD("[Wait] SAL isp done to dqbuf!! %s", CurrentTime(time_string));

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
  while ((pos = task_name.find(space_delimiter)) != string::npos) {
      split_words.push_back(task_name.substr(0, pos));
      task_name.erase(0, pos + space_delimiter.length());
  }
  split_words.push_back(task_name);

  rawname = split_words[1];  // e.g. raw-0
  node_name = split_words[2];  // e.g. main-stream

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
        ret = mkdir(SAVE_PATH, 0777);
        if (ret < 0) {
          status = -1;
          return status;
        }
      }
      if (!v4l2_type_is_meta(buffer_type))
        ret = snprintf(filename, sizeof(filename),
                 SAVE_PATH "sal_%s_%s_%d_%d_%dx%d_%d_4cc_0x%x_%s.raw",
                 node_name.c_str(), rawname.c_str(), tmpFileCounter,
                 outbuf_index, v4l2_fmt.Width(), v4l2_fmt.Height(),
                 v4l2_fmt.BytesPerLine(0), v4l2_fmt.PixelFormat(),
                 node_name.c_str());
      else
        ret = snprintf(filename, sizeof(filename),
                 SAVE_PATH "sal_%s_%d_%d_%d.raw",
                 node_name.c_str(), tmpFileCounter, outbuf_index,
                 v4l2_fmt.SizeImage(0));
      if (ret < 0)
        LOGD("snprintf error: %d\n", ret);
      LOGD("SAL %s: %d saveBufToFile to %s\n", node_name.c_str(), outbuf_index,
           filename);
      if (strcmp(node_name.c_str(), "main-stream") == 0 &&
            rawname.find("camsv") != std::string::npos) {
        sv_stats0 =
          reinterpret_cast<struct mtk_cam_uapi_meta_camsv_stats_0 *>
          (mapped[outbuf_index]);
        LOGD("map va(%p) meta buf size(%d) %s %s", mapped[outbuf_index],
             sv_stats0->pd_stats.pdo_buf.offset,
             rawname.c_str(), node_name.c_str());
        if (saveBufToFile(filename,
              reinterpret_cast<unsigned char*>(mapped[outbuf_index]) +
                sv_stats0->pd_stats.pdo_buf.offset,
                v4l2_fmt.BytesPerLine(0) * v4l2_fmt.Height()) == FALSE) {
          LOGE("SAL %s: fail saveBufToFile\n", node_name.c_str());
        }
      } else if (strcmp(node_name.c_str(), "main-stream") == 0 &&
            rawname.find("raw") != std::string::npos) {
        if (saveBufToFile(filename,
              reinterpret_cast<unsigned char*>(mapped[outbuf_index]),
              v4l2_fmt.BytesPerLine(0) * v4l2_fmt.Height()) == FALSE) {
          LOGE("SAL %s: fail saveBufToFile\n", node_name.c_str());
        }
      } else {
        if (saveBufToFile(filename,
              reinterpret_cast<unsigned char*>(mapped[outbuf_index]),
              v4l2_fmt.BytesPerLine(0) * v4l2_fmt.Height()) == FALSE) {
          LOGE("SAL %s: fail saveBufToFile\n", node_name.c_str());
        }
      }
      /* ToDo:YM for stagger test*/
      if ((!v4l2_type_is_meta(buffer_type)) && (staggerExposureNums > 1)) {
          // todo: outbuf.NumPlane() is wrong for 2 stagger case, debug it
          for (int i = 0; i < staggerExposureNums; i++) {
          LOGD("[AfterDeQ] plane%d va:%p fd:%d offset:%d sizeofimage:%d", i,
              reinterpret_cast<unsigned char*>(mapped[outbuf_index]) +
                                                outbuf.DataOffset(i),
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
            ret = snprintf(filename, sizeof(filename),
                     SAVE_PATH "sal_%s_%s_%d_%d_%dx%d_%d_4cc_0x%x_%s.raw",
                     node_name.c_str(), rawname.c_str(), tmpFileCounter,
                     outbuf_index, v4l2_fmt.Width(), v4l2_fmt.Height(),
                     v4l2_fmt.BytesPerLine(0), v4l2_fmt.PixelFormat(),
                     node_name.c_str());
            if (ret < 0)
              LOGD("snprintf error: %d\n", ret);
            if (saveBufToFile(
                    filename,
                    reinterpret_cast<unsigned char*>(mapped[outbuf_index]) +
                        outbuf.DataOffset(i),
                    v4l2_fmt.SizeImage(i)) == FALSE) {
              LOGE("SAL %s: fail saveBufToFile\n", node_name.c_str());
            }
          }
        }
      }
    }
    tmpFileCounter++;
  }
  return outbuf_index;
}

int MGR_SAL::VideoNodeUnmapMem(std::shared_ptr<MediaEntity> Entity,
                               vector<void*> addr) {
  int status = 0;

  std::shared_ptr<V4L2VideoNode> videonode;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  if (videonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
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

int MGR_SAL::VideoNodeStop(std::shared_ptr<MediaEntity> Entity) {
  int status = 0;
  string task_name;

  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  if (videonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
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

void MGR_SAL::SetTimerTimeout(int delay) {
  clock_t start;
  clock_t end;
  timer_timeout = false;

  start = clock();
  if (start < 0) {
    LOGE("clock start error \n");
    return;
  }
  LOGD("Timer start to run \n");
  do {
    if (this->timer_clear) {
      LOGD("Timer stop normally \n");
      return;
    }
    end = clock();
    if (end < 0) {
      LOGE("clock end error \n");
      return;
    }
  } while (((end - start) / (CLOCKS_PER_SEC / 1000)) < delay);

  timer_timeout = true;
  LOGD("Timer timout \n");
  // ASSERT_FALSE(timer_timeout) <<" test timeout";
}

void MGR_SAL::TimerStop() {
  this->timer_clear = true;
}

int MGR_SAL::ReInitRequestFD(int request_fd_index) {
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

int MGR_SAL::TryReInitRequestFD() {
  int status = -1;
  int request_fd;
  int size = used_requestfd_pool.requestFDs.size();

  for (int i = 0; i < size; i++) {
    request_fd = used_requestfd_pool.requestFDs[i].FD;
    if (mtkV4l2Cam_->reInitRequest(mdev_index, request_fd, 100) != 0) {
      LOGE("recycle request_fd(%d) failed", request_fd);
    } else {
      LOGD("recycle request_fd(%d) success", request_fd);
      used_requestfd_pool.requestFDs.erase(
                                  used_requestfd_pool.requestFDs.begin() + i);
    }
  }

  return 0;
}

int MGR_SAL::StreamOff(PipeDepolymemt* pipe) {
  int plane = 0;
  int status = 0;
  int request_fd;
  struct v4l2_ext_control control = {};

  if (pipe->mPipeId < 0) {
    LOGE("mPipeId is negative:%d", pipe->mPipeId);
    return -1;
  }

  for (struct SALVideoNodeInfo& info : pipe->m_node_infos) {
    if (info.memory_type == V4L2_MEMORY_MMAP) {
      VideoNodeUnmapMem(info.entity, info.mapped);
    }
    VideoNodeStop(info.entity);
    VideoNodeBufRelease(info.entity, info.memory_type);
  }
  if (pipe->rawUsage != NO_RAW)
    VideoNodeUnsubscribeevent(
      this->entityMapper_[pipe->mPipeId].entityStreamHub,
      V4L2_EVENT_ALL);  // todo need check sensor id

  if (mSensorMode != TEST_PATTERN) {
    //  Power off sensor
    control.id = V4L2_CID_MTK_SENSOR_POWER;
    control.value = 0;
    request_fd = -1;  // todo: immediate mode, check PipeMgr::setControl
    status = SubVideoNodeSetControl(
                this->entityMapper_[pipe->mPipeId].entitySensor,
                control.id, control.value, request_fd);
  }

  if (status < 0)
    LOGD("Power off sensor failed:%d", status);
  else
    LOGD("Power off sensor success");

  TryReInitRequestFD();

  return 0;
}

int MGR_SAL::StreamOn(PipeDepolymemt* pipe) {
  int status = -1;
  std::string name;
  std::string dev_prefix;

  /*
  for (struct SALVideoNodeInfo& info : pipe->m_node_infos) {
    VideoNodeStart(info.entity);
  }
  */

  /* Need to stream on all video device which linking to subdev */
  if (pipe->rawUsage == SINGLE_RAW)
    dev_prefix = "mtk-cam raw-" +
              std::to_string(sensorIdToRawId(pipe->sensorInfo.id));
  else if (pipe->svUsage == SINGLE_CAMSV)
    dev_prefix = "mtk-cam camsv-" +
              std::to_string(sensorIdToSvId(pipe->sensorInfo.id));

  for (int i = 0; i < m_mediaEntity.size(); i++) {
    if (m_mediaEntity[i]->getName() == NULL) {
      LOGE("mediaEntity name is NULL");
      return -1;
    }
    name.assign(m_mediaEntity[i]->getName() ? m_mediaEntity[i]->getName() : "");

    // Find mediaEntity in Graph
    if (name.find(dev_prefix) != std::string::npos && name != dev_prefix)
      VideoNodeStart(m_mediaEntity[i]);
  }

  return 0;
}

int MGR_SAL::AllocateRequestFDs(void) {
  int requestFd = 0;
  int status = 0;

  // initialize request FD pool
  for (int i = 0; i < m_num_buffers; i++) {
    if (mtkV4l2Cam_->allocateRequest(mdev_index, requestFd) >= 0) {
      struct sal_requestFD request;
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

int MGR_SAL::UpdateRequestFDs(int request_fd_index) {
  int requestFd = 0;
  int status = 0;

  // update request FD pool
  if (mtkV4l2Cam_->allocateRequest(mdev_index, requestFd) >= 0) {
    struct sal_requestFD old_request;
    pthread_mutex_lock(&(p_requestfd_pool->request_lock));
    old_request.FD = requestfd_pool.requestFDs[request_fd_index].FD;
    old_request.in_use = false;
    used_requestfd_pool.requestFDs.push_back(old_request);

    requestfd_pool.requestFDs[request_fd_index].FD = requestFd;
    requestfd_pool.requestFDs[request_fd_index].in_use = false;
    enqueued_request_num--;
    LOGD("enqueued_request_num:%d", enqueued_request_num);
    pthread_mutex_unlock(&(p_requestfd_pool->request_lock));
    TryReInitRequestFD();
  } else {
    status = -1;
    // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR)
    // <<"mtkV4l2Cam_->allocateRequest()";
    return status;
  }

  return status;
}

int MGR_SAL::QueueRequestFD() {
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
  LOGD("enqueued_request_num:%d", enqueued_request_num);
  pthread_mutex_unlock(&(p_requestfd_pool->request_lock));

  return 0;
}

bool MGR_SAL::IsRequestFDAvailable() {
  int status;

  if (p_requestfd_pool->requestFDs[p_requestfd_pool->requestFD_index].in_use ==
      true)
    return false;

  return true;
}

int MGR_SAL::IncreaseRequestFDIndex() {
  int status;

  p_requestfd_pool->requestFD_index++;
  if (p_requestfd_pool->requestFD_index == m_num_buffers)
    p_requestfd_pool->requestFD_index = 0;

  return 0;
}

int MGR_SAL::CloseRequestFDs() {
  for (int i = 0; i < m_num_buffers; i++) {
    close(p_requestfd_pool->requestFDs[p_requestfd_pool->requestFD_index].FD);
  }
  return 0;
}

int MGR_SAL::RequestFD(int request_fd_index) {
  int fd;

  fd = p_requestfd_pool->requestFDs[request_fd_index].FD;
  LOGD("RequestFD idx:%d fd:%d", request_fd_index, fd);

  return fd;
}

int MGR_SAL::CurrentBufferIndex() {
  return p_requestfd_pool->requestFD_index;
}

void* MGR_SAL::GetBufVa(PipeDepolymemt* pipe, int buffer_index,
                        int video_node_id) {
  void* vaddr = NULL;
  struct mtk_cam_uapi_meta_camsv_stats_0 *sv_stats0;

  for (struct SALVideoNodeInfo& info : pipe->m_node_infos) {
    if (info.nodeId == video_node_id) {
      switch (info.nodeId) {
      case NODE_ID_SV_MAIN_STREAM:
        // get buf baseaddr and ignore the header part
        // todo: expend for 3 stagger case
        sv_stats0 =
          reinterpret_cast<struct mtk_cam_uapi_meta_camsv_stats_0 *>
          (info.mapped[buffer_index]);
        vaddr = reinterpret_cast<char*>(info.mapped[buffer_index]) +
                  sv_stats0->pd_stats.pdo_buf.offset;
        LOGD("GetBufVa: video_node_id(%d) va(%p + %u = %p)", video_node_id,
                info.mapped[buffer_index],
                sv_stats0->pd_stats.pdo_buf.offset,
                vaddr);
        return vaddr;
      case NODE_ID_MAIN_STREAM:
        // get buf baseaddr and ignore the header part
        // todo: expend for 3 stagger case
        vaddr = reinterpret_cast<char*>(info.mapped[buffer_index]);
        LOGD("GetBufVa: video_node_id(%d) va(%p)", video_node_id, vaddr);
        return vaddr;
      }
    }
  }

  LOGE("GetBufVa failed: video_node_id(%d)", video_node_id);
  return vaddr;
}

int MGR_SAL::QueBuf(PipeDepolymemt* pipe) {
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

  for (struct SALVideoNodeInfo& info : pipe->m_node_infos) {
    info.bufpool[buffer_idx].SetFd(info.dma_fd.at(buffer_idx), 0);
    info.bufpool[buffer_idx].SetRequestFd(requestFd);
    if ((staggerExposureNums > 1) | subsample_ratio) {
      for (int i = 0; i < info.bufpool[buffer_idx].NumPlane(); i++) {
        LOGD("[QueBuf] test: NumPlane = %d", i);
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

int MGR_SAL::QueStaggerSensorCtrl(PipeDepolymemt* pipe,
                                  int control_id,
                                  int exp_me,
                                  int gain_me) {
  int status;
  int buffer_idx = 0;
  int requestFd = 0;
  int pipeId = pipe->mPipeId;
  if (pipeId < 0) {
    LOGE("pipeId is negative:%d", pipeId);
    return -1;
  }
  // VideoNodePutFrame
  buffer_idx = p_requestfd_pool->requestFD_index;
  requestFd = RequestFD(buffer_idx);
  if (!(IsRequestFDAvailable())) {
    // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR) <<"QueBuf failed, FD : "
    //                            <<requestFd <<" is not available";
    return -1;
  }
  LOGD("[QueStaggerSensorCtrl] index = %d", buffer_idx);
  SubVideoNodeSetHDRControl(this->entityMapper_[pipeId].entitySensor,
                            control_id, exp_me, gain_me, requestFd);
  return 0;
}

int MGR_SAL::QueSensorCtrl(PipeDepolymemt* pipe,
                                  int control_id,
                                  struct ExposureTable exp_table[],
                                  int enque_mode) {
  int status;
  int buffer_idx = 0;
  int requestFd = 0;
  int pipeId = pipe->mPipeId;
  if (pipeId < 0) {
    LOGE("pipeId is negative:%d", pipeId);
    return -1;
  }
  // VideoNodePutFrame
  buffer_idx = p_requestfd_pool->requestFD_index;

  if (enque_mode == NORMALMODE)
    requestFd = RequestFD(buffer_idx);
  else if (enque_mode == IMMEDIATEMODE)  // It's for 1st senser setting
    requestFd = -1;

  if (!(IsRequestFDAvailable())) {
    // EXPECT_EQ(status, (int)EV4L2Api::NO_ERROR) <<"QueBuf failed, FD : "
    //                            <<requestFd <<" is not available";
    return -1;
  }

  LOGD("[QueSensorCtrl] index = %d", buffer_idx);
  setExposure(this->entityMapper_[pipeId].entitySensor, control_id,
                            exp_table, requestFd);
  return 0;
}

int MGR_SAL::DeqBuf(PipeDepolymemt* pipe) {
  int retry_allocate = 0;
  int status;
  int idx = 0;
  int requestFd = 0;

  for (struct SALVideoNodeInfo& info : pipe->m_node_infos) {
    idx = VideoNodeGrabFrame(info.entity, info.v4l2_format, info.mapped);
  }

  return idx;
}

int MGR_SAL::ProcEgnSubscribeEvent(PipeDepolymemt* pipe) {
  int status = -1;
  if (pipe->mPipeId < 0) {
    LOGE("pipe->mPipeId is negative:%d", pipe->mPipeId);
    return -1;
  }

  if (pipe->rawUsage != NO_RAW) {
    status = VideoNodeSubscribeevent(
        this->entityMapper_[pipe->mPipeId].entityStreamHub,
        V4L2_EVENT_FRAME_SYNC);
  }

  if (pipe->svUsage != NO_CAMSV) {
    status = VideoNodeSubscribeevent(
        this->entityMapper_[pipe->mPipeId].entitySvStreamHub,
        V4L2_EVENT_FRAME_SYNC);
  }
  return status;
}

int MGR_SAL::ProcEgnDequeueEvent(PipeDepolymemt* pipe) {
  int status = -1;
  if (pipe->mPipeId < 0) {
    LOGE("pipe->mPipeId is negative:%d", pipe->mPipeId);
    return -1;
  }

  if (pipe->rawUsage != NO_RAW) {
    status = VideoNodeDeqevent(
                this->entityMapper_[pipe->mPipeId].entityStreamHub);
  }

  if (pipe->svUsage != NO_CAMSV) {
    status = VideoNodeDeqevent(
                this->entityMapper_[pipe->mPipeId].entitySvStreamHub);
  }

  return status;
}

int MGR_SAL::QueryCap(struct SALVideoNodeInfo& info) {
  int status = 0;

  status = VideoNodeQueryCap(info.entity);
  if (status != 0) {
    return -1;
  }

  return 0;
}

int MGR_SAL::QueryFormats(struct SALVideoNodeInfo& info) {
  int status = -1;

  status = VideoNodeQueryFormats(info.entity);
  if (status != 0) {
    return -1;
  }

  return 0;
}
int MGR_SAL::SetSubdevPadFormat(PipeDepolymemt* pipe,
                                struct SALVideoNodeInfo& info) {
  int status = 0;
  int pipeId = pipe->mPipeId;
  struct v4l2_subdev_format subdev_fmt;

  if (pipeId < 0) {
    LOGE("pipeId is negative:%d", pipeId);
    return -1;
  }

  // set pad format
  if (info.nodeId == NODE_ID_MAIN_STREAM) {
    subdev_fmt.pad = HUB_IMGO_PAD;
  } else if (info.nodeId == NODE_ID_YUVO_1) {
    subdev_fmt.pad = HUB_YUVO1_PAD;
  } else if (info.nodeId == NODE_ID_SV_MAIN_STREAM) {
    subdev_fmt.pad = 1;
  } else {
    return 0;
  }
  subdev_fmt.which = V4L2_SUBDEV_FORMAT_ACTIVE;
  subdev_fmt.format.width = info.width;
  subdev_fmt.format.height = info.height;

  if (pipe->rawUsage == SINGLE_RAW) {
    status = SetSubdevFormat(this->entityMapper_[pipeId].entityStreamHub,
                              subdev_fmt);
    if (status < 0)
      return status;
  }

  if (pipe->svUsage == SINGLE_CAMSV) {
    status = SetSubdevFormat(
                this->entityMapper_[pipeId].entitySvStreamHub, subdev_fmt);
    if (status < 0)
      return status;
  }
  return 0;
}

int MGR_SAL::SetFormat(struct SALVideoNodeInfo& info) {
  int status = 0;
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

  if (staggerExposureNums == 3)  // todo: need to expand other features
    fmt->SetFeatureId(EFeatureId::STAGGER_3_EXPOSURE_LE_ME_SE);
  else if (staggerExposureNums == 2)
    fmt->SetFeatureId(EFeatureId::STAGGER_2_EXPOSURE_LE_SE);


  status = VideoNodeSetFormat(entity, *fmt);
  if (status != 0)
    return -1;

  info.sizeimage = 0;
  for (int i = 0; i < fmt->NumPlane(); i++)
    info.sizeimage += fmt->SizeImage(i);

  return 0;
}

int MGR_SAL::SetupBuffers(struct SALVideoNodeInfo& info) {
  enum v4l2_memory memory_type = info.memory_type;
  int status = 0;
  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_fmtdesc fmtdesc;
  string task_name;
  std::shared_ptr<MediaEntity> Entity = info.entity;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  if (videonode == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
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

int MGR_SAL::SetSubdevFormat(std::shared_ptr<MediaEntity> entitysenIf,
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

int MGR_SAL::SetSensorControl(int control_id,
                              int control_value,
                              std::shared_ptr<MediaEntity> entity) {
  int status;
  int requestFd =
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

int MGR_SAL::SetSenifControl(int control_id,
                             int control_value,
                             std::shared_ptr<MediaEntity> entity) {
  struct v4l2_control control;
  int status;
  int requestFd = -1;  // immediate mode: -1

  status = SubVideoNodeSetControl(entity, control_id, control_value, requestFd);
  if (status != 0) {
    return -1;
  }
  LOGD("%s : set control %d with value %d", __FUNCTION__, control_id,
       control_value);

  return 0;
}

int MGR_SAL::queryPadFormats(unsigned int pad,
                                 std::shared_ptr<MediaEntity> Entity,
                                 std::vector<unsigned int>& formats) {
  std::shared_ptr<V4L2Subdevice> videonode;
  struct media_entity_desc entity;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  if (videonode == NULL) {
    LOGE("getDevice failed");
    return -1;
  }
  Entity->getEntityDesc(entity);

  if (pad >= entity.pads) {
    LOGE("%s : Invalid pad: %u", __FUNCTION__, pad);
    return -1;
  }

  for (unsigned int& code : videonode->enumPadCodes(pad)) {
    LOGD("collect code:0x%x", code);
    formats.push_back(code);
  }

  if (formats.size() == 0) {
    LOGE("%s : pad %d, videonode->enumPadCodes failed", __FUNCTION__, pad);
    return -1;
  }
  return 0;
}

std::vector<unsigned int> MGR_SAL::querySensorFormat(PipeDepolymemt* pipe) {
  unsigned int pad = 0;
  std::vector<unsigned int> formats;
  int pipeId = pipe->mPipeId;
  const unsigned int sensorId = pipe->sensorInfo.id;

  if (pipeId < 0) {
    LOGE("pipeId is negative:%d", pipeId);
    return formats;
  }

  auto it = sensorModeStorage_.find(SensorId(sensorId));
  if (it != sensorModeStorage_.end()) {
    formats = it->second;
  } else {
    queryPadFormats(pad,
                    this->entityMapper_[pipeId].entitySensor,
                    formats);
    if (formats.size() > 0)
      sensorModeStorage_.insert(
          std::make_pair(SensorId(sensorId), formats));
  }

  for (unsigned int& format : formats)
    LOGD("query mbus format: 0x%x", format);

  return formats;
}

struct mtk_sensor_static_param MGR_SAL::getSensorStaticInformation(
    std::shared_ptr<MediaEntity> Entity,
    uint32_t sensorScenario,
    int32_t& status) const {
  struct mtk_sensor_static_param staticParam;
  std::shared_ptr<V4L2Subdevice> subDevice;
  struct media_entity_desc Entity_desc;
  string entityName;
  struct v4l2_queryctrl queryCtrl;
  struct v4l2_ext_control ext_ctrl;

  staticParam.scenario_id = sensorScenario;
  staticParam.vblank = 0;
  staticParam.hblank = 0;
  staticParam.pixelrate = 0;
  staticParam.cust_pixelrate = 0;
  staticParam.fps = 0;
  staticParam.grab_w = 0;
  staticParam.grab_h = 0;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  if (subDevice == NULL) {
    LOGE("getDevice failed");
    return staticParam;
  }

  Entity->getEntityDesc(Entity_desc);

  ext_ctrl.id = V4L2_CID_MTK_SENSOR_STATIC_PARAM;
  ext_ctrl.size = sizeof(mtk_sensor_static_param);
  ext_ctrl.ptr = &staticParam;

  queryCtrl.id = ext_ctrl.id;
  status = subDevice->QueryControl(&queryCtrl);
  if (status < 0) {
    LOGE("QueryControl(%d) failed", status);
  }

  entityName = Entity_desc.name;
  entityName = entityName + " :subdevice->TryControl(getSensorStaticInfo)";
  LOGD("==%s==", entityName.c_str());

  status = subDevice->TryControl(&ext_ctrl);
  if (status < 0) {
    LOGE("getSensorStaticInformation(%d) failed", status);
  }

  return staticParam;
}

int32_t MGR_SAL::setFrameInterval(std::shared_ptr<MediaEntity> Entity,
                                  struct v4l2_subdev_format& Format,
                                  uint32_t fps,
                                  bool active) {
  std::shared_ptr<V4L2Subdevice> subdevice;
  struct media_entity_desc Entity_desc;
  struct v4l2_subdev_frame_interval frame_intervals;
  std::vector<v4l2_fract> intervals;
  int status;
  string entityName;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)subdevice);
  if (subdevice == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
  Entity->getEntityDesc(Entity_desc);
  bool found = false;

  entityName = Entity_desc.name;
  entityName = entityName + " :subdevice->enumFrameIntervals";

  intervals = subdevice->enumFrameIntervals(
      Format.format.code, Format.format.width, Format.format.height);
  for (int i = 0; i < intervals.size(); i++) {
    LOGD("[%s] i=%d, frameinterval %d/%d", __FUNCTION__, i,
          intervals[i].numerator, intervals[i].denominator);
    if ((intervals[i].denominator / intervals[i].numerator) == fps) {
      frame_intervals.pad = 0;
      frame_intervals.interval.numerator = intervals[i].numerator;
      frame_intervals.interval.denominator = intervals[i].denominator;
      LOGD("[%s] result i=%d, frameinterval %d/%d", __FUNCTION__, i,
            frame_intervals.interval.numerator,
            frame_intervals.interval.denominator);
      entityName =
          entityName +
          " find result i=" + std::to_string(frame_intervals.pad) +
          ", frameinterval " +
          std::to_string(frame_intervals.interval.numerator) + "/" +
          std::to_string(frame_intervals.interval.denominator);
      found = true;
      break;
    }
  }

  if (!active) {
    v4l2_frame_interval_which(frame_intervals) = V4L2_SUBDEV_FORMAT_TRY;
  }

  entityName =
      entityName +
      ", (before) pad: " + std::to_string(frame_intervals.pad) +
      " fps: " + std::to_string(frame_intervals.interval.numerator) +
      "/" + std::to_string(frame_intervals.interval.denominator);

  if (!found) {
    LOGE("no match fps ==%s==", entityName.c_str());
    return -1;
  }

  status = subdevice->SetFrameInterval(frame_intervals);

  entityName =
      entityName +
      " => (after) pad: " + std::to_string(frame_intervals.pad) +
      " fps: " + std::to_string(frame_intervals.interval.numerator) +
      "/" + std::to_string(frame_intervals.interval.denominator);
  LOGD("==%s==", entityName.c_str());
  LOGD("[%s:%d] fps=%d, which=%d format: code=0x%x, w=%d, h=%d", __FUNCTION__,
       frame_intervals.pad, fps, active, Format.format.code,
       Format.format.width, Format.format.height);

  if (status < 0) {
    LOGE("setFrameInterval(%d) failed", status);
    return status;
  }

  return 0;
}

int32_t MGR_SAL::getFrameIntervals(
    std::shared_ptr<MediaEntity> Entity,
    struct v4l2_subdev_frame_interval& frameInterval) {
  std::shared_ptr<V4L2Subdevice> subdevice;
  struct media_entity_desc Entity_desc;
  int status;
  string entityName;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)subdevice);
  if (subdevice == NULL) {
    LOGE("getDevice failed");
    status = -1;
    return status;
  }
  Entity->getEntityDesc(Entity_desc);

  entityName = Entity_desc.name;
  entityName = entityName + " :subdevice->GetFrameInterval";
  status = subdevice->GetFrameInterval(frameInterval);

  entityName = entityName + " pad " + std::to_string(frameInterval.pad) +
                " frameinterval " +
                std::to_string(frameInterval.interval.numerator) + "/" +
                std::to_string(frameInterval.interval.denominator);

  if (status != 0) {
    LOGE("==%s(%d) failed==", __FUNCTION__, status);
    return status;
  }
  LOGD("==%s==", entityName.c_str());

  return 0;
}

int MGR_SAL::getSensorMbusCode(unsigned int sensorScenario,
                                                      PipeDepolymemt* pipe) {
  int mbusCode = -1;
  std::vector<unsigned int> mbusFormats = querySensorFormat(pipe);

  LOGD("sensorScenario(%d)", sensorScenario);
  for (auto& mbus : mbusFormats) {
    unsigned int sceneChecker = (mbus >> 16) & 0xFF;
    if (sceneChecker == sensorScenario) {
      mbusCode = mbus;
      LOGD("sensorScenario mbus code(0x%x)", mbusCode);
      break;
    }
  }

  return mbusCode;
}

int MGR_SAL::ConfigSensor(PipeDepolymemt* pipe) {
  int status;
  int requestFd = -1;  // immediate mode: -1
  int pipeId = pipe->mPipeId;
  struct v4l2_subdev_format fmt;
  SensorControl control;
  struct mtk_cam_resource camsysResource;

  if (pipeId < 0) {
    LOGE("pipeId is negative:%d", pipeId);
    return -1;
  }

  control.id = V4L2_CID_TEST_PATTERN;
  control.request_fd = -1;
  // Set seninf for testpattern case
  if (mSensorMode == TEST_PATTERN) {
    if (staggerExposureNums > 1)
      control.value = 2ULL;
    else
      control.value = 1ULL;
  } else {  // Set sensor for real sensor case
    control.value = 0;
  }
  status = SubVideoNodeSetControl(this->entityMapper_[pipeId].entitySenIf,
                                    control.id, control.value, requestFd);
  if (status != 0) {
    LOGD("%s : failed to set control %d with value %lu",
      __FUNCTION__, control.id, control.value);
    return -1;
  }
  LOGD("%s : set control %d with value %lu", __FUNCTION__, control.id,
       control.value);

  // link setup
  if (mSensorMode != TEST_PATTERN) {
    LOGD("setup link sensor(%s)->seninf(%s)",
      this->entityMapper_[pipeId].entitySensor->getName(),
      this->entityMapper_[pipeId].entitySenIf->getName());
    status = mtkV4l2Cam_->setupLink(
        mdev_index, this->entityMapper_[pipeId].entitySensor->getName(),
        this->entityMapper_[pipeId].entitySenIf->getName(),
        &entitySet_[COMPLETE_ENTITY_ID]);
    if (status < 0) {
      LOGE("setupLink Error %s->%s",
        this->entityMapper_[pipeId].entitySensor->getName(),
        this->entityMapper_[pipeId].entitySenIf->getName());
      return status;
    }

    LOGD("enable link sensor->seninf");
    status = mtkV4l2Cam_->enableLink(mdev_index,
      this->entityMapper_[pipeId].entitySensor->getName(),
      this->entityMapper_[pipeId].entitySenIf->getName());
    if (status < 0) {
      LOGE("enableLink Error %s->%s",
        this->entityMapper_[pipeId].entitySensor->getName(),
        this->entityMapper_[pipeId].entitySenIf->getName());
      return status;
    }
  }



  // link setup
  if (pipe->rawUsage) {
    LOGD("enable link seninf->hub");
    status = mtkV4l2Cam_->enableLink(mdev_index,
              this->entityMapper_[pipeId].entitySenIf->getName(),
              this->entityMapper_[pipeId].entityStreamHub->getName());
    if (status < 0) {
      LOGE("enableLink Error %s->%s",
        this->entityMapper_[pipeId].entitySenIf->getName(),
        this->entityMapper_[pipeId].entityStreamHub->getName());
      return status;
    }
  }

  if (pipe->svUsage) {
    LOGD("enable link seninf->svhub");
    status = mtkV4l2Cam_->enableLink(mdev_index,
              this->entityMapper_[pipeId].entitySenIf->getName(),
              this->entityMapper_[pipeId].entitySvStreamHub->getName());
    if (status < 0) {
      LOGE("enableLink Error %s->%s",
        this->entityMapper_[pipeId].entitySenIf->getName(),
        this->entityMapper_[pipeId].entitySvStreamHub->getName());
      return status;
    }
  }

  // format negotiation
  fmt.which = V4L2_SUBDEV_FORMAT_ACTIVE;
  fmt.format.width = pipe->sensorInfo.size.w;
  fmt.format.height = pipe->sensorInfo.size.h;
  if (mSensorMode == TEST_PATTERN)
    fmt.format.code = MEDIA_BUS_FMT_SGRBG10_1X10;
  else
    fmt.format.code = getSensorMbusCode(pipe->sensorInfo.sensorScenario, pipe);
  fmt.format.field = V4L2_FIELD_NONE;

  if (mSensorMode != TEST_PATTERN) {
    //  Power on sensor
    control.id = V4L2_CID_MTK_SENSOR_POWER;
    control.value = 1;
    control.request_fd = -1;  // todo: immediate mode, check PipeMgr::setControl
    status = SubVideoNodeSetControl(this->entityMapper_[pipeId].entitySensor,
                                    control.id, control.value,
                                    control.request_fd);
    if (status < 0)
      LOGD("Power on sensor failed:%d", status);
    else
      LOGD("Power on sensor success");

    // sensor
    fmt.pad = 0;
    // set sensor and update the w/h info from mbus_code in fmt
    status = SetSubdevFormat(this->entityMapper_[pipeId].entitySensor, fmt);
    if (status < 0) {
      LOGD("Set sensor format failed:%d", status);
      return status;
    } else {
      LOGD("Get the new w/h value for sensor: w(%d) h(%d)",
            fmt.format.width, fmt.format.height);
      for (struct SALVideoNodeInfo& info : pipe->m_node_infos) {
        if (info.nodeId == NODE_ID_SV_MAIN_STREAM ||
              info.nodeId == NODE_ID_MAIN_STREAM) {  // todo: raw case
          info.width = fmt.format.width;
          info.height = fmt.format.height;
          info.sizeimage = info.width * info.height;
        }
      }
    }
  }

  // set raw_resource_calc
  if (pipe->rawUsage == SINGLE_RAW) {
    const auto[ scenarioId, fps, vblank, hblank, pixelRate,
      custPixelRate, grabWindowWidth, grabWindowHeight ] =
      getSensorStaticInformation(this->entityMapper_[pipeId].entitySensor,
        pipe->sensorInfo.sensorScenario, status);

    struct v4l2_subdev_frame_interval frameInterval {
      .reserved[0] = V4L2_SUBDEV_FORMAT_TRY
    };

    if (pipe->sensorInfo.fps > 0) {
      status = setFrameInterval(this->entityMapper_[pipeId].entitySensor,
                                  fmt, pipe->sensorInfo.fps, true);
      if (status < 0) {
        LOGE("setFrameInterval(%d) failed", status);
        return status;
      }
    }

    status = getFrameIntervals(this->entityMapper_[pipeId].entitySensor,
                                frameInterval);
    if (status < 0) {
      LOGE("getFrameIntervals(%d) failed", status);
      return status;
    }

    // initialize sensor resource configuration
    camsysResource.sensor_res.interval = frameInterval.interval;
    camsysResource.sensor_res.hblank = hblank;
    camsysResource.sensor_res.vblank = vblank;
    camsysResource.sensor_res.pixel_rate = pixelRate;
    camsysResource.sensor_res.cust_pixel_rate = custPixelRate;

    if (staggerExposureNums == 3)  // todo: need expend other ExposureNums
      camsysResource.raw_res.feature = EFeatureId::STAGGER_3_EXPOSURE_LE_ME_SE;
    else if (staggerExposureNums == 2)
      camsysResource.raw_res.feature = EFeatureId::STAGGER_2_EXPOSURE_LE_SE;
    camsysResource.raw_res.strategy = STRAT_DEFAULT;  // todo: hardcore
    camsysResource.raw_res.raw_max = MTK_CAM_RESOURCE_DEFAULT;
    camsysResource.raw_res.raw_min = MTK_CAM_RESOURCE_DEFAULT;
    camsysResource.raw_res.bin = pipe->binSwitch;
    camsysResource.raw_res.path_sel = MTK_CAM_RESOURCE_DEFAULT;
    camsysResource.raw_res.pixel_mode = 0;

    // to avoid modifiy the seninf's source pad format, which is used for
    // format negotiation,
    // create a copy of seninf's source pad format, modify its width and height
    // with sensor scenario's grab window width and height,
    // and then pass it to engine's sink pad format it bound to
    auto formatForResourceCalculation   = fmt.format;
    formatForResourceCalculation.width  = grabWindowWidth;
    formatForResourceCalculation.height = grabWindowHeight;
    camsysResource.sink_fmt = &formatForResourceCalculation;

    LOGD(
      "Before resource query: interval(%d/%d) hblank(%d) vblank(%d) "
      "pixel_rate(%llu) cust_pixel_rate(%llu) "
      "feature(%lld) raw_max(%d) raw_min(%d) "
      "bin(%d) path_sel(%d) pixel_mode(%d)",
      camsysResource.sensor_res.interval.numerator,
      camsysResource.sensor_res.interval.denominator,
      camsysResource.sensor_res.hblank,
      camsysResource.sensor_res.vblank,
      camsysResource.sensor_res.pixel_rate,
      camsysResource.sensor_res.cust_pixel_rate,
      camsysResource.raw_res.feature,
      camsysResource.raw_res.raw_max,
      camsysResource.raw_res.raw_min,
      camsysResource.raw_res.bin,
      camsysResource.raw_res.path_sel,
      camsysResource.raw_res.pixel_mode);

    struct v4l2_ext_control ext_ctrl {
      .id = V4L2_CID_MTK_CAM_RAW_RESOURCE_CALC, .size = sizeof(camsysResource),
      .ptr = &camsysResource
    };
    SubdevSetControl(this->entityMapper_[pipeId].entityStreamHub,
                      &ext_ctrl, -1);

    LOGD(
      "After resource query: interval(%d/%d) hblank(%d) vblank(%d) "
      "pixel_rate(%llu) cust_pixel_rate(%llu) "
      "feature(%lld) raw_max(%d) raw_min(%d) bin(%d) "
      "path_sel(%d) pixel_mode(%d)",
      camsysResource.sensor_res.interval.numerator,
      camsysResource.sensor_res.interval.denominator,
      camsysResource.sensor_res.hblank,
      camsysResource.sensor_res.vblank,
      camsysResource.sensor_res.pixel_rate,
      camsysResource.sensor_res.cust_pixel_rate,
      camsysResource.raw_res.feature,
      camsysResource.raw_res.raw_max,
      camsysResource.raw_res.raw_min,
      camsysResource.raw_res.bin,
      camsysResource.raw_res.path_sel,
      camsysResource.raw_res.pixel_mode);
  }

  // seninf
  fmt.pad = 0;
  status = SetSubdevFormat(this->entityMapper_[pipeId].entitySenIf, fmt);
  if (status != 0) {
    return -1;
  }

  fmt.pad = 1;
  status = SetSubdevFormat(this->entityMapper_[pipeId].entitySenIf, fmt);
  if (status != 0) {
    return -1;
  }

  // set stream hub format with seninf
  if (pipe->rawUsage == SINGLE_RAW) {
    fmt.pad = 0;
    status = SetSubdevFormat(this->entityMapper_[pipeId].entityStreamHub, fmt);
    if (status < 0)
      return status;
  } else if (pipe->svUsage == SINGLE_CAMSV) {
    fmt.pad = 0;
    status = SetSubdevFormat(this->entityMapper_[pipeId].entitySvStreamHub,
                              fmt);
    if (status < 0)
      return status;
  }

  return 0;
}

int MGR_SAL::ConfigRes(PipeDepolymemt* pipe) {
  int pipeId = pipe->mPipeId;

  if (pipeId < 0) {
    LOGE("pipeId is negative:%d", pipeId);
    return -1;
  }

  // setting raising clk first priority for resource control
  SubVideoNodeSetControl(this->entityMapper_[pipeId].entityStreamHub,
                         V4L2_CID_MTK_CAM_RESOURCE_PLAN_POLICY, STRAT_DEFAULT,
                         -1);  // RPQ
  SubVideoNodeSetControl(this->entityMapper_[pipeId].entityStreamHub,
                         V4L2_CID_MTK_CAM_BIN_LIMIT, pipe->binSwitch, -1);
  SubVideoNodeSetControl(this->entityMapper_[pipeId].entityStreamHub,
                         V4L2_CID_MTK_CAM_USED_ENGINE_LIMIT, pipe->rawUsage,
                         -1);
  SubVideoNodeSetControl(this->entityMapper_[pipeId].entityStreamHub,
                         V4L2_CID_MTK_CAM_FRZ_LIMIT, pipe->frzRatio, -1);
  if (staggerExposureNums == 2)
    SubVideoNodeSetControl(this->entityMapper_[pipeId].entityStreamHub,
                           V4L2_CID_MTK_CAM_FEATURE, 1,
                           -1);  // exposure 2 LE -> SE
  else if (staggerExposureNums == 3)
    SubVideoNodeSetControl(this->entityMapper_[pipeId].entityStreamHub,
                           V4L2_CID_MTK_CAM_FEATURE, 3,
                           -1);  // exposure 2 LE -> SE
  else if (subsample_ratio == 2)
    SubVideoNodeSetControl(this->entityMapper_[pipeId].entityStreamHub,
                           V4L2_CID_MTK_CAM_FEATURE, 1 << 4,
                           -1);  // 60fps
  else if (subsample_ratio == 4)
    SubVideoNodeSetControl(this->entityMapper_[pipeId].entityStreamHub,
                           V4L2_CID_MTK_CAM_FEATURE, 2 << 4,
                           -1);  // 120fps
  else if (subsample_ratio == 8)
    SubVideoNodeSetControl(this->entityMapper_[pipeId].entityStreamHub,
                           V4L2_CID_MTK_CAM_FEATURE, 3 << 4,
                           -1);  // 240fps
  else
    SubVideoNodeSetControl(this->entityMapper_[pipeId].entityStreamHub,
                           V4L2_CID_MTK_CAM_FEATURE, 0,
                           -1);  // 240fps

  return 0;
}

int MGR_SAL::ConfigPipe(PipeDepolymemt* pipe,
                    std::vector<struct SALVideoNodeInfo> streamInfos) {
  int infoNum;
  int pipeId = pipe->mPipeId;
  int status = 0;
  string entityName;

  if (pipeId < 0) {
    LOGE("pipeId is negative:%d", pipeId);
    return -1;
  }

  // load video nodes info
  switch (pipeId) {
    case PIPE1:
      if (mSensorMode == TEST_PATTERN)
        infoNum = sizeof(gSALMainNodeInfos) /
                  sizeof(struct SALVideoNodeInfo);
#if 0  // todo: subsample
      else if (subsample_ratio == 4)
        infoNum =
            sizeof(gSALMainNodewith120fpsSensorInfos) /
            sizeof(struct SALVideoNodeInfo);
      else if (subsample_ratio == 8)
        infoNum =
            sizeof(gSALMainNodewith240fpsSensorInfos) /
            sizeof(struct SALVideoNodeInfo);
#endif
      else if (staggerExposureNums == 3)
        infoNum =
            sizeof(gSALMainNodewith3ExpSensorInfos) /
            sizeof(struct SALVideoNodeInfo);
      else
        infoNum = streamInfos.size();

      pipe->m_node_infos = streamInfos;
      break;
    default:
      infoNum = streamInfos.size();
      pipe->m_node_infos = streamInfos;
      break;
  }

  // set and link video nodes entity
  for (struct SALVideoNodeInfo& info : pipe->m_node_infos) {
    switch (info.nodeId) {
      case NODE_ID_MAIN_STREAM:
        info.entity = this->entityMapper_[pipeId].entityMainStream;
        entityName =
            entitySet_[pipeId]
                .imgo_sink_name;  // check if pipeId = 1, it should get
                                  // entityName sec_imgo_sink_name !!!!!
        break;
      case NODE_ID_YUVO_1:
        info.entity = this->entityMapper_[pipeId].entityYuv1Stream;
        entityName = entitySet_[pipeId].yuvo1_sink_name;
        break;
      case NODE_ID_YUVO_2:
        info.entity = this->entityMapper_[pipeId].entityYuv2Stream;
        entityName = entitySet_[pipeId].yuvo2_sink_name;
        break;
      case NODE_ID_YUVO_3:
        info.entity = this->entityMapper_[pipeId].entityYuv3Stream;
        entityName = entitySet_[pipeId].yuvo3_sink_name;
        break;
      case NODE_ID_YUVO_4:
        info.entity = this->entityMapper_[pipeId].entityYuv4Stream;
        entityName = entitySet_[pipeId].yuvo4_sink_name;
        break;
      case NODE_ID_YUVO_5:
        info.entity = this->entityMapper_[pipeId].entityYuv5Stream;
        entityName = entitySet_[pipeId].yuvo5_sink_name;
        break;
      case NODE_ID_RZH1N2TO_1:
        info.entity = this->entityMapper_[pipeId].entityCrz1Stream;
        entityName = entitySet_[pipeId].rzh1n2to1_sink_name;
        break;
      case NODE_ID_META_STATS_CFG:
        info.entity = this->entityMapper_[pipeId].entityMetain;
        entityName = entitySet_[pipeId].tuning_source_name;
        break;
      case NODE_ID_META_STATS_0:
        info.entity = this->entityMapper_[pipeId].entityMetaout0;
        entityName = entitySet_[pipeId].tuning_sink1_name;
        break;
      case NODE_ID_META_STATS_1:
        info.entity = this->entityMapper_[pipeId].entityMetaout1;
        entityName = entitySet_[pipeId].tuning_sink2_name;
        break;
      case NODE_ID_META_STATS_2:
        info.entity = this->entityMapper_[pipeId].entityMetaout2;
        entityName = entitySet_[pipeId].tuning_sink3_name;
        break;
      case NODE_ID_SV_MAIN_STREAM:
        info.entity = this->entityMapper_[pipeId].entitySvMainStream;
        entityName = entitySet_[pipeId].svhub_sink_name;
        break;
      default:
        break;
    }
    LOGD("nodeId:%d, w:%d h:%d size:%d entityName:%s\n", info.nodeId,
         info.width, info.height, info.sizeimage, entityName.c_str());

#if 0  // todo: remove due to immutable link
    // only setupLink entities in config, ex gSALMainNodeInfos
    if (info.nodeId == NODE_ID_META_STATS_CFG) {  // for V4L2_TYPE_IS_OUTPUT
                                                  // type, include meta_in/raw_i
      status = mtkV4l2Cam_->setupLink(mdev_index, entityName.c_str(),
                                      entitySet_[pipeId].hub_name.c_str(),
                                      &entitySet_[pipeId]);
      if (status < 0) {
        LOGE("setupLink Error %s->%s", entityName.c_str(),
          entitySet_[pipeId].hub_name.c_str());
        return status;
      }
    } else if (info.nodeId == NODE_ID_SV_MAIN_STREAM) {
      status = mtkV4l2Cam_->setupLink(mdev_index,
                                      entitySet_[pipeId].svhub_name.c_str(),
                                      entityName.c_str(), &entitySet_[pipeId]);
      if (status < 0) {
        LOGE("setupLink Error %s->%s", entitySet_[pipeId].hub_name.c_str(),
          entityName.c_str());
        return status;
      }
    } else {
      status = mtkV4l2Cam_->setupLink(mdev_index,
                                      entitySet_[pipeId].hub_name.c_str(),
      if (status < 0) {
          LOGE("setupLink Error %s->%s", entitySet_[pipeId].hub_name.c_str(),
            entityName.c_str());
          return status;
      }
    }
#endif
  }
  return 0;
}

int MGR_SAL::SetupLinks(bool store_only) {
  int status;
  status = mtkV4l2Cam_->setupLinks(mdev_index, store_only);
  if (status < 0) {
    LOGE("setupLinks Error");
    return status;
  }

  return status;
}

#if 1
int MGR_SAL::EnableLink(const char* src_name, const char* sink_name) {
  int status = 0;

  status = mtkV4l2Cam_->enableLink(mdev_index, src_name, sink_name);
  if (status < 0) {
    LOGE("enableLink Error %s->%s", src_name, sink_name);
    return status;
  }

  return status;
}
#endif

int MGR_SAL::DisableLink(const char* src_name, const char* sink_name) {
  int status;
  status = mtkV4l2Cam_->disableLink(mdev_index, src_name, sink_name);
  if (status < 0) {
    LOGE("disableLink Error");
    return status;
  }

  return status;
}

int MGR_SAL::CloseMediadev() {
  int status;
  status = mtkV4l2Cam_->resetAllLinks(mdev_index);
  if (status < 0)
    LOGE("resetAllLinks Error");

  status = mtkV4l2Cam_->closeMediaDevice(mdev_index);
  if (status < 0)
    LOGE("closeMediaDevice Error");

  return status;
}

int MGR_SAL::ResetMediadev() {
  int status;
  status = mtkV4l2Cam_->resetAllLinks(mdev_index);
  if (status < 0)
    LOGE("resetAllLinks Error");

  return status;
}

int MGR_SAL::InitIon() {
  int ret = 0;
  mBufAllocator = NULL;
  if (!BufferAllocator::CheckIonSupport()) {
      mBufAllocator = CreateDmabufHeapBufferAllocator();
      return true;
  }
  return ret;
}

void MGR_SAL::UnInitIon() {
  if (mBufAllocator)
      FreeDmabufHeapBufferAllocator(mBufAllocator);
}

int MGR_SAL::allocVirtBuf(AMEM_BUF_INFO* pInfo) {
  pInfo->memID = DmabufHeapAlloc(mBufAllocator, "mtk_mm-uncached",
                                  pInfo->size, 0, 0);
  if (pInfo->memID > 0) {
      buffer_va = (unsigned char *)mmap(0, pInfo->size,
                    PROT_READ | PROT_WRITE, MAP_SHARED, pInfo->memID, 0);
      if (buffer_va == MAP_FAILED) {
          LOGE("mmap fail");
          return -1;
      }
      pInfo->virtAddr = (unsigned int *)buffer_va;
  }
  return 0;
}

int MGR_SAL::freeVirtBuf(AMEM_BUF_INFO* pInfo) {
  if (pInfo == NULL) {
    LOGE("AMEM_BUF_INFO is NULL");
    return -1;
  }

  if (munmap(reinterpret_cast<void*>(pInfo->virtAddr), pInfo->size) < 0) {
      LOGE("munmap fail");
      return -1;
  }
  close(pInfo->memID);
  return 0;
}

int MGR_SAL::mapPhyAddr(AMEM_BUF_INFO* pInfo) {
  return 0;
}

int MGR_SAL::unmapPhyAddr(AMEM_BUF_INFO* pInfo) {
    UNUSED(pInfo);
    return 0;
}

int MGR_SAL::destroyMemBuf(unsigned int bufCnt, AMEM_BUF_INFO *bufInfo) {
    if (bufInfo == NULL) {
      LOGE("bufInfo is NULL");
      return SAL_RETURN_API_FAIL;
    }
    LOGD("bufCnt(%d)", bufCnt);

    int err = SAL_RETURN_NO_ERROR;

    if (bufCnt > 1) {  // more than one
        for (unsigned int i = 0; i < bufCnt; ++i) {
            if (0 == bufInfo[i].virtAddr) {
                LOGD("Buffer doesn't exist, i(%d)", i);
                continue;
            }

            if (unmapPhyAddr(&bufInfo[i]) < 0) {
                LOGE("unmapPhyAddr() error, i(%d)", i);
                err = SAL_RETURN_API_FAIL;
            }

            if (freeVirtBuf(&bufInfo[i]) < 0) {
                LOGE("freeVirtBuf() error, i(%d)", i);
                err = SAL_RETURN_API_FAIL;
            }
        }
    } else {
        if (0 == bufInfo->virtAddr) {
            LOGD("Buffer doesn't exist");
            return SAL_RETURN_API_FAIL;
        }

        if (unmapPhyAddr(bufInfo) < 0) {
            LOGE("unmapPhyAddr() error");
            err = SAL_RETURN_API_FAIL;
        }

        if (freeVirtBuf(bufInfo) < 0) {
            LOGE("freeVirtBuf() error");
            err = SAL_RETURN_API_FAIL;
        }
    }

    LOGD("-");
    return err;
}

int MGR_SAL::createMemBuf(unsigned int &memSize,
        unsigned int bufCnt, AMEM_BUF_INFO *bufInfo) {
    LOGD("bufCnt(%d)", bufCnt);

    int err = SAL_RETURN_NO_ERROR;
    unsigned int alingSize = (memSize + L1_CACHE_BYTES - 1) &
                                ~(L1_CACHE_BYTES - 1);

    LOGD("memSize(%u),alingSize(%u)", memSize, alingSize);

    memSize = alingSize;

    if (bufCnt > 1) {  // more than one
        for (unsigned int i = 0; i < bufCnt; ++i) {
            bufInfo[i].size = alingSize;

            if (allocVirtBuf(&bufInfo[i]) < 0) {
                LOGE("allocVirtBuf() error, i(%d)", i);
                err = SAL_RETURN_API_FAIL;
            }

            if (mapPhyAddr(&bufInfo[i]) < 0) {
                LOGE("mapPhyAddr() error, i(%d)", i);
                err = SAL_RETURN_API_FAIL;
            }
        }
    } else {
        bufInfo->size = alingSize;

        if (allocVirtBuf(bufInfo) < 0) {
            LOGE("allocVirtBuf() error");
            err = SAL_RETURN_API_FAIL;
        }

        if (mapPhyAddr(bufInfo) < 0) {
            LOGE("mapPhyAddr() error");
            err = SAL_RETURN_API_FAIL;
        }
    }

    LOGD("-");
    return err;
}

int MGR_SAL::AllocateStreamBuffers(PipeDepolymemt* pipe) {
  int ret = 0;
  int i;
  int handle_fd = -1;

  for (struct SALVideoNodeInfo& info : pipe->m_node_infos) {
    info.mPrvIMemInfo = new AMEM_BUF_INFO[m_num_buffers];
    /* note: info.sizeimage is queried by video-node setformat*/
    createMemBuf(info.sizeimage, m_num_buffers, info.mPrvIMemInfo);

    for (i = 0; i < m_num_buffers; i++) {
      info.dma_fd.push_back(info.mPrvIMemInfo[i].memID);
      info.mapped.push_back(
        reinterpret_cast<void*>(info.mPrvIMemInfo[i].virtAddr));
      LOGD("ion_alloc_fd: nodeId:%d handle_fd:%d va:0x%p size:%d\n",
           info.nodeId, info.mPrvIMemInfo[i].memID,
           info.mPrvIMemInfo[i].virtAddr, info.sizeimage);
    }
  }
  return 0;
}

int MGR_SAL::FreeStreamBuffers(PipeDepolymemt* pipe) {
  for (struct SALVideoNodeInfo& info : pipe->m_node_infos) {
    destroyMemBuf(m_num_buffers, info.mPrvIMemInfo);
    delete [] info.mPrvIMemInfo;
  }
  return 0;
}

int MGR_SAL::Int() {
  int status = 0;
  const char* name;
  vector<std::shared_ptr<MediaEntity>> seninf_entity;

  /*
  m_enflags = META_IN_EN | META_OUT_0_EN | META_OUT_1_EN | META_OUT_2_EN |
              YUVO1_EN | YUVO2_EN | YUVO3_EN | YUVO4_EN | YUVO5_EN |
              RZH1N2TO1_EN;
  */

  m_enflags =
      (META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |
       META_OUT_2_EN |                                         // META IN/OUT
       YUVO1_EN | YUVO2_EN | YUVO3_EN | YUVO4_EN | YUVO5_EN |  // YUV OUT
       DRZS4NO1_EN | DRZS4NO2_EN | DRZS4NO3_EN |               // DRZ OUT
       RZH1N2TO1_EN | RZH1N2TO2_EN | RZH1N2TO3_EN |            // RZ  OUT
       RAWI2_EN |                                              // RAW IN
       SVIMGO1_EN | SVIMGO2_EN | EXTMETA_0_EN | EXTMETA_1_EN | EXTMETA_2_EN);

  if (!mtkV4l2Cam_) {
    LOGD("%s\n", __FUNCTION__);

    status = Lunch_ccd();
    if (status < 0) {
      LOGE("CCD launch fail");
      return status;
    }

    mtkV4l2Cam_ = new MtkCameraV4L2API();

    for (int i = 0; i < STREAM_NUM; i++) {
      this->entityMapper_[i] = {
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
      if (m_mediaEntity[i]->getName() == NULL) {
        LOGE("mediaEntity name is NULL");
        return -1;
      } else {
        name = m_mediaEntity[i]->getName();
      }
      unsigned int sensorId = MAIN_CAM;
      unsigned int sensorId_2 = MAIN3_CAM;  // use raw-0/sv-0 for sub2,main3_cam
      unsigned int sensorId_3 = SUB2_CAM;

      // stream 1
      LOGD("stream 1");
      if (std::strcmp(name, entitySet_[STREAM_NUM].sensor_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sensor_name.c_str());
        this->entityMapper_[sensorId].entitySensor = m_mediaEntity[i];
      } else if (std::strcmp(
                     name, entitySet_[STREAM_NUM].tuning_source_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].tuning_source_name.c_str());
        this->entityMapper_[sensorId].entityMetain = m_mediaEntity[i];
        this->entityMapper_[sensorId_2].entityMetain = m_mediaEntity[i];
        this->entityMapper_[sensorId_3].entityMetain = m_mediaEntity[i];
      } else if (std::strcmp(
                     name, entitySet_[STREAM_NUM].tuning_sink1_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].tuning_sink1_name.c_str());
        this->entityMapper_[sensorId].entityMetaout0 = m_mediaEntity[i];
        this->entityMapper_[sensorId_2].entityMetaout0 = m_mediaEntity[i];
        this->entityMapper_[sensorId_3].entityMetaout0 = m_mediaEntity[i];
      } else if (std::strcmp(
                     name, entitySet_[STREAM_NUM].tuning_sink2_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].tuning_sink2_name.c_str());
        this->entityMapper_[sensorId].entityMetaout1 = m_mediaEntity[i];
        this->entityMapper_[sensorId_2].entityMetaout1 = m_mediaEntity[i];
        this->entityMapper_[sensorId_3].entityMetaout1 = m_mediaEntity[i];
      } else if (std::strcmp(
                     name, entitySet_[STREAM_NUM].tuning_sink3_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].tuning_sink3_name.c_str());
        this->entityMapper_[sensorId].entityMetaout2 = m_mediaEntity[i];
        this->entityMapper_[sensorId_2].entityMetaout2 = m_mediaEntity[i];
        this->entityMapper_[sensorId_3].entityMetaout2 = m_mediaEntity[i];
      } else if (std::strcmp(name,
                             entitySet_[STREAM_NUM].imgo_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].imgo_sink_name.c_str());
        this->entityMapper_[sensorId].entityMainStream = m_mediaEntity[i];
        this->entityMapper_[sensorId_2].entityMainStream = m_mediaEntity[i];
        this->entityMapper_[sensorId_3].entityMainStream = m_mediaEntity[i];
      } else if (std::strcmp(name,
                             entitySet_[STREAM_NUM].yuvo1_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].yuvo1_sink_name.c_str());
        this->entityMapper_[sensorId].entityYuv1Stream = m_mediaEntity[i];
        this->entityMapper_[sensorId_2].entityYuv1Stream = m_mediaEntity[i];
        this->entityMapper_[sensorId_3].entityYuv1Stream = m_mediaEntity[i];
      } else if (std::strcmp(name,
                             entitySet_[STREAM_NUM].yuvo2_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].yuvo2_sink_name.c_str());
        this->entityMapper_[sensorId].entityYuv2Stream = m_mediaEntity[i];
        this->entityMapper_[sensorId_2].entityYuv2Stream = m_mediaEntity[i];
        this->entityMapper_[sensorId_3].entityYuv2Stream = m_mediaEntity[i];
      } else if (std::strcmp(name,
                             entitySet_[STREAM_NUM].yuvo3_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].yuvo3_sink_name.c_str());
        this->entityMapper_[sensorId].entityYuv3Stream = m_mediaEntity[i];
        this->entityMapper_[sensorId_2].entityYuv3Stream = m_mediaEntity[i];
        this->entityMapper_[sensorId_3].entityYuv3Stream = m_mediaEntity[i];
      } else if (std::strcmp(name,
                             entitySet_[STREAM_NUM].yuvo4_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].yuvo4_sink_name.c_str());
        this->entityMapper_[sensorId].entityYuv4Stream = m_mediaEntity[i];
        this->entityMapper_[sensorId_2].entityYuv4Stream = m_mediaEntity[i];
        this->entityMapper_[sensorId_3].entityYuv4Stream = m_mediaEntity[i];
      } else if (std::strcmp(name,
                             entitySet_[STREAM_NUM].yuvo5_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].yuvo5_sink_name.c_str());
        this->entityMapper_[sensorId].entityYuv5Stream = m_mediaEntity[i];
        this->entityMapper_[sensorId_2].entityYuv5Stream = m_mediaEntity[i];
        this->entityMapper_[sensorId_3].entityYuv5Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].rzh1n2to1_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].rzh1n2to1_sink_name.c_str());
        this->entityMapper_[sensorId].entityCrz1Stream = m_mediaEntity[i];
        this->entityMapper_[sensorId_2].entityCrz1Stream = m_mediaEntity[i];
        this->entityMapper_[sensorId_3].entityCrz1Stream = m_mediaEntity[i];
      } else if (std::strcmp(name,
                      entitySet_[STREAM_NUM].svhub_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s", entitySet_[STREAM_NUM]
                                        .svhub_name.c_str());
        this->entityMapper_[sensorId].entitySvStreamHub = m_mediaEntity[i];
      } else if (std::strcmp(name,
                      entitySet_[STREAM_NUM].svhub_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s", entitySet_[STREAM_NUM]
                                        .svhub_sink_name.c_str());
        this->entityMapper_[sensorId].entitySvMainStream = m_mediaEntity[i];
      } else if (std::strcmp(name, entitySet_[STREAM_NUM].hub_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s", entitySet_[STREAM_NUM].hub_name.c_str());
        this->entityMapper_[sensorId].entityStreamHub = m_mediaEntity[i];
        this->entityMapper_[sensorId_2].entityStreamHub = m_mediaEntity[i];
        this->entityMapper_[sensorId_3].entityStreamHub = m_mediaEntity[i];
      }

      // stream 2
      sensorId = SUB_CAM;
      LOGD("stream 2");
      if (std::strcmp(name, entitySet_[STREAM_NUM].sec_sensor_name.c_str()) ==
          0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_sensor_name.c_str());
        this->entityMapper_[sensorId].entitySensor = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_tuning_source_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_tuning_source_name.c_str());
        this->entityMapper_[sensorId].entityMetain = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_tuning_sink1_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_tuning_sink1_name.c_str());
        this->entityMapper_[sensorId].entityMetaout0 = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_tuning_sink2_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_tuning_sink2_name.c_str());
        this->entityMapper_[sensorId].entityMetaout1 = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_tuning_sink3_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_tuning_sink3_name.c_str());
        this->entityMapper_[sensorId].entityMetaout2 = m_mediaEntity[i];
      } else if (std::strcmp(
                     name, entitySet_[STREAM_NUM].sec_imgo_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_imgo_sink_name.c_str());
        this->entityMapper_[sensorId].entityMainStream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_yuvo1_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_yuvo1_sink_name.c_str());
        this->entityMapper_[sensorId].entityYuv1Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_yuvo2_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_yuvo2_sink_name.c_str());
        this->entityMapper_[sensorId].entityYuv2Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_yuvo3_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_yuvo3_sink_name.c_str());
        this->entityMapper_[sensorId].entityYuv3Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_yuvo4_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_yuvo4_sink_name.c_str());
        this->entityMapper_[sensorId].entityYuv4Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_yuvo5_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_yuvo5_sink_name.c_str());
        this->entityMapper_[sensorId].entityYuv5Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].sec_rzh1n2to1_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_rzh1n2to1_sink_name.c_str());
        this->entityMapper_[sensorId].entityCrz1Stream = m_mediaEntity[i];
      } else if (std::strcmp(name,
                      entitySet_[STREAM_NUM].sec_svhub_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s", entitySet_[STREAM_NUM]
                                      .sec_svhub_name.c_str());
        this->entityMapper_[sensorId].entitySvStreamHub = m_mediaEntity[i];
      } else if (std::strcmp(name,
                    entitySet_[STREAM_NUM].sec_svhub_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s", entitySet_[STREAM_NUM]
                                      .sec_svhub_sink_name.c_str());
        this->entityMapper_[sensorId].entitySvMainStream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name, entitySet_[STREAM_NUM].sec_hub_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].sec_hub_name.c_str());
        this->entityMapper_[sensorId].entityStreamHub = m_mediaEntity[i];
      }

      // stream 3
      sensorId = MAIN2_CAM;
      LOGD("stream 3");
      if (std::strcmp(name, entitySet_[STREAM_NUM].thd_sensor_name.c_str()) ==
          0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].thd_sensor_name.c_str());
        this->entityMapper_[sensorId].entitySensor = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].thd_tuning_source_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].thd_tuning_source_name.c_str());
        this->entityMapper_[sensorId].entityMetain = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].thd_tuning_sink1_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].thd_tuning_sink1_name.c_str());
        this->entityMapper_[sensorId].entityMetaout0 = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].thd_tuning_sink2_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].thd_tuning_sink2_name.c_str());
        this->entityMapper_[sensorId].entityMetaout1 = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].thd_tuning_sink3_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].thd_tuning_sink3_name.c_str());
        this->entityMapper_[sensorId].entityMetaout2 = m_mediaEntity[i];
      } else if (std::strcmp(
                     name, entitySet_[STREAM_NUM].thd_imgo_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].thd_imgo_sink_name.c_str());
        this->entityMapper_[sensorId].entityMainStream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].thd_yuvo1_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].thd_yuvo1_sink_name.c_str());
        this->entityMapper_[sensorId].entityYuv1Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].thd_yuvo2_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].thd_yuvo2_sink_name.c_str());
        this->entityMapper_[sensorId].entityYuv2Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].thd_yuvo3_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].thd_yuvo3_sink_name.c_str());
        this->entityMapper_[sensorId].entityYuv3Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].thd_yuvo4_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].thd_yuvo4_sink_name.c_str());
        this->entityMapper_[sensorId].entityYuv4Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].thd_yuvo5_sink_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].thd_yuvo5_sink_name.c_str());
        this->entityMapper_[sensorId].entityYuv5Stream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name,
                     entitySet_[STREAM_NUM].thd_rzh1n2to1_sink_name.c_str()) ==
                 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].thd_rzh1n2to1_sink_name.c_str());
        this->entityMapper_[sensorId].entityCrz1Stream = m_mediaEntity[i];
      } else if (std::strcmp(name,
                      entitySet_[STREAM_NUM].thd_svhub_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s", entitySet_[STREAM_NUM]
                                        .thd_svhub_name.c_str());
        this->entityMapper_[sensorId].entitySvStreamHub = m_mediaEntity[i];
      } else if (std::strcmp(name,
                      entitySet_[STREAM_NUM].thd_svhub_sink_name.c_str()) ==
                  0) {
        LOGD("@mediaEntity name %s", entitySet_[STREAM_NUM]
                                      .thd_svhub_sink_name.c_str());
        this->entityMapper_[sensorId].entitySvMainStream = m_mediaEntity[i];
      } else if (std::strcmp(
                     name, entitySet_[STREAM_NUM].thd_hub_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].thd_hub_name.c_str());
        this->entityMapper_[sensorId].entityStreamHub = m_mediaEntity[i];
      }

      // stream 4
      sensorId = SUB2_CAM;
      LOGD("stream 4");
      if (std::strcmp(name, entitySet_[STREAM_NUM]
                              .fourth_sensor_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].fourth_sensor_name.c_str());
        this->entityMapper_[sensorId].entitySensor = m_mediaEntity[i];
      } else if (std::strcmp(name,
                      entitySet_[STREAM_NUM].fourth_svhub_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s", entitySet_[STREAM_NUM]
                                      .fourth_svhub_name.c_str());
        this->entityMapper_[sensorId].entitySvStreamHub = m_mediaEntity[i];
      } else if (std::strcmp(name,
                      entitySet_[STREAM_NUM].fourth_svhub_sink_name.c_str()) ==
                  0) {
        LOGD("@mediaEntity name %s", entitySet_[STREAM_NUM]
                                      .fourth_svhub_sink_name.c_str());
        this->entityMapper_[sensorId].entitySvMainStream = m_mediaEntity[i];
      }

      // stream 5
      sensorId = MAIN3_CAM;
      LOGD("stream 5");
      if (std::strcmp(name, entitySet_[STREAM_NUM].fifth_sensor_name.c_str()) ==
          0) {
        LOGD("@mediaEntity name %s",
             entitySet_[STREAM_NUM].fifth_sensor_name.c_str());
        this->entityMapper_[sensorId].entitySensor = m_mediaEntity[i];
      } else if (std::strcmp(name,
                      entitySet_[STREAM_NUM].fifth_svhub_name.c_str()) == 0) {
        LOGD("@mediaEntity name %s", entitySet_[STREAM_NUM]
                                      .fifth_svhub_name.c_str());
        this->entityMapper_[sensorId].entitySvStreamHub = m_mediaEntity[i];
      } else if (std::strcmp(name,
                      entitySet_[STREAM_NUM].fifth_svhub_sink_name.c_str()) ==
                0) {
        LOGD("@mediaEntity name %s", entitySet_[STREAM_NUM]
                                      .fifth_svhub_sink_name.c_str());
        this->entityMapper_[sensorId].entitySvMainStream = m_mediaEntity[i];
      }

      // seninf
      if (strstr(name, "seninf")) {
        seninf_entity.push_back(m_mediaEntity[i]);
        LOGD("@mediaEntity name %s", name);
      }
    }

    /* Reassign seninf entity to entityMapper */
    for (int i = 0; i < STREAM_NUM; i++) {
      std::vector<media_link_desc> sensorlinks;

      if (this->entityMapper_[i].entitySensor == NULL)
        continue;
      this->entityMapper_[i].entitySensor->getLinkDesc(sensorlinks);
      for (int j = 0; j < seninf_entity.size(); j++) {
        if (sensorlinks[0].sink.entity == seninf_entity[j]->getEntityid()) {
          this->entityMapper_[i].entitySenIf = seninf_entity[j];
          LOGD("@mediaEntity name %s (from sensor %s)",
            seninf_entity[j]->getName(),
            this->entityMapper_[i].entitySensor->getName());
          break;
        }
      }
    }
  }
  return 0;
}

int MGR_SAL::Deint() {
  sensorModeStorage_.clear();
  delete mtkV4l2Cam_;
  mtkV4l2Cam_ = NULL;

  return 0;
}
