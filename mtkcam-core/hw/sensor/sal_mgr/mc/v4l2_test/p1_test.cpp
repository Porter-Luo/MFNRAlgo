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

#include "v4l2_test/p1_test.h"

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

#include "MtkMediaCtrlDef.h"
#include "ion/ion.h"
#include "linux/ion.h"
#include "linux/mtk_ion.h"
#include "v4l2_test/meta_default.h"
#include "v4l2_test/ut_utils.h"
typedef int ion_user_handle_t;

class P1Test : public testing::Test {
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
  return p1WinSize{TESTMODELSIZE_W, TESTMODELSIZE_H};
}

inline int hasTuning(int flag) {
  return (flag & META_IN_EN) && (flag & META_OUT_0_EN) &&
         (flag & META_OUT_1_EN) && (flag & META_OUT_2_EN);
}

void TEST_P1::MetaInConfig(int tg_w, int tg_h) {
  int i;
  unsigned int out_idx = 0;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      out_idx = 0;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      out_idx = 1;
      break;
    default:
      break;
  }

  for (i = 0; i < m_num_buffers; i++) {
    if (metain_mapped[out_idx][i])
      loadMetaConfig((struct mtk_cam_uapi_meta_raw_stats_cfg*)(intptr_t)
                         metain_mapped[out_idx][i],
                     tg_w, tg_h);
  }
}

void TEST_P1::loadMetaConfig(mtk_cam_uapi_meta_raw_stats_cfg* meta_config,
                             int tg_w,
                             int tg_h) {
  memset(meta_config, 0, sizeof(*meta_config));
#ifdef LOAD_INPUT_META_FILE
  readInputMeta(meta_config);

  int dgnEn = meta_config->dgn_enable;
  int dgnGain = meta_config->dgn_param.gain;

  int wbEn = meta_config->wb_enable;
  int wbGain = meta_config->wb_param.gain_g;

  int obc_r1_en = meta_config->prot.resolved.obc_r1_enable;
  int obcOffset =
      meta_config->prot.resolved.obc_r1.OBC_OFFSET_GB.Bits.OBC_OFST_GB;

  int dm_r1_en = meta_config->prot.resolved.dm_enable;

  LOGD("UT: DGN en %d, gain %d\n", dgnEn, dgnGain);
  LOGD("UT: WB  en %d, gain %d\n", wbEn, wbGain);
  LOGD("UT: OBC en %d, OBC offset %d\n", obc_r1_en, obcOffset);
  LOGD("UT: DM en %d\n", dm_r1_en);
  LOGD(
      "UT: All top en aa %d af %d dgn %d flk %d tsf %d wb %d bpc %d/%d/%d frz "
      "%d obc %d/%d/%d fus %d \n",
      meta_config->ae_awb_enable, meta_config->af_enable,
      meta_config->dgn_enable, meta_config->flk_enable, meta_config->tsf_enable,
      meta_config->wb_enable, meta_config->prot.resolved.bpc_r1_enable,
      meta_config->prot.resolved.bpc_r2_enable,
      meta_config->prot.resolved.bpc_r3_enable,
      meta_config->prot.resolved.frz_enable,
      meta_config->prot.resolved.obc_r1_enable,
      meta_config->prot.resolved.obc_r2_enable,
      meta_config->prot.resolved.obc_r3_enable,
      meta_config->prot.resolved.fus_enable);

  LOGD(
      "UT: All top en zfus %d lsc %d hlr %d ltm %d ltms %d lces %d rrz %d slk "
      "%d dm %d flc %d ccm %d/%d/%d ggm %d/%d/%d g2c %d/%d/%d \n",
      meta_config->prot.resolved.zfus_enable,
      meta_config->prot.resolved.lsc_enable,
      meta_config->prot.resolved.hlr_enable,
      meta_config->prot.resolved.ltm_enable,
      meta_config->prot.resolved.ltms_enable,
      meta_config->prot.resolved.lces_enable,
      meta_config->prot.resolved.rrz_enable,
      meta_config->prot.resolved.slk_enable,
      meta_config->prot.resolved.dm_enable,
      meta_config->prot.resolved.flc_enable,
      meta_config->prot.resolved.ccm_r1_enable,
      meta_config->prot.resolved.ccm_r2_enable,
      meta_config->prot.resolved.ccm_r3_enable,
      meta_config->prot.resolved.ggm_r1_enable,
      meta_config->prot.resolved.ggm_r2_enable,
      meta_config->prot.resolved.ggm_r3_enable,
      meta_config->prot.resolved.g2c_r1_enable,
      meta_config->prot.resolved.g2c_r2_enable,
      meta_config->prot.resolved.g2c_r3_enable);

  LOGD("UT: awb_param.windownum_x/y %d/%d\n",
       meta_config->awb_param.windownum_x, meta_config->awb_param.windownum_y);
  LOGD("UT: ae_param.width/height %d/%d\n",
       meta_config->ae_param.stats_src.width,
       meta_config->ae_param.stats_src.height);
  LOGD("UT: OBC_CTL %x OBC_DBS %x\n",
       meta_config->prot.resolved.obc_r1.OBC_CTL.Raw,
       meta_config->prot.resolved.obc_r1.OBC_DBS.Raw);
  LOGD("UT: FUS_RATIO_AE %x FUS_ALIGN %x\n",
       meta_config->prot.resolved.fus_r1.FUS_RATIO_AE.Raw,
       meta_config->prot.resolved.fus_r1.FUS_ALIGN.Raw);
  LOGD("UT: FUS_TUNE_1 %x FUS_TUNE_2 %x\n",
       meta_config->prot.resolved.fus_r1.FUS_TUNE_1.Raw,
       meta_config->prot.resolved.fus_r1.FUS_TUNE_2.Raw);
  LOGD("UT: G2C_CONV_0A %x G2C_CONV_2B %x\n",
       meta_config->prot.resolved.g2c_r1.G2C_CONV_0A.Raw,
       meta_config->prot.resolved.g2c_r1.G2C_CONV_2B.Raw);
  LOGD("UT: RRZ_MODE_TH %x\n",
       meta_config->prot.resolved.rrz_r1.RRZ_MODE_TH.Raw);
  LOGD("UT: LCES_AH %x\n", meta_config->prot.resolved.lces_r1.LCES_AH.Raw);

  // manual enable modules,  lcesho and ltmso
  meta_config->prot.resolved.lces_r1.LCES_AH.Raw |=
      0x80000000;  // LCES_HIST_OUT_EN = 1 for lcesho
  meta_config->prot.resolved.fus_r1.FUS_TUNE_1.Raw = 0x777;       //
  meta_config->prot.resolved.fus_r1.FUS_TUNE_2.Raw = 0x98250FF0;  //

  meta_config->prot.resolved.rrz_enable = 1;
  meta_config->prot.resolved.ltm_enable = 1;
  meta_config->prot.resolved.ltms_enable = 1;
  meta_config->prot.resolved.lces_enable = 1;

  // manual enable modules end
#else
  /* STATS_0 */
  LOGD("UT: loadMetaConfig %d/%d \n", tg_w, tg_h);
  set_default_ae_awb(meta_config, tg_w, tg_h);
  set_default_ltms(meta_config);
  set_default_flk(meta_config, tg_w, tg_h);
  set_default_tsf(meta_config);
  /* STATS_1 */
  set_default_af(meta_config, tg_w, tg_h);
  /* STATS_2 */
  set_default_lces(meta_config);

  set_default_obc_rN(meta_config, 1);
  set_default_dgn(meta_config);
  set_default_lsc(meta_config);
  set_default_wb(meta_config);
  set_default_hlr(meta_config);
  set_default_ltm(meta_config);

  set_default_dm(meta_config, true);
  set_default_flc(meta_config);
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
#warning "V4L2_META_FMT_MTISP_PARAMS is not defined"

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
  char c_time_string[26];
  struct timeval tv;

  /* Obtain current time. */
  current_time = time(NULL);
  gettimeofday(&tv, NULL);

  ctime_r(&current_time, c_time_string);
  snprintf(time_string, 256 * sizeof(char), "%.19s.%d", c_time_string,
           tv.tv_usec);
  /* Print to stdout. ctime() has already added a terminating newline character.
   */
  return time_string;
}
TEST_P1::TEST_P1(struct p1_info p1info) : m_hasRRZO(FALSE), m_hasTuning(TRUE) {
  LOGD(
      "=============================== P1 start "
      "===============================\n");
  MtkCameraV4L2API* mtklibv4l2inst = new MtkCameraV4L2API();

  m_mtklibv4l2inst = mtklibv4l2inst;
  m_hasTuning = p1info.hasTuning;
  m_num_buffers = p1info.num_buffers;
  hasdumpbuf = p1info.dumpbuf;
  m_mediaEntity.clear();
  m_metain_info.buffds.clear();
  m_metaout0_info.buffds.clear();
  m_metaout1_info.buffds.clear();
  m_metaout2_info.buffds.clear();
  m_IMGO_info.buffds.clear();
  m_RRZO_info.buffds.clear();
  m_YUVO_info.buffds.clear();
  m_CRZO1_info.buffds.clear();
  m_CRZO2_info.buffds.clear();
  m_RSSO2_info.buffds.clear();

  switch (p1info.mdevtagcase) {
    case 1:
      m_mdevtag = MEDIA_CONTROLLER_P1_OUT1;
      break;
    case 2:
      m_mdevtag = MEDIA_CONTROLLER_P1_OUT2;
      break;
    default:
      break;
  }

  m_metain_info.memory_type = V4L2_MEMORY_DMABUF;
  m_metain_info.sizeimage = 200 * SZ_1K;
  {}
  m_metain_info.pixelformat = V4L2_META_FMT_MTISP_PARAMS;

  m_metaout0_info.memory_type = V4L2_MEMORY_DMABUF;
  m_metaout0_info.sizeimage = 12000 * SZ_1K;
  {}
  m_metaout0_info.pixelformat = V4L2_META_FMT_MTISP_3A;

  m_metaout1_info.memory_type = V4L2_MEMORY_DMABUF;
  m_metaout1_info.sizeimage = 12000 * SZ_1K;
  {}
  m_metaout1_info.pixelformat = V4L2_META_FMT_MTISP_AF;

  m_metaout2_info.memory_type = V4L2_MEMORY_DMABUF;
  m_metaout2_info.sizeimage = 12000 * SZ_1K;
  {}
  m_metaout2_info.pixelformat = V4L2_META_FMT_MTISP_LCS;

  m_IMGO_info.memory_type = V4L2_MEMORY_MMAP;
  m_IMGO_info.width = p1info.sensorW;
  m_IMGO_info.height = p1info.sensorH;
  m_IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;

  m_RRZO_info.memory_type = V4L2_MEMORY_MMAP;
  m_RRZO_info.width = p1info.sensorW;
  m_RRZO_info.height = p1info.sensorH;
  m_RRZO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10F;

  m_YUVO_info.memory_type = V4L2_MEMORY_MMAP;
  m_YUVO_info.width = p1info.sensorW;
  m_YUVO_info.height = p1info.sensorH;
  m_YUVO_info.pixelformat = V4L2_PIX_FMT_NV12;
  m_hasYUVO = FALSE;
  m_hasCRZO1 = FALSE;
  m_hasCRZO2 = FALSE;
  m_hasRSSO2 = FALSE;
}

int TEST_P1::VideoNodeSubscribeevent(std::shared_ptr<MediaEntity> Entity,
                                     int event) {
  int32_t status = (int32_t)EV4L2Api::NO_ERROR;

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
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name;
    LOGE("VideoNodeSubscribeevent %s Error, (err = %d)\n", devname.c_str(),
         status);
  }
  LOGD("VideoNodeSubscribeevent %s success, event(%x)", devname.c_str(), event);
  return status;
}
int TEST_P1::VideoNodeDeqeventReqDrained(std::shared_ptr<MediaEntity> Entity) {
  int status = (int32_t)EV4L2Api::NO_ERROR;
  int poll_status;
  char time_string[256];
  struct pollfd pfd = {0, 0, 0};
  string task_name;

  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(Entity_desc);

  struct v4l2_event event;
  poll_status = videonode->Poll(5, &pfd);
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
      EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name << " :error";
      return status;
    } break;
    default: {
      if (pfd.revents & POLLPRI) {
        status = videonode->DequeueEvent(&event);
        if (status != (int32_t)EV4L2Api::NO_ERROR)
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
        EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
            << task_name << " :no POLLPRI found";
        return status;
      }
    } break;
  }
  return 0;
}

int TEST_P1::VideoNodeDeqevent(std::shared_ptr<MediaEntity> Entity) {
  int status = (int32_t)EV4L2Api::NO_ERROR;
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
  poll_status = videonode->Poll(500, &pfd);
  LOGD("VideoNodeDeqevent %s poll_status(%d)\n", devname.c_str(), poll_status);
  switch (poll_status) {
    case 0: {
      LOGD("VideoNodeDeqevent timeout");
      status = -1;
      EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
          << task_name << " :poll FD timeout";
      return status;
    } break;
    case -1: {
      LOGD("VideoNodeDeqevent errno(0x%x)", errno);
      status = -1;
      EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name << " :error";
      return status;
    } break;
    default: {
      if (pfd.revents & POLLPRI) {
        status = videonode->DequeueEvent(&event);
        if (status != (int32_t)EV4L2Api::NO_ERROR)
          LOGE("VideoNodeDeqevent %s Error, (err = %d)", devname.c_str(),
               status);

        LOGD("VideoNodeDeqevent %s success, event(%x)\n", devname.c_str(),
             event);

        switch (event.type) {
          case V4L2_EVENT_FRAME_SYNC: {
            LOGD("V4L2_EVENT_FRAME_SYNC frame_number(%d) %s\n",
                 event.u.frame_sync.frame_sequence, CurrentTime(time_string));
          } break;
          default:
            break;
        }
      } else {
        status = -1;
        EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
            << task_name << " :no POLLPRI found";
        return status;
      }
    } break;
  }
  return 0;
}

int TEST_P1::VideoNodeUnsubscribeevent(std::shared_ptr<MediaEntity> Entity,
                                       int event) {
  int status = (int32_t)EV4L2Api::NO_ERROR;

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
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name;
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
    if ((intervals[i].denominator / intervals[i].numerator) < 31) {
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
  if (status != (int32_t)EV4L2Api::NO_ERROR &&
      Format.which == V4L2_SUBDEV_FORMAT_ACTIVE) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name;
    LOGE("%s : set format failed", __FUNCTION__);
    return status;
  }

  status = subvideonode->GetPadFormat(Format.pad, &w, &h, &code, Format.which);
  if (status != (int32_t)EV4L2Api::NO_ERROR &&
      Format.which == V4L2_SUBDEV_FORMAT_ACTIVE) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name;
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
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name;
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
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name;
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
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name;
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
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name;
    LOGE("%s : SetControl :0x%x with value : %d failed error:%s", __FUNCTION__,
         control_id, control_value, strerror(errno));
    return status;
  }
  return 0;
}

int TEST_P1::VideoNodeQueryCap(std::shared_ptr<MediaEntity> Entity) {
  int32_t status = (int32_t)EV4L2Api::NO_ERROR;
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
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name;
    LOGE("QueryCap Error");
    return status;
  }
  LOGD("cap.device_caps : 0x%08x", cap.device_caps);
  LOGD("cap.capabilities : 0x%08x", cap.capabilities);

  return status;
}

int TEST_P1::VideoNodeQueryFormats(std::shared_ptr<MediaEntity> Entity) {
  int32_t status = (int32_t)EV4L2Api::NO_ERROR;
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
    if (status != (int32_t)EV4L2Api::NO_ERROR)
      break;
    LOGD("pixelformat : %d", fmtdesc.pixelformat);
  }
  if (i == 0) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name;
    LOGE("QueryFormat Error");
    return status;
  }

  // TBD: VIDIOC_ENUM_FRAMESIZES

  return status;
}

int TEST_P1::VideoNodeSetFormat(std::shared_ptr<MediaEntity> Entity,
                                V4L2Format& v4l2_fmt) {
  int32_t status = (int32_t)EV4L2Api::NO_ERROR;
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
    LOGD("width: %d, height: %d, request_fd:%d", v4l2_fmt.Width(),
         v4l2_fmt.Height(), v4l2_fmt.RequestFd());
  }
  status = videonode->TryFormat(&v4l2_fmt);
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name;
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
    LOGD("size: %d, width: %d, height: %d, request_fd:%d",
         v4l2_fmt.SizeImage(0), v4l2_fmt.Width(), v4l2_fmt.Height(),
         v4l2_fmt.RequestFd());
  }
  status = videonode->SetFormat(v4l2_fmt);
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name;
    LOGE("SetFormat Error");
    return status;
  }

  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->GetFormat";
  LOGD("==%s==", task_name.c_str());
  V4L2Format fmt;
  status = videonode->GetFormat(&fmt);
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name;
    LOGE("GetFormat Error");
    return status;
  }

  if (!v4l2_type_is_meta(buffer_type)) {
    LOGD("width: %d, height: %d, size %d", fmt.Width(), fmt.Height(),
         fmt.SizeImage(0));
    LOGD("bpl: %d, fourcc: %s, field: %d", fmt.BytesPerLine(0),
         FormatToString(fmt.PixelFormat()).c_str(), fmt.Field());
  } else {
    LOGD("size %d, fourcc: %s, field: %d", fmt.SizeImage(0),
         FormatToString(fmt.PixelFormat()).c_str(), fmt.Field());
  }

  return status;
}

int TEST_P1::VideoNodeSetCrop(std::shared_ptr<MediaEntity> videoDevEntity,
                              struct v4l2_selection& crop) {
  int32_t status = (int32_t)EV4L2Api::NO_ERROR;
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
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    LOGE("SetCrop Error:%d", status);
    return status;
  }

  return status;
}

int TEST_P1::VideoNodeSetupIonBuffers(std::shared_ptr<MediaEntity> Entity) {
  int32_t status = (int32_t)EV4L2Api::NO_ERROR;
  return status;
}

int TEST_P1::VideoNodeSetupBuffers(std::shared_ptr<MediaEntity> Entity,
                                   enum v4l2_memory memory_type) {
  int32_t status = (int32_t)EV4L2Api::NO_ERROR;
  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  struct v4l2_fmtdesc fmtdesc;
  string task_name;
  int out_idx = 0;

  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(Entity_desc);

  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->RequestBuffers";
  LOGD("==%s==", task_name.c_str());
  int numbuf = videonode->RequestBuffers(m_num_buffers, memory_type);
  if (numbuf < m_num_buffers) {
    EXPECT_EQ(numbuf, m_num_buffers) << task_name;
    LOGD("[WARNING] %s  got less buffers than requested! %d < %d",
         Entity_desc.name, numbuf, m_num_buffers);
  }
  for (int bufindex = 0; bufindex < m_num_buffers; bufindex++) {
    V4L2Buffer buf;

    task_name = Entity_desc.name;
    task_name = task_name + " :videonode->QueryBuffer";
    LOGD("==%s==", task_name.c_str());

    status = videonode->QueryBuffer(bufindex, memory_type, &buf);
    if (status != (int32_t)EV4L2Api::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
          << task_name << ":bufindex " << bufindex;
      LOGE("QueryBuffer Error");
      return status;
    }

    task_name = Entity_desc.name;
    if (strcmp(Entity_desc.name, VIDEO_DEVICE_IMGO_NAME) == 0) {
      buf.SetFd(imgo_dma_fd[0].at(bufindex), 0);
      IMGO_bufpool[0].push_back(buf);
      LOGD("imgo_dma_fd[%d]=%d(%d)\n", 0, imgo_dma_fd[0].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_IMGO_NAME2) == 0) {
      buf.SetFd(imgo_dma_fd[1].at(bufindex), 0);
      IMGO_bufpool[1].push_back(buf);
      LOGD("imgo_dma_fd[%d]=%d(%d)\n", 1, imgo_dma_fd[1].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_RRZO_NAME) == 0) {
      buf.SetFd(rrzo_dma_fd[0].at(bufindex), 0);
      RRZO_bufpool[0].push_back(buf);
      LOGD("rrzo_dma_fd[%d]=%d(%d)\n", 0, rrzo_dma_fd[0].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_RRZO_NAME2) == 0) {
      buf.SetFd(rrzo_dma_fd[1].at(bufindex), 0);
      RRZO_bufpool[1].push_back(buf);
      LOGD("rrzo_dma_fd[%d]=%d(%d)\n", 0, rrzo_dma_fd[1].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_YUVO_NAME) == 0) {
      buf.SetFd(yuvo_dma_fd[0].at(bufindex), 0);
      YUVO_bufpool[0].push_back(buf);
      LOGD("yuvo_dma_fd[%d]=%d(%d)\n", 0, yuvo_dma_fd[0].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_YUVO_NAME2) == 0) {
      buf.SetFd(yuvo_dma_fd[1].at(bufindex), 0);
      YUVO_bufpool[1].push_back(buf);
      LOGD("yuvo_dma_fd[%d]=%d(%d)\n", 0, yuvo_dma_fd[1].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_METAIN_NAME) == 0) {
      buf.SetFd(metain_dma_fd[0].at(bufindex), 0);
      metain_bufpool[0].push_back(buf);
      LOGD("metain_dma_fd[%d]=%d(%d)\n", 0, metain_dma_fd[0].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_METAIN_NAME2) == 0) {
      buf.SetFd(metain_dma_fd[1].at(bufindex), 0);
      metain_bufpool[1].push_back(buf);
      LOGD("metain_dma_fd[%d]=%d(%d)\n", 1, metain_dma_fd[1].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_METAOUT0_NAME) == 0) {
      buf.SetFd(metaout0_dma_fd[0].at(bufindex), 0);
      metaout0_bufpool[0].push_back(buf);
      LOGD("metaout0_dma_fd[%d]=%d(%d)\n", 0, metaout0_dma_fd[0].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_METAOUT0_NAME2) == 0) {
      buf.SetFd(metaout0_dma_fd[1].at(bufindex), 0);
      metaout0_bufpool[1].push_back(buf);
      LOGD("metaout0_dma_fd[%d]=%d(%d)\n", 1, metaout0_dma_fd[1].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_METAOUT1_NAME) == 0) {
      buf.SetFd(metaout1_dma_fd[0].at(bufindex), 0);
      metaout1_bufpool[0].push_back(buf);
      LOGD("metaout1_dma_fd[%d]=%d(%d)\n", 0, metaout1_dma_fd[0].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_METAOUT1_NAME2) == 0) {
      buf.SetFd(metaout1_dma_fd[1].at(bufindex), 0);
      metaout1_bufpool[1].push_back(buf);
      LOGD("metaout1_dma_fd[%d]=%d(%d)\n", 1, metaout1_dma_fd[1].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_METAOUT2_NAME) == 0) {
      buf.SetFd(metaout2_dma_fd[0].at(bufindex), 0);
      metaout2_bufpool[0].push_back(buf);
      LOGD("metaout2_dma_fd[%d]=%d(%d)\n", 0, metaout2_dma_fd[0].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_METAOUT2_NAME2) == 0) {
      buf.SetFd(metaout2_dma_fd[1].at(bufindex), 0);
      metaout2_bufpool[1].push_back(buf);
      LOGD("metaout2_dma_fd[%d]=%d(%d)\n", 1, metaout2_dma_fd[1].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_CRZO1_NAME) == 0) {
      buf.SetFd(crzo1_dma_fd[0].at(bufindex), 0);
      CRZO1_bufpool[0].push_back(buf);
      LOGD("crzo1_dma_fd[%d]=%d(%d)\n", 0, crzo1_dma_fd[0].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_CRZO1_NAME2) == 0) {
      buf.SetFd(crzo1_dma_fd[1].at(bufindex), 0);
      CRZO1_bufpool[1].push_back(buf);
      LOGD("crzo1_dma_fd[%d]=%d(%d)\n", 0, crzo1_dma_fd[1].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_CRZO2_NAME) == 0) {
      buf.SetFd(crzo2_dma_fd[0].at(bufindex), 0);
      CRZO2_bufpool[0].push_back(buf);
      LOGD("crzo2_dma_fd[%d]=%d(%d)\n", 0, crzo2_dma_fd[0].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_CRZO2_NAME2) == 0) {
      buf.SetFd(crzo2_dma_fd[1].at(bufindex), 0);
      CRZO2_bufpool[1].push_back(buf);
      LOGD("crzo2_dma_fd[%d]=%d(%d)\n", 0, crzo2_dma_fd[1].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_RSSO2_NAME) == 0) {
      buf.SetFd(rsso2_dma_fd[0].at(bufindex), 0);
      RSSO2_bufpool[0].push_back(buf);
      LOGD("rsso2_dma_fd[%d]=%d(%d)\n", 0, rsso2_dma_fd[0].at(bufindex),
           bufindex);
    } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_RSSO2_NAME2) == 0) {
      buf.SetFd(rsso2_dma_fd[1].at(bufindex), 0);
      RSSO2_bufpool[1].push_back(buf);
      LOGD("rsso2_dma_fd[%d]=%d(%d)\n", 0, rsso2_dma_fd[1].at(bufindex),
           bufindex);
    }
    if (memory_type == V4L2_MEMORY_MMAP) {
      task_name = Entity_desc.name;
      task_name = task_name + " :videonode->MapMemory";
      LOGD("==%s==", task_name.c_str());
      if (strcmp(Entity_desc.name, VIDEO_DEVICE_IMGO_NAME) == 0) {
        status = videonode->MapMemory(bufindex, PROT_READ | PROT_WRITE,
                                      MAP_SHARED, &IMGO_mapped[0]);
        if (status != (int32_t)EV4L2Api::NO_ERROR) {
          EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
              << task_name << ":bufindex " << bufindex;
          LOGE("MapMemory Error");
          return status;
        }
        LOGD("Map index %d, VA %p, length %d", bufindex,
             IMGO_mapped[0][bufindex], buf.Length(0));
      } else if (strcmp(Entity_desc.name, VIDEO_DEVICE_RRZO_NAME) == 0) {
        status = videonode->MapMemory(bufindex, PROT_READ | PROT_WRITE,
                                      MAP_SHARED, &RRZO_mapped[0]);
        if (status != (int32_t)EV4L2Api::NO_ERROR) {
          EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
              << task_name << ":bufindex " << bufindex;
          LOGE("MapMemory Error");
          return status;
        }
        LOGD("Map index %d, VA %p, length %d", bufindex,
             RRZO_mapped[0][bufindex], buf.Length(0));
      }
    }
  }

  return status;
}

int TEST_P1::VideoNodeBufRelease(std::shared_ptr<MediaEntity> Entity,
                                 enum v4l2_memory memory_type) {
  int32_t status = (int32_t)EV4L2Api::NO_ERROR;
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
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name;
    LOGD("ReleaseBuffers Error");
  }

  return status;
}

int TEST_P1::VideoNodeStart(std::shared_ptr<MediaEntity> Entity) {
  int32_t status = (int32_t)EV4L2Api::NO_ERROR;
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
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name;
    LOGE("Start Error");
  }
  return status;
}

int TEST_P1::VideoNodePutFrame(std::shared_ptr<MediaEntity> Entity,
                               V4L2Buffer& buffer) {
  int32_t status = (int32_t)EV4L2Api::NO_ERROR;

  std::shared_ptr<V4L2VideoNode> videonode;
  struct media_entity_desc Entity_desc;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(Entity_desc);
  string devname = videonode->Name();
  char time_string[256];
  string task_name;

  task_name = Entity_desc.name;
  task_name = task_name + " :videonode->PutFrame";
  LOGD("==%s==", task_name.c_str(), CurrentTime(time_string));
  LOGD("   index   %d ", buffer.Index());
  LOGD("   type    %d ", buffer.Type());
  LOGD("   bytesused   %d ", buffer.BytesUsed(0));
  LOGD("   flags       0x%08x ", buffer.Flags());
  LOGD("   length: %d ", buffer.Length(0));
  LOGD("   requestFd: 0x%x", buffer.RequestFd());
  status = videonode->PutFrame(&buffer);
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
        << task_name << ":buffer.Index " << buffer.Index();
    LOGE("PutFrame Error");
  }
  return status;
}

int TEST_P1::VideoNodeGrabFrame(std::shared_ptr<MediaEntity> Entity,
                                V4L2Format& v4l2_fmt,
                                string name,
                                vector<void*> mapped) {
  char time_string[256];
  int ret;
  int poll_status;
  int status = (int32_t)EV4L2Api::NO_ERROR;
  string task_name;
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
  poll_status = videonode->Poll(5000, &pfd);
  LOGD("VideoNodeGrabFrame %s poll_status(%d)\n", devname.c_str(), poll_status);
  switch (poll_status) {
    case 0: {
      LOGE("VideoNodeGrabFrame timeout");
      status = -1;
      EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
          << task_name << " :poll FD timeout";
      return status;
    } break;
    case -1: {
      LOGE("VideoNodeGrabFrame errno(0x%x)", errno);
      status = -1;
      EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name << " :error";
      // return status;
    } break;
    default: {
      if ((pfd.revents & POLLIN) | (pfd.revents & POLLOUT)) {
        LOGD("VideoNodeGrabFrame start");
      } else {
        LOGE("VideoNodeGrabFrame errno(0x%x)", errno);
        status = -1;
        EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
            << task_name << " :no POLLIN found";
        // return status;
      }
    } break;
  }

  int outbuf_index = videonode->GrabFrame(&outbuf);
  EXPECT_GE(outbuf_index, 0) << task_name;

  if (outbuf_index < 0) {
    LOGE("GrabFrame Error");
    return outbuf_index;
  }
  task_name = Entity_desc.name;
  if (task_name.compare("mtk-cam raw-1 main-stream") == 0 ||
      task_name.compare("mtk-cam raw-1 packed-out") == 0) {
    rawname = "cam1";
  } else if (task_name.compare("mtk-cam raw-0 main-stream") == 0 ||
             task_name.compare("mtk-cam raw-0 packed-out") == 0) {
    rawname = "cam0";
  } else {
    rawname = "non";
  }
  LOGD("dqbuf index = %d %s", outbuf_index, CurrentTime(time_string));

  if (hasdumpbuf) {
    // dump file
    task_name = Entity_desc.name;
    task_name = task_name + " :dump file";
    LOGD("==%s==", task_name.c_str());
    char filename[256];
    static int tmpFileCounter = 0;
    if (outbuf_index >= 0 && !name.empty()) {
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
                 name.c_str(), rawname.c_str(), tmpFileCounter, outbuf_index,
                 v4l2_fmt.Width(), v4l2_fmt.Height(), v4l2_fmt.BytesPerLine(0),
                 v4l2_fmt.PixelFormat(), name.c_str());
      else
        snprintf(filename, sizeof(filename), SAVE_PATH "p1_%s_%d_%d_%d.raw",
                 name.c_str(), tmpFileCounter, outbuf_index,
                 v4l2_fmt.SizeImage(0));
      LOGD("P1 %s: %d saveBufToFile to %s\n", name.c_str(), outbuf_index,
           filename);
      if (!v4l2_type_is_meta(buffer_type)) {
        if (saveBufToFile(
                filename,
                reinterpret_cast<unsigned char*>(mapped[outbuf_index]),
                v4l2_fmt.SizeImage(0)) == FALSE) {
          LOGE("P1 %s: fail saveBufToFile\n", name.c_str());
        }
      }
    }
    tmpFileCounter++;
  }
  return outbuf_index;
}

int TEST_P1::VideoNodeUnmapMem(std::shared_ptr<MediaEntity> Entity,
                               vector<void*> addr) {
  int32_t status = (int32_t)EV4L2Api::NO_ERROR;

  std::shared_ptr<V4L2VideoNode> videonode;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  string devname = videonode->Name();
  LOGD("videonode name %s", devname.c_str());

  for (int bufindex = 0; bufindex < m_num_buffers; bufindex++) {
    LOGD("==== %s UnapMemory", devname.c_str());
    LOGD("Unmap index %d, VA %p", bufindex, addr[bufindex]);
    status = videonode->UnmapMemory(bufindex, addr);
    if (status != (int32_t)EV4L2Api::NO_ERROR)
      LOGE("UnapMemory Error");
  }

  LOGD("VideoNodeUnmapMem end");
  return status;
}

int TEST_P1::VideoNodeStop(std::shared_ptr<MediaEntity> Entity) {
  int32_t status = (int32_t)EV4L2Api::NO_ERROR;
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
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    LOGE("videonode Stop Error");
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR) << task_name;
  }
  return status;
}

int TEST_P1::SetMediaController() {
  LOGD("==================== SetMediaController ====================");

  // A) Media device flow
  int mdev_index;
  mdev_index = m_mtklibv4l2inst->openAndsetupAllLinks(m_mdevtag, m_mediaEntity,
                                                      m_enflags);
  if (mdev_index < 0) {
    LOGE("openAndsetupAllLinks Error");
    return mdev_index;
  }

  // B find video device form mediaEntity
  LOGD("mediaEntity size %d", m_mediaEntity.size());
  for (int i = 0; i < m_mediaEntity.size(); i++) {
    const char* name = m_mediaEntity[i]->getName();
    if (strcmp(name, VIDEO_DEVICE_METAIN_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAIN_NAME);
      EntityMetain = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAOUT0_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAOUT0_NAME);
      EntityMetaout0 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAOUT1_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAOUT1_NAME);
      EntityMetaout1 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAOUT2_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAOUT2_NAME);
      EntityMetaout2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_IMGO_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_IMGO_NAME);
      EntityIMGO = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_RRZO_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_RRZO_NAME);
      EntityRRZO = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_YUVO_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_YUVO_NAME);
      EntityYUVO = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_CRZO1_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_CRZO1_NAME);
      EntityCRZO1 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_CRZO2_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_CRZO2_NAME);
      EntityCRZO2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_RSSO2_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_RSSO2_NAME);
      EntityRSSO2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_HUB_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_HUB_NAME);
      Entityhub = m_mediaEntity[i];
    }
  }

  return mdev_index;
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
  ASSERT_FALSE(timer_timeout) << " test timeout";
}

void TEST_P1::TimerStop() {
  this->timer_clear = true;
}

int TEST_P1::StreamOff() {
  int plane = 0;
  std::shared_ptr<MediaEntity> entityMetain;
  std::shared_ptr<MediaEntity> entityMetaout0;
  std::shared_ptr<MediaEntity> entityMetaout1;
  std::shared_ptr<MediaEntity> entityMetaout2;
  std::shared_ptr<MediaEntity> entityIMGO;
  std::shared_ptr<MediaEntity> entityRRZO;
  std::shared_ptr<MediaEntity> entityYUVO;
  std::shared_ptr<MediaEntity> entityCRZO1;
  std::shared_ptr<MediaEntity> entityCRZO2;
  std::shared_ptr<MediaEntity> entityRSSO2;
  std::shared_ptr<MediaEntity> entityhub;
  unsigned int out_idx = 0;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      entityMetain = EntityMetain;
      entityMetaout0 = EntityMetaout0;
      entityMetaout1 = EntityMetaout1;
      entityMetaout2 = EntityMetaout2;
      entityIMGO = EntityIMGO;
      entityRRZO = EntityRRZO;
      entityYUVO = EntityYUVO;
      entityCRZO1 = EntityCRZO1;
      entityCRZO2 = EntityCRZO2;
      entityRSSO2 = EntityRSSO2;
      entityhub = Entityhub;
      out_idx = 0;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      entityMetain = EntityMetain2;
      entityMetaout0 = EntityMetaout0_2;
      entityMetaout1 = EntityMetaout1_2;
      entityMetaout2 = EntityMetaout2_2;
      entityIMGO = EntityIMGO_2;
      entityRRZO = EntityRRZO_2;
      entityYUVO = EntityYUVO_2;
      entityCRZO1 = EntityCRZO1_2;
      entityCRZO2 = EntityCRZO2_2;
      entityRSSO2 = EntityRSSO2_2;
      entityhub = Entityhub2;
      out_idx = 1;
      break;
    default:
      break;
  }

  if (m_hasTuning) {
    if (m_metain_info.memory_type == V4L2_MEMORY_MMAP)
      VideoNodeUnmapMem(entityMetain, metain_mapped[out_idx]);
    if (m_metaout0_info.memory_type == V4L2_MEMORY_MMAP)
      VideoNodeUnmapMem(entityMetaout0, metaout0_mapped[out_idx]);
    if (m_metaout1_info.memory_type == V4L2_MEMORY_MMAP)
      VideoNodeUnmapMem(entityMetaout1, metaout1_mapped[out_idx]);
    if (m_metaout2_info.memory_type == V4L2_MEMORY_MMAP)
      VideoNodeUnmapMem(entityMetaout2, metaout2_mapped[out_idx]);
  }
  if (m_IMGO_info.memory_type == V4L2_MEMORY_MMAP)
    VideoNodeUnmapMem(entityIMGO, IMGO_mapped[out_idx]);
  if (m_hasRRZO) {
    if (m_RRZO_info.memory_type == V4L2_MEMORY_MMAP)
      VideoNodeUnmapMem(entityRRZO, RRZO_mapped[out_idx]);
  }
  // Stop all video device node
  if (m_hasTuning) {
    VideoNodeStop(entityMetain);
    VideoNodeStop(entityMetaout0);
    VideoNodeStop(entityMetaout1);
    VideoNodeStop(entityMetaout2);
    VideoNodeBufRelease(entityMetain, m_metain_info.memory_type);
    VideoNodeBufRelease(entityMetaout0, m_metaout0_info.memory_type);
    VideoNodeBufRelease(entityMetaout1, m_metaout1_info.memory_type);
    VideoNodeBufRelease(entityMetaout2, m_metaout2_info.memory_type);
  }
  if (m_hasRRZO) {
    VideoNodeStop(entityRRZO);
    VideoNodeBufRelease(entityRRZO, m_RRZO_info.memory_type);
  }
  if (m_hasYUVO) {
    VideoNodeStop(entityYUVO);
    VideoNodeBufRelease(entityYUVO, m_YUVO_info.memory_type);
  }
  if (m_hasCRZO1) {
    VideoNodeStop(entityCRZO1);
    VideoNodeBufRelease(entityCRZO1, m_CRZO1_info.memory_type);
  }
  if (m_hasCRZO2) {
    VideoNodeStop(entityCRZO2);
    VideoNodeBufRelease(entityCRZO2, m_CRZO2_info.memory_type);
  }
  if (m_hasRSSO2) {
    VideoNodeStop(entityRSSO2);
    VideoNodeBufRelease(entityRSSO2, m_RSSO2_info.memory_type);
  }
  VideoNodeStop(entityIMGO);
  VideoNodeBufRelease(entityIMGO, m_IMGO_info.memory_type);

  VideoNodeUnsubscribeevent(entityhub, V4L2_EVENT_ALL);

  return 0;
}

int TEST_P1::StreamOn() {
  int status = -1;
  std::shared_ptr<MediaEntity> entityMetain;
  std::shared_ptr<MediaEntity> entityMetaout0;
  std::shared_ptr<MediaEntity> entityMetaout1;
  std::shared_ptr<MediaEntity> entityMetaout2;
  std::shared_ptr<MediaEntity> entityIMGO;
  std::shared_ptr<MediaEntity> entityRRZO;
  std::shared_ptr<MediaEntity> entityYUVO;
  std::shared_ptr<MediaEntity> entityCRZO1;
  std::shared_ptr<MediaEntity> entityCRZO2;
  std::shared_ptr<MediaEntity> entityRSSO2;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      entityMetain = EntityMetain;
      entityMetaout0 = EntityMetaout0;
      entityMetaout1 = EntityMetaout1;
      entityMetaout2 = EntityMetaout2;
      entityIMGO = EntityIMGO;
      entityRRZO = EntityRRZO;
      entityYUVO = EntityYUVO;
      entityCRZO1 = EntityCRZO1;
      entityCRZO2 = EntityCRZO2;
      entityRSSO2 = EntityRSSO2;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      entityMetain = EntityMetain2;
      entityMetaout0 = EntityMetaout0_2;
      entityMetaout1 = EntityMetaout1_2;
      entityMetaout2 = EntityMetaout2_2;
      entityIMGO = EntityIMGO_2;
      entityRRZO = EntityRRZO_2;
      entityYUVO = EntityYUVO_2;
      entityCRZO1 = EntityCRZO1_2;
      entityCRZO2 = EntityCRZO2_2;
      entityRSSO2 = EntityRSSO2_2;
      break;
    default:
      break;
  }

  // STREAM ON
  if (m_hasTuning) {
    VideoNodeStart(entityMetain);
    VideoNodeStart(entityMetaout0);
    VideoNodeStart(entityMetaout1);
    VideoNodeStart(entityMetaout2);
  }
  if (m_hasRRZO) {
    VideoNodeStart(entityRRZO);
  }
  if (m_hasYUVO) {
    VideoNodeStart(entityYUVO);
  }
  if (m_hasCRZO1) {
    VideoNodeStart(entityCRZO1);
  }
  if (m_hasCRZO2) {
    VideoNodeStart(entityCRZO2);
  }
  if (m_hasRSSO2) {
    VideoNodeStart(entityRSSO2);
  }
  VideoNodeStart(entityIMGO);

  return 0;
}

int TEST_P1::AllocateRequestFDs(void) {
  int requestFd = 0;
  int status = (int32_t)EV4L2Api::NO_ERROR;

  // initialize request FD pool
  for (int i = 0; i < m_num_buffers; i++) {
    if (m_mtklibv4l2inst->allocateRequest(mdev_index, requestFd) ==
        (int32_t)EV4L2Api::NO_ERROR) {
      struct p1_requestFD request;
      request.FD = requestFd;
      request.in_use = false;
      requestfd_pool.requestFDs.push_back(request);
    } else {
      status = -1;
      EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
          << "m_mtklibv4l2inst->allocateRequest()";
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
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
        << "Queue request FD failed, FD : "
        << p_requestfd_pool->requestFDs[p_requestfd_pool->requestFD_index].FD
        << " is not available";
    pthread_mutex_unlock(&(p_requestfd_pool->request_lock));
    return -1;
  }
  status = m_mtklibv4l2inst->queueRequest(
      mdev_index,
      p_requestfd_pool->requestFDs[p_requestfd_pool->requestFD_index].FD);
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
        << "Queue request FD failed, FD : "
        << p_requestfd_pool->requestFDs[p_requestfd_pool->requestFD_index].FD;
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
  status = m_mtklibv4l2inst->reInitRequest(mdev_index, request_fd);
  EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
      << "ReInit request FD failed, FD : " << request_fd;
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

int TEST_P1::IMGOPutFrame() {
  int status;
  int buffer_idx = 0;
  int requestFd = 0;
  std::shared_ptr<MediaEntity> entityIMGO;
  std::shared_ptr<MediaEntity> entityRRZO;
  std::shared_ptr<MediaEntity> entityYUVO;
  std::shared_ptr<MediaEntity> entityCRZO1;
  std::shared_ptr<MediaEntity> entityCRZO2;
  std::shared_ptr<MediaEntity> entityRSSO2;
  std::shared_ptr<MediaEntity> entityMetain;
  std::shared_ptr<MediaEntity> entityMetaout0;
  std::shared_ptr<MediaEntity> entityMetaout1;
  std::shared_ptr<MediaEntity> entityMetaout2;
  int out_idx = 0;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      entityIMGO = EntityIMGO;
      entityRRZO = EntityRRZO;
      entityYUVO = EntityYUVO;
      entityCRZO1 = EntityCRZO1;
      entityCRZO2 = EntityCRZO2;
      entityRSSO2 = EntityRSSO2;
      entityMetain = EntityMetain;
      entityMetaout0 = EntityMetaout0;
      entityMetaout1 = EntityMetaout1;
      entityMetaout2 = EntityMetaout2;
      out_idx = 0;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      entityIMGO = EntityIMGO_2;
      entityRRZO = EntityRRZO_2;
      entityYUVO = EntityYUVO_2;
      entityCRZO1 = EntityCRZO1_2;
      entityCRZO2 = EntityCRZO2_2;
      entityRSSO2 = EntityRSSO2_2;
      entityMetain = EntityMetain2;
      entityMetaout0 = EntityMetaout0_2;
      entityMetaout1 = EntityMetaout1_2;
      entityMetaout2 = EntityMetaout2_2;
      out_idx = 1;
      break;
    default:
      break;
  }

  // VideoNodePutFrame
  buffer_idx = p_requestfd_pool->requestFD_index;
  requestFd = RequestFD(buffer_idx);
  if (!(IsRequestFDAvailable())) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
        << "IMGOPutFrame failed, FD : " << requestFd << " is not available";
    return -1;
  }

  LOGD("[PutFrame] index = %d", buffer_idx);

  IMGO_bufpool[out_idx][buffer_idx].SetRequestFd(requestFd);
  VideoNodePutFrame(entityIMGO, IMGO_bufpool[out_idx][buffer_idx]);
  if (IMGO_bufpool[out_idx][buffer_idx].Fd(0) ==
      0)  // todo: patch, bufpool fd will be set to zero after qbuf before
          // streamon
    IMGO_bufpool[out_idx][buffer_idx].SetFd(imgo_dma_fd[out_idx].at(buffer_idx),
                                            0);
  if (m_hasRRZO) {
    RRZO_bufpool[out_idx][buffer_idx].SetRequestFd(requestFd);
    VideoNodePutFrame(entityRRZO, RRZO_bufpool[out_idx][buffer_idx]);
    if (RRZO_bufpool[out_idx][buffer_idx].Fd(0) ==
        0)  // todo: patch, bufpool fd will be set to zero after qbuf before
            // streamon
      RRZO_bufpool[out_idx][buffer_idx].SetFd(
          rrzo_dma_fd[out_idx].at(buffer_idx), 0);
  }
  if (m_hasYUVO) {
    YUVO_bufpool[out_idx][buffer_idx].SetRequestFd(requestFd);
    VideoNodePutFrame(entityYUVO, YUVO_bufpool[out_idx][buffer_idx]);
    if (YUVO_bufpool[out_idx][buffer_idx].Fd(0) ==
        0)  // todo: patch, bufpool fd will be set to zero after qbuf before
            // streamon
      YUVO_bufpool[out_idx][buffer_idx].SetFd(
          yuvo_dma_fd[out_idx].at(buffer_idx), 0);
  }
  if (m_hasCRZO1) {
    CRZO1_bufpool[out_idx][buffer_idx].SetRequestFd(requestFd);
    VideoNodePutFrame(entityCRZO1, CRZO1_bufpool[out_idx][buffer_idx]);
    if (CRZO1_bufpool[out_idx][buffer_idx].Fd(0) ==
        0)  // todo: patch, bufpool fd will be set to zero after qbuf before
            // streamon
      CRZO1_bufpool[out_idx][buffer_idx].SetFd(
          crzo1_dma_fd[out_idx].at(buffer_idx), 0);
  }
  if (m_hasCRZO2) {
    CRZO2_bufpool[out_idx][buffer_idx].SetRequestFd(requestFd);
    VideoNodePutFrame(entityCRZO2, CRZO2_bufpool[out_idx][buffer_idx]);
    if (CRZO2_bufpool[out_idx][buffer_idx].Fd(0) ==
        0)  // todo: patch, bufpool fd will be set to zero after qbuf before
            // streamon
      CRZO2_bufpool[out_idx][buffer_idx].SetFd(
          crzo2_dma_fd[out_idx].at(buffer_idx), 0);
  }
  if (m_hasRSSO2) {
    RSSO2_bufpool[out_idx][buffer_idx].SetRequestFd(requestFd);
    VideoNodePutFrame(entityRSSO2, RSSO2_bufpool[out_idx][buffer_idx]);
    if (RSSO2_bufpool[out_idx][buffer_idx].Fd(0) ==
        0)  // todo: patch, bufpool fd will be set to zero after qbuf before
            // streamon
      RSSO2_bufpool[out_idx][buffer_idx].SetFd(
          rsso2_dma_fd[out_idx].at(buffer_idx), 0);
  }
  if (m_hasTuning) {
    metain_bufpool[out_idx][buffer_idx].SetRequestFd(requestFd);
    VideoNodePutFrame(entityMetain, metain_bufpool[out_idx][buffer_idx]);
    if (metain_bufpool[out_idx][buffer_idx].Fd(0) ==
        0)  // todo: patch, bufpool fd will be set to zero after qbuf before
            // streamon
      metain_bufpool[out_idx][buffer_idx].SetFd(
          metain_dma_fd[out_idx].at(buffer_idx), 0);
    metaout0_bufpool[out_idx][buffer_idx].SetRequestFd(requestFd);
    VideoNodePutFrame(entityMetaout0, metaout0_bufpool[out_idx][buffer_idx]);
    if (metaout0_bufpool[out_idx][buffer_idx].Fd(0) ==
        0)  // todo: patch, bufpool fd will be set to zero after qbuf before
            // streamon
      metaout0_bufpool[out_idx][buffer_idx].SetFd(
          metaout0_dma_fd[out_idx].at(buffer_idx), 0);
    metaout1_bufpool[out_idx][buffer_idx].SetRequestFd(requestFd);
    VideoNodePutFrame(entityMetaout1, metaout1_bufpool[out_idx][buffer_idx]);
    if (metaout1_bufpool[out_idx][buffer_idx].Fd(0) ==
        0)  // todo: patch, bufpool fd will be set to zero after qbuf before
            // streamon
      metaout1_bufpool[out_idx][buffer_idx].SetFd(
          metaout1_dma_fd[out_idx].at(buffer_idx), 0);
    metaout2_bufpool[out_idx][buffer_idx].SetRequestFd(requestFd);
    VideoNodePutFrame(entityMetaout2, metaout2_bufpool[out_idx][buffer_idx]);
    if (metaout2_bufpool[out_idx][buffer_idx].Fd(0) ==
        0)  // todo: patch, bufpool fd will be set to zero after qbuf before
            // streamon
      metaout2_bufpool[out_idx][buffer_idx].SetFd(
          metaout2_dma_fd[out_idx].at(buffer_idx), 0);
  }

  return 0;
}

int TEST_P1::IMGOGrabFrame() {
  int retry_allocate = 0;
  int status;
  int idx = 0;
  int requestFd = 0;
  std::shared_ptr<MediaEntity> entityMetain;
  std::shared_ptr<MediaEntity> entityMetaout0;
  std::shared_ptr<MediaEntity> entityMetaout1;
  std::shared_ptr<MediaEntity> entityMetaout2;
  std::shared_ptr<MediaEntity> entityIMGO;
  std::shared_ptr<MediaEntity> entityRRZO;
  std::shared_ptr<MediaEntity> entityYUVO;
  std::shared_ptr<MediaEntity> entityCRZO1;
  std::shared_ptr<MediaEntity> entityCRZO2;
  std::shared_ptr<MediaEntity> entityRSSO2;
  std::shared_ptr<MediaEntity> entityhub;
  unsigned int out_idx = 0;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      entityIMGO = EntityIMGO;
      entityRRZO = EntityRRZO;
      entityYUVO = EntityYUVO;
      entityCRZO1 = EntityCRZO1;
      entityCRZO2 = EntityCRZO2;
      entityRSSO2 = EntityRSSO2;
      entityMetain = EntityMetain;
      entityMetaout0 = EntityMetaout0;
      entityMetaout1 = EntityMetaout1;
      entityMetaout2 = EntityMetaout2;
      out_idx = 0;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      entityIMGO = EntityIMGO_2;
      entityRRZO = EntityRRZO_2;
      entityYUVO = EntityYUVO_2;
      entityCRZO1 = EntityCRZO1_2;
      entityCRZO2 = EntityCRZO2_2;
      entityRSSO2 = EntityRSSO2_2;
      entityMetain = EntityMetain2;
      entityMetaout0 = EntityMetaout0_2;
      entityMetaout1 = EntityMetaout1_2;
      entityMetaout2 = EntityMetaout2_2;
      out_idx = 1;
      break;
    default:
      break;
  }

  idx = VideoNodeGrabFrame(entityIMGO, IMGO_fmt[out_idx], "IMGO",
                           IMGO_mapped[out_idx]);
  if (m_hasRRZO) {
    idx = VideoNodeGrabFrame(entityRRZO, RRZO_fmt[out_idx], "RRZO",
                             RRZO_mapped[out_idx]);
  }
  if (m_hasYUVO) {
    idx = VideoNodeGrabFrame(entityYUVO, YUVO_fmt[out_idx], "YUVO",
                             YUVO_mapped[out_idx]);
  }
  if (m_hasCRZO1) {
    idx = VideoNodeGrabFrame(entityCRZO1, CRZO1_fmt[out_idx], "CRZO1",
                             CRZO1_mapped[out_idx]);
  }
  if (m_hasCRZO2) {
    idx = VideoNodeGrabFrame(entityCRZO2, CRZO2_fmt[out_idx], "CRZO2",
                             CRZO2_mapped[out_idx]);
  }
  if (m_hasRSSO2) {
    idx = VideoNodeGrabFrame(entityRSSO2, RSSO2_fmt[out_idx], "RSSO2",
                             RSSO2_mapped[out_idx]);
  }
  if (m_hasTuning) {
    idx = VideoNodeGrabFrame(entityMetain, metain_fmt[out_idx], "META_IN",
                             metain_mapped[out_idx]);
    idx = VideoNodeGrabFrame(entityMetaout0, metaout0_fmt[out_idx], "META_OUT0",
                             metaout0_mapped[out_idx]);
    idx = VideoNodeGrabFrame(entityMetaout1, metaout1_fmt[out_idx], "META_OUT1",
                             metaout1_mapped[out_idx]);
    idx = VideoNodeGrabFrame(entityMetaout2, metaout2_fmt[out_idx], "META_OUT2",
                             metaout2_mapped[out_idx]);
  }
  return idx;
}

int TEST_P1::ProcEgnSubscribeEvent() {
  int status = -1;

  std::shared_ptr<MediaEntity> entityhub;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      entityhub = Entityhub;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      entityhub = Entityhub2;
      break;
    default:
      break;
  }

  status = VideoNodeSubscribeevent(entityhub, V4L2_EVENT_FRAME_SYNC);
  return status;
}

int TEST_P1::ProcEgnDequeueEvent() {
  int status = -1;

  std::shared_ptr<MediaEntity> entityhub;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      entityhub = Entityhub;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      entityhub = Entityhub2;
      break;
    default:
      break;
  }

  status = VideoNodeDeqevent(entityhub);
  return status;
}

int TEST_P1::MetaQueryCap(P1_BUF_TYPE buf_type) {
  int status = -1;
  int out_idx = 0;
  std::shared_ptr<MediaEntity> entity;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      out_idx = 0;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      out_idx = 1;
      break;
    default:
      break;
  }

  switch (buf_type) {
    case P1_BUF_META_IN:
      entity = (out_idx == 0) ? EntityMetain : EntityMetain2;
      break;
    case P1_BUF_META_OUT_0:
      entity = (out_idx == 0) ? EntityMetaout0 : EntityMetaout0_2;
      break;
    case P1_BUF_META_OUT_1:
      entity = (out_idx == 0) ? EntityMetaout1 : EntityMetaout1_2;
      break;
    case P1_BUF_META_OUT_2:
      entity = (out_idx == 0) ? EntityMetaout2 : EntityMetaout2_2;
      break;
    default:
      break;
  }

  status = VideoNodeQueryCap(entity);
  if (status != 0) {
    return -1;
  }

  return 0;
}

int TEST_P1::MetaQueryFormats(P1_BUF_TYPE buf_type) {
  int status = -1;
  int out_idx = 0;
  std::shared_ptr<MediaEntity> entity;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      out_idx = 0;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      out_idx = 1;
      break;
    default:
      break;
  }

  switch (buf_type) {
    case P1_BUF_META_IN:
      entity = (out_idx == 0) ? EntityMetain : EntityMetain2;
      break;
    case P1_BUF_META_OUT_0:
      entity = (out_idx == 0) ? EntityMetaout0 : EntityMetaout0_2;
      break;
    case P1_BUF_META_OUT_1:
      entity = (out_idx == 0) ? EntityMetaout1 : EntityMetaout1_2;
      break;
    case P1_BUF_META_OUT_2:
      entity = (out_idx == 0) ? EntityMetaout2 : EntityMetaout2_2;
      break;
    default:
      break;
  }

  status = VideoNodeQueryFormats(entity);
  if (status != 0) {
    return -1;
  }

  return 0;
}

int TEST_P1::MetaSetFormat(P1_BUF_TYPE buf_type, struct p1VideoNodeInfo& info) {
  int status = -1;
  int planeinx = 0;
  int out_idx = 0;
  std::shared_ptr<MediaEntity> entity;
  V4L2Format* fmt;

  LOGD("MetaSetFormat buf_type %d\n", buf_type);

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      out_idx = 0;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      out_idx = 1;
      break;
    default:
      break;
  }

  switch (buf_type) {
    case P1_BUF_META_IN:
      entity = (out_idx == 0) ? EntityMetain : EntityMetain2;
      fmt = &metain_fmt[out_idx];
      break;
    case P1_BUF_META_OUT_0:
      entity = (out_idx == 0) ? EntityMetaout0 : EntityMetaout0_2;
      fmt = &metaout0_fmt[out_idx];
      break;
    case P1_BUF_META_OUT_1:
      entity = (out_idx == 0) ? EntityMetaout1 : EntityMetaout1_2;
      fmt = &metaout1_fmt[out_idx];
      break;
    case P1_BUF_META_OUT_2:
      entity = (out_idx == 0) ? EntityMetaout2 : EntityMetaout2_2;
      fmt = &metaout2_fmt[out_idx];
      break;
    default:
      break;
  }

  fmt->SetType(VideoNodeGetBufType(entity));
  fmt->SetSizeImage(info.sizeimage, planeinx);
  if (info.request_fd > 0)
    fmt->SetRequestFd(info.request_fd);

  status = VideoNodeSetFormat(entity, *fmt);
  if (status != 0) {
    return -1;
  }

  return 0;
}

int TEST_P1::MetaSetupBuffers(P1_BUF_TYPE buf_type,
                              enum v4l2_memory memory_type) {
  int status = -1;
  int planeinx = 0;
  int out_idx = 0;
  p1VideoNodeInfo* meta_info;
  std::shared_ptr<MediaEntity> entity;
  V4L2Format* fmt;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      out_idx = 0;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      out_idx = 1;
      break;
    default:
      break;
  }

  switch (buf_type) {
    case P1_BUF_META_IN:
      entity = (out_idx == 0) ? EntityMetain : EntityMetain2;
      meta_info = &m_metain_info;
      break;
    case P1_BUF_META_OUT_0:
      entity = (out_idx == 0) ? EntityMetaout0 : EntityMetaout0_2;
      meta_info = &m_metaout0_info;
      break;
    case P1_BUF_META_OUT_1:
      entity = (out_idx == 0) ? EntityMetaout1 : EntityMetaout1_2;
      meta_info = &m_metaout1_info;
      break;
    case P1_BUF_META_OUT_2:
      entity = (out_idx == 0) ? EntityMetaout2 : EntityMetaout2_2;
      meta_info = &m_metaout2_info;
      break;
    default:
      break;
  }

  status = VideoNodeSetupBuffers(entity, memory_type);
  if (status != 0) {
    return -1;
  }
  meta_info->memory_type = memory_type;

  return 0;
}

int TEST_P1::IMGOQueryCap(P1_BUF_TYPE buf_type) {
  int status = -1;
  int out_idx = 0;
  std::shared_ptr<MediaEntity> entity;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      out_idx = 0;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      out_idx = 1;
      break;
    default:
      break;
  }

  switch (buf_type) {
    case P1_BUF_IMGO_OUT:
      entity = (out_idx == 0) ? EntityIMGO : EntityIMGO_2;
      break;
    case P1_BUF_RRZO_OUT:
      entity = (out_idx == 0) ? EntityRRZO : EntityRRZO_2;
      break;
    case P1_BUF_YUVO_OUT:
      entity = (out_idx == 0) ? EntityYUVO : EntityYUVO_2;
      break;
    case P1_BUF_CRZO1_OUT:
      entity = (out_idx == 0) ? EntityCRZO1 : EntityCRZO1_2;
      break;
    case P1_BUF_CRZO2_OUT:
      entity = (out_idx == 0) ? EntityCRZO2 : EntityCRZO2_2;
      break;
    case P1_BUF_RSSO2_OUT:
      entity = (out_idx == 0) ? EntityRSSO2 : EntityRSSO2_2;
      break;
    default:
      break;
  }

  status = VideoNodeQueryCap(entity);
  if (status != 0) {
    return -1;
  }

  return 0;
}

int TEST_P1::IMGOQueryFormats(P1_BUF_TYPE buf_type) {
  int status = -1;
  int out_idx = 0;
  std::shared_ptr<MediaEntity> entity;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      out_idx = 0;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      out_idx = 1;
      break;
    default:
      break;
  }

  switch (buf_type) {
    case P1_BUF_IMGO_OUT:
      entity = (out_idx == 0) ? EntityIMGO : EntityIMGO_2;
      break;
    case P1_BUF_RRZO_OUT:
      entity = (out_idx == 0) ? EntityRRZO : EntityRRZO_2;
      break;
    case P1_BUF_YUVO_OUT:
      entity = (out_idx == 0) ? EntityYUVO : EntityYUVO_2;
      break;
    case P1_BUF_CRZO1_OUT:
      entity = (out_idx == 0) ? EntityCRZO1 : EntityCRZO1_2;
      break;
    case P1_BUF_CRZO2_OUT:
      entity = (out_idx == 0) ? EntityCRZO2 : EntityCRZO2_2;
      break;
    case P1_BUF_RSSO2_OUT:
      entity = (out_idx == 0) ? EntityRSSO2 : EntityRSSO2_2;
      break;
    default:
      break;
  }

  status = VideoNodeQueryFormats(entity);
  if (status != 0) {
    return -1;
  }

  return 0;
}

int TEST_P1::IMGOSetFormat(P1_BUF_TYPE buf_type, struct p1VideoNodeInfo& info) {
  int status = -1;
  int planeinx = 0;
  int out_idx = 0;
  std::shared_ptr<MediaEntity> entity;
  V4L2Format* fmt;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      out_idx = 0;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      out_idx = 1;
      break;
    default:
      break;
  }

  switch (buf_type) {
    case P1_BUF_IMGO_OUT:
      entity = (out_idx == 0) ? EntityIMGO : EntityIMGO_2;
      fmt = &IMGO_fmt[out_idx];
      break;
    case P1_BUF_RRZO_OUT:
      entity = (out_idx == 0) ? EntityRRZO : EntityRRZO_2;
      fmt = &RRZO_fmt[out_idx];
      break;
    case P1_BUF_YUVO_OUT:
      entity = (out_idx == 0) ? EntityYUVO : EntityYUVO_2;
      fmt = &YUVO_fmt[out_idx];
      break;
    case P1_BUF_CRZO1_OUT:
      entity = (out_idx == 0) ? EntityCRZO1 : EntityCRZO1_2;
      fmt = &CRZO1_fmt[out_idx];
      break;
    case P1_BUF_CRZO2_OUT:
      entity = (out_idx == 0) ? EntityCRZO2 : EntityCRZO2_2;
      fmt = &CRZO2_fmt[out_idx];
      break;
    case P1_BUF_RSSO2_OUT:
      entity = (out_idx == 0) ? EntityRSSO2 : EntityRSSO2_2;
      fmt = &RSSO2_fmt[out_idx];
      break;
    default:
      break;
  }

  fmt->SetType(VideoNodeGetBufType(entity));
  fmt->SetPixelFormat(info.pixelformat);
  fmt->SetWidth(info.width);
  fmt->SetHeight(info.height);
  fmt->SetBytesPerLine(info.width, planeinx);
  fmt->SetSizeImage(info.width * info.height, planeinx);
  if (info.request_fd > 0)
    fmt->SetRequestFd(info.request_fd);

  status = VideoNodeSetFormat(entity, *fmt);
  if (status != 0) {
    return -1;
  }

  return 0;
}

int TEST_P1::ImgSetCrop(P1_BUF_TYPE buf_type, struct p1VideoNodeInfo& info) {
  LOGD("%s", __FUNCTION__);
  int status = -1;
  std::shared_ptr<MediaEntity> entity;
  struct v4l2_selection crop;
  int out_idx = 0;
  int buffer_idx = 0;
  int requestFd = 0;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      out_idx = 0;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      out_idx = 1;
      break;
    default:
      break;
  }

  switch (buf_type) {
    case P1_BUF_IMGO_OUT:
      entity = (out_idx == 0) ? EntityIMGO : EntityIMGO_2;
      break;
    case P1_BUF_RRZO_OUT:
      entity = (out_idx == 0) ? EntityRRZO : EntityRRZO_2;
      break;
    case P1_BUF_YUVO_OUT:
      entity = (out_idx == 0) ? EntityYUVO : EntityYUVO_2;
      break;
    case P1_BUF_CRZO1_OUT:
      entity = (out_idx == 0) ? EntityCRZO1 : EntityCRZO1_2;
      break;
    case P1_BUF_CRZO2_OUT:
      entity = (out_idx == 0) ? EntityCRZO2 : EntityCRZO2_2;
      break;
    case P1_BUF_RSSO2_OUT:
      entity = (out_idx == 0) ? EntityRSSO2 : EntityRSSO2_2;
      break;
    default:
      break;
  }

  if (p_requestfd_pool) {
    buffer_idx = p_requestfd_pool->requestFD_index;
    requestFd = RequestFD(buffer_idx);
    if (!(IsRequestFDAvailable())) {
      EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
          << "ImgSetCrop failed, FD : " << requestFd << " is not available";
      return -1;
    }
  }

  crop.r.left = info.crop.left;
  crop.r.top = info.crop.top;
  crop.r.width = info.crop.width;
  crop.r.height = info.crop.height;
  if (requestFd > 0)
    crop.reserved[0] = requestFd;
  status = VideoNodeSetCrop(entity, crop);
  if (status != 0) {
    return -1;
  }

  return status;
}

int TEST_P1::IMGOSetupBuffers(P1_BUF_TYPE buf_type,
                              enum v4l2_memory memory_type) {
  int status = -1;
  int planeinx = 0;
  int out_idx = 0;
  p1VideoNodeInfo* image_info;
  std::shared_ptr<MediaEntity> entity;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      out_idx = 0;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      out_idx = 1;
      break;
    default:
      break;
  }

  switch (buf_type) {
    case P1_BUF_IMGO_OUT:
      entity = (out_idx == 0) ? EntityIMGO : EntityIMGO_2;
      image_info = &m_IMGO_info;
      break;
    case P1_BUF_RRZO_OUT:
      entity = (out_idx == 0) ? EntityRRZO : EntityRRZO_2;
      image_info = &m_RRZO_info;
      break;
    case P1_BUF_YUVO_OUT:
      entity = (out_idx == 0) ? EntityYUVO : EntityYUVO_2;
      image_info = &m_YUVO_info;
      break;
    case P1_BUF_CRZO1_OUT:
      entity = (out_idx == 0) ? EntityCRZO1 : EntityCRZO1_2;
      image_info = &m_CRZO1_info;
      break;
    case P1_BUF_CRZO2_OUT:
      entity = (out_idx == 0) ? EntityCRZO2 : EntityCRZO2_2;
      image_info = &m_CRZO2_info;
      break;
    case P1_BUF_RSSO2_OUT:
      entity = (out_idx == 0) ? EntityRSSO2 : EntityRSSO2_2;
      image_info = &m_RSSO2_info;
      break;
    default:
      break;
  }

  status = VideoNodeSetupBuffers(entity, memory_type);
  if (status != 0) {
    return -1;
  }
  image_info->memory_type = memory_type;

  return 0;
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
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    return status;
  }

  LOGD("%s : set format code: %d, %d x %d", __FUNCTION__, Format.format.code,
       Format.format.width, Format.format.height);

  return 0;
}

int TEST_P1::SetSensorFormat(struct v4l2_subdev_format& Format,
                             std::shared_ptr<MediaEntity> entity) {
  int status;

  if (entity == NULL) {
    LOGD("%s : EntitySensor == NULL", __FUNCTION__);
    return -1;
  }

  status = SetSubdevFormat(entity, Format);
  if (status != 0) {
    return -1;
  }
  return 0;
}

int TEST_P1::SetSensorFormat(struct v4l2_subdev_format& Format) {
  std::shared_ptr<MediaEntity> entitysensor1 = NULL;
  std::shared_ptr<MediaEntity> entitysensor2 = NULL;
  int status;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
      entitysensor1 = EntitySensor;
      break;
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      entitysensor1 = EntitySensor2;
      break;
    default:
      break;
  }

  if (entitysensor1 == NULL) {
    LOGD("%s : EntitySensor == NULL", __FUNCTION__);
    return -1;
  }

  status = SetSubdevFormat(entitysensor1, Format);
  if (status != 0) {
    return -1;
  }
  status = SubVideoNodeEnumSetFrameIntervals(entitysensor1, Format);
  if (status != 0) {
    return -1;
  }
  if (entitysensor2 != NULL) {
    status = SetSubdevFormat(entitysensor2, Format);
    if (status != 0) {
      return -1;
    }
  }
  return 0;
}

int TEST_P1::SetSenifFormat(struct v4l2_subdev_format& Format,
                            std::shared_ptr<MediaEntity> entity) {
  int status;

  status = SetSubdevFormat(entity, Format);
  if (status != 0) {
    return -1;
  }
  return 0;
}

int TEST_P1::SetSenifFormat(struct v4l2_subdev_format& Format) {
  std::shared_ptr<MediaEntity> entitysenIf1 = NULL;
  std::shared_ptr<MediaEntity> entitysenIf2 = NULL;
  int status;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
      entitysenIf1 = EntitySenIf;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      entitysenIf1 = EntitySenIf2;
      break;
    default:
      break;
  }

  if (entitysenIf1 == NULL) {
    LOGD("%s : EntitySenIf == NULL", __FUNCTION__);
    return -1;
  }

  status = SetSubdevFormat(entitysenIf1, Format);
  if (status != 0) {
    return -1;
  }
  if (entitysenIf2 != NULL) {
    status = SetSubdevFormat(entitysenIf2, Format);
    if (status != 0) {
      return -1;
    }
  }
  return 0;
}

int TEST_P1::SetProcEgnFormat(struct v4l2_subdev_format& Format) {
  std::shared_ptr<MediaEntity> entityhub1 = NULL;
  std::shared_ptr<MediaEntity> entityhub2 = NULL;
  int status;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      entityhub1 = Entityhub;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      entityhub1 = Entityhub2;
      break;
    default:
      break;
  }

  if (entityhub1 == NULL) {
    LOGD("%s : Entityhub == NULL", __FUNCTION__);
    return -1;
  }

  status = SetSubdevFormat(entityhub1, Format);
  if (status != 0) {
    return -1;
  } else {
  }
  if (entityhub2 != NULL) {
    status = SetSubdevFormat(entityhub2, Format);
    if (status != 0) {
      return -1;
    }
  }
  return 0;
}

int TEST_P1::GetProcEgnFormat(struct v4l2_subdev_format& Format) {
  std::shared_ptr<MediaEntity> entityhub1 = NULL;
  std::shared_ptr<MediaEntity> entityhub2 = NULL;
  int status;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      entityhub1 = Entityhub;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      entityhub1 = Entityhub2;
      break;
    default:
      break;
  }

  if (entityhub1 == NULL) {
    LOGD("%s : Entityhub == NULL", __FUNCTION__);
    return -1;
  }

  status = SubVideoNodeGetFormat(entityhub1, Format);
  if (status != 0) {
    return -1;
  }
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
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
        << "SetSenifControl failed, FD : " << requestFd << " is not available";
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

int TEST_P1::SetSensorControl(int control_id, int control_value) {
  std::shared_ptr<MediaEntity> entitysensor1 = NULL;
  int status;
  int requestFd = 0;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
      entitysensor1 = EntitySensor;
      break;
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      entitysensor1 = EntitySensor2;
      break;
    default:
      break;
  }

  requestFd =
      p_requestfd_pool->requestFDs[p_requestfd_pool->requestFD_index].FD;
  // requestFd = 0;

  if (!(IsRequestFDAvailable())) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
        << "SetSenifControl failed, FD : " << requestFd << " is not available";
    return -1;
  }

  status = SubVideoNodeSetControl(entitysensor1, control_id, control_value,
                                  requestFd);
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

/**
 *SetSenifControl:
 *    It is a workaround.
 *    so far, the sensor V4L2 subdevice is not ready yet.
 *    It must set control "V4L2_CID_TEST_PATTERN" with value 1
 *    to senif V4L2 subdevice, before Stream on.
 */
int TEST_P1::SetSenifControl(int control_id, int control_value) {
  std::shared_ptr<MediaEntity> entitysenIf1 = NULL;
  struct v4l2_control control;
  int status;
  int requestFd = 0;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
      entitysenIf1 = EntitySenIf;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
      entitysenIf1 = EntitySenIf2;
      break;
    default:
      break;
  }

  status = SubVideoNodeSetControl(entitysenIf1, control_id, control_value,
                                  requestFd);
  if (status != 0) {
    return -1;
  }
  LOGD("%s : set control %d with value %d", __FUNCTION__, control_id,
       control_value);

  return 0;
}

int TEST_P1::GetMediaTopology() {
  int index;
  int status;
  int mdev_index;
  int entitynum;
  string str, str2;
  map<int, string> mapEntity;
  std::map<int, string>::iterator itEntities;
  std::shared_ptr<MtkMediaController> mediaController;
  vector<media_entity_desc> entitydesc_vec;

  struct media_v2_link* mediaLinks;
  struct media_v2_pad* mediaPads;
  struct media_v2_entity* mediaEntities;
  struct media_entity_desc entitydesc;

  status = m_mtklibv4l2inst->openMediaDevice(mdev_index, m_mdevtag, m_enflags);

  status = m_mtklibv4l2inst->getMediaTopology(mdev_index, m_mdevtopology);
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    return status;
  }

  // return status;
  LOGC("%s : \n", __FUNCTION__);
  LOGC(">>Topology_version : %llu \n", m_mdevtopology.topology_version);
  LOGC(">>Num_entities : %u \n", m_mdevtopology.num_entities);
  LOGC(">>Num_interfaces : %u \n", m_mdevtopology.num_interfaces);
  LOGC(">>Num_pads : %u \n", m_mdevtopology.num_pads);
  LOGC(">>Num_links : %u \n", m_mdevtopology.num_links);

  if (m_mdevtopology.ptr_entities == NULL) {
    LOGD("m_mdevtopology.ptr_entities is NULL");
    goto Pads;
  }
  mediaEntities =
      reinterpret_cast<struct media_v2_entity*>(m_mdevtopology.ptr_entities);

  for (unsigned int i = 0; i < m_mdevtopology.num_entities; ++i) {
    LOGC("Entity name: %s id: %u \n", mediaEntities[i].name,
         mediaEntities[i].id);
    str = mediaEntities[i].name;
    mapEntity.insert(
        std::make_pair(mediaEntities[i].id, mediaEntities[i].name));
  }

Pads:
  if (m_mdevtopology.ptr_pads == NULL) {
    LOGD("m_mdevtopology.ptr_pads is NULL");
    goto Links;
  }
  mediaPads = reinterpret_cast<struct media_v2_pad*>(m_mdevtopology.ptr_pads);

  for (unsigned int i = 0; i < m_mdevtopology.num_pads; ++i) {
    itEntities = mapEntity.find(mediaPads[i].entity_id);
    if (itEntities != mapEntity.end()) {
      str = itEntities->second;
    }
    LOGC("Entity name: %s Pad id %u \n", str.c_str(), mediaPads[i].entity_id);
  }
Links:

  if (m_mdevtopology.ptr_links == NULL) {
    LOGD("m_mdevtopology.ptr_links is NULL");
    goto test;
  }
  mediaLinks =
      reinterpret_cast<struct media_v2_link*>(m_mdevtopology.ptr_links);

  for (unsigned int i = 0; i < m_mdevtopology.num_links; ++i) {
    /*
     * Skip links between entities and interfaces: we only care
     * about pad-2-pad links here.
     */
    if ((mediaLinks[i].flags & MEDIA_LNK_FL_LINK_TYPE) ==
        MEDIA_LNK_FL_INTERFACE_LINK)
      continue;
    /* Store references to source and sink pads in the link. */
    if ((mediaLinks[i].flags & MEDIA_LNK_FL_IMMUTABLE) ==
        MEDIA_LNK_FL_IMMUTABLE) {
      str = str.assign("IMMUTABLE", 0, 9);
    } else if ((mediaLinks[i].flags & MEDIA_LNK_FL_ENABLED) ==
               MEDIA_LNK_FL_ENABLED) {
      str = str.assign("ENABLED", 0, 7);
    } else {
      str = str.assign("DISABLED", 0, 8);
    }
    LOGC("Link_id %u, between source pad id %u and sink pad id %u,(%s)\n",
         mediaLinks[i].id, mediaLinks[i].source_id, mediaLinks[i].sink_id,
         str.c_str());
  }

  return status;

test:
  LOGC("\nDetails :");

  entitydesc = {};
  entitydesc.id = 0;
  entitynum = 0;
  for (int i = 0;; i++) {
    status = m_mtklibv4l2inst->enumEntities(mdev_index, entitydesc);
    if (status != (int32_t)EV4L2Api::NO_ERROR) {
      LOGD("[%s] %d media entities found", __FUNCTION__, i);
      break;
    }
    mapEntity.insert(std::make_pair(entitydesc.id, entitydesc.name));
    entitydesc_vec.push_back(entitydesc);
    entitynum++;
  }

  for (int i = 0; i < entitydesc_vec.size(); i++) {
    struct media_links_enum linksEnum;
    struct media_pad_desc* pads = nullptr;
    struct media_link_desc* links = nullptr;

    if (entitydesc_vec[i].links > 0) {
      links = new struct media_link_desc[entitydesc_vec[i].links];
      memset(links, 0, sizeof(media_link_desc) * entitydesc_vec[i].links);
    }

    if (entitydesc_vec[i].pads > 0) {
      pads = new struct media_pad_desc[entitydesc_vec[i].pads];
      memset(pads, 0, sizeof(media_pad_desc) * entitydesc_vec[i].pads);
    }

    LOGC("\n>>Entity name [%s], ID [%d], %u pads, %u links. \n",
         entitydesc_vec[i].name, entitydesc_vec[i].id, entitydesc_vec[i].pads,
         entitydesc_vec[i].links);

    linksEnum.entity = entitydesc_vec[i].id;
    linksEnum.pads = pads;
    linksEnum.links = links;
    status = m_mtklibv4l2inst->enumLinks(mdev_index, linksEnum);

    if (entitydesc_vec[i].pads > 0) {
      for (int j = 0; j < entitydesc_vec[i].pads; j++) {
        // entity->getPadDesc(pad, j);
        if ((linksEnum.pads[j].flags & MEDIA_PAD_FL_SINK) ==
            MEDIA_PAD_FL_SINK) {
          str = str.assign("SINK  ", 0, 6);
        } else {
          str = str.assign("SOURCE", 0, 6);
        }
        LOGC(">>>>(%s) Pad ID %u \n", str.c_str(), linksEnum.pads[j].index);
      }
    }

    if (entitydesc_vec[i].links > 0) {
      for (int j = 0; j < entitydesc_vec[i].links; j++) {
        if ((linksEnum.links[j].flags & MEDIA_LNK_FL_IMMUTABLE) ==
            MEDIA_LNK_FL_IMMUTABLE) {
          str = str.assign("IMMUTABLE", 0, 9);
        } else if ((linksEnum.links[j].flags & MEDIA_LNK_FL_ENABLED) ==
                   MEDIA_LNK_FL_ENABLED) {
          str = str.assign("ENABLED  ", 0, 9);
        } else {
          str = str.assign("DISABLED ", 0, 9);
        }

        itEntities = mapEntity.find(linksEnum.links[j].sink.entity);
        if (itEntities != mapEntity.end()) {
          str2 = itEntities->second;
        }

        LOGC(
            ">>>>(%s) Link : source Pad => [%s]:Pad ID[%d], sink Pad "
            "=>[%s]:Pad ID[%d] \n",
            str.c_str(), entitydesc_vec[i].name,
            linksEnum.links[j].source.index, str2.c_str(),
            linksEnum.links[j].sink.index);
      }
    }
  }
  LOGC("Fin. \n");
  return status;
}

int TEST_P1::SetupTopology() {
  mdev_index = m_mtklibv4l2inst->openAndsetupAllLinks(m_mdevtag, m_mediaEntity,
                                                      m_enflags);
  if (mdev_index < 0) {
    EXPECT_GT(mdev_index, 0) << "m_mtklibv4l2inst->openAndsetupAllLinks()";
    LOGE("openAndsetupAllLinks Error");
    return mdev_index;
  }

  LOGD("mediaEntity size %d", m_mediaEntity.size());
  for (int i = 0; i < m_mediaEntity.size(); i++) {
    const char* name = m_mediaEntity[i]->getName();
    if (strcmp(name, VIDEO_DEVICE_SENSOR_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_SENSOR_NAME);
      EntitySensor = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_SENIF_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_SENIF_NAME);
      EntitySenIf = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAIN_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAIN_NAME);
      EntityMetain = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAOUT0_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAOUT0_NAME);
      EntityMetaout0 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAOUT1_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAOUT1_NAME);
      EntityMetaout1 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAOUT2_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAOUT2_NAME);
      EntityMetaout2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_IMGO_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_IMGO_NAME);
      EntityIMGO = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_RRZO_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_RRZO_NAME);
      EntityRRZO = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_YUVO_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_YUVO_NAME);
      EntityYUVO = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_CRZO1_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_CRZO1_NAME);
      EntityCRZO1 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_CRZO2_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_CRZO2_NAME);
      EntityCRZO2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_RSSO2_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_RSSO2_NAME);
      EntityRSSO2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_HUB_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_HUB_NAME);
      Entityhub = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_SENSOR_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_SENSOR_NAME2);
      EntitySensor2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_SENIF_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_SENIF_NAME2);
      EntitySenIf2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAIN_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAIN_NAME2);
      EntityMetain2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAOUT0_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAOUT0_NAME2);
      EntityMetaout0_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAOUT1_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAOUT1_NAME2);
      EntityMetaout1_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAOUT2_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAOUT2_NAME2);
      EntityMetaout2_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_IMGO_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_IMGO_NAME2);
      EntityIMGO_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_RRZO_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_RRZO_NAME2);
      EntityRRZO_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_YUVO_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_YUVO_NAME2);
      EntityYUVO_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_CRZO1_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_CRZO1_NAME2);
      EntityCRZO1_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_CRZO2_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_CRZO2_NAME2);
      EntityCRZO2_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_RSSO2_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_RSSO2_NAME2);
      EntityRSSO2_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_HUB_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_HUB_NAME2);
      Entityhub2 = m_mediaEntity[i];
    }
  }
  return mdev_index;
}

int TEST_P1::GetMediaEntities() {
  mdev_index = m_mtklibv4l2inst->openAndgetMediaEntities(
      m_mdevtag, m_mediaEntity, m_enflags);
  if (mdev_index < 0) {
    EXPECT_GT(mdev_index, 0) << "m_mtklibv4l2inst->openAndgetMediaEntities()";
    LOGE("openAndgetMediaEntities Error");
    return mdev_index;
  }

  LOGD("mediaEntity size %d", m_mediaEntity.size());
  for (int i = 0; i < m_mediaEntity.size(); i++) {
    const char* name = m_mediaEntity[i]->getName();
    if (strcmp(name, VIDEO_DEVICE_SENSOR_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_SENSOR_NAME);
      EntitySensor = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_SENIF_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_SENIF_NAME);
      EntitySenIf = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAIN_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAIN_NAME);
      EntityMetain = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAOUT0_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAOUT0_NAME);
      EntityMetaout0 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAOUT1_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAOUT1_NAME);
      EntityMetaout1 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAOUT2_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAOUT2_NAME);
      EntityMetaout2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_IMGO_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_IMGO_NAME);
      EntityIMGO = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_RRZO_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_RRZO_NAME);
      EntityRRZO = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_YUVO_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_YUVO_NAME);
      EntityYUVO = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_CRZO1_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_CRZO1_NAME);
      EntityCRZO1 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_CRZO2_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_CRZO2_NAME);
      EntityCRZO2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_RSSO2_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_RSSO2_NAME);
      EntityRSSO2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_HUB_NAME) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_HUB_NAME);
      Entityhub = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_SENSOR_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_SENSOR_NAME2);
      EntitySensor2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_SENIF_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_SENIF_NAME2);
      EntitySenIf2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAIN_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAIN_NAME2);
      EntityMetain2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAOUT0_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAOUT0_NAME2);
      EntityMetaout0_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAOUT1_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAOUT1_NAME2);
      EntityMetaout1_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_METAOUT2_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_METAOUT2_NAME2);
      EntityMetaout2_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_IMGO_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_IMGO_NAME2);
      EntityIMGO_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_RRZO_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_RRZO_NAME2);
      EntityRRZO_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_YUVO_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_YUVO_NAME2);
      EntityYUVO_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_CRZO1_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_CRZO1_NAME2);
      EntityCRZO1_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_CRZO2_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_CRZO2_NAME2);
      EntityCRZO2_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_RSSO2_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_RSSO2_NAME2);
      EntityRSSO2_2 = m_mediaEntity[i];
    } else if (strcmp(name, VIDEO_DEVICE_HUB_NAME2) == 0) {
      LOGD("@mediaEntity name %s", VIDEO_DEVICE_HUB_NAME2);
      Entityhub2 = m_mediaEntity[i];
    }
  }
  return mdev_index;
}

int TEST_P1::SetupLinks(bool store_only) {
  int status;
  status = m_mtklibv4l2inst->setupLinks(mdev_index, store_only);
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
        << "m_mtklibv4l2inst->setupLinks()";
    LOGE("setupLinks Error");
    return status;
  }

  return status;
}

#if 1
int TEST_P1::EnableLink(const char* src_name, const char* sink_name) {
  int status = (int32_t)EV4L2Api::NO_ERROR;

  status = m_mtklibv4l2inst->enableLink(mdev_index, DYNAMIC_LINK_BYVIDEONAME,
                                        src_name, sink_name);
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    LOGE("enableLink Error %s->%s", src_name, sink_name);
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
        << "m_mtklibv4l2inst->enableLink()";
    return status;
  }

  return status;
}
#endif

int TEST_P1::DisableLink(const char* src_name, const char* sink_name) {
  int status;
  status = m_mtklibv4l2inst->disableLink(mdev_index, DYNAMIC_LINK_BYVIDEONAME,
                                         src_name, sink_name);
  if (status != (int32_t)EV4L2Api::NO_ERROR) {
    EXPECT_EQ(status, (int32_t)EV4L2Api::NO_ERROR)
        << "m_mtklibv4l2inst->disableLink()";
    LOGE("disableLink Error");
    return status;
  }

  return status;
}

int TEST_P1::CloseMediadev() {
  int status;
  status = m_mtklibv4l2inst->resetAllLinks();
  if (status != (int32_t)EV4L2Api::NO_ERROR)
    LOGE("resetAllLinks Error");

  status = m_mtklibv4l2inst->closeMediaDevice();
  if (status != (int32_t)EV4L2Api::NO_ERROR)
    LOGE("closeMediaDevice Error");

  return status;
}

int TEST_P1::ResetMediadev() {
  int status;
  status = m_mtklibv4l2inst->resetAllLinks();
  if (status != (int32_t)EV4L2Api::NO_ERROR)
    LOGE("resetAllLinks Error");

  return status;
}

std::shared_ptr<MediaEntity> TEST_P1::GetSensor1() {
  return EntitySensor;
}

std::shared_ptr<MediaEntity> TEST_P1::GetSensor2() {
  return EntitySensor2;
}

std::shared_ptr<MediaEntity> TEST_P1::GetSeninf1() {
  return EntitySenIf;
}

std::shared_ptr<MediaEntity> TEST_P1::GetSeninf2() {
  return EntitySenIf2;
}

int TEST_P1::InitIonBuffer() {
  int* fd;
  int ionfd, heap_cnt, buffer_fd;
  int i, ret;
  struct ion_heap_data*
      heap_data; /* include by ion_4.12.h or linux/ion_4.19.h */

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      fd = &ionDrv[0];
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      fd = &ionDrv[1];
      break;
    default:
      break;
  }

  *fd = ion_open();
  if (*fd < 0)
    return *fd;

  /* query the number of heaps ion driver can support */
  ionfd = *fd;
  ret = ion_query_heap_cnt(ionfd, &heap_cnt);
  if (ret < 0) {
    close(ionfd);
    LOGE("ion_query_heap_cnt Failed\n");
    return -1;
  }

  heap_data =
      reinterpret_cast<ion_heap_data*>(malloc(heap_cnt * sizeof(*heap_data)));
  ret = ion_query_get_heaps(ionfd, heap_cnt, heap_data);
  if (ret < 0) {
    LOGE("ion_query_get_heaps Failed\n");
    goto err_query;
  }

  for (i = 0; i < heap_cnt; i++) {
    if (strcmp(heap_data[i].name, "ion_system_heap") == 0) {
      ion_heap_id = heap_data[i].heap_id;
      LOGD("ion heap id:%d\n", ion_heap_id);
      break;
    }
  }

  if (i >= heap_cnt) {
    LOGE("get_ion_heap_id Failed\n");
    goto err_query;
  }

err_query:
  free(heap_data);

  return 0;
}

void TEST_P1::UnInitIonBuffer() {
  int* fd;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      fd = &ionDrv[0];
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      fd = &ionDrv[1];
      break;
    default:
      break;
  }

  ion_close(*fd);
}

/* each of "m_num_buffers" buffers */
int TEST_P1::AllocateIonBuffers(P1_BUF_TYPE buf_type, unsigned int size) {
  vector<int>* dma_fd;
  vector<void*>* dma_va = NULL;
  int ionFd;
  int out_idx = 0;
  int handle_fd = -1;
  int i;
  int ret;
  unsigned char* ptr = NULL;
  int prot = PROT_READ | PROT_WRITE;
  int map_flags = MAP_SHARED;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      out_idx = 0;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      out_idx = 1;
      break;
    default:
      break;
  }

  switch (buf_type) {
    case P1_BUF_IMGO_OUT:
      dma_fd = &imgo_dma_fd[out_idx];
      dma_va = &IMGO_mapped[out_idx];
      break;

    case P1_BUF_RRZO_OUT:
      dma_fd = &rrzo_dma_fd[out_idx];
      dma_va = &RRZO_mapped[out_idx];
      break;
    case P1_BUF_YUVO_OUT:
      dma_fd = &yuvo_dma_fd[out_idx];
      dma_va = &YUVO_mapped[out_idx];
      break;
    case P1_BUF_CRZO1_OUT:
      dma_fd = &crzo1_dma_fd[out_idx];
      dma_va = &CRZO1_mapped[out_idx];
      break;
    case P1_BUF_CRZO2_OUT:
      dma_fd = &crzo2_dma_fd[out_idx];
      dma_va = &CRZO2_mapped[out_idx];
      break;
    case P1_BUF_RSSO2_OUT:
      dma_fd = &rsso2_dma_fd[out_idx];
      dma_va = &RSSO2_mapped[out_idx];
      break;
    case P1_BUF_META_IN:
      dma_fd = &metain_dma_fd[out_idx];
      dma_va = &metain_mapped[out_idx];
      break;
    case P1_BUF_META_OUT_0:
      dma_fd = &metaout0_dma_fd[out_idx];
      dma_va = &metaout0_mapped[out_idx];
      break;
    case P1_BUF_META_OUT_1:
      dma_fd = &metaout1_dma_fd[out_idx];
      dma_va = &metaout1_mapped[out_idx];
      break;
    case P1_BUF_META_OUT_2:
      dma_fd = &metaout2_dma_fd[out_idx];
      dma_va = &metaout2_mapped[out_idx];
      break;
    default:
      break;
  }

  ionFd = ionDrv[out_idx];

  for (i = 0; i < m_num_buffers; i++) {
    /* int ion_alloc_fd(int fd, size_t len, size_t align, unsigned int
     * heap_mask, unsigned int flags, int* handle_fd) */
    // int ion_prot_flags = pInfo->useNoncache ? 0 : (ION_FLAG_CACHED |
    // ION_FLAG_CACHED_NEEDS_SYNC); ret = ion_alloc_fd(ionFd, size, 0,
    // 1<<ion_heap_id, 0, &handle_fd);
    ret = ion_alloc_fd(ionFd, size, 16, 1 << ion_heap_id, 0, &handle_fd);
    if (ret < 0) {
      LOGE("ion_alloc_fd fail:%d heap_id_mask:%d\n", ret, 1 << ion_heap_id);
      return ret;
    }
    ptr = (unsigned char*)mmap(NULL, size, prot, map_flags, handle_fd, 0);
    if (ptr == MAP_FAILED) {
      LOGE("mmap failed: %s", strerror(errno));
      return -errno;
    }
    dma_fd->push_back(handle_fd);
    dma_va->push_back(reinterpret_cast<void*>(ptr));
    LOGD("ion_alloc_fd: buf_type:%d handle_fd:%d va:0x%x\n", buf_type,
         handle_fd, ptr);
  }

  return 0;
}

int TEST_P1::FreeIonBuffers(P1_BUF_TYPE buf_type, unsigned int size) {
  int status = -1;
  vector<void*>* dma_va = NULL;
  int out_idx = 0;
  int i;

  switch (m_mdevtag) {
    case MEDIA_CONTROLLER_P1_OUT1:
    case MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1:
    case MEDIA_CONTROLLER_P1_OUT1_SENSOR:
    case MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1:
      out_idx = 0;
      break;
    case MEDIA_CONTROLLER_P1_OUT2:
    case MEDIA_CONTROLLER_P1_OUT2_SENSOR:
      out_idx = 1;
      break;
    default:
      break;
  }

  switch (buf_type) {
    case P1_BUF_IMGO_OUT:
      dma_va = &IMGO_mapped[out_idx];
      break;
    case P1_BUF_RRZO_OUT:
      dma_va = &RRZO_mapped[out_idx];
      break;
    case P1_BUF_YUVO_OUT:
      dma_va = &YUVO_mapped[out_idx];
      break;
    case P1_BUF_CRZO1_OUT:
      dma_va = &CRZO1_mapped[out_idx];
      break;
    case P1_BUF_CRZO2_OUT:
      dma_va = &CRZO2_mapped[out_idx];
      break;
    case P1_BUF_RSSO2_OUT:
      dma_va = &RSSO2_mapped[out_idx];
      break;
    case P1_BUF_META_IN:
      dma_va = &metain_mapped[out_idx];
      break;
    case P1_BUF_META_OUT_0:
      dma_va = &metaout0_mapped[out_idx];
      break;
    case P1_BUF_META_OUT_1:
      dma_va = &metaout1_mapped[out_idx];
      break;
    case P1_BUF_META_OUT_2:
      dma_va = &metaout2_mapped[out_idx];
      break;
    default:
      break;
  }
  // unmap meta buffer only
  for (i = 0; i < m_num_buffers; i++) {
    if ((*dma_va)[i] != NULL) {
      munmap((*dma_va)[i], size);
      LOGD("Free va:0%x\n", (*dma_va)[i]);
    }
  }
  return 0;
}

int TestInt(TEST_P1* pTEST_P1) {
  LOGD(
      "=============================== P1 start "
      "===============================\n");

  int status = 0;
  MtkCameraV4L2API* mtklibv4l2inst = new MtkCameraV4L2API();
  int ret = 0;
  char s[16];

  pTEST_P1->m_mtklibv4l2inst = mtklibv4l2inst;
  pTEST_P1->m_mediaEntity.clear();

  return 0;
}

int TestDeint(TEST_P1* pTEST_P1) {
  delete pTEST_P1->m_mtklibv4l2inst;
  pTEST_P1->m_mtklibv4l2inst = NULL;

  return 0;
}

TEST_F(P1Test, SingleStreamWithSensor1) {
  TEST_P1* pTEST1 = new TEST_P1();
  int ccd_loaded = pTEST1->Lunch_ccd();
  ASSERT_FALSE(ccd_loaded) << " CCD init failed";
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  pTEST1->enqueued_request_num = 0;
  int status = 0;
  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
    int imgo_w = pTEST1->testmdlSize().w;
    int imgo_h = pTEST1->testmdlSize().h;
    int rrzo_w = pTEST1->testmdlSize().w;
    int rrzo_h = pTEST1->testmdlSize().h;
    int sensor_code = 0x1001300f;
    struct v4l2_subdev_format Format;
    struct p1VideoNodeInfo IMGO_info;
    struct p1VideoNodeInfo RRZO_info;
    struct p1VideoNodeInfo MetaIn_info;
    struct p1VideoNodeInfo MetaOut0_info;
    struct p1VideoNodeInfo MetaOut1_info;
    struct p1VideoNodeInfo MetaOut2_info;
    pTEST1->m_mdevtag = MEDIA_CONTROLLER_P1_OUT1_SENSOR;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_enflags = META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |
                        META_OUT_2_EN | PACKED_BIN_EN;
    pTEST1->m_hasRRZO = (pTEST1->m_enflags & PACKED_BIN_EN);
    pTEST1->m_hasTuning = hasTuning(pTEST1->m_enflags);
    pTEST1->m_capture_num = 10;
    pTEST1->hasdumpbuf = 1;

    TestInt(pTEST1);
    media_index = pTEST1->SetupTopology();
    if (media_index < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST1->TimerStop();
      return;
    }
    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = 4000;
    Format.format.height = 3000;
    Format.format.code = sensor_code;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSensorFormat(Format);

    Format.pad = 0;
    pTEST1->SetSenifFormat(Format);
    Format.pad = 1;
    pTEST1->SetSenifFormat(Format);
    // setting raising clk first priority for resource control
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub,
                                   V4L2_CID_RESOURCE_PLAN_POLICY, 3, 0);  // RPQ
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub, V4L2_CID_BIN_LIMITATION,
                                   0, 0);
    pTEST1->SubVideoNodeSetControl(
        pTEST1->Entityhub, V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION, 1, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub, V4L2_CID_FRZ_LIMITATION,
                                   100, 0);
    Format.pad = 0;
    pTEST1->SetProcEgnFormat(Format);
    Format.pad = HUB_IMGO_PAD;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = imgo_w;
    Format.format.height = imgo_h;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetProcEgnFormat(Format);
    pTEST1->InitIonBuffer();
    // video device

    if (pTEST1->m_hasTuning) {
      MetaIn_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaIn_info.sizeimage = 48 * SZ_1K;
      MetaIn_info.pixelformat = V4L2_META_FMT_MTISP_PARAMS;

      MetaOut0_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut0_info.sizeimage = 12000 * SZ_1K;
      MetaOut0_info.pixelformat = V4L2_META_FMT_MTISP_3A;

      MetaOut1_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut1_info.sizeimage = 12000 * SZ_1K;
      MetaOut1_info.pixelformat = V4L2_META_FMT_MTISP_AF;

      MetaOut2_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut2_info.sizeimage = 12000 * SZ_1K;
      MetaOut2_info.pixelformat = V4L2_META_FMT_MTISP_LCS;

      pTEST1->AllocateIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
      pTEST1->MetaInConfig();

      pTEST1->MetaQueryCap(P1_BUF_META_IN);
      pTEST1->MetaQueryFormats(P1_BUF_META_IN);
      pTEST1->MetaSetFormat(P1_BUF_META_IN, MetaIn_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_0);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_0);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_0, MetaOut0_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_0, MetaOut0_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_1);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_1);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_1, MetaOut1_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_1, MetaOut1_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_2);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_2);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_2, MetaOut2_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_2, MetaOut2_info.memory_type);
    }
    IMGO_info.sizeimage = imgo_w * imgo_h * 3;
    pTEST1->AllocateIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    pTEST1->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST1->IMGOQueryFormats(P1_BUF_IMGO_OUT);

    IMGO_info.memory_type = V4L2_MEMORY_DMABUF;
    IMGO_info.width = imgo_w;
    IMGO_info.height = imgo_h;
    IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);
    if (pTEST1->m_hasRRZO) {
      RRZO_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RRZO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RRZO_OUT);

      RRZO_info.memory_type = V4L2_MEMORY_DMABUF;
      RRZO_info.width = rrzo_w;
      RRZO_info.height = rrzo_h;
      RRZO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10F;
      pTEST1->IMGOSetFormat(P1_BUF_RRZO_OUT, RRZO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info.memory_type);
    }
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent();
    pTEST1->VideoNodeSubscribeevent(pTEST1->Entityhub,
                                    V4L2_EVENT_REQUEST_DRAINED);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               64 + (640 / pTEST1->m_capture_num) * i);
      pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                               1000 + (2333 / pTEST1->m_capture_num) * i);
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->StreamOn();

    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST1->IMGOGrabFrame();
          pTEST1->ReInitRequestFD(buffer_index);
        } else {
          usleep(5000);
        }
      }
    });

    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent();
      pTEST1->VideoNodeDeqeventReqDrained(pTEST1->Entityhub);
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               64 + (640 / pTEST1->m_capture_num) * i);
      pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                               1000 + (2333 / pTEST1->m_capture_num) * i);
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff();
    if (pTEST1->m_hasTuning) {
      pTEST1->FreeIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
    }
    pTEST1->FreeIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    if (pTEST1->m_hasRRZO)
      pTEST1->FreeIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIonBuffer();
    TestDeint(pTEST1);
    pTEST1->TimerStop();
  });
  main.detach();
  pTEST1->SetTimerTimeout(12000);
  delete pTEST1;
  pTEST1 = NULL;
}
#if 0
TEST_F(P1Test, SingleStreamWithSensorDynamicSwitch1) {
    TEST_P1* pTEST1 = new TEST_P1();
    int ccd_loaded = pTEST1->Lunch_ccd();
    ASSERT_FALSE(ccd_loaded) <<" CCD init failed";
    pTEST1->timer_clear = false;
    pTEST1->test_is_running = true;
    pTEST1->enqueued_request_num = 0;
    int status = 0;
    std::thread main([=]() {
        int media_index;
        int requestfd_idx = 0;
        int sensor_w = 4000;
        int sensor_h = 3000;
        int sensor_code = 0x1001300f;
        int imgo_w = pTEST1->testmdlSize().w;
        int imgo_h = pTEST1->testmdlSize().h;
        int rrzo_w = pTEST1->testmdlSize().w;
        int rrzo_h = pTEST1->testmdlSize().h;
        int sensor2_w = 2880;
        int sensor2_h = 2156;
        int imgo2_w = pTEST1->testmdlSize().w;
        int imgo2_h = pTEST1->testmdlSize().h;
        int rrzo2_w = pTEST1->testmdlSize().w;
        int rrzo2_h = pTEST1->testmdlSize().h;
        struct v4l2_subdev_format Format;
        struct p1VideoNodeInfo IMGO_info;
        struct p1VideoNodeInfo RRZO_info;
        struct p1VideoNodeInfo MetaIn_info;
        struct p1VideoNodeInfo MetaOut0_info;
        struct p1VideoNodeInfo MetaOut1_info;
        struct p1VideoNodeInfo MetaOut2_info;
        bool link_change = false;

        pTEST1->m_mdevtag       =
            MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1;
        pTEST1->m_enflags        = META_IN_EN | META_OUT_0_EN |
                META_OUT_1_EN | META_OUT_2_EN | PACKED_BIN_EN;
        pTEST1->m_num_buffers   = 3;
        pTEST1->m_hasRRZO       = (pTEST1->m_enflags & PACKED_BIN_EN);;
        pTEST1->m_hasTuning     = hasTuning(pTEST1->m_enflags);
        pTEST1->m_capture_num   = 10;
        pTEST1->hasdumpbuf      = 1;

        TestInt(pTEST1);
        media_index = pTEST1->SetupTopology();
        if (media_index < 0) {
            pTEST1->CloseMediadev();
            TestDeint(pTEST1);
            pTEST1->TimerStop();
            return;
        }

        pTEST1->DisableLink(VIDEO_DEVICE_SENIF_NAME, VIDEO_DEVICE_HUB_NAME);
        pTEST1->DisableLink(VIDEO_DEVICE_SENIF_NAME2, VIDEO_DEVICE_HUB_NAME);
        pTEST1->EnableLink(VIDEO_DEVICE_SENIF_NAME, VIDEO_DEVICE_HUB_NAME);

        Format.pad = 0;
        Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
        Format.format.width = sensor_w;
        Format.format.height = sensor_h;
        Format.format.code = sensor_code;
        Format.format.field = V4L2_FIELD_NONE;
        pTEST1->SetSensorFormat(Format, pTEST1->GetSensor1());

        Format.pad           = 0;
        Format.which         = V4L2_SUBDEV_FORMAT_ACTIVE;
        pTEST1->SetSenifFormat(Format, pTEST1->GetSeninf1());
        Format.pad           = 1;
        Format.which         = V4L2_SUBDEV_FORMAT_ACTIVE;
        pTEST1->SetSenifFormat(Format, pTEST1->GetSeninf1());
        // setting raising clk first priority for resource control
        pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub,
            V4L2_CID_RESOURCE_PLAN_POLICY, 3, 0);
        pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub,
            V4L2_CID_BIN_LIMITATION, 0, 0);
        pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub,
            V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION, 1, 0);
        pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub,
            V4L2_CID_FRZ_LIMITATION, 100, 0);

        Format.pad           = 0;
        Format.which         = V4L2_SUBDEV_FORMAT_ACTIVE;
        pTEST1->SetProcEgnFormat(Format);
        Format.pad           = HUB_IMGO_PAD;
        Format.which         = V4L2_SUBDEV_FORMAT_ACTIVE;
        Format.format.width  = imgo_w;
        Format.format.height = imgo_h;
        Format.format.code   = MEDIA_BUS_FMT_SBGGR10_1X10;
        Format.format.field  = V4L2_FIELD_NONE;
        pTEST1->SetProcEgnFormat(Format);
        pTEST1->InitIonBuffer();
        // video device

        if (pTEST1->m_hasTuning) {
            MetaIn_info.memory_type      = V4L2_MEMORY_DMABUF;
            MetaIn_info.sizeimage = 48 * SZ_1K;
            MetaIn_info.pixelformat      = V4L2_META_FMT_MTISP_PARAMS;

            MetaOut0_info.memory_type      = V4L2_MEMORY_DMABUF;
            MetaOut0_info.sizeimage = 12000 * SZ_1K;
            MetaOut0_info.pixelformat      = V4L2_META_FMT_MTISP_3A;

            MetaOut1_info.memory_type      = V4L2_MEMORY_DMABUF;
            MetaOut1_info.sizeimage = 12000 * SZ_1K;
            MetaOut1_info.pixelformat      = V4L2_META_FMT_MTISP_AF;

            MetaOut2_info.memory_type     = V4L2_MEMORY_DMABUF;
            MetaOut2_info.sizeimage = 12000 * SZ_1K;
            MetaOut2_info.pixelformat     = V4L2_META_FMT_MTISP_LCS;

            pTEST1->AllocateIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
            pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_0,
                MetaOut0_info.sizeimage);
            pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_1,
                MetaOut1_info.sizeimage);
            pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_2,
                MetaOut2_info.sizeimage);
            pTEST1->MetaInConfig();

            pTEST1->MetaQueryCap(P1_BUF_META_IN);
            pTEST1->MetaQueryFormats(P1_BUF_META_IN);
            pTEST1->MetaSetFormat(P1_BUF_META_IN, MetaIn_info);
            pTEST1->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info.memory_type);

            pTEST1->MetaQueryCap(P1_BUF_META_OUT_0);
            pTEST1->MetaQueryFormats(P1_BUF_META_OUT_0);
            pTEST1->MetaSetFormat(P1_BUF_META_OUT_0, MetaOut0_info);
            pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_0,
                MetaOut0_info.memory_type);

            pTEST1->MetaQueryCap(P1_BUF_META_OUT_1);
            pTEST1->MetaQueryFormats(P1_BUF_META_OUT_1);
            pTEST1->MetaSetFormat(P1_BUF_META_OUT_1, MetaOut1_info);
            pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_1,
                MetaOut1_info.memory_type);

            pTEST1->MetaQueryCap(P1_BUF_META_OUT_2);
            pTEST1->MetaQueryFormats(P1_BUF_META_OUT_2);
            pTEST1->MetaSetFormat(P1_BUF_META_OUT_2, MetaOut2_info);
            pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_2,
                MetaOut2_info.memory_type);
        }
        IMGO_info.sizeimage = imgo_w * imgo_h * 3;
        pTEST1->AllocateIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
        pTEST1->IMGOQueryCap(P1_BUF_IMGO_OUT);
        pTEST1->IMGOQueryFormats(P1_BUF_IMGO_OUT);

        IMGO_info.memory_type      = V4L2_MEMORY_DMABUF;
        IMGO_info.width           = imgo_w;
        IMGO_info.height          = imgo_h;
        IMGO_info.pixelformat      = V4L2_PIX_FMT_MTISP_SBGGR10;
        pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
        pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);
        if (pTEST1->m_hasRRZO) {
            RRZO_info.sizeimage = rrzo_w * rrzo_h * 3;
            pTEST1->AllocateIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
            pTEST1->IMGOQueryCap(P1_BUF_RRZO_OUT);
            pTEST1->IMGOQueryFormats(P1_BUF_RRZO_OUT);

            RRZO_info.memory_type      = V4L2_MEMORY_DMABUF;
            RRZO_info.width           = rrzo_w;
            RRZO_info.height          = rrzo_h;
            RRZO_info.pixelformat      = V4L2_PIX_FMT_MTISP_SBGGR10F;
            pTEST1->IMGOSetFormat(P1_BUF_RRZO_OUT, RRZO_info);
            pTEST1->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info.memory_type);
        }
        pTEST1->AllocateRequestFDs();
        pTEST1->ProcEgnSubscribeEvent();
        pTEST1->VideoNodeSubscribeevent(pTEST1->Entityhub,
            V4L2_EVENT_REQUEST_DRAINED);
        for (int i = 0; i < pTEST1->m_num_buffers; i++) {
            pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                                64+(96/pTEST1->m_capture_num)*i,
                                pTEST1->GetSensor1());
            pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                                10000+(6550/pTEST1->m_capture_num)*i,
                                pTEST1->GetSensor1());
            pTEST1->IMGOPutFrame();
            pTEST1->QueueRequestFD();
        }

        pTEST1->StreamOn();

        std::thread capture([=]() {
            while (pTEST1->test_is_running ||
                     (pTEST1->enqueued_request_num > 0)) {
                if (pTEST1->enqueued_request_num > 0) {
                    int buffer_index;
                    buffer_index = pTEST1->IMGOGrabFrame();
                    pTEST1->ReInitRequestFD(buffer_index);
                } else {
                    usleep(5000);
                }
            }
        });

        for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
            pTEST1->ProcEgnDequeueEvent();
            pTEST1->VideoNodeDeqeventReqDrained(pTEST1->Entityhub);
            while (!(pTEST1->IsRequestFDAvailable())) {
                LOGD("request_fd is not available now");
                usleep(5000);
            }
            pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                                64+(96/pTEST1->m_capture_num)*i,
                                pTEST1->GetSensor1());
            pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                                10000+(6550/pTEST1->m_capture_num)*i,
                                pTEST1->GetSensor1());
            pTEST1->IMGOPutFrame();
            pTEST1->QueueRequestFD();
        }

        // change link here
        pTEST1->DisableLink(VIDEO_DEVICE_SENIF_NAME, VIDEO_DEVICE_HUB_NAME);
        pTEST1->EnableLink(VIDEO_DEVICE_SENIF_NAME2, VIDEO_DEVICE_HUB_NAME);
        link_change = true;

        Format.pad = 0;
        Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
        Format.format.width = sensor2_w;
        Format.format.height = sensor2_h;
        Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
        Format.format.field = V4L2_FIELD_NONE;
        pTEST1->SetSensorFormat(Format, pTEST1->GetSensor2());

        Format.pad           = 0;
        Format.which         = V4L2_SUBDEV_FORMAT_ACTIVE;
        pTEST1->SetSenifFormat(Format, pTEST1->GetSeninf2());
        Format.pad           = 1;
        Format.which         = V4L2_SUBDEV_FORMAT_ACTIVE;
        pTEST1->SetSenifFormat(Format, pTEST1->GetSeninf2());

        Format.pad           = 0;
        Format.which         = V4L2_SUBDEV_FORMAT_ACTIVE;
        pTEST1->SetProcEgnFormat(Format);
        Format.pad           = HUB_IMGO_PAD;
        Format.which         = V4L2_SUBDEV_FORMAT_ACTIVE;
        Format.format.width  = imgo2_w;
        Format.format.height = imgo2_h;
        Format.format.code   = MEDIA_BUS_FMT_SBGGR10_1X10;
        Format.format.field  = V4L2_FIELD_NONE;
        pTEST1->SetProcEgnFormat(Format);

        for (int i = 0; i < pTEST1->m_num_buffers; i++) {
            pTEST1->ProcEgnDequeueEvent();
            while (!(pTEST1->IsRequestFDAvailable())) {
                LOGD("request_fd is not available now");
                usleep(5000);
            }

            pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                                64+(96/pTEST1->m_capture_num)*i,
                                pTEST1->GetSensor2());
            pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                                10000+(6550/pTEST1->m_capture_num)*i,
                                pTEST1->GetSensor2());

            if (link_change) {
                IMGO_info.memory_type      = V4L2_MEMORY_DMABUF;
                IMGO_info.width           = imgo2_w;
                IMGO_info.height          = imgo2_h;
                IMGO_info.pixelformat      = V4L2_PIX_FMT_MTISP_SBGGR10;
                IMGO_info.request_fd      =
                    pTEST1->RequestFD(pTEST1->CurrentBufferIndex());
                pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
                link_change = false;
            }
            pTEST1->IMGOPutFrame();
            pTEST1->QueueRequestFD();
            LOGD("enqueue after link change:%d", i+1);
        }
        usleep(100000);
        pTEST1->test_is_running = false;
        capture.join();
        pTEST1->StreamOff();
        if (pTEST1->m_hasTuning) {
            pTEST1->FreeIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
            pTEST1->FreeIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
            pTEST1->FreeIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
            pTEST1->FreeIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
        }
        pTEST1->FreeIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
        if (pTEST1->m_hasRRZO)
            pTEST1->FreeIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
        pTEST1->CloseRequestFDs();

        pTEST1->CloseMediadev();
        pTEST1->UnInitIonBuffer();
        TestDeint(pTEST1);
        pTEST1->TimerStop();
    });
    main.detach();
    pTEST1->SetTimerTimeout(20000);
    delete pTEST1;
    pTEST1 = NULL;
}
#endif
TEST_F(P1Test, SingleStreamWithSensor2) {
  TEST_P1* pTEST1 = new TEST_P1();
  int ccd_loaded = pTEST1->Lunch_ccd();
  ASSERT_FALSE(ccd_loaded) << " CCD init failed";
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  pTEST1->enqueued_request_num = 0;

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
    int imgo_w = pTEST1->testmdlSize().w;
    int imgo_h = pTEST1->testmdlSize().h;
    int rrzo_w = pTEST1->testmdlSize().w;
    int rrzo_h = pTEST1->testmdlSize().h;
    struct v4l2_subdev_format Format;
    struct p1VideoNodeInfo IMGO_info;
    struct p1VideoNodeInfo RRZO_info;
    struct p1VideoNodeInfo MetaIn_info;
    struct p1VideoNodeInfo MetaOut0_info;
    struct p1VideoNodeInfo MetaOut1_info;
    struct p1VideoNodeInfo MetaOut2_info;
    pTEST1->m_mdevtag = MEDIA_CONTROLLER_P1_OUT2_SENSOR;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_enflags = META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |
                        META_OUT_2_EN | PACKED_BIN_EN;
    pTEST1->m_hasRRZO = (pTEST1->m_enflags & PACKED_BIN_EN);
    pTEST1->m_hasTuning = hasTuning(pTEST1->m_enflags);
    pTEST1->m_capture_num = 10;
    pTEST1->hasdumpbuf = 1;

    TestInt(pTEST1);
    media_index = pTEST1->SetupTopology();
    if (media_index < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST1->TimerStop();
      return;
    }
    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = 2880;
    Format.format.height = 2156;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSensorFormat(Format);

    Format.pad = 0;
    pTEST1->SetSenifFormat(Format);
    Format.pad = 1;
    pTEST1->SetSenifFormat(Format);

    // setting raising clk first priority for resource control
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub2,
                                   V4L2_CID_RESOURCE_PLAN_POLICY, 3, 0);  // QRP
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub2, V4L2_CID_BIN_LIMITATION,
                                   0, 0);
    pTEST1->SubVideoNodeSetControl(
        pTEST1->Entityhub2, V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION, 1, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub2, V4L2_CID_FRZ_LIMITATION,
                                   100, 0);

    Format.pad = 0;
    pTEST1->SetProcEgnFormat(Format);
    Format.pad = HUB_IMGO_PAD;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = imgo_w;
    Format.format.height = imgo_h;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetProcEgnFormat(Format);
    pTEST1->InitIonBuffer();
    if (pTEST1->m_hasTuning) {
      MetaIn_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaIn_info.sizeimage = 48 * SZ_1K;
      MetaIn_info.pixelformat = V4L2_META_FMT_MTISP_PARAMS;

      MetaOut0_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut0_info.sizeimage = 12000 * SZ_1K;
      MetaOut0_info.pixelformat = V4L2_META_FMT_MTISP_3A;

      MetaOut1_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut1_info.sizeimage = 12000 * SZ_1K;
      MetaOut1_info.pixelformat = V4L2_META_FMT_MTISP_AF;

      MetaOut2_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut2_info.sizeimage = 12000 * SZ_1K;
      MetaOut2_info.pixelformat = V4L2_META_FMT_MTISP_LCS;

      pTEST1->AllocateIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
      pTEST1->MetaInConfig();
      pTEST1->MetaQueryCap(P1_BUF_META_IN);
      pTEST1->MetaQueryFormats(P1_BUF_META_IN);
      pTEST1->MetaSetFormat(P1_BUF_META_IN, MetaIn_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info.memory_type);
      pTEST1->MetaQueryCap(P1_BUF_META_OUT_0);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_0);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_0, MetaOut0_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_0, MetaOut0_info.memory_type);
      pTEST1->MetaQueryCap(P1_BUF_META_OUT_1);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_1);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_1, MetaOut1_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_1, MetaOut1_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_2);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_2);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_2, MetaOut2_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_2, MetaOut2_info.memory_type);
    }
    IMGO_info.sizeimage = imgo_w * imgo_h * 3;
    pTEST1->AllocateIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    pTEST1->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST1->IMGOQueryFormats(P1_BUF_IMGO_OUT);

    IMGO_info.memory_type = V4L2_MEMORY_DMABUF;
    IMGO_info.width = imgo_w;
    IMGO_info.height = imgo_h;
    IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);

    if (pTEST1->m_hasRRZO) {
      RRZO_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RRZO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RRZO_OUT);
      RRZO_info.memory_type = V4L2_MEMORY_DMABUF;
      RRZO_info.width = rrzo_w;
      RRZO_info.height = rrzo_h;
      RRZO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10F;
      pTEST1->IMGOSetFormat(P1_BUF_RRZO_OUT, RRZO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info.memory_type);
    }
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent();
    pTEST1->VideoNodeSubscribeevent(pTEST1->Entityhub2,
                                    V4L2_EVENT_REQUEST_DRAINED);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               164 + (192 / pTEST1->m_capture_num) * i);
      pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                               1000 + (2310 / pTEST1->m_capture_num) * i);
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->StreamOn();

    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST1->IMGOGrabFrame();
          pTEST1->ReInitRequestFD(buffer_index);
        } else {
          usleep(5000);
        }
      }
    });

    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent();
      pTEST1->VideoNodeDeqeventReqDrained(pTEST1->Entityhub2);
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               164 + (192 / pTEST1->m_capture_num) * i);
      pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                               1000 + (2310 / pTEST1->m_capture_num) * i);
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff();
    if (pTEST1->m_hasTuning) {
      pTEST1->FreeIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
    }
    pTEST1->FreeIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    if (pTEST1->m_hasRRZO)
      pTEST1->FreeIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIonBuffer();
    TestDeint(pTEST1);
    pTEST1->TimerStop();
  });
  main.detach();
  pTEST1->SetTimerTimeout(12000);
  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(P1Test, TwoStreamWithSensorInterleaved) {
  TEST_P1* pTEST1 = new TEST_P1();
  int ccd_loaded = pTEST1->Lunch_ccd();
  ASSERT_FALSE(ccd_loaded) << " CCD init failed";
  TEST_P1* pTEST2 = new TEST_P1();
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  pTEST2->test_is_running = true;
  pTEST1->enqueued_request_num = 0;
  pTEST2->enqueued_request_num = 0;
  int status = 0;
  std::thread main([=]() {
    int media_index1;
    int media_index2;
    int requestfd_idx = 0;
    int sensor_w = 4000;
    int sensor_h = 3000;
    int sensor_code = 0x1001300f;
    int imgo_w = 2880;
    int imgo_h = 2156;
    int rrzo_w = 1920;
    int rrzo_h = 1080;
    int sensor2_w = 2880;
    int sensor2_h = 2156;
    int imgo2_w = 2880;
    int imgo2_h = 2156;
    int rrzo2_w = 1920;
    int rrzo2_h = 1080;
    struct v4l2_subdev_format Format, Format2;
    struct p1VideoNodeInfo IMGO_info, IMGO_info2;
    struct p1VideoNodeInfo RRZO_info, RRZO_info2;
    struct p1VideoNodeInfo MetaIn_info, MetaIn_info2;
    struct p1VideoNodeInfo MetaOut0_info, MetaOut0_info2;
    struct p1VideoNodeInfo MetaOut1_info, MetaOut1_info2;
    struct p1VideoNodeInfo MetaOut2_info, MetaOut2_info2;

    pTEST1->m_mdevtag = MEDIA_CONTROLLER_P1_OUT1_SENSOR;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_enflags = META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |
                        META_OUT_2_EN | PACKED_BIN_EN;
    pTEST1->m_hasRRZO = (pTEST1->m_enflags & PACKED_BIN_EN);
    pTEST1->m_hasTuning = hasTuning(pTEST1->m_enflags);
    pTEST1->m_capture_num = 10;
    pTEST1->hasdumpbuf = 1;

    pTEST2->m_mdevtag = MEDIA_CONTROLLER_P1_OUT2_SENSOR;
    pTEST2->m_num_buffers = 3;
    pTEST2->m_enflags = META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |
                        META_OUT_2_EN | PACKED_BIN_EN;
    pTEST2->m_hasRRZO = (pTEST2->m_enflags & PACKED_BIN_EN);
    pTEST2->m_hasTuning = hasTuning(pTEST2->m_enflags);
    pTEST2->m_capture_num = 10;
    pTEST2->hasdumpbuf = 1;

    TestInt(pTEST1);
    media_index1 = pTEST1->SetupTopology();
    if (media_index1 < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST1->TimerStop();
      return;
    }

    TestInt(pTEST2);
    media_index2 = pTEST2->SetupTopology();
    if (media_index2 < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST2->CloseMediadev();
      TestDeint(pTEST2);
      pTEST1->TimerStop();
      return;
    }

    /*Config Sensor subdev*/
    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = sensor_w;
    Format.format.height = sensor_h;
    Format.format.code = sensor_code;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSensorFormat(Format);
    Format2.pad = 0;
    Format2.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format2.format.width = sensor2_w;
    Format2.format.height = sensor2_h;
    Format2.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format2.format.field = V4L2_FIELD_NONE;
    pTEST2->SetSensorFormat(Format2);
    /*Config Seninf subdev*/
    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST1->SetSenifFormat(Format);
    Format2.pad = 0;
    Format2.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST2->SetSenifFormat(Format2);
    Format.pad = 1;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST1->SetSenifFormat(Format);
    Format2.pad = 1;
    Format2.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST2->SetSenifFormat(Format2);

    /* Resource control for RAWs*/
    // setting raising clk first priority for resource control - QRP
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub,
                                   V4L2_CID_RESOURCE_PLAN_POLICY, 3, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub, V4L2_CID_BIN_LIMITATION,
                                   0, 0);
    pTEST1->SubVideoNodeSetControl(
        pTEST1->Entityhub, V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION, 1, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub, V4L2_CID_FRZ_LIMITATION,
                                   100, 0);
    // setting raising clk first priority for resource control - QRP
    pTEST2->SubVideoNodeSetControl(pTEST2->Entityhub2,
                                   V4L2_CID_RESOURCE_PLAN_POLICY, 3, 0);
    pTEST2->SubVideoNodeSetControl(pTEST2->Entityhub2, V4L2_CID_BIN_LIMITATION,
                                   0, 0);
    pTEST2->SubVideoNodeSetControl(
        pTEST2->Entityhub2, V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION, 1, 0);
    pTEST2->SubVideoNodeSetControl(pTEST2->Entityhub2, V4L2_CID_FRZ_LIMITATION,
                                   100, 0);

    /*Config RAWs subdev*/
    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST1->SetProcEgnFormat(Format);
    Format2.pad = 0;
    Format2.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST2->SetProcEgnFormat(Format2);

    Format.pad = HUB_IMGO_PAD;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = imgo_w;
    Format.format.height = imgo_h;
    pTEST1->SetProcEgnFormat(Format);
    Format2.pad = HUB_IMGO_PAD;
    Format2.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format2.format.width = imgo2_w;
    Format2.format.height = imgo2_h;
    pTEST2->SetProcEgnFormat(Format2);

    /*init video devices*/
    pTEST1->InitIonBuffer();
    IMGO_info.sizeimage = imgo_w * imgo_h * 3;
    pTEST1->AllocateIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    pTEST1->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST1->IMGOQueryFormats(P1_BUF_IMGO_OUT);
    IMGO_info.memory_type = V4L2_MEMORY_DMABUF;
    IMGO_info.width = imgo_w;
    IMGO_info.height = imgo_h;
    IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);

    pTEST2->InitIonBuffer();
    IMGO_info2.sizeimage = imgo2_w * imgo2_h * 3;
    pTEST2->AllocateIonBuffers(P1_BUF_IMGO_OUT, IMGO_info2.sizeimage);
    pTEST2->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST2->IMGOQueryFormats(P1_BUF_IMGO_OUT);
    IMGO_info2.memory_type = V4L2_MEMORY_DMABUF;
    IMGO_info2.width = imgo2_w;
    IMGO_info2.height = imgo2_h;
    IMGO_info2.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    pTEST2->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info2);
    pTEST2->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info2.memory_type);

    if (pTEST1->m_hasTuning && pTEST2->m_hasTuning) {
      MetaIn_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaIn_info.sizeimage = 48 * SZ_1K;
      MetaIn_info.pixelformat = V4L2_META_FMT_MTISP_PARAMS;

      MetaOut0_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut0_info.sizeimage = 12000 * SZ_1K;
      MetaOut0_info.pixelformat = V4L2_META_FMT_MTISP_3A;

      MetaOut1_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut1_info.sizeimage = 12000 * SZ_1K;
      MetaOut1_info.pixelformat = V4L2_META_FMT_MTISP_AF;

      MetaOut2_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut2_info.sizeimage = 12000 * SZ_1K;
      MetaOut2_info.pixelformat = V4L2_META_FMT_MTISP_LCS;

      MetaIn_info2.memory_type = V4L2_MEMORY_DMABUF;
      MetaIn_info2.sizeimage = 48 * SZ_1K;
      MetaIn_info2.pixelformat = V4L2_META_FMT_MTISP_PARAMS;

      MetaOut0_info2.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut0_info2.sizeimage = 12000 * SZ_1K;
      MetaOut0_info2.pixelformat = V4L2_META_FMT_MTISP_3A;

      MetaOut1_info2.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut1_info2.sizeimage = 12000 * SZ_1K;
      MetaOut1_info2.pixelformat = V4L2_META_FMT_MTISP_AF;

      MetaOut2_info2.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut2_info2.sizeimage = 12000 * SZ_1K;
      MetaOut2_info2.pixelformat = V4L2_META_FMT_MTISP_LCS;
      // rawa
      pTEST1->AllocateIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
      pTEST1->MetaInConfig(imgo_w, imgo_h);

      pTEST1->MetaQueryCap(P1_BUF_META_IN);
      pTEST1->MetaQueryFormats(P1_BUF_META_IN);
      pTEST1->MetaSetFormat(P1_BUF_META_IN, MetaIn_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_0);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_0);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_0, MetaOut0_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_0, MetaOut0_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_1);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_1);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_1, MetaOut1_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_1, MetaOut1_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_2);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_2);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_2, MetaOut2_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_2, MetaOut2_info.memory_type);
      // rawb
      pTEST2->AllocateIonBuffers(P1_BUF_META_IN, MetaIn_info2.sizeimage);
      pTEST2->AllocateIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info2.sizeimage);
      pTEST2->AllocateIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info2.sizeimage);
      pTEST2->AllocateIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info2.sizeimage);
      pTEST2->MetaInConfig(imgo2_w, imgo2_h);

      pTEST2->MetaQueryCap(P1_BUF_META_IN);
      pTEST2->MetaQueryFormats(P1_BUF_META_IN);
      pTEST2->MetaSetFormat(P1_BUF_META_IN, MetaIn_info2);
      pTEST2->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info2.memory_type);

      pTEST2->MetaQueryCap(P1_BUF_META_OUT_0);
      pTEST2->MetaQueryFormats(P1_BUF_META_OUT_0);
      pTEST2->MetaSetFormat(P1_BUF_META_OUT_0, MetaOut0_info2);
      pTEST2->MetaSetupBuffers(P1_BUF_META_OUT_0, MetaOut0_info2.memory_type);

      pTEST2->MetaQueryCap(P1_BUF_META_OUT_1);
      pTEST2->MetaQueryFormats(P1_BUF_META_OUT_1);
      pTEST2->MetaSetFormat(P1_BUF_META_OUT_1, MetaOut1_info2);
      pTEST2->MetaSetupBuffers(P1_BUF_META_OUT_1, MetaOut1_info2.memory_type);

      pTEST2->MetaQueryCap(P1_BUF_META_OUT_2);
      pTEST2->MetaQueryFormats(P1_BUF_META_OUT_2);
      pTEST2->MetaSetFormat(P1_BUF_META_OUT_2, MetaOut2_info2);
      pTEST2->MetaSetupBuffers(P1_BUF_META_OUT_2, MetaOut2_info2.memory_type);
    }

    if (pTEST1->m_hasRRZO && pTEST2->m_hasRRZO) {
      RRZO_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RRZO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RRZO_OUT);

      RRZO_info.memory_type = V4L2_MEMORY_DMABUF;
      RRZO_info.width = rrzo_w;
      RRZO_info.height = rrzo_h;
      RRZO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10F;
      pTEST1->IMGOSetFormat(P1_BUF_RRZO_OUT, RRZO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info.memory_type);

      RRZO_info2.sizeimage = rrzo2_w * rrzo2_h * 3;
      pTEST2->AllocateIonBuffers(P1_BUF_RRZO_OUT, RRZO_info2.sizeimage);
      pTEST2->IMGOQueryCap(P1_BUF_RRZO_OUT);
      pTEST2->IMGOQueryFormats(P1_BUF_RRZO_OUT);

      RRZO_info2.memory_type = V4L2_MEMORY_DMABUF;
      RRZO_info2.width = rrzo2_w;
      RRZO_info2.height = rrzo2_h;
      RRZO_info2.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10F;
      pTEST2->IMGOSetFormat(P1_BUF_RRZO_OUT, RRZO_info2);
      pTEST2->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info2.memory_type);
    }

    pTEST1->AllocateRequestFDs();
    pTEST2->AllocateRequestFDs();

    // stream1 put request
    pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                             160 + (96 / pTEST1->m_capture_num));
    pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                             1000 + (2300 / pTEST1->m_capture_num));
    pTEST1->IMGOPutFrame();
    pTEST1->QueueRequestFD();
    // stream1 on
    pTEST1->ProcEgnSubscribeEvent();
    pTEST1->StreamOn();
    std::thread capture1([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST1->IMGOGrabFrame();
          pTEST1->ReInitRequestFD(buffer_index);
        } else {
          usleep(5000);
        }
      }
    });

    // stream2 put request
    pTEST2->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                             160 + (96 / pTEST2->m_capture_num));
    pTEST2->SetSensorControl(V4L2_CID_EXPOSURE,
                             1000 + (2300 / pTEST2->m_capture_num));
    pTEST2->IMGOPutFrame();
    pTEST2->QueueRequestFD();
    // stream2 on
    pTEST2->ProcEgnSubscribeEvent();
    pTEST2->StreamOn();

    std::thread capture2([=]() {
      while (pTEST2->test_is_running || (pTEST2->enqueued_request_num > 0)) {
        if (pTEST2->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST2->IMGOGrabFrame();
          pTEST2->ReInitRequestFD(buffer_index);
        } else {
          usleep(5000);
        }
      }
    });

    // stream1 put request
    pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                             160 + (144 / pTEST1->m_capture_num));
    pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                             1000 + (2300 / pTEST1->m_capture_num));
    pTEST1->IMGOPutFrame();
    pTEST1->QueueRequestFD();
    // stream1 off
    usleep(50000);
    pTEST1->test_is_running = false;
    capture1.join();
    pTEST1->StreamOff();

    // stream2 put request
    pTEST2->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                             128 + (96 / pTEST2->m_capture_num));
    pTEST2->SetSensorControl(V4L2_CID_EXPOSURE,
                             1000 + (2300 / pTEST2->m_capture_num));
    pTEST2->IMGOPutFrame();
    pTEST2->QueueRequestFD();

    LOGD("YM REOPEN RAWA here");
    // stream1 on
    pTEST1->test_is_running = true;

    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);
    pTEST1->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info.memory_type);
    pTEST1->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info.memory_type);
    pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_0, MetaOut0_info.memory_type);
    pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_1, MetaOut1_info.memory_type);
    pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_2, MetaOut2_info.memory_type);

    pTEST1->ProcEgnSubscribeEvent();
    pTEST1->StreamOn();

    std::thread capture3([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST1->IMGOGrabFrame();
          pTEST1->ReInitRequestFD(buffer_index);
        } else {
          usleep(5000);
        }
      }
    });
    // stream2 off
    pTEST2->test_is_running = false;
    capture2.join();
    pTEST2->StreamOff();
    pTEST2->CloseRequestFDs();
    // stream1 put request
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN, 92 + 64 * i);
      pTEST1->SetSensorControl(V4L2_CID_EXPOSURE, 1000 + 2300 * i);
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }
    // stream1 off
    pTEST1->test_is_running = false;
    capture3.join();
    pTEST1->StreamOff();
    pTEST1->CloseRequestFDs();
    if (pTEST1->m_hasTuning) {
      pTEST1->FreeIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
    }
    pTEST1->FreeIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    if (pTEST1->m_hasRRZO)
      pTEST1->FreeIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
    if (pTEST2->m_hasTuning) {
      pTEST2->FreeIonBuffers(P1_BUF_META_IN, MetaIn_info2.sizeimage);
      pTEST2->FreeIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info2.sizeimage);
      pTEST2->FreeIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info2.sizeimage);
      pTEST2->FreeIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info2.sizeimage);
    }
    pTEST2->FreeIonBuffers(P1_BUF_IMGO_OUT, IMGO_info2.sizeimage);
    if (pTEST2->m_hasRRZO)
      pTEST2->FreeIonBuffers(P1_BUF_RRZO_OUT, RRZO_info2.sizeimage);
    pTEST1->UnInitIonBuffer();
    pTEST2->UnInitIonBuffer();

    pTEST1->CloseMediadev();
    pTEST2->CloseMediadev();
    TestDeint(pTEST1);
    TestDeint(pTEST2);
    pTEST1->TimerStop();
  });
  main.detach();
  pTEST1->SetTimerTimeout(10000);
  delete pTEST1;
  delete pTEST2;
  pTEST1 = NULL;
  pTEST2 = NULL;
}

TEST_F(P1Test, TwoStreamWithSensorMultiFrames) {
  TEST_P1* pTEST1 = new TEST_P1();
  int ccd_loaded = pTEST1->Lunch_ccd();
  ASSERT_FALSE(ccd_loaded) << " CCD init failed";
  TEST_P1* pTEST2 = new TEST_P1();
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  pTEST2->test_is_running = true;
  pTEST1->enqueued_request_num = 0;
  pTEST2->enqueued_request_num = 0;
  int status = 0;
  std::thread main([=]() {
    int media_index1;
    int media_index2;
    int requestfd_idx = 0;
    int sensor_w = 4000;
    int sensor_h = 3000;
    int sensor_code = 0x1001300f;
    int imgo_w = 2880;
    int imgo_h = 2156;
    int rrzo_w = 1920;
    int rrzo_h = 1080;
    int sensor2_w = 2880;
    int sensor2_h = 2156;
    int imgo2_w = 2880;
    int imgo2_h = 2156;
    int rrzo2_w = 1920;
    int rrzo2_h = 1080;
    struct v4l2_subdev_format Format, Format2;
    struct p1VideoNodeInfo IMGO_info, IMGO_info2;
    struct p1VideoNodeInfo RRZO_info, RRZO_info2;
    struct p1VideoNodeInfo MetaIn_info, MetaIn_info2;
    struct p1VideoNodeInfo MetaOut0_info, MetaOut0_info2;
    struct p1VideoNodeInfo MetaOut1_info, MetaOut1_info2;
    struct p1VideoNodeInfo MetaOut2_info, MetaOut2_info2;

    pTEST1->m_mdevtag = MEDIA_CONTROLLER_P1_OUT1_SENSOR;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_enflags = META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |
                        META_OUT_2_EN | PACKED_BIN_EN;
    pTEST1->m_hasRRZO = (pTEST1->m_enflags & PACKED_BIN_EN);
    pTEST1->m_hasTuning = hasTuning(pTEST1->m_enflags);
    pTEST1->m_capture_num = 10;
    pTEST1->hasdumpbuf = 1;

    pTEST2->m_mdevtag = MEDIA_CONTROLLER_P1_OUT2_SENSOR;
    pTEST2->m_num_buffers = 3;
    pTEST2->m_enflags = META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |
                        META_OUT_2_EN | PACKED_BIN_EN;
    pTEST2->m_hasRRZO = (pTEST2->m_enflags & PACKED_BIN_EN);
    pTEST2->m_hasTuning = hasTuning(pTEST2->m_enflags);
    pTEST2->m_capture_num = 10;
    pTEST2->hasdumpbuf = 1;

    TestInt(pTEST1);
    media_index1 = pTEST1->SetupTopology();
    if (media_index1 < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST1->TimerStop();
      return;
    }

    TestInt(pTEST2);
    media_index2 = pTEST2->SetupTopology();
    if (media_index2 < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST2->CloseMediadev();
      TestDeint(pTEST2);
      pTEST1->TimerStop();
      return;
    }
    /*Config Sensor subdev*/
    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = sensor_w;
    Format.format.height = sensor_h;
    Format.format.code = sensor_code;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSensorFormat(Format);
    Format2.pad = 0;
    Format2.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format2.format.width = sensor2_w;
    Format2.format.height = sensor2_h;
    Format2.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format2.format.field = V4L2_FIELD_NONE;
    pTEST2->SetSensorFormat(Format2);
    /*Config Seninf subdev*/
    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST1->SetSenifFormat(Format);
    Format2.pad = 0;
    Format2.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST2->SetSenifFormat(Format2);
    Format.pad = 1;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST1->SetSenifFormat(Format);
    Format2.pad = 1;
    Format2.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST2->SetSenifFormat(Format2);

    /* Resource control for RAWs*/
    // setting raising clk first priority for resource control - QRP
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub,
                                   V4L2_CID_RESOURCE_PLAN_POLICY, 3, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub, V4L2_CID_BIN_LIMITATION,
                                   0, 0);
    pTEST1->SubVideoNodeSetControl(
        pTEST1->Entityhub, V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION, 1, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub, V4L2_CID_FRZ_LIMITATION,
                                   100, 0);
    // setting raising clk first priority for resource control - QRP
    pTEST2->SubVideoNodeSetControl(pTEST2->Entityhub2,
                                   V4L2_CID_RESOURCE_PLAN_POLICY, 3, 0);
    pTEST2->SubVideoNodeSetControl(pTEST2->Entityhub2, V4L2_CID_BIN_LIMITATION,
                                   0, 0);
    pTEST2->SubVideoNodeSetControl(
        pTEST2->Entityhub2, V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION, 1, 0);
    pTEST2->SubVideoNodeSetControl(pTEST2->Entityhub2, V4L2_CID_FRZ_LIMITATION,
                                   100, 0);

    /*Config RAWs subdev*/
    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST1->SetProcEgnFormat(Format);
    Format2.pad = 0;
    Format2.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST2->SetProcEgnFormat(Format2);

    Format.pad = HUB_IMGO_PAD;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = imgo_w;
    Format.format.height = imgo_h;
    pTEST1->SetProcEgnFormat(Format);
    Format2.pad = HUB_IMGO_PAD;
    Format2.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format2.format.width = imgo2_w;
    Format2.format.height = imgo2_h;
    pTEST2->SetProcEgnFormat(Format2);

    /*init video devices*/
    pTEST1->InitIonBuffer();
    IMGO_info.sizeimage = imgo_w * imgo_h * 3;
    pTEST1->AllocateIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    pTEST1->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST1->IMGOQueryFormats(P1_BUF_IMGO_OUT);
    IMGO_info.memory_type = V4L2_MEMORY_DMABUF;
    IMGO_info.width = imgo_w;
    IMGO_info.height = imgo_h;
    IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);

    pTEST2->InitIonBuffer();
    IMGO_info2.sizeimage = imgo2_w * imgo2_h * 3;
    pTEST2->AllocateIonBuffers(P1_BUF_IMGO_OUT, IMGO_info2.sizeimage);
    pTEST2->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST2->IMGOQueryFormats(P1_BUF_IMGO_OUT);
    IMGO_info2.memory_type = V4L2_MEMORY_DMABUF;
    IMGO_info2.width = imgo2_w;
    IMGO_info2.height = imgo2_h;
    IMGO_info2.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    pTEST2->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info2);
    pTEST2->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info2.memory_type);

    if (pTEST1->m_hasTuning && pTEST2->m_hasTuning) {
      MetaIn_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaIn_info.sizeimage = 48 * SZ_1K;
      MetaIn_info.pixelformat = V4L2_META_FMT_MTISP_PARAMS;

      MetaOut0_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut0_info.sizeimage = 12000 * SZ_1K;
      MetaOut0_info.pixelformat = V4L2_META_FMT_MTISP_3A;

      MetaOut1_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut1_info.sizeimage = 12000 * SZ_1K;
      MetaOut1_info.pixelformat = V4L2_META_FMT_MTISP_AF;

      MetaOut2_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut2_info.sizeimage = 12000 * SZ_1K;
      MetaOut2_info.pixelformat = V4L2_META_FMT_MTISP_LCS;

      MetaIn_info2.memory_type = V4L2_MEMORY_DMABUF;
      MetaIn_info2.sizeimage = 48 * SZ_1K;
      MetaIn_info2.pixelformat = V4L2_META_FMT_MTISP_PARAMS;

      MetaOut0_info2.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut0_info2.sizeimage = 12000 * SZ_1K;
      MetaOut0_info2.pixelformat = V4L2_META_FMT_MTISP_3A;

      MetaOut1_info2.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut1_info2.sizeimage = 12000 * SZ_1K;
      MetaOut1_info2.pixelformat = V4L2_META_FMT_MTISP_AF;

      MetaOut2_info2.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut2_info2.sizeimage = 12000 * SZ_1K;
      MetaOut2_info2.pixelformat = V4L2_META_FMT_MTISP_LCS;
      // rawa
      pTEST1->AllocateIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
      pTEST1->MetaInConfig(imgo_w, imgo_h);

      pTEST1->MetaQueryCap(P1_BUF_META_IN);
      pTEST1->MetaQueryFormats(P1_BUF_META_IN);
      pTEST1->MetaSetFormat(P1_BUF_META_IN, MetaIn_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_0);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_0);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_0, MetaOut0_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_0, MetaOut0_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_1);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_1);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_1, MetaOut1_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_1, MetaOut1_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_2);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_2);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_2, MetaOut2_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_2, MetaOut2_info.memory_type);
      // rawb
      pTEST2->AllocateIonBuffers(P1_BUF_META_IN, MetaIn_info2.sizeimage);
      pTEST2->AllocateIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info2.sizeimage);
      pTEST2->AllocateIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info2.sizeimage);
      pTEST2->AllocateIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info2.sizeimage);
      pTEST2->MetaInConfig(imgo2_w, imgo2_h);

      pTEST2->MetaQueryCap(P1_BUF_META_IN);
      pTEST2->MetaQueryFormats(P1_BUF_META_IN);
      pTEST2->MetaSetFormat(P1_BUF_META_IN, MetaIn_info2);
      pTEST2->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info2.memory_type);

      pTEST2->MetaQueryCap(P1_BUF_META_OUT_0);
      pTEST2->MetaQueryFormats(P1_BUF_META_OUT_0);
      pTEST2->MetaSetFormat(P1_BUF_META_OUT_0, MetaOut0_info2);
      pTEST2->MetaSetupBuffers(P1_BUF_META_OUT_0, MetaOut0_info2.memory_type);

      pTEST2->MetaQueryCap(P1_BUF_META_OUT_1);
      pTEST2->MetaQueryFormats(P1_BUF_META_OUT_1);
      pTEST2->MetaSetFormat(P1_BUF_META_OUT_1, MetaOut1_info2);
      pTEST2->MetaSetupBuffers(P1_BUF_META_OUT_1, MetaOut1_info2.memory_type);

      pTEST2->MetaQueryCap(P1_BUF_META_OUT_2);
      pTEST2->MetaQueryFormats(P1_BUF_META_OUT_2);
      pTEST2->MetaSetFormat(P1_BUF_META_OUT_2, MetaOut2_info2);
      pTEST2->MetaSetupBuffers(P1_BUF_META_OUT_2, MetaOut2_info2.memory_type);
    }

    if (pTEST1->m_hasRRZO && pTEST2->m_hasRRZO) {
      RRZO_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RRZO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RRZO_OUT);

      RRZO_info.memory_type = V4L2_MEMORY_DMABUF;
      RRZO_info.width = rrzo_w;
      RRZO_info.height = rrzo_h;
      RRZO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10F;
      pTEST1->IMGOSetFormat(P1_BUF_RRZO_OUT, RRZO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info.memory_type);

      RRZO_info2.sizeimage = rrzo2_w * rrzo2_h * 3;
      pTEST2->AllocateIonBuffers(P1_BUF_RRZO_OUT, RRZO_info2.sizeimage);
      pTEST2->IMGOQueryCap(P1_BUF_RRZO_OUT);
      pTEST2->IMGOQueryFormats(P1_BUF_RRZO_OUT);

      RRZO_info2.memory_type = V4L2_MEMORY_DMABUF;
      RRZO_info2.width = rrzo2_w;
      RRZO_info2.height = rrzo2_h;
      RRZO_info2.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10F;
      pTEST2->IMGOSetFormat(P1_BUF_RRZO_OUT, RRZO_info2);
      pTEST2->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info2.memory_type);
    }

    pTEST1->AllocateRequestFDs();
    pTEST2->AllocateRequestFDs();

    // stream1 on

    pTEST1->ProcEgnSubscribeEvent();
    pTEST1->StreamOn();

    std::thread capture1([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST1->IMGOGrabFrame();
          pTEST1->ReInitRequestFD(buffer_index);
        } else {
          usleep(5000);
        }
      }
    });
    // stream1 put 3 request
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               164 + (96 / pTEST1->m_capture_num) * i);
      pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                               1000 + (2300 / pTEST1->m_capture_num) * i);
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }
    // stream2 on

    pTEST2->ProcEgnSubscribeEvent();
    pTEST2->StreamOn();

    std::thread capture2([=]() {
      while (pTEST2->test_is_running || (pTEST2->enqueued_request_num > 0)) {
        if (pTEST2->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST2->IMGOGrabFrame();
          pTEST2->ReInitRequestFD(buffer_index);
        } else {
          usleep(5000);
        }
      }
    });
    for (int i = 0; i < pTEST2->m_num_buffers; i++) {
      pTEST2->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               164 + (96 / pTEST2->m_capture_num) * i);
      pTEST2->SetSensorControl(V4L2_CID_EXPOSURE,
                               1000 + (2350 / pTEST2->m_capture_num) * i);
      pTEST2->IMGOPutFrame();
      pTEST2->QueueRequestFD();
    }
    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent();
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               164 + (96 / pTEST1->m_capture_num) * i);
      pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                               1000 + (2350 / pTEST1->m_capture_num) * i);
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
      pTEST2->ProcEgnDequeueEvent();
      while (!(pTEST2->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      pTEST2->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               164 + (96 / pTEST2->m_capture_num) * i);
      pTEST2->SetSensorControl(V4L2_CID_EXPOSURE,
                               1000 + (2350 / pTEST2->m_capture_num) * i);
      pTEST2->IMGOPutFrame();
      pTEST2->QueueRequestFD();
    }

    // stream1 off
    pTEST1->test_is_running = false;
    capture1.join();
    pTEST1->StreamOff();
    if (pTEST1->m_hasTuning) {
      pTEST1->FreeIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
    }
    pTEST1->FreeIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    if (pTEST1->m_hasRRZO)
      pTEST1->FreeIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
    pTEST1->CloseRequestFDs();

    // stream2 off
    pTEST2->test_is_running = false;
    capture2.join();
    pTEST2->StreamOff();
    if (pTEST2->m_hasTuning) {
      pTEST2->FreeIonBuffers(P1_BUF_META_IN, MetaIn_info2.sizeimage);
      pTEST2->FreeIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info2.sizeimage);
      pTEST2->FreeIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info2.sizeimage);
      pTEST2->FreeIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info2.sizeimage);
    }
    pTEST2->FreeIonBuffers(P1_BUF_IMGO_OUT, IMGO_info2.sizeimage);
    if (pTEST2->m_hasRRZO)
      pTEST2->FreeIonBuffers(P1_BUF_RRZO_OUT, RRZO_info2.sizeimage);
    pTEST2->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST2->CloseMediadev();
    pTEST1->UnInitIonBuffer();
    pTEST2->UnInitIonBuffer();
    TestDeint(pTEST1);
    TestDeint(pTEST2);
    pTEST1->TimerStop();
  });
  main.detach();
  pTEST1->SetTimerTimeout(30000);
  delete pTEST1;
  delete pTEST2;
  pTEST1 = NULL;
  pTEST2 = NULL;
}

void SingleStream_yuv(unsigned int _yuv_fmt) {
  TEST_P1* pTEST1 = new TEST_P1();
  int ccd_loaded = pTEST1->Lunch_ccd();

  ASSERT_FALSE(ccd_loaded) << " CCD init failed";
  pTEST1->timer_clear = false;

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
    unsigned rrzo_crop_offset = 100;
    struct v4l2_subdev_format Format;
    struct p1VideoNodeInfo IMGO_info;
    struct p1VideoNodeInfo RRZO_info;
    struct p1VideoNodeInfo YUVO_info;
    struct p1VideoNodeInfo CRZO1_info;
    struct p1VideoNodeInfo CRZO2_info;
    struct p1VideoNodeInfo RSSO2_info;
    struct p1VideoNodeInfo MetaIn_info;
    struct p1VideoNodeInfo MetaOut0_info;
    struct p1VideoNodeInfo MetaOut1_info;
    struct p1VideoNodeInfo MetaOut2_info;

    pTEST1->m_mdevtag = MEDIA_CONTROLLER_P1_OUT1;
    pTEST1->m_num_buffers = 1;
    pTEST1->m_enflags = META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |
                        META_OUT_2_EN | PACKED_BIN_EN | YUVO_EN | CRZO1_EN;
    pTEST1->m_hasRRZO = (pTEST1->m_enflags & PACKED_BIN_EN);
    pTEST1->m_hasYUVO = (pTEST1->m_enflags & YUVO_EN);
    pTEST1->m_hasCRZO1 = (pTEST1->m_enflags & CRZO1_EN);
    pTEST1->m_hasCRZO2 = (pTEST1->m_enflags & CRZO2_EN);
    pTEST1->m_hasRSSO2 = (pTEST1->m_enflags & RSSO2_EN);
    pTEST1->m_hasTuning = hasTuning(pTEST1->m_enflags);
    pTEST1->m_capture_num = pTEST1->m_num_buffers + 1;
    pTEST1->hasdumpbuf = 1;

    TestInt(pTEST1);
    media_index = pTEST1->GetMediaEntities();
    if (media_index < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST1->TimerStop();
      return;
    }
    pTEST1->SetSenifControl(V4L2_CID_TEST_PATTERN, 1);
    pTEST1->SetupLinks(FALSE);

    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = pTEST1->testmdlSize().w;
    Format.format.height = pTEST1->testmdlSize().h;
    Format.format.code = MEDIA_BUS_FMT_SGRBG10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSenifFormat(Format);
    Format.pad = 1;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST1->SetSenifFormat(Format);

    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST1->SetProcEgnFormat(Format);
    Format.pad = HUB_IMGO_PAD;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = pTEST1->testmdlSize().w;
    Format.format.height = pTEST1->testmdlSize().h;
    Format.format.code = MEDIA_BUS_FMT_SGRBG10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetProcEgnFormat(Format);
    pTEST1->InitIonBuffer();
    if (pTEST1->m_hasTuning) {
      MetaIn_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaIn_info.sizeimage = 200 * SZ_1K;
      MetaIn_info.pixelformat = V4L2_META_FMT_MTISP_PARAMS;

      MetaOut0_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut0_info.sizeimage = 12000 * SZ_1K;
      MetaOut0_info.pixelformat = V4L2_META_FMT_MTISP_3A;

      MetaOut1_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut1_info.sizeimage = 12000 * SZ_1K;
      MetaOut1_info.pixelformat = V4L2_META_FMT_MTISP_AF;

      MetaOut2_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut2_info.sizeimage = 12000 * SZ_1K;
      MetaOut2_info.pixelformat = V4L2_META_FMT_MTISP_LCS;

      pTEST1->AllocateIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
      pTEST1->MetaInConfig();

      pTEST1->MetaQueryCap(P1_BUF_META_IN);
      pTEST1->MetaQueryFormats(P1_BUF_META_IN);
      pTEST1->MetaSetFormat(P1_BUF_META_IN, MetaIn_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_0);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_0);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_0, MetaOut0_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_0, MetaOut0_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_1);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_1);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_1, MetaOut1_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_1, MetaOut1_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_2);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_2);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_2, MetaOut2_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_2, MetaOut2_info.memory_type);
    }

    IMGO_info.sizeimage = pTEST1->testmdlSize().w * pTEST1->testmdlSize().h * 3;
    pTEST1->AllocateIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    pTEST1->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST1->IMGOQueryFormats(P1_BUF_IMGO_OUT);

    IMGO_info.memory_type = V4L2_MEMORY_DMABUF;
    IMGO_info.width = pTEST1->testmdlSize().w;
    IMGO_info.height = pTEST1->testmdlSize().h;
    IMGO_info.stride = 0;
    IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SGRBG10;
    pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);

    if (pTEST1->m_hasRRZO) {
      RRZO_info.sizeimage =
          pTEST1->testmdlSize().w * pTEST1->testmdlSize().h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RRZO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RRZO_OUT);

      RRZO_info.crop.left = rrzo_crop_offset;
      RRZO_info.crop.top = rrzo_crop_offset;
      RRZO_info.crop.width = pTEST1->testmdlSize().w - 2 * rrzo_crop_offset;
      RRZO_info.crop.height = pTEST1->testmdlSize().h - 2 * rrzo_crop_offset;
      pTEST1->ImgSetCrop(P1_BUF_RRZO_OUT, RRZO_info);

      RRZO_info.memory_type = V4L2_MEMORY_DMABUF;
      RRZO_info.width = RRZO_info.crop.width / 4;
      RRZO_info.height = RRZO_info.crop.height / 4;
      RRZO_info.stride = 800;
      RRZO_info.pixelformat = V4L2_PIX_FMT_MTISP_SGRBG10F;
      pTEST1->IMGOSetFormat(P1_BUF_RRZO_OUT, RRZO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info.memory_type);
    }

    if (pTEST1->m_hasYUVO) {
      YUVO_info.sizeimage =
          pTEST1->testmdlSize().w * pTEST1->testmdlSize().h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_YUVO_OUT, YUVO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_YUVO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_YUVO_OUT);

      YUVO_info.crop.left = rrzo_crop_offset;
      YUVO_info.crop.top = rrzo_crop_offset;
      YUVO_info.crop.width = pTEST1->testmdlSize().w - 2 * rrzo_crop_offset;
      YUVO_info.crop.height = pTEST1->testmdlSize().h - 2 * rrzo_crop_offset;
      pTEST1->ImgSetCrop(P1_BUF_YUVO_OUT, YUVO_info);

      YUVO_info.memory_type = V4L2_MEMORY_DMABUF;
      YUVO_info.width = YUVO_info.crop.width / 4;
      YUVO_info.height = YUVO_info.crop.height / 4;
      YUVO_info.stride = 500;
      YUVO_info.pixelformat = _yuv_fmt;
      pTEST1->IMGOSetFormat(P1_BUF_YUVO_OUT, YUVO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_YUVO_OUT, YUVO_info.memory_type);
    }

    if (pTEST1->m_hasCRZO1) {
      CRZO1_info.sizeimage =
          pTEST1->testmdlSize().w * pTEST1->testmdlSize().h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_CRZO1_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_CRZO1_OUT);

      CRZO1_info.crop.left = rrzo_crop_offset;
      CRZO1_info.crop.top = rrzo_crop_offset;
      CRZO1_info.crop.width = pTEST1->testmdlSize().w - 2 * rrzo_crop_offset;
      CRZO1_info.crop.height = pTEST1->testmdlSize().h - 2 * rrzo_crop_offset;
      pTEST1->ImgSetCrop(P1_BUF_CRZO1_OUT, CRZO1_info);

      CRZO1_info.memory_type = V4L2_MEMORY_DMABUF;
      CRZO1_info.width = CRZO1_info.crop.width / 8;
      CRZO1_info.height = CRZO1_info.crop.height / 8;
      CRZO1_info.stride = 500;
      CRZO1_info.pixelformat = V4L2_PIX_FMT_NV16;
      pTEST1->IMGOSetFormat(P1_BUF_CRZO1_OUT, CRZO1_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.memory_type);
    }

    if (pTEST1->m_hasCRZO2) {
      CRZO2_info.sizeimage =
          pTEST1->testmdlSize().w * pTEST1->testmdlSize().h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_CRZO2_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_CRZO2_OUT);

      CRZO2_info.crop.left = rrzo_crop_offset;
      CRZO2_info.crop.top = rrzo_crop_offset;
      CRZO2_info.crop.width = pTEST1->testmdlSize().w - 2 * rrzo_crop_offset;
      CRZO2_info.crop.height = pTEST1->testmdlSize().h - 2 * rrzo_crop_offset;
      pTEST1->ImgSetCrop(P1_BUF_CRZO2_OUT, CRZO2_info);

      CRZO2_info.memory_type = V4L2_MEMORY_DMABUF;
      CRZO2_info.width = CRZO2_info.crop.width / 8;
      CRZO2_info.height = CRZO2_info.crop.height / 8;
      CRZO2_info.stride = 500;
      CRZO2_info.pixelformat = V4L2_PIX_FMT_YUYV;
      pTEST1->IMGOSetFormat(P1_BUF_CRZO2_OUT, CRZO2_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.memory_type);
    }

    if (pTEST1->m_hasRSSO2) {
      RSSO2_info.sizeimage =
          pTEST1->testmdlSize().w * pTEST1->testmdlSize().h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RSSO2_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RSSO2_OUT);

      RSSO2_info.crop.left = rrzo_crop_offset;
      RSSO2_info.crop.top = rrzo_crop_offset;
      RSSO2_info.crop.width = pTEST1->testmdlSize().w - 2 * rrzo_crop_offset;
      RSSO2_info.crop.height = pTEST1->testmdlSize().h - 2 * rrzo_crop_offset;
      pTEST1->ImgSetCrop(P1_BUF_RSSO2_OUT, RSSO2_info);

      RSSO2_info.memory_type = V4L2_MEMORY_DMABUF;
      RSSO2_info.width = RSSO2_info.crop.width / 8;
      RSSO2_info.height = RSSO2_info.crop.height / 8;
      RSSO2_info.stride = 500;
      RSSO2_info.pixelformat = V4L2_PIX_FMT_GREY;
      pTEST1->IMGOSetFormat(P1_BUF_RSSO2_OUT, RSSO2_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.memory_type);
    }

    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent();
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }
    pTEST1->StreamOn();
    for (int i = 0; i < pTEST1->m_capture_num; i++) {
      int buffer_index;
      buffer_index = pTEST1->IMGOGrabFrame();
      if (buffer_index < 0)
        break;
      pTEST1->ReInitRequestFD(buffer_index);
      pTEST1->ProcEgnDequeueEvent();
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->StreamOff();
    if (pTEST1->m_hasTuning) {
      pTEST1->FreeIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
    }
    pTEST1->FreeIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    if (pTEST1->m_hasRRZO)
      pTEST1->FreeIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
    if (pTEST1->m_hasYUVO)
      pTEST1->FreeIonBuffers(P1_BUF_YUVO_OUT, YUVO_info.sizeimage);
    if (pTEST1->m_hasCRZO1)
      pTEST1->FreeIonBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.sizeimage);
    if (pTEST1->m_hasCRZO2)
      pTEST1->FreeIonBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.sizeimage);
    if (pTEST1->m_hasRSSO2)
      pTEST1->FreeIonBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.sizeimage);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIonBuffer();
    TestDeint(pTEST1);
    pTEST1->TimerStop();
  });
  main.detach();
  pTEST1->SetTimerTimeout(12000);
  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(P1Test, SingleStream1_gray) {
  SingleStream_yuv(V4L2_PIX_FMT_GREY);
}

TEST_F(P1Test, SingleStream1_yuyv) {
  SingleStream_yuv(V4L2_PIX_FMT_YUYV);
}

TEST_F(P1Test, SingleStream1_yvyu) {
  SingleStream_yuv(V4L2_PIX_FMT_YVYU);
}

TEST_F(P1Test, SingleStream1_nv16) {
  SingleStream_yuv(V4L2_PIX_FMT_NV16);
}

TEST_F(P1Test, SingleStream1_nv61) {
  SingleStream_yuv(V4L2_PIX_FMT_NV61);
}

TEST_F(P1Test, SingleStream1_nv12) {
  SingleStream_yuv(V4L2_PIX_FMT_NV12);
}

TEST_F(P1Test, SingleStream1_nv21) {
  SingleStream_yuv(V4L2_PIX_FMT_NV21);
}

TEST_F(P1Test, SingleStream1_yuv422p) {
  SingleStream_yuv(V4L2_PIX_FMT_YUV422P);
}

TEST_F(P1Test, SingleStream1_yuv420) {
  SingleStream_yuv(V4L2_PIX_FMT_YUV420);
}

TEST_F(P1Test, SingleStream1_yvu420) {
  SingleStream_yuv(V4L2_PIX_FMT_YVU420);
}

TEST_F(P1Test, SingleStream1_nv1210p) {
  SingleStream_yuv(V4L2_PIX_FMT_MTISP_NV12_10P);
}

TEST_F(P1Test, SingleStream1_nv2110p) {
  SingleStream_yuv(V4L2_PIX_FMT_MTISP_NV21_10P);
}

TEST_F(P1Test, SingleStream1_nv1610p) {
  SingleStream_yuv(V4L2_PIX_FMT_MTISP_NV16_10P);
}

TEST_F(P1Test, SingleStream1_nv6110p) {
  SingleStream_yuv(V4L2_PIX_FMT_MTISP_NV61_10P);
}

TEST_F(P1Test, SingleStream1_nv1610) {
  SingleStream_yuv(V4L2_PIX_FMT_NV16_10);
}

TEST_F(P1Test, SingleStream1_nv6110) {
  SingleStream_yuv(V4L2_PIX_FMT_NV61_10);
}

TEST_F(P1Test, SingleStream1_nv1210) {
  SingleStream_yuv(V4L2_PIX_FMT_NV12_10);
}

TEST_F(P1Test, SingleStream1_nv2110) {
  SingleStream_yuv(V4L2_PIX_FMT_NV21_10);
}

TEST_F(P1Test, SingleStream1_yuyv10) {
  SingleStream_yuv(V4L2_PIX_FMT_YUYV10);
}

TEST_F(P1Test, SingleStream1_uyvu10) {
  SingleStream_yuv(V4L2_PIX_FMT_UYVY10);
}

TEST_F(P1Test, SingleStream1_yuyv10p) {
  SingleStream_yuv(V4L2_PIX_FMT_MTISP_YUYV10P);
}

TEST_F(P1Test, SingleStream1_uyvu10p) {
  SingleStream_yuv(V4L2_PIX_FMT_MTISP_UYVY10P);
}

TEST_F(P1Test, SingleStream1) {
  TEST_P1* pTEST1 = new TEST_P1();
  int ccd_loaded = pTEST1->Lunch_ccd();

  ASSERT_FALSE(ccd_loaded) << " CCD init failed";
  pTEST1->timer_clear = false;

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
    struct v4l2_subdev_format Format;
    struct p1VideoNodeInfo IMGO_info;
    struct p1VideoNodeInfo RRZO_info;
    struct p1VideoNodeInfo MetaIn_info;
    struct p1VideoNodeInfo MetaOut0_info;
    struct p1VideoNodeInfo MetaOut1_info;
    struct p1VideoNodeInfo MetaOut2_info;

    pTEST1->m_mdevtag = MEDIA_CONTROLLER_P1_OUT1;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_enflags = META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |
                        META_OUT_2_EN | PACKED_BIN_EN;
    pTEST1->m_hasRRZO = (pTEST1->m_enflags & PACKED_BIN_EN);
    pTEST1->m_hasTuning = hasTuning(pTEST1->m_enflags);
    pTEST1->m_capture_num = pTEST1->m_num_buffers + 1;
    pTEST1->hasdumpbuf = 1;

    TestInt(pTEST1);
    media_index = pTEST1->GetMediaEntities();
    if (media_index < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST1->TimerStop();
      return;
    }
    pTEST1->SetSenifControl(V4L2_CID_TEST_PATTERN, 1);
    pTEST1->SetupLinks(FALSE);

    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = pTEST1->testmdlSize().w;
    Format.format.height = pTEST1->testmdlSize().h;
    Format.format.code = MEDIA_BUS_FMT_SGRBG10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSenifFormat(Format);
    Format.pad = 1;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST1->SetSenifFormat(Format);
    // setting raising clk first priority for resource control
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub,
                                   V4L2_CID_RESOURCE_PLAN_POLICY, 0, 0);  // RPQ
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub, V4L2_CID_BIN_LIMITATION,
                                   0, 0);
    pTEST1->SubVideoNodeSetControl(
        pTEST1->Entityhub, V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION, 1, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub, V4L2_CID_FRZ_LIMITATION,
                                   100, 0);
    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST1->SetProcEgnFormat(Format);
    Format.pad = HUB_IMGO_PAD;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = pTEST1->testmdlSize().w;
    Format.format.height = pTEST1->testmdlSize().h;
    Format.format.code = MEDIA_BUS_FMT_SGRBG10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetProcEgnFormat(Format);
    pTEST1->InitIonBuffer();
    if (pTEST1->m_hasTuning) {
      MetaIn_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaIn_info.sizeimage = 48 * SZ_1K;
      MetaIn_info.pixelformat = V4L2_META_FMT_MTISP_PARAMS;

      MetaOut0_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut0_info.sizeimage = 12000 * SZ_1K;
      MetaOut0_info.pixelformat = V4L2_META_FMT_MTISP_3A;

      MetaOut1_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut1_info.sizeimage = 12000 * SZ_1K;
      MetaOut1_info.pixelformat = V4L2_META_FMT_MTISP_AF;

      MetaOut2_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut2_info.sizeimage = 12000 * SZ_1K;
      MetaOut2_info.pixelformat = V4L2_META_FMT_MTISP_LCS;

      pTEST1->AllocateIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
      pTEST1->MetaInConfig();

      pTEST1->MetaQueryCap(P1_BUF_META_IN);
      pTEST1->MetaQueryFormats(P1_BUF_META_IN);
      pTEST1->MetaSetFormat(P1_BUF_META_IN, MetaIn_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_0);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_0);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_0, MetaOut0_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_0, MetaOut0_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_1);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_1);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_1, MetaOut1_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_1, MetaOut1_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_2);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_2);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_2, MetaOut2_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_2, MetaOut2_info.memory_type);
    }

    IMGO_info.sizeimage = pTEST1->testmdlSize().w * pTEST1->testmdlSize().h * 3;
    pTEST1->AllocateIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    pTEST1->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST1->IMGOQueryFormats(P1_BUF_IMGO_OUT);

    IMGO_info.memory_type = V4L2_MEMORY_DMABUF;
    IMGO_info.width = pTEST1->testmdlSize().w;
    IMGO_info.height = pTEST1->testmdlSize().h;
    IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SGRBG10;
    pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);

    if (pTEST1->m_hasRRZO) {
      RRZO_info.sizeimage =
          pTEST1->testmdlSize().w * pTEST1->testmdlSize().h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RRZO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RRZO_OUT);

      RRZO_info.memory_type = V4L2_MEMORY_DMABUF;
      RRZO_info.width = pTEST1->testmdlSize().w;
      RRZO_info.height = pTEST1->testmdlSize().h;
      RRZO_info.pixelformat = V4L2_PIX_FMT_MTISP_SGRBG10F;
      pTEST1->IMGOSetFormat(P1_BUF_RRZO_OUT, RRZO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info.memory_type);
    }

    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent();
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->StreamOn();
    for (int i = 0; i < pTEST1->m_capture_num; i++) {
      int buffer_index;
      buffer_index = pTEST1->IMGOGrabFrame();
      if (buffer_index < 0)
        break;
      pTEST1->ReInitRequestFD(buffer_index);
      pTEST1->ProcEgnDequeueEvent();
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }
    // usleep(5000);
    pTEST1->StreamOff();
    if (pTEST1->m_hasTuning) {
      pTEST1->FreeIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
    }
    pTEST1->FreeIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    if (pTEST1->m_hasRRZO) {
      pTEST1->FreeIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
    }
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIonBuffer();
    TestDeint(pTEST1);
    pTEST1->TimerStop();
  });
  main.detach();
  pTEST1->SetTimerTimeout(12000);
  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(P1Test, SingleStream1WithCrop) {
  TEST_P1* pTEST1 = new TEST_P1();
  int ccd_loaded = pTEST1->Lunch_ccd();

  ASSERT_FALSE(ccd_loaded) << " CCD init failed";
  pTEST1->timer_clear = false;

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
    struct v4l2_subdev_format Format;
    struct p1VideoNodeInfo IMGO_info;
    struct p1VideoNodeInfo RRZO_info;
    struct p1VideoNodeInfo MetaIn_info;
    struct p1VideoNodeInfo MetaOut0_info;
    struct p1VideoNodeInfo MetaOut1_info;
    struct p1VideoNodeInfo MetaOut2_info;

    pTEST1->m_mdevtag = MEDIA_CONTROLLER_P1_OUT1;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_enflags = META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |
                        META_OUT_2_EN | PACKED_BIN_EN;
    pTEST1->m_hasRRZO = (pTEST1->m_enflags & PACKED_BIN_EN);
    pTEST1->m_hasTuning = hasTuning(pTEST1->m_enflags);
    pTEST1->m_capture_num = pTEST1->m_num_buffers + 1;
    pTEST1->hasdumpbuf = 1;

    TestInt(pTEST1);
    media_index = pTEST1->GetMediaEntities();
    if (media_index < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST1->TimerStop();
      return;
    }
    pTEST1->SetSenifControl(V4L2_CID_TEST_PATTERN, 1);
    pTEST1->SetupLinks(FALSE);

    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = pTEST1->testmdlSize().w;
    Format.format.height = pTEST1->testmdlSize().h;
    Format.format.code = MEDIA_BUS_FMT_SGRBG10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSenifFormat(Format);
    Format.pad = 1;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST1->SetSenifFormat(Format);

    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST1->SetProcEgnFormat(Format);
    Format.pad = HUB_IMGO_PAD;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = pTEST1->testmdlSize().w;
    Format.format.height = pTEST1->testmdlSize().h;
    Format.format.code = MEDIA_BUS_FMT_SGRBG10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetProcEgnFormat(Format);

    pTEST1->InitIonBuffer();
    if (pTEST1->m_hasTuning) {
      MetaIn_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaIn_info.sizeimage = 200 * SZ_1K;
      MetaIn_info.pixelformat = V4L2_META_FMT_MTISP_PARAMS;

      MetaOut0_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut0_info.sizeimage = 12000 * SZ_1K;
      MetaOut0_info.pixelformat = V4L2_META_FMT_MTISP_3A;

      MetaOut1_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut1_info.sizeimage = 12000 * SZ_1K;
      MetaOut1_info.pixelformat = V4L2_META_FMT_MTISP_AF;

      MetaOut2_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut2_info.sizeimage = 12000 * SZ_1K;
      MetaOut2_info.pixelformat = V4L2_META_FMT_MTISP_LCS;

      pTEST1->AllocateIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
      pTEST1->MetaInConfig();

      pTEST1->MetaQueryCap(P1_BUF_META_IN);
      pTEST1->MetaQueryFormats(P1_BUF_META_IN);
      pTEST1->MetaSetFormat(P1_BUF_META_IN, MetaIn_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_0);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_0);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_0, MetaOut0_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_0, MetaOut0_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_1);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_1);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_1, MetaOut1_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_1, MetaOut1_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_2);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_2);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_2, MetaOut2_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_2, MetaOut2_info.memory_type);
    }

    IMGO_info.sizeimage = pTEST1->testmdlSize().w * pTEST1->testmdlSize().h * 3;
    pTEST1->AllocateIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    pTEST1->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST1->IMGOQueryFormats(P1_BUF_IMGO_OUT);

    IMGO_info.memory_type = V4L2_MEMORY_DMABUF;
    IMGO_info.width = pTEST1->testmdlSize().w;
    IMGO_info.height = pTEST1->testmdlSize().h;
    IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);

    if (pTEST1->m_hasRRZO) {
      RRZO_info.sizeimage =
          pTEST1->testmdlSize().w * pTEST1->testmdlSize().h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RRZO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RRZO_OUT);

      RRZO_info.memory_type = V4L2_MEMORY_DMABUF;
      RRZO_info.width = pTEST1->testmdlSize().w;
      RRZO_info.height = pTEST1->testmdlSize().h;
      RRZO_info.pixelformat = V4L2_PIX_FMT_MTISP_SGRBG10F;
      pTEST1->IMGOSetFormat(P1_BUF_RRZO_OUT, RRZO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info.memory_type);
    }

    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent();
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->StreamOn();
    int zoomWidth;
    int zoomHeight;
    for (int i = 1; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent();

      int buffer_index;
      buffer_index = pTEST1->IMGOGrabFrame();
      if (buffer_index < 0)
        break;
      pTEST1->ReInitRequestFD(buffer_index);

      if (i <= 4) {
        zoomWidth = pTEST1->testmdlSize().w / i;
        zoomHeight = pTEST1->testmdlSize().h / i;
      }

      RRZO_info.crop.left = i;
      RRZO_info.crop.top = i;
      RRZO_info.crop.width = zoomWidth;
      RRZO_info.crop.height = zoomHeight;
      pTEST1->ImgSetCrop(P1_BUF_RRZO_OUT, RRZO_info);

      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }
    pTEST1->StreamOff();
    if (pTEST1->m_hasTuning) {
      pTEST1->FreeIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
    }
    pTEST1->FreeIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    if (pTEST1->m_hasRRZO) {
      pTEST1->FreeIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
    }
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIonBuffer();
    TestDeint(pTEST1);
    pTEST1->TimerStop();
  });
  main.detach();
  pTEST1->SetTimerTimeout(12000);
  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(P1Test, SingleStreamDynamicSwitch1) {
  TEST_P1* pTEST1 = new TEST_P1();
  int ccd_loaded = pTEST1->Lunch_ccd();
  pTEST1->timer_clear = false;
  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
    struct v4l2_subdev_format Format;
    struct p1VideoNodeInfo IMGO_info;
    bool link_change = false;

    pTEST1->m_mdevtag = MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_enflags = 0;
    pTEST1->m_hasTuning = hasTuning(pTEST1->m_enflags);
    pTEST1->m_capture_num = pTEST1->m_num_buffers + 1;
    pTEST1->hasdumpbuf = 1;

    TestInt(pTEST1);
    media_index = pTEST1->GetMediaEntities();
    if (media_index < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST1->TimerStop();
      return;
    }
    pTEST1->SetSenifControl(V4L2_CID_TEST_PATTERN, 1, pTEST1->GetSeninf1());
    pTEST1->SetupLinks(TRUE);
    pTEST1->DisableLink(VIDEO_DEVICE_SENIF_NAME, VIDEO_DEVICE_HUB_NAME);
    pTEST1->DisableLink(VIDEO_DEVICE_SENIF_NAME2, VIDEO_DEVICE_HUB_NAME);
    pTEST1->EnableLink(VIDEO_DEVICE_SENIF_NAME, VIDEO_DEVICE_HUB_NAME);

    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = 4656;
    Format.format.height = 3496;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSenifFormat(Format, pTEST1->GetSeninf1());
    Format.pad = 1;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = 4656;
    Format.format.height = 3496;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSenifFormat(Format, pTEST1->GetSeninf1());

    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = 4656;
    Format.format.height = 3496;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetProcEgnFormat(Format);
    Format.pad = HUB_IMGO_PAD;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = 2328;
    Format.format.height = 1748;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetProcEgnFormat(Format);

    pTEST1->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST1->IMGOQueryFormats(P1_BUF_IMGO_OUT);

    IMGO_info.memory_type = V4L2_MEMORY_MMAP;
    IMGO_info.width = 2328;
    IMGO_info.height = 1748;
    IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    IMGO_info.request_fd = 0;
    pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);

    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent();
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->StreamOn();
    for (int i = 0; i < pTEST1->m_capture_num; i++) {
      int buffer_index;
      buffer_index = pTEST1->IMGOGrabFrame();
      pTEST1->ReInitRequestFD(buffer_index);
      pTEST1->ProcEgnDequeueEvent();
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }
    // disable seninf0-raw0 first
    pTEST1->DisableLink(VIDEO_DEVICE_SENIF_NAME, VIDEO_DEVICE_HUB_NAME);
    pTEST1->SetSenifControl(V4L2_CID_TEST_PATTERN, 1, pTEST1->GetSeninf2());
    pTEST1->EnableLink(VIDEO_DEVICE_SENIF_NAME2, VIDEO_DEVICE_HUB_NAME);
    link_change = true;

    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = 4656;
    Format.format.height = 3496;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSenifFormat(Format, pTEST1->GetSeninf2());
    Format.pad = 1;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = 4656;
    Format.format.height = 3496;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSenifFormat(Format, pTEST1->GetSeninf2());

    for (int i = 0; i < pTEST1->m_capture_num; i++) {
      int buffer_index;
      buffer_index = pTEST1->IMGOGrabFrame();
      pTEST1->ReInitRequestFD(buffer_index);
      pTEST1->ProcEgnDequeueEvent();
      if (link_change) {
        IMGO_info.memory_type = V4L2_MEMORY_MMAP;
        IMGO_info.width = 800;
        IMGO_info.height = 600;
        IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
        IMGO_info.request_fd = pTEST1->RequestFD(buffer_index);
        pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
        link_change = false;
      }
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->StreamOff();
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    TestDeint(pTEST1);
    pTEST1->TimerStop();
  });
  main.detach();
  pTEST1->SetTimerTimeout(8000);
  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(P1Test, SingleStream2) {
  TEST_P1* pTEST1 = new TEST_P1();
  int ccd_loaded = pTEST1->Lunch_ccd();

  ASSERT_FALSE(ccd_loaded) << " CCD init failed";
  pTEST1->timer_clear = false;

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
    struct v4l2_subdev_format Format;
    struct p1VideoNodeInfo IMGO_info;
    struct p1VideoNodeInfo RRZO_info;
    struct p1VideoNodeInfo MetaIn_info;
    struct p1VideoNodeInfo MetaOut0_info;
    struct p1VideoNodeInfo MetaOut1_info;
    struct p1VideoNodeInfo MetaOut2_info;
    int sensor_w = 4000;
    int sensor_h = 3000;
    int imgo_w = 4000;
    int imgo_h = 3000;
    int rrzo_w = 2560;
    int rrzo_h = 1440;
    pTEST1->m_mdevtag = MEDIA_CONTROLLER_P1_OUT2;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_enflags = PACKED_BIN_EN;
    pTEST1->m_hasRRZO = (pTEST1->m_enflags & PACKED_BIN_EN);
    pTEST1->m_hasTuning = hasTuning(pTEST1->m_enflags);
    pTEST1->m_capture_num = 10;
    pTEST1->hasdumpbuf = 1;

    TestInt(pTEST1);
    media_index = pTEST1->GetMediaEntities();
    if (media_index < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST1->TimerStop();
      return;
    }
    pTEST1->SetSenifControl(V4L2_CID_TEST_PATTERN, 1);
    pTEST1->SetupLinks(FALSE);

    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = sensor_w;
    Format.format.height = sensor_h;
    Format.format.code = MEDIA_BUS_FMT_SGRBG10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSenifFormat(Format);
    Format.pad = 1;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST1->SetSenifFormat(Format);
    // setting raising clk first priority for resource control
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub2,
                                   V4L2_CID_RESOURCE_PLAN_POLICY, 0, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub2, V4L2_CID_BIN_LIMITATION,
                                   0, 0);
    pTEST1->SubVideoNodeSetControl(
        pTEST1->Entityhub2, V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION, 1, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub2, V4L2_CID_FRZ_LIMITATION,
                                   100, 0);
    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST1->SetProcEgnFormat(Format);
    Format.pad = HUB_IMGO_PAD;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = sensor_w;
    Format.format.height = sensor_h;
    Format.format.code = MEDIA_BUS_FMT_SGRBG10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetProcEgnFormat(Format);
    pTEST1->InitIonBuffer();
    if (pTEST1->m_hasTuning) {
      MetaIn_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaIn_info.sizeimage = 48 * SZ_1K;
      MetaIn_info.pixelformat = V4L2_META_FMT_MTISP_PARAMS;

      MetaOut0_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut0_info.sizeimage = 12000 * SZ_1K;
      MetaOut0_info.pixelformat = V4L2_META_FMT_MTISP_3A;

      MetaOut1_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut1_info.sizeimage = 12000 * SZ_1K;
      MetaOut1_info.pixelformat = V4L2_META_FMT_MTISP_AF;

      MetaOut2_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut2_info.sizeimage = 12000 * SZ_1K;
      MetaOut2_info.pixelformat = V4L2_META_FMT_MTISP_LCS;

      pTEST1->AllocateIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
      pTEST1->MetaInConfig();

      pTEST1->MetaQueryCap(P1_BUF_META_IN);
      pTEST1->MetaQueryFormats(P1_BUF_META_IN);
      pTEST1->MetaSetFormat(P1_BUF_META_IN, MetaIn_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_0);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_0);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_0, MetaOut0_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_0, MetaOut0_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_1);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_1);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_1, MetaOut1_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_1, MetaOut1_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_2);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_2);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_2, MetaOut2_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_2, MetaOut2_info.memory_type);
    }
    IMGO_info.sizeimage = imgo_w * imgo_h * 3;
    pTEST1->AllocateIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    pTEST1->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST1->IMGOQueryFormats(P1_BUF_IMGO_OUT);

    IMGO_info.memory_type = V4L2_MEMORY_DMABUF;
    IMGO_info.width = imgo_w;
    IMGO_info.height = imgo_h;
    IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SGRBG10;
    pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);

    if (pTEST1->m_hasRRZO) {
      RRZO_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RRZO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RRZO_OUT);

      RRZO_info.memory_type = V4L2_MEMORY_DMABUF;
      RRZO_info.width = rrzo_w;
      RRZO_info.height = rrzo_h;
      RRZO_info.pixelformat = V4L2_PIX_FMT_MTISP_SGRBG10F;
      pTEST1->IMGOSetFormat(P1_BUF_RRZO_OUT, RRZO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info.memory_type);
    }

    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent();
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      IMGO_info.crop.left = 0;
      IMGO_info.crop.top = 0;
      IMGO_info.crop.width = imgo_w;
      IMGO_info.crop.height = imgo_h;
      pTEST1->ImgSetCrop(P1_BUF_IMGO_OUT, IMGO_info);
      if (pTEST1->m_hasRRZO) {
        RRZO_info.crop.left = 0;
        RRZO_info.crop.top = 0;
        RRZO_info.crop.width = imgo_w;
        RRZO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RRZO_OUT, RRZO_info);
      }
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }
#ifdef DISABLE_LINK_TEST  // Driver is not supported dynamic disable link
    if (!pTEST1->m_hasTuning) {
      pTEST1->DisableLink(VIDEO_DEVICE_HUB_NAME, VIDEO_DEVICE_METAIN_NAME);
      pTEST1->DisableLink(VIDEO_DEVICE_HUB_NAME, VIDEO_DEVICE_METAOUT0_NAME);
      pTEST1->DisableLink(VIDEO_DEVICE_HUB_NAME, VIDEO_DEVICE_METAOUT1_NAME);
      pTEST1->DisableLink(VIDEO_DEVICE_HUB_NAME, VIDEO_DEVICE_METAOUT2_NAME);
    }

    if (!pTEST1->m_hasRRZO) {
      pTEST1->DisableLink(VIDEO_DEVICE_HUB_NAME, VIDEO_DEVICE_RRZO_NAME);
    }
#endif
    pTEST1->StreamOn();
    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      int buffer_index;
      buffer_index = pTEST1->IMGOGrabFrame();
      pTEST1->ReInitRequestFD(buffer_index);
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(10000);
      }
      if (buffer_index < 0)
        break;
      IMGO_info.crop.left = 0;
      IMGO_info.crop.top = 0;
      IMGO_info.crop.width = imgo_w;
      IMGO_info.crop.height = imgo_h;
      pTEST1->ImgSetCrop(P1_BUF_IMGO_OUT, IMGO_info);
      if (pTEST1->m_hasRRZO) {
        RRZO_info.crop.left = 0;
        RRZO_info.crop.top = 0;
        RRZO_info.crop.width = imgo_w;
        RRZO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RRZO_OUT, RRZO_info);
      }
      pTEST1->ProcEgnDequeueEvent();
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }
    // usleep(5000);
    pTEST1->StreamOff();
    if (pTEST1->m_hasTuning) {
      pTEST1->FreeIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
    }
    pTEST1->FreeIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);

    if (pTEST1->m_hasRRZO) {
      pTEST1->FreeIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
    }
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIonBuffer();
    TestDeint(pTEST1);
    pTEST1->TimerStop();
  });
  main.detach();
  pTEST1->SetTimerTimeout(12000);
  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(P1Test, DualStream) {
  TEST_P1* pTEST1 = new TEST_P1();
  int ccd_loaded = pTEST1->Lunch_ccd();
  TEST_P1* pTEST2 = new TEST_P1();
  pTEST1->timer_clear = false;

  std::thread main([=]() {
    int media_index1;
    int media_index2;
    int requestfd_idx = 0;
    struct v4l2_subdev_format Format;
    struct p1VideoNodeInfo IMGO_info;

    pTEST1->m_mdevtag = MEDIA_CONTROLLER_P1_OUT1;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_enflags = 0;
    pTEST1->m_hasTuning = hasTuning(pTEST1->m_enflags);
    pTEST1->m_capture_num = pTEST1->m_num_buffers + 1;
    pTEST1->hasdumpbuf = 1;

    pTEST2->m_mdevtag = MEDIA_CONTROLLER_P1_OUT2;
    pTEST2->m_num_buffers = pTEST1->m_num_buffers;
    pTEST2->m_enflags = 0;
    pTEST2->m_hasTuning = hasTuning(pTEST2->m_enflags);
    pTEST2->m_capture_num = pTEST1->m_capture_num;
    pTEST2->hasdumpbuf = 1;

    TestInt(pTEST1);
    TestInt(pTEST2);
    media_index1 = pTEST1->GetMediaEntities();
    if (media_index1 < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST1->TimerStop();
      return;
    }

    media_index2 = pTEST2->GetMediaEntities();
    if (media_index2 < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST1->TimerStop();
      pTEST2->CloseMediadev();
      TestDeint(pTEST2);
      pTEST2->TimerStop();
      return;
    }
    pTEST1->SetSenifControl(V4L2_CID_TEST_PATTERN, 1);
    pTEST2->SetSenifControl(V4L2_CID_TEST_PATTERN, 1);
    pTEST1->SetupLinks(FALSE);
    pTEST2->SetupLinks(FALSE);

    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = 4656;
    Format.format.height = 3496;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSenifFormat(Format);
    pTEST2->SetSenifFormat(Format);
    Format.pad = 1;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = 4656;
    Format.format.height = 3496;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSenifFormat(Format);
    pTEST2->SetSenifFormat(Format);

    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = 4656;
    Format.format.height = 3496;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetProcEgnFormat(Format);
    pTEST2->SetProcEgnFormat(Format);
    Format.pad = HUB_IMGO_PAD;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = 2328;
    Format.format.height = 1748;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetProcEgnFormat(Format);
    pTEST2->SetProcEgnFormat(Format);

    pTEST1->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST1->IMGOQueryFormats(P1_BUF_IMGO_OUT);
    pTEST2->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST2->IMGOQueryFormats(P1_BUF_IMGO_OUT);

    IMGO_info.memory_type = V4L2_MEMORY_MMAP;
    IMGO_info.width = 2328;
    IMGO_info.height = 1748;
    IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);
    pTEST2->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
    pTEST2->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);

    pTEST1->AllocateRequestFDs();
    pTEST2->p_requestfd_pool = pTEST1->p_requestfd_pool;
    pTEST1->ProcEgnSubscribeEvent();
    pTEST2->ProcEgnSubscribeEvent();
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->IMGOPutFrame();
      pTEST2->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->StreamOn();
    pTEST2->StreamOn();

    for (int i = 0; i < pTEST1->m_capture_num; i++) {
      int buffer_index;
      buffer_index = pTEST1->IMGOGrabFrame();
      buffer_index = pTEST2->IMGOGrabFrame();
      pTEST1->ReInitRequestFD(buffer_index);
      pTEST1->ProcEgnDequeueEvent();
      pTEST1->IMGOPutFrame();
      pTEST2->ProcEgnDequeueEvent();
      pTEST2->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }
    pTEST1->StreamOff();
    pTEST2->StreamOff();
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST2->CloseMediadev();
    TestDeint(pTEST1);
    TestDeint(pTEST2);
    pTEST1->TimerStop();
  });
  main.detach();
  pTEST1->SetTimerTimeout(8000);
  delete pTEST1;
  delete pTEST2;
  pTEST1 = NULL;
  pTEST2 = NULL;
}

TEST_F(P1Test, TwoStream) {
  TEST_P1* pTEST1 = new TEST_P1();
  int ccd_loaded = pTEST1->Lunch_ccd();
  TEST_P1* pTEST2 = new TEST_P1();
  pTEST1->timer_clear = false;

  std::thread main([=]() {
    int media_index1;
    int media_index2;
    int buffer_index;
    int requestfd_idx = 0;
    struct v4l2_subdev_format Format;
    struct p1VideoNodeInfo IMGO_info;

    pTEST1->m_mdevtag = MEDIA_CONTROLLER_P1_OUT1;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_enflags = 0;
    pTEST1->m_hasTuning = hasTuning(pTEST1->m_enflags);
    pTEST1->m_capture_num = pTEST1->m_num_buffers + 1;
    pTEST1->hasdumpbuf = 1;

    pTEST2->m_mdevtag = MEDIA_CONTROLLER_P1_OUT2;
    pTEST2->m_num_buffers = pTEST1->m_num_buffers;
    pTEST2->m_enflags = 0;
    pTEST2->m_hasTuning = hasTuning(pTEST2->m_enflags);
    pTEST2->m_capture_num = pTEST1->m_capture_num;
    pTEST2->hasdumpbuf = 1;

    TestInt(pTEST1);
    TestInt(pTEST2);
    media_index1 = pTEST1->GetMediaEntities();
    if (media_index1 < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST1->TimerStop();
      return;
    }

    media_index2 = pTEST2->GetMediaEntities();
    if (media_index2 < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST2->CloseMediadev();
      TestDeint(pTEST2);
      pTEST1->TimerStop();
      return;
    }
    pTEST1->SetSenifControl(V4L2_CID_TEST_PATTERN, 1);
    pTEST2->SetSenifControl(V4L2_CID_TEST_PATTERN, 1);
    pTEST1->SetupLinks(FALSE);
    pTEST2->SetupLinks(FALSE);

    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = 4656;
    Format.format.height = 3496;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSenifFormat(Format);
    pTEST2->SetSenifFormat(Format);
    Format.pad = 1;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = 4656;
    Format.format.height = 3496;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSenifFormat(Format);
    pTEST2->SetSenifFormat(Format);

    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = 4656;
    Format.format.height = 3496;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetProcEgnFormat(Format);
    pTEST2->SetProcEgnFormat(Format);
    Format.pad = HUB_IMGO_PAD;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = 2328;
    Format.format.height = 1748;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetProcEgnFormat(Format);
    pTEST2->SetProcEgnFormat(Format);

    pTEST1->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST1->IMGOQueryFormats(P1_BUF_IMGO_OUT);
    pTEST2->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST2->IMGOQueryFormats(P1_BUF_IMGO_OUT);

    IMGO_info.memory_type = V4L2_MEMORY_MMAP;
    IMGO_info.width = 2328;
    IMGO_info.height = 1748;
    IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
    pTEST2->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);

    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent();
    pTEST1->IMGOPutFrame();
    pTEST1->QueueRequestFD();
    // stream1 on
    pTEST1->StreamOn();
    // stream1 get frame
    buffer_index = pTEST1->IMGOGrabFrame();
    pTEST1->ReInitRequestFD(buffer_index);

    pTEST2->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);
    pTEST2->AllocateRequestFDs();
    pTEST2->ProcEgnSubscribeEvent();
    pTEST2->IMGOPutFrame();
    pTEST2->QueueRequestFD();
    // stream2 on
    pTEST2->StreamOn();
    // stream2 get frame
    buffer_index = pTEST2->IMGOGrabFrame();
    pTEST2->ReInitRequestFD(buffer_index);
    // stream1 get frame
    pTEST1->IMGOPutFrame();
    pTEST1->QueueRequestFD();
    buffer_index = pTEST1->IMGOGrabFrame();
    pTEST1->ReInitRequestFD(buffer_index);
    // stream1 off
    pTEST1->StreamOff();
    pTEST1->CloseRequestFDs();
    // stream2 get frame
    pTEST2->IMGOPutFrame();
    pTEST2->QueueRequestFD();
    buffer_index = pTEST2->IMGOGrabFrame();
    pTEST2->ReInitRequestFD(buffer_index);

    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent();
    // stream1 on
    pTEST1->StreamOn();
    // stream2 off
    pTEST2->StreamOff();
    pTEST2->CloseRequestFDs();
    // stream1 get frame
    pTEST1->IMGOPutFrame();
    pTEST1->QueueRequestFD();
    buffer_index = pTEST1->IMGOGrabFrame();
    pTEST1->ReInitRequestFD(buffer_index);
    // stream1 off
    pTEST1->StreamOff();
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST2->CloseMediadev();
    TestDeint(pTEST1);
    TestDeint(pTEST2);
    pTEST1->TimerStop();
  });
  main.detach();
  pTEST1->SetTimerTimeout(8000);
  delete pTEST1;
  delete pTEST2;
  pTEST1 = NULL;
  pTEST2 = NULL;
}

TEST_F(P1Test, SingleStreamWithSensor1TwinWithCrop) {
  TEST_P1* pTEST1 = new TEST_P1();
  int ccd_loaded = pTEST1->Lunch_ccd();
  ASSERT_FALSE(ccd_loaded) << " CCD init failed";
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  pTEST1->enqueued_request_num = 0;
  int status = 0;
  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
    int sensor_w = 4000;
    int sensor_h = 3000;
    int imgo_w = 4000;
    int imgo_h = 3000;
    int sensor_code = 0x1001300f;
    int rrzo_w = 3840;
    int rrzo_h = 2160;
    int raw_num_used = 0;
    struct v4l2_subdev_format Format;
    struct p1VideoNodeInfo IMGO_info;
    struct p1VideoNodeInfo RRZO_info;
    struct p1VideoNodeInfo MetaIn_info;
    struct p1VideoNodeInfo MetaOut0_info;
    struct p1VideoNodeInfo MetaOut1_info;
    struct p1VideoNodeInfo MetaOut2_info;
    struct p1VideoNodeInfo YUVO_info;
    struct p1VideoNodeInfo CRZO1_info;
    struct p1VideoNodeInfo CRZO2_info;
    struct p1VideoNodeInfo RSSO2_info;
    pTEST1->m_mdevtag = MEDIA_CONTROLLER_P1_OUT1_SENSOR;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_enflags = META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |
                        META_OUT_2_EN | PACKED_BIN_EN | YUVO_EN | CRZO1_EN;
    pTEST1->m_hasYUVO = (pTEST1->m_enflags & YUVO_EN);
    pTEST1->m_hasCRZO1 = (pTEST1->m_enflags & CRZO1_EN);
    pTEST1->m_hasCRZO2 = (pTEST1->m_enflags & CRZO2_EN);
    pTEST1->m_hasRSSO2 = (pTEST1->m_enflags & RSSO2_EN);
    pTEST1->m_hasRRZO = (pTEST1->m_enflags & PACKED_BIN_EN);
    pTEST1->m_hasTuning = hasTuning(pTEST1->m_enflags);
    pTEST1->m_capture_num = 10;
    pTEST1->hasdumpbuf = 1;

    TestInt(pTEST1);
    media_index = pTEST1->SetupTopology();
    if (media_index < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST1->TimerStop();
      return;
    }
    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = sensor_w;
    Format.format.height = sensor_h;
    Format.format.code = sensor_code;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSensorFormat(Format);

    Format.pad = 0;
    pTEST1->SetSenifFormat(Format);
    Format.pad = 1;
    pTEST1->SetSenifFormat(Format);
    // setting raising clk first priority for resource control
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub,
                                   V4L2_CID_RESOURCE_PLAN_POLICY, 0, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub, V4L2_CID_BIN_LIMITATION,
                                   0, 0);
    pTEST1->SubVideoNodeSetControl(
        pTEST1->Entityhub, V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION, 2, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub, V4L2_CID_FRZ_LIMITATION,
                                   100, 0);
    Format.pad = 0;
    pTEST1->SetProcEgnFormat(Format);
    Format.pad = HUB_IMGO_PAD;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = sensor_w;
    Format.format.height = sensor_h;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetProcEgnFormat(Format);
    pTEST1->InitIonBuffer();
    // video device

    if (pTEST1->m_hasTuning) {
      MetaIn_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaIn_info.sizeimage = 48 * SZ_1K;
      MetaIn_info.pixelformat = V4L2_META_FMT_MTISP_PARAMS;

      MetaOut0_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut0_info.sizeimage = 12000 * SZ_1K;
      MetaOut0_info.pixelformat = V4L2_META_FMT_MTISP_3A;

      MetaOut1_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut1_info.sizeimage = 12000 * SZ_1K;
      MetaOut1_info.pixelformat = V4L2_META_FMT_MTISP_AF;

      MetaOut2_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut2_info.sizeimage = 12000 * SZ_1K;
      MetaOut2_info.pixelformat = V4L2_META_FMT_MTISP_LCS;

      pTEST1->AllocateIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
      pTEST1->MetaInConfig(imgo_w, imgo_h);

      pTEST1->MetaQueryCap(P1_BUF_META_IN);
      pTEST1->MetaQueryFormats(P1_BUF_META_IN);
      pTEST1->MetaSetFormat(P1_BUF_META_IN, MetaIn_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_0);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_0);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_0, MetaOut0_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_0, MetaOut0_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_1);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_1);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_1, MetaOut1_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_1, MetaOut1_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_2);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_2);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_2, MetaOut2_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_2, MetaOut2_info.memory_type);
    }
    IMGO_info.sizeimage = imgo_w * imgo_h * 3;
    pTEST1->AllocateIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    pTEST1->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST1->IMGOQueryFormats(P1_BUF_IMGO_OUT);

    IMGO_info.memory_type = V4L2_MEMORY_DMABUF;
    IMGO_info.width = imgo_w;
    IMGO_info.height = imgo_h;
    IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);
    if (pTEST1->m_hasRRZO) {
      RRZO_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RRZO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RRZO_OUT);

      RRZO_info.memory_type = V4L2_MEMORY_DMABUF;
      RRZO_info.width = rrzo_w;
      RRZO_info.height = rrzo_h;
      RRZO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10F;
      pTEST1->IMGOSetFormat(P1_BUF_RRZO_OUT, RRZO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info.memory_type);
    }
    if (pTEST1->m_hasYUVO) {
      YUVO_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_YUVO_OUT, YUVO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_YUVO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_YUVO_OUT);

      YUVO_info.memory_type = V4L2_MEMORY_DMABUF;
      YUVO_info.width = rrzo_w / 2;
      YUVO_info.height = rrzo_h / 2;
      YUVO_info.stride = 1000;
      YUVO_info.pixelformat = V4L2_PIX_FMT_YUYV;
      pTEST1->IMGOSetFormat(P1_BUF_YUVO_OUT, YUVO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_YUVO_OUT, YUVO_info.memory_type);
    }

    if (pTEST1->m_hasCRZO1) {
      CRZO1_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_CRZO1_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_CRZO1_OUT);

      CRZO1_info.memory_type = V4L2_MEMORY_DMABUF;
      CRZO1_info.width = rrzo_w / 8;
      CRZO1_info.height = rrzo_h / 8;
      CRZO1_info.stride = 1000;
      CRZO1_info.pixelformat = V4L2_PIX_FMT_YUYV;
      pTEST1->IMGOSetFormat(P1_BUF_CRZO1_OUT, CRZO1_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.memory_type);
    }

    if (pTEST1->m_hasCRZO2) {
      CRZO2_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_CRZO2_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_CRZO2_OUT);

      CRZO2_info.memory_type = V4L2_MEMORY_DMABUF;
      CRZO2_info.width = rrzo_w / 4;
      CRZO2_info.height = rrzo_h / 4;
      CRZO2_info.stride = 1000;
      CRZO2_info.pixelformat = V4L2_PIX_FMT_GREY;
      pTEST1->IMGOSetFormat(P1_BUF_CRZO2_OUT, CRZO2_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.memory_type);
    }

    if (pTEST1->m_hasRSSO2) {
      RSSO2_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RSSO2_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RSSO2_OUT);

      RSSO2_info.memory_type = V4L2_MEMORY_DMABUF;
      RSSO2_info.width = rrzo_w / 8;
      RSSO2_info.height = rrzo_h / 8;
      RSSO2_info.stride = 1000;
      RSSO2_info.pixelformat = V4L2_PIX_FMT_GREY;
      pTEST1->IMGOSetFormat(P1_BUF_RSSO2_OUT, RSSO2_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.memory_type);
    }
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent();
    pTEST1->VideoNodeSubscribeevent(pTEST1->Entityhub,
                                    V4L2_EVENT_REQUEST_DRAINED);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               128 + (640 / pTEST1->m_capture_num) * i);
      pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                               1000 + (2333 / pTEST1->m_capture_num) * i);
      IMGO_info.crop.left = 0;
      IMGO_info.crop.top = 0;
      IMGO_info.crop.width = imgo_w;
      IMGO_info.crop.height = imgo_h;
      pTEST1->ImgSetCrop(P1_BUF_IMGO_OUT, IMGO_info);
      if (pTEST1->m_hasRRZO) {
        RRZO_info.crop.left = 0;
        RRZO_info.crop.top = 0;
        RRZO_info.crop.width = imgo_w;
        RRZO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RRZO_OUT, RRZO_info);
      }
      if (pTEST1->m_hasYUVO) {
        YUVO_info.crop.left = 0;
        YUVO_info.crop.top = 0;
        YUVO_info.crop.width = imgo_w;
        YUVO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_YUVO_OUT, YUVO_info);
      }
      if (pTEST1->m_hasCRZO1) {
        CRZO1_info.crop.left = 0;
        CRZO1_info.crop.top = 0;
        CRZO1_info.crop.width = imgo_w;
        CRZO1_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO1_OUT, CRZO1_info);
      }
      if (pTEST1->m_hasCRZO2) {
        CRZO2_info.crop.left = 0;
        CRZO2_info.crop.top = 0;
        CRZO2_info.crop.width = imgo_w;
        CRZO2_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO2_OUT, CRZO2_info);
      }
      if (pTEST1->m_hasRSSO2) {
        RSSO2_info.crop.left = 0;
        RSSO2_info.crop.top = 0;
        RSSO2_info.crop.width = imgo_w;
        RSSO2_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RSSO2_OUT, RSSO2_info);
      }
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->StreamOn();
    if (raw_num_used == 2) {
      LOGD("YM test if raw C return busy or error");
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST1->IMGOGrabFrame();
          pTEST1->ReInitRequestFD(buffer_index);
        } else {
          usleep(5000);
        }
      }
    });

    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent();
      pTEST1->VideoNodeDeqeventReqDrained(pTEST1->Entityhub);
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               128 + (640 / pTEST1->m_capture_num) * i);
      pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                               1000 + (2333 / pTEST1->m_capture_num) * i);
      IMGO_info.crop.left = 0;
      IMGO_info.crop.top = 0;
      IMGO_info.crop.width = imgo_w;
      IMGO_info.crop.height = imgo_h;
      pTEST1->ImgSetCrop(P1_BUF_IMGO_OUT, IMGO_info);
      if (pTEST1->m_hasRRZO) {
        RRZO_info.crop.left = 0;
        RRZO_info.crop.top = 0;
        RRZO_info.crop.width = imgo_w;
        RRZO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RRZO_OUT, RRZO_info);
      }
      if (pTEST1->m_hasYUVO) {
        YUVO_info.crop.left = 0;
        YUVO_info.crop.top = 0;
        YUVO_info.crop.width = imgo_w;
        YUVO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_YUVO_OUT, YUVO_info);
      }
      if (pTEST1->m_hasCRZO1) {
        CRZO1_info.crop.left = 0;
        CRZO1_info.crop.top = 0;
        CRZO1_info.crop.width = imgo_w;
        CRZO1_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO1_OUT, CRZO1_info);
      }
      if (pTEST1->m_hasCRZO2) {
        CRZO2_info.crop.left = 0;
        CRZO2_info.crop.top = 0;
        CRZO2_info.crop.width = imgo_w;
        CRZO2_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO2_OUT, CRZO2_info);
      }
      if (pTEST1->m_hasRSSO2) {
        RSSO2_info.crop.left = 0;
        RSSO2_info.crop.top = 0;
        RSSO2_info.crop.width = imgo_w;
        RSSO2_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RSSO2_OUT, RSSO2_info);
      }
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff();
    if (pTEST1->m_hasTuning) {
      pTEST1->FreeIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
    }
    pTEST1->FreeIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    if (pTEST1->m_hasRRZO)
      pTEST1->FreeIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
    if (pTEST1->m_hasYUVO)
      pTEST1->FreeIonBuffers(P1_BUF_YUVO_OUT, YUVO_info.sizeimage);
    if (pTEST1->m_hasCRZO1)
      pTEST1->FreeIonBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.sizeimage);
    if (pTEST1->m_hasCRZO2)
      pTEST1->FreeIonBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.sizeimage);
    if (pTEST1->m_hasRSSO2)
      pTEST1->FreeIonBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.sizeimage);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIonBuffer();
    TestDeint(pTEST1);
    pTEST1->TimerStop();
  });
  main.detach();
  pTEST1->SetTimerTimeout(30 * 1000);
  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(P1Test, SingleStreamWithSensor2TwinWithCrop) {
  TEST_P1* pTEST1 = new TEST_P1();
  int ccd_loaded = pTEST1->Lunch_ccd();
  ASSERT_FALSE(ccd_loaded) << " CCD init failed";
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  pTEST1->enqueued_request_num = 0;

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
#if 1
    int sensor_w = 5760;
    int sensor_h = 4312;
    int imgo_w = 5760;
    int imgo_h = 4312;
#else
    int sensor_w = 2880;
    int sensor_h = 2156;
    int imgo_w = 2880;
    int imgo_h = 2156;
#endif
    int rrzo_w = 3840;
    int rrzo_h = 2160;
    int raw_num_used = 0;
    struct v4l2_subdev_format Format;
    struct p1VideoNodeInfo IMGO_info;
    struct p1VideoNodeInfo RRZO_info;
    struct p1VideoNodeInfo MetaIn_info;
    struct p1VideoNodeInfo MetaOut0_info;
    struct p1VideoNodeInfo MetaOut1_info;
    struct p1VideoNodeInfo MetaOut2_info;
    struct p1VideoNodeInfo YUVO_info;
    struct p1VideoNodeInfo CRZO1_info;
    struct p1VideoNodeInfo CRZO2_info;
    struct p1VideoNodeInfo RSSO2_info;
    pTEST1->m_mdevtag = MEDIA_CONTROLLER_P1_OUT2_SENSOR;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_enflags = META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |
                        META_OUT_2_EN | PACKED_BIN_EN | YUVO_EN | CRZO1_EN;
    pTEST1->m_hasYUVO = (pTEST1->m_enflags & YUVO_EN);
    pTEST1->m_hasCRZO1 = (pTEST1->m_enflags & CRZO1_EN);
    pTEST1->m_hasCRZO2 = (pTEST1->m_enflags & CRZO2_EN);
    pTEST1->m_hasRSSO2 = (pTEST1->m_enflags & RSSO2_EN);
    pTEST1->m_hasRRZO = (pTEST1->m_enflags & PACKED_BIN_EN);
    pTEST1->m_hasTuning = hasTuning(pTEST1->m_enflags);
    pTEST1->m_capture_num = 10;
    pTEST1->hasdumpbuf = 1;

    TestInt(pTEST1);
    media_index = pTEST1->SetupTopology();
    if (media_index < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST1->TimerStop();
      return;
    }
    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = sensor_w;
    Format.format.height = sensor_h;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSensorFormat(Format);

    Format.pad = 0;
    pTEST1->SetSenifFormat(Format);
    Format.pad = 1;
    pTEST1->SetSenifFormat(Format);

    // setting raising clk first priority for resource control
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub2,
                                   V4L2_CID_RESOURCE_PLAN_POLICY, 0, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub2, V4L2_CID_BIN_LIMITATION,
                                   0, 0);
    pTEST1->SubVideoNodeSetControl(
        pTEST1->Entityhub2, V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION, 3, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub2, V4L2_CID_FRZ_LIMITATION,
                                   100, 0);
    Format.pad = 0;
    pTEST1->SetProcEgnFormat(Format);
    Format.pad = HUB_IMGO_PAD;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = sensor_w;
    Format.format.height = sensor_h;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetProcEgnFormat(Format);
    pTEST1->SubVideoNodeGetControl(pTEST1->Entityhub2,
                                   V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION,
                                   &raw_num_used);

    pTEST1->InitIonBuffer();
    if (pTEST1->m_hasTuning) {
      MetaIn_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaIn_info.sizeimage = 48 * SZ_1K;
      MetaIn_info.pixelformat = V4L2_META_FMT_MTISP_PARAMS;

      MetaOut0_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut0_info.sizeimage = 12000 * SZ_1K;
      MetaOut0_info.pixelformat = V4L2_META_FMT_MTISP_3A;

      MetaOut1_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut1_info.sizeimage = 12000 * SZ_1K;
      MetaOut1_info.pixelformat = V4L2_META_FMT_MTISP_AF;

      MetaOut2_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut2_info.sizeimage = 12000 * SZ_1K;
      MetaOut2_info.pixelformat = V4L2_META_FMT_MTISP_LCS;

      pTEST1->AllocateIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
      pTEST1->MetaInConfig(imgo_w, imgo_h);
      pTEST1->MetaQueryCap(P1_BUF_META_IN);
      pTEST1->MetaQueryFormats(P1_BUF_META_IN);
      pTEST1->MetaSetFormat(P1_BUF_META_IN, MetaIn_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info.memory_type);
      pTEST1->MetaQueryCap(P1_BUF_META_OUT_0);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_0);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_0, MetaOut0_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_0, MetaOut0_info.memory_type);
      pTEST1->MetaQueryCap(P1_BUF_META_OUT_1);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_1);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_1, MetaOut1_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_1, MetaOut1_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_2);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_2);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_2, MetaOut2_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_2, MetaOut2_info.memory_type);
    }
    IMGO_info.sizeimage = imgo_w * imgo_h * 3;
    pTEST1->AllocateIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    pTEST1->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST1->IMGOQueryFormats(P1_BUF_IMGO_OUT);

    IMGO_info.memory_type = V4L2_MEMORY_DMABUF;
    IMGO_info.width = imgo_w;
    IMGO_info.height = imgo_h;
    IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);

    if (pTEST1->m_hasRRZO) {
      RRZO_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RRZO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RRZO_OUT);
      RRZO_info.memory_type = V4L2_MEMORY_DMABUF;
      RRZO_info.width = rrzo_w;
      RRZO_info.height = rrzo_h;
      RRZO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10F;
      pTEST1->IMGOSetFormat(P1_BUF_RRZO_OUT, RRZO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info.memory_type);
    }
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent();
    pTEST1->VideoNodeSubscribeevent(pTEST1->Entityhub2,
                                    V4L2_EVENT_REQUEST_DRAINED);
    if (pTEST1->m_hasYUVO) {
      YUVO_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_YUVO_OUT, YUVO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_YUVO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_YUVO_OUT);

      YUVO_info.memory_type = V4L2_MEMORY_DMABUF;
      YUVO_info.width = rrzo_w / 4;
      YUVO_info.height = rrzo_h / 4;
      YUVO_info.stride = 1000;
      YUVO_info.pixelformat = V4L2_PIX_FMT_YUYV;
      pTEST1->IMGOSetFormat(P1_BUF_YUVO_OUT, YUVO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_YUVO_OUT, YUVO_info.memory_type);
    }

    if (pTEST1->m_hasCRZO1) {
      CRZO1_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_CRZO1_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_CRZO1_OUT);

      CRZO1_info.memory_type = V4L2_MEMORY_DMABUF;
      CRZO1_info.width = rrzo_w / 8;
      CRZO1_info.height = rrzo_h / 8;
      CRZO1_info.stride = 1000;
      CRZO1_info.pixelformat = V4L2_PIX_FMT_NV21;
      pTEST1->IMGOSetFormat(P1_BUF_CRZO1_OUT, CRZO1_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.memory_type);
    }

    if (pTEST1->m_hasCRZO2) {
      CRZO2_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_CRZO2_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_CRZO2_OUT);

      CRZO2_info.memory_type = V4L2_MEMORY_DMABUF;
      CRZO2_info.width = rrzo_w / 8;
      CRZO2_info.height = rrzo_h / 8;
      CRZO2_info.stride = 1000;
      CRZO2_info.pixelformat = V4L2_PIX_FMT_YUYV;
      pTEST1->IMGOSetFormat(P1_BUF_CRZO2_OUT, CRZO2_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.memory_type);
    }

    if (pTEST1->m_hasRSSO2) {
      RSSO2_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RSSO2_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RSSO2_OUT);

      RSSO2_info.memory_type = V4L2_MEMORY_DMABUF;
      RSSO2_info.width = rrzo_w / 8;
      RSSO2_info.height = rrzo_h / 8;
      RSSO2_info.stride = 1000;
      RSSO2_info.pixelformat = V4L2_PIX_FMT_GREY;
      pTEST1->IMGOSetFormat(P1_BUF_RSSO2_OUT, RSSO2_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.memory_type);
    }
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               360 - (240 / pTEST1->m_capture_num) * i);
      pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                               3300 - (2300 / pTEST1->m_capture_num) * i);
      IMGO_info.crop.left = 0;
      IMGO_info.crop.top = 0;
      IMGO_info.crop.width = imgo_w;
      IMGO_info.crop.height = imgo_h;
      pTEST1->ImgSetCrop(P1_BUF_IMGO_OUT, IMGO_info);
      if (pTEST1->m_hasRRZO) {
        RRZO_info.crop.left = 0;
        RRZO_info.crop.top = 0;
        RRZO_info.crop.width = imgo_w;
        RRZO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RRZO_OUT, RRZO_info);
      }
      if (pTEST1->m_hasYUVO) {
        YUVO_info.crop.left = 0;
        YUVO_info.crop.top = 0;
        YUVO_info.crop.width = imgo_w;
        YUVO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_YUVO_OUT, YUVO_info);
      }
      if (pTEST1->m_hasCRZO1) {
        CRZO1_info.crop.left = 0;
        CRZO1_info.crop.top = 0;
        CRZO1_info.crop.width = imgo_w;
        CRZO1_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO1_OUT, CRZO1_info);
      }
      if (pTEST1->m_hasCRZO2) {
        CRZO2_info.crop.left = 0;
        CRZO2_info.crop.top = 0;
        CRZO2_info.crop.width = imgo_w;
        CRZO2_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO2_OUT, CRZO2_info);
      }
      if (pTEST1->m_hasRSSO2) {
        RSSO2_info.crop.left = 0;
        RSSO2_info.crop.top = 0;
        RSSO2_info.crop.width = imgo_w;
        RSSO2_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RSSO2_OUT, RSSO2_info);
      }
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->StreamOn();
    if (raw_num_used == 2) {
      LOGD("YM test if raw C return busy or error");
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST1->IMGOGrabFrame();
          pTEST1->ReInitRequestFD(buffer_index);
        } else {
          usleep(5000);
        }
      }
    });

    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent();
      pTEST1->VideoNodeDeqeventReqDrained(pTEST1->Entityhub2);
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               360 - (240 / pTEST1->m_capture_num) * i);
      pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                               3300 - (2300 / pTEST1->m_capture_num) * i);
      IMGO_info.crop.left = 0;
      IMGO_info.crop.top = 0;
      IMGO_info.crop.width = imgo_w;
      IMGO_info.crop.height = imgo_h;
      pTEST1->ImgSetCrop(P1_BUF_IMGO_OUT, IMGO_info);
      if (pTEST1->m_hasRRZO) {
        RRZO_info.crop.left = 0;
        RRZO_info.crop.top = 0;
        RRZO_info.crop.width = imgo_w;
        RRZO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RRZO_OUT, RRZO_info);
      }
      if (pTEST1->m_hasYUVO) {
        YUVO_info.crop.left = 0;
        YUVO_info.crop.top = 0;
        YUVO_info.crop.width = imgo_w;
        YUVO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_YUVO_OUT, YUVO_info);
      }
      if (pTEST1->m_hasCRZO1) {
        CRZO1_info.crop.left = 0;
        CRZO1_info.crop.top = 0;
        CRZO1_info.crop.width = imgo_w;
        CRZO1_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO1_OUT, CRZO1_info);
      }
      if (pTEST1->m_hasCRZO2) {
        CRZO2_info.crop.left = 0;
        CRZO2_info.crop.top = 0;
        CRZO2_info.crop.width = imgo_w;
        CRZO2_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO2_OUT, CRZO2_info);
      }
      if (pTEST1->m_hasRSSO2) {
        RSSO2_info.crop.left = 0;
        RSSO2_info.crop.top = 0;
        RSSO2_info.crop.width = imgo_w;
        RSSO2_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RSSO2_OUT, RSSO2_info);
      }
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff();
    if (pTEST1->m_hasTuning) {
      pTEST1->FreeIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
    }
    pTEST1->FreeIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    if (pTEST1->m_hasRRZO)
      pTEST1->FreeIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
    if (pTEST1->m_hasYUVO)
      pTEST1->FreeIonBuffers(P1_BUF_YUVO_OUT, YUVO_info.sizeimage);
    if (pTEST1->m_hasCRZO1)
      pTEST1->FreeIonBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.sizeimage);
    if (pTEST1->m_hasCRZO2)
      pTEST1->FreeIonBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.sizeimage);
    if (pTEST1->m_hasRSSO2)
      pTEST1->FreeIonBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.sizeimage);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIonBuffer();
    TestDeint(pTEST1);
    pTEST1->TimerStop();
  });
  main.detach();
  pTEST1->SetTimerTimeout(30000);
  delete pTEST1;
  pTEST1 = NULL;
}
TEST_F(P1Test, SingleStreamWithSensor1TripletWithCrop) {
  TEST_P1* pTEST1 = new TEST_P1();
  int ccd_loaded = pTEST1->Lunch_ccd();
  ASSERT_FALSE(ccd_loaded) << " CCD init failed";
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  pTEST1->enqueued_request_num = 0;
  int status = 0;
  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
    int sensor_w = 8000;
    int sensor_h = 6000;
    int sensor_code = 0x1007300f;
    int imgo_w = 8000;
    int imgo_h = 6000;
    int rrzo_w = 3840;
    int rrzo_h = 2160;
    int raw_num_used = 0;
    struct v4l2_subdev_format Format;
    struct p1VideoNodeInfo IMGO_info;
    struct p1VideoNodeInfo RRZO_info;
    struct p1VideoNodeInfo MetaIn_info;
    struct p1VideoNodeInfo MetaOut0_info;
    struct p1VideoNodeInfo MetaOut1_info;
    struct p1VideoNodeInfo MetaOut2_info;
    struct p1VideoNodeInfo YUVO_info;
    struct p1VideoNodeInfo CRZO1_info;
    struct p1VideoNodeInfo CRZO2_info;
    struct p1VideoNodeInfo RSSO2_info;
    pTEST1->m_mdevtag = MEDIA_CONTROLLER_P1_OUT1_SENSOR;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_enflags = META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |
                        META_OUT_2_EN | PACKED_BIN_EN | YUVO_EN | CRZO1_EN;
    pTEST1->m_hasYUVO = (pTEST1->m_enflags & YUVO_EN);
    pTEST1->m_hasCRZO1 = (pTEST1->m_enflags & CRZO1_EN);
    pTEST1->m_hasCRZO2 = (pTEST1->m_enflags & CRZO2_EN);
    pTEST1->m_hasRSSO2 = (pTEST1->m_enflags & RSSO2_EN);
    pTEST1->m_hasRRZO = (pTEST1->m_enflags & PACKED_BIN_EN);
    pTEST1->m_hasTuning = hasTuning(pTEST1->m_enflags);
    pTEST1->m_capture_num = 10;
    pTEST1->hasdumpbuf = 1;

    TestInt(pTEST1);
    media_index = pTEST1->SetupTopology();
    if (media_index < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST1->TimerStop();
      return;
    }
    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = sensor_w;
    Format.format.height = sensor_h;
    Format.format.code = 0x1007300f;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSensorFormat(Format);

    Format.pad = 0;
    pTEST1->SetSenifFormat(Format);
    Format.pad = 1;
    pTEST1->SetSenifFormat(Format);
    // setting raising clk first priority for resource control
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub,
                                   V4L2_CID_RESOURCE_PLAN_POLICY, 0, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub, V4L2_CID_BIN_LIMITATION,
                                   0, 0);
    pTEST1->SubVideoNodeSetControl(
        pTEST1->Entityhub, V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION, 3, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub, V4L2_CID_FRZ_LIMITATION,
                                   100, 0);
    Format.pad = 0;
    pTEST1->SetProcEgnFormat(Format);
    Format.pad = HUB_IMGO_PAD;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = sensor_w;
    Format.format.height = sensor_h;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetProcEgnFormat(Format);
    pTEST1->InitIonBuffer();
    // video device

    if (pTEST1->m_hasTuning) {
      MetaIn_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaIn_info.sizeimage = 48 * SZ_1K;
      MetaIn_info.pixelformat = V4L2_META_FMT_MTISP_PARAMS;

      MetaOut0_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut0_info.sizeimage = 12000 * SZ_1K;
      MetaOut0_info.pixelformat = V4L2_META_FMT_MTISP_3A;

      MetaOut1_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut1_info.sizeimage = 12000 * SZ_1K;
      MetaOut1_info.pixelformat = V4L2_META_FMT_MTISP_AF;

      MetaOut2_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut2_info.sizeimage = 12000 * SZ_1K;
      MetaOut2_info.pixelformat = V4L2_META_FMT_MTISP_LCS;

      pTEST1->AllocateIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
      pTEST1->MetaInConfig(imgo_w, imgo_h);

      pTEST1->MetaQueryCap(P1_BUF_META_IN);
      pTEST1->MetaQueryFormats(P1_BUF_META_IN);
      pTEST1->MetaSetFormat(P1_BUF_META_IN, MetaIn_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_0);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_0);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_0, MetaOut0_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_0, MetaOut0_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_1);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_1);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_1, MetaOut1_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_1, MetaOut1_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_2);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_2);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_2, MetaOut2_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_2, MetaOut2_info.memory_type);
    }
    IMGO_info.sizeimage = imgo_w * imgo_h * 3;
    pTEST1->AllocateIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    pTEST1->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST1->IMGOQueryFormats(P1_BUF_IMGO_OUT);

    IMGO_info.memory_type = V4L2_MEMORY_DMABUF;
    IMGO_info.width = imgo_w;
    IMGO_info.height = imgo_h;
    IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);
    if (pTEST1->m_hasRRZO) {
      RRZO_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RRZO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RRZO_OUT);

      RRZO_info.memory_type = V4L2_MEMORY_DMABUF;
      RRZO_info.width = rrzo_w;
      RRZO_info.height = rrzo_h;
      RRZO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10F;
      pTEST1->IMGOSetFormat(P1_BUF_RRZO_OUT, RRZO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info.memory_type);
    }
    if (pTEST1->m_hasYUVO) {
      YUVO_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_YUVO_OUT, YUVO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_YUVO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_YUVO_OUT);

      YUVO_info.memory_type = V4L2_MEMORY_DMABUF;
      YUVO_info.width = rrzo_w / 4;
      YUVO_info.height = rrzo_h / 4;
      YUVO_info.stride = 1000;
      YUVO_info.pixelformat = V4L2_PIX_FMT_YUYV;
      pTEST1->IMGOSetFormat(P1_BUF_YUVO_OUT, YUVO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_YUVO_OUT, YUVO_info.memory_type);
    }

    if (pTEST1->m_hasCRZO1) {
      CRZO1_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_CRZO1_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_CRZO1_OUT);

      CRZO1_info.memory_type = V4L2_MEMORY_DMABUF;
      CRZO1_info.width = rrzo_w / 8;
      CRZO1_info.height = rrzo_h / 8;
      CRZO1_info.stride = 1000;
      CRZO1_info.pixelformat = V4L2_PIX_FMT_YUYV;
      pTEST1->IMGOSetFormat(P1_BUF_CRZO1_OUT, CRZO1_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.memory_type);
    }

    if (pTEST1->m_hasCRZO2) {
      CRZO2_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_CRZO2_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_CRZO2_OUT);

      CRZO2_info.memory_type = V4L2_MEMORY_DMABUF;
      CRZO2_info.width = rrzo_w / 4;
      CRZO2_info.height = rrzo_h / 4;
      CRZO2_info.stride = 1000;
      CRZO2_info.pixelformat = V4L2_PIX_FMT_GREY;
      pTEST1->IMGOSetFormat(P1_BUF_CRZO2_OUT, CRZO2_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.memory_type);
    }

    if (pTEST1->m_hasRSSO2) {
      RSSO2_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RSSO2_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RSSO2_OUT);

      RSSO2_info.memory_type = V4L2_MEMORY_DMABUF;
      RSSO2_info.width = rrzo_w / 8;
      RSSO2_info.height = rrzo_h / 8;
      RSSO2_info.stride = 1000;
      RSSO2_info.pixelformat = V4L2_PIX_FMT_GREY;
      pTEST1->IMGOSetFormat(P1_BUF_RSSO2_OUT, RSSO2_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.memory_type);
    }
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent();
    pTEST1->VideoNodeSubscribeevent(pTEST1->Entityhub,
                                    V4L2_EVENT_REQUEST_DRAINED);
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               128 + (640 / pTEST1->m_capture_num) * i);
      pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                               1000 + (2333 / pTEST1->m_capture_num) * i);
      IMGO_info.crop.left = 0;
      IMGO_info.crop.top = 0;
      IMGO_info.crop.width = imgo_w;
      IMGO_info.crop.height = imgo_h;
      pTEST1->ImgSetCrop(P1_BUF_IMGO_OUT, IMGO_info);
      if (pTEST1->m_hasRRZO) {
        RRZO_info.crop.left = 0;
        RRZO_info.crop.top = 0;
        RRZO_info.crop.width = imgo_w;
        RRZO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RRZO_OUT, RRZO_info);
      }
      if (pTEST1->m_hasYUVO) {
        YUVO_info.crop.left = 0;
        YUVO_info.crop.top = 0;
        YUVO_info.crop.width = imgo_w;
        YUVO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_YUVO_OUT, YUVO_info);
      }
      if (pTEST1->m_hasCRZO1) {
        CRZO1_info.crop.left = 0;
        CRZO1_info.crop.top = 0;
        CRZO1_info.crop.width = imgo_w;
        CRZO1_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO1_OUT, CRZO1_info);
      }
      if (pTEST1->m_hasCRZO2) {
        CRZO2_info.crop.left = 0;
        CRZO2_info.crop.top = 0;
        CRZO2_info.crop.width = imgo_w;
        CRZO2_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO2_OUT, CRZO2_info);
      }
      if (pTEST1->m_hasRSSO2) {
        RSSO2_info.crop.left = 0;
        RSSO2_info.crop.top = 0;
        RSSO2_info.crop.width = imgo_w;
        RSSO2_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RSSO2_OUT, RSSO2_info);
      }
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->StreamOn();
    if (raw_num_used == 2) {
      LOGD("YM test if raw C return busy or error");
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST1->IMGOGrabFrame();
          pTEST1->ReInitRequestFD(buffer_index);
        } else {
          usleep(5000);
        }
      }
    });

    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent();
      pTEST1->VideoNodeDeqeventReqDrained(pTEST1->Entityhub);
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               128 + (640 / pTEST1->m_capture_num) * i);
      pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                               1000 + (2333 / pTEST1->m_capture_num) * i);
      IMGO_info.crop.left = 0;
      IMGO_info.crop.top = 0;
      IMGO_info.crop.width = imgo_w;
      IMGO_info.crop.height = imgo_h;
      pTEST1->ImgSetCrop(P1_BUF_IMGO_OUT, IMGO_info);
      if (pTEST1->m_hasRRZO) {
        RRZO_info.crop.left = 0;
        RRZO_info.crop.top = 0;
        RRZO_info.crop.width = imgo_w;
        RRZO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RRZO_OUT, RRZO_info);
      }
      if (pTEST1->m_hasYUVO) {
        YUVO_info.crop.left = 0;
        YUVO_info.crop.top = 0;
        YUVO_info.crop.width = imgo_w;
        YUVO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_YUVO_OUT, YUVO_info);
      }
      if (pTEST1->m_hasCRZO1) {
        CRZO1_info.crop.left = 0;
        CRZO1_info.crop.top = 0;
        CRZO1_info.crop.width = imgo_w;
        CRZO1_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO1_OUT, CRZO1_info);
      }
      if (pTEST1->m_hasCRZO2) {
        CRZO2_info.crop.left = 0;
        CRZO2_info.crop.top = 0;
        CRZO2_info.crop.width = imgo_w;
        CRZO2_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO2_OUT, CRZO2_info);
      }
      if (pTEST1->m_hasRSSO2) {
        RSSO2_info.crop.left = 0;
        RSSO2_info.crop.top = 0;
        RSSO2_info.crop.width = imgo_w;
        RSSO2_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RSSO2_OUT, RSSO2_info);
      }
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff();
    if (pTEST1->m_hasTuning) {
      pTEST1->FreeIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
    }
    pTEST1->FreeIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    if (pTEST1->m_hasRRZO)
      pTEST1->FreeIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
    if (pTEST1->m_hasYUVO)
      pTEST1->FreeIonBuffers(P1_BUF_YUVO_OUT, YUVO_info.sizeimage);
    if (pTEST1->m_hasCRZO1)
      pTEST1->FreeIonBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.sizeimage);
    if (pTEST1->m_hasCRZO2)
      pTEST1->FreeIonBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.sizeimage);
    if (pTEST1->m_hasRSSO2)
      pTEST1->FreeIonBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.sizeimage);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIonBuffer();
    TestDeint(pTEST1);
    pTEST1->TimerStop();
  });
  main.detach();
  pTEST1->SetTimerTimeout(30 * 1000);
  delete pTEST1;
  pTEST1 = NULL;
}

TEST_F(P1Test, SingleStreamWithSensor2TripletWithCrop) {
  TEST_P1* pTEST1 = new TEST_P1();
  int ccd_loaded = pTEST1->Lunch_ccd();
  ASSERT_FALSE(ccd_loaded) << " CCD init failed";
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  pTEST1->enqueued_request_num = 0;

  std::thread main([=]() {
    int media_index;
    int requestfd_idx = 0;
    int sensor_w = 5760;
    int sensor_h = 4312;
    int imgo_w = 5760;
    int imgo_h = 4312;
    int rrzo_w = 3840;
    int rrzo_h = 2160;
    int raw_num_used = 0;
    struct v4l2_subdev_format Format;
    struct p1VideoNodeInfo IMGO_info;
    struct p1VideoNodeInfo RRZO_info;
    struct p1VideoNodeInfo MetaIn_info;
    struct p1VideoNodeInfo MetaOut0_info;
    struct p1VideoNodeInfo MetaOut1_info;
    struct p1VideoNodeInfo MetaOut2_info;
    struct p1VideoNodeInfo YUVO_info;
    struct p1VideoNodeInfo CRZO1_info;
    struct p1VideoNodeInfo CRZO2_info;
    struct p1VideoNodeInfo RSSO2_info;
    pTEST1->m_mdevtag = MEDIA_CONTROLLER_P1_OUT2_SENSOR;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_enflags = META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |
                        META_OUT_2_EN | PACKED_BIN_EN | YUVO_EN | CRZO1_EN;
    pTEST1->m_hasYUVO = (pTEST1->m_enflags & YUVO_EN);
    pTEST1->m_hasCRZO1 = (pTEST1->m_enflags & CRZO1_EN);
    pTEST1->m_hasCRZO2 = (pTEST1->m_enflags & CRZO2_EN);
    pTEST1->m_hasRSSO2 = (pTEST1->m_enflags & RSSO2_EN);
    pTEST1->m_hasRRZO = (pTEST1->m_enflags & PACKED_BIN_EN);
    pTEST1->m_hasTuning = hasTuning(pTEST1->m_enflags);
    pTEST1->m_capture_num = 10;
    pTEST1->hasdumpbuf = 1;

    TestInt(pTEST1);
    media_index = pTEST1->SetupTopology();
    if (media_index < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST1->TimerStop();
      return;
    }
    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = sensor_w;
    Format.format.height = sensor_h;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSensorFormat(Format);

    Format.pad = 0;
    pTEST1->SetSenifFormat(Format);
    Format.pad = 1;
    pTEST1->SetSenifFormat(Format);

    // setting raising clk first priority for resource control
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub2,
                                   V4L2_CID_RESOURCE_PLAN_POLICY, 1, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub2, V4L2_CID_BIN_LIMITATION,
                                   0, 0);
    pTEST1->SubVideoNodeSetControl(
        pTEST1->Entityhub2, V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION, 3, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub2, V4L2_CID_FRZ_LIMITATION,
                                   100, 0);
    Format.pad = 0;
    pTEST1->SetProcEgnFormat(Format);
    Format.pad = HUB_IMGO_PAD;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = sensor_w;
    Format.format.height = sensor_h;
    Format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetProcEgnFormat(Format);
    pTEST1->SubVideoNodeGetControl(pTEST1->Entityhub2,
                                   V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION,
                                   &raw_num_used);

    pTEST1->InitIonBuffer();
    if (pTEST1->m_hasTuning) {
      MetaIn_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaIn_info.sizeimage = 48 * SZ_1K;
      MetaIn_info.pixelformat = V4L2_META_FMT_MTISP_PARAMS;

      MetaOut0_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut0_info.sizeimage = 12000 * SZ_1K;
      MetaOut0_info.pixelformat = V4L2_META_FMT_MTISP_3A;

      MetaOut1_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut1_info.sizeimage = 12000 * SZ_1K;
      MetaOut1_info.pixelformat = V4L2_META_FMT_MTISP_AF;

      MetaOut2_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut2_info.sizeimage = 12000 * SZ_1K;
      MetaOut2_info.pixelformat = V4L2_META_FMT_MTISP_LCS;

      pTEST1->AllocateIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
      pTEST1->MetaInConfig(imgo_w, imgo_h);
      pTEST1->MetaQueryCap(P1_BUF_META_IN);
      pTEST1->MetaQueryFormats(P1_BUF_META_IN);
      pTEST1->MetaSetFormat(P1_BUF_META_IN, MetaIn_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info.memory_type);
      pTEST1->MetaQueryCap(P1_BUF_META_OUT_0);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_0);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_0, MetaOut0_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_0, MetaOut0_info.memory_type);
      pTEST1->MetaQueryCap(P1_BUF_META_OUT_1);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_1);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_1, MetaOut1_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_1, MetaOut1_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_2);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_2);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_2, MetaOut2_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_2, MetaOut2_info.memory_type);
    }
    IMGO_info.sizeimage = imgo_w * imgo_h * 3;
    pTEST1->AllocateIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    pTEST1->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST1->IMGOQueryFormats(P1_BUF_IMGO_OUT);

    IMGO_info.memory_type = V4L2_MEMORY_DMABUF;
    IMGO_info.width = imgo_w;
    IMGO_info.height = imgo_h;
    IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);

    if (pTEST1->m_hasRRZO) {
      RRZO_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RRZO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RRZO_OUT);
      RRZO_info.memory_type = V4L2_MEMORY_DMABUF;
      RRZO_info.width = rrzo_w;
      RRZO_info.height = rrzo_h;
      RRZO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10F;
      pTEST1->IMGOSetFormat(P1_BUF_RRZO_OUT, RRZO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info.memory_type);
    }
    pTEST1->AllocateRequestFDs();
    pTEST1->ProcEgnSubscribeEvent();
    pTEST1->VideoNodeSubscribeevent(pTEST1->Entityhub2,
                                    V4L2_EVENT_REQUEST_DRAINED);
    if (pTEST1->m_hasYUVO) {
      YUVO_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_YUVO_OUT, YUVO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_YUVO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_YUVO_OUT);

      YUVO_info.memory_type = V4L2_MEMORY_DMABUF;
      YUVO_info.width = rrzo_w / 4;
      YUVO_info.height = rrzo_h / 4;
      YUVO_info.stride = 1000;
      YUVO_info.pixelformat = V4L2_PIX_FMT_YUYV;
      pTEST1->IMGOSetFormat(P1_BUF_YUVO_OUT, YUVO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_YUVO_OUT, YUVO_info.memory_type);
    }

    if (pTEST1->m_hasCRZO1) {
      CRZO1_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_CRZO1_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_CRZO1_OUT);

      CRZO1_info.memory_type = V4L2_MEMORY_DMABUF;
      CRZO1_info.width = rrzo_w / 8;
      CRZO1_info.height = rrzo_h / 8;
      CRZO1_info.stride = 1000;
      CRZO1_info.pixelformat = V4L2_PIX_FMT_NV21;
      pTEST1->IMGOSetFormat(P1_BUF_CRZO1_OUT, CRZO1_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.memory_type);
    }

    if (pTEST1->m_hasCRZO2) {
      CRZO2_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_CRZO2_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_CRZO2_OUT);

      CRZO2_info.memory_type = V4L2_MEMORY_DMABUF;
      CRZO2_info.width = rrzo_w / 8;
      CRZO2_info.height = rrzo_h / 8;
      CRZO2_info.stride = 1000;
      CRZO2_info.pixelformat = V4L2_PIX_FMT_YUYV;
      pTEST1->IMGOSetFormat(P1_BUF_CRZO2_OUT, CRZO2_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.memory_type);
    }

    if (pTEST1->m_hasRSSO2) {
      RSSO2_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RSSO2_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RSSO2_OUT);

      RSSO2_info.memory_type = V4L2_MEMORY_DMABUF;
      RSSO2_info.width = rrzo_w / 8;
      RSSO2_info.height = rrzo_h / 8;
      RSSO2_info.stride = 1000;
      RSSO2_info.pixelformat = V4L2_PIX_FMT_GREY;
      pTEST1->IMGOSetFormat(P1_BUF_RSSO2_OUT, RSSO2_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.memory_type);
    }
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               360 - (240 / pTEST1->m_capture_num) * i);
      pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                               3300 - (2300 / pTEST1->m_capture_num) * i);
      IMGO_info.crop.left = 0;
      IMGO_info.crop.top = 0;
      IMGO_info.crop.width = imgo_w;
      IMGO_info.crop.height = imgo_h;
      pTEST1->ImgSetCrop(P1_BUF_IMGO_OUT, IMGO_info);
      if (pTEST1->m_hasRRZO) {
        RRZO_info.crop.left = 0;
        RRZO_info.crop.top = 0;
        RRZO_info.crop.width = imgo_w;
        RRZO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RRZO_OUT, RRZO_info);
      }
      if (pTEST1->m_hasYUVO) {
        YUVO_info.crop.left = 0;
        YUVO_info.crop.top = 0;
        YUVO_info.crop.width = imgo_w;
        YUVO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_YUVO_OUT, YUVO_info);
      }
      if (pTEST1->m_hasCRZO1) {
        CRZO1_info.crop.left = 0;
        CRZO1_info.crop.top = 0;
        CRZO1_info.crop.width = imgo_w;
        CRZO1_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO1_OUT, CRZO1_info);
      }
      if (pTEST1->m_hasCRZO2) {
        CRZO2_info.crop.left = 0;
        CRZO2_info.crop.top = 0;
        CRZO2_info.crop.width = imgo_w;
        CRZO2_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO2_OUT, CRZO2_info);
      }
      if (pTEST1->m_hasRSSO2) {
        RSSO2_info.crop.left = 0;
        RSSO2_info.crop.top = 0;
        RSSO2_info.crop.width = imgo_w;
        RSSO2_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RSSO2_OUT, RSSO2_info);
      }
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->StreamOn();
    if (raw_num_used == 2) {
      LOGD("YM test if raw C return busy or error");
    }
    std::thread capture([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST1->IMGOGrabFrame();
          pTEST1->ReInitRequestFD(buffer_index);
        } else {
          usleep(5000);
        }
      }
    });

    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent();
      pTEST1->VideoNodeDeqeventReqDrained(pTEST1->Entityhub2);
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               360 - (240 / pTEST1->m_capture_num) * i);
      pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                               3300 - (2300 / pTEST1->m_capture_num) * i);
      IMGO_info.crop.left = 0;
      IMGO_info.crop.top = 0;
      IMGO_info.crop.width = imgo_w;
      IMGO_info.crop.height = imgo_h;
      pTEST1->ImgSetCrop(P1_BUF_IMGO_OUT, IMGO_info);
      if (pTEST1->m_hasRRZO) {
        RRZO_info.crop.left = 0;
        RRZO_info.crop.top = 0;
        RRZO_info.crop.width = imgo_w;
        RRZO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RRZO_OUT, RRZO_info);
      }
      if (pTEST1->m_hasYUVO) {
        YUVO_info.crop.left = 0;
        YUVO_info.crop.top = 0;
        YUVO_info.crop.width = imgo_w;
        YUVO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_YUVO_OUT, YUVO_info);
      }
      if (pTEST1->m_hasCRZO1) {
        CRZO1_info.crop.left = 0;
        CRZO1_info.crop.top = 0;
        CRZO1_info.crop.width = imgo_w;
        CRZO1_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO1_OUT, CRZO1_info);
      }
      if (pTEST1->m_hasCRZO2) {
        CRZO2_info.crop.left = 0;
        CRZO2_info.crop.top = 0;
        CRZO2_info.crop.width = imgo_w;
        CRZO2_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO2_OUT, CRZO2_info);
      }
      if (pTEST1->m_hasRSSO2) {
        RSSO2_info.crop.left = 0;
        RSSO2_info.crop.top = 0;
        RSSO2_info.crop.width = imgo_w;
        RSSO2_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RSSO2_OUT, RSSO2_info);
      }
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }

    pTEST1->test_is_running = false;
    capture.join();
    pTEST1->StreamOff();
    if (pTEST1->m_hasTuning) {
      pTEST1->FreeIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
    }
    pTEST1->FreeIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    if (pTEST1->m_hasRRZO)
      pTEST1->FreeIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
    if (pTEST1->m_hasYUVO)
      pTEST1->FreeIonBuffers(P1_BUF_YUVO_OUT, YUVO_info.sizeimage);
    if (pTEST1->m_hasCRZO1)
      pTEST1->FreeIonBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.sizeimage);
    if (pTEST1->m_hasCRZO2)
      pTEST1->FreeIonBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.sizeimage);
    if (pTEST1->m_hasRSSO2)
      pTEST1->FreeIonBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.sizeimage);
    pTEST1->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST1->UnInitIonBuffer();
    TestDeint(pTEST1);
    pTEST1->TimerStop();
  });
  main.detach();
  pTEST1->SetTimerTimeout(30000);
  delete pTEST1;
  pTEST1 = NULL;
}
TEST_F(P1Test, TwoStreamWithSensorMultiFramesMainwithBCSubwithA) {
  TEST_P1* pTEST1 = new TEST_P1();
  int ccd_loaded = pTEST1->Lunch_ccd();
  ASSERT_FALSE(ccd_loaded) << " CCD init failed";
  TEST_P1* pTEST2 = new TEST_P1();
  pTEST1->timer_clear = false;
  pTEST1->test_is_running = true;
  pTEST2->test_is_running = true;
  pTEST1->enqueued_request_num = 0;
  pTEST2->enqueued_request_num = 0;
  int status = 0;
  std::thread main([=]() {
    int media_index1;
    int media_index2;
    int requestfd_idx = 0;
    int sensor_w = 4000;
    int sensor_h = 3000;
    int imgo_w = 2880;
    int imgo_h = 2156;
    int sensor_code = 0x1001300f;
    int rrzo_w = 1920;
    int rrzo_h = 1080;

    int sensor2_w = 2880;
    int sensor2_h = 2156;
    int imgo2_w = 2880;
    int imgo2_h = 2156;
    int rrzo2_w = 1920;
    int rrzo2_h = 1080;
    struct v4l2_subdev_format Format, Format2;
    struct p1VideoNodeInfo IMGO_info, IMGO_info2;
    struct p1VideoNodeInfo RRZO_info, RRZO_info2;
    struct p1VideoNodeInfo MetaIn_info, MetaIn_info2;
    struct p1VideoNodeInfo MetaOut0_info, MetaOut0_info2;
    struct p1VideoNodeInfo MetaOut1_info, MetaOut1_info2;
    struct p1VideoNodeInfo MetaOut2_info, MetaOut2_info2;
    struct p1VideoNodeInfo YUVO_info, YUVO_info2;
    struct p1VideoNodeInfo CRZO1_info, CRZO1_info2;
    struct p1VideoNodeInfo CRZO2_info, CRZO2_info2;
    struct p1VideoNodeInfo RSSO2_info, RSSO2_info2;

    pTEST1->m_mdevtag = MEDIA_CONTROLLER_P1_OUT1_SENSOR;
    pTEST1->m_num_buffers = 3;
    pTEST1->m_enflags = META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |
                        META_OUT_2_EN | PACKED_BIN_EN | YUVO_EN | CRZO1_EN;
    pTEST1->m_hasRRZO = (pTEST1->m_enflags & PACKED_BIN_EN);
    pTEST1->m_hasYUVO = (pTEST1->m_enflags & YUVO_EN);
    pTEST1->m_hasCRZO1 = (pTEST1->m_enflags & CRZO1_EN);
    pTEST1->m_hasCRZO2 = (pTEST1->m_enflags & CRZO2_EN);
    pTEST1->m_hasRSSO2 = (pTEST1->m_enflags & RSSO2_EN);
    pTEST1->m_hasTuning = hasTuning(pTEST1->m_enflags);
    pTEST1->m_capture_num = 10;
    pTEST1->hasdumpbuf = 1;

    pTEST2->m_mdevtag = MEDIA_CONTROLLER_P1_OUT2_SENSOR;
    pTEST2->m_num_buffers = 3;
    pTEST2->m_enflags = META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |
                        META_OUT_2_EN | PACKED_BIN_EN | YUVO_EN | CRZO1_EN;
    pTEST2->m_hasRRZO = (pTEST2->m_enflags & PACKED_BIN_EN);
    pTEST2->m_hasYUVO = (pTEST2->m_enflags & YUVO_EN);
    pTEST2->m_hasCRZO1 = (pTEST2->m_enflags & CRZO1_EN);
    pTEST2->m_hasCRZO2 = (pTEST2->m_enflags & CRZO2_EN);
    pTEST2->m_hasRSSO2 = (pTEST2->m_enflags & RSSO2_EN);
    pTEST2->m_hasTuning = hasTuning(pTEST2->m_enflags);
    pTEST2->m_capture_num = 10;
    pTEST2->hasdumpbuf = 1;

    TestInt(pTEST1);
    media_index1 = pTEST1->SetupTopology();
    if (media_index1 < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST1->TimerStop();
      return;
    }

    TestInt(pTEST2);
    media_index2 = pTEST2->SetupTopology();
    if (media_index2 < 0) {
      pTEST1->CloseMediadev();
      TestDeint(pTEST1);
      pTEST2->CloseMediadev();
      TestDeint(pTEST2);
      pTEST1->TimerStop();
      return;
    }
    /*Config Sensor subdev*/
    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = sensor_w;
    Format.format.height = sensor_h;
    Format.format.code = sensor_code;
    Format.format.field = V4L2_FIELD_NONE;
    pTEST1->SetSensorFormat(Format);
    Format2.pad = 0;
    Format2.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format2.format.width = sensor2_w;
    Format2.format.height = sensor2_h;
    Format2.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
    Format2.format.field = V4L2_FIELD_NONE;
    pTEST2->SetSensorFormat(Format2);
    /*Config Seninf subdev*/
    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST1->SetSenifFormat(Format);
    Format2.pad = 0;
    Format2.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST2->SetSenifFormat(Format2);
    Format.pad = 1;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST1->SetSenifFormat(Format);
    Format2.pad = 1;
    Format2.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST2->SetSenifFormat(Format2);

    /* Resource control for RAWs*/
    // setting raising clk first priority for resource control - QRP
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub,
                                   V4L2_CID_RESOURCE_PLAN_POLICY, 0, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub, V4L2_CID_BIN_LIMITATION,
                                   0, 0);
    pTEST1->SubVideoNodeSetControl(
        pTEST1->Entityhub, V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION, 2, 0);
    pTEST1->SubVideoNodeSetControl(pTEST1->Entityhub, V4L2_CID_FRZ_LIMITATION,
                                   100, 0);
    // setting raising clk first priority for resource control - QRP
    pTEST2->SubVideoNodeSetControl(pTEST2->Entityhub2,
                                   V4L2_CID_RESOURCE_PLAN_POLICY, 0, 0);
    pTEST2->SubVideoNodeSetControl(pTEST2->Entityhub2, V4L2_CID_BIN_LIMITATION,
                                   0, 0);
    pTEST2->SubVideoNodeSetControl(
        pTEST2->Entityhub2, V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION, 1, 0);
    pTEST2->SubVideoNodeSetControl(pTEST2->Entityhub2, V4L2_CID_FRZ_LIMITATION,
                                   100, 0);

    /*Config RAWs subdev*/
    Format.pad = 0;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST1->SetProcEgnFormat(Format);
    Format2.pad = 0;
    Format2.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    pTEST2->SetProcEgnFormat(Format2);

    Format.pad = HUB_IMGO_PAD;
    Format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format.format.width = sensor_w;
    Format.format.height = sensor_h;
    pTEST1->SetProcEgnFormat(Format);
    Format2.pad = HUB_IMGO_PAD;
    Format2.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    Format2.format.width = sensor2_w;
    Format2.format.height = sensor2_h;
    pTEST2->SetProcEgnFormat(Format2);

    /*init video devices*/
    pTEST1->InitIonBuffer();
    IMGO_info.sizeimage = imgo_w * imgo_h * 3;
    pTEST1->AllocateIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    pTEST1->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST1->IMGOQueryFormats(P1_BUF_IMGO_OUT);
    IMGO_info.memory_type = V4L2_MEMORY_DMABUF;
    IMGO_info.width = imgo_w;
    IMGO_info.height = imgo_h;
    IMGO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    pTEST1->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info);
    pTEST1->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info.memory_type);

    pTEST2->InitIonBuffer();
    IMGO_info2.sizeimage = imgo2_w * imgo2_h * 3;
    pTEST2->AllocateIonBuffers(P1_BUF_IMGO_OUT, IMGO_info2.sizeimage);
    pTEST2->IMGOQueryCap(P1_BUF_IMGO_OUT);
    pTEST2->IMGOQueryFormats(P1_BUF_IMGO_OUT);
    IMGO_info2.memory_type = V4L2_MEMORY_DMABUF;
    IMGO_info2.width = imgo2_w;
    IMGO_info2.height = imgo2_h;
    IMGO_info2.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
    pTEST2->IMGOSetFormat(P1_BUF_IMGO_OUT, IMGO_info2);
    pTEST2->IMGOSetupBuffers(P1_BUF_IMGO_OUT, IMGO_info2.memory_type);

    if (pTEST1->m_hasTuning && pTEST2->m_hasTuning) {
      MetaIn_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaIn_info.sizeimage = 48 * SZ_1K;
      MetaIn_info.pixelformat = V4L2_META_FMT_MTISP_PARAMS;

      MetaOut0_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut0_info.sizeimage = 12000 * SZ_1K;
      MetaOut0_info.pixelformat = V4L2_META_FMT_MTISP_3A;

      MetaOut1_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut1_info.sizeimage = 12000 * SZ_1K;
      MetaOut1_info.pixelformat = V4L2_META_FMT_MTISP_AF;

      MetaOut2_info.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut2_info.sizeimage = 12000 * SZ_1K;
      MetaOut2_info.pixelformat = V4L2_META_FMT_MTISP_LCS;

      MetaIn_info2.memory_type = V4L2_MEMORY_DMABUF;
      MetaIn_info2.sizeimage = 48 * SZ_1K;
      MetaIn_info2.pixelformat = V4L2_META_FMT_MTISP_PARAMS;

      MetaOut0_info2.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut0_info2.sizeimage = 12000 * SZ_1K;
      MetaOut0_info2.pixelformat = V4L2_META_FMT_MTISP_3A;

      MetaOut1_info2.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut1_info2.sizeimage = 12000 * SZ_1K;
      MetaOut1_info2.pixelformat = V4L2_META_FMT_MTISP_AF;

      MetaOut2_info2.memory_type = V4L2_MEMORY_DMABUF;
      MetaOut2_info2.sizeimage = 12000 * SZ_1K;
      MetaOut2_info2.pixelformat = V4L2_META_FMT_MTISP_LCS;
      // rawa
      pTEST1->AllocateIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->AllocateIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
      pTEST1->MetaInConfig(imgo_w, imgo_h);

      pTEST1->MetaQueryCap(P1_BUF_META_IN);
      pTEST1->MetaQueryFormats(P1_BUF_META_IN);
      pTEST1->MetaSetFormat(P1_BUF_META_IN, MetaIn_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_0);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_0);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_0, MetaOut0_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_0, MetaOut0_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_1);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_1);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_1, MetaOut1_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_1, MetaOut1_info.memory_type);

      pTEST1->MetaQueryCap(P1_BUF_META_OUT_2);
      pTEST1->MetaQueryFormats(P1_BUF_META_OUT_2);
      pTEST1->MetaSetFormat(P1_BUF_META_OUT_2, MetaOut2_info);
      pTEST1->MetaSetupBuffers(P1_BUF_META_OUT_2, MetaOut2_info.memory_type);
      // rawb
      pTEST2->AllocateIonBuffers(P1_BUF_META_IN, MetaIn_info2.sizeimage);
      pTEST2->AllocateIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info2.sizeimage);
      pTEST2->AllocateIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info2.sizeimage);
      pTEST2->AllocateIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info2.sizeimage);
      pTEST2->MetaInConfig(imgo2_w, imgo2_h);

      pTEST2->MetaQueryCap(P1_BUF_META_IN);
      pTEST2->MetaQueryFormats(P1_BUF_META_IN);
      pTEST2->MetaSetFormat(P1_BUF_META_IN, MetaIn_info2);
      pTEST2->MetaSetupBuffers(P1_BUF_META_IN, MetaIn_info2.memory_type);

      pTEST2->MetaQueryCap(P1_BUF_META_OUT_0);
      pTEST2->MetaQueryFormats(P1_BUF_META_OUT_0);
      pTEST2->MetaSetFormat(P1_BUF_META_OUT_0, MetaOut0_info2);
      pTEST2->MetaSetupBuffers(P1_BUF_META_OUT_0, MetaOut0_info2.memory_type);

      pTEST2->MetaQueryCap(P1_BUF_META_OUT_1);
      pTEST2->MetaQueryFormats(P1_BUF_META_OUT_1);
      pTEST2->MetaSetFormat(P1_BUF_META_OUT_1, MetaOut1_info2);
      pTEST2->MetaSetupBuffers(P1_BUF_META_OUT_1, MetaOut1_info2.memory_type);

      pTEST2->MetaQueryCap(P1_BUF_META_OUT_2);
      pTEST2->MetaQueryFormats(P1_BUF_META_OUT_2);
      pTEST2->MetaSetFormat(P1_BUF_META_OUT_2, MetaOut2_info2);
      pTEST2->MetaSetupBuffers(P1_BUF_META_OUT_2, MetaOut2_info2.memory_type);
    }

    if (pTEST1->m_hasRRZO && pTEST2->m_hasRRZO) {
      RRZO_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RRZO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RRZO_OUT);

      RRZO_info.memory_type = V4L2_MEMORY_DMABUF;
      RRZO_info.width = rrzo_w;
      RRZO_info.height = rrzo_h;
      RRZO_info.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10F;
      pTEST1->IMGOSetFormat(P1_BUF_RRZO_OUT, RRZO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info.memory_type);

      RRZO_info2.sizeimage = rrzo2_w * rrzo2_h * 3;
      pTEST2->AllocateIonBuffers(P1_BUF_RRZO_OUT, RRZO_info2.sizeimage);
      pTEST2->IMGOQueryCap(P1_BUF_RRZO_OUT);
      pTEST2->IMGOQueryFormats(P1_BUF_RRZO_OUT);

      RRZO_info2.memory_type = V4L2_MEMORY_DMABUF;
      RRZO_info2.width = rrzo2_w;
      RRZO_info2.height = rrzo2_h;
      RRZO_info2.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10F;
      pTEST2->IMGOSetFormat(P1_BUF_RRZO_OUT, RRZO_info2);
      pTEST2->IMGOSetupBuffers(P1_BUF_RRZO_OUT, RRZO_info2.memory_type);
    }
    if (pTEST1->m_hasYUVO) {
      YUVO_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_YUVO_OUT, YUVO_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_YUVO_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_YUVO_OUT);

      YUVO_info.memory_type = V4L2_MEMORY_DMABUF;
      YUVO_info.width = rrzo_w / 2;
      YUVO_info.height = rrzo_h / 2;
      YUVO_info.stride = 1000;
      YUVO_info.pixelformat = V4L2_PIX_FMT_YUYV;
      pTEST1->IMGOSetFormat(P1_BUF_YUVO_OUT, YUVO_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_YUVO_OUT, YUVO_info.memory_type);
    }
    if (pTEST2->m_hasYUVO) {
      YUVO_info2.sizeimage = rrzo2_w * rrzo2_h * 3;
      pTEST2->AllocateIonBuffers(P1_BUF_YUVO_OUT, YUVO_info2.sizeimage);
      pTEST2->IMGOQueryCap(P1_BUF_YUVO_OUT);
      pTEST2->IMGOQueryFormats(P1_BUF_YUVO_OUT);

      YUVO_info2.memory_type = V4L2_MEMORY_DMABUF;
      YUVO_info2.width = rrzo2_w / 2;
      YUVO_info2.height = rrzo2_h / 2;
      YUVO_info2.stride = 1000;
      YUVO_info2.pixelformat = V4L2_PIX_FMT_YUYV;
      pTEST2->IMGOSetFormat(P1_BUF_YUVO_OUT, YUVO_info2);
      pTEST2->IMGOSetupBuffers(P1_BUF_YUVO_OUT, YUVO_info2.memory_type);
    }
    if (pTEST1->m_hasCRZO1) {
      CRZO1_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_CRZO1_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_CRZO1_OUT);

      CRZO1_info.memory_type = V4L2_MEMORY_DMABUF;
      CRZO1_info.width = rrzo_w / 8;
      CRZO1_info.height = rrzo_h / 8;
      CRZO1_info.stride = 1000;
      CRZO1_info.pixelformat = V4L2_PIX_FMT_YUYV;
      pTEST1->IMGOSetFormat(P1_BUF_CRZO1_OUT, CRZO1_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.memory_type);
    }
    if (pTEST2->m_hasCRZO1) {
      CRZO1_info2.sizeimage = rrzo2_w * rrzo2_h * 3;
      pTEST2->AllocateIonBuffers(P1_BUF_CRZO1_OUT, CRZO1_info2.sizeimage);
      pTEST2->IMGOQueryCap(P1_BUF_CRZO1_OUT);
      pTEST2->IMGOQueryFormats(P1_BUF_CRZO1_OUT);

      CRZO1_info2.memory_type = V4L2_MEMORY_DMABUF;
      CRZO1_info2.width = rrzo2_w / 8;
      CRZO1_info2.height = rrzo2_h / 8;
      CRZO1_info2.stride = 1000;
      CRZO1_info2.pixelformat = V4L2_PIX_FMT_YUYV;
      pTEST2->IMGOSetFormat(P1_BUF_CRZO1_OUT, CRZO1_info2);
      pTEST2->IMGOSetupBuffers(P1_BUF_CRZO1_OUT, CRZO1_info2.memory_type);
    }

    if (pTEST1->m_hasCRZO2) {
      CRZO2_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_CRZO2_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_CRZO2_OUT);

      CRZO2_info.memory_type = V4L2_MEMORY_DMABUF;
      CRZO2_info.width = rrzo_w / 4;
      CRZO2_info.height = rrzo_h / 4;
      CRZO2_info.stride = 1000;
      CRZO2_info.pixelformat = V4L2_PIX_FMT_GREY;
      pTEST1->IMGOSetFormat(P1_BUF_CRZO2_OUT, CRZO2_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.memory_type);
    }

    if (pTEST1->m_hasRSSO2) {
      RSSO2_info.sizeimage = rrzo_w * rrzo_h * 3;
      pTEST1->AllocateIonBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.sizeimage);
      pTEST1->IMGOQueryCap(P1_BUF_RSSO2_OUT);
      pTEST1->IMGOQueryFormats(P1_BUF_RSSO2_OUT);

      RSSO2_info.memory_type = V4L2_MEMORY_DMABUF;
      RSSO2_info.width = rrzo_w / 8;
      RSSO2_info.height = rrzo_h / 8;
      RSSO2_info.stride = 1000;
      RSSO2_info.pixelformat = V4L2_PIX_FMT_GREY;
      pTEST1->IMGOSetFormat(P1_BUF_RSSO2_OUT, RSSO2_info);
      pTEST1->IMGOSetupBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.memory_type);
    }
    pTEST1->AllocateRequestFDs();
    pTEST2->AllocateRequestFDs();

    // stream1 on

    pTEST1->ProcEgnSubscribeEvent();
    pTEST1->StreamOn();

    std::thread capture1([=]() {
      while (pTEST1->test_is_running || (pTEST1->enqueued_request_num > 0)) {
        if (pTEST1->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST1->IMGOGrabFrame();
          pTEST1->ReInitRequestFD(buffer_index);
        } else {
          usleep(5000);
        }
      }
    });
    // stream1 put 3 request
    for (int i = 0; i < pTEST1->m_num_buffers; i++) {
      pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               128 + (640 / pTEST1->m_capture_num) * i);
      pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                               1000 + (2333 / pTEST1->m_capture_num) * i);
      IMGO_info.crop.left = 0;
      IMGO_info.crop.top = 0;
      IMGO_info.crop.width = imgo_w;
      IMGO_info.crop.height = imgo_h;
      pTEST1->ImgSetCrop(P1_BUF_IMGO_OUT, IMGO_info);
      if (pTEST1->m_hasRRZO) {
        RRZO_info.crop.left = 0;
        RRZO_info.crop.top = 0;
        RRZO_info.crop.width = imgo_w;
        RRZO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RRZO_OUT, RRZO_info);
      }
      if (pTEST1->m_hasYUVO) {
        YUVO_info.crop.left = 0;
        YUVO_info.crop.top = 0;
        YUVO_info.crop.width = imgo_w;
        YUVO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_YUVO_OUT, YUVO_info);
      }
      if (pTEST1->m_hasCRZO1) {
        CRZO1_info.crop.left = 0;
        CRZO1_info.crop.top = 0;
        CRZO1_info.crop.width = imgo_w;
        CRZO1_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO1_OUT, CRZO1_info);
      }

      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
    }
    // stream2 on

    pTEST2->ProcEgnSubscribeEvent();
    pTEST2->StreamOn();

    std::thread capture2([=]() {
      while (pTEST2->test_is_running || (pTEST2->enqueued_request_num > 0)) {
        if (pTEST2->enqueued_request_num > 0) {
          int buffer_index;
          buffer_index = pTEST2->IMGOGrabFrame();
          pTEST2->ReInitRequestFD(buffer_index);
        } else {
          usleep(5000);
        }
      }
    });
    for (int i = 0; i < pTEST2->m_num_buffers; i++) {
      pTEST2->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               128 + (640 / pTEST2->m_capture_num) * i);
      pTEST2->SetSensorControl(V4L2_CID_EXPOSURE,
                               1000 + (2333 / pTEST2->m_capture_num) * i);
      IMGO_info2.crop.left = 0;
      IMGO_info2.crop.top = 0;
      IMGO_info2.crop.width = imgo2_w;
      IMGO_info2.crop.height = imgo2_h;
      pTEST2->ImgSetCrop(P1_BUF_IMGO_OUT, IMGO_info2);
      if (pTEST2->m_hasRRZO) {
        RRZO_info2.crop.left = 0;
        RRZO_info2.crop.top = 0;
        RRZO_info2.crop.width = imgo2_w;
        RRZO_info2.crop.height = imgo2_h;
        pTEST2->ImgSetCrop(P1_BUF_RRZO_OUT, RRZO_info2);
      }
      if (pTEST2->m_hasYUVO) {
        YUVO_info2.crop.left = 0;
        YUVO_info2.crop.top = 0;
        YUVO_info2.crop.width = imgo2_w;
        YUVO_info2.crop.height = imgo2_h;
        pTEST2->ImgSetCrop(P1_BUF_YUVO_OUT, YUVO_info2);
      }
      if (pTEST2->m_hasCRZO1) {
        CRZO1_info2.crop.left = 0;
        CRZO1_info2.crop.top = 0;
        CRZO1_info2.crop.width = imgo2_w;
        CRZO1_info2.crop.height = imgo2_h;
        pTEST2->ImgSetCrop(P1_BUF_CRZO1_OUT, CRZO1_info2);
      }

      pTEST2->IMGOPutFrame();
      pTEST2->QueueRequestFD();
    }
    for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
      pTEST1->ProcEgnDequeueEvent();
      while (!(pTEST1->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      pTEST1->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               64 + (96 / pTEST1->m_capture_num) * i);
      pTEST1->SetSensorControl(V4L2_CID_EXPOSURE,
                               5000 + (6550 / pTEST1->m_capture_num) * i);
      IMGO_info.crop.left = 0;
      IMGO_info.crop.top = 0;
      IMGO_info.crop.width = imgo_w;
      IMGO_info.crop.height = imgo_h;
      pTEST1->ImgSetCrop(P1_BUF_IMGO_OUT, IMGO_info);
      if (pTEST1->m_hasRRZO) {
        RRZO_info.crop.left = 0;
        RRZO_info.crop.top = 0;
        RRZO_info.crop.width = imgo_w;
        RRZO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_RRZO_OUT, RRZO_info);
      }
      if (pTEST1->m_hasYUVO) {
        YUVO_info.crop.left = 0;
        YUVO_info.crop.top = 0;
        YUVO_info.crop.width = imgo_w;
        YUVO_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_YUVO_OUT, YUVO_info);
      }
      if (pTEST1->m_hasCRZO1) {
        CRZO1_info.crop.left = 0;
        CRZO1_info.crop.top = 0;
        CRZO1_info.crop.width = imgo_w;
        CRZO1_info.crop.height = imgo_h;
        pTEST1->ImgSetCrop(P1_BUF_CRZO1_OUT, CRZO1_info);
      }
      pTEST1->IMGOPutFrame();
      pTEST1->QueueRequestFD();
      pTEST2->ProcEgnDequeueEvent();
      while (!(pTEST2->IsRequestFDAvailable())) {
        LOGD("request_fd is not available now");
        usleep(5000);
      }
      pTEST2->SetSensorControl(V4L2_CID_ANALOGUE_GAIN,
                               64 + (96 / pTEST2->m_capture_num) * i);
      pTEST2->SetSensorControl(V4L2_CID_EXPOSURE,
                               5000 + (6550 / pTEST2->m_capture_num) * i);
      IMGO_info2.crop.left = 0;
      IMGO_info2.crop.top = 0;
      IMGO_info2.crop.width = imgo2_w;
      IMGO_info2.crop.height = imgo2_h;
      pTEST2->ImgSetCrop(P1_BUF_IMGO_OUT, IMGO_info2);
      if (pTEST2->m_hasRRZO) {
        RRZO_info2.crop.left = 0;
        RRZO_info2.crop.top = 0;
        RRZO_info2.crop.width = imgo2_w;
        RRZO_info2.crop.height = imgo2_h;
        pTEST2->ImgSetCrop(P1_BUF_RRZO_OUT, RRZO_info2);
      }
      if (pTEST2->m_hasYUVO) {
        YUVO_info2.crop.left = 0;
        YUVO_info2.crop.top = 0;
        YUVO_info2.crop.width = imgo2_w;
        YUVO_info2.crop.height = imgo2_h;
        pTEST2->ImgSetCrop(P1_BUF_YUVO_OUT, YUVO_info2);
      }
      if (pTEST2->m_hasCRZO1) {
        CRZO1_info2.crop.left = 0;
        CRZO1_info2.crop.top = 0;
        CRZO1_info2.crop.width = imgo2_w;
        CRZO1_info2.crop.height = imgo2_h;
        pTEST2->ImgSetCrop(P1_BUF_CRZO1_OUT, CRZO1_info2);
      }
      pTEST2->IMGOPutFrame();
      pTEST2->QueueRequestFD();
    }

    // stream1 off
    pTEST1->test_is_running = false;
    capture1.join();
    pTEST1->StreamOff();
    if (pTEST1->m_hasTuning) {
      pTEST1->FreeIonBuffers(P1_BUF_META_IN, MetaIn_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info.sizeimage);
      pTEST1->FreeIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info.sizeimage);
    }
    pTEST1->FreeIonBuffers(P1_BUF_IMGO_OUT, IMGO_info.sizeimage);
    if (pTEST1->m_hasRRZO)
      pTEST1->FreeIonBuffers(P1_BUF_RRZO_OUT, RRZO_info.sizeimage);
    if (pTEST1->m_hasYUVO)
      pTEST1->FreeIonBuffers(P1_BUF_YUVO_OUT, YUVO_info.sizeimage);
    if (pTEST1->m_hasCRZO1)
      pTEST1->FreeIonBuffers(P1_BUF_CRZO1_OUT, CRZO1_info.sizeimage);
    if (pTEST1->m_hasCRZO2)
      pTEST1->FreeIonBuffers(P1_BUF_CRZO2_OUT, CRZO2_info.sizeimage);
    if (pTEST1->m_hasRSSO2)
      pTEST1->FreeIonBuffers(P1_BUF_RSSO2_OUT, RSSO2_info.sizeimage);
    pTEST1->CloseRequestFDs();

    // stream2 off
    pTEST2->test_is_running = false;
    capture2.join();
    pTEST2->StreamOff();
    if (pTEST2->m_hasTuning) {
      pTEST2->FreeIonBuffers(P1_BUF_META_IN, MetaIn_info2.sizeimage);
      pTEST2->FreeIonBuffers(P1_BUF_META_OUT_0, MetaOut0_info2.sizeimage);
      pTEST2->FreeIonBuffers(P1_BUF_META_OUT_1, MetaOut1_info2.sizeimage);
      pTEST2->FreeIonBuffers(P1_BUF_META_OUT_2, MetaOut2_info2.sizeimage);
    }
    pTEST2->FreeIonBuffers(P1_BUF_IMGO_OUT, IMGO_info2.sizeimage);
    if (pTEST2->m_hasRRZO)
      pTEST2->FreeIonBuffers(P1_BUF_RRZO_OUT, RRZO_info2.sizeimage);
    if (pTEST2->m_hasYUVO)
      pTEST2->FreeIonBuffers(P1_BUF_YUVO_OUT, YUVO_info2.sizeimage);
    if (pTEST2->m_hasCRZO1)
      pTEST2->FreeIonBuffers(P1_BUF_CRZO1_OUT, CRZO1_info2.sizeimage);
    if (pTEST2->m_hasCRZO2)
      pTEST2->FreeIonBuffers(P1_BUF_CRZO2_OUT, CRZO2_info2.sizeimage);
    if (pTEST2->m_hasRSSO2)
      pTEST2->FreeIonBuffers(P1_BUF_RSSO2_OUT, RSSO2_info2.sizeimage);
    pTEST2->CloseRequestFDs();

    pTEST1->CloseMediadev();
    pTEST2->CloseMediadev();
    pTEST1->UnInitIonBuffer();
    pTEST2->UnInitIonBuffer();
    TestDeint(pTEST1);
    TestDeint(pTEST2);
    pTEST1->TimerStop();
  });
  main.detach();
  pTEST1->SetTimerTimeout(30000);
  delete pTEST1;
  delete pTEST2;
  pTEST1 = NULL;
  pTEST2 = NULL;
}

// TEST_F(P1Test, DISABLED_Others)
TEST_F(P1Test, Others) {
  TEST_P1* pTEST1 = new TEST_P1();
  pTEST1->timer_clear = false;
  pTEST1->m_mdevtag = MEDIA_CONTROLLER_P1_OUT1;

  std::thread t([=]() {
    TestInt(pTEST1);
    ASSERT_EQ(0, pTEST1->GetMediaTopology());
    TestDeint(pTEST1);
    pTEST1->TimerStop();
  });
  t.detach();
  pTEST1->SetTimerTimeout(10000);
  delete pTEST1;
  pTEST1 = NULL;
}
