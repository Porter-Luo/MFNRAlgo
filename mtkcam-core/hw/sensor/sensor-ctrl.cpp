// Copyright (c) 2020 MediaTek Inc.

#define LOG_TAG "SensorCtrl"

#include <errno.h>
#include <fcntl.h>
#include <linux/types.h>
#include <linux/videodev2.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/types.h>

#include "kernel-headers/imgsensor-user_vnd.h"
#include "kernel-headers/kd_imgsensor_define_v4l2_vnd.h"
#include "include/sensor-ctrl.h"

#include "include/MyUtils.h"

int sensor_ctrl_g_debug_log_more() {
  int debug_log_predefined = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.sensor.log_more", 0);

  return debug_log_predefined;
}

int sensor_ctrl_g_stagger_max_exp_time(int fd,
            struct mtk_stagger_max_exp_time* info) {
  int ret;

  ret = ioctl(fd, VIDIOC_MTK_G_MAX_EXPOSURE, info);

  return ret;
}

int sensor_ctrl_g_max_exp_line(int fd,
            struct mtk_max_exp_line* info) {
  int ret;

  ret = ioctl(fd, VIDIOC_MTK_G_MAX_EXPOSURE_LINE, info);

  return ret;
}

int sensor_ctrl_g_ana_gain_table(int fd, struct mtk_ana_gain_table* info) {
  int ret;

  if (info->size && info->p_buf)
    return 0;

  ret = ::ioctl(fd, VIDIOC_MTK_G_ANA_GAIN_TABLE_SIZE, info);
  if (ret)
    return ret;

  if (!info->size)
    return 0;

  info->p_buf = reinterpret_cast<__u32*>(malloc(info->size));

  ret = ::ioctl(fd, VIDIOC_MTK_G_ANA_GAIN_TABLE, info);
  if (ret)
    free(info->p_buf);

  return ret;
}

int sensor_ctrl_g_temperature(int fd, int* val) {
  int ret;
  struct v4l2_ext_controls ext_ctrls;
  struct v4l2_ext_control ext_ctrl;

  memset(&ext_ctrls, 0, sizeof(ext_ctrls));
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));

  ext_ctrls.count = 1;
  ext_ctrls.controls = &ext_ctrl;

  ext_ctrl.id = V4L2_CID_MTK_TEMPERATURE;

  ret = ::ioctl(fd, VIDIOC_G_EXT_CTRLS, &ext_ctrls);
  if (!ret)
    *val = ext_ctrl.value;

  return ret;
}

int sensor_ctrl_g_exposure_margin(int fd, struct mtk_exp_margin* info) {
  int ret;

  ret = ::ioctl(fd, VIDIOC_MTK_G_EXPOSURE_MARGIN_BY_SCENARIO, info);

  return ret;
}

int sensor_ctrl_g_do_not_power_on(int fd, int* val) {
  int ret;
  struct v4l2_ext_controls ext_ctrls;
  struct v4l2_ext_control ext_ctrl;

  memset(&ext_ctrls, 0, sizeof(ext_ctrls));
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));

  ext_ctrls.count = 1;
  ext_ctrls.controls = &ext_ctrl;

  ext_ctrl.id = V4L2_CID_MTK_DO_NOT_POWER_ON;

  ret = ::ioctl(fd, VIDIOC_G_EXT_CTRLS, &ext_ctrls);
  if (!ret)
    *val = ext_ctrl.value;

  return ret;
}

int sensor_ctrl_s_cid_val(int fd, int req_fd, __u32 cid, __u32 val) {
  int ret;
  struct v4l2_ext_controls ext_ctrls;
  struct v4l2_ext_control ext_ctrl;

  memset(&ext_ctrls, 0, sizeof(ext_ctrls));
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));

  if (req_fd >= 0) {
    ext_ctrls.which = V4L2_CTRL_WHICH_REQUEST_VAL;
    ext_ctrls.request_fd = req_fd;
  }

  ext_ctrls.count = 1;
  ext_ctrls.controls = &ext_ctrl;

  ext_ctrl.id = cid;
  ext_ctrl.value = val;

  ret = ::ioctl(fd, VIDIOC_S_EXT_CTRLS, &ext_ctrls);

  return ret;
}

int sensor_ctrl_s_anti_flicker(int fd, int req_fd, int en) {
  return sensor_ctrl_s_cid_val(fd, req_fd, V4L2_CID_MTK_ANTI_FLICKER, en);
}

int sensor_ctrl_s_shutter_gain_sync(int fd,
                                    int req_fd,
                                    __u32 shutter,
                                    __u32 gain) {
  int ret;
  struct v4l2_ext_controls ext_ctrls;
  struct v4l2_ext_control ext_ctrl;
  struct mtk_shutter_gain_sync info;

  info.shutter = shutter;
  info.gain = gain;

  memset(&ext_ctrls, 0, sizeof(ext_ctrls));
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));

  if (req_fd >= 0) {
    ext_ctrls.which = V4L2_CTRL_WHICH_REQUEST_VAL;
    ext_ctrls.request_fd = req_fd;
  }

  ext_ctrls.count = 1;
  ext_ctrls.controls = &ext_ctrl;

  ext_ctrl.id = V4L2_CID_MTK_SHUTTER_GAIN_SYNC;
  ext_ctrl.size = sizeof(info);
  ext_ctrl.ptr = &info;

  ret = ::ioctl(fd, VIDIOC_S_EXT_CTRLS, &ext_ctrls);

  return ret;
}

int sensor_ctrl_s_dual_gain(int fd, int req_fd, __u32 le_gain, __u32 se_gain) {
  int ret;
  struct v4l2_ext_controls ext_ctrls;
  struct v4l2_ext_control ext_ctrl;
  struct mtk_dual_gain info;

  info.le_gain = le_gain;
  info.se_gain = se_gain;

  memset(&ext_ctrls, 0, sizeof(ext_ctrls));
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));

  if (req_fd >= 0) {
    ext_ctrls.which = V4L2_CTRL_WHICH_REQUEST_VAL;
    ext_ctrls.request_fd = req_fd;
  }

  ext_ctrls.count = 1;
  ext_ctrls.controls = &ext_ctrl;

  ext_ctrl.id = V4L2_CID_MTK_DUAL_GAIN;
  ext_ctrl.size = sizeof(info);
  ext_ctrl.ptr = &info;

  ret = ::ioctl(fd, VIDIOC_S_EXT_CTRLS, &ext_ctrls);

  return ret;
}

int sensor_ctrl_s_test_pattern(int fd, int req_fd, __u32 sel) {
  return sensor_ctrl_s_cid_val(fd, req_fd, V4L2_CID_TEST_PATTERN, sel);
}

int sensor_ctrl_s_shutter_frame_length(int fd,
                                       int req_fd,
                                       __u32 shutter,
                                       __u32 frame_length,
                                       __u32 auto_extend_en) {
  int ret;
  struct v4l2_ext_controls ext_ctrls;
  struct v4l2_ext_control ext_ctrl;
  struct mtk_shutter_frame_length info;

  info.shutter = shutter;
  info.frame_length = frame_length;
  info.auto_extend_en = auto_extend_en;

  memset(&ext_ctrls, 0, sizeof(ext_ctrls));
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));

  if (req_fd >= 0) {
    ext_ctrls.which = V4L2_CTRL_WHICH_REQUEST_VAL;
    ext_ctrls.request_fd = req_fd;
  }

  ext_ctrls.count = 1;
  ext_ctrls.controls = &ext_ctrl;

  ext_ctrl.id = V4L2_CID_MTK_SHUTTER_FRAME_LENGTH;
  ext_ctrl.size = sizeof(info);
  ext_ctrl.ptr = &info;

  ret = ::ioctl(fd, VIDIOC_S_EXT_CTRLS, &ext_ctrls);

  return ret;
}

int sensor_ctrl_s_hdr_tri_shutter(int fd,
                                  int req_fd,
                                  __u32 le_exposure,
                                  __u32 me_exposure,
                                  __u32 se_exposure) {
  int ret;
  struct v4l2_ext_controls ext_ctrls;
  struct v4l2_ext_control ext_ctrl;
  struct mtk_hdr_exposure info;

  info.le_exposure = le_exposure;
  info.me_exposure = me_exposure;
  info.se_exposure = se_exposure;

  memset(&ext_ctrls, 0, sizeof(ext_ctrls));
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));

  if (req_fd >= 0) {
    ext_ctrls.which = V4L2_CTRL_WHICH_REQUEST_VAL;
    ext_ctrls.request_fd = req_fd;
  }

  ext_ctrls.count = 1;
  ext_ctrls.controls = &ext_ctrl;

  ext_ctrl.id = V4L2_CID_MTK_HDR_TRI_SHUTTER;
  ext_ctrl.size = sizeof(info);
  ext_ctrl.ptr = &info;

  ret = ::ioctl(fd, VIDIOC_S_EXT_CTRLS, &ext_ctrls);

  return ret;
}

int sensor_ctrl_s_hdr_tri_gain(int fd,
                               int req_fd,
                               __u32 le_gain,
                               __u32 me_gain,
                               __u32 se_gain) {
  int ret;
  struct v4l2_ext_controls ext_ctrls;
  struct v4l2_ext_control ext_ctrl;
  struct mtk_hdr_gain info;

  info.le_gain = le_gain;
  info.me_gain = me_gain;
  info.se_gain = se_gain;

  memset(&ext_ctrls, 0, sizeof(ext_ctrls));
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));

  if (req_fd >= 0) {
    ext_ctrls.which = V4L2_CTRL_WHICH_REQUEST_VAL;
    ext_ctrls.request_fd = req_fd;
  }

  ext_ctrls.count = 1;
  ext_ctrls.controls = &ext_ctrl;

  ext_ctrl.id = V4L2_CID_MTK_HDR_TRI_GAIN;
  ext_ctrl.size = sizeof(info);
  ext_ctrl.ptr = &info;

  ret = ::ioctl(fd, VIDIOC_S_EXT_CTRLS, &ext_ctrls);

  return ret;
}

int sensor_ctrl_s_hdr_shutter(int fd,
                              int req_fd,
                              __u32 le_exposure,
                              __u32 se_exposure) {
  int ret;
  struct v4l2_ext_controls ext_ctrls;
  struct v4l2_ext_control ext_ctrl;
  struct mtk_hdr_exposure info;

  info.le_exposure = le_exposure;
  info.se_exposure = se_exposure;

  memset(&ext_ctrls, 0, sizeof(ext_ctrls));
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));

  if (req_fd >= 0) {
    ext_ctrls.which = V4L2_CTRL_WHICH_REQUEST_VAL;
    ext_ctrls.request_fd = req_fd;
  }

  ext_ctrls.count = 1;
  ext_ctrls.controls = &ext_ctrl;

  ext_ctrl.id = V4L2_CID_MTK_HDR_SHUTTER;
  ext_ctrl.size = sizeof(info);
  ext_ctrl.ptr = &info;

  ret = ::ioctl(fd, VIDIOC_S_EXT_CTRLS, &ext_ctrls);

  return ret;
}

int sensor_ctrl_s_awb_gain(int fd,
                           int req_fd,
                           __u32 gain_gr,
                           __u32 gain_r,
                           __u32 gain_b,
                           __u32 gain_gb) {
  int ret;
  struct v4l2_ext_controls ext_ctrls;
  struct v4l2_ext_control ext_ctrl;
  struct mtk_awb_gain info;

  info.abs_gain_gr = gain_gr;
  info.abs_gain_r = gain_r;
  info.abs_gain_b = gain_b;
  info.abs_gain_gb = gain_gb;

  memset(&ext_ctrls, 0, sizeof(ext_ctrls));
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));

  if (req_fd >= 0) {
    ext_ctrls.which = V4L2_CTRL_WHICH_REQUEST_VAL;
    ext_ctrls.request_fd = req_fd;
  }

  ext_ctrls.count = 1;
  ext_ctrls.controls = &ext_ctrl;

  ext_ctrl.id = V4L2_CID_MTK_AWB_GAIN;
  ext_ctrl.size = sizeof(info);
  ext_ctrl.ptr = &info;

  ret = ::ioctl(fd, VIDIOC_S_EXT_CTRLS, &ext_ctrls);

  return ret;
}

int sensor_ctrl_s_ae_ctrl(int fd,
                        unsigned int le_exposure,
                        unsigned int me_exposure,
                        unsigned int se_exposure,
                        unsigned int le_gain,
                        unsigned int me_gain,
                        unsigned int se_gain) {
  int ret;
  struct v4l2_ext_controls ext_ctrls;
  struct v4l2_ext_control ext_ctrl;
  struct mtk_hdr_ae ae_ctrl;

  ae_ctrl.exposure.le_exposure = le_exposure;
  ae_ctrl.exposure.me_exposure = me_exposure;
  ae_ctrl.exposure.se_exposure = se_exposure;

  ae_ctrl.gain.le_gain = le_gain;
  ae_ctrl.gain.me_gain = me_gain;
  ae_ctrl.gain.se_gain = se_gain;

  memset(&ext_ctrls, 0, sizeof(ext_ctrls));
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));

  ext_ctrls.count = 1;
  ext_ctrls.controls = &ext_ctrl;

  ext_ctrl.id = V4L2_CID_MTK_STAGGER_AE_CTRL;
  ext_ctrl.size = sizeof(ae_ctrl);
  ext_ctrl.ptr = &ae_ctrl;

  ret = ::ioctl(fd, VIDIOC_S_EXT_CTRLS, &ext_ctrls);

  return ret;
}

int sensor_ctrl_s_ihdr_shutter_gain(int fd,
                                    int req_fd,
                                    __u32 le_shutter,
                                    __u32 se_shutter,
                                    __u32 gain) {
  int ret;
  struct v4l2_ext_controls ext_ctrls;
  struct v4l2_ext_control ext_ctrl;
  struct mtk_ihdr_shutter_gain info;

  info.le_shutter = le_shutter;
  info.se_shutter = se_shutter;
  info.gain = gain;

  memset(&ext_ctrls, 0, sizeof(ext_ctrls));
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));

  if (req_fd >= 0) {
    ext_ctrls.which = V4L2_CTRL_WHICH_REQUEST_VAL;
    ext_ctrls.request_fd = req_fd;
  }

  ext_ctrls.count = 1;
  ext_ctrls.controls = &ext_ctrl;

  ext_ctrl.id = V4L2_CID_MTK_IHDR_SHUTTER_GAIN;
  ext_ctrl.size = sizeof(info);
  ext_ctrl.ptr = &info;

  ret = ::ioctl(fd, VIDIOC_S_EXT_CTRLS, &ext_ctrls);

  return ret;
}

int sensor_ctrl_s_pdfocus_area(int fd, int req_fd, __u32 pos, __u32 size) {
  int ret;
  struct v4l2_ext_controls ext_ctrls;
  struct v4l2_ext_control ext_ctrl;
  struct mtk_pdfocus_area info;

  info.pos = pos;
  info.size = size;

  memset(&ext_ctrls, 0, sizeof(ext_ctrls));
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));

  if (req_fd >= 0) {
    ext_ctrls.which = V4L2_CTRL_WHICH_REQUEST_VAL;
    ext_ctrls.request_fd = req_fd;
  }

  ext_ctrls.count = 1;
  ext_ctrls.controls = &ext_ctrl;

  ext_ctrl.id = V4L2_CID_MTK_PDFOCUS_AREA;
  ext_ctrl.size = sizeof(info);
  ext_ctrl.ptr = &info;

  ret = ::ioctl(fd, VIDIOC_S_EXT_CTRLS, &ext_ctrls);

  return ret;
}

int sensor_ctrl_s_hdr_atr(int fd,
                          int req_fd,
                          __u32 limit_gain,
                          __u32 ltc_rate,
                          __u32 post_gain) {
  int ret;
  struct v4l2_ext_controls ext_ctrls;
  struct v4l2_ext_control ext_ctrl;
  struct mtk_hdr_atr info;

  info.limit_gain = limit_gain;
  info.ltc_rate = ltc_rate;
  info.post_gain = post_gain;

  memset(&ext_ctrls, 0, sizeof(ext_ctrls));
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));

  if (req_fd >= 0) {
    ext_ctrls.which = V4L2_CTRL_WHICH_REQUEST_VAL;
    ext_ctrls.request_fd = req_fd;
  }

  ext_ctrls.count = 1;
  ext_ctrls.controls = &ext_ctrl;

  ext_ctrl.id = V4L2_CID_MTK_HDR_ATR;
  ext_ctrl.size = sizeof(info);
  ext_ctrl.ptr = &info;

  ret = ioctl(fd, VIDIOC_S_EXT_CTRLS, &ext_ctrls);

  return ret;
}

int sensor_ctrl_s_sensor_power(int fd, int en) {
  return sensor_ctrl_s_cid_val(fd, -1, V4L2_CID_MTK_SENSOR_POWER, en);
}

int sensor_ctrl_s_sensor_init(int fd) {
  return sensor_ctrl_s_cid_val(fd, -1, V4L2_CID_MTK_SENSOR_INIT, 1);
}

int sensor_ctrl_s_aov_sensor_mclk_ulposc(int fd, int en) {
  return sensor_ctrl_s_cid_val(fd, -1, V4L2_CID_MTK_AOV_SWITCH_MCLK_ULPOSC, en);
}
