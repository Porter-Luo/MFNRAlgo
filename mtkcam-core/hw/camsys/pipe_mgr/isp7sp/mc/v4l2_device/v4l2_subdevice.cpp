/*
 * Copyright (C) 2013-2017 Intel Corporation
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

// Copyright 2018 The Chromium OS Authors. All rights reserved.
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

#define LOG_TAG "MtkCam/V4L2Subdev"

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <sys/ioctl.h>

#include <imgsensor-user_vnd.h>
#include <video/mtk_camera-v4l2-controls-7sp.h>
#include <video/mtk_camera-videodev2.h>
#include <kd_imgsensor_define_v4l2_vnd.h>

#include <v4l2_device/common.h>
#include <v4l2_device/v4l2_device.h>

#include <sstream>
#include <string>
#include <tuple>
#include <vector>

#ifdef LOG_TAG
#endif

V4L2Subdevice::V4L2Subdevice(const std::string name, Nodetype type)
    : V4L2Device(name, type), state_(SubdevState::CLOSED) {
}

V4L2Subdevice::V4L2Subdevice(const std::string name)
    : V4L2Device(name), state_(SubdevState::CLOSED) {
}

V4L2Subdevice::~V4L2Subdevice() {
  {
    // base::AutoLock l(state_lock_);
    if (state_ == SubdevState::CLOSED) {
      return;
    }
  }
  Close();
}

int V4L2Subdevice::Open(int flags) {
  // base::AutoLock l(state_lock_);
  int status = V4L2Device::Open(flags);
  if (status == 0)
    state_ = SubdevState::OPEN;
  return status;
}

int V4L2Subdevice::Close() {
  // base::AutoLock l(state_lock_);
  int status = V4L2Device::Close();
  state_ = (status == 0) ? SubdevState::CLOSED : SubdevState::ERROR;
  return status;
}

std::vector<v4l2_fract> V4L2Subdevice::enumFrameIntervals(int code,
                                                          int w,
                                                          int h) {
  int ret;
  struct v4l2_subdev_frame_interval_enum fi = {};
  std::vector<v4l2_fract> intervals;
  for (unsigned int index = 0;; index++) {
    fi.code = code;
    fi.width = w;
    fi.height = h;
    fi.index = index;
    ret = ::ioctl(fd_->get(), VIDIOC_SUBDEV_ENUM_FRAME_INTERVAL, &fi);
    if (ret)
      break;
    VLOGV("enumFrameIntervals %d/%d", fi.interval.numerator,
          fi.interval.denominator);
    intervals.push_back(fi.interval);
  }
  return intervals;
}

std::vector<unsigned int> V4L2Subdevice::enumPadCodes(unsigned int pad) {
  std::vector<unsigned int> codes;
  int ret;

  for (unsigned int index = 0;; index++) {
    struct v4l2_subdev_mbus_code_enum mbusEnum = {};
    mbusEnum.pad = pad;
    mbusEnum.index = index;
    mbusEnum.which = V4L2_SUBDEV_FORMAT_ACTIVE;

    ret = ::ioctl(fd_->get(), VIDIOC_SUBDEV_ENUM_MBUS_CODE, &mbusEnum);
    if (ret)
      break;
    VLOGV("mbus code:0x%x", mbusEnum.code);
    codes.push_back(mbusEnum.code);
  }

  if (ret < 0 && ret != -EINVAL && codes.size() == 0) {
    VLOGE("VIDIOC_SUBDEV_ENUM_MBUS_CODE failed: %s", strerror(errno));
    return {};
  }

  return codes;
}

std::vector<SizeRange> V4L2Subdevice::enumPadSizes(unsigned int pad,
                                                   unsigned int code) {
  std::vector<SizeRange> sizes;
  int ret;

  for (unsigned int index = 0;; index++) {
    struct v4l2_subdev_frame_size_enum sizeEnum = {};
    sizeEnum.index = index;
    sizeEnum.pad = pad;
    sizeEnum.code = code;
    sizeEnum.which = V4L2_SUBDEV_FORMAT_ACTIVE;

    ret = ::ioctl(fd_->get(), VIDIOC_SUBDEV_ENUM_FRAME_SIZE, &sizeEnum);
    if (ret)
      break;

    sizes.emplace_back(sizeEnum.min_width, sizeEnum.min_height,
                       sizeEnum.max_width, sizeEnum.max_height);
  }

  if (ret < 0 && ret != -EINVAL && ret != -ENOTTY) {
    VLOGE("VIDIOC_SUBDEV_ENUM_FRAME_SIZE failed: %s", strerror(errno));
    return {};
  }

  return sizes;
}

int V4L2Subdevice::GetFrameInterval(
    struct v4l2_subdev_frame_interval& frame_interval) {
  int ret =
    ::ioctl(fd_->get(), VIDIOC_SUBDEV_G_FRAME_INTERVAL, &frame_interval);
  if (ret < 0) {
    VLOGE("VIDIOC_SUBDEV_G_FRAME_INTERVAL failed: %s", strerror(errno));
    return -EINVAL;
  }

  VLOGV("%s", Msg(frame_interval).c_str());
  return 0;
}

int V4L2Subdevice::SetFrameInterval(
    struct v4l2_subdev_frame_interval& frame_interval) {
  VLOGV("(before) %s", Msg(frame_interval).c_str());

  int ret =
    ::ioctl(fd_->get(), VIDIOC_SUBDEV_S_FRAME_INTERVAL, &frame_interval);
  if (ret < 0) {
    VLOGE("VIDIOC_SUBDEV_S_FRAME_INTERVAL failed: %s", strerror(errno));
    return -EINVAL;
  }

  VLOGV("(after) %s", Msg(frame_interval).c_str());

  state_ = SubdevState::CONFIGURED;
  return 0;
}

int V4L2Subdevice::SetFormat(struct v4l2_subdev_format& format) {
  // base::AutoLock l(state_lock_);
  if ((state_ != SubdevState::OPEN) && (state_ != SubdevState::CONFIGURED)) {
    VLOGE("Invalid device state %d", static_cast<int>(state_));
    return -EINVAL;
  }

  VLOGV("%s", Msg(format).c_str());

  int ret = ::ioctl(fd_->get(), VIDIOC_SUBDEV_S_FMT, &format);
  if (ret < 0) {
    VLOGE("VIDIOC_SUBDEV_S_FMT failed: %s", strerror(errno));
    return -EINVAL;
  }

  state_ = SubdevState::CONFIGURED;
  return 0;
}

std::string V4L2Subdevice::Msg(const struct v4l2_subdev_format& format) const {
  std::ostringstream ss;
  ss << "pad: " << format.pad << " which: " << format.which
    << " wxh: " << format.format.width << "x" << format.format.height
    << " format: 0x" << std::hex << format.format.code << std::dec
    << " colorspace: " << format.format.colorspace;

  return ss.str();
}

std::string V4L2Subdevice::Msg(
        const struct v4l2_subdev_selection& selection) const {
  std::ostringstream ss;
  ss << "target: " << std::hex << selection.target << std::dec
    << " flag: " << selection.flags
    << " pad: " << selection.pad << " which: " << selection.which
    << " @" << selection.r.left << ", " << selection.r.top << " "
    << selection.r.width << "x" << selection.r.height;

  return ss.str();
}

std::string V4L2Subdevice::Msg(
        const struct v4l2_subdev_frame_interval& f_interval) const {
  std::ostringstream ss;
  ss << "pad: " << f_interval.pad;
  ss << " fps: " << f_interval.interval.numerator << "/"
      << f_interval.interval.denominator;

  return ss.str();
}

std::string V4L2Subdevice::Msg(
        const struct mtk_pdaf_info_by_scenario &pd_blk_info) const {
  std::ostringstream ss;
  ss << "sensor mode(scenario):" << pd_blk_info.scenario_id;
  ss << ",i4OffsetX/Y:"
      << pd_blk_info.p_pd->i4OffsetX << "/" << pd_blk_info.p_pd->i4OffsetY;
  ss << ",i4PitchX/Y:"
      << pd_blk_info.p_pd->i4PitchX << "/" << pd_blk_info.p_pd->i4PitchY;
  ss << ",i4SubBlkW/H:"
      << pd_blk_info.p_pd->i4SubBlkW << "/" << pd_blk_info.p_pd->i4SubBlkH;
  ss << ",i4BlockNumX/Y:"
      << pd_blk_info.p_pd->i4BlockNumX << "/" << pd_blk_info.p_pd->i4BlockNumY;

  return ss.str();
}

int V4L2Subdevice::GetFormat(struct v4l2_subdev_format* format) {
  // base::AutoLock l(state_lock_);
  if ((state_ != SubdevState::OPEN) && (state_ != SubdevState::CONFIGURED)) {
    VLOGE("Invalid device state %d", static_cast<int>(state_));
    return -EINVAL;
  }

  int ret = ::ioctl(fd_->get(), VIDIOC_SUBDEV_G_FMT, format);
  if (ret < 0) {
    VLOGE("VIDIOC_SUBDEV_G_FMT failed: %s", strerror(errno));
    return -EINVAL;
  }

  VLOGD("%s", Msg(*format).c_str());

  return 0;
}

int V4L2Subdevice::GetPadFormat(int pad_index,
                                int* width,
                                int* height,
                                int* code,
                                int which) {
  if (!width || !height || !code) {
    return -EINVAL;
  }
  struct v4l2_subdev_format format = {};

  format.pad = pad_index;
  format.which = which;
  int ret = GetFormat(&format);
  if (ret == 0) {
    *width = format.format.width;
    *height = format.format.height;
    *code = format.format.code;
  }
  return ret;
}

int V4L2Subdevice::SetSelection(struct v4l2_subdev_selection& selection) {
  // base::AutoLock l(state_lock_);
  if ((state_ != SubdevState::OPEN) && (state_ != SubdevState::CONFIGURED)) {
    VLOGE("Invalid device state %d", static_cast<int>(state_));
    return -EINVAL;
  }

  VLOGD("%s", Msg(selection).c_str());

  int ret = ::ioctl(fd_->get(), VIDIOC_SUBDEV_S_SELECTION, &selection);
  if (ret < 0) {
    VLOGE("VIDIOC_SUBDEV_S_SELECTION failed: %s", strerror(errno));
  }
  return ret;
}

int V4L2Subdevice::GetPDAFInformation(struct SET_PD_BLOCK_INFO_T &pd_blk_info,
                                      unsigned int sensor_mode) {
  struct mtk_pdaf_info_by_scenario pdinfo;
  pdinfo.scenario_id = sensor_mode;
  pdinfo.p_pd = &pd_blk_info;

  int ret = ::ioctl(fd_->get(), VIDIOC_MTK_G_PDAF_INFO_BY_SCENARIO, &pdinfo);
  if (ret < 0) {
    VLOGE("VIDIOC_MTK_G_PDAF_INFO_BY_SCENARIO failed: %s", strerror(errno));
    return -EINVAL;
  }

  VLOGD("%s", Msg(pdinfo).c_str());
  return 0;
}

int V4L2Subdevice::GetSeamlessSensorScenarios(
  uint32_t scenario, std::vector<uint32_t>& seamlessScenarios) const {
  // Reference: vendor/mediatek/proprietary/hardware/mtkcam-core/ \
  // hw/sensor/imgsensor_drv.cpp
  struct mtk_seamless_target_scenarios info;
  uint32_t targets[SENSOR_SCENARIO_ID_MAX];

  info.scenario_id = scenario;
  info.target_scenario_ids = targets;

  int ret = ioctl(fd_->get(), VIDIOC_MTK_G_SEAMLESS_SCENARIO, &info);
  if (ret < 0) {
    VLOGE("VIDIOC_MTK_G_SEAMLESS_SCENARIO failed: %s", strerror(errno));
    return -EINVAL;
  }

  seamlessScenarios.reserve(SENSOR_SCENARIO_ID_MAX);
  for (int i = 0; i < SENSOR_SCENARIO_ID_MAX; ++i) {
    if (targets[i] != SENSOR_SCENARIO_ID_NONE)
      seamlessScenarios.push_back(targets[i]);
  }

  return 0;
}

int V4L2Subdevice::GetVcfeature(uint32_t scenario,
  std::vector<uint32_t>& vcFeature) const {
  // Reference: vendor/mediatek/proprietary/hardware/mtkcam-core/ \
  // hw/sensor/imgsensor_drv.cpp
  struct SENSOR_VC_INFO2_STRUCT vcInfo2;
  struct mtk_vcinfo_by_scenario info;
  int ret = 0;

  info.scenario_id = scenario;
  info.p_vcinfo = &vcInfo2;
  ::memset(&vcInfo2, 0, sizeof(vcInfo2));

  ret = ::ioctl(fd_->get(), VIDIOC_MTK_G_VCINFO_BY_SCENARIO, &info);
  if (ret < 0) {
    VLOGE("VIDIOC_MTK_G_VCINFO_BY_SCENARIO failed: %s", strerror(errno));
    return -EINVAL;
  }

  for (int i = 0; i < 8; i++) {
    if (vcInfo2.vc_info[i].VC_FEATURE > VC_NONE &&
        vcInfo2.vc_info[i].VC_FEATURE < VC_MAX_NUM &&
        vcInfo2.vc_info[i].VC_SIZEH_PIXEL != 0 &&
        vcInfo2.vc_info[i].VC_SIZEV != 0) {
        vcFeature.push_back(vcInfo2.vc_info[i].VC_FEATURE);
    }
  }

  return 0;
}

uint32_t V4L2Subdevice::GetExtMetaSize(uint32_t sensorScenario) const {
  struct SENSOR_VC_INFO2_STRUCT vcInfo2 {};
  struct mtk_vcinfo_by_scenario info {
    .scenario_id = sensorScenario,
    .p_vcinfo = &vcInfo2,
  };

  int ret = ::ioctl(fd_->get(), VIDIOC_MTK_G_VCINFO_BY_SCENARIO, &info);
  if (ret < 0) {
    VLOGE("VIDIOC_MTK_G_VCINFO_BY_SCENARIO failed: %s", strerror(errno));
    return 0;
  }

  for (int j = 0; j < MAX_VC_INFO_CNT; j++) {
    const auto& info(vcInfo2.vc_info[j]);
    if (info.VC_FEATURE == VC_GENERAL_EMBEDDED) {
      VLOGD("width(%u) height(%u) out_fmt(%u)",
            info.VC_SIZEH_PIXEL, info.VC_SIZEV, info.VC_OUTPUT_FORMAT);
      return info.VC_SIZEH_PIXEL * info.VC_SIZEV;
    }
  }

  VLOGD("no VC_GENERAL_EMBEDDED, set ext meta size to 0");
  return 0;
}

std::tuple<uint32_t, uint32_t> V4L2Subdevice::GetFrameLengthInfo() const {
  struct mtk_fs_frame_length_info info;

  int ret = ::ioctl(fd_->get(), VIDIOC_MTK_G_FS_FRAME_LENGTH_INFO, &info);
  if (ret < 0) {
    VLOGE("VIDIOC_MTK_G_FS_FRAME_LENGTH_INFO failed: %s return {1, 1}",
          strerror(errno));
    return {1, 1};
  }

  DLOGD("get frame length info: stable(%u) current(%u)",
        info.target_min_fl_us, info.out_fl_us);
  return {info.target_min_fl_us, info.out_fl_us};
}
