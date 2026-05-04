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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

///////////////////////////////////////////////////////////////////////////////
// No Warranty
// Except as may be otherwise agreed to in writing, no warranties of any
// kind, whether express or implied, are given by MTK with respect to any MTK
// Deliverables or any use thereof, and MTK Deliverables are provided on an
// "AS IS" basis.  MTK hereby expressly disclaims all such warranties,
// including any implied warranties of merchantability, non-infringement and
// fitness for a particular purpose and any warranties arising out of course
// of performance, course of dealing or usage of trade.  Parties further
// acknowledge that Company may, either presently and/or in the future,
// instruct MTK to assist it in the development and the implementation, in
// accordance with Company's designs, of certain softwares relating to
// Company's product(s) (the "Services").  Except as may be otherwise agreed
// to in writing, no warranties of any kind, whether express or implied, are
// given by MTK with respect to the Services provided, and the Services are
// provided on an "AS IS" basis.  Company further acknowledges that the
// Services may contain errors, that testing is important and Company is
// solely responsible for fully testing the Services and/or derivatives
// thereof before they are used, sublicensed or distributed.  Should there be
// any third party action brought against MTK, arising out of or relating to
// the Services, Company agree to fully indemnify and hold MTK harmless.
// If the parties mutually agree to enter into or continue a business
// relationship or other arrangement, the terms and conditions set forth
// hereunder shall remain effective and, unless explicitly stated otherwise,
// shall prevail in the event of a conflict in the terms in any agreements
// entered into between the parties.
////////////////////////////////////////////////////////////////////////////////
// Copyright (c) 2008, MediaTek Inc.
// All rights reserved.
//
// Unauthorized use, practice, perform, copy, distribution, reproduction,
// or disclosure of this information in whole or in part is prohibited.
////////////////////////////////////////////////////////////////////////////////
// AcdkCLITest.cpp  $Revision$
////////////////////////////////////////////////////////////////////////////////

#define LOG_TAG "SensorInfTest"

#include <linux/v4l2-mediabus.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#ifndef SENTEST_LEGACY
#include <test/drl_main.h>
#else
#include <test/sentest_legacy/drl_sensor_test.h>
#endif  // SENTEST_LEGACY


#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>

#include <string>
#include <vector>

#include "kernel-headers/kd_imgsensor_define_v4l2_vnd.h"
#include "kernel-headers/mtk_cam_seninf_control.h"

#include "include/sensor-entity_test.h"


#define PRINT_MSG(fmt, arg...) printf("[%s]" fmt, __FUNCTION__, ##arg)
#define PRINT_WRN(fmt, arg...) \
  printf("[%s]Warning(%5d):" fmt, __FUNCTION__, __LINE__, ##arg)
#define PRINT_ERR(fmt, arg...) \
  printf("[%s]Err(%5d):" fmt, __FUNCTION__, __LINE__, ##arg)


#define TEST_SEAMLESS_SWITCH        0

static const struct subdev_entity_info* get_first_seninf_info(void) {
  return sensor_entity_get_seninf_info();
}

int set_ext_ctrls(int fd, __u32 cid, int val) {
    struct v4l2_ext_controls ext_ctrls;
    struct v4l2_ext_control ext_ctrl;

    memset(&ext_ctrls, 0, sizeof(ext_ctrls));
    memset(&ext_ctrl, 0, sizeof(ext_ctrl));

    ext_ctrls.count = 1;
    ext_ctrls.controls = &ext_ctrl;

    ext_ctrl.id = cid;
    ext_ctrl.value = val;

    return ::ioctl(fd, VIDIOC_S_EXT_CTRLS, &ext_ctrls);
}

static std::string name2var(const char *name) {
    std::string s;
    int add_underscore = 0;

    while (*name) {
        if (isalnum(*name)) {
            if (add_underscore)
                s += '_';
            add_underscore = 0;
            s += std::string(1, tolower(*name));
        } else if (s.length()) {
            add_underscore = 1;
        }
        name++;
    }
    return s;
}

int query_ext_ctrl_by_name(int fd, const char *name,
        struct v4l2_query_ext_ctrl *ctrl) {
    ctrl->id = V4L2_CTRL_FLAG_NEXT_CTRL;
    while (!::ioctl(fd, VIDIOC_QUERY_EXT_CTRL, ctrl)) {
        if (!(ctrl->flags & V4L2_CTRL_FLAG_DISABLED)) {
            std::string s = name2var(ctrl->name);
            if (!::strcmp(s.c_str(), name)) {
                return 0;
            }
        }
        ctrl->id |= V4L2_CTRL_FLAG_NEXT_CTRL;
    }

    return -1;
}

int streamon_tm(int pattern) {
  int fd, ret;
  __u32 cid;
  const struct subdev_entity_info *seninf_info = get_first_seninf_info();
  struct v4l2_query_ext_ctrl query_ext_ctrl;

  PRINT_MSG("%s pattern: %d\n", __func__, pattern);

  if (!seninf_info)
    return -ENODEV;

  PRINT_MSG("%s path: %s\n", __func__, seninf_info->devpath);

  fd = ::open(seninf_info->devpath, O_RDWR);
  if (fd < 0) {
    PRINT_ERR("%s open %s failed\n", __func__, seninf_info->devpath);
    return -ENODEV;
  }


  ret = set_ext_ctrls(fd, V4L2_CID_TEST_PATTERN, pattern);
  if (ret) {
    PRINT_ERR("%s set_ext_ctrls failed at id: %d\n",
      __func__, V4L2_CID_TEST_PATTERN);
    ::close(fd);
    return -1;
  }

  ret = set_ext_ctrls(fd, V4L2_CID_TEST_PATTERN, pattern);
  if (ret) {
    PRINT_ERR("%s set_ext_ctrls failed at id: %d\n",
      __func__, V4L2_CID_TEST_PATTERN);
    ::close(fd);
    return -1;
  }

  ret = query_ext_ctrl_by_name(fd, "test_streamon", &query_ext_ctrl);
  if (ret) {
    PRINT_ERR("%s query_ext_ctrl_by_name (test_streamon) failed\n", __func__);
    ::close(fd);
    return -1;
  }

  cid = query_ext_ctrl.id;
  ret = set_ext_ctrls(fd, cid, 1);
  if (ret) {
    PRINT_ERR("%s set_ext_ctrls failed at id: %d\n",
      __func__, cid);
    ::close(fd);
    return -1;
  }

  PRINT_MSG("Streamon done\n");
  PRINT_MSG("Press ENTER to exit...\n");
  if (getchar() == EOF)
    PRINT_MSG("getchar failed\n");


  cid = query_ext_ctrl.id;
  ret = set_ext_ctrls(fd, cid, 0);
  if (ret) {
     PRINT_ERR("%s set_ext_ctrls failed at id: %d\n",
      __func__, cid);
    ::close(fd);
    return -1;
  }

  PRINT_MSG("Streamoff done\n");

  ::close(fd);
  return 0;
}

#ifndef IS_LEGACY_SENTEST
int set_isp_clk_ctrl_en(int seninf_fd, bool en) {
        /* allow sentest adjust ISP clk */
      int ret;
      ret = ::ioctl(seninf_fd, VIDIOC_MTK_S_UPDATE_ISP_EN, &en);
      if (ret) {
          PRINT_MSG("VIDIOC_MTK_S_UPDATE_ISP_EN return failed\n");
      }
      PRINT_MSG("test function %s\n", __func__);
    return ret;
}
#endif

int streamon(int sensor_idx) {
    int seninf_fd;
    __u32 cid;
    const struct sensor_entity_info *info;
    const struct subdev_entity_info *seninf_info;
    struct v4l2_query_ext_ctrl query_ext_ctrl;

    info = sensor_entity_get_info_by_idx(sensor_idx);
    if (!info) {
      PRINT_ERR("sensor_entity_get_info_by_idx failed");
      return -ENODEV;
    }

    seninf_info = get_seninf_info_by_sensor_idx(sensor_idx);
    if (!seninf_info) {
      PRINT_ERR("get_seninf failed");
      return -ENODEV;
    }

    seninf_fd = ::open(seninf_info->devpath, O_RDWR);
    if (seninf_fd < 0) {
      PRINT_ERR("open %s failed", seninf_info->devpath);
      return -ENODEV;
    }

#ifndef IS_LEGACY_SENTEST
    if (set_isp_clk_ctrl_en(seninf_fd, true)) {
      PRINT_ERR("set_isp_clk_ctrl_en failed");
      ::close(seninf_fd);
      return -ENODEV;
    }
#endif

    /* Disable link to release info from driver */
    info->links[0].flags &= ~MEDIA_LNK_FL_ENABLED;
    if (sensor_entity_setup_link(&info->links[0])) {
      PRINT_ERR("sensor_entity_setup_link return failed\n");
      ::close(seninf_fd);
      return -ENODEV;
    }

    /* Enable link*/
    info->links[0].flags |= MEDIA_LNK_FL_ENABLED;
    if (sensor_entity_setup_link(&info->links[0])) {
      PRINT_ERR("sensor_entity_setup_link return failed\n");
      ::close(seninf_fd);
      return -ENODEV;
    }

    if (query_ext_ctrl_by_name(seninf_fd, "test_streamon", &query_ext_ctrl)) {
      PRINT_MSG("query_ext_ctrl_by_name return failed\n");
      ::close(seninf_fd);
      return -ENODEV;
    }


    cid = query_ext_ctrl.id;
    if (set_ext_ctrls(seninf_fd, cid, true)) {
      PRINT_MSG("set_ext_ctrls return failed\n");
      ::close(seninf_fd);
      return -ENODEV;
    }

    PRINT_MSG("sensor: idx=%d devpath=%s drvname=%s\n",
            info->idx, info->devpath, info->drv_info.name);
    PRINT_MSG("seninf: devpath=%s cid=0x%x en=%d\n",
            seninf_info->devpath, cid, true);
    return seninf_fd;
}

int streamoff(int sensor_idx, int seninf_fd) {
    int ret = 0;
    __u32 cid;
    const struct sensor_entity_info *info;
    struct v4l2_query_ext_ctrl query_ext_ctrl;

    info = sensor_entity_get_info_by_idx(sensor_idx);
    if (!info)
        return -ENODEV;

    info->links[0].flags &= ~MEDIA_LNK_FL_ENABLED;

    if (sensor_entity_setup_link(&info->links[0])) {
      PRINT_ERR("sensor_entity_setup_link return failed\n");
      ret = -ENODEV;
    }

    if (query_ext_ctrl_by_name(seninf_fd, "test_streamon", &query_ext_ctrl)) {
      PRINT_ERR("query_ext_ctrl_by_name return failed\n");
      return -ENODEV;
    }

    cid = query_ext_ctrl.id;

    if (set_ext_ctrls(seninf_fd, cid, false)) {
        PRINT_ERR("set_ext_ctrls failed\n");
        ret = -ENODEV;
    }

#ifndef IS_LEGACY_SENTEST
    if (set_isp_clk_ctrl_en(seninf_fd, false)) {
      PRINT_ERR("set_isp_clk_ctrl_en failed");
      return -ENODEV;
    }
#endif

    return ret;
}


void show_Sensors() {
  NSCam::IHalSensorList* const pHalSensorList = NSCam::IHalSensorList::get();
  NSCam::SensorStaticInfo sensorStaticInfo;
  if (pHalSensorList) {
    pHalSensorList->searchSensors();
    unsigned int const sensorNum = pHalSensorList->queryNumberOfSensors();

    PRINT_MSG("sensorNum %d \n", sensorNum);
    for (unsigned int i = 0; i < sensorNum; i++) {
      int sensorIndexDual = pHalSensorList->querySensorDevIdx(i);
      int sensorIndex = i;  // IMGSENSOR_SENSOR_DUAL2IDX(sensorIndexDual);

      pHalSensorList->querySensorStaticInfo(
                sensorIndexDual, &sensorStaticInfo);

      PRINT_MSG("name:%s type:%d max_scen: %d\n",
                pHalSensorList->queryDriverName(sensorIndex),
                pHalSensorList->queryType(sensorIndex),
                sensorStaticInfo.SensorModeNum);
      PRINT_MSG("index:%d, SensorDevIdx:%d \n", sensorIndex,
                pHalSensorList->querySensorDevIdx(sensorIndex));
    }
  }
}

static int test_try_get_ext_ctrl(int fd, v4l2_ext_control *ext_ctrl,
                                 bool use_get) {
  int ret;
  struct v4l2_ext_controls ext_ctrls;

  memset(&ext_ctrls, 0, sizeof(ext_ctrls));

  ext_ctrls.count = 1;
  ext_ctrls.controls = ext_ctrl;

  if (use_get) {
      ret = ioctl(fd, VIDIOC_G_EXT_CTRLS, &ext_ctrls);
  } else {
      ret = ioctl(fd, VIDIOC_TRY_EXT_CTRLS, &ext_ctrls);
  }

  return ret;
}

static int test_s_ctrl(int fd, v4l2_ext_control *ext_ctrl) {
  int ret;
  struct v4l2_ext_controls ext_ctrls;

  memset(&ext_ctrls, 0, sizeof(ext_ctrls));

  ext_ctrls.count = 1;
  ext_ctrls.controls = ext_ctrl;

  ret = ::ioctl(fd, VIDIOC_S_EXT_CTRLS, &ext_ctrls);

  return ret;
}

static int test_set_ext(int sensor_fd) {
    int ret = 0;
    struct v4l2_ext_control ext_ctrl;

    PRINT_MSG("[test %s]\n", __func__);

    {
        struct mtk_hdr_ae ae_ctrl;

        memset(&ext_ctrl, 0, sizeof(ext_ctrl));
        ext_ctrl.id = V4L2_CID_MTK_STAGGER_AE_CTRL;
        ext_ctrl.size = sizeof(ae_ctrl);
        ext_ctrl.ptr = &ae_ctrl;

        ae_ctrl.exposure.le_exposure = 1;
        ae_ctrl.exposure.me_exposure = 2;
        ae_ctrl.exposure.se_exposure = 3;

        ae_ctrl.gain.le_gain = 4;
        ae_ctrl.gain.me_gain = 5;
        ae_ctrl.gain.se_gain = 6;

        ret = test_s_ctrl(sensor_fd, &ext_ctrl);
        PRINT_MSG("[V4L2_CID_MTK_STAGGER_AE_CTRL] ret:%d\n", ret);

        ae_ctrl.exposure.arr[IMGSENSOR_STAGGER_EXPOSURE_LE] = 11;
        ae_ctrl.exposure.arr[IMGSENSOR_STAGGER_EXPOSURE_ME] = 12;
        ae_ctrl.exposure.arr[IMGSENSOR_STAGGER_EXPOSURE_SE] = 13;

        ae_ctrl.gain.arr[IMGSENSOR_STAGGER_EXPOSURE_LE] = 14;
        ae_ctrl.gain.arr[IMGSENSOR_STAGGER_EXPOSURE_ME] = 15;
        ae_ctrl.gain.arr[IMGSENSOR_STAGGER_EXPOSURE_SE] = 16;

        ret = test_s_ctrl(sensor_fd, &ext_ctrl);
        PRINT_MSG("[V4L2_CID_MTK_STAGGER_AE_CTRL] ret:%d\n", ret);
    }

    return ret;
}

void test_CID(int sensor_fd, bool use_get_ext_ctrl) {
    int ret = 0;
    struct v4l2_ext_control ext_ctrl;

    // get_ext_control, try_ext_control
    if (use_get_ext_ctrl) {
        PRINT_MSG("[test g_volatile_ctrl] scenario (by set format)\n");
    } else {
        PRINT_MSG("[test try_ext_ctrl] scenario (by try format)\n");
    }

    // VB, HB, PIXEL rate only follow try_format
    // this test uses scenario_id < 0 to call try_ctrl with try_format

    {  // V4L2_CID_VBLANK
        memset(&ext_ctrl, 0, sizeof(ext_ctrl));
        ext_ctrl.id = V4L2_CID_VBLANK;
        ret = test_try_get_ext_ctrl(sensor_fd, &ext_ctrl, use_get_ext_ctrl);
        PRINT_MSG("[V4L2_CID_VBLANK] ret:%d VB:%d\n", ret, ext_ctrl.value);
    }
    {  // V4L2_CID_HBLANK
        memset(&ext_ctrl, 0, sizeof(ext_ctrl));
        ext_ctrl.id = V4L2_CID_HBLANK;
        ret = test_try_get_ext_ctrl(sensor_fd, &ext_ctrl, use_get_ext_ctrl);
        PRINT_MSG("[V4L2_CID_HBLANK] ret:%d HB:%d\n", ret, ext_ctrl.value);
    }
    {  // V4L2_CID_MTK_SENSOR_PIXEL_RATE
        memset(&ext_ctrl, 0, sizeof(ext_ctrl));
        ext_ctrl.id = V4L2_CID_MTK_SENSOR_PIXEL_RATE;
        ret = test_try_get_ext_ctrl(sensor_fd, &ext_ctrl, use_get_ext_ctrl);
        PRINT_MSG("[V4L2_CID_MTK_SENSOR_PIXEL_RATE] ret:%d pixel rate:%d\n",
                   ret, ext_ctrl.value);
    }

    {  // V4L2_CID_MTK_STAGGER_INFO
        struct mtk_stagger_info info;

        memset(&ext_ctrl, 0, sizeof(ext_ctrl));
        ext_ctrl.id = V4L2_CID_MTK_STAGGER_INFO;
        ext_ctrl.size = sizeof(struct mtk_stagger_info);
        ext_ctrl.ptr = &info;

        ret = test_try_get_ext_ctrl(sensor_fd, &ext_ctrl, use_get_ext_ctrl);
        PRINT_MSG("[V4L2_CID_MTK_STAGGER_INFO] ret:%d count:%d order:\n", ret,
                  info.count);
        for (int i = 0; i < info.count; ++i) {
            PRINT_MSG("\t%d\n", info.order[i]);
        }
    }

    {  // V4L2_CID_MAX_EXP_TIME
        struct mtk_stagger_max_exp_time info;

        memset(&ext_ctrl, 0, sizeof(ext_ctrl));
        ext_ctrl.id = V4L2_CID_MAX_EXP_TIME;
        ext_ctrl.size = sizeof(struct mtk_stagger_max_exp_time);
        ext_ctrl.ptr = &info;

        info.exposure = IMGSENSOR_STAGGER_EXPOSURE_LE;
        ret = test_try_get_ext_ctrl(sensor_fd, &ext_ctrl, use_get_ext_ctrl);
        PRINT_MSG("[V4L2_CID_MAX_EXP_TIME]"
                  "ret %d exposure %d, max_exp_time %d\n",
                  ret, IMGSENSOR_STAGGER_EXPOSURE_LE, info.max_exp_time);

        info.exposure = IMGSENSOR_STAGGER_EXPOSURE_ME;
        ret = test_try_get_ext_ctrl(sensor_fd, &ext_ctrl, use_get_ext_ctrl);
        PRINT_MSG("[V4L2_CID_MAX_EXP_TIME]"
                  "ret %d exposure %d, max_exp_time %d\n",
                  ret, IMGSENSOR_STAGGER_EXPOSURE_ME, info.max_exp_time);

        info.exposure = IMGSENSOR_STAGGER_EXPOSURE_SE;
        ret = test_try_get_ext_ctrl(sensor_fd, &ext_ctrl, use_get_ext_ctrl);
        PRINT_MSG("[V4L2_CID_MAX_EXP_TIME]"
                  "ret %d exposure %d, max_exp_time %d\n",
                  ret, IMGSENSOR_STAGGER_EXPOSURE_SE, info.max_exp_time);
    }
}

static int test_static_param(int sensor_fd) {
        int ret = 0;
        struct v4l2_ext_control ext_ctrl;

        for (int i = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
                  i < SENSOR_SCENARIO_ID_MAX; ++i) {
                struct mtk_sensor_static_param static_param;

                static_param.scenario_id = i;

                memset(&ext_ctrl, 0, sizeof(ext_ctrl));
                ext_ctrl.id = V4L2_CID_MTK_SENSOR_STATIC_PARAM;
                ext_ctrl.size = sizeof(struct mtk_sensor_static_param);
                ext_ctrl.ptr = &static_param;

                ret = test_try_get_ext_ctrl(sensor_fd, &ext_ctrl, false);
                PRINT_MSG("[V4L2_CID_MTK_SENSOR_STATIC_PARAM] "
                    "VB %d HB %d FPS %d pixel rate %d\n",
                    static_param.vblank, static_param.hblank,
                    static_param.fps, static_param.pixelrate);
        }

        return ret;
}

static int test_driver_cid(int sensor_idx, int scenario_id) {
    int seninf_fd, sensor_fd, ret;
    const struct sensor_entity_info *info;
    const struct subdev_entity_info *seninf_info;

    int fixIdx = IMGSENSOR_SENSOR_DUAL2IDX(sensor_idx);

    struct v4l2_subdev_format sf;
    ::memset(&sf, 0, sizeof(sf));
    sf.pad = 0;
    sf.which = V4L2_SUBDEV_FORMAT_TRY;
    sf.format.width = 0;
    sf.format.height = 0;
    sf.format.code = 0x10000000 | (scenario_id << 16);

    info = sensor_entity_get_info_by_idx(fixIdx);
    seninf_info = get_seninf_info_by_sensor_idx(fixIdx);
    if (info == NULL || seninf_info == NULL) {
      PRINT_ERR("get_seninf failed\n");
      return -ENODEV;
    }

    sensor_fd = ::open(info->devpath, O_RDWR);
    seninf_fd = ::open(seninf_info->devpath, O_RDWR);

    PRINT_MSG("sensor_fd:%d seninf_fd:%d \n", sensor_fd, seninf_fd);

    if (seninf_fd < 0 || sensor_fd < 0) {
        if (seninf_fd >= 0)
            ::close(seninf_fd);

        if (sensor_fd >= 0)
            ::close(sensor_fd);

        return -ENODEV;
    }

    if (1) {
        info->links[0].flags |= MEDIA_LNK_FL_ENABLED;
        ret = sensor_entity_setup_link(&info->links[0]);
        PRINT_MSG("ret:%d\n", ret);
        // if (ret)
        //     return ret;
    }

    test_set_ext(sensor_fd);

    test_CID(sensor_fd, false);

    test_static_param(sensor_fd);

    if (1) {
        /// set try format
        ret = ::ioctl(sensor_fd, VIDIOC_SUBDEV_S_FMT, &sf);
    }

    if (1) {
        info->links[0].flags &= ~MEDIA_LNK_FL_ENABLED;
        ret = sensor_entity_setup_link(&info->links[0]);
        PRINT_MSG("ret:%d\n", ret);
        // if (ret)
        //     return ret;
    }


    ::close(seninf_fd);
    ::close(sensor_fd);

    PRINT_MSG("sensor: idx=%d devpath=%s drvname=%s\n",
            info->idx, info->devpath, info->drv_info.name);
    PRINT_MSG("seninf: devpath=%s cid=0x%x\n",
            seninf_info->devpath, V4L2_CID_TEST_PATTERN);

    return 0;
}

#if TEST_SEAMLESS_SWITCH
static void show_seamless_scenario(NSCam::IHalSensor* pHalSensor,
                                   int sensorIndexDual,
                                   int scenario) {
  struct v4l2_ext_control ext_ctrl;
  std::vector<uint32_t> target;

  pHalSensor->sendCommand(sensorIndexDual,
                          NSCam::SENSOR_CMD_GET_SEAMLESS_SCENARIOS,
          (MUINTPTR)&scenario, (MUINTPTR)&target, 0);

  PRINT_MSG("seamless scenario (from scenario %d)\n", scenario);
  for (int i = 0; i < target.size(); ++i) {
      PRINT_MSG("> > > %u\n", target[i]);
  }
}

static void show_stagger_max_expo(NSCam::IHalSensor* pHalSensor,
                                  int sensorIndexDual,
                                  int scenario, MUINT32 expo) {
    MUINT32 max_exp;

  pHalSensor->sendCommand(
    sensorIndexDual, NSCam::SENSOR_CMD_GET_STAGGER_MAX_EXP_TIME,
    (MUINTPTR)&scenario, (MUINTPTR)&expo,
    (MUINTPTR)&max_exp);
  PRINT_MSG("%dexp max exposure=%d\n", expo - HDR_RAW_STAGGER_MIN + 2, max_exp);
}
#endif

void test_SensorInterface(int sendev, unsigned int scenario, int input_fps) {
  unsigned int i;
  char const* const szCallerName = "R1";
  NSCam::IHalSensor* pHalSensor = NULL;
  NSCam::IHalSensor::ConfigParam configParam;
  NSCam::SensorStaticInfo sensorStaticInfo;
  NSCam::SensorDynamicInfo sensorDynamicInfo;
  int rgbw_out = 0;
  int width = 0;
  int height = 0;
  int fps = 0;
  int ret;
  int expo_2_scenario = 0, expo_3_scenario = 0;
  int max_exp = 0;
  int rolling_shutter = 0;
  int exp_margin = 0;
  int min_shutter = 0;
  int shutter_step = 0;
  __u32 binning_type = 0;
  __u32 rawFmtType = 0;
  __u32 sensorFormatOrder = 0;
  MUINT32 stagger_type = HDR_NONE;
  unsigned int again_min, again_max;
  unsigned int dgain_min, dgain_max, dgain_step;
  std::vector<int> seninf_fds;
  int seninf_fd;
  int sensorFixIndex = 0;

#if TEST_SEAMLESS_SWITCH
  struct v4l2_ext_control ext_ctrl;
  std::vector<uint32_t> target;
  struct mtk_seamless_target_scenarios sts;
  struct mtk_seamless_switch_param ssp;
  int sec_to_switch_2_exp = 10, sec_to_switch_3_exp = 15;
  __u32 targets[SENSOR_SCENARIO_ID_MAX];

  sts.target_scenario_ids = targets;
#endif

  NSCam::IHalSensorList* const pHalSensorList = NSCam::IHalSensorList::get();

  pHalSensorList->searchSensors();
  unsigned int const sensorNum = pHalSensorList->queryNumberOfSensors();

  for (i = 0; i < sensorNum; i++) {
    int sensorIndexDual = pHalSensorList->querySensorDevIdx(i);
    if (sendev & sensorIndexDual) {
      int sensorIndex = i;  // IMGSENSOR_SENSOR_DUAL2IDX(sensorIndexDual);

      PRINT_MSG("name:%s type:%d \n",
                pHalSensorList->queryDriverName(sensorIndex),
                pHalSensorList->queryType(sensorIndex));
      PRINT_MSG("index:%d, SensorDevIdx:%d \n", sensorIndex,
                pHalSensorList->querySensorDevIdx(sensorIndex));

      pHalSensorList->querySensorStaticInfo(sensorIndexDual, &sensorStaticInfo);

      width = sensorStaticInfo.mode_stats[scenario].cropInfo.w2_tg_size;
      height = sensorStaticInfo.mode_stats[scenario].cropInfo.h2_tg_size;
      fps = sensorStaticInfo.mode_stats[scenario].fps;


      binning_type = sensorStaticInfo.mode_stats[scenario].binning_type;
      sensorFormatOrder =
        sensorStaticInfo.mode_stats[scenario].sensorFormatOrder;
      rawFmtType = sensorStaticInfo.mode_stats[scenario].rawFmtType;
      PRINT_MSG("scenario(%d) , binning type = %u\n", scenario, binning_type);
      PRINT_MSG("scenario(%d) , rawFmtType = %u\n", scenario, rawFmtType);
      PRINT_MSG("scenario(%d) , OB_pedestal = %u\n", scenario,
                  sensorStaticInfo.OB_pedestal);
      PRINT_MSG("scenario(%d) , sensorFormatOrder = %u\n",
        scenario, sensorFormatOrder);
      PRINT_MSG("scenario(%d) , seamless_targets_count = %d\n",
        scenario, sensorStaticInfo.mode_stats[scenario].seamless_targets_count);
      for (int j = 0;
          j < sensorStaticInfo.mode_stats[scenario].seamless_targets_count;
          j++) {
          PRINT_MSG("XXX target_scenario_ids[%d] %u\n", j,
          sensorStaticInfo.mode_stats[scenario].seamless_targets_scenarios[j]);
      }

#if 0
      switch (scenario) {
        case NSCam::SENSOR_SCENARIO_ID_NORMAL_PREVIEW:
          width = sensorStaticInfo.previewWidth;
          height = sensorStaticInfo.previewHeight;
          fps = sensorStaticInfo.previewFrameRate;
          break;
        case NSCam::SENSOR_SCENARIO_ID_NORMAL_CAPTURE:
          width = sensorStaticInfo.captureWidth;
          height = sensorStaticInfo.captureHeight;
          fps = sensorStaticInfo.captureFrameRate;
          break;
        case NSCam::SENSOR_SCENARIO_ID_NORMAL_VIDEO:
          width = sensorStaticInfo.videoWidth;
          height = sensorStaticInfo.videoHeight;
          fps = sensorStaticInfo.videoFrameRate;
          break;
        case NSCam::SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO:
          width = sensorStaticInfo.video1Width;
          height = sensorStaticInfo.video1Height;
          fps = sensorStaticInfo.video1FrameRate;
          break;
        case NSCam::SENSOR_SCENARIO_ID_SLIM_VIDEO:
          width = sensorStaticInfo.video2Width;
          height = sensorStaticInfo.video2Height;
          fps = sensorStaticInfo.video2FrameRate;
          break;
        case NSCam::SENSOR_SCENARIO_ID_CUSTOM1:
          width = sensorStaticInfo.SensorCustom1Width;
          height = sensorStaticInfo.SensorCustom1Height;
          fps = sensorStaticInfo.custom1FrameRate;
          break;
        case NSCam::SENSOR_SCENARIO_ID_CUSTOM2:
          width = sensorStaticInfo.SensorCustom2Width;
          height = sensorStaticInfo.SensorCustom2Height;
          fps = sensorStaticInfo.custom2FrameRate;
          break;
        case NSCam::SENSOR_SCENARIO_ID_CUSTOM3:
          width = sensorStaticInfo.SensorCustom3Width;
          height = sensorStaticInfo.SensorCustom3Height;
          fps = sensorStaticInfo.custom3FrameRate;
          break;
        case NSCam::SENSOR_SCENARIO_ID_CUSTOM4:
          width = sensorStaticInfo.SensorCustom4Width;
          height = sensorStaticInfo.SensorCustom4Height;
          fps = sensorStaticInfo.custom4FrameRate;
          break;
        case NSCam::SENSOR_SCENARIO_ID_CUSTOM5:
          width = sensorStaticInfo.SensorCustom5Width;
          height = sensorStaticInfo.SensorCustom5Height;
          fps = sensorStaticInfo.custom5FrameRate;
          break;

        default:
          break;
      }
#endif
      PRINT_MSG("Sensor index:%d, scenarioId:%d\n", sensorIndex, scenario);
      PRINT_MSG("crop w:%d, h:%d\n", width, height);
      PRINT_MSG("HDR_Support:%d\n", sensorStaticInfo.HDR_Support);
      PRINT_MSG("scenario(%d) , RGBW_Support = %u\n", scenario,
              sensorStaticInfo.RGBW_Support);
      PRINT_MSG("scenario(%d) , PDAF_Support = %u, dpc(%d), pdc(%d)\n",
              scenario, sensorStaticInfo.PDAF_Support,
              sensorStaticInfo.mode_stats[scenario].isDpcEnabled,
              sensorStaticInfo.mode_stats[scenario].isPdcEnabled);
      PRINT_MSG("scenario(%d) , Def_MirrorFlip = %u\n", scenario,
                  sensorStaticInfo.Def_MirrorFlip);
      PRINT_MSG("scenario(%d) , sensorFormatCellType = %u\n",
              scenario, sensorStaticInfo.mode_stats[scenario].sensorFormatCellType);

      pHalSensor = pHalSensorList->createSensor(szCallerName, sensorIndex);

      if (!pHalSensor) {
        PRINT_ERR("createSensor fail");
        return;
      }

      /* cmd before power-on */
      int queryScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
      SensorCropWinInfo rSensorCropInfo;
      ret = pHalSensor->sendCommand(
          sensorIndexDual, NSCam::SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
          (MUINTPTR)&queryScenario, (MUINTPTR)&rSensorCropInfo, 0);
      PRINT_MSG("SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO ret %d\n", ret);

      pHalSensor->sendCommand(
              sensorIndexDual, NSCam::SENSOR_CMD_GET_SENSOR_RGBW_OUTPUT_MODE,
              (MUINTPTR)&scenario, (MUINTPTR)&rgbw_out, 0);
      PRINT_MSG("SENSOR_CMD_GET_SENSOR_RGBW_OUTPUT_MODE rgbw mode = %d\n",
              rgbw_out);

      pHalSensor->sendCommand(
              sensorIndexDual, NSCam::SENSOR_CMD_GET_GAIN_RANGE_BY_SCENARIO,
              (MUINTPTR)&scenario, (MUINTPTR)&again_min, (MUINTPTR)&again_max);
      PRINT_MSG("ana gain min/max = %u/%u\n", again_min, again_max);

      pHalSensor->sendCommand(
              sensorIndexDual, NSCam::SENSOR_CMD_GET_DIG_GAIN_RANGE_BY_SCENARIO,
              (MUINTPTR)&scenario, (MUINTPTR)&dgain_min, (MUINTPTR)&dgain_max);
      PRINT_MSG("dig gain min/max = %u/%u\n", dgain_min, dgain_max);
      pHalSensor->sendCommand(
              sensorIndexDual, NSCam::SENSOR_CMD_GET_DIG_GAIN_STEP,
              (MUINTPTR)&dgain_step, 0, 0);
      PRINT_MSG("dig gain step = %u\n", dgain_step);

      PRINT_MSG("pHalSensor->powerOn start\n");
      pHalSensor->powerOn(szCallerName, 1,
        reinterpret_cast<MUINT*>(&sensorIndex));

      configParam = {
          .index = (MUINT)sensorIndex,
          .crop = NSCam::MSize(width, height),
          .scenarioId = (MUINT)scenario,
          .isBypassScenario = 0,
          .isContinuous = 1,
          //              .isp_tg_num          = 1,
          //              .isp_grab_alignment  = 64,
          //              .isp_pixel_mode      = FOUR_PIXEL_MODE,
      };
      if (input_fps != 0) {
        configParam.framerate = input_fps;
        fps = input_fps * 10;
      }

      MUINT32 mipi_rate = 0;
      sensorFixIndex = IMGSENSOR_SENSOR_DUAL2IDX(sensorIndexDual);

      const struct sensor_entity_info *info = sensor_entity_get_info_by_idx(
              sensorFixIndex);
      if (info == NULL) {
          PRINT_MSG("info is null\n");
          return;
      }

      int subdev_fd = ::open(info->devpath, O_RDWR);
      if (subdev_fd < 0) {
          PRINT_MSG("error when open dev %s\n", info->devpath);
          return;
      }

#if TEST_SEAMLESS_SWITCH
      PRINT_MSG("[TEST_SEAMLESS_SWITCH] >>>>>>> \n");

      show_seamless_scenario(pHalSensor, sensorIndexDual, scenario);
      if (SENSOR_SCENARIO_ID_NONE != expo_2_scenario) {
          show_seamless_scenario(pHalSensor,
                                 sensorIndexDual,
                                 expo_2_scenario);
          show_stagger_max_expo(pHalSensor,
                                sensorIndexDual,
                                expo_2_scenario,
                                HDR_RAW_STAGGER_2EXP);
      }
      if (SENSOR_SCENARIO_ID_NONE != expo_3_scenario) {
          show_seamless_scenario(pHalSensor,
                                 sensorIndexDual, expo_3_scenario);
          show_stagger_max_expo(pHalSensor, sensorIndexDual,
                                expo_3_scenario, HDR_RAW_STAGGER_2EXP);
          show_stagger_max_expo(pHalSensor, sensorIndexDual,
                                expo_3_scenario, HDR_RAW_STAGGER_3EXP);
      }

      {
          // set seamless scenario support list to adaptor to merge vc_info
        pHalSensor->sendCommand(
            sensorIndexDual, NSCam::SENSOR_CMD_GET_SEAMLESS_SCENARIOS,
            (MUINTPTR)&scenario, (MUINTPTR)&target, 0);

        PRINT_MSG("XXX sts.count %d\n", target.size());
        for (int j = 0; j < target.size(); ++j) {
            PRINT_MSG("XXX target_scenario_ids[%d] %d\n", j, target[j]);
        }

        sts.count = target.size();
        sts.target_scenario_ids = target.data();

        memset(&ext_ctrl, 0, sizeof(ext_ctrl));
        ext_ctrl.id = V4L2_CID_SEAMLESS_SCENARIOS;
        ext_ctrl.size = sizeof(sts);
        ext_ctrl.ptr = &sts;

        test_s_ctrl(subdev_fd, &ext_ctrl);
      }

      PRINT_MSG("<<<<<<< [TEST_SEAMLESS_SWITCH] done\n");
#endif

      struct v4l2_subdev_format sf;
      ::memset(&sf, 0, sizeof(sf));
      sf.pad = 0;
      sf.which = V4L2_SUBDEV_FORMAT_ACTIVE;
      sf.format.width = 0;
      sf.format.height = 0;
      sf.format.code = 0x10000000 | (scenario << 16);
      ret = ::ioctl(subdev_fd, VIDIOC_SUBDEV_S_FMT, &sf);
      if (ret) {
          PRINT_MSG("error when set fmt dev %s\n", info->devpath);
          // ::close(subdev_fd);
      }

      test_CID(subdev_fd, true);

      seninf_fd = streamon(sensorFixIndex);
      seninf_fds.push_back(seninf_fd);

      pHalSensor->sendCommand(sensorIndexDual,
                              NSCam::SENSOR_CMD_GET_MIPI_PIXEL_RATE,
                              (MUINTPTR)&scenario, (MUINTPTR)&mipi_rate,
                              (MUINTPTR)&fps);



      pHalSensor->sendCommand(
        sensorIndexDual, NSCam::SENSOR_CMD_GET_SENSOR_ROLLING_SHUTTER,
        (MUINTPTR)&rolling_shutter, (MUINTPTR)nullptr, (MUINTPTR)&scenario);
      PRINT_MSG("main/rolling_shutter=%d\n\n", rolling_shutter);

      pHalSensor->sendCommand(
        sensorIndexDual, NSCam::SENSOR_CMD_GET_EXPOSURE_MARGIN_BY_SCENARIO,
        (MUINTPTR)&scenario, (MUINTPTR)&exp_margin, (MUINTPTR)nullptr);
      PRINT_MSG("main/exp_margin=%d\n\n", exp_margin);

      PRINT_MSG("main/atv-Continous=%u\n\n", configParam.isContinuous);
      PRINT_MSG("main/atv-BypassSensorScenario=%u\n\n",
                configParam.isBypassScenario);

      pHalSensor->sendCommand(
        sensorIndexDual, NSCam::SENSOR_CMD_GET_MIN_SHUTTER_BY_SCENARIO,
        (MUINTPTR)&scenario, (MUINTPTR)&min_shutter, (MUINTPTR)&shutter_step);
      PRINT_MSG("main/min_shutter=%d shutter_step=%d\n\n",
                min_shutter, shutter_step);

      // Only can get current sensor information.
      pHalSensor->querySensorDynamicInfo(
          pHalSensorList->querySensorDevIdx(sensorIndex), &sensorDynamicInfo);
      PRINT_MSG("TgInfo[%d] = %d\n", sensorIndex, sensorDynamicInfo.TgInfo);
      PRINT_MSG("pixelMode[%d] = %d\n", sensorIndex,
                sensorDynamicInfo.pixelMode);
      PRINT_MSG("mipi rate = %d\n", mipi_rate);

#if TEST_SEAMLESS_SWITCH
      for (unsigned int counter = 0; counter < 10000; counter++) {
          usleep(1000000);

          if (sec_to_switch_2_exp < 0 && sec_to_switch_3_exp < 0)
              break;

          if (sec_to_switch_2_exp >= 0) sec_to_switch_2_exp--;
          if (sec_to_switch_3_exp >= 0) sec_to_switch_3_exp--;

          if (0 == sec_to_switch_2_exp &&
              expo_2_scenario != SENSOR_SCENARIO_ID_NONE) {
              memset(&ext_ctrl, 0, sizeof(ext_ctrl));
              ext_ctrl.id = V4L2_CID_START_SEAMLESS_SWITCH;
              ext_ctrl.size = sizeof(ssp);
              ext_ctrl.ptr = &ssp;

              ssp.target_scenario_id = expo_2_scenario;

              ssp.ae_ctrl[0].exposure.arr[0]= 200;
              ssp.ae_ctrl[0].exposure.arr[1]= 201;
              ssp.ae_ctrl[0].exposure.arr[2]= 202;

              ssp.ae_ctrl[0].gain.arr[0]= 200;
              ssp.ae_ctrl[0].gain.arr[1]= 201;
              ssp.ae_ctrl[0].gain.arr[2]= 202;

              ssp.ae_ctrl[1].exposure.arr[0]= 310;
              ssp.ae_ctrl[1].exposure.arr[1]= 311;
              ssp.ae_ctrl[1].exposure.arr[2]= 312;

              ssp.ae_ctrl[1].gain.arr[0]= 310;
              ssp.ae_ctrl[1].gain.arr[1]= 311;
              ssp.ae_ctrl[1].gain.arr[2]= 312;

              test_s_ctrl(subdev_fd, &ext_ctrl);
              PRINT_MSG("seamless switch to 2 expo (scenario %d)...\n",
                        expo_2_scenario);
          }

          if (0 == sec_to_switch_3_exp &&
              expo_3_scenario != SENSOR_SCENARIO_ID_NONE) {
              memset(&ext_ctrl, 0, sizeof(ext_ctrl));
              ext_ctrl.id = V4L2_CID_START_SEAMLESS_SWITCH;
              ext_ctrl.size = sizeof(ssp);
              ext_ctrl.ptr = &ssp;

              ssp.target_scenario_id = expo_3_scenario;

              ssp.ae_ctrl[0].exposure.arr[0]= 200;
              ssp.ae_ctrl[0].exposure.arr[1]= 201;
              ssp.ae_ctrl[0].exposure.arr[2]= 202;

              ssp.ae_ctrl[0].gain.arr[0]= 200;
              ssp.ae_ctrl[0].gain.arr[1]= 201;
              ssp.ae_ctrl[0].gain.arr[2]= 202;

              ssp.ae_ctrl[1].exposure.arr[0]= 310;
              ssp.ae_ctrl[1].exposure.arr[1]= 311;
              ssp.ae_ctrl[1].exposure.arr[2]= 312;

              ssp.ae_ctrl[1].gain.arr[0]= 310;
              ssp.ae_ctrl[1].gain.arr[1]= 311;
              ssp.ae_ctrl[1].gain.arr[2]= 312;

              test_s_ctrl(subdev_fd, &ext_ctrl);
              PRINT_MSG("seamless switch to 3 expo (scenario %d)...\n",
                        expo_3_scenario);
          }
      }
#endif
    ::close(subdev_fd);
    }
  }

  PRINT_MSG("Press ENTER to exit...\n");
  if (getchar() == EOF)
    PRINT_MSG("getchar failed\n");

  for (i = 0; i < seninf_fds.size(); i++) {
      streamoff(sensorFixIndex, seninf_fds[i]);
      ::close(seninf_fds[i]);
  }
  seninf_fds.clear();
}

/*****************************************************************************
 *  Main Function
 *****************************************************************************/
int main(int argc, char** argv) {
  MUINT32 ret = MFALSE;
  MUINT32 sensorDev = 0, scenario = 0, fps = 0;
  MUINT32 drl_test_case = 0;
  MUINT32 max_test_case = 0;

  PRINT_MSG("sizeof long : %d\n", (int)sizeof(uint32_t));

  if (argc < 2) {
    show_Sensors();
    PRINT_MSG("Param: 1 <sensorDev> <scenario> <fps>\n");
    PRINT_MSG("<sensorDev> : "
      "testmdl(0), main(1), Sub(2), Main2(4), sub2(8), Main3(16)\n");
    PRINT_MSG("<scenario>  : "
      "Pre(%d), Cap(%d), VD(%d), slim1(%d), slim2(%d), or TM pattern id\n",
      SENSOR_SCENARIO_ID_NORMAL_PREVIEW,
      SENSOR_SCENARIO_ID_NORMAL_CAPTURE,
      SENSOR_SCENARIO_ID_NORMAL_VIDEO,
      SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO,
      SENSOR_SCENARIO_ID_SLIM_VIDEO);
    PRINT_MSG("<Test ID>: (total test case %d)\n", max_test_case);
#ifndef SENTEST_LEGACY
    max_test_case = sizeof(support_test_case) / sizeof(struct test_list);

    for (MUINT32 i = 0; i < max_test_case; i++)
      PRINT_MSG("      ID: %03d\t%s\n",
              support_test_case[i].id,
              support_test_case[i].test_name);
#endif
    return -1;
  }

  if (argc > DEVICES_ID)
    sensorDev = atoi(argv[DEVICES_ID]);
  if (argc > SCENARIO)
    scenario = atoi(argv[SCENARIO]);
  if (argc > FPS)
    fps = atoi(argv[FPS]);
  if (argc > DRL_TEST_ID)
    drl_test_case = atoi(argv[DRL_TEST_ID]);

  if (scenario >= SENSOR_SCENARIO_ID_MAX) {
    PRINT_MSG("invalid scenario:%u\n", scenario);
    return 0;
  }

  if (drl_test_case > SENTEST1_0) {
    ret = sentest_v2(argc, argv);
  } else if (sensorDev == 0) {
    show_Sensors();
    streamon_tm(static_cast<int>(scenario));
  } else {
    PRINT_MSG("argc num:%d\n", argc);
    test_driver_cid(sensorDev, scenario);
    test_SensorInterface(sensorDev, (unsigned int)scenario, fps);
  }
  return ret;
}

