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
#include <sys/stat.h>
#include <dirent.h>
#include <errno.h>

#include <test/drl_sensor_header.h>
#include <test/drl_utility.h>

#include <kernel-headers/kd_imgsensor_define_v4l2_vnd.h>
#include <kernel-headers/imgsensor-user_vnd.h>
#include <kernel-headers/mtk_cam_seninf_control.h>

#include <sal_mgr_v2_0/SALMgr.h>
#include <sal_mgr_v2_0/ut_utils.h>

#include <chrono>
#include <vector>
#include <algorithm>
#include <utility>

#include "include/sensor-entity_test.h"

extern int query_ext_ctrl_by_name(int fd, const char *name,
        struct v4l2_query_ext_ctrl *ctrl);
extern int set_ext_ctrls(int fd, __u32 cid, int val);

mean_list_struct::~mean_list_struct() {
}

mean_list_struct::mean_list_struct(const mean_list_struct& other) {
    this->mean_table = other.mean_table;
    this->mean_avg = other.mean_avg;
    this->std = other.std;
    this->mean_diff = other.mean_diff;
    this->max_frame = other.max_frame;
    this->vc_feature = other.vc_feature;
}

mean_list_struct& mean_list_struct::operator=(const mean_list_struct& other) {
    if (this == &other)
        return *this;

    this->mean_table = other.mean_table;
    this->mean_avg = other.mean_avg;
    this->std = other.std;
    this->mean_diff = other.mean_diff;
    this->max_frame = other.max_frame;
    this->vc_feature = other.vc_feature;
    return *this;
}

void mean_list_struct::allocate_mean_table(MUINT32 const table_size) {
    mean_table.clear();
    mean_table.resize(table_size);
}

void mean_list_struct::deallocate_mean_table(void) {
    mean_table.clear();
    max_frame = mean_table.size();
    LOG_MSG("[debug] max_frame %d\n", max_frame);
}

void timestamp::start(void) {
    begin_us = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
}

MDOUBLE timestamp::get_druation(void) {
    MUINT64 end_us;
    end_us = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();

    return (MDOUBLE)(end_us - begin_us) / 1000;
}

int test_s_ctrl(int fd, v4l2_ext_control *ext_ctrl) {
  int ret;
  struct v4l2_ext_controls ext_ctrls;

  memset(&ext_ctrls, 0, sizeof(ext_ctrls));

  ext_ctrls.count = 1;
  ext_ctrls.controls = ext_ctrl;

  ret = ::ioctl(fd, VIDIOC_S_EXT_CTRLS, &ext_ctrls);

  return ret;
}

MBOOL bayer_order_mapping(const MUINT32 bayerOrder,
    const MUINT32 bitDepth, MUINT32& pixelformate) {
    MUINT32 ret = MFALSE;
    switch (bitDepth) {
        case 8: {
            switch (bayerOrder) {
            case NSCam::SENSOR_FORMAT_ORDER_RAW_B:
                pixelformate = V4L2_PIX_FMT_SBGGR8;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_RAW_Gb:
                pixelformate = V4L2_PIX_FMT_SGBRG8;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_RAW_Gr:
                pixelformate = V4L2_PIX_FMT_SGRBG8;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_RAW_R:
                pixelformate = V4L2_PIX_FMT_SRGGB8;
                break;
            default:
                LOG_ERR("invailed bayerOrder (%d)\n", bayerOrder);
                ret = MTRUE;
                break;
            }
            break;
        }
        case 10: {
            switch (bayerOrder) {
            case NSCam::SENSOR_FORMAT_ORDER_RAW_B:
                pixelformate = V4L2_PIX_FMT_SBGGR10;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_RAW_Gb:
                pixelformate = V4L2_PIX_FMT_SGBRG10;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_RAW_Gr:
                pixelformate = V4L2_PIX_FMT_SGRBG10;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_RAW_R:
                pixelformate = V4L2_PIX_FMT_SRGGB10;
                break;
            default:
                LOG_ERR("invailed bayerOrder (%d)\n", bayerOrder);
                ret = MTRUE;
                break;
            }
            break;
        }
        case 12: {
            switch (bayerOrder) {
            case NSCam::SENSOR_FORMAT_ORDER_RAW_B:
                pixelformate = V4L2_PIX_FMT_SBGGR12;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_RAW_Gb:
                pixelformate = V4L2_PIX_FMT_SGBRG12;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_RAW_Gr:
                pixelformate = V4L2_PIX_FMT_SGRBG12;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_RAW_R:
                pixelformate = V4L2_PIX_FMT_SRGGB12;
                break;
            default:
                LOG_ERR("invailed bayerOrder (%d)\n", bayerOrder);
                ret = MTRUE;
                break;
            }
            break;
        }
        case 14: {
            switch (bayerOrder) {
            case NSCam::SENSOR_FORMAT_ORDER_RAW_B:
                pixelformate = V4L2_PIX_FMT_SBGGR14;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_RAW_Gb:
                pixelformate = V4L2_PIX_FMT_SGBRG14;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_RAW_Gr:
                pixelformate = V4L2_PIX_FMT_SGRBG14;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_RAW_R:
                pixelformate = V4L2_PIX_FMT_SRGGB14;
                break;
            default:
                LOG_ERR("invailed bayerOrder (%d)\n", bayerOrder);
                ret = MTRUE;
                break;
            }
            break;
        }
        case 16: {
            switch (bayerOrder) {
            case NSCam::SENSOR_FORMAT_ORDER_RAW_B:
                pixelformate = V4L2_PIX_FMT_SBGGR16;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_RAW_Gb:
                pixelformate = V4L2_PIX_FMT_SGBRG16;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_RAW_Gr:
                pixelformate = V4L2_PIX_FMT_SGRBG16;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_RAW_R:
                pixelformate = V4L2_PIX_FMT_SRGGB16;
                break;
            default:
                LOG_ERR("invailed bayerOrder (%d)\n", bayerOrder);
                ret = MTRUE;
                break;
            }
            break;
        }
        default:
            LOG_ERR("invailed bit_depth (%d)\n", bitDepth);
            ret = MTRUE;
            break;
    }
    LOG_MSG("bayerOrder(%d), bitDepth(%d)\n", bayerOrder, bitDepth);
    return ret;
}


static bool saveToFile(char const* const fname,
                   uint8_t* const buf,
                   uint32_t const size) {
  int nw, cnt = 0;
  uint32_t written = 0;
  int ret = true;

  // LOG_INF("opening file [%s]\n", fname);
  int fd = ::open(fname, O_RDWR | O_CREAT, S_IRWXU);
  if (fd < 0) {
    LOG_ERR("failed to create file [%s]\n", fname);
    return false;
  }

  // LOG_INF("writing %d bytes to file [%s]\n", size, fname);
  while (written < size) {
    nw = ::write(fd, buf + written, size - written);
    if (nw < 0) {
      LOG_ERR("failed to write to file [%s] at written %d bytes, errno %s\n"
        , fname
        , written
        , strerror(errno));
      ret = false;
      break;
    }
    written += nw;
    cnt++;
  }
    // LOG_INF("done writing %d bytes to file [%s] in %d passes\n", size, fname,
  // cnt);
  if (::fsync(fd))
    LOG_ERR("failed to fsync file [%s]\n", fname);
  ::close(fd);
  return ret;
}

MBOOL onDumpBuffer(void* vaddr,
    char* filename, const MUINT32 buf_size) {

    if (vaddr == NULL) {
        LOG_ERR("dumpbuf vaddr is null\n");
        return MTRUE;
    }

    if (filename == NULL) {
        LOG_ERR("filename is null\n");
        return MTRUE;
    }

    if (saveToFile(filename,
            reinterpret_cast<unsigned char*>(vaddr), buf_size) == true) {
        LOG_MSG("DRL %s: saveBufToFile Done\n", filename);
    } else {
        LOG_ERR("DRL %s: saveBufToFile Fail \n", filename);
        return MTRUE;
    }
    return MFALSE;
}

MBOOL sensor_id_mapping(const MUINT32 input_sensor_id, MUINT32& sal_sensor_id) {
    MUINT32 temp = input_sensor_id;
    if (input_sensor_id > DUAL_CAMERA_MAIN_4_SENSOR) {
        LOG_ERR("sensor_id(%d) is invalid\n", input_sensor_id);
        return MTRUE;
    }

    sal_sensor_id = 0;
    while (temp > 1) {
        temp /= 2;
        sal_sensor_id++;
    }
    LOG_MSG("sal_sensor_id = %d\n", sal_sensor_id);
    return MFALSE;
}

MBOOL manual_setting_dump(char* config_file_name,
    MUINT32 sensorDev, MUINT32 scenario) {

    drl_sensorCfg *sensorCfg = NULL;
    sal_config salCfg;
    char dumpfile[256];
    MBOOL ret = MFALSE;
    MUINT32 stride_temp = 0;
    std::vector<manual_cfg> config_list;
    std::vector<mean_list_struct> raw_mean_table;

    sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
      LOG_ERR("drl_sensorCfg::getInstance faill\n");
      return 0;
    }

    dumpfile[0] = '\0';
    if (parse_config_file(config_file_name, config_list, dumpfile) == MTRUE) {
        LOG_ERR("fail at parse_config_file\n");
        return MTRUE;
    }

    if (query_sensor_info(sensorDev, scenario) == MTRUE) {
        LOG_ERR("fail at query_sensor_info\n");
        goto error_return_flow;
    }

    if (manual_cfg_mapping(config_list) == MTRUE) {
        LOG_ERR("fail at manual_cfg_mapping\n");
        goto error_return_flow;
    }

    if (bayer_order_mapping(sensorCfg->bayer_order,
                               sensorCfg->bit_depth,
                               salCfg.pixelformate) == MTRUE) {
        LOG_ERR("fail at bayer_order_mapping\n");
        goto error_return_flow;
    }

    if (sal_sensor_dev_mapping(sensorDev, salCfg)) {
        LOG_ERR("sal_sensor_dev_mapping fail\n");
        goto error_return_flow;
    }

    if (sensor_id_mapping(sensorCfg->sensorIndex, salCfg.sensor_idx)) {
        LOG_ERR("sal_sensor_dev_mapping fail\n");
        goto error_return_flow;
    }

    if (set_isp_clk_ctrl_flow_en(sensorCfg->seninf_fd, true)) {
        LOG_ERR("set_isp_clk_ctrl_flow_en fail\n");
        goto error_return_flow;
    }

    salCfg.width = sensorCfg->img_w;
    salCfg.height = sensorCfg->img_h;
    salCfg.stride = 2 * sensorCfg->img_w;
    salCfg.dumpPath = dumpfile;
    salCfg.scenario = sensorCfg->scenario;
    salCfg.sensorInfo_name = config_file_name;
    salCfg.dump_num = sensorCfg->setting_list.size();

#if DRL_DEBUG_EN
    LOG_MSG("salCfg.sensor_idx = %d \n", salCfg.sensor_idx);
    LOG_MSG("salCfg.width = %d \n", salCfg.width);
    LOG_MSG("salCfg.height = %d \n", salCfg.height);
    LOG_MSG("salCfg.dumpPath = %s \n", salCfg.dumpPath);
    LOG_MSG("salCfg.scenario = %d \n", salCfg.scenario);
    LOG_MSG("salCfg.sensorInfo_name = %s \n", salCfg.sensorInfo_name);
    LOG_MSG("salCfg.dump_num = %d \n", salCfg.dump_num);
#endif

    ret |= dump_pure_raw(salCfg,
                        manual_setting_dump_deq_ops,
                        NULL,
                        raw_mean_table);

    free_sensor_cfg_resoure(sensorCfg);
    return ret;

error_return_flow:
    free_sensor_cfg_resoure(sensorCfg);
    return MTRUE;
}

MBOOL _mkdir_p(const char *dumppath) {
    MBOOL ret = MFALSE;
    char temp_path[256];
    char *ptr = NULL;
    size_t len;

    if (snprintf(temp_path, sizeof(temp_path), "%s", dumppath) < 0) {
        LOG_ERR("snprintf composed temp_path failed \n");
        ret |= MTRUE;
    }

    len = strlen(temp_path);
    if (len == 0) {
        return MTRUE;
    }

    /* delete the last / if existed */
    if (temp_path[len - 1] == '/')
        temp_path[len - 1] = 0;

    for (ptr = temp_path + 1; ((ptr != NULL) ? *ptr : 0); ptr++) {
        if (*ptr == '/') {
            *ptr = 0;
            if (!mkdir(temp_path, S_IRWXU | S_IRWXG | S_IROTH | S_IXOTH)) {
                if (errno != EEXIST) {
                    LOG_ERR("mkdir fail (%s)\n", ::strerror(errno));
                    *ptr = '/';
                    return MTRUE;
                }
            }
            *ptr = '/';
        }
    }

    if (!mkdir(temp_path, S_IRWXU | S_IRWXG | S_IROTH | S_IXOTH)) {
        if (errno != EEXIST) {
            LOG_ERR("mkdir fail (%s)\n", ::strerror(errno));
            return MTRUE;
        }
    }
    return ret;
}


static MBOOL manual_cfg_mapping(
     const std::vector<manual_cfg>& config_list) {
    drl_sensorCfg *sensorCfg = NULL;
    sensorCfg = drl_sensorCfg::getInstance();
    MUINT32 index = 0;
    MINT32 fine_integ_line = 0;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        return MTRUE;
    }

    if (sensorCfg->pHalSensor == NULL) {
        LOG_ERR("sensorCfg->pHalSensor failed !\n");
        return MTRUE;
    }
    sensorCfg->pHalSensor->sendCommand(sensorCfg->sensorIndex,
        NSCam::SENSOR_CMD_GET_FINE_INTEGRATION_LINE,
        (MUINTPTR)&sensorCfg->scenario, (MUINTPTR)&fine_integ_line, 0);

    while (index < config_list.size()) {
        sensor_cfg sensor_config;
        manual_cfg config;

        if (index >= config_list.size()) {
            LOG_ERR("manual setting index(%u) is out of the range(%lu)\n",
                index, config_list.size());
            return MTRUE;
        }

        config = config_list.at(index++);
        if (config.exposure_id != NORMAL_EXP) {
            LOG_ERR(
                "fail at request_id(%u), exp_type must start from NE\n",
                config.request_id);
            return MTRUE;
        }

        sensor_config.exp_NE = (MDOUBLE)config.exp_us;
        if (exp_setting_checker(sensor_config.exp_NE,
            sensor_config.exp_line_NE) == MTRUE) {
            LOG_ERR("exp_setting_checker failed !\n");
            return MTRUE;
        }

        sensor_config.skip_frame = config.skip_frame;
        sensor_config.a_gain_NE =
            (MDOUBLE)(config.a_gain * sensorCfg->min_gain);

        // if still have next setting check 2 exp ?
        if (index < config_list.size()) {
            if (config_list.at(index).exposure_id == STAG_2_EXP) {
                // if still have next setting 3 exp
                if ((index + 1) < config_list.size()) {
                    if (config_list.at(index + 1).exposure_id == STAG_3_EXP) {
                        config = config_list.at(index++);
                        sensor_config.exp_ME = (MDOUBLE)config.exp_us;
                        if (exp_setting_checker(sensor_config.exp_ME,
                            sensor_config.exp_line_ME) == MTRUE) {
                            LOG_ERR("exp_setting_checker failed !\n");
                            return MTRUE;
                        }
                        sensor_config.a_gain_ME =
                            (MDOUBLE)(config.a_gain * sensorCfg->min_gain);
                    }
                }
                config = config_list.at(index++);
                sensor_config.exp_SE = (MDOUBLE)config.exp_us;
                if (exp_setting_checker(sensor_config.exp_SE,
                    sensor_config.exp_line_SE) == MTRUE) {
                    LOG_ERR("exp_setting_checker failed !\n");
                    return MTRUE;
                }
                sensor_config.a_gain_SE =
                    (MDOUBLE)(config.a_gain * sensorCfg->min_gain);
            }
        }

        // add dummy enqueue setting
        if (sensorCfg->setting_list.size() == 0) {
            for (MUINT32 j = 0; j <= START_DUMP_FRAME; j++) {
                sensor_cfg dummy_cfg = sensor_config;
                dummy_cfg.skip_frame = 0;
                sensorCfg->setting_list.push_back(dummy_cfg);
            }
        }

        // copy extra setting for skiping frame use
        for (; sensor_config.skip_frame > 0; sensor_config.skip_frame--)
            sensorCfg->setting_list.push_back(sensor_config);

        sensorCfg->setting_list.push_back(sensor_config);
    }

#if DRL_DEBUG_EN

    LOG_MSG("\nparsing config list:\n");
    for (MUINT32 i = 0; i < config_list.size(); i++) {
        LOG_MSG(
    "req_id= %u, scen= %u, exp_id= %u, exp_us= %u, gain= %f, skip= %u\n",
          config_list.at(i).request_id,
          config_list.at(i).senario_mode,
          config_list.at(i).exposure_id,
          config_list.at(i).exp_us,
          config_list.at(i).a_gain,
          config_list.at(i).skip_frame);
    }

    LOG_MSG("\n\nmapping to sensorCfg:\n");
    for (MUINT32 i = 0; i < sensorCfg->setting_list.size(); i++) {
        LOG_MSG(
        "NE:%.1f, ME:%.1f, SE:%.1f, g_N:%.1f, g_M:%.1f, g_S:%.1f, skip= %u\n",
            sensorCfg->setting_list.at(i).exp_NE,
            sensorCfg->setting_list.at(i).exp_ME,
            sensorCfg->setting_list.at(i).exp_SE,
            sensorCfg->setting_list.at(i).a_gain_NE,
            sensorCfg->setting_list.at(i).a_gain_ME,
            sensorCfg->setting_list.at(i).a_gain_SE,
            sensorCfg->setting_list.at(i).skip_frame);
    }

#endif
    return MFALSE;
}

static MBOOL parse_config_file(const char* filename,
    std::vector<manual_cfg>& config_list, char (&dumpath)[256]) {
    char context[256];
    MUINT32 ret = MFALSE;
#define set_token "set"
#define dump_token "FolderDump"

    if (filename == NULL) {
        LOG_ERR("filename is NULL\n");
        ret = MTRUE;
        return ret;
    }

    FILE *fd = file_create(NULL, filename, "r+");

    if (fd == NULL) {
        LOG_ERR("fd is NULL\n");
        ret = MTRUE;
        return ret;
    }

    while (fgets(context, sizeof(context), fd)) {
        char* ptr = context;

        // skip the empty character
        while (*ptr == ' ' || *ptr == '\t') {
            ++ptr;
        }

        if (0 == strncmp(ptr, dump_token, strlen(dump_token))) {
            ptr = strchr(ptr + sizeof(dump_token), '=') + 1;

            while (ptr != NULL && *ptr == ' ')
                ++ptr;

            char* end = ptr;
            if (ptr != NULL) {
                if (end = strsep(&ptr, "\r")) {
                    if (snprintf(dumpath, sizeof(dumpath), "%s", end) < 0) {
                        LOG_ERR("snprintf compose dumpath fail\n");
                    }
                    LOG_MSG("dump path = %s \n", dumpath);
                }
            } else {
                LOG_ERR("ptr is NULL\n");
                return MTRUE;
            }

        } else if (0 == strncmp(ptr, set_token, strlen(set_token))) {
            manual_cfg config;
            char* end = strchr(ptr + sizeof(set_token), '=') + 1;

            if (sscanf(end, "%lu, %lu, %lu, %lu, %lf, %lf, %lu",
                &(config.request_id),
                &(config.senario_mode),
                &(config.exposure_id),
                &(config.exp_us),
                &(config.a_gain),
                &(config.d_gain),
                &(config.skip_frame)) >= 7) {
                if (config.request_id != config_list.size()) {
                    LOG_MSG(
                    "request_id (%u) is not matches with vector size: %s\n",
                        config.request_id, end);
                }
                config_list.push_back(config);
            } else {
                file_close(filename, fd);
                LOG_ERR(
                    "file: %s conifg format error\n",
                    filename);
                ret = MTRUE;
                return ret;
            }
        }
    }

#if DRL_DEBUG_EN
    LOG_MSG("dump path = %s \n", dumpath);
    for (MUINT32 i = 0; i < config_list.size(); i++) {
        LOG_MSG(
    "req_id= %u, scen= %u, exp_id= %u, exp_us= %u, gain= %f, skip= %u\n",
                        config_list.at(i).request_id,
                        config_list.at(i).senario_mode,
                        config_list.at(i).exposure_id,
                        config_list.at(i).exp_us,
                        config_list.at(i).a_gain,
                        config_list.at(i).skip_frame);
    }

#endif
    file_close(filename, fd);
    return ret;
}

MBOOL dump_captured_info(char* dumppath , char* img_dumppath) {
    char filename[256];
    char* ptr = NULL;
    char* dump_ptr = NULL;
    FILE *cam_info = NULL;
    MUINT32 temperature = 0;
    MUINT32 sensor_idx = 0;
    MBOOL ret = MFALSE;
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    NSCam::IHalSensorList*const pHalSensorList = NSCam::IHalSensorList::get();

    if (dumppath == NULL) {
        LOG_ERR("dumppath is null\n");
        return MTRUE;
    }

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MTRUE;
    }
    dump_ptr = dumppath;  // copy for parse path

#if DRL_DEBUG_EN
    LOG_MSG("scp dumppath: %s \n", dumppath);
#endif

    if (dump_ptr == NULL) {
        LOG_ERR("dump_ptr is NULL\n");
        return MTRUE;
    }

    ptr = strsep(&dump_ptr, ".");
    if (ptr == NULL) {
        LOG_ERR("strsep fail\n");
        return MTRUE;
    }

    if (snprintf(filename, sizeof(filename), "%s.txt", ptr) < 0) {
        LOG_ERR("snprintf compose filename failed\n");
        return MTRUE;
    }
    cam_info = file_create(NULL, filename, "w");

#if DRL_DEBUG_EN
    LOG_MSG("txt path: %s \n", filename);
#endif

    if (cam_info == NULL) {
        LOG_ERR("create fail\n");
        return MTRUE;
    }

    if (pHalSensorList == NULL) {
        LOG_ERR("pHalSensorList is NULL\n");
        return MTRUE;
    }

    if (pHalSensorList->queryNumberOfSensors() <= 0) {
        pHalSensorList->searchSensors();
    }

    sensorCfg->pHalSensor->sendCommand(sensorCfg->sensorIndex,
        NSCam::SENSOR_CMD_GET_TEMPERATURE_VALUE, (MUINTPTR)&temperature, 0, 0);

    MUINT32 const sensorNum = pHalSensorList->queryNumberOfSensors();
    for (MUINT32 i = 0; i < sensorNum; i++) {
        if (sensorCfg->sensorIndex & pHalSensorList->querySensorDevIdx(i)) {
            sensor_idx = i;
            break;
        }
    }
    LOG_MSG("Pass of opening file\n");
    file_w("[Version]\n");
    file_w("Sentest Version  \t= 2.0\n\n");
    file_w("[Sensor]\n");
    file_w("PartName         \t= %s\n",
            pHalSensorList->queryDriverName(sensor_idx));
    file_w("FrameRate        \t= %u\n", sensorCfg->fps / 10);
    file_w("Temperature      \t= %u\n", temperature);
    file_w("\n[Capture]\n");
    file_w("CameraMode       \t= %u\n", sensorCfg->scenario);
    file_w("FolderDump       \t= %s\n", img_dumppath);
    file_w("\n[Image]\n");
    file_w("Img_Width        \t= %u\n", sensorCfg->img_w);
    file_w("Img_Height       \t= %u\n", sensorCfg->img_h);
    file_w("Img_BitDepth     \t= %u\n", sensorCfg->bit_depth);
    file_w("Img_RawFormat    \t= %u\n", sensorCfg->bayer_order);
    file_close(filename, cam_info);
    return ret;
}


static void convert_to_unpacked(MUINT16 *pOutBuf,
    MUINT8 *pInBuf, const MUINT32 bit_depth, const MUINT32 width,
    const MUINT32 height, const MUINT32 buf_width) {

        if (pOutBuf == NULL) {
            LOG_ERR("pOutBuf is NULL\n");
            return;
        }

    for (MUINT32 y= 0; y < height; y++) {
        MUINT32 run_value = 0;
        MUINT32 curr_bit_len = 0;
        MUINT32 pixel_gen = 0;
        for (int x = 0; x < buf_width; x++) {
            if (pixel_gen >= width) {
                break;
            }
            MUINT16 curr_byte = (MUINT16)pInBuf[y*buf_width + x];
            run_value += curr_byte << curr_bit_len;
            curr_bit_len += 8;
            while (curr_bit_len >= bit_depth) {
                pOutBuf[y*width + pixel_gen] =
                    run_value & ((1 << bit_depth) - 1);

                run_value = (run_value >> bit_depth);
                curr_bit_len -= bit_depth;
                ++pixel_gen;
            }
        }
    }
}

MBOOL cal_max_continous_frame(void) {
#define WRITE_FILE_RATE 500000000   // 500 Mbps
#define MAX_BUFFER_SIZE 2000000000  // 2 GB
#define BYTE_2_BIT 8
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    MUINT32 ret = MFALSE;
    MUINT64 stride = 0;
    MUINT64 img_size_in_bits;
    MUINT32 ring_buffer_depth;
    MDOUBLE write_file_rate_in_ms;
    MDOUBLE frame_duration;
    MDOUBLE time_for_run_out_buffer;
    MUINT32 max_continous_frame;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is null\n");
        return MTRUE;
    }

    stride = sensorCfg->img_w * 2;
    img_size_in_bits = stride * ((MUINT64)sensorCfg->img_h * BYTE_2_BIT);

    if (img_size_in_bits == 0) {
        LOG_ERR("img_size_in_bits is 0, (zero divition preventation)\n");
        return MTRUE;
    }

    if (sensorCfg->fps == 0) {
        LOG_ERR("fps is 0, (zero divition preventation)\n");
        return MTRUE;
    }

    if (sensorCfg->exposure_num == 0) {
        LOG_ERR("exposure_num is 0, (zero divition preventation)\n");
        return MTRUE;
    }

    ring_buffer_depth = floor(MAX_BUFFER_SIZE / img_size_in_bits);
    write_file_rate_in_ms = (MDOUBLE)floor((1000 * img_size_in_bits) /
                                WRITE_FILE_RATE);
    frame_duration = 1000.0 / (sensorCfg->fps / 10);

    if ((frame_duration - write_file_rate_in_ms) == 0) {
        LOG_ERR("frame_duration - write_file_rate is 0\n");
        return MTRUE;
    }

    time_for_run_out_buffer =
        (ring_buffer_depth * frame_duration * write_file_rate_in_ms) /
        (write_file_rate_in_ms - frame_duration);

    max_continous_frame = (MUINT32)floor(time_for_run_out_buffer /
                            (frame_duration * sensorCfg->exposure_num));

    sensorCfg->max_continous_frame = (max_continous_frame > 0) ?
                                            max_continous_frame : UINT_MAX;

#if DRL_DEBUG_EN
    LOG_MSG(
        "img_size = %llu, buffer_depth = %u, write_file_rate %f, frame_dur %f\n"
        , img_size_in_bits
        , ring_buffer_depth
        , write_file_rate_in_ms
        , frame_duration);

    LOG_MSG(
        "time_for_run_out_buffer %f, max_continous_frame %u\n"
        , time_for_run_out_buffer
        , sensorCfg->max_continous_frame);

#endif
    return ret;
}

MBOOL query_sensor_info(MUINT32 sensor_dev,
    MUINT32 scenario) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    NSCam::IHalSensorList* const pHalSensorList = NSCam::IHalSensorList::get();
    char const* const szCallerName = SENSOR_CALLER_NAME;

    if (pHalSensorList == NULL) {
        LOG_ERR("pHalSensorList is null\n");
        return MTRUE;
    }

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is null\n");
        return MTRUE;
    }

    pHalSensorList->searchSensors();
    MUINT32 const sensorNum = pHalSensorList->queryNumberOfSensors();
    for (MUINT32 i = 0; i < sensorNum; i++) {
        MUINT32 sensorIndexDual = pHalSensorList->querySensorDevIdx(i);
        MUINT32 sensorIndex = i;

        if (!(sensor_dev & sensorIndexDual))
            continue;

        sensorCfg->sensorIndex = sensorIndexDual;
        sensorCfg->scenario = scenario;
        sensorCfg->pHalSensor =
            pHalSensorList->createSensor(szCallerName, sensorIndex);

        if (sensorCfg->pHalSensor == NULL) {
            LOG_ERR("pHalSensor is null\n");
            return MTRUE;
        }

        /* To prevent sendCommand failed */
        sensorCfg->pHalSensor->powerOn(szCallerName, 1,
            reinterpret_cast<MUINT *>(&sensorIndex));

        if (get_sensor_seninf_fd(sensor_dev)) {
            LOG_ERR("get_sensor_seninf_fd fail\n");
            return MTRUE;
        }

        if (get_vcinfo_by_scenario(sensorCfg->scenario)) {
            LOG_ERR("get_vcinfo fail at scenario %u\n", sensorCfg->scenario);
            return MTRUE;
        }

        if (get_img_resolution_by_scenario(sensorCfg->scenario)) {
            LOG_ERR("get_vcinfo fail\n");
            return MTRUE;
        }

        if (get_tline_info_by_scenario(sensorCfg->scenario)) {
            LOG_ERR("get_shutter_info fail\n");
            return MTRUE;
        }

        if (get_shutter_info_by_scenario(sensorCfg->scenario)) {
            LOG_ERR("get_shutter_info fail\n");
            return MTRUE;
        }

        if (get_gain_info_by_scenario(sensorCfg->scenario)) {
            LOG_ERR("get_shutter_info fail\n");
            return MTRUE;
        }

        if (get_static_info_by_scenario(sensorCfg->scenario, pHalSensorList)) {
            LOG_ERR("get_shutter_info fail\n");
            return MTRUE;
        }

        if (cal_max_continous_frame()) {
            LOG_ERR("cal_max_continous_frame fail\n");
            return MTRUE;
        }

        if (snprintf(sensorCfg->sensor_name,
                 sizeof(sensorCfg->sensor_name),
                 "%s",
                 pHalSensorList->queryDriverName(i)) < 0) {
            LOG_ERR("snprintf compose sensorCfg->sensor_name failed\n");
        }

#if DRL_DEBUG_EN
        LOG_MSG("name:%s \n", sensorCfg->sensor_name);
        LOG_MSG("max_exp_line_NE    = %d\n", sensorCfg->max_exp_line_NE);
        LOG_MSG("max_exp_line_ME    = %d\n", sensorCfg->max_exp_line_ME);
        LOG_MSG("max_exp_line_SE    = %d\n", sensorCfg->max_exp_line_SE);
        LOG_MSG("max_exp_NE_in_us    = %f\n", sensorCfg->max_exp_NE_in_us);
        LOG_MSG("max_exp_ME_in_us    = %f\n", sensorCfg->max_exp_ME_in_us);
        LOG_MSG("max_exp_SE_in_us    = %f\n", sensorCfg->max_exp_SE_in_us);
        LOG_MSG("min_exp_line       = %d\n", sensorCfg->min_exp_line);
        LOG_MSG("min_exp_step       = %d\n", sensorCfg->min_exp_step);
        LOG_MSG("fine_integ_line    = %f\n",
                (MDOUBLE)sensorCfg->fine_integ_line / 1000.0);

        LOG_MSG("max_gain           = %d\n", sensorCfg->max_gain);
        LOG_MSG("min_gain           = %d\n", sensorCfg->min_gain);
        LOG_MSG("dcg_max_gain       = %d\n", sensorCfg->dcg_max_gain);
        LOG_MSG("dcg_min_gain       = %d\n", sensorCfg->dcg_min_gain);
        LOG_MSG("dcg_merge_mode     = %d\n", sensorCfg->dcg_merge_mode);
        LOG_MSG("dcg_gain_mode      = %d\n", sensorCfg->dcg_gain_mode);
        LOG_MSG("line_timeNs        = %d\n", sensorCfg->line_timeNs);
        LOG_MSG("is_4cell           = %d\n", sensorCfg->is_4cell);
        LOG_MSG("is_dcg             = %d\n", sensorCfg->is_dcg);
        LOG_MSG("is_lbmf            = %d\n", sensorCfg->is_lbmf);
        LOG_MSG("hdr_type           = %d\n", sensorCfg->hdr_type);
        LOG_MSG("sensorIndex        = %d\n", sensorCfg->sensorIndex);
        LOG_MSG("scenario           = %d\n", sensorCfg->scenario);
        LOG_MSG("hdr_support        = %d\n", sensorCfg->hdr_support);
        LOG_MSG("exposure_num       = %d\n", sensorCfg->exposure_num);
        LOG_MSG("pHalSensor addr    = 0x%p\n", sensorCfg->pHalSensor);
        LOG_MSG("img_w              = %d\n", sensorCfg->img_w);
        LOG_MSG("img_h              = %d\n", sensorCfg->img_h);
        LOG_MSG("fps                = %d\n", sensorCfg->fps);
        LOG_MSG("dcg_gain_ratio     = %d\n", sensorCfg->dcg_gain_ratio);
        LOG_MSG("bit_depth          = %d\n", sensorCfg->bit_depth);
        LOG_MSG("bayer_order        = %d\n", sensorCfg->bayer_order);
        LOG_MSG("bin_sum_ratio      = %f\n", sensorCfg->bin_sum_ratio);
        LOG_MSG("sensor_mode_num    = %u\n", sensorCfg->sensor_mode_num);
        LOG_MSG("ae_exp_cnt    = %u\n", sensorCfg->ae_exp_cnt);

        for (MUINT32 j = 0; j < sensorCfg->vc_info.size(); j++) {
            LOG_MSG(
               "vc[%u], vc_feature %u\t, vc %u\t DT %u\t,"
               "W*H %u*%u\t vc_output_fmt %u,\t pad %u \n",
                j,
                sensorCfg->vc_info.at(j).VC_FEATURE,
                sensorCfg->vc_info.at(j).VC_ID,
                sensorCfg->vc_info.at(j).VC_DataType,
                sensorCfg->vc_info.at(j).VC_SIZEH_PIXEL,
                sensorCfg->vc_info.at(j).VC_SIZEV,
                sensorCfg->vc_info.at(j).VC_OUTPUT_FORMAT,
                sensorCfg->vc_info.at(j).pad);
        }
#endif
        return ret;
    }
    LOG_ERR("sensor not found with given sensor_dev %d\n", sensor_dev);
    return MTRUE;
}

MVOID check_shutter_setting(MUINT32 exp_input,
    MUINT32 exp_type, MUINT32 exp_min_line,
    MUINT32 exp_step_size, MUINT32 line_time,
    MUINT32& exp_line_output, MUINT32& exp_us_output) {
    MUINT32 multiple = 0;
    MUINT32 fix_exp = 0;
    MUINT32 fix_exp_line = 0;
    if (exp_type == LINE) {
        if (exp_input < exp_min_line)
            exp_input = exp_min_line;
        multiple = round((exp_input - exp_min_line) / exp_step_size);
        fix_exp_line = (multiple * exp_step_size) + exp_min_line;
    } else {
        MUINT32 cal_line = 0;
        cal_line = (MUINT32)(((MUINT64)exp_input * 1000) / line_time);
        if (cal_line < exp_min_line) {
            cal_line = exp_min_line;
        }

        multiple = round((cal_line - exp_min_line) / exp_step_size);
        fix_exp_line = (multiple * exp_step_size) + exp_min_line;
    }
    exp_line_output = fix_exp_line;
    exp_us_output = (MUINT32)ceil(fix_exp_line * (MDOUBLE)line_time / 1000);
}

FILE *file_create(const char* path,
        const char* file_name, const char* mode) {
    FILE *file = NULL;
    char dir[256] = "\0";

    if (file_name == NULL) {
        LOG_ERR(" %s file_name is NULL\n", file_name);
        exit(1);
    }

    if (path == NULL) {
        if (snprintf(dir, sizeof(dir), "%s", file_name) < 0) {
            LOG_ERR("snprintf compose dir fail\n");
        }
    } else {
        if (mkdir(path, S_IRWXU | S_IRWXG | S_IROTH | S_IXOTH) < 0) {
            if (errno != EEXIST) {
                LOG_ERR("[mkdir fail: %s] %s\n", ::strerror(errno), path);
            exit(1);
            }
        }
        if (snprintf(dir, sizeof(dir), "%s/%s", path, file_name) < 0) {
            LOG_ERR("snprintf compose dir fail\n");
        }
    }

    file = fopen(dir, mode);
    if (file != NULL) {
        LOG_MSG("%s file open !\n", file_name);
    } else if (0 == strncmp("r+", mode, strlen(mode))) {
        if (path == NULL) {
            LOG_ERR("%s file open fail! please check if the file exist\n"
            , file_name);
        } else {
            LOG_ERR(" %s/%s file open fail! please check if the file exist\n"
            , path, file_name);
        }
        exit(1);
    } else {
        LOG_ERR(" %s file open fail!\n", file_name);
        exit(1);
    }
    return file;
}

void file_close(const char* file_name, FILE *file) {
    if (file != NULL) {
        if (fclose(file) == NULL) {
            printf("%s file close !\n", file_name);
        } else {
            LOG_ERR("%s file close fail!\n", file_name);
        }
    }
}

MBOOL sal_sensor_dev_mapping(const MUINT32 senDev, sal_config& salCfg) {
    MBOOL ret = MFALSE;
    switch (senDev) {
    case DUAL_CAMERA_MAIN_SENSOR:
        salCfg.pipeId = PIPE_SENSOR1;
        salCfg.pipe_sensorid = MAIN_CAM;
        break;
    case DUAL_CAMERA_SUB_SENSOR:
        salCfg.pipeId = PIPE_SENSOR2;
        salCfg.pipe_sensorid = SUB_CAM;
        break;
    case DUAL_CAMERA_MAIN_2_SENSOR:
        salCfg.pipeId = PIPE_SENSOR3;
        salCfg.pipe_sensorid = MAIN2_CAM;
        break;
    case DUAL_CAMERA_SUB_2_SENSOR:
        salCfg.pipeId = PIPE_SENSOR4;
        salCfg.pipe_sensorid = SUB2_CAM;
        break;
    case DUAL_CAMERA_MAIN_3_SENSOR:
        salCfg.pipeId = PIPE_SENSOR5;
        salCfg.pipe_sensorid = MAIN3_CAM;
        break;
    case DUAL_CAMERA_MAIN_4_SENSOR:
        salCfg.pipeId = PIPE_SENSOR7;
        salCfg.pipe_sensorid = MAIN4_CAM;
        break;
    default:
        LOG_ERR("senDev(%d) is invalid\n", senDev);
        ret |= MTRUE;
        break;
    }
    return ret;
}

MBOOL check_bayer_order_correction(mean_list_struct const *mean_list) {
    MUINT32 ret = MFALSE;
    MUINT32 total_frame = mean_list->mean_table.size();
    pixel last_frame_mean;
    MDOUBLE const brightness_margin = 1.1;
    MDOUBLE const brightness_standard =
                (brightness_margin * DEFAULT_OB_PEDESTAL);

    if (total_frame == 0) {
        LOG_MSG("Not enough frames---skip the region\n");
        return MFALSE;
    }

    last_frame_mean = mean_list->mean_table.back().pixel;

    if (last_frame_mean.R  < brightness_standard ||
        last_frame_mean.GR < brightness_standard ||
        last_frame_mean.GB < brightness_standard ||
        last_frame_mean.B  < brightness_standard) {
            LOG_WRN("mean is too low than criteria (%f) to judge bayer order\n",
                brightness_standard);
            LOG_WRN("with R %.3f, GR %.3f, GB %.3f, B %.3f\n",
                last_frame_mean.R,
                last_frame_mean.GR,
                last_frame_mean.GB,
                last_frame_mean.B);
            return MFALSE;
    }

    if (last_frame_mean.R > last_frame_mean.GR ||
        last_frame_mean.R > last_frame_mean.GB ||
        last_frame_mean.R > last_frame_mean.B) {
        LOG_ERR("R value mean check failed\n");
        ret |= MTRUE;
    }

    if (last_frame_mean.B > last_frame_mean.GR ||
        last_frame_mean.B > last_frame_mean.GB ||
        last_frame_mean.B < last_frame_mean.R) {
        LOG_ERR("B value mean check failed\n");
        ret |= MTRUE;
    }

    if (last_frame_mean.GR < last_frame_mean.B ||
        last_frame_mean.GR < last_frame_mean.R) {
        LOG_ERR("GR value mean check failed\n");
        ret |= MTRUE;
    }

    if (last_frame_mean.GB < last_frame_mean.B ||
        last_frame_mean.GB < last_frame_mean.R) {
        LOG_ERR("GB value mean check failed\n");
        ret |= MTRUE;
    }

    if (ret) {
        LOG_ERR("----dump last frame mean----\n");
        LOG_ERR("R\t\t GR\t\t GB\t\t B\n");
        LOG_ERR("%.3f\t\t %.3f\t\t %.3f\t\t %.3f\n",
            last_frame_mean.R,
            last_frame_mean.GR,
            last_frame_mean.GB,
            last_frame_mean.B);
    }

    return ret;
}

MBOOL check_piexl_increase(mean_list_struct const *mean_list,
    MUINT32 const exp_tpye) {
    MUINT32 ret = MFALSE, max_value = 0;
    drl_sensorCfg *sensorCfg = drl_sensorCfg::getInstance();
    MUINT32 total_frame = mean_list->mean_table.size();
    pixel current_mean;
    pixel prev_mean;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        return MTRUE;
    }

    LOG_MSG("valid frame NE(%u), ME(%u), SE(%u)\n",
            sensorCfg->max_valid_ne_frame,
            sensorCfg->max_valid_me_frame,
            sensorCfg->max_valid_se_frame);

    switch (exp_tpye) {
        case NE:
            total_frame = sensorCfg->max_valid_ne_frame;
            break;
        case ME:
            total_frame = (sensorCfg->max_valid_me_frame) ?
                            sensorCfg->max_valid_me_frame - 2 : 0;
            break;
        case SE:
            total_frame = (sensorCfg->max_valid_se_frame) ?
                            sensorCfg->max_valid_se_frame - 2 : 0;
            break;
        default:
            LOG_ERR("exp_tpye is invalid\n");
            return MTRUE;
    }

    if (total_frame > mean_list->mean_table.size())
        total_frame = mean_list->mean_table.size();

    LOG_MSG("start, exp_tpye %d total_frame: %d\n", exp_tpye, total_frame);
    if (total_frame < MIN_COMPARE_FRAME_SIZE) {
        LOG_MSG("Not enough frames---skip the region\n");
        return MFALSE;
    }

    for (MUINT32 i= 0; i < total_frame; i++) {
        /* get max value and current_mean arr*/

        if (mean_list->mean_table.at(i).pixel.R > max_value)
            max_value = mean_list->mean_table.at(i).pixel.R;

        if (mean_list->mean_table.at(i).pixel.GR > max_value)
            max_value = mean_list->mean_table.at(i).pixel.GR;

        if (mean_list->mean_table.at(i).pixel.GB > max_value)
            max_value = mean_list->mean_table.at(i).pixel.GB;

        if (mean_list->mean_table.at(i).pixel.B > max_value)
            max_value = mean_list->mean_table.at(i).pixel.B;

        current_mean.R =  mean_list->mean_table.at(i).pixel.R;
        current_mean.GR = mean_list->mean_table.at(i).pixel.GR;
        current_mean.GB = mean_list->mean_table.at(i).pixel.GB;
        current_mean.B =  mean_list->mean_table.at(i).pixel.B;


        /* white level judgmet*/  // need fix white level bug
        ret = is_close(max_value , WHITE_LEVEL, 0.01);
        if (ret == MTRUE) {
            LOG_ERR("white part break\n");
            break;
        }

        ret = is_close(current_mean.R , BLACK_LEVEL, 0.001);
        if (ret == MTRUE) {
            LOG_ERR("R channel black part break\n");
            break;
        }

        ret = is_close(current_mean.GR , BLACK_LEVEL, 0.001);
        if (ret == MTRUE) {
            LOG_ERR("GR channel black part break\n");
            break;
        }

        ret = is_close(current_mean.GB , BLACK_LEVEL, 0.001);
        if (ret == MTRUE) {
            LOG_ERR("GB channel black part break\n");
            break;
        }

        ret = is_close(current_mean.B , BLACK_LEVEL, 0.001);
        if (ret == MTRUE) {
            LOG_ERR("B channel black part break\n");
            break;
        }

#if DRL_DEBUG_EN
        /*print use*/
        LOG_MSG("max_value:%u\n", max_value);

        LOG_MSG("current R mean:%.2f\t Prev mean:%.2f\n",
                 current_mean.R, prev_mean.R);
        LOG_MSG("current GR mean:%.2f\t Prev mean:%.2f\n",
                 current_mean.GR, prev_mean.GR);
        LOG_MSG("current GB mean:%.2f\t Prev mean:%.2f\n",
                 current_mean.GB, prev_mean.GB);
        LOG_MSG("current B mean:%.2f\t Prev mean:%.2f\n",
                 current_mean.B, prev_mean.B);

        LOG_MSG("\n");
#endif

        if (i >= 1) {  /*start compare prev mean at 2nd frame*/
            if (current_mean.R < prev_mean.R * INCREASING_THR) {
                LOG_ERR("channel R check pixel increase fail, ");

                LOG_ERR(
                    "frame = %d, mean = %.2f prev_mean = %.2f\n"
                    , i
                    , current_mean.R
                    , prev_mean.R);
                return MTRUE;
            }
            if (current_mean.GR < prev_mean.GR * INCREASING_THR) {
                LOG_ERR("channel GR check pixel increase fail, ");

                LOG_ERR(
                    "frame = %d, mean = %.2f prev_mean = %.2f\n"
                    , i
                    , current_mean.GR
                    , prev_mean.GR);
                return MTRUE;
            }
            if (current_mean.GB < prev_mean.GB * INCREASING_THR) {
                LOG_ERR("channel GB check pixel increase fail, ");

                LOG_ERR(
                    "frame = %d, mean = %.2f prev_mean = %.2f\n"
                    , i
                    , current_mean.GB
                    , prev_mean.GB);
                return MTRUE;
            }
            if (current_mean.B < prev_mean.B * INCREASING_THR) {
                LOG_ERR("channel B check pixel increase fail, ");

                LOG_ERR(
                    "frame = %d, mean = %.2f prev_mean = %.2f\n"
                    , i
                    , current_mean.B
                    , prev_mean.B);
                return MTRUE;
            }
        }
        prev_mean.R =  mean_list->mean_table.at(i).pixel.R;
        prev_mean.GR = mean_list->mean_table.at(i).pixel.GR;
        prev_mean.GB = mean_list->mean_table.at(i).pixel.GB;
        prev_mean.B =  mean_list->mean_table.at(i).pixel.B;
    }
    return MFALSE;
}

MBOOL check_drl_linearity(mean_list_struct *mean_list,
                    MUINT32 exp_tpye, MUINT32 const drl_test_case) {
    drl_sensorCfg *sensorCfg = drl_sensorCfg::getInstance();
    MUINT32 total_frame = 0;
    std::vector<MDOUBLE> R(0);
    std::vector<MDOUBLE> GR(0);
    std::vector<MDOUBLE> GB(0);
    std::vector<MDOUBLE> B(0);
    std::vector<MDOUBLE> x(0);
    MUINT32 ret = MFALSE;
    MDOUBLE coef_1 = 0.0;
    MDOUBLE coef_2 = 0.0;
    MINT32 cfg_offset = 0;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        ret = MTRUE;
        return ret;
    }

    if (mean_list == NULL) {
        LOG_ERR("mean_list is NULL !\n");
        ret = MTRUE;
        return ret;
    }

    LOG_MSG("valid frame NE(%u), ME(%u), SE(%u)\n",
            sensorCfg->max_valid_ne_frame,
            sensorCfg->max_valid_me_frame,
            sensorCfg->max_valid_se_frame);

    switch (exp_tpye) {
        case NE:
            total_frame = sensorCfg->max_valid_ne_frame;
            break;
        case ME:
            total_frame = (sensorCfg->max_valid_me_frame) ?
                            sensorCfg->max_valid_me_frame - 2 : 0;
            break;
        case SE:
            total_frame = (sensorCfg->max_valid_se_frame) ?
                            sensorCfg->max_valid_se_frame - 2 : 0;
            break;
        default:
            LOG_ERR("exp_tpye is invalid\n");
            return MTRUE;
    }

    if (total_frame > mean_list->mean_table.size())
        total_frame = mean_list->mean_table.size();


    LOG_MSG("start  total_frame %d\n", total_frame);
    if (total_frame < MIN_COMPARE_FRAME_SIZE) {
        LOG_MSG("Not enough frames---skip the region\n");
        return MFALSE;
    }

    // calculate offest due to frame skip when dumping
    cfg_offset = sensorCfg->setting_list.size() - mean_list->mean_table.size();

    // setting_list has no reason > than mean_table
    if (cfg_offset < 0) {
        LOG_ERR("cfg_offset (%d) shuold >= 0\n", cfg_offset);
        return MTRUE;
    }

    for (MUINT32 i = 0; i < total_frame; i++) {
        R.push_back(
                mean_list->mean_table.at(i).pixel.R- DEFAULT_OB_PEDESTAL);
        GR.push_back(
                mean_list->mean_table.at(i).pixel.GR - DEFAULT_OB_PEDESTAL);
        GB.push_back(
                mean_list->mean_table.at(i).pixel.GB - DEFAULT_OB_PEDESTAL);
        B.push_back(
                mean_list->mean_table.at(i).pixel.B - DEFAULT_OB_PEDESTAL);

        switch (drl_test_case) {
            case IQ_SE_LINEARITY_REGION_TEST:
            case TEST_006:
            case TEST_010: {
                MDOUBLE exp_line  = 0;
                switch ((EXP_NUM_ORDER)exp_tpye) {
                    case SE:
                        exp_line =
                        sensorCfg->setting_list.at(i + cfg_offset).exp_line_SE;
                        break;
                    case ME:
                        exp_line =
                        sensorCfg->setting_list.at(i + cfg_offset).exp_line_ME;
                        break;
                    default:
                        exp_line =
                        sensorCfg->setting_list.at(i + cfg_offset).exp_line_NE;
                        break;
                }
                if (sensorCfg->fine_integ_line != 0)
                    exp_line /= FINE_INTEG_BASE;

                x.push_back(exp_line);
                break;
            }
            case IQ_GAIN_TABLE_BY_SCENARIO:
            case TEST_005: {
                switch ((EXP_NUM_ORDER)exp_tpye) {
                    case SE:
                        x.push_back(
                        sensorCfg->setting_list.at(i + cfg_offset).a_gain_SE);
                        break;
                    case ME:
                        x.push_back(
                        sensorCfg->setting_list.at(i + cfg_offset).a_gain_ME);
                        break;
                    default:
                        x.push_back(
                        sensorCfg->setting_list.at(i + cfg_offset).a_gain_NE);
                        break;
                }
                break;
            }
            default: {
                LOG_ERR("invaild test_id(%d)\n", drl_test_case);
                break;
            }
        }
    }

    linear_regression(x, R, &coef_1, &coef_2);
    mean_list->coef_1.R = coef_1;
    mean_list->coef_2.R = coef_2;
    if (cal_correlation("R", x, R, coef_1, coef_2, mean_list->r2.R)) {
        LOG_ERR("R channel residuals is out of Threshold\n");
        ret |= MTRUE;
        mean_list->linear_result.R |= MTRUE;
    }

    if (check_regression_coef(x, R, coef_2)) {
        LOG_ERR("R channel intercept(%.8f) is out of Threshold(%f)\n",
                coef_2, INTERCEPT_PASS);
        ret |= MTRUE;
        mean_list->linear_result.R |= MTRUE;
    }

    linear_regression(x, GR, &coef_1, &coef_2);
    mean_list->coef_1.GR = coef_1;
    mean_list->coef_2.GR = coef_2;
    if (cal_correlation("GR", x, GR, coef_1, coef_2, mean_list->r2.GR)) {
        LOG_ERR("GR channel residuals is out of Threshold\n");
        ret |= MTRUE;
        mean_list->linear_result.GR |= MTRUE;
    }

    if (check_regression_coef(x, GR, coef_2)) {
        LOG_ERR("GR channel intercept(%.8f) is out of Threshold(%f)\n",
                coef_2, INTERCEPT_PASS);
        ret |= MTRUE;
        mean_list->linear_result.GR |= MTRUE;
    }

    linear_regression(x, GB, &coef_1, &coef_2);
    mean_list->coef_1.GB = coef_1;
    mean_list->coef_2.GB = coef_2;
    if (cal_correlation("GB", x, GB, coef_1, coef_2, mean_list->r2.GB)) {
        LOG_ERR("GB channel residuals is out of Threshold\n");
        ret |= MTRUE;
        mean_list->linear_result.GB |= MTRUE;
    }
    if (check_regression_coef(x, GB, coef_2)) {
        LOG_ERR("GB channel intercept(%.8f) is out of Threshold(%f)\n",
                coef_2, INTERCEPT_PASS);
        ret |= MTRUE;
        mean_list->linear_result.GB |= MTRUE;
    }

    linear_regression(x, B, &coef_1, &coef_2);
    mean_list->coef_1.B = coef_1;
    mean_list->coef_2.B = coef_2;
    if (cal_correlation("B", x, B, coef_1, coef_2, mean_list->r2.B)) {
        LOG_ERR("B channel residuals is out of Threshold\n");
        ret |= MTRUE;
        mean_list->linear_result.B |= MTRUE;
    }

    if (check_regression_coef(x, B, coef_2)) {
        LOG_ERR("B channel intercept(%.8f) is out of Threshold(%f)\n",
                coef_2, INTERCEPT_PASS);
        ret |= MTRUE;
        mean_list->linear_result.B |= MTRUE;
    }

    return ret;
}

static void linear_regression(std::vector<MDOUBLE>& x_data,
    std::vector<MDOUBLE>& y_data, MDOUBLE *a, MDOUBLE *b) {
    MDOUBLE sum_x = 0.0;
    MDOUBLE sum_y = 0.0;
    MDOUBLE sum_x2 = 0.0;
    MDOUBLE sum_xy = 0.0;
    MUINT32 const n = y_data.size();

    // linearity regiression
    for (MUINT32 i = 0; i < n; i++) {
        MDOUBLE const x = x_data.at(i);
        MDOUBLE const y = y_data.at(i);
        sum_x += x;
        sum_y += y;
        sum_x2 += pow(x, 2);
        sum_xy += x * y;
    }
    *a = (n * sum_xy - sum_x * sum_y) / (n * sum_x2 - sum_x * sum_x);
    *b = (sum_y - (*a * sum_x)) / n;
    LOG_MSG("a = %f b = %f\n", *a, *b);
}

static MBOOL cal_correlation(const char* channel_name,
    std::vector<MDOUBLE>& index_data,
    std::vector<MDOUBLE>& mean_data,
    const MDOUBLE coef_1,
    const MDOUBLE coef_2, MDOUBLE& r2) {
    MBOOL ret = MFALSE;
    MDOUBLE sum_x = 0.0;
    MDOUBLE sum_y = 0.0;
    MDOUBLE sum_x2 = 0.0;
    MDOUBLE sum_y2 = 0.0;
    MDOUBLE sum_xy = 0.0;
    MUINT32 const n = mean_data.size();
    MDOUBLE r = 0.0;

    if (n == 1) {
        LOG_MSG(
          "only one frame in this region skip the region\n");
        return MTRUE;
    }

    for (MUINT32 i = 0; i < n; i++) {
        const MDOUBLE x = mean_data.at(i);
        const MDOUBLE y = (coef_1* index_data.at(i) + coef_2);
        sum_x += x;
        sum_y += y;
        sum_x2 += pow(x, 2);
        sum_y2 += pow(y, 2);
        sum_xy += x * y;
    }
    r = ((n * sum_xy) - (sum_x * sum_y)) /
            sqrt(((n * sum_x2) - pow(sum_x, 2)) *
                ((n * sum_y2) - pow(sum_y, 2)));
    r2 = pow(r, 2);

    if (r2 > CORRELATION_PASS) {
        LOG_MSG("%s Pass with  r2 = %.8f\n",
            channel_name, r2);
    } else {
        LOG_ERR(
            "%s Fail with  r2 = %.8f, Threshold(%.3f)\n"
            , channel_name
            , r2
            , CORRELATION_PASS);
        ret |= MTRUE;
    }
    return ret;
}

static MBOOL check_regression_coef(std::vector<MDOUBLE>& x_data,
                    std::vector<MDOUBLE>& y_data, const MDOUBLE coef_2) {
    MDOUBLE based_mean = y_data.at(0);

    if (based_mean == 0) {
        LOG_MSG("frame 0 mean should not be zero\n");
        return MTRUE;
    }
    LOG_MSG("23161  coef_2 %f, based_mean %f\n", abs(coef_2),  based_mean);
    LOG_MSG("23161   threshold %f\n", abs(coef_2) / based_mean);

    if ((abs(coef_2) / based_mean) > INTERCEPT_PASS)
        return MTRUE;
    return MFALSE;
}

static MUINT32 is_close(MINT32 mean_value,
    MINT32 level_value, MDOUBLE _rtol) {
    MDOUBLE _atol = 0.00000001;
    MDOUBLE left_equation = abs(mean_value - level_value);
    MDOUBLE right_equation = _atol + (_rtol* abs(level_value));
    return (left_equation < right_equation);
}

MBOOL dump_CSV(FILE *file, MUINT32 scenario,
    MUINT32 drl_Test_Item, mean_list_struct& mean_list,
    MUINT32 exp_type, const char* portName, MUINT32 test_type) {
    char tiltePreFix[256] = "\0";
    char tilteName[256] = "\0";
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    MINT32 cfg_offset = 0;
    MBOOL ret = MFALSE;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MTRUE;
    }

    if (file == NULL) {
        LOG_ERR("file is NULL\n");
        return MTRUE;
    }

    if (portName == NULL) {
        LOG_ERR("portName is NULL\n");
        return MTRUE;
    }

    // calculate offest due to frame skip when dumping
    cfg_offset = sensorCfg->setting_list.size() - mean_list.mean_table.size();

    // setting_list has no reason > than mean_table
    if (cfg_offset < 0) {
        LOG_ERR("cfg_offset (%d) shuold >= 0\n", cfg_offset);
        return MTRUE;
    }

    switch (drl_Test_Item) {
        case TEST_006:
        case MANUAL_EXP_LINEARITY:
        case IQ_SE_LINEARITY_REGION_TEST:
            if (snprintf(tiltePreFix, sizeof(tiltePreFix),
                "Exp_linearity") < 0) {
                LOG_ERR("snprintf compose tiltePreFix Fail\n");
                return MTRUE;
            }
            break;
        case TEST_005:
        case MANUAL_GAIN_LINEARITY:
        case IQ_GAIN_TABLE_BY_SCENARIO:
            if (snprintf(tiltePreFix, sizeof(tiltePreFix),
                "Gain_linearity") < 0) {
                LOG_ERR("snprintf compose tiltePreFix Fail\n");
                return MTRUE;
            }
            break;
        case TEST_010:
            if (snprintf(tiltePreFix, sizeof(tiltePreFix),
                "Long_Exp_linearity") < 0) {
                LOG_ERR("snprintf compose tiltePreFix Fail\n");
                return MTRUE;
            }
            break;
        case TEST_009:
            if (snprintf(tiltePreFix, sizeof(tiltePreFix),
                "PERFRAME_CONTROL_TEST") < 0) {
                LOG_ERR("snprintf compose tiltePreFix Fail\n");
                return MTRUE;
            }
            break;
        default:
            if (snprintf(tiltePreFix, sizeof(tiltePreFix), "XXX") < 0) {
                LOG_ERR("snprintf compose tiltePreFix Fail\n");
                return MTRUE;
            }
            break;
    }
    if (snprintf(tilteName, sizeof(tilteName),
        "%s_%s", portName, tiltePreFix) < 0) {
        LOG_ERR("snprintf compose tilteName Fail\n");
    }

    if (fprintf(file, "%s, Scenario: %d\n", tilteName, scenario) < 0) {
        LOG_ERR("fprintf write file fail\n");
    }

    if (test_type == IQ) {
        if (fprintf(file,
            "No,Gain,Exp_Time,Exp_Line,R,GR,GB,B,R_pre,GR_pre,GB_pre,B_pre,,")
             < 0) {
            LOG_ERR("fprintf write file fail\n");
        }

        if (fprintf(file,
            "R_diff,GR_diff,GB_diff,B_diff,err_flag,") < 0) {
            LOG_ERR("fprintf write file fail\n");
        }

        if (fprintf(file,
            "R_error(%%),GR_error(%%),GB_error(%%),B_error(%%)\n") < 0) {
            LOG_ERR("fprintf write file fail\n");
        }

    } else {
        if (fprintf(file, "No,Gain,Exp_Time,Exp_Line,R,GR,GB,B\n") < 0) {
            LOG_ERR("fprintf write file fail\n");
        }
    }

    for (MUINT32 frame_num = 0; frame_num < mean_list.mean_table.size();
        frame_num++) {
        MUINT32 gain = 0;
        MUINT32 exp = 0;
        MDOUBLE exp_line = 0;

        switch ((EXP_NUM_ORDER)exp_type) {
        case NE:
            gain =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).a_gain_NE):0;

            exp =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).exp_NE):0;

            exp_line =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).exp_line_NE):0;
            break;
        case ME:
            gain =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).a_gain_ME):0;

            exp =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).exp_ME):0;

            exp_line =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).exp_line_ME):0;
            break;
        case SE:
            gain =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).a_gain_SE):0;

            exp =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).exp_SE):0;

            exp_line =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).exp_line_SE):0;
            break;
        default:
            LOG_ERR("Invaild portName (%s)\n", portName);
            ret |= MTRUE;
            break;
        }

        if (sensorCfg->fine_integ_line)
            exp_line /= FINE_INTEG_BASE;

        if (test_type == IQ) {
            if (fprintf(
                file
                , "%d,%d,%d,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,,"
                , frame_num
                , gain
                , exp
                , exp_line
                , mean_list.mean_table.at(frame_num).pixel.R -
                    DEFAULT_OB_PEDESTAL
                , mean_list.mean_table.at(frame_num).pixel.GR-
                    DEFAULT_OB_PEDESTAL
                , mean_list.mean_table.at(frame_num).pixel.GB-
                    DEFAULT_OB_PEDESTAL
                , mean_list.mean_table.at(frame_num).pixel.B -
                    DEFAULT_OB_PEDESTAL
                , mean_list.mean_table.at(frame_num).predict.R
                , mean_list.mean_table.at(frame_num).predict.GR
                , mean_list.mean_table.at(frame_num).predict.GB
                , mean_list.mean_table.at(frame_num).predict.B) < 0) {
                LOG_ERR("fprintf write file fail\n");
            }

            if (fprintf(
                file
                , "%.2f,%.2f,%.2f,%.2f,%d,%.2f,%.2f,%.2f,%.2f\n"
                , mean_list.mean_table.at(frame_num).linearity_diff.R
                , mean_list.mean_table.at(frame_num).linearity_diff.GR
                , mean_list.mean_table.at(frame_num).linearity_diff.GB
                , mean_list.mean_table.at(frame_num).linearity_diff.B
                , mean_list.mean_table.at(frame_num).error_check
                , mean_list.mean_table.at(frame_num).error_deviation.R
                , mean_list.mean_table.at(frame_num).error_deviation.GR
                , mean_list.mean_table.at(frame_num).error_deviation.GB
                , mean_list.mean_table.at(frame_num).error_deviation.B) < 0) {
                LOG_ERR("fprintf write file fail\n");
            }

        } else {
            if (fprintf(
                file
                , "%d,%d,%d,%.3f,%.2f,%.2f,%.2f,%.2f\n"
                , frame_num
                , gain
                , exp
                , exp_line
                , mean_list.mean_table.at(frame_num).pixel.R  -
                    DEFAULT_OB_PEDESTAL
                , mean_list.mean_table.at(frame_num).pixel.GR -
                    DEFAULT_OB_PEDESTAL
                , mean_list.mean_table.at(frame_num).pixel.GB -
                    DEFAULT_OB_PEDESTAL
                , mean_list.mean_table.at(frame_num).pixel.B  -
                    DEFAULT_OB_PEDESTAL) < 0) {
                LOG_ERR("fprintf write mean value to file fail\n");
            }
        }
    }

    if (test_type != IQ) {
        if (fprintf(
                    file
                    , ",,,slope,%f,%f,%f,%f\n"
                    , mean_list.coef_1.R
                    , mean_list.coef_1.GR
                    , mean_list.coef_1.GB
                    , mean_list.coef_1.B) < 0) {
                    LOG_ERR("fprintf coef_1 fail\n");
                }

        if (fprintf(
                    file
                    , ",,,intercept,%f,%f,%f,%f\n"
                    , mean_list.coef_2.R
                    , mean_list.coef_2.GR
                    , mean_list.coef_2.GB
                    , mean_list.coef_2.B) < 0) {
                    LOG_ERR("fprintf coef_1 fail\n");
                }
        if (fprintf(
                    file
                    , ",,,y=,%fx+%f,%fx+%f,%fx+%f,%fx+%f\n"
                    , mean_list.coef_1.R
                    , mean_list.coef_2.R
                    , mean_list.coef_1.GR
                    , mean_list.coef_2.GR
                    , mean_list.coef_1.GB
                    , mean_list.coef_2.GB
                    , mean_list.coef_1.B
                    , mean_list.coef_2.B) < 0) {
                    LOG_ERR("fprintf coef_1 fail\n");
                }

        if (fprintf(
                    file
                    , ",,,R^2,%f,%f,%f,%f\n"
                    , mean_list.r2.R
                    , mean_list.r2.GR
                    , mean_list.r2.GB
                    , mean_list.r2.B) < 0) {
                    LOG_ERR("fprintf coef_1 fail\n");
                }

        if (fprintf(
                    file
                    , ",,,Error,%u,%u,%u,%u\n"
                    , mean_list.linear_result.R
                    , mean_list.linear_result.GR
                    , mean_list.linear_result.GB
                    , mean_list.linear_result.B) < 0) {
                    LOG_ERR("fprintf coef_1 fail\n");
                }

        if (fprintf(file, " \n \n") < 0)
            LOG_ERR("fprintf write file fail\n");
    }
    return ret;
}

void initial_dump_folder(void) {
    MBOOL ret = MFALSE;
    struct dirent **file_name_list = NULL;
    MINT16 const file_count = scandir(dirName,
        &file_name_list, NULL, alphasort);

    for (MUINT16 i = 0; i < file_count; i++) {
        char cmd[256] = "\0";
        if (snprintf(cmd, sizeof(cmd), "%s/%s", dirName,
            file_name_list[i]->d_name) < 0) {
            LOG_ERR("snprintf compose cmd failed\n");
        }
        ret |= std::remove(cmd);
    }
    if ((ret == MFALSE)) {
        LOG_MSG("dump img deleted successfully\n");
    } else {
        LOG_MSG("dump img deleted fail\n");
    }
    delete file_name_list;
}

MBOOL se_linear_separator(std::vector<mean_list_struct> const& raw_mean_table,
    drl_test_cfg &test_stamp, MUINT32& acc_point) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    static MUINT32 acc_test_point;
    static MBOOL first_round = MTRUE;
    MUINT64 max_exp_line = 0;
    MUINT32 min_exp_line = 0;
    MUINT32 min_exp_step = 0;
    MUINT32 max_gain = 0;
    MUINT32 min_gain = 0;
    MUINT32 line_timeNs = 0.0;
    MUINT32 cur_fix_value = 0;
    MDOUBLE min_mean = 0.0;
    MDOUBLE max_mean = 0.0;
    MUINT32 cur_exp_line = 0;
    MDOUBLE scale_factor = 0.0;
    MDOUBLE fix_value_ratio = 0.0;
    MUINT32 new_fix_value = 0;
    MUINT32 start_exp_line = 0;
    MUINT32 end_exp_line = 0;
    MDOUBLE pred_start_mean = 0.0;
    MDOUBLE pred_end_mean = 0.0;
    MUINT32 fix_end_exp = 0;
    MUINT32 fix_end_exp_us = 0;
    mean_list_struct mean_list;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MFALSE;
    }

    if (raw_mean_table.size() < 1) {
        LOG_ERR("raw_mean_table size is 0\n");
        return MTRUE;
    }
    mean_list = raw_mean_table.at(0);

    max_exp_line = sensorCfg->max_exp_line_NE;
    min_exp_line = sensorCfg->min_exp_line;
    min_exp_step = sensorCfg->min_exp_step;
    min_gain = sensorCfg->min_gain;
    max_gain = sensorCfg->max_gain;
    line_timeNs = sensorCfg->line_timeNs;
    cur_fix_value = (MUINT32)sensorCfg->setting_list.front().a_gain_NE;

    if (sensorCfg->fine_integ_line) {
        max_exp_line = (max_exp_line * 1000) + sensorCfg->fine_integ_line;
        min_exp_line = (min_exp_line * 1000) + sensorCfg->fine_integ_line;
    }

    LOG_ERR(
    "max_exp_line %llu, min_exp_line %u, min_exp_step %u, line_timeNs %u,\n",
        max_exp_line,
        min_exp_line,
        min_exp_step,
        line_timeNs);

    if (first_round) {
        //  get the mean info from first fame in tiral run test
        min_mean = std::min(mean_list.mean_table.at(0).pixel.R,
                    std::min(mean_list.mean_table.at(0).pixel.GR,
                        std::min(mean_list.mean_table.at(0).pixel.GB,
                            mean_list.mean_table.at(0).pixel.B)));

        max_mean = std::max(mean_list.mean_table.at(0).pixel.R,
                        std::max(mean_list.mean_table.at(0).pixel.GR,
                            std::max(mean_list.mean_table.at(0).pixel.GB,
                                mean_list.mean_table.at(0).pixel.B)));
        cur_exp_line = sensorCfg->setting_list.at(0).exp_line_NE;

        acc_test_point = 0;
        first_round = MFALSE;

    } else {
        //  get the mean info from last fame in previouss region
        min_mean =
        std::min(mean_list.mean_table.at(mean_list.max_frame - 1).pixel.R,
            std::min(mean_list.mean_table.at(mean_list.max_frame - 1).pixel.GR,
                std::min(
                 mean_list.mean_table.at(mean_list.max_frame - 1).pixel.GB,
                 mean_list.mean_table.at(mean_list.max_frame - 1).pixel.B)));

        max_mean =
        std::max(mean_list.mean_table.at(mean_list.max_frame - 1).pixel.R,
            std::max(mean_list.mean_table.at(mean_list.max_frame - 1).pixel.GR,
                std::max(
                 mean_list.mean_table.at(mean_list.max_frame - 1).pixel.GB,
                 mean_list.mean_table.at(mean_list.max_frame - 1).pixel.B)));

        cur_exp_line =
            sensorCfg->setting_list.at(mean_list.max_frame - 1).exp_line_NE;
    }

    min_mean -= DEFAULT_OB_PEDESTAL;
    max_mean -= DEFAULT_OB_PEDESTAL;

    if (min_mean < 0) {
        LOG_ERR("min_mean (%f) is invalid\n", min_mean);
        return MFALSE;
    }

    if (max_mean < 0) {
        LOG_ERR("min_mean (%f) is invalid\n", max_mean);
        return MFALSE;
    }

    fix_value_ratio = (MDOUBLE)MIN_LINEARITY_REGION / min_mean;

    // round up to the multiple of min_exp
    new_fix_value =
        (MUINT32)ceil((MDOUBLE)(fix_value_ratio * cur_fix_value));

    if (new_fix_value <= min_gain)
        new_fix_value = min_gain;

    if (new_fix_value >= max_gain)
        new_fix_value = max_gain;

    scale_factor = (MDOUBLE)new_fix_value / cur_fix_value;

#if DRL_DEBUG_EN
    LOG_MSG(
        "min_mean %.4f, max_mean %.4f, cur_exp_line %d, cur_fix_value %d, \n",
        min_mean,
        max_mean,
        cur_exp_line,
        cur_fix_value);
    LOG_MSG(
        "new_fix_value = %d, scale_factor %.4f ,\n",
        new_fix_value,
        scale_factor);
    LOG_MSG(
        "exp_max_line %llu, line_timeNs %d\n",
        max_exp_line,
        line_timeNs);
#endif

    // check new min_mean can target the MIN_LINEARITY_REGION reange
    // start check the vaild region from min line
    start_exp_line = min_exp_line;

    while (1) {
        if (start_exp_line > max_exp_line) {
            LOG_ERR(
                "Can not find any start point with the fix_value (%d)\n"
                , new_fix_value);
            return MFALSE;
        }
        pred_start_mean = min_mean * scale_factor *
                            (MDOUBLE)start_exp_line / cur_exp_line;

#define SE_MIN_LINEARITY_REGION 50

        if ((pred_start_mean >= SE_MIN_LINEARITY_REGION)
            && (pred_start_mean <= MAX_LINEARITY_REGION)) {
            break;
        }
        start_exp_line += min_exp_step;
    }

    // check new max_mean can target the MAX_LINEARITY_REGION reange
    end_exp_line = start_exp_line;
    while (1) {
        pred_end_mean = max_mean * scale_factor *
                            (MDOUBLE)end_exp_line / cur_exp_line;

        if (pred_end_mean > MAX_LINEARITY_REGION) {
            end_exp_line -= min_exp_step;
            pred_end_mean = max_mean * scale_factor *
                (MDOUBLE)end_exp_line / cur_exp_line;
            break;
        }

        end_exp_line += min_exp_step;
        if (end_exp_line > max_exp_line) {
            end_exp_line = max_exp_line;
            break;
        }
    }


    if (start_exp_line > end_exp_line) {
        LOG_ERR(
            "can not target any region due to end_line(%u) > start_line(%u)\n"
            , end_exp_line, start_exp_line);
        return MFALSE;
    }

    // only allow to use 2 * min_gain as the max fix value
    if (new_fix_value > min_gain * MAX_SE_MAX_GAIN_RATIO) {
        if (sensorCfg->is_dcg)
            get_check_dcg_min_gain(new_fix_value);
        else
            new_fix_value = min_gain * MAX_SE_MAX_GAIN_RATIO;
    }

#if DRL_DEBUG_EN
    LOG_MSG(
        "Target region from exp_line %d - %d, "
        , start_exp_line
        , end_exp_line);

    LOG_MSG(
        "with predicted %.4f - %.4f  new_fix_value = %d\n"
        , pred_start_mean
        , pred_end_mean
        , new_fix_value);
#endif

    if (sensorCfg->fine_integ_line) {
        start_exp_line /= 1000;
        end_exp_line /= 1000;
    }

    acc_test_point += (end_exp_line - start_exp_line) / min_exp_step;

    if (acc_test_point > MAX_SE_TEST_STEP) {
        end_exp_line = min_exp_step * MAX_SE_TEST_STEP + start_exp_line;
        acc_test_point = MAX_SE_TEST_STEP;
    }

    acc_point = acc_test_point;
    LOG_MSG("acc_test_point = %d\n", acc_test_point);

    MUINT32 start_exp_us =
        (MUINT32)ceil((MDOUBLE)(line_timeNs * start_exp_line) / 1000);

    MUINT32 end_exp_us =
        (MUINT32)ceil((MDOUBLE)(line_timeNs * end_exp_line) / 1000);

    MUINT32 step_size_us =
        (MUINT32)ceil((MDOUBLE)(line_timeNs * min_exp_step) / 1000);

    test_stamp.start_val = start_exp_us;
    test_stamp.end_val = end_exp_us;
    test_stamp.step_size = step_size_us;
    test_stamp.drl_fix_value = new_fix_value;
    test_stamp.totoal_test_point = end_exp_line / start_exp_line;

    LOG_MSG(
        "[Config] start_val %d, end_val %d, step_size %d, drl_fix_value %d\n"
        , test_stamp.start_val
        , test_stamp.end_val
        , test_stamp.step_size
        , test_stamp.drl_fix_value);

    return MTRUE;
}

MBOOL find_min_valid_linearity_point(
    std::vector<mean_list_struct> const& raw_mean_table) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    MDOUBLE min_mean = 0.0;
    MDOUBLE max_mean = 0.0;
    MUINT32 min_exp_line = 0;
    MUINT32 min_exp_step = 0;
    MUINT32 line_timeNs = 0;
    MUINT32 fix_exp_line = 0;
    MUINT32 fix_exp_us = 0;
    MBOOL if_forget = MFALSE;
    mean_list_struct mean_list;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MTRUE;
    }

    if (raw_mean_table.size() < 1) {
        LOG_ERR("raw_mean_table size is 0\n");
        return MTRUE;
    }
    mean_list = raw_mean_table.at(0);

    if (sensorCfg->setting_list.size() == 0) {
        LOG_ERR("setting_list.size() is NULL (line:%d)\n", __LINE__);
        return MTRUE;
    }

    min_exp_step = sensorCfg->min_exp_step;
    line_timeNs = sensorCfg->line_timeNs;

    if (min_exp_step == 0) {
        LOG_ERR("min_exp_step is NULL\n");
        return MTRUE;
    }

    if (line_timeNs == 0) {
        LOG_ERR("line_timeNs is NULL\n");
        return MTRUE;
    }

    for (MUINT32 i = 0 ; i <mean_list.mean_table.size(); i++) {
        min_mean = std::min(mean_list.mean_table.at(i).pixel.R,
                    std::min(mean_list.mean_table.at(i).pixel.GR,
                        std::min(mean_list.mean_table.at(i).pixel.GB,
                            mean_list.mean_table.at(i).pixel.B)));

        min_mean -= DEFAULT_OB_PEDESTAL;
        if (min_mean >= MIN_LINEARITY_REGION) {
            sensorCfg->valid_region.exp_lower_line =
                    sensorCfg->setting_list.at(i).exp_line_NE;

            sensorCfg->valid_region.exp_lower =
                    sensorCfg->setting_list.at(i).exp_NE;

            sensorCfg->valid_region.gain =
                    sensorCfg->setting_list.at(i).a_gain_NE;

            LOG_MSG("Target lower point with exp(%lu) gain(%f) mean(%f)\n",
                    sensorCfg->valid_region.exp_lower_line,
                    sensorCfg->valid_region.gain,
                    min_mean);
            if_forget = MTRUE;
            break;
        }
    }

    if (!if_forget) {
        LOG_ERR("can not taget the lower point with (mean ~ %d)\n",
            MIN_LINEARITY_REGION);
        return MTRUE;
    }

    if_forget = MFALSE;
    if (mean_list.mean_table.size() == 0) {
        LOG_ERR("mean_list.mean_table should not be null\n");
        return MTRUE;
    }

    for (MINT32 i = mean_list.mean_table.size() - 1 ; i >= 0 ; i--) {
        max_mean = std::max(mean_list.mean_table.at(i).pixel.R,
                        std::max(mean_list.mean_table.at(i).pixel.GR,
                            std::max(mean_list.mean_table.at(i).pixel.GB,
                                mean_list.mean_table.at(i).pixel.B)));

#define Mid_LINEARITY_REGION 500

        max_mean -= DEFAULT_OB_PEDESTAL;
        if (max_mean <= Mid_LINEARITY_REGION) {
            sensorCfg->valid_region.exp_middle_line =
                    sensorCfg->setting_list.at(i).exp_line_NE;

            sensorCfg->valid_region.exp_middle =
                    sensorCfg->setting_list.at(i).exp_NE;

            LOG_MSG("Target middle point with exp(%lu) gain(%f) mean(%f)\n",
                    sensorCfg->valid_region.exp_middle_line,
                    sensorCfg->valid_region.gain,
                    max_mean);
            if_forget = MTRUE;
            break;
        }
    }

    if (!if_forget) {
        LOG_ERR("can not taget the middle point (target ~ %d) with mean: %f \n",
            Mid_LINEARITY_REGION,
            max_mean);
        return MTRUE;
    }

    if_forget = MFALSE;
    for (MUINT32 i = mean_list.mean_table.size() - 1 ; i > 0 ; i--) {
        max_mean = std::max(mean_list.mean_table.at(i).pixel.R,
                        std::max(mean_list.mean_table.at(i).pixel.GR,
                            std::max(mean_list.mean_table.at(i).pixel.GB,
                                mean_list.mean_table.at(i).pixel.B)));

        max_mean -= DEFAULT_OB_PEDESTAL;
        if (max_mean <= MAX_LINEARITY_REGION) {
            sensorCfg->valid_region.exp_upper_line =
                    sensorCfg->setting_list.at(i).exp_line_NE;

            sensorCfg->valid_region.exp_upper =
                    sensorCfg->setting_list.at(i).exp_NE;

            LOG_MSG("Target upper point with exp(%lu) gain(%f) mean(%f)\n",
                    sensorCfg->valid_region.exp_upper_line,
                    sensorCfg->valid_region.gain,
                    max_mean);
            if_forget = MTRUE;
            break;
        }
    }

    if (!if_forget) {
        LOG_ERR("can not taget the upper point with (mean ~800)\n");
        return MTRUE;
    }

    if (sensorCfg->valid_region.exp_lower_line >=
            sensorCfg->valid_region.exp_upper_line) {
        LOG_ERR("not vaild test regin (lower >= upper value)\n");
        return MTRUE;
    }
    return MFALSE;
}

MBOOL ne_linear_separator(std::vector<mean_list_struct> const& raw_mean_table,
    std::vector<drl_test_cfg> &test_stamp,
    MUINT32 test_type, MUINT32 Exp_num) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    MUINT32 max_exp_line = 0;
    MUINT32 min_exp_line = 0;
    MUINT32 min_exp_step = 0;
    MUINT32 max_gain = 0;
    MUINT32 min_gain = 0;
    MUINT32 line_timeNs = 0.0;
    MUINT32 cur_fix_value = 0;
    MDOUBLE min_mean = 0.0;
    MDOUBLE max_mean = 0.0;
    MDOUBLE cur_exp_line = 0;
    MDOUBLE scale_factor = 0.0;
    MDOUBLE fix_value_ratio = 0.0;
    MUINT32 new_fix_value = 0.0;
    MDOUBLE start_exp_line = 0;
    MDOUBLE end_exp_line = 0;
    MDOUBLE pred_start_mean = 0.0;
    MDOUBLE pred_end_mean = 0.0;
    MUINT32 fix_end_exp = 0;
    MUINT32 fix_end_exp_us = 0;
    MDOUBLE new_step_size = 0;
    MUINT32 step_size_ratio = 0;
    mean_list_struct mean_list;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MTRUE;
    }

    if (sensorCfg->setting_list.size() == 0) {
        LOG_ERR("setting_list.size() is NULL (line:%d)\n", __LINE__);
        return MTRUE;
    }

    if (raw_mean_table.size() < 1) {
        LOG_ERR("raw_mean_table size is 0\n");
        return MFALSE;
    }
    mean_list = raw_mean_table.at(0);

    max_exp_line = get_max_exp_line();
    min_exp_line = sensorCfg->min_exp_line;
    min_exp_step = sensorCfg->min_exp_step;
    min_gain = sensorCfg->min_gain;
    max_gain = sensorCfg->max_gain;
    line_timeNs = sensorCfg->line_timeNs;
    cur_fix_value = (MUINT32)sensorCfg->setting_list.front().a_gain_NE;

    if (sensorCfg->is_dcg)
        get_check_dcg_min_gain(min_gain);

    // if step size too small to check linearity -> scale up
    if (min_exp_step < 10) {
        min_exp_step = (MUINT32)ceil(10 / min_exp_step) * min_exp_step;
    }

    for (MUINT32 i = 0 ; i <mean_list.mean_table.size(); i++) {
        min_mean = std::min(mean_list.mean_table.at(i).pixel.R,
                    std::min(mean_list.mean_table.at(i).pixel.GR,
                        std::min(mean_list.mean_table.at(i).pixel.GB,
                            mean_list.mean_table.at(i).pixel.B)));

        max_mean = std::max(mean_list.mean_table.at(i).pixel.R,
                        std::max(mean_list.mean_table.at(i).pixel.GR,
                            std::max(mean_list.mean_table.at(i).pixel.GB,
                                mean_list.mean_table.at(i).pixel.B)));

        cur_exp_line = sensorCfg->setting_list.at(i).exp_line_NE;
        if (min_mean >= (MIN_LINEARITY_REGION)) {
            break;
        }
    }

    if (sensorCfg->fine_integ_line != 0)
        cur_exp_line /= FINE_INTEG_BASE;

    min_mean -= DEFAULT_OB_PEDESTAL;
    max_mean -= DEFAULT_OB_PEDESTAL;

    if (cur_exp_line < min_exp_line)
        cur_exp_line = min_exp_line;

    LOG_MSG(
        "min_mean = %.4f, max_mean = %.4f, min_gain = %u, "
        , min_mean
        , max_mean
        , min_gain);

    LOG_MSG(
        "cur_fix_value = %u, cur_exp_line = %f\n"
        , cur_fix_value
        , cur_exp_line);


    // get max test point first
    end_exp_line = cur_exp_line;  // the first exp_line setting
    if (cur_exp_line == 0) {
        LOG_ERR("divid by 0, cur_exp_line = 0\n");
        return MTRUE;
    }
    while (1) {
        MDOUBLE pred_max_mean = 0.0;
        pred_max_mean =
            (MDOUBLE)(end_exp_line / cur_exp_line) *
            (MDOUBLE)((MDOUBLE)min_gain / cur_fix_value) *
            max_mean;

        if (pred_max_mean > MAX_LINEARITY_REGION) {
            end_exp_line -= min_exp_step;
            LOG_MSG("Target the end_exp_line = %f pred_max_mean = %.4f\n",
                end_exp_line,
                pred_max_mean);
            break;
        }
        end_exp_line += min_exp_step;
        if (end_exp_line > max_exp_line) {
             LOG_MSG("target the max_exp_line\n");
             end_exp_line = max_exp_line;
             break;
        }
    }

    // get the min exp line
    start_exp_line = cur_exp_line;
    if (cur_exp_line == 0) {
        LOG_ERR("divid by 0, cur_exp_line = 0\n");
        return MTRUE;
    }
    while (start_exp_line < end_exp_line) {
        MDOUBLE pred_min_mean = 0.0;
        pred_min_mean = (start_exp_line / cur_exp_line) * min_mean;
        fix_value_ratio = (MDOUBLE)MIN_LINEARITY_REGION / pred_min_mean;
        new_fix_value =
            (MUINT32)ceil(
                (MDOUBLE)(fix_value_ratio * cur_fix_value) / min_gain)*
                min_gain;

        if ((new_fix_value >= min_gain) && (new_fix_value <= max_gain) &&
            ((new_fix_value / min_gain * pred_min_mean)
            >= MIN_LINEARITY_REGION)) {
            LOG_MSG(
                "Target the min point with start_exp_line %f , "
                , start_exp_line);

            LOG_MSG(
                "new_fix_value = %d, pred_min_mean = %.4f\n"
                , new_fix_value
                , (new_fix_value / min_gain * pred_min_mean));
                break;
        }

        start_exp_line += min_exp_step;
        if (start_exp_line >= end_exp_line) {
            LOG_MSG("Can not target any of start point\n");
            return MFALSE;
        }
    }

    step_size_ratio =
        floor((MDOUBLE)(end_exp_line - start_exp_line) /
            (DRL_LINEAR_TEST_POINT * min_exp_step));

    if (step_size_ratio == 0)
        step_size_ratio = 1;

    new_step_size = step_size_ratio * min_exp_step;

    if (new_step_size == 0) {
        LOG_ERR("new_step_size can not be 0\n");
        return MTRUE;
    }

    LOG_MSG(
        "Test range = %f to %f new_step_size = %f, test_point = %d\n"
        , start_exp_line
        , end_exp_line
        , new_step_size
        , (MUINT32)floor((end_exp_line - start_exp_line) / new_step_size));

    MDOUBLE exp = start_exp_line;

    if (cur_exp_line == 0) {
        LOG_ERR("divid by 0, cur_exp_line = 0\n");
        return MTRUE;
    }
    while (exp <= end_exp_line) {
        drl_test_cfg config = {
            .start_val = 0,
            .end_val = 0,
            .step_size = 0,
            .drl_fix_value = 0,
            .drl_test_case = 0,
            .totoal_test_point = 0,
        };
        // get start value config
        MDOUBLE new_mean = ((MDOUBLE)exp / cur_exp_line) * min_mean;

        fix_value_ratio = (MDOUBLE)MIN_LINEARITY_REGION / new_mean;
        new_fix_value =
            (MUINT32)ceil(
            (MDOUBLE)(fix_value_ratio * cur_fix_value) / min_gain)
            * min_gain;

        // get end config
        MDOUBLE end_exp = exp;
        while (end_exp <= end_exp_line) {
            MDOUBLE pred_mean = 0.0;
            end_exp += new_step_size;
            pred_mean = (end_exp / cur_exp_line) * max_mean;

            if ((pred_mean * (new_fix_value / min_gain))
                >= MAX_LINEARITY_REGION) {
                end_exp -= new_step_size;
                break;
            }

            if (end_exp >= end_exp_line) {
                if ((pred_mean * (new_fix_value / min_gain))
                    <= MIN_LINEARITY_REGION) {
                    end_exp = end_exp_line;
                    break;
                }
            }
        }

        config.drl_fix_value = new_fix_value;

        config.start_val =
            (MUINT32)ceil((MDOUBLE)(line_timeNs * exp) / 1000);

        config.end_val =
            (MUINT32)ceil((MDOUBLE)(line_timeNs * end_exp) / 1000);

        config.step_size =
            (MUINT32)ceil((MDOUBLE)(line_timeNs * new_step_size) / 1000);


        if (end_exp > max_exp_line) {
            LOG_MSG("end_exp %f exceed max exp %u\n",
                end_exp, max_exp_line);
            end_exp = max_exp_line;
        }

        if (exp >= end_exp) {
            LOG_MSG("exp %f exceed end_exp %f\n",
                exp, end_exp);
            break;
        }

        if (config.end_val > LONG_EXP_DEFAULT_MAX) {
            config.end_val = LONG_EXP_DEFAULT_MAX;
            LOG_MSG("end_val %u exceed max exp %u\n",
                config.end_val, LONG_EXP_DEFAULT_MAX);
        }

        if (config.start_val >= config.end_val) {
            LOG_MSG("start_val %u exceed end_val %u\n",
                config.start_val, config.end_val);
            break;
        }


        if (exp ==  end_exp) {
            exp += new_step_size;
        } else {
            exp = end_exp;
        }

        if (config.start_val < config.end_val) {
            test_stamp.push_back(config);
            LOG_MSG(
                "config: drl_fix_value = %d, start_val(us) = %d, "
                , config.drl_fix_value
                , config.start_val);

            LOG_MSG(
                "end_val(us) = %d, step_size(us) = %d\n"
                , config.end_val
                , config.step_size);
        }
    }
    return MFALSE;
}

MBOOL gain_linear_separator(std::vector<mean_list_struct> const& raw_mean_table,
    std::vector<drl_test_cfg> &test_stamp, MUINT32 test_type) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    MUINT32 max_exp_line = 0;
    MUINT32 min_exp_line = 0;
    MUINT32 min_exp_step = 0;
    MUINT32 max_gain = 0;
    MUINT32 min_gain = 0;
    MUINT32 gain_step = 0;
    MUINT32 line_timeNs = 0.0;
    MUINT32 cur_fix_value = 0;
    MDOUBLE fix_value_ratio = 0.0;
    MDOUBLE min_mean = 0.0;
    MDOUBLE max_mean = 0.0;
    MUINT32 cur_gain = 0;
    MUINT32 end_gain = 0;
    MUINT32 start_gain = 0;
    MUINT32 new_fix_value = 0;
    mean_list_struct mean_list;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MTRUE;
    }

    if (raw_mean_table.size() < 1) {
        LOG_ERR("raw_mean_table size is 0\n");
        return MTRUE;
    }
    mean_list = raw_mean_table.at(0);

    max_exp_line = sensorCfg->max_exp_line_NE;
    min_exp_line = sensorCfg->min_exp_line;
    min_exp_step = sensorCfg->min_exp_step;
    min_gain = sensorCfg->min_gain;
    max_gain = sensorCfg->max_gain;
    gain_step = sensorCfg->min_gain_step;
    line_timeNs = sensorCfg->line_timeNs;
    cur_fix_value = (MUINT32)sensorCfg->setting_list.front().exp_line_NE;

    min_mean = std::min(mean_list.mean_table.at(0).pixel.R,
                    std::min(mean_list.mean_table.at(0).pixel.GR,
                        std::min(mean_list.mean_table.at(0).pixel.GB,
                            mean_list.mean_table.at(0).pixel.B)));

    max_mean = std::max(mean_list.mean_table.at(0).pixel.R,
                    std::max(mean_list.mean_table.at(0).pixel.GR,
                        std::max(mean_list.mean_table.at(0).pixel.GB,
                            mean_list.mean_table.at(0).pixel.B)));

    min_mean -= DEFAULT_OB_PEDESTAL;
    max_mean -= DEFAULT_OB_PEDESTAL;
    cur_gain = sensorCfg->setting_list.at(0).a_gain_NE;

    if (sensorCfg->fine_integ_line)
        cur_fix_value /= FINE_INTEG_BASE;

    if (cur_fix_value < min_exp_line)
        cur_fix_value = min_exp_line;

    LOG_MSG(
        "min_mean = %.4f, max_mean = %.4f, min_gain = %d, "
        , min_mean
        , max_mean
        , min_gain);

    LOG_MSG(
        "cur_fix_value = %u, cur_gain = %u\n"
        , cur_fix_value
        , cur_gain);

    // get the max gain point
    // try to used the smallest fix value to evaluate the max_ test range
    end_gain = cur_gain;
    while (1) {
        MDOUBLE pred_max_mean = 0.0;
        pred_max_mean =
            (MDOUBLE)((MDOUBLE)min_exp_line / cur_fix_value) *
            (MDOUBLE)((MDOUBLE) end_gain / min_gain) *
            max_mean;

        if (pred_max_mean > MAX_LINEARITY_REGION) {
            end_gain -= gain_step;
            LOG_MSG("Target the end_gain = %d pred_max_mean = %.4f\n",
                end_gain,
                pred_max_mean);
            break;
        }
        end_gain += gain_step;
        if (end_gain > max_gain) {
             LOG_MSG("target the max_gain\n");
             end_gain = max_gain;
             break;
        }
    }

    // get the min exp line
    start_gain = cur_gain;
    while (1) {
        MDOUBLE pred_min_mean = 0.0;
        MUINT32 fix_exp_line = 0;
        MUINT32 fix_exp_us = 0;
        pred_min_mean = ((MDOUBLE)start_gain / cur_gain) * min_mean;
        fix_value_ratio = (MDOUBLE)MIN_LINEARITY_REGION / pred_min_mean;
        check_shutter_setting(
            (MUINT32)ceil(fix_value_ratio * cur_fix_value),
            LINE,
            min_exp_line,
            min_exp_step,
            line_timeNs,
            fix_exp_line,
            fix_exp_us);

        new_fix_value = fix_exp_line;
        if ((new_fix_value >= min_exp_line) && (new_fix_value <= max_exp_line)
            && (((MDOUBLE)new_fix_value / min_exp_line * pred_min_mean)
            >= MIN_LINEARITY_REGION)) {
                break;
        }

        start_gain += gain_step;
        if (start_gain > max_gain) {
            LOG_MSG("Can not target any of start point\n");
            return MTRUE;
        }
    }

    LOG_MSG("Test range = %d to %d gain_step = %d, test_point = %d\n",
        start_gain,
        end_gain,
        gain_step,
        (MUINT32)floor((end_gain - start_gain) / gain_step));

    MUINT32 gain = start_gain;
    while (gain <= end_gain) {
        drl_test_cfg config = {
            .start_val = 0,
            .end_val = 0,
            .step_size = 0,
            .drl_fix_value = 0,
            .drl_test_case = 0,
            .totoal_test_point = 0,
        };
        MUINT32 fix_exp_line = 0;
        MUINT32 fix_exp_us = 0;
        MDOUBLE pred_end_mean = 0.0;
        MDOUBLE pred_start_mean = ((MDOUBLE)gain / cur_gain) * min_mean;

        fix_value_ratio = (MDOUBLE)MIN_LINEARITY_REGION / pred_start_mean;

        check_shutter_setting(
            (MUINT32)ceil(fix_value_ratio * cur_fix_value) + min_exp_step,
            LINE,
            min_exp_line,
            min_exp_step,
            line_timeNs,
            fix_exp_line,
            fix_exp_us);

        new_fix_value = fix_exp_line;
        pred_start_mean *= ((MDOUBLE)new_fix_value / cur_fix_value);

        MUINT32 region_end_gain = gain;

        while (region_end_gain <= end_gain) {
            region_end_gain += gain_step;
            pred_end_mean = ((MDOUBLE)region_end_gain / cur_gain) * max_mean;
            pred_end_mean *= ((MDOUBLE)new_fix_value / cur_fix_value);
            if (pred_end_mean >= MAX_LINEARITY_REGION) {
                region_end_gain -= gain_step;
                break;
            }

            if (region_end_gain >= end_gain) {
                if (pred_end_mean <= MIN_LINEARITY_REGION) {
                    region_end_gain = end_gain;
                    break;
                }
            }
        }
        LOG_MSG(
            "Pred start mean = %.4f, Pred end mean = %.4f, "
            , pred_start_mean
            , pred_end_mean);

        LOG_MSG(
            "new_fix_value = %d, gain from %d- %d\n"
            , new_fix_value
            , gain
            , region_end_gain);

        config.drl_fix_value =
            (MUINT32)ceil((MDOUBLE)(line_timeNs * new_fix_value) / 1000);

        config.start_val = gain;
        config.end_val = region_end_gain;
        config.step_size = gain_step;

        if (gain == region_end_gain) {
            gain += gain_step;
        } else {
            gain = region_end_gain;
        }

        if (config.start_val < config.end_val) {
            test_stamp.push_back(config);
            LOG_MSG(
                "[Target range] config: drl_fix_value= %d, start_val= %d, "
                , config.drl_fix_value
                , config.start_val);

            LOG_MSG(
                "end_val= %d, step_size= %d\n"
                , config.end_val
                , config.step_size);
        }
    }
    return MFALSE;
}

MBOOL gain_table_linear_separator(
    std::vector<mean_list_struct> const& raw_mean_table,
    std::vector<drl_test_cfg> &test_stamp) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    MUINT32 max_exp_line = 0;
    MUINT32 min_exp_line = 0;
    MUINT32 min_exp_step = 0;
    MUINT32 max_gain = 0;
    MUINT32 min_gain = 0;
    MUINT32 gain_step = 0;
    MUINT32 line_timeNs = 0.0;
    MUINT32 cur_fix_value = 0;
    MDOUBLE min_mean = 0.0;
    MDOUBLE max_mean = 0.0;
    MUINT32 cur_gain = 0;
    MUINT32 end_gain = 0;
    MUINT32 start_gain = 0;
    MUINT32 curr_frame = 0;
    MUINT32 test_point_offset = 0;
    MUINT32 env_gain_start = 0;
    mean_list_struct mean_list;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MTRUE;
    }

    if (raw_mean_table.size() < 1) {
        LOG_ERR("raw_mean_table size is 0\n");
        return MTRUE;
    }
    mean_list = raw_mean_table.at(0);

    max_exp_line = sensorCfg->max_exp_line_NE;
    min_exp_line = sensorCfg->min_exp_line;
    min_exp_step = sensorCfg->min_exp_step;
    gain_step = sensorCfg->min_gain_step;
    line_timeNs = sensorCfg->line_timeNs;
    cur_fix_value = (MUINT32)sensorCfg->setting_list.front().exp_line_NE;
    env_gain_start = (MUINT32)sensorCfg->setting_list.front().a_gain_NE;

    if (get_gain_table_offset(env_gain_start, test_point_offset)) {
        LOG_ERR("get_gain_table_offset return failed\n");
        return MTRUE;
    }

    LOG_MSG("test_point_offset %d\n", test_point_offset);

    if (sensorCfg->fine_integ_line)
        cur_fix_value /= FINE_INTEG_BASE;

    if (cur_fix_value < min_exp_line)
        cur_fix_value = min_exp_line;

    while (curr_frame < mean_list.mean_table.size()) {
        drl_test_cfg config = {
            .start_val = 0,
            .end_val = 0,
            .step_size = 0,
            .drl_fix_value = 0,
            .drl_test_case = 0,
            .totoal_test_point = 0,
        };
        MDOUBLE fix_value_ratio = 0.0;
        MUINT32 fix_exp_line = 0;
        MUINT32 fix_exp_us = 0;
        MUINT32 new_fix_value = 0;
        MUINT32 end_frame = 0;

        min_mean = std::min(mean_list.mean_table.at(curr_frame).pixel.R,
                    std::min(mean_list.mean_table.at(curr_frame).pixel.GR,
                        std::min(mean_list.mean_table.at(curr_frame).pixel.GB,
                            mean_list.mean_table.at(curr_frame).pixel.B)));

        if (min_mean < DEFAULT_OB_PEDESTAL) {
            LOG_ERR(
                "[Invalid] first frame min_mean value(%f) < OB_pedestal(%d)\n",
                    min_mean, DEFAULT_OB_PEDESTAL);
            return MTRUE;
        }


        min_mean -= DEFAULT_OB_PEDESTAL;
        fix_value_ratio = (MDOUBLE)MIN_LINEARITY_REGION / min_mean;
        check_shutter_setting(
            (MUINT32)ceil(fix_value_ratio * cur_fix_value),
            LINE,
            min_exp_line,
            min_exp_step,
            line_timeNs,
            fix_exp_line,
            fix_exp_us);

        new_fix_value = fix_exp_line;
        LOG_MSG("new_fix_value %d\n", new_fix_value);

        if (new_fix_value <= min_exp_line)
            new_fix_value = min_exp_line;

        if (new_fix_value >= max_exp_line)
            new_fix_value = max_exp_line;

        // get the max frame
        end_frame = curr_frame;
        while (1) {
            max_mean = std::max(mean_list.mean_table.at(end_frame).pixel.R,
                        std::max(mean_list.mean_table.at(end_frame).pixel.GR,
                        std::max(mean_list.mean_table.at(end_frame).pixel.GB,
                        mean_list.mean_table.at(end_frame).pixel.B)));
            max_mean -= DEFAULT_OB_PEDESTAL;
            MDOUBLE pred_max_mean =
                ((MDOUBLE)new_fix_value / cur_fix_value)* max_mean;

            LOG_MSG("pred_max_mean %f\n", pred_max_mean);
            if (pred_max_mean > MAX_LINEARITY_REGION) {
                end_frame--;
                break;
            }
            end_frame++;
            if (end_frame >= mean_list.mean_table.size()) {
                end_frame = mean_list.mean_table.size();
                break;
            }
        }

        config.drl_fix_value =
            (MUINT32)ceil((MDOUBLE)(line_timeNs * new_fix_value) / 1000);
        config.start_val = curr_frame + test_point_offset;
        config.end_val = end_frame + test_point_offset;
        config.step_size = 1;

        LOG_MSG(
            "drl_fix_value = %d, start_val = %d, "
            , config.drl_fix_value
            , config.start_val);

        LOG_MSG(
            "end_val = %d, step_size = %d, test_point_offset %d\n"
            , config.end_val
            , config.step_size,
            test_point_offset);

        test_stamp.push_back(config);
        if (end_frame == curr_frame)
            curr_frame++;
        else
            curr_frame = end_frame;
    }
    return MFALSE;
}

MBOOL cal_binning_ratio_base(mean_list_struct* mean_list) {
    MDOUBLE acc_R  = 0.0;
    MDOUBLE acc_GR = 0.0;
    MDOUBLE acc_GB = 0.0;
    MDOUBLE acc_B  = 0.0;
    bining_based_mean* bining_based = bining_based_mean::getInstance();
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MTRUE;
    }

    if (bining_based == NULL) {
        LOG_ERR("bining_based is NULL\n");
        return MTRUE;
    }

    if (!sensorCfg->setting_list.size()) {
        LOG_ERR("setting_list.size() is NULL\n");
        return MTRUE;
    }

    for (MUINT32 i = 0; i < mean_list->mean_table.size(); i++) {
        acc_R  += mean_list->mean_table.at(i).pixel.R;
        acc_GR += mean_list->mean_table.at(i).pixel.GR;
        acc_GB += mean_list->mean_table.at(i).pixel.GB;
        acc_B  += mean_list->mean_table.at(i).pixel.B;
    }

    bining_based->prev_avg_brightness.R  =
            acc_R  / mean_list->mean_table.size();
    bining_based->prev_avg_brightness.GR =
            acc_GR / mean_list->mean_table.size();
    bining_based->prev_avg_brightness.GB =
            acc_GB / mean_list->mean_table.size();
    bining_based->prev_avg_brightness.B  =
            acc_B  / mean_list->mean_table.size();

    bining_based->bining_sum_type = sensorCfg->bin_sum_ratio;
    bining_based->exp_us_NE = sensorCfg->setting_list[0].exp_NE;
    bining_based->exp_line_NE = sensorCfg->setting_list[0].exp_line_NE;
    bining_based->line_timeNs = sensorCfg->line_timeNs;
    bining_based->a_gain_NE = sensorCfg->setting_list[0].a_gain_NE;
    bining_based->fine_integ_line = sensorCfg->fine_integ_line;

    LOG_MSG("bining_based->prev_avg.R  mean: (%f)\n",
            bining_based->prev_avg_brightness.R);
    LOG_MSG("bining_based->prev_avg.GR mean: (%f)\n",
            bining_based->prev_avg_brightness.GR);
    LOG_MSG("bining_based->prev_avg.GB mean: (%f)\n",
            bining_based->prev_avg_brightness.GB);
    LOG_MSG("bining_based->prev_avg.B  mean: (%f)\n",
            bining_based->prev_avg_brightness.B);
    LOG_MSG("using exp (%f us), exp (%f line) linetime (%f ns) gain (%f)\n",
        bining_based->exp_us_NE,
        bining_based->exp_line_NE,
        bining_based->line_timeNs,
        bining_based->a_gain_NE);
    LOG_MSG("using fine_integ_line (%d)\n", bining_based->fine_integ_line);
    return MFALSE;
}

MBOOL check_bining_ratio(MUINT32 exp_tpye, mean_list_struct* mean_list) {
    bining_based_mean* bining_based = bining_based_mean::getInstance();
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    MDOUBLE mode_ratio = 1.0;
    MDOUBLE expected_ratio = 0.0;
    MDOUBLE ratio_gain = 0.0;
    MDOUBLE ratio_line_time = 0.0;
    MDOUBLE ratio_exp_line = 0.0;
    MUINT64 current_exp_line_ne = 0;
    MUINT64 binning_base_exp_line_ne = 0;
    MUINT32 current_gain = 0;
    MBOOL ret = MFALSE;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MTRUE;
    }

    if (bining_based == NULL) {
        LOG_ERR("bining_based is NULL\n");
        return MTRUE;
    }

    if (!sensorCfg->setting_list.size()) {
        LOG_ERR("setting_list.size() is NULL\n");
        return MTRUE;
    }

    switch ((EXP_NUM_ORDER)exp_tpye) {
    case NE:
        current_exp_line_ne = sensorCfg->setting_list.at(0).exp_line_NE;
        current_gain = sensorCfg->setting_list.at(0).a_gain_NE;
        break;
    case SE:
        current_exp_line_ne = sensorCfg->setting_list.at(0).exp_line_SE;
        current_gain = sensorCfg->setting_list.at(0).a_gain_SE;
        break;
    case ME:
        current_exp_line_ne = sensorCfg->setting_list.at(0).exp_line_ME;
        current_gain = sensorCfg->setting_list.at(0).a_gain_ME;
        break;
    default:
        LOG_ERR("exp_tpye %d is invalid\n", exp_tpye);
        return MTRUE;
    }

    /*****************************************************
    if sensor merge mode,
    no need to take dcg gain for brightness consideration
    using original gain instead
    *****************************************************/
    if (sensorCfg->dcg_merge_mode == IMGSENSOR_DCG_COMPOSE) {
        if (sensorCfg->dcg_gain_ratio == 0) {
            LOG_ERR("dcg_gain_ratio divition detect error\n");
            return MTRUE;
        }
        current_gain /=
            ((MDOUBLE)sensorCfg->dcg_gain_ratio / DEFAULT_DCG_RATIO);
    }


    ratio_gain = (MDOUBLE)current_gain / bining_based->a_gain_NE;

    mode_ratio *= ratio_gain;

    LOG_MSG("current_a_gain_NE (%u), binning_base_a_gain_NE (%f)\n",
            current_gain,
            bining_based->a_gain_NE);

    LOG_MSG("ratio_gain (%f) current_mode_ratio (%f)\n",
            ratio_gain, mode_ratio);

    binning_base_exp_line_ne = bining_based->exp_line_NE;

    if (!sensorCfg->fine_integ_line)
        current_exp_line_ne *= 1000;

    if (!bining_based->fine_integ_line)
        binning_base_exp_line_ne *= 1000;

    ratio_exp_line = (MDOUBLE)current_exp_line_ne / binning_base_exp_line_ne;

    mode_ratio *= ratio_exp_line;

    LOG_MSG("current_exp_line_ne (%lu), binning_base_exp_line_ne (%lu)\n",
            current_exp_line_ne,
            binning_base_exp_line_ne);

    LOG_MSG("ratio_exp_line (%f) current_mode_ratio (%f)\n",
            ratio_exp_line, mode_ratio);

    if (bining_based->line_timeNs == 0) {
        LOG_ERR("line_timeNs is NULL, zero divition detected\n");
        return MTRUE;
    }

    ratio_line_time = (MDOUBLE)sensorCfg->line_timeNs /
                    bining_based->line_timeNs;

    mode_ratio *= ratio_line_time;

    LOG_MSG("current_line_timeNs (%u), binning_base_line_timeNs (%f)\n",
            sensorCfg->line_timeNs,
            bining_based->line_timeNs);

    LOG_MSG("ratio_line_time (%f) current_mode_ratio (%f)\n",
            ratio_line_time, mode_ratio);


    LOG_MSG("total_mode_ratio (%f) \n", mode_ratio);

    expected_ratio = sensorCfg->bin_sum_ratio /
                                bining_based->bining_sum_type;

    LOG_MSG("current_bin_sum_ratio (%f), binning_base_bin_sum_ratio (%f)\n",
            sensorCfg->bin_sum_ratio,
            bining_based->bining_sum_type);

    LOG_MSG("expected_bining_ratio  (%f) \n", expected_ratio);

    LOG_MSG("pass criteria; expected_bining_ratio * mode_ratio = mean_ratio\n");

    LOG_MSG("bining_base_mean.R (%f) \n",
        bining_based->prev_avg_brightness.R);

    LOG_MSG("bining_base_mean.GR (%f) \n",
        bining_based->prev_avg_brightness.GR);

    LOG_MSG("bining_base_mean.GB (%f) \n",
        bining_based->prev_avg_brightness.GB);

    LOG_MSG("bining_base_mean.B (%f) \n",
        bining_based->prev_avg_brightness.B);

    for (MUINT32 i = 0; i < mean_list->mean_table.size(); i++) {
        pixel meansure_ratio;
        pixel meansure_tolrance;
        MDOUBLE ratio_R  =
            (mean_list->mean_table.at(i).pixel.R - DEFAULT_OB_PEDESTAL) /
                (bining_based->prev_avg_brightness.R - DEFAULT_OB_PEDESTAL);
        MDOUBLE ratio_GR =
            (mean_list->mean_table.at(i).pixel.GR - DEFAULT_OB_PEDESTAL) /
                (bining_based->prev_avg_brightness.GR - DEFAULT_OB_PEDESTAL);
        MDOUBLE ratio_GB =
            (mean_list->mean_table.at(i).pixel.GB - DEFAULT_OB_PEDESTAL) /
                (bining_based->prev_avg_brightness.GB - DEFAULT_OB_PEDESTAL);
        MDOUBLE ratio_B  =
            (mean_list->mean_table.at(i).pixel.B - DEFAULT_OB_PEDESTAL) /
                (bining_based->prev_avg_brightness.B - DEFAULT_OB_PEDESTAL);

        meansure_ratio.R = ratio_R / mode_ratio;
        meansure_tolrance.R = abs(meansure_ratio.R - expected_ratio) /
                                    meansure_ratio.R;

        meansure_ratio.GR = ratio_GR / mode_ratio;
        meansure_tolrance.GR = abs(meansure_ratio.GR - expected_ratio) /
                                    meansure_ratio.GR;

        meansure_ratio.GB = ratio_GB / mode_ratio;
        meansure_tolrance.GB = abs(meansure_ratio.GB - expected_ratio) /
                                    meansure_ratio.GB;

        meansure_ratio.B = ratio_B / mode_ratio;
        meansure_tolrance.B = abs(meansure_ratio.B - expected_ratio) /
                                    meansure_ratio.B;

        if (meansure_tolrance.R > BINNING_PASS_RATIO ||
            meansure_tolrance.GR > BINNING_PASS_RATIO ||
            meansure_tolrance.GB > BINNING_PASS_RATIO ||
            meansure_tolrance.B > BINNING_PASS_RATIO)
                ret |= MTRUE;

        LOG_MSG(
        "mean_ratio_.R  (%f) exp_ratio(%f) rsc_ratio (%f), err(%d)\n",
            ratio_R,
            expected_ratio,
            meansure_ratio.R,
            meansure_tolrance.R > BINNING_PASS_RATIO);

        LOG_MSG(
        "mean_ratio_.GR (%f) exp_ratio(%f) rsc_ratio (%f), err(%d)\n",
            ratio_GR,
            expected_ratio,
            meansure_ratio.GR,
            meansure_tolrance.GR > BINNING_PASS_RATIO);
        LOG_MSG(
        "mean_ratio_.GB (%f) exp_ratio(%f) rsc_ratio (%f), err(%d)\n",
            ratio_GB,
            expected_ratio,
            meansure_ratio.GB,
            meansure_tolrance.GB > BINNING_PASS_RATIO);
        LOG_MSG(
        "mean_ratio_.B  (%f) exp_ratio(%f) rsc_ratio (%f), err(%d)\n",
            ratio_B,
            expected_ratio,
            meansure_ratio.B,
            meansure_tolrance.B > BINNING_PASS_RATIO);
    }
    return ret;
}


MBOOL check_IQ_linearity(MUINT32 exp_tpye, mean_list_struct* mean_list) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    MINT32 cfg_offset = 0;
    MUINT32 base_exp_line = 0;
    MDOUBLE base_gain = 0;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MTRUE;
    }

    if (!sensorCfg->setting_list.size()) {
        LOG_ERR("setting_list.size() is NULL\n");
        return MTRUE;
    }

    // if file num is < 2, there is no reason to compare brightness
    if (mean_list->mean_table.size() < 2) {
        LOG_ERR("mean_table is smaill than %d (not enought for analyse)\n", 2);
        return MTRUE;
    }

    // calculate offest due to frame skip when dumping
    cfg_offset = sensorCfg->setting_list.size() - mean_list->mean_table.size();


    // setting_list has no reason > than mean_table
    if (cfg_offset < 0) {
        LOG_ERR("cfg_offset (%d) shuold >= 0\n", cfg_offset);
        return MTRUE;
    }

    // get the first frame config & brightness value
    switch ((EXP_NUM_ORDER)exp_tpye) {
    case NE:
        base_exp_line = sensorCfg->setting_list.at(cfg_offset).exp_line_NE;
        base_gain = sensorCfg->setting_list.at(cfg_offset).a_gain_NE;
        break;
    case SE:
        base_exp_line = sensorCfg->setting_list.at(cfg_offset).exp_line_SE;
        base_gain = sensorCfg->setting_list.at(cfg_offset).a_gain_SE;
        break;
    case ME:
        base_exp_line = sensorCfg->setting_list.at(cfg_offset).exp_line_ME;
        base_gain = sensorCfg->setting_list.at(cfg_offset).a_gain_ME;
        break;
    default:
        LOG_ERR("exp_tpye %d is invalid\n", exp_tpye);
        return MTRUE;
    }


    const MDOUBLE base_mean_R  =
        mean_list->mean_table.at(0).pixel.R  - DEFAULT_OB_PEDESTAL;

    const MDOUBLE base_mean_GR =
        mean_list->mean_table.at(0).pixel.GR - DEFAULT_OB_PEDESTAL;

    const MDOUBLE base_mean_GB =
        mean_list->mean_table.at(0).pixel.GB - DEFAULT_OB_PEDESTAL;

    const MDOUBLE base_mean_B  =
        mean_list->mean_table.at(0).pixel.B  - DEFAULT_OB_PEDESTAL;

    MBOOL ret = MFALSE;

    if (base_exp_line < sensorCfg->min_exp_step)
        base_exp_line = sensorCfg->min_exp_step;

    for (MUINT32 i = 0; i < mean_list->mean_table.size(); i++) {
        MUINT32 exp_line = 0;
        MDOUBLE gain = 0;

        switch ((EXP_NUM_ORDER)exp_tpye) {
        case NE:
            exp_line = sensorCfg->setting_list.at(i + cfg_offset).exp_line_NE;
            gain = sensorCfg->setting_list.at(i + cfg_offset).a_gain_NE;
            break;
        case SE:
            exp_line = sensorCfg->setting_list.at(i + cfg_offset).exp_line_SE;
            gain = sensorCfg->setting_list.at(i + cfg_offset).a_gain_SE;
            break;
        case ME:
            exp_line = sensorCfg->setting_list.at(i + cfg_offset).exp_line_ME;
            gain = sensorCfg->setting_list.at(i + cfg_offset).a_gain_ME;
            break;
        default:
            LOG_ERR("exp_tpye %d is invalid\n", exp_tpye);
            return MTRUE;
        }

        MDOUBLE const mean_R  =
            mean_list->mean_table.at(i).pixel.R  - DEFAULT_OB_PEDESTAL;

        MDOUBLE const mean_GR =
            mean_list->mean_table.at(i).pixel.GR - DEFAULT_OB_PEDESTAL;

        MDOUBLE const mean_GB =
            mean_list->mean_table.at(i).pixel.GB - DEFAULT_OB_PEDESTAL;

        MDOUBLE const mean_B  =
            mean_list->mean_table.at(i).pixel.B  - DEFAULT_OB_PEDESTAL;

        MDOUBLE multiple  = 1.0;

        if (exp_line < sensorCfg->min_exp_step)
            exp_line = sensorCfg->min_exp_step;

        multiple *= (MDOUBLE)exp_line / base_exp_line;
        multiple *= (MDOUBLE)gain / base_gain;

        mean_list->mean_table.at(i).predict.R  = multiple * base_mean_R;
        mean_list->mean_table.at(i).predict.GR = multiple * base_mean_GR;
        mean_list->mean_table.at(i).predict.GB = multiple * base_mean_GB;
        mean_list->mean_table.at(i).predict.B  = multiple * base_mean_B;

        mean_list->mean_table.at(i).linearity_diff.R =
            abs(mean_R  - mean_list->mean_table.at(i).predict.R);
        mean_list->mean_table.at(i).linearity_diff.GR =
            abs(mean_GR - mean_list->mean_table.at(i).predict.GR);
        mean_list->mean_table.at(i).linearity_diff.GB =
            abs(mean_GB - mean_list->mean_table.at(i).predict.GB);
        mean_list->mean_table.at(i).linearity_diff.B  =
            abs(mean_B  - mean_list->mean_table.at(i).predict.B);

        mean_list->mean_table.at(i).error_deviation.R =
            (100 * mean_list->mean_table.at(i).linearity_diff.R) /
                mean_list->mean_table.at(i).predict.R;

        mean_list->mean_table.at(i).error_deviation.GR =
            (100 * mean_list->mean_table.at(i).linearity_diff.GR) /
                mean_list->mean_table.at(i).predict.GR;

        mean_list->mean_table.at(i).error_deviation.GB =
            (100 * mean_list->mean_table.at(i).linearity_diff.GB) /
                mean_list->mean_table.at(i).predict.GB;

        mean_list->mean_table.at(i).error_deviation.B  =
            (100 * mean_list->mean_table.at(i).linearity_diff.B) /
                mean_list->mean_table.at(i).predict.B;

        if (((mean_list->mean_table.at(i).linearity_diff.R  /
                mean_list->mean_table.at(i).predict.R)  > LINEAR_TOL) ||

            ((mean_list->mean_table.at(i).linearity_diff.GR /
                mean_list->mean_table.at(i).predict.GR) > LINEAR_TOL) ||

            ((mean_list->mean_table.at(i).linearity_diff.GB /
                mean_list->mean_table.at(i).predict.GB) > LINEAR_TOL) ||

            ((mean_list->mean_table.at(i).linearity_diff.B  /
                mean_list->mean_table.at(i).predict.B) > LINEAR_TOL)) {
                mean_list->mean_table.at(i).error_check = MTRUE;
                LOG_ERR(
                    "frame:%d, err:[R:%f GR:%f GB:%f B:%f] is exceed tol(%f)\n",
                    i,
                    (mean_list->mean_table.at(i).linearity_diff.R  /
                        mean_list->mean_table.at(i).predict.R),
                    (mean_list->mean_table.at(i).linearity_diff.GR /
                        mean_list->mean_table.at(i).predict.GR),
                    (mean_list->mean_table.at(i).linearity_diff.GB /
                        mean_list->mean_table.at(i).predict.GB),
                    (mean_list->mean_table.at(i).linearity_diff.B  /
                        mean_list->mean_table.at(i).predict.B),
                    LINEAR_TOL);
                ret = MTRUE;
            }
    }
    return ret;
}


MBOOL target_min_bining_tpye_scenario(MUINT32 sensor_dev, MUINT32& based_scen) {
    MDOUBLE bining_type = 0.0;
    drl_sensorCfg* sensorCfg = NULL;

    for (MUINT32 scen = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
              scen <= SENSOR_SCENARIO_ID_SLIM_VIDEO; scen++) {
        if (query_sensor_info(sensor_dev, scen)) {
            LOG_ERR("query_sensor_info failed !\n");
            return MTRUE;
        }
        sensorCfg = drl_sensorCfg::getInstance();

        if (sensorCfg == NULL) {
            LOG_ERR("sensorCfg is NULL\n");
            return MTRUE;
        }

        if (sensorCfg->bin_sum_ratio > bining_type) {
            based_scen = scen;
            bining_type = sensorCfg->bin_sum_ratio;
            LOG_MSG("current target_scenario %d, bining ratio %f\n",
                based_scen,
                sensorCfg->bin_sum_ratio);
        }
    }
    return MFALSE;
}

MBOOL max_shutter_writer(MUINT32 scenario) {
    const char* fileName = MAX_SHUUTER_RECODER_FILE;
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    FILE *max_exp_recorder = NULL;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MTRUE;
    }

    if (sensorCfg->setting_list.size() == NULL) {
        LOG_ERR("Can not target last exposure test point\n");
        return MTRUE;
    }

    max_exp_recorder = file_create(dirName, fileName, "w");
    if (max_exp_recorder == NULL) {
        LOG_ERR("file is NULL\n");
        return MTRUE;
    }

    if (fprintf(max_exp_recorder, "scenario = %d max_shutter = %d us %d line\n",
        scenario,
        (MUINT32)sensorCfg->setting_list.back().exp_NE,
        (MUINT32)sensorCfg->setting_list.back().exp_line_NE) < 0) {
            LOG_ERR("fprintf write file fail\n");
    }
    file_close(fileName, max_exp_recorder);
    return MFALSE;
}

MBOOL max_shutter_parser(MUINT32 scenario, sensor_cfg& config) {
    const char* fileName = MAX_SHUUTER_RECODER_FILE;
    char context[256] = "\0";
    char dir[256] = "\0";
    FILE *max_exp_recorder = NULL;
    config.exp_NE = 200000;

    if (snprintf(dir, sizeof(dir), "%s/%s", dirName, fileName) < 0) {
        LOG_ERR("snprintf compose dir fail\n");
        return MTRUE;
    }

    max_exp_recorder = fopen(dir, "r");

    if (max_exp_recorder == NULL) {
        LOG_WRN("max_exp_recorder file is NULL\n");
        return MTRUE;
    }

#define scen_token "scenario"
    while (fgets(context, sizeof(context), max_exp_recorder)) {
        char* ptr = context;
        while (*ptr == ' ' || *ptr =='\t') {
            ++ptr;
        }

        if (0 == strncmp(ptr, scen_token, strlen(scen_token))) {
            MUINT32 par_scenario = 0;
            MUINT32 par_exp = 0;
            MUINT32 par_exp_line = 0;
            char* end = strchr(ptr + sizeof(scen_token), '=') + 1;

            if (sscanf(end, "%d max_shutter = %d us %d line",
                &par_scenario, &(par_exp), &(par_exp_line)) >= 3) {
                if (par_scenario == scenario) {
                    LOG_MSG("scenario = %d max_shutter = %d us %d line\n",
                        par_scenario,
                        par_exp,
                        par_exp_line);
                    config.exp_NE = par_exp;
                    config.exp_line_NE = par_exp_line;
                }
            }
        }
    }
    file_close(fileName, max_exp_recorder);
    return MFALSE;
}

MBOOL mean_stable_eval(mean_list_struct* mean_list,
            MUINT32 const exp_tpye, MUINT32 const drl_test_case) {
    MINT16 ret = MFALSE;
    MUINT32 total_frame = mean_list->max_frame;
    pixel avg(0);
    pixel mean_sum(0);
    pixel std_temp(0);
    pixel std(0);
    pixel mean_max(0);
    pixel mean_min(4096);

    if (total_frame == 0) {
        LOG_ERR("divid by 0, total_frame\n");
        return MTRUE;
    }

    for (MUINT32 i = 0; i < total_frame; i++) {
        // Get Sum mean
        mean_sum.R  +=  mean_list->mean_table.at(i).pixel.R;
        mean_sum.GR +=  mean_list->mean_table.at(i).pixel.GR;
        mean_sum.GB +=  mean_list->mean_table.at(i).pixel.GB;
        mean_sum.B  +=  mean_list->mean_table.at(i).pixel.B;

        // Get Max mean
        if (mean_max.R < mean_list->mean_table.at(i).pixel.R)
                mean_max.R = mean_list->mean_table.at(i).pixel.R;
        if (mean_max.GR < mean_list->mean_table.at(i).pixel.GR)
                mean_max.GR = mean_list->mean_table.at(i).pixel.GR;
        if (mean_max.GB < mean_list->mean_table.at(i).pixel.GB)
                mean_max.GB = mean_list->mean_table.at(i).pixel.GB;
        if (mean_max.B < mean_list->mean_table.at(i).pixel.B)
                mean_max.B = mean_list->mean_table.at(i).pixel.B;

        // Get Min mean
        if (mean_min.R > mean_list->mean_table.at(i).pixel.R)
                mean_min.R  = mean_list->mean_table.at(i).pixel.R;
        if (mean_min.GR > mean_list->mean_table.at(i).pixel.GR)
                mean_min.GR = mean_list->mean_table.at(i).pixel.GR;
        if (mean_min.GB > mean_list->mean_table.at(i).pixel.GB)
                mean_min.GB = mean_list->mean_table.at(i).pixel.GB;
        if (mean_min.B > mean_list->mean_table.at(i).pixel.B)
                mean_min.B = mean_list->mean_table.at(i).pixel.B;
    }

    avg.R  = mean_sum.R  / total_frame;
    avg.GR = mean_sum.GR / total_frame;
    avg.GB = mean_sum.GB / total_frame;
    avg.B  = mean_sum.B  / total_frame;

    for (MUINT32 i = 0; i < total_frame; i++) {
        std_temp.R  +=
            pow(abs(mean_list->mean_table.at(i).pixel.R  - avg.R), 2);
        std_temp.GR +=
            pow(abs(mean_list->mean_table.at(i).pixel.GR - avg.GR), 2);
        std_temp.GB +=
            pow(abs(mean_list->mean_table.at(i).pixel.GB - avg.GB), 2);
        std_temp.B  +=
            pow(abs(mean_list->mean_table.at(i).pixel.B  - avg.B), 2);
    }

    std.R =  sqrt(std_temp.R  / total_frame);
    std.GR = sqrt(std_temp.GR / total_frame);
    std.GB = sqrt(std_temp.GB / total_frame);
    std.B =  sqrt(std_temp.B  / total_frame);

#if DRL_DEBUG_EN
    LOG_MSG("Color R,  STD = %.4f, Max_mean = %.4f,  min_mean = %.4f\n",
         std.R, mean_max.R, mean_min.R);
    LOG_MSG("Color GR, STD = %.4f, Max_mean = %.4f,  min_mean = %.4f\n",
        std.GR, mean_max.GR, mean_min.GR);
    LOG_MSG("Color GB, STD = %.4f, Max_mean = %.4f,  min_mean = %.4f\n",
        std.GB, mean_max.GB, mean_min.GB);
    LOG_MSG("Color B,  STD = %.4f, Max_mean = %.4f,  min_mean = %.4f\n",
        std.B, mean_max.B, mean_min.B);
#endif
    LOG_MSG("R_STD = %.4f, GR_STD = %.4f,  GB_STD = %.4f, B_STD = %.4f\n",
        std.R, std.GR, std.GB, std.B);
    if ((std.R > STD_PASS_STANDARD) || (std.GR > STD_PASS_STANDARD) ||
        (std.GB > STD_PASS_STANDARD) || (std.B > STD_PASS_STANDARD))
            return MTRUE;

    return MFALSE;
}

MBOOL dump_camera_scen_info(void) {
    MBOOL ret = MFALSE;
    char const *const szCallerName = SENSOR_CALLER_NAME;
    NSCam::IHalSensorList*const pHalSensorList = NSCam::IHalSensorList::get();
    NSCam::SensorStaticInfo sensorStaticInfo;
    NSCam::IHalSensor *pHalSensor = NULL;
    FILE *cam_info = NULL;
    cam_info = file_create(MUNUAL_CFG_PATH, "CameraModeInfo.txt", "w");

    if (pHalSensorList == NULL) {
        LOG_ERR("pHalSensorList is NULL\n");
        return MTRUE;
    }

    if (cam_info == NULL) {
        LOG_ERR("cam_info is NULL\n");
        return MTRUE;
    }

    if (pHalSensorList->queryNumberOfSensors() <= 0) {
        pHalSensorList->searchSensors();
    }

    MUINT32 const sensorNum = pHalSensorList->queryNumberOfSensors();
    for (MUINT32 i = 0; i < sensorNum; i++) {
        MUINT32 sensorIndexDual = pHalSensorList->querySensorDevIdx(i);
        MUINT32 sensorIndex = i;
        MUINT32 temperature = 0;

        file_w("\n[SenTest_Info]\n");
        file_w("Version\t= 2.0\n");
        file_w("Partname\t= %s\n",
            pHalSensorList->queryDriverName(sensorIndex));
        file_w("SensorDevIdx\t= %d\n",
            pHalSensorList->querySensorDevIdx(sensorIndex));

        pHalSensorList->querySensorStaticInfo(
                    sensorIndexDual,
                    &sensorStaticInfo);

        pHalSensor = pHalSensorList->createSensor(szCallerName, sensorIndex);

        if (pHalSensor == NULL) {
            LOG_ERR("pHalSensor is NULL\n");
            file_close("CameraModeInfo.txt", cam_info);
            return MTRUE;
        }

        pHalSensor->powerOn(szCallerName, 1,
            reinterpret_cast<MUINT *>(&sensorIndex));

        sleep(1);

        if (pHalSensor->sendCommand(sensorIndexDual,
            NSCam::SENSOR_CMD_GET_TEMPERATURE_VALUE,
            (MUINTPTR)&temperature, 0, 0)) {
            LOG_ERR("GET_TEMPERATURE_VALUE fail\n");
            ret |= MTRUE;
        }

        file_w("temperature\t= %d degree\n\n", temperature);

        for (MUINT32 scenario = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
            scenario < SENSOR_SCENARIO_ID_MAX; scenario ++) {
            drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();

            if (pHalSensor->sendCommand(
                sensorIndexDual,
                NSCam::SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
                (MUINTPTR)&scenario,
                (MUINTPTR)&sensorStaticInfo.mode_stats[scenario].cropInfo,
                0)) {
                LOG_ERR("SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO fail\n");
                ret |= MTRUE;
            }

            if (scenario >= sensorStaticInfo.SensorModeNum)
                continue;

            if (query_sensor_info(sensorIndexDual, scenario)) {
                LOG_ERR("query_sensor_info failed at sensor_dev = %d!\n"
                    , sensorIndexDual);
            }

            if (scenario == SENSOR_SCENARIO_ID_NORMAL_PREVIEW)
                dump_gain_table(pHalSensorList->queryDriverName(sensorIndex));

            if (dump_sensor_info(cam_info)) {
                LOG_ERR("dump_sensor_info fail at sensor_dev %d scenario %d\n"
                    , sensorIndexDual, scenario);
                ret |= MTRUE;
            }
        }
        pHalSensor->powerOff(szCallerName, 1,
            reinterpret_cast<MUINT *>(&sensorIndex));
    }
    file_close("CameraModeInfo.txt", cam_info);
    return ret;
}

MBOOL dump_sensor_info(FILE *cam_info) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    MBOOL ret = MFALSE;
    MUINT32 num_output = 0;
    MUINT32 bin_sum_ratio = 0;
    MUINT32 sensor_config = 0;
    MUINT32 marginInUs = 0;
    MUINT32 scenario = 0;
    MUINT32 gain_table_size = 0;
    MUINT32 *gain_table = NULL;
    MUINT32 ob_pedestal = DEFAULT_OB_PEDESTAL;
    MDOUBLE line_timeUs = 0;
    MUINT32 rolling_shutter = 0;
    MUINT32 dgain_min = 0;
    MUINT32 dgain_max = 0;
    MUINT32 rgbw_out = 0;
    char mode_name[50] = "\0";
    char bayer_order_name[PORT_NAME_SIZE] = "\0";

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MTRUE;
    }

    if (cam_info == NULL) {
        LOG_ERR("cam_info is NULL\n");
        return MTRUE;
    }
    scenario = sensorCfg->scenario;
    switch (scenario) {
        case SENSOR_SCENARIO_ID_NORMAL_PREVIEW:
            if (snprintf(mode_name, sizeof(mode_name), "NORMAL_PREVIEW") < 0) {
                LOG_ERR("mode_name compose failed\n");
                return MTRUE;
            }
            break;
        case SENSOR_SCENARIO_ID_NORMAL_CAPTURE:
            if (snprintf(mode_name, sizeof(mode_name), "NORMAL_CAPTURE") < 0) {
                LOG_ERR("mode_name compose failed\n");
                return MTRUE;
            }
            break;
        case SENSOR_SCENARIO_ID_NORMAL_VIDEO:
            if (snprintf(mode_name, sizeof(mode_name), "NORMAL_VIDEO") < 0) {
                LOG_ERR("mode_name compose failed\n");
                return MTRUE;
            }
            break;
        case SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO:
            if (snprintf(mode_name, sizeof(mode_name), "HIGHSPEED_VIDEO") < 0) {
                LOG_ERR("mode_name compose failed\n");
                return MTRUE;
            }
            break;
        case SENSOR_SCENARIO_ID_SLIM_VIDEO:
            if (snprintf(mode_name, sizeof(mode_name), "SLIM_VIDEO") < 0) {
                LOG_ERR("mode_name compose failed\n");
                return MTRUE;
            }
            break;
        default:
            if (snprintf(mode_name, sizeof(mode_name), "CUSTOM_%d",
                    scenario - SENSOR_SCENARIO_ID_SLIM_VIDEO) < 0) {
                LOG_ERR("mode_name compose failed\n");
                return MTRUE;
            }
            break;
    }

    if (bayerOrder_to_string(sensorCfg->bayer_order, bayer_order_name)) {
        LOG_ERR("mode_name compose failed\n");
        ret |= MTRUE;
    }

    line_timeUs = (MDOUBLE)sensorCfg->line_timeNs / 1000;

    sensorCfg->pHalSensor->sendCommand(
        sensorCfg->sensorIndex,
        NSCam::SENSOR_CMD_GET_EXPOSURE_MARGIN_BY_SCENARIO,
        (MUINTPTR)&scenario,
        (MUINTPTR)&marginInUs,
        (MUINTPTR)nullptr);

    sensorCfg->pHalSensor->sendCommand(
        sensorCfg->sensorIndex,
        NSCam::SENSOR_CMD_GET_ANA_GAIN_TABLE,
        (MUINTPTR)&gain_table_size,
        (MUINTPTR)&gain_table,
        0);

    sensorCfg->pHalSensor->sendCommand(
        sensorCfg->sensorIndex,
        NSCam::SENSOR_CMD_GET_SENSOR_ROLLING_SHUTTER,
        (MUINTPTR)&rolling_shutter,
        0,
        (MUINTPTR)&scenario);

     sensorCfg->pHalSensor->sendCommand(
        sensorCfg->sensorIndex,
        NSCam::SENSOR_CMD_GET_DIG_GAIN_RANGE_BY_SCENARIO,
        (MUINTPTR)&scenario,
        (MUINTPTR)&dgain_min,
        (MUINTPTR)&dgain_max);

    sensorCfg->pHalSensor->sendCommand(
        sensorCfg->sensorIndex,
        NSCam::SENSOR_CMD_GET_SENSOR_RGBW_OUTPUT_MODE,
        (MUINTPTR)&scenario,
        (MUINTPTR)&rgbw_out,
        0);

    for (MUINT32 i = 0; i < sensorCfg->vc_info.size(); i++) {
        if (!is_valid_data_type(sensorCfg->vc_info.at(i).VC_FEATURE))
            continue;
        num_output++;
    }

    file_w("[%s]\n", mode_name);
    file_w("CameraMode = %d\n", scenario);
    file_w("Type_Num_Exposure    \t= %d ;exposure value control number\n",
            sensorCfg->ae_exp_cnt);
    file_w("Type_Num_Output      \t= %d ;output data number\n", num_output);
    file_w("RGBW_support         \t= %d ;\n",
                    (rgbw_out == IMGSENSOR_RGBW_TWO_PLANE) ? MTRUE : MFALSE);
    file_w("HDR_support          \t= %d ;\n", sensorCfg->hdr_support);
    file_w("DCG_support          \t= %d ;\n",
                    sensorCfg->is_dcg ? MTRUE : MFALSE);
    file_w("LBMF_support          \t= %d ;\n",
                    sensorCfg->is_lbmf ? MTRUE : MFALSE);
    file_w("4_cell_support       \t= %d ;\n",
                    sensorCfg->is_4cell ? MTRUE : MFALSE);
    file_w("Max_Exposure_Line_NE \t= %d ;line\n", sensorCfg->max_exp_line_NE);

    if (sensorCfg->ae_exp_cnt > NORMAL_EXP) {
        if (sensorCfg->ae_exp_cnt == STAG_3_EXP) {
            file_w("Max_Exposure_Line_ME \t= %d ;line\n",
                sensorCfg->max_exp_line_ME);
        }
        file_w("Max_Exposure_Line_SE \t= %d ;line\n",
                sensorCfg->max_exp_line_SE);
    }
    file_w("Max_Exposure_NE_in_us \t= %f ;ms\n", sensorCfg->max_exp_NE_in_us);

    if (sensorCfg->ae_exp_cnt > NORMAL_EXP) {
        if (sensorCfg->ae_exp_cnt == STAG_3_EXP) {
            file_w("Max_Exposure_ME_in_us \t= %f ;ms\n",
                sensorCfg->max_exp_ME_in_us);
        }
        file_w("Max_Exposure_SE_in_us \t= %f ;ms\n",
                sensorCfg->max_exp_SE_in_us);
    }
    file_w("Min_Exposure_Line    \t= %d ;line\n", sensorCfg->min_exp_line);
    file_w("Exposure_Step_Size   \t= %d ;line\n", sensorCfg->min_exp_step);
    file_w("Fine_integ_line      \t= %f ;line\n",
        (MDOUBLE)sensorCfg->fine_integ_line / 1000.0);
    file_w("Exposure_Line_Time   \t= %.6f ;us\n", line_timeUs);
    file_w("Exposure MarginInUs  \t= %d ;us\n", marginInUs);
    file_w("Bayer Order fmt      \t= %s ;\n", bayer_order_name);
    file_w("Binning Ratio        \t= %f ;\n", sensorCfg->bin_sum_ratio);
    file_w("Img_w                \t= %d ;pixel\n", sensorCfg->img_w);
    file_w("Img_h                \t= %d ;pixel\n", sensorCfg->img_h);
    file_w("Frame_Rate           \t= %.6f ;fps\n",
        (MDOUBLE)sensorCfg->fps / 10);

    file_w("Analog_Gain_Max      \t= %.6f ;times\n",
        (MDOUBLE)sensorCfg->max_gain / BASE_GAIN);

    file_w("Analog_Gain_Min      \t= %.6f ;times\n",
        (MDOUBLE)sensorCfg->min_gain / BASE_GAIN);

    file_w("DCG_Gain_Ratio       \t= %.6f ;times\n",
            (MDOUBLE)sensorCfg->dcg_gain_ratio / DEFAULT_DCG_RATIO);

    file_w("Ana_Gain_table_size  \t= %d ;\n", gain_table_size / 4);
    file_w("Digital_Gain_Max     \t= %.1f ;times\n",
        (MDOUBLE)dgain_max / BASE_GAIN);
    file_w("Digital_Gain_Min     \t= %.1f ;times\n",
        (MDOUBLE)dgain_min / BASE_GAIN);
    file_w("dcg_max_gain         \t= %d\n", sensorCfg->dcg_max_gain);
    file_w("dcg_min_gain         \t= %d\n", sensorCfg->dcg_min_gain);

    if ((IMGSENSOR_DCG_MODE)sensorCfg->is_dcg) {
        switch (sensorCfg->dcg_merge_mode) {
            case IMGSENSOR_DCG_COMPOSE:
                file_w("dcg_merge_mode       \t= sensor merge\n");
                break;
            case IMGSENSOR_DCG_RAW:
                file_w("dcg_merge_mode       \t= AP merge\n");
                break;
            default:
                file_w("dcg_merge_mode       \t= None\n");
                break;
        }
    }

    if (sensorCfg->is_dcg) {
        switch ((IMGSENSOR_DCG_GAIN_MODE)sensorCfg->dcg_gain_mode) {
            case IMGSENSOR_DCG_DIRECT_MODE:
                file_w("dcg_gain_mode        \t= direct mode\n");
                break;
            case IMGSENSOR_DCG_RATIO_MODE:
                file_w("dcg_gain_mode        \t= ratio mode\n");
                break;
            default:
                file_w("dcg_gain_mode        \t= none\n");
                break;
        }
    }

    file_w("Sensor_Bit_Depth     \t= %d ;bits\n", sensorCfg->bit_depth);
    file_w("OB_Pedestal          \t= %d ;\n", ob_pedestal);
    file_w("rolling_shutter      \t= %d ;\n", rolling_shutter);
    file_w("Total_sensor_mode    \t= %d ;num\n",  sensorCfg->sensor_mode_num);
    file_w("max_continous_frame  \t= %d ;frame\n\n",
        sensorCfg->max_continous_frame);

    if (sensorCfg->max_exp_line_NE == 0) {
        LOG_ERR("max_exp_line_NE is 0\n");
        ret |= MTRUE;
    }

    if (sensorCfg->exposure_num > NORMAL_EXP) {
        if (sensorCfg->max_exp_line_SE == 0) {
            LOG_ERR("max_exp_line_SE is 0\n");
            ret |= MTRUE;
        }

        if (sensorCfg->max_exp_line_NE < sensorCfg->max_exp_line_SE) {
            LOG_ERR(
                "max_exp_line_NE(%d) < max_exp_line_SE(%d)\n",
                sensorCfg->max_exp_line_NE,
                sensorCfg->max_exp_line_SE);
            ret |= MTRUE;
        }

        if (sensorCfg->exposure_num == STAG_3_EXP) {
            if (sensorCfg->max_exp_line_ME == 0) {
                LOG_ERR("max_exp_line_ME is 0\n");
                ret |= MTRUE;
            }

            if (sensorCfg->max_exp_line_NE < sensorCfg->max_exp_line_ME) {
                LOG_ERR(
                    "max_exp_line_NE(%d) < max_exp_line_ME(%d)\n",
                    sensorCfg->max_exp_line_NE,
                    sensorCfg->max_exp_line_ME);
                ret |= MTRUE;
            }

            if (sensorCfg->max_exp_line_ME < sensorCfg->max_exp_line_SE) {
                LOG_ERR(
                    "max_exp_line_ME(%d) < max_exp_line_SE(%d)\n",
                    sensorCfg->max_exp_line_ME,
                    sensorCfg->max_exp_line_SE);
                ret |= MTRUE;
            }
        }
    }

    if (sensorCfg->min_exp_line == 0) {
        LOG_ERR("min_exp_line is 0\n");
        ret |= MTRUE;
    }

    if (sensorCfg->min_exp_step == 0) {
        LOG_ERR("min_exp_step is 0\n");
        ret |= MTRUE;
    }

    if (sensorCfg->line_timeNs == 0) {
        LOG_ERR("line_timeNs is 0\n");
        ret |= MTRUE;
    }

    if (marginInUs == 0) {
        LOG_ERR("marginInUs is 0\n");
        ret |= MTRUE;
    }

    if (sensorCfg->bin_sum_ratio == 0) {
        LOG_ERR("bin_sum_ratio is 0\n");
        ret |= MTRUE;
    }

    if (sensorCfg->max_gain == 0) {
        LOG_ERR("max_gain is 0\n");
        ret |= MTRUE;
    }

    if (sensorCfg->min_gain == 0) {
        LOG_ERR("min_gain is 0\n");
        ret |= MTRUE;
    }

    if (gain_table_size == 0) {
        LOG_ERR("gain_table_size is 0\n");
        ret |= MTRUE;
    }

    if (rolling_shutter == 0) {
        LOG_ERR("rolling_shutter is 0\n");
        ret |= MTRUE;
    }

    return ret;
}

MBOOL exp_setting_checker(MDOUBLE& input_exp_us, MUINT64& input_exp_line) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    MUINT32 multiple  = 0;
    MUINT32 exp_line = 0;
    MUINT32 fix_exp_us = 0;
    MUINT64 fix_exp_line = 0;
    MDOUBLE input_exp_time = input_exp_us;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MTRUE;
    }

    if (sensorCfg->line_timeNs == 0) {
        LOG_ERR("line_timeNs is 0\n");
        return MTRUE;
    }

    if (sensorCfg->min_exp_step == 0) {
        LOG_ERR("min_exp_step is 0\n");
        return MTRUE;
    }

    exp_line = (MUINT32)(((MDOUBLE)input_exp_us * 1000) /
                                sensorCfg->line_timeNs);

    if (exp_line < sensorCfg->min_exp_line)
        exp_line = sensorCfg->min_exp_line;

    multiple = round((exp_line - sensorCfg->min_exp_line) /
                            sensorCfg->min_exp_step);

    fix_exp_line = (((MUINT64)multiple * (MUINT64)sensorCfg->min_exp_step) +
                            sensorCfg->min_exp_line);

    if (sensorCfg->fine_integ_line != 0) {
        fix_exp_line = (fix_exp_line * 1000) + sensorCfg->fine_integ_line;
    }

    input_exp_us = (MDOUBLE)ceil(fix_exp_line *
                        (MDOUBLE)sensorCfg->line_timeNs / 1000);

    if (sensorCfg->fine_integ_line != 0)
        input_exp_us /= FINE_INTEG_BASE;

    input_exp_line = fix_exp_line;

#if DRL_DEBUG_EN
    LOG_MSG(
        "exp_us %f exp_line %u multi %u fix_exp_us %f fix_exp_line %lu\n",
        input_exp_time,
        exp_line,
        multiple,
        input_exp_us,
        input_exp_line);
#endif
    return MFALSE;
}

MBOOL find_from_gain_table(MDOUBLE& gain) {
    MUINT32 gain_table_size = 0;
    MUINT32 *gain_table = NULL;
    MUINT32 sensor_command_index = 0;
    drl_sensorCfg *sensorCfg = NULL;
    NSCam::IHalSensor* pHalSensor = NULL;
    MUINT32 old_gain = 0;
    MUINT32 cur_gain = 0;
    MDOUBLE cur_err = 0.0;
    MDOUBLE old_err = 65535.0;


    sensorCfg = drl_sensorCfg::getInstance();
    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        return MTRUE;
    }

    pHalSensor = sensorCfg->pHalSensor;
    if (pHalSensor == NULL) {
        LOG_ERR("pHalSensor is NULL !\n");
        return MTRUE;
    }

    sensor_command_index = sensorCfg->sensorIndex;
    pHalSensor->sendCommand(
        sensor_command_index,
        NSCam::SENSOR_CMD_GET_ANA_GAIN_TABLE,
        (MUINTPTR)&gain_table_size,
        (MUINTPTR)&gain_table, 0);

    if (gain_table_size == 0) {
        LOG_ERR(
            "Gain table size is 0, plz check the sensor driver code\n");
        return MTRUE;
    } else {
        gain_table = new MUINT32[gain_table_size / 4];
        pHalSensor->sendCommand(
            sensor_command_index,
            NSCam::SENSOR_CMD_GET_ANA_GAIN_TABLE,
            (MUINTPTR)&gain_table_size,
            (MUINTPTR)&gain_table, 0);
        gain_table_size /= 4;
    }

    LOG_MSG("input gain = %f\n", gain);
    for (MUINT32 i = 0; i < gain_table_size; i++) {
        cur_gain = gain_table[i];
        cur_err = ((MDOUBLE)abs(cur_gain - gain)) / gain_table[i];

#if DRL_DEBUG_EN
        LOG_MSG("cur_gain = %d cur_err = %.2f%%\t, prev_err = %.2f%%\n",
                cur_gain,
                cur_err * 100,
                old_err * 100);
#endif

        if (cur_err > old_err)
            break;

        old_gain = cur_gain;
        old_err = cur_err;
    }
    if (!old_gain)
        old_gain = gain_table[0];

    gain = (MDOUBLE)old_gain;
    LOG_MSG("new gain = %f\n", gain);
    delete[] gain_table;
    return MFALSE;
}

MBOOL get_vcinfo_by_scenario(MUINT32 scenario) {
    // Reference: vendor/mediatek/proprietary/hardware/mtkcam-core/ \
    // hw/sensor/imgsensor_drv.cpp
    struct SENSOR_VC_INFO2_STRUCT vcInfo2;
    struct mtk_vcinfo_by_scenario info;
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    MUINT32 fd = 0;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is null\n");
        return MTRUE;
    }

    fd = sensorCfg->sensor_fd;
    info.scenario_id = scenario;
    info.p_vcinfo = &vcInfo2;
    ::memset(&vcInfo2, 0, sizeof(vcInfo2));

    if (::ioctl(fd, VIDIOC_MTK_G_VCINFO_BY_SCENARIO, &info) < 0) {
        LOG_ERR("VIDIOC_MTK_G_VCINFO_BY_SCENARIO failed: %s", strerror(errno));
        return MTRUE;
    }

    // prevent calling this api several times
    sensorCfg->vc_info.clear();

    for (int i = 0; i < 8; i++) {
        if (vcInfo2.vc_info[i].VC_FEATURE < VC_MAX_NUM &&
            vcInfo2.vc_info[i].VC_SIZEH_PIXEL != 0 &&
            vcInfo2.vc_info[i].VC_SIZEV != 0) {
            sensorCfg->vc_info.push_back(vcInfo2.vc_info[i]);
        }
    }

    if (sensorCfg->vc_info.size() == 0) {
        LOG_ERR("vc_info.size() is NULL");
        return MTRUE;
    }

  return MFALSE;
}

MBOOL get_check_dcg_min_gain(MUINT32& min_gain) {
    drl_sensorCfg *sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        return MTRUE;
    }

    if (!sensorCfg->is_dcg)
        return MFALSE;

    if (sensorCfg->dcg_gain_mode == IMGSENSOR_DCG_RATIO_MODE)
        min_gain = (sensorCfg->dcg_gain_ratio *
                    sensorCfg->min_gain) / DEFAULT_DCG_RATIO;

    return MFALSE;
}

MBOOL dcg_min_gain_checker(MUINT32 gain) {
    MBOOL is_gain_invalid = MTRUE;
    drl_sensorCfg *sensorCfg = drl_sensorCfg::getInstance();
    MDOUBLE gain_ratio;


    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        return MTRUE;
    }

    if (!sensorCfg->is_dcg)
        return MFALSE;

    if (sensorCfg->dcg_gain_mode != IMGSENSOR_DCG_RATIO_MODE)
        return MFALSE;

    gain_ratio = (MDOUBLE)sensorCfg->dcg_gain_ratio / DEFAULT_DCG_RATIO;

    is_gain_invalid = (gain < (gain_ratio * sensorCfg->min_gain)) ?
                            MTRUE : MFALSE;

    return is_gain_invalid;
}

MBOOL get_sensor_seninf_fd(MUINT32 sensor_idx) {
    const struct sensor_entity_info *sensor_info;
    const struct subdev_entity_info *seninf_info;
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    int fixIdx = IMGSENSOR_SENSOR_DUAL2IDX(sensor_idx);
    int sensor_fd = -1;
    int seninf_fd = -1;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is null\n");
        return MTRUE;
    }

    sensor_info = sensor_entity_get_info_by_idx(fixIdx);

    if (sensor_info == NULL) {
        LOG_ERR("sensor_entity_get_info_by_idx failed (fixIdx: %d)\n", fixIdx);
        return MTRUE;
    }

    seninf_info = get_seninf_info_by_sensor_idx(fixIdx);

    if (seninf_info == NULL) {
        LOG_ERR("get_seninf_info_by_sensor_idx failed (fixIdx: %d)\n", fixIdx);
        return MTRUE;
    }

    sensor_fd = ::open(sensor_info->devpath, O_RDWR);
    if (sensor_fd < 0) {
        LOG_ERR("get sensor fd failed (ret: %d)\n", sensor_fd);
        return MTRUE;
    }

    seninf_fd = ::open(seninf_info->devpath, O_RDWR);
    if (seninf_fd < 0) {
        LOG_ERR("get seninf_fd fd failed (ret: %d)\n", seninf_fd);
        ::close(sensor_fd);
        return MTRUE;
    }

    sensorCfg->sensor_fd = sensor_fd;
    sensorCfg->seninf_fd = seninf_fd;
    return MFALSE;
}


MBOOL get_exposure_info(void) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    NSCam::IHalSensor* pHalSensor = NULL;
    MUINT32 exposure_num = 0;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is null\n");
        return MTRUE;
    }

    for (MUINT j = 0; j < sensorCfg->vc_info.size(); j++) {
        if ((sensorCfg->vc_info.at(j).VC_FEATURE >= VC_STAGGER_NE &&
            sensorCfg->vc_info.at(j).VC_FEATURE < VC_STAGGER_MAX_NUM) ||
            (sensorCfg->vc_info.at(j).VC_FEATURE == VC_NONE))
                exposure_num++;
    }

    if (exposure_num == 0) {
        LOG_ERR("exposure_num shold not be 0, start dump vcinfo:\n");
        for (MUINT32 j = 0; j < sensorCfg->vc_info.size(); j++) {
            LOG_MSG(
               "vc[%u] vc_feature %u\t, vc %u\t DT %u\t, W*H %u*%u\t pad %u \n",
                j,
                sensorCfg->vc_info.at(j).VC_FEATURE,
                sensorCfg->vc_info.at(j).VC_ID,
                sensorCfg->vc_info.at(j).VC_DataType,
                sensorCfg->vc_info.at(j).VC_SIZEH_PIXEL,
                sensorCfg->vc_info.at(j).VC_SIZEV,
                sensorCfg->vc_info.at(j).pad);
        }
        return MTRUE;
    }

    sensorCfg->exposure_num = exposure_num;
    return MFALSE;
}

int get_seninf_debug_info(int seninf_fd,
                mtk_seninf_debug_result& seninf_debug_result) {
    int ret = MFALSE;

    if (seninf_fd == 0) {
        LOG_ERR("seninf_fd is null\n");
        return -1;
    }

    ret = ::ioctl(seninf_fd,
                  VIDIOC_MTK_G_SENINF_DEBUG_RESULT,
                  &seninf_debug_result);

    return ret;
}


MBOOL get_shutter_info_by_scenario(MUINT32 scenario) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    NSCam::IHalSensor* pHalSensor = NULL;
    MBOOL ret = MFALSE;
    MUINT32 sensorIndexDual = 0;
    MUINT32 max_exp_line_NE = 0;
    MUINT32 max_exp_line_ME = 0;
    MUINT32 max_exp_line_SE = 0;
    MUINT32 min_exp_line = 0;
    MUINT32 min_exp_step = 0;
    MINT32 fine_integ_line = 0;
    mtk_multi_exp_shutter_range shutter_info;
    MUINT32 exp_cnt = 0;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is null\n");
        return MTRUE;
    }

    pHalSensor = sensorCfg->pHalSensor;
    sensorIndexDual = sensorCfg->sensorIndex;

    if (pHalSensor == NULL) {
        LOG_ERR("pHalSensor is null\n");
        return MTRUE;
    }

    if (get_exposure_info()) {
        LOG_ERR("get_exposure_info fail\n");
        return MTRUE;
    }

    if (pHalSensor->sendCommand(
                sensorIndexDual,
                NSCam::SENSOR_CMD_GET_MIN_SHUTTER_BY_SCENARIO,
                (MUINTPTR)&scenario,
                (MUINTPTR)&min_exp_line,
                (MUINTPTR)&min_exp_step)) {
                LOG_ERR("GET_MIN_SHUTTER_BY_SCENARIO fail\n");
                ret |= MTRUE;
    }

    if (min_exp_line == 0) {
        LOG_ERR("min_exp_line return 0\n");
        ret |= MTRUE;
    }

    if (min_exp_step == 0) {
        LOG_ERR("min_exp_step return 0\n");
        ret |= MTRUE;
    }

    if (pHalSensor->sendCommand(
                sensorIndexDual,
                NSCam::SENSOR_CMD_GET_MULTI_EXP_SHUTTER_RANGE_BY_SCENARIO,
                (MUINTPTR)&scenario,
                (MUINTPTR)&exp_cnt,
                (MUINTPTR)&shutter_info)) {
                LOG_ERR("GET_MULTI_EXP_SHUTTER_RANGE_BY_SCENARIO fail\n");
                ret |= MTRUE;
    }

    switch (exp_cnt) {
        case STAG_2_EXP: {
            max_exp_line_NE = shutter_info.exposure[0].max;
            max_exp_line_SE = shutter_info.exposure[1].max;

            if (max_exp_line_NE < min_exp_line) {
                LOG_ERR("max_exp_line_NE (%d) is invaild \n",
                    max_exp_line_NE);
                ret |= MTRUE;
            }

            if (max_exp_line_SE < min_exp_line) {
                LOG_ERR("max_exp_line_SE (%d) is invaild \n",
                    max_exp_line_SE);
                ret |= MTRUE;
            }

            if (max_exp_line_NE < max_exp_line_SE) {
                LOG_ERR("max_exp_line_NE (%d) is invaild \n",
                    max_exp_line_NE);
                ret |= MTRUE;
            }
            break;
        }
        case STAG_3_EXP: {
            max_exp_line_NE = shutter_info.exposure[0].max;
            max_exp_line_ME = shutter_info.exposure[1].max;
            max_exp_line_SE = shutter_info.exposure[2].max;

            if (max_exp_line_NE < min_exp_line) {
                LOG_ERR("max_exp_line_NE (%d) is invaild \n",
                    max_exp_line_NE);
                ret |= MTRUE;
            }

            if (max_exp_line_ME < min_exp_line) {
                LOG_ERR("max_exp_line_ME (%d) is invaild \n",
                    max_exp_line_ME);
                ret |= MTRUE;
            }

            if (max_exp_line_SE < min_exp_line) {
                LOG_ERR("max_exp_line_SE (%d) is invaild \n",
                    max_exp_line_SE);
                ret |= MTRUE;
            }

            if (max_exp_line_NE < max_exp_line_SE ||
                max_exp_line_NE < max_exp_line_ME) {
                LOG_ERR("max_exp_line_NE (%d) is invaild \n",
                    max_exp_line_NE);
                ret |= MTRUE;
            }

            if (max_exp_line_ME < max_exp_line_SE) {
                LOG_ERR("max_exp_line_ME (%d) is invaild \n",
                    max_exp_line_ME);
                ret |= MTRUE;
            }
            break;
        }
        default: {
            max_exp_line_NE = shutter_info.exposure[0].max;

            if (max_exp_line_NE < min_exp_line) {
                LOG_ERR("max_exp_line_NE (%d) query invaild \n",
                    max_exp_line_NE);
                ret |= MTRUE;
            }
            break;
        }
    }

    if (pHalSensor->sendCommand(
       sensorIndexDual,
       NSCam::SENSOR_CMD_GET_FINE_INTEGRATION_LINE,
       (MUINTPTR)&scenario,
       (MUINTPTR)&fine_integ_line,
       0)) {
       LOG_ERR("SENSOR_CMD_GET_FINE_INTEGRATION_LINE fail\n");
       ret |= MTRUE;
    }

    sensorCfg->ae_exp_cnt = exp_cnt;
    sensorCfg->max_exp_line_NE = max_exp_line_NE;
    sensorCfg->max_exp_line_ME = max_exp_line_ME;
    sensorCfg->max_exp_line_SE = max_exp_line_SE;
    sensorCfg->fine_integ_line = fine_integ_line;
    sensorCfg->min_exp_line = min_exp_line;
    sensorCfg->min_exp_step = min_exp_step;

    if (sensorCfg->line_timeNs == 0) {
        LOG_ERR("line_timeNs is 0\n");
        ret |= MTRUE;
    }

    sensorCfg->max_exp_NE_in_us =
        ((MDOUBLE)sensorCfg->line_timeNs / 1000)  * max_exp_line_NE;
    sensorCfg->max_exp_ME_in_us =
        ((MDOUBLE)sensorCfg->line_timeNs / 1000)  * max_exp_line_ME;
    sensorCfg->max_exp_SE_in_us =
        ((MDOUBLE)sensorCfg->line_timeNs / 1000)  * max_exp_line_SE;

    return ret;
}

MBOOL get_gain_info_by_scenario(MUINT32 scenario) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    NSCam::IHalSensor* pHalSensor = NULL;
    MBOOL ret = MFALSE;
    MUINT32 sensorIndexDual = 0;
    MUINT32 min_gain = 0;
    MUINT32 max_gain = 0;
    MUINT32 dcg_min_gain = 0;
    MUINT32 dcg_max_gain = 0;
    MUINT32 dcg_merge_mode = 0;
    MUINT32 dcg_gain_mode = 0;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is null\n");
        return MTRUE;
    }

    pHalSensor = sensorCfg->pHalSensor;
    sensorIndexDual = sensorCfg->sensorIndex;

    if (pHalSensor == NULL) {
        LOG_ERR("pHalSensor is null\n");
        return MTRUE;
    }

    if (pHalSensor->sendCommand(
        sensorIndexDual,
        NSCam::SENSOR_CMD_GET_GAIN_RANGE_BY_SCENARIO,
        (MUINTPTR)&scenario,
        (MUINTPTR)&min_gain,
        (MUINTPTR)&max_gain)) {
        LOG_ERR("GET_GAIN_RANGE_BY_SCENARIO fail\n");
        ret |= MTRUE;
    }

    if (min_gain > max_gain) {
        LOG_ERR("Invalid value: min_gain(%u) > max_gain(%u)\n",
            min_gain, max_gain);
        ret |= MTRUE;
    }

    if (pHalSensor->sendCommand(
        sensorIndexDual,
        NSCam::SENSOR_CMD_GET_DCG_GAIN_RATIO_RANGE_BY_SCENARIO,
        (MUINTPTR)&scenario,
        (MUINTPTR)&dcg_min_gain,
        (MUINTPTR)&dcg_max_gain)) {
        LOG_ERR("SENSOR_CMD_GET_DCG_GAIN_RATIO_RANGE_BY_SCENARIO fail\n");
        ret |= MTRUE;
    }

    if (pHalSensor->sendCommand(
        sensorIndexDual,
        NSCam::SENSOR_CMD_GET_DCG_TYPE_BY_SCENARIO,
        (MUINTPTR)&scenario,
        (MUINTPTR)&dcg_merge_mode,
        (MUINTPTR)&dcg_gain_mode)) {
        LOG_ERR("SENSOR_CMD_GET_DCG_TYPE_BY_SCENARIO fail\n");
        ret |= MTRUE;
    }

    sensorCfg->is_dcg = (dcg_merge_mode == IMGSENSOR_DCG_COMPOSE ||
                         dcg_merge_mode == IMGSENSOR_DCG_RAW) ? MTRUE: MFALSE;

    sensorCfg->max_gain = max_gain;
    sensorCfg->min_gain = min_gain;
    sensorCfg->dcg_max_gain = dcg_max_gain;
    sensorCfg->dcg_min_gain = dcg_min_gain;
    sensorCfg->dcg_merge_mode = dcg_merge_mode;
    sensorCfg->dcg_gain_mode = dcg_gain_mode;
    sensorCfg->dcg_gain_ratio = dcg_min_gain;
    return ret;
}

MBOOL get_tline_info_by_scenario(MUINT32 scenario) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    NSCam::IHalSensor* pHalSensor = NULL;
    MBOOL ret = MFALSE;
    MUINT32 sensorIndexDual = 0;
    MUINT32 line_length = 0;
    MUINT32 line_time = 0;
    MUINT64 pixel_clock = 0;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is null\n");
        return MTRUE;
    }

    pHalSensor = sensorCfg->pHalSensor;
    sensorIndexDual = sensorCfg->sensorIndex;

    if (pHalSensor == NULL) {
        LOG_ERR("pHalSensor is null\n");
        return MTRUE;
    }

    if (pHalSensor->sendCommand( sensorIndexDual,
        NSCam::SENSOR_CMD_GET_FRAME_SYNC_PIXEL_LINE_NUM_BY_SCENARIO,
        (MUINTPTR)&scenario,
        (MUINTPTR)&line_length,
        0)) {
        LOG_ERR("GET_FRAME_SYNC_PIXEL_LINE_NUM_BY_SCENARIO fail\n");
        ret |= MTRUE;
    }

    if (line_length == 0) {
        LOG_ERR("Invalid value: line_length %u\n", line_length);
        ret |= MTRUE;
    }

    if (pHalSensor->sendCommand( sensorIndexDual,
        NSCam::SENSOR_CMD_GET_PIXEL_CLOCK_FREQ_BY_SCENARIO,
        (MUINTPTR)&scenario,
        (MUINTPTR)&pixel_clock,
        0)) {
        LOG_ERR("GET_FRAME_SYNC_PIXEL_LINE_NUM_BY_SCENARIO fail\n");
        ret |= MTRUE;
    }

    if (pixel_clock == 0) {
        LOG_ERR("Invalid value: pixel_clock %llu\n", pixel_clock);
        return MTRUE;
    }

    line_length = line_length & 0xFFFF;

    line_time = (MUINT32)((MUINT64)line_length * 1000000
        / (pixel_clock / 1000));

    if (line_time == 0) {
        LOG_ERR("Invalid value: line_time result is %u\n", line_time);
        ret |= MTRUE;
    }

    sensorCfg->line_timeNs = line_time;

    return ret;
}

MBOOL check_input_scenario_is_vaild(MUINT32 sensor_dev, MUINT32 scenario) {
    NSCam::IHalSensorList* const pHalSensorList = NSCam::IHalSensorList::get();
    NSCam::SensorStaticInfo sensorStaticInfo;
    char const* const szCallerName = SENSOR_CALLER_NAME;
    MUINT32 sensorIndexDual = 0;

    if (pHalSensorList == NULL)
        return MTRUE;

    pHalSensorList->searchSensors();
    MUINT32 const sensorNum = pHalSensorList->queryNumberOfSensors();
    for (MUINT32 i = 0; i < sensorNum; i++) {
        MUINT32 sensorIndexDual = pHalSensorList->querySensorDevIdx(i);
        MUINT32 sensorIndex = i;

        if (!(sensor_dev & sensorIndexDual))
            continue;

        pHalSensorList->querySensorStaticInfo(
                sensorIndexDual, &sensorStaticInfo);

        if (scenario >= sensorStaticInfo.SensorModeNum)
            return MTRUE;
    }

    return MFALSE;
}

MBOOL get_static_info_by_scenario(
                    MUINT32 scenario,
                    NSCam::IHalSensorList* const pHalSensorList) {
    MBOOL ret = MFALSE;
    MBOOL is_4cell = 0;
    MBOOL is_lbmf = 0;
    MBOOL hdr_support = 0;
    MUINT32 bit_depth = 0;
    MUINT32 hdr_type = 0;
    MUINT32 bayer_order = 0;
    MUINT32 sensor_mode_num = 0;
    MUINT32 fps = 0;
    MUINT32 bin_sum_ratio = 0;
    MUINT32 sensorIndexDual = 0;
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    NSCam::IHalSensor::ConfigParam sensor_cfg;
    NSCam::IHalSensor* pHalSensor = NULL;
    NSCam::SensorStaticInfo sensorStaticInfo;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is null\n");
        return MTRUE;
    }

    if (pHalSensorList == NULL) {
        LOG_ERR("pHalSensorList is null\n");
        return MTRUE;
    }

    pHalSensor = sensorCfg->pHalSensor;
    sensorIndexDual = sensorCfg->sensorIndex;

    if (pHalSensor == NULL) {
        LOG_ERR("pHalSensor is null\n");
        return MTRUE;
    }

    sensor_cfg.scenarioId = scenario;
    if (pHalSensor->sendCommand(
        sensorIndexDual,
        NSCam::SENSOR_CMD_GET_BINNING_TYPE,
        (MUINTPTR)&bin_sum_ratio,
        (MUINTPTR)&sensor_cfg,
        0)) {
        LOG_ERR("GET_BINNING_TYPE fail\n");
        ret |= MTRUE;
    }
    pHalSensorList->querySensorStaticInfo(
                sensorIndexDual, &sensorStaticInfo);

    if ((NSCam::SENSOR_RAW_4CELL ==
        sensorStaticInfo.mode_stats[scenario].rawFmtType)) {
        is_4cell = MTRUE;
    }

    if (pHalSensor->sendCommand(
        sensorIndexDual,
        NSCam::SENSOR_CMD_GET_DEFAULT_FRAME_RATE_BY_SCENARIO,
        (MUINTPTR)&scenario,
        (MUINTPTR)&sensorStaticInfo.mode_stats[scenario].fps,
        0)) {
        LOG_ERR("SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO fail\n");
        ret |= MTRUE;
    }
    fps = sensorStaticInfo.mode_stats[scenario].fps;

    if (fps == 0) {
        LOG_ERR("fps is NULL\n");
        ret |= MTRUE;
    }

    hdr_type = sensorStaticInfo.mode_stats[scenario].hdr_cap;

    if (hdr_type == HDR_RAW_LBMF)
        is_lbmf = MTRUE;

    if (hdr_type == HDR_RAW_STAGGER)
        hdr_support = MTRUE;

    if (pHalSensor->sendCommand(
        sensorIndexDual,
        NSCam::SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
        (MUINTPTR)&scenario,
        (MUINTPTR)&sensorStaticInfo.mode_stats[scenario].cropInfo,
        0)) {
        LOG_ERR("SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO fail\n");
        ret |= MTRUE;
    }

    bayer_order = sensorStaticInfo.mode_stats[scenario].sensorFormatOrder;
    sensor_mode_num = sensorStaticInfo.SensorModeNum;

    switch (sensorStaticInfo.mode_stats[scenario].rawSensorBit) {
        case NSCam::RAW_SENSOR_8BIT:   bit_depth = 8;  break;
        case NSCam::RAW_SENSOR_10BIT:  bit_depth = 10; break;
        case NSCam::RAW_SENSOR_12BIT:  bit_depth = 12; break;
        case NSCam::RAW_SENSOR_14BIT:  bit_depth = 14; break;
        default: {
            LOG_ERR("Err sen raw fmt(%d) err\n",
                sensorStaticInfo.mode_stats[scenario].rawSensorBit);
            ret |= MTRUE;
            break;
        }
    }

    sensorCfg->is_lbmf = is_lbmf;
    sensorCfg->is_4cell = is_4cell;
    sensorCfg->hdr_type = hdr_type;
    sensorCfg->hdr_support = hdr_support;
    sensorCfg->fps = fps;
    sensorCfg->bit_depth = bit_depth;
    sensorCfg->bayer_order = bayer_order;
    sensorCfg->bin_sum_ratio = (bin_sum_ratio >= 1000)?
        (MDOUBLE)bin_sum_ratio / 1000: (MDOUBLE)bin_sum_ratio;
    sensorCfg->sensor_mode_num = sensor_mode_num;

    return ret;
}

MBOOL get_img_resolution_by_scenario(MUINT32 scenario) {
    MBOOL ret = MFALSE;
    MBOOL target_size = MFALSE;
    MUINT32 img_w = 0;
    MUINT32 img_h = 0;
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is null\n");
        return MTRUE;
    }

    if (!sensorCfg->vc_info.size()) {
        if (get_vcinfo_by_scenario(scenario)) {
            LOG_ERR("get_vcinfo fail\n");
            return MTRUE;
        }
    }

    for (MUINT j = 0; j < sensorCfg->vc_info.size(); j++) {
        SINGLE_VC_INFO2 vc = sensorCfg->vc_info.at(j);

        if (!is_valid_data_type(vc.VC_FEATURE))
            continue;

        if (!target_size) {
            img_w = vc.VC_SIZEH_PIXEL;
            img_h = vc.VC_SIZEV;
            target_size = MTRUE;
        }

        if (img_w != vc.VC_SIZEH_PIXEL || img_h != vc.VC_SIZEV) {
            LOG_ERR("img size mismatch at vc[%u], w * h: %u*%u\n",
                    j, vc.VC_SIZEH_PIXEL, vc.VC_SIZEV);
            return MTRUE;
        }

        LOG_MSG(
            "vc[%u] vc_feature %u\t, vc %u\t DT %u\t, W*H %u*%u\t pad %u \n",
             j,
             vc.VC_FEATURE,
             vc.VC_ID,
             vc.VC_DataType,
             vc.VC_SIZEH_PIXEL,
             vc.VC_SIZEV,
             vc.pad);
    }

    if (img_w == 0) {
        LOG_ERR("img_w is NULL\n");
        ret |= MTRUE;
    }


    if (img_h == 0) {
        LOG_ERR("img_h is NULL\n");
        ret |= MTRUE;
    }

    sensorCfg->img_w = img_w;
    sensorCfg->img_h = img_h;
    return MFALSE;
}

MBOOL bayerOrder_to_string(MUINT32 const bayerOrder, char* bayername) {
    MBOOL ret = MFALSE;
    if (bayername == NULL)
        return MTRUE;

    switch (bayerOrder) {
    case NSCam::SENSOR_FORMAT_ORDER_RAW_R:
        if (snprintf(bayername, PORT_NAME_SIZE, "R") < 0) {
            LOG_ERR("snprintf compose pad_name failed\n");
        }
        break;
    case NSCam::SENSOR_FORMAT_ORDER_RAW_Gr:
        if (snprintf(bayername, PORT_NAME_SIZE, "GR") < 0) {
            LOG_ERR("snprintf compose pad_name failed\n");
            ret |= MTRUE;
        }
        break;
    case NSCam::SENSOR_FORMAT_ORDER_RAW_Gb:
        if (snprintf(bayername, PORT_NAME_SIZE, "GB") < 0) {
            LOG_ERR("snprintf compose pad_name failed\n");
            ret |= MTRUE;
        }
        break;
    case NSCam::SENSOR_FORMAT_ORDER_RAW_B:
        if (snprintf(bayername, PORT_NAME_SIZE, "B") < 0) {
            LOG_ERR("snprintf compose pad_name failed\n");
            ret |= MTRUE;
        }
        break;
    default:
        LOG_ERR("bayerOrder(%u) is invalid\n", bayerOrder);
        ret |= MTRUE;
        break;
    }
    return ret;
}

MBOOL vc_to_pad_name(MUINT16 const vc_feature,
                     MUINT32 const total_exp,
                     char* pad_name) {
    MBOOL ret = MFALSE;
    char _pad_name[256];
    MUINT32 exp_tpye = 0;

    _pad_name[0] = '\0';

    if (pad_name == NULL)
        return MTRUE;

    if (vc_to_exp_type(vc_feature, total_exp, exp_tpye)) {
        LOG_ERR("vc_to_exp_type failed\n");
        return MTRUE;
    }

    switch (exp_tpye) {
    case NE:
        if (snprintf(_pad_name, sizeof(_pad_name), "NE") < 0) {
            LOG_ERR("snprintf compose pad_name failed\n");
        }
        break;
    case ME:
        if (snprintf(_pad_name, sizeof(_pad_name), "ME") < 0) {
            LOG_ERR("snprintf compose pad_name failed\n");
            ret |= MTRUE;
        }
        break;
    case SE:
        if (snprintf(_pad_name, sizeof(_pad_name), "SE") < 0) {
            LOG_ERR("snprintf compose pad_name failed\n");
            ret |= MTRUE;
        }
        break;
    default:
        LOG_ERR("exp_tpye(%u) is invalid\n", exp_tpye);
        ret |= MTRUE;
        break;
    }

    // add append type info for WHITE data
    if (vc_feature >= VC_RAW_NE_W_DATA &&
        vc_feature <= VC_RAW_SE_W_DATA) {
        if (snprintf(pad_name, PORT_NAME_SIZE, "%s_W", _pad_name) < 0) {
            LOG_ERR("snprintf compose pad_name failed\n");
            ret |= MTRUE;
        }
    }

    // add append type info for RAW data
    if ((vc_feature >= VC_STAGGER_NE &&
         vc_feature <= VC_STAGGER_SE) ||
        (vc_feature == VC_NONE)) {
        if (snprintf(pad_name, PORT_NAME_SIZE, "%s_R", _pad_name) < 0) {
            LOG_ERR("snprintf compose pad_name failed\n");
            ret |= MTRUE;
        }
    }

    return ret;
}

MBOOL sensor_stress_test(void) {
    MBOOL ret = MFALSE;

    return ret;
}

MBOOL is_valid_data_type(MUINT16 const vc_feature) {
#define TARGE_LIST_MAX 7
    MUINT32 const white_list[TARGE_LIST_MAX] = {
            VC_NONE,
            VC_STAGGER_NE,
            VC_STAGGER_ME,
            VC_STAGGER_SE,
            VC_RAW_NE_W_DATA,
            VC_RAW_ME_W_DATA,
            VC_RAW_SE_W_DATA,
        };

    for (MUINT16 i = 0; i < TARGE_LIST_MAX; i++) {
        if (vc_feature == white_list[i])
            return MTRUE;
    }

    return MFALSE;
}

MBOOL vc_to_exp_type(MUINT16 const vc_feature,
                     MUINT32 const total_exp,
                     MUINT32& exp_type) {
    MBOOL ret = MFALSE;

    switch (vc_feature) {
    case VC_NONE:
    case VC_RAW_NE_W_DATA:
    case VC_STAGGER_NE:
        exp_type = NE;
        break;
    case VC_RAW_ME_W_DATA:
    case VC_STAGGER_ME:
        switch (total_exp) {
        case STAG_2_EXP:
            exp_type = SE;
            break;
        case STAG_3_EXP:
            exp_type = ME;
            break;
        default:
            LOG_ERR("total_exp (%u) is invalid\n", total_exp);
            ret |= MTRUE;
            break;
        }
        break;
    case VC_RAW_SE_W_DATA:
    case VC_STAGGER_SE:
        exp_type = SE;
        break;
    default:
        LOG_ERR("vc_feature(%u) is invalid\n", vc_feature);
        ret |= MTRUE;
        break;
    }

    return ret;
}

static MBOOL vc_to_cahnnelId(MUINT16 const vc_feature, MUINT32& channel_id) {
    if (!is_valid_data_type(vc_feature))
     return MTRUE;

    switch (vc_feature) {
        case VC_NONE:
        case VC_STAGGER_NE:
            channel_id = CHANNEL_ID_IMG0;
            break;
        case VC_STAGGER_ME:
            channel_id = CHANNEL_ID_IMG1;
            break;
        case VC_STAGGER_SE:
            channel_id = CHANNEL_ID_IMG2;
            break;
        case VC_RAW_NE_W_DATA:
            channel_id = CHANNEL_ID_RAW_W0;
            break;
        case VC_RAW_ME_W_DATA:
            channel_id = CHANNEL_ID_RAW_W1;
            break;
        case VC_RAW_SE_W_DATA:
            channel_id = CHANNEL_ID_RAW_W2;
            break;
        default:
            LOG_ERR("vc_feature (%u) is invaild\n", vc_feature);
            return MTRUE;
    }
    return MFALSE;
}

static MBOOL config_shutter_gain(
        struct ExposureTable (&exp_table)[MAX_EXPOSURE_NUM],
        MUINT32 frame_id) {
    drl_sensorCfg *sensorCfg = drl_sensorCfg::getInstance();
    MBOOL ret = MFALSE;

    if (sensorCfg == NULL) {
        LOG_ERR("drl_sensorCfg::getInstance fail\n");
        return MTRUE;
    }

    exp_table[L_EXPOSURE].shutter =
                (MUINT64)sensorCfg->setting_list.at(frame_id).exp_line_NE;

    exp_table[L_EXPOSURE].gain =
        (MUINT32)sensorCfg->setting_list.at(frame_id).a_gain_NE;

    switch ((EXP_MODE)sensorCfg->ae_exp_cnt) {
        case STAG_3_EXP:
            exp_table[M_EXPOSURE].shutter =
                (MUINT64)sensorCfg->setting_list.at(frame_id).exp_line_ME;

            exp_table[M_EXPOSURE].gain =
                (MUINT32)sensorCfg->setting_list.at(frame_id).a_gain_ME;

            exp_table[S_EXPOSURE].shutter =
                (MUINT64)sensorCfg->setting_list.at(frame_id).exp_line_SE;

            exp_table[S_EXPOSURE].gain =
                (MUINT32)sensorCfg->setting_list.at(frame_id).a_gain_SE;
            break;

        case STAG_2_EXP:
            exp_table[M_EXPOSURE].shutter =
                (MUINT64)sensorCfg->setting_list.at(frame_id).exp_line_SE;

            exp_table[M_EXPOSURE].gain =
                (MUINT32)sensorCfg->setting_list.at(frame_id).a_gain_SE;
            break;

        case NORMAL_EXP:
            break;

        default:
            LOG_ERR("sensorCfg->exposure_num is invalid\n");
            ret |= MTRUE;
            break;
    }
    return ret;
}

MBOOL get_tsrec_timestamp(MINT32 seninf_fd, MINT32 sensor_idx, MINT64 *ts[4]) {
    MUINT32 ret = MFALSE;

    if (seninf_fd < 0) {
        LOG_ERR("seninf_fd is invalid\n");
        return MTRUE;
    }

    struct mtk_tsrec_timestamp_by_sensor_id info;
    info.sensor_idx = sensor_idx;

    if (ioctl(seninf_fd, VIDIOC_MTK_G_TSREC_TIMESTAMP, &info)) {
        LOG_ERR("VIDIOC_MTK_G_TSREC_TIMESTAMP is failed\n");
        ret |= MTRUE;
    }

    memcpy(ts, &(info.ts_us), sizeof(info.ts_us));
    return ret;
}

MBOOL get_sensor_default_maxframerate(
        MINT32 sensorfd, MINT32 scenario,  MINT32 *fps) {
    MUINT32 ret = MFALSE;

    if (sensorfd < 0) {
        LOG_ERR("sensorfd is invalid\n");
        return MTRUE;
    }

    struct mtk_fps_by_scenario info;
    info.scenario_id = scenario;
    ret = ::ioctl(sensorfd, VIDIOC_MTK_G_DEF_FPS_BY_SCENARIO, &info);
    *fps = info.fps;

    return ret;
}

MBOOL set_sensor_profile_en(MINT32 sensorfd, MBOOL en) {
    MUINT32 ret = MFALSE;

    if (sensorfd < 0) {
        LOG_ERR("sensorfd is invalid\n");
        return MTRUE;
    }

    if (ioctl(sensorfd, VIDIOC_MTK_S_SENSOR_PROFILE_EN, &en)) {
        LOG_ERR("VIDIOC_MTK_S_SENSOR_PROFILE_EN is failed\n");
        ret |= MTRUE;
    }

    return ret;
}

MBOOL set_isp_clk_ctrl_flow_en(MINT32 seninf_fd, MBOOL en) {
    if (seninf_fd < 0) {
        LOG_ERR("seninf_fd is invalid\n");
        return MTRUE;
    }

    if (ioctl(seninf_fd, VIDIOC_MTK_S_UPDATE_ISP_EN, &en)) {
        LOG_ERR("VIDIOC_MTK_S_UPDATE_ISP_EN is failed\n");
        return MTRUE;
    }

    return MFALSE;
}

MBOOL set_lbmf_ae_delay_en(MINT32 sensorfd, MBOOL en) {
    if (sensorfd < 0) {
        LOG_ERR("sensorfd is invalid\n");
        return MTRUE;
    }

    if (ioctl(sensorfd, VIDIOC_MTK_S_SENTEST_LBMF_DELAY_DO_AE_EN, &en)) {
        LOG_ERR("VIDIOC_MTK_S_UPDATE_ISP_EN is failed\n");
        return MTRUE;
    }

    return MFALSE;
}

MBOOL set_single_raw_streaming_en(MINT32 seninf_fd, MBOOL en) {
    if (seninf_fd < 0) {
        LOG_ERR("seninf_fd is invalid\n");
        return MTRUE;
    }

    if (ioctl(seninf_fd, VIDIOC_MTK_S_TEST_STREAM_RAW0_EN, &en)) {
        LOG_ERR("VIDIOC_MTK_S_TEST_STREAM_RAW0_EN is failed\n");
        return MTRUE;
    }

    return MFALSE;
}

MBOOL get_sensor_profile(MINT32 sensorfd,
            mtk_sensor_profile& sensor_profile) {
    MBOOL ret = MFALSE;

    if (sensorfd < 0) {
        LOG_ERR("sensorfd is invalid\n");
        return MTRUE;
    }

    if (ioctl(sensorfd, VIDIOC_MTK_G_SENSOR_PROFILE, &sensor_profile)) {
        LOG_ERR("VIDIOC_MTK_G_SENSOR_PROFILE is failed\n");
        ret |= MTRUE;
    }

    return ret;
}

MDOUBLE get_i2c_expected_time(MUINT32 trans_num) {
    MUINT16 const start_transmit_bit = 28;
    MUINT16 const end_transmit_bit = 1;
    MUINT16 const i2c_speed = 1000;  // khz
    MUINT16 const trans_data_byte = 2;
    MUINT16 const trans_data_symbol_bit = 9;
    MUINT32 trans_bits;
    MDOUBLE i2c_expected_time_ms;

    trans_bits = start_transmit_bit +
        (trans_data_symbol_bit * trans_data_byte) + end_transmit_bit;

    i2c_expected_time_ms =
        ((MDOUBLE)trans_bits * (trans_num) / 2) / i2c_speed;

    return i2c_expected_time_ms;
}

MBOOL s_streamon(int sensor_idx, int& seninf_fd, MUINT32 test_id) {
    __u32 cid;
    struct v4l2_query_ext_ctrl query_ext_ctrl;
    const struct sensor_entity_info *sensor_info;
    const struct subdev_entity_info *seninf_info;

    sensor_info = sensor_entity_get_info_by_idx(sensor_idx);
    if (sensor_info == NULL) {
      LOG_ERR("sensor_entity_get_info_by_idx failed\n");
      return MTRUE;
    }

    seninf_info = get_seninf_info_by_sensor_idx(sensor_idx);
    if (seninf_info == NULL) {
      LOG_ERR("get_seninf failed\n");
      return MTRUE;
    }

    seninf_fd = ::open(seninf_info->devpath, O_RDWR);
    if (seninf_fd < 0) {
        LOG_ERR("open %s failed\n", seninf_info->devpath);
        return MTRUE;
    }

    /* Disable link to release info from driver */
    sensor_info->links[0].flags &= ~MEDIA_LNK_FL_ENABLED;
    if (sensor_entity_setup_link(&sensor_info->links[0])) {
      LOG_ERR("sensor_entity_setup_link return failed\n");
      return MTRUE;
    }

    /* Enable link*/
    sensor_info->links[0].flags |= MEDIA_LNK_FL_ENABLED;
    if (sensor_entity_setup_link(&sensor_info->links[0])) {
      LOG_ERR("sensor_entity_setup_link return failed\n");
      return MTRUE;
    }

    if (test_id == TEST_001) {
        if (set_single_raw_streaming_en(seninf_fd , MTRUE)) {
            LOG_ERR("set_single_raw_streaming_en failed\n");
            ::close(seninf_fd);
            return MTRUE;
        }
    }

    if (set_isp_clk_ctrl_flow_en(seninf_fd, MTRUE)) {
        LOG_ERR("set_isp_clk_ctrl_flow_en fail\n");
        return MTRUE;
    }

    if (query_ext_ctrl_by_name(seninf_fd, "test_streamon", &query_ext_ctrl)) {
      LOG_ERR("query_ext_ctrl_by_name return failed\n");
      return MTRUE;
    }

    cid = query_ext_ctrl.id;
    if (set_ext_ctrls(seninf_fd, cid, true)) {
      LOG_ERR("set_ext_ctrls return failed\n");
      ::close(seninf_fd);
      return MTRUE;
    }

    if (seninf_info == NULL) {
        LOG_ERR("seninf_info is NULL\n");
        return MTRUE;
    }

    if (seninf_info == NULL) {
        LOG_ERR("seninf_info is NULL\n");
        return MTRUE;
    }

    LOG_MSG("sensor: idx=%d devpath=%s drvname=%s\n",
            sensor_info->idx, sensor_info->devpath, sensor_info->drv_info.name);
    LOG_MSG("seninf: devpath=%s cid=0x%x en=%d\n",
            seninf_info->devpath, cid, true);
    return MFALSE;
}

MBOOL dump_pure_raw(const sal_config& config,
                     drl_case_deq_ops deq_ops,
                     drl_case_enq_ops enq_ops,
                     std::vector<mean_list_struct>& raw_mean_table) {
    drl_sensorCfg *sensorCfg = drl_sensorCfg::getInstance();
    MBOOL ret = MFALSE;
    MGR_SAL* pTEST1 = new MGR_SAL();
    MUINT32 default_shutter;
    MUINT32 default_gain;
    __u32 cid = 0;

    if (pTEST1 == NULL) {
        LOG_ERR("pTEST1 faill\n");
        return MTRUE;
    }

    if (sensorCfg == NULL) {
        LOG_ERR("drl_sensorCfg::getInstance fail\n");
        return MTRUE;
    }

    pTEST1->timer_clear = false;
    pTEST1->test_is_running = true;
    LOG_MSG("SingleStreamWithSensor1+\n");

    std::thread main([=, &ret, &raw_mean_table]() {
        std::vector<struct SALVideoNodeInfo> streamInfos;
        std::vector<std::pair<MUINT16, ChannelId>> stream_table;
        struct ExposureTable exp_table[MAX_EXPOSURE_NUM];
        MUINT32 sal_fps = 0;

        PipeDepolymemt* pPipe1 = new PipeDepolymemt(config.pipeId);

        for (MUINT32 i = 0; i < sensorCfg->vc_info.size(); i++) {
            MUINT32 channel_id = 0;
            struct SALVideoNodeInfo imgoInfo;
            mean_list_struct mean_list;

            if (!is_valid_data_type(sensorCfg->vc_info.at(i).VC_FEATURE))
                continue;

            if (vc_to_cahnnelId(
                sensorCfg->vc_info.at(i).VC_FEATURE, channel_id)) {
                LOG_ERR("vc_to_cahnnelId fail\n");
                ret |= MTRUE;
                continue;
            }

            imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
            imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
            imgoInfo.width = config.width;
            imgoInfo.height = config.height;
            imgoInfo.stride = 0;
            imgoInfo.sizeimage = config.width * config.height;
            imgoInfo.pixelformat = config.pixelformate;
            imgoInfo.request_fd = 0;
            imgoInfo.subdevId = 0;
            imgoInfo.channelId = (ChannelId)channel_id;

            streamInfos.push_back(imgoInfo);
            stream_table.push_back(std::make_pair(
                    sensorCfg->vc_info.at(i).VC_FEATURE,
                    (ChannelId)channel_id));

            mean_list.vc_feature = sensorCfg->vc_info.at(i).VC_FEATURE;
            raw_mean_table.push_back(mean_list);

            LOG_MSG("pad %u config done \n", sensorCfg->vc_info.at(i).pad);
        }

        pTEST1->Int(1);  // do one time only
        pTEST1->mSensorMode = NORMAL;
        pTEST1->m_num_buffers = SAL_BUF_NUM;
        pTEST1->m_capture_num = config.dump_num;
        pTEST1->hasdumpbuf = 0;

        pPipe1->sensorInfo.id = config.pipe_sensorid;
        pPipe1->sensorInfo.size.w = config.width;
        pPipe1->sensorInfo.size.h = config.height;
        pPipe1->sensorInfo.sensorMode = NORMAL;
        pPipe1->sensorInfo.sensorScenario = config.scenario;

        pTEST1->ConfigPipe(pPipe1, streamInfos);
        pTEST1->ConfigSensor(pPipe1);

        pTEST1->InitIon();
        pTEST1->ConfigStreamBuffer(pPipe1);
        pTEST1->AllocateStreamBuffers(pPipe1);
        pTEST1->SetupStreamBuffer(pPipe1);
        pTEST1->AllocateRequestFDs();
        pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

        sal_fps = (sensorCfg->fps > SAL_MAX_SUPPORT_FPS) ?
                        SAL_MAX_SUPPORT_FPS : sensorCfg->fps;

        if (set_ext_ctrls(sensorCfg->sensor_fd,
            V4L2_CID_MTK_MAX_FPS, sal_fps)) {
            LOG_ERR("set_ext_ctrls fail with cid %u, fps %u\n",
                    V4L2_CID_MTK_MAX_FPS, sal_fps);
            ret |= MTRUE;
        }

        LOG_MSG("sal_fps %u\n", sal_fps);


        if (sensorCfg->setting_list.size() > 0) {
            if (config_shutter_gain(exp_table, 0)) {
                LOG_ERR("config_shutter_gain fail\n");
                ret |= MTRUE;
            }

            pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                                exp_table, IMMEDIATEMODE);

            LOG_MSG(
                   "[Frame/Total %d/%d] [Exp(line)] %d %d %d [Gain] %d %d %d\n",
                   0,
                   pTEST1->m_capture_num,
                   exp_table[L_EXPOSURE].shutter,
                   exp_table[M_EXPOSURE].shutter,
                   exp_table[S_EXPOSURE].shutter,
                   exp_table[L_EXPOSURE].gain,
                   exp_table[M_EXPOSURE].gain,
                   exp_table[S_EXPOSURE].gain);
        }


        pTEST1->StreamOn(pPipe1);

        for (int i = 1; i < pTEST1->m_num_buffers; i++) {
            if (i < sensorCfg->setting_list.size()) {
                if (config_shutter_gain(exp_table, i)) {
                    LOG_ERR("config_shutter_gain fail\n");
                    ret |= MTRUE;
                }

                pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                                    exp_table, NORMALMODE);
                pTEST1->QueBuf(pPipe1);
                pTEST1->QueueRequestFD();

                LOG_MSG(
                   "[Frame/Total %d/%d] [Exp(line)] %d %d %d [Gain] %d %d %d\n",
                   0,
                   pTEST1->m_capture_num,
                   exp_table[L_EXPOSURE].shutter,
                   exp_table[M_EXPOSURE].shutter,
                   exp_table[S_EXPOSURE].shutter,
                   exp_table[L_EXPOSURE].gain,
                   exp_table[M_EXPOSURE].gain,
                   exp_table[S_EXPOSURE].gain);
            }
        }

        std::thread capture([=, &ret, &raw_mean_table]() {
            MUINT32 img_id = 0;


            while (pTEST1->test_is_running ||
                (pTEST1->enqueued_request_num > 0)) {
                if (pTEST1->enqueued_request_num > 0) {
                    buf_pair_vec idx_vec;
                    void* vaddr;
                    idx_vec = pTEST1->DeqBuf(pPipe1);
                    if (idx_vec.size() != 0) {
                        for (MUINT32 i = 0; i < streamInfos.size(); i++) {
                            vaddr = pTEST1->GetBufVa(pPipe1, idx_vec,
                                          streamInfos.at(i).channelId);
                            if (vaddr != NULL) {
                                MUINT32 ret_ = MFALSE;
                                deq_ops_param param;

                                param.frame_idx = img_id;
                                param.addr = vaddr;
                                param.config = config;
                                param.vc_feature = stream_table.at(i).first;
                                LOG_MSG("vaddr:%p\, vc_feature %u\n",
                                        vaddr, param.vc_feature);

                                deq_ops(param, &raw_mean_table.at(i), &ret_);

                                ret |= ret_;
                            }
                        }
                        img_id++;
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
                LOG_MSG("waiting available request_fd..\n");
                usleep(3000);
            }

            if (i < sensorCfg->setting_list.size()) {
                if (config_shutter_gain(exp_table, i)) {
                    LOG_ERR("config_shutter_gain fail\n");
                    ret |= MTRUE;
                }

                pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                                    exp_table, NORMALMODE);
                pTEST1->QueBuf(pPipe1);
                pTEST1->QueueRequestFD();

                LOG_MSG(
                   "[Frame/Total %d/%d] [Exp(line)] %d %d %d [Gain] %d %d %d\n",
                   0,
                   pTEST1->m_capture_num,
                   exp_table[L_EXPOSURE].shutter,
                   exp_table[M_EXPOSURE].shutter,
                   exp_table[S_EXPOSURE].shutter,
                   exp_table[L_EXPOSURE].gain,
                   exp_table[M_EXPOSURE].gain,
                   exp_table[S_EXPOSURE].gain);
            }
        }

        LOG_MSG("[test]End loop\n");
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
    });

    main.join();
    pTEST1->SetTimerTimeout(1200);
    delete pTEST1;
    return ret;
}

MBOOL free_sensor_cfg_resoure(drl_sensorCfg *sensorCfg) {
    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        return MTRUE;
    }

    if (set_isp_clk_ctrl_flow_en(sensorCfg->seninf_fd, false))
        LOG_ERR("set_isp_clk_ctrl_flow_en failed !\n");

    if (set_lbmf_ae_delay_en(sensorCfg->sensor_fd, false))
        LOG_ERR("sensorCfg getInstance failed !\n");

    if (sensorCfg->sensor_fd >= 0)
        ::close(sensorCfg->sensor_fd);

    if (sensorCfg->seninf_fd >= 0)
        ::close(sensorCfg->seninf_fd);

    return MFALSE;
}

MBOOL set_advance_control_by_scenario(void) {
    drl_sensorCfg *sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        return MTRUE;
    }

#if SE_AE_DELAY_EN
    if (sensorCfg->is_lbmf) {
        if (set_lbmf_ae_delay_en(sensorCfg->sensor_fd, MTRUE)) {
            LOG_ERR("sensorCfg getInstance failed !\n");
            return MTRUE;
        }
    }
#endif
    return MFALSE;
}

MBOOL calcluate_raw_mean(MVOID *buffer_addr, mean_list_struct *mean_list) {
    drl_sensorCfg *sensorCfg = drl_sensorCfg::getInstance();
    struct roi_cal_cfg roi_cfg;
    const MUINT32 roi_ratio = 10;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        return MTRUE;
    }

    roi_cfg.buffer_addr = buffer_addr;
    roi_cfg.is_4cell = sensorCfg->is_4cell;
    roi_cfg.roi_x = sensorCfg->img_w / roi_ratio;
    roi_cfg.roi_y = sensorCfg->img_h / roi_ratio;
    roi_cfg.pos_x = (sensorCfg->img_w - roi_cfg.roi_x) / 2;
    roi_cfg.pos_y = (sensorCfg->img_h - roi_cfg.roi_y) / 2;
    roi_cfg.img_w = sensorCfg->img_w;
    roi_cfg.img_h = sensorCfg->img_h;
    roi_cfg.bayer_order = sensorCfg->bayer_order;

    if (get_roi_mean(roi_cfg, mean_list)) {
        LOG_ERR("get_roi_mean return failed !\n");
        return MTRUE;
    }

    return MFALSE;
}

MBOOL get_roi_mean(roi_cal_cfg cfg, mean_list_struct *mean_list) {
    MUINT32 ret = MFALSE;
    MUINT64 SUM_Channel_1 = 0;
    MUINT64 SUM_Channel_2 = 0;
    MUINT64 SUM_Channel_3 = 0;
    MUINT64 SUM_Channel_4 = 0;
    MUINT64 counter_1 = 0;
    MUINT64 counter_2 = 0;
    MUINT64 counter_3 = 0;
    MUINT64 counter_4 = 0;
    MDOUBLE max_val = 0.0;
    MDOUBLE min_val = 0.0;
    frame_data frame_mean;
    MUINT32 bayer_pattern_w;
    MUINT32 channel_width;
    MUINT32 normalize_ratio = 0;
    MUINT16 *buffer = reinterpret_cast<MUINT16*>(cfg.buffer_addr);
    drl_sensorCfg *sensorCfg = drl_sensorCfg::getInstance();

    if (buffer == NULL) {
        LOG_ERR("buffer addr is NULL\n");
        return MTRUE;
    }

    if (mean_list == NULL) {
        LOG_ERR("mean_list is NULL\n");
        return MTRUE;
    }

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        return MTRUE;
    }

    normalize_ratio = sensorCfg->bit_depth - DEFAULT_BIT_DEPTH;
    normalize_ratio = pow(normalize_ratio, 2);

    /**************************************************************************
      * bayer_pattern_w illustrated the width size of an bayer filer
            for 4 cell is  bayer the size is 4  (R R GR GR)
            for normal bayer, the size is 2 (R GR)

      *channel_width illusturated the width of a color in a bayer pattern
            for 4 cell is  bayer the size is 2  (R R)
            for normal bayer, the size is 1 (R)
    ***************************************************************************/
    bayer_pattern_w = (cfg.is_4cell) ? 4 : 2;
    channel_width = bayer_pattern_w / 2;

#if DRL_DEBUG_EN
    LOG_MSG("bayer_pattern_w %u, channel_width %d\n",
        bayer_pattern_w, channel_width);
#endif

    /* relocate the first color pixel to align the bayer order */
    for (MUINT32 i = 0; i < cfg.pos_x % bayer_pattern_w; i ++)
        cfg.pos_x++;

    for (MUINT32 i = 0; i < cfg.pos_y % bayer_pattern_w; i ++)
        cfg.pos_y++;

    for (MUINT32 i = 0; i < cfg.roi_x % bayer_pattern_w; i ++)
        cfg.roi_x++;

    for (MUINT32 i = 0; i < cfg.roi_y % bayer_pattern_w; i ++)
        cfg.roi_y++;


    /* start accumlating the mean of each color channel */
    for (MUINT32 x = cfg.pos_x; x < (cfg.pos_x + cfg.roi_x); x++) {
        for (MUINT32 y = cfg.pos_y; y < (cfg.pos_y + cfg.roi_y); y++) {
            if ((x % bayer_pattern_w < channel_width) &&
                 y % bayer_pattern_w < channel_width) {
                SUM_Channel_1 += buffer[x + (y * cfg.img_w)];
                counter_1++;

            } else if ((x % bayer_pattern_w >= channel_width) &&
                        y % bayer_pattern_w < channel_width) {
                SUM_Channel_2 += buffer[x + (y * cfg.img_w)];
                counter_2++;

            } else if ((x % bayer_pattern_w < channel_width) &&
                        y % bayer_pattern_w >= channel_width) {
                SUM_Channel_3 += buffer[x + (y * cfg.img_w)];
                counter_3++;

            } else if ((x % bayer_pattern_w >= channel_width) &&
                        y % bayer_pattern_w >= channel_width) {
                SUM_Channel_4 += buffer[x + (y * cfg.img_w)];
                counter_4++;
            }
        }
    }

    if (counter_4 != counter_1 ||
        counter_3 != counter_1 ||
        counter_2 != counter_1) {
        LOG_ERR("all counter should be same amount\n");
        LOG_ERR("counter1 %lu, counter2 %lu, counter3 %lu, counter4 %lu\n",
            counter_1, counter_2, counter_3, counter_4);
        ret |= MTRUE;
    }

    if (counter_1 == 0 || counter_2 == 0 || counter_4 == 0 || counter_3 == 0) {
        LOG_ERR("detected zero divition\n");
        LOG_ERR("counter1 %lu, counter2 %lu, counter3 %lu, counter4 %lu\n",
            counter_1, counter_2, counter_3, counter_4);
        return MTRUE;
    }



    switch (cfg.bayer_order) {
        case NSCam::SENSOR_FORMAT_ORDER_RAW_B: {
            frame_mean.pixel.R  = ((MDOUBLE)SUM_Channel_4 / counter_4);
            frame_mean.pixel.GR = ((MDOUBLE)SUM_Channel_3 / counter_3);
            frame_mean.pixel.GB = ((MDOUBLE)SUM_Channel_2 / counter_2);
            frame_mean.pixel.B  = ((MDOUBLE)SUM_Channel_1 / counter_1);
            break;
        }
        case NSCam::SENSOR_FORMAT_ORDER_RAW_Gb: {
            frame_mean.pixel.R  = ((MDOUBLE)SUM_Channel_3 / counter_3);
            frame_mean.pixel.GR = ((MDOUBLE)SUM_Channel_4 / counter_4);
            frame_mean.pixel.GB = ((MDOUBLE)SUM_Channel_1 / counter_1);
            frame_mean.pixel.B  = ((MDOUBLE)SUM_Channel_2 / counter_2);
            break;
        }
        case NSCam::SENSOR_FORMAT_ORDER_RAW_Gr: {
            frame_mean.pixel.R  = ((MDOUBLE)SUM_Channel_2 / counter_2);
            frame_mean.pixel.GR = ((MDOUBLE)SUM_Channel_1 / counter_1);
            frame_mean.pixel.GB = ((MDOUBLE)SUM_Channel_4 / counter_4);
            frame_mean.pixel.B  = ((MDOUBLE)SUM_Channel_3 / counter_3);
            break;
        }
        case NSCam::SENSOR_FORMAT_ORDER_RAW_R: {
            frame_mean.pixel.R  = ((MDOUBLE)SUM_Channel_1 / counter_1);
            frame_mean.pixel.GR = ((MDOUBLE)SUM_Channel_2 / counter_2);
            frame_mean.pixel.GB = ((MDOUBLE)SUM_Channel_3 / counter_3);
            frame_mean.pixel.B  = ((MDOUBLE)SUM_Channel_4 / counter_4);
            break;
        }
        default:
            LOG_ERR("Cannot find the cfg.bayer_order %d\n", cfg.bayer_order);
            return MTRUE;
            break;
    }

    if (normalize_ratio) {
        frame_mean.pixel.R  =
            ((frame_mean.pixel.R - DEFAULT_OB_PEDESTAL) / normalize_ratio) +
                DEFAULT_OB_PEDESTAL;

        frame_mean.pixel.GR =
            ((frame_mean.pixel.GR - DEFAULT_OB_PEDESTAL) / normalize_ratio) +
                DEFAULT_OB_PEDESTAL;

        frame_mean.pixel.GB =
            ((frame_mean.pixel.GB - DEFAULT_OB_PEDESTAL) / normalize_ratio) +
                DEFAULT_OB_PEDESTAL;

        frame_mean.pixel.B  =
            ((frame_mean.pixel.B - DEFAULT_OB_PEDESTAL) / normalize_ratio) +
                DEFAULT_OB_PEDESTAL;
    }

    max_val = std::max(frame_mean.pixel.R,
                std::max(frame_mean.pixel.GR,
                    std::max(frame_mean.pixel.GB,
                        frame_mean.pixel.B)));

    min_val = std::min(frame_mean.pixel.R,
                std::min(frame_mean.pixel.GR,
                    std::min(frame_mean.pixel.GB,
                        frame_mean.pixel.B)));

    frame_mean.mean_diff = max_val - min_val;
    mean_list->mean_table.push_back(frame_mean);

#if DRL_DEBUG_EN
    LOG_MSG("counter1 %llu, counter2 %llu, counter3 %llu, counter4 %llu\n",
            counter_1, counter_2, counter_3, counter_4);
    LOG_MSG("mean_avg_B  %.2f\n", mean_list->mean_table.back().pixel.R);
    LOG_MSG("mean_avg_GB %.2f\n", mean_list->mean_table.back().pixel.GR);
    LOG_MSG("mean_avg_GR %.2f\n", mean_list->mean_table.back().pixel.GB);
    LOG_MSG("mean_avg_R  %.2f\n", mean_list->mean_table.back().pixel.B);
    LOG_MSG("Max = %.2f, Min = %.2f Diff = %.2f\n",
        max_val, min_val, mean_list->mean_table.back().mean_diff);
#endif

    return ret;
}

void dump_mean_list_result(mean_list_struct& mean_list) {
    LOG_MSG("====mean_list Table  Print ====\n");
    LOG_MSG("Num\t R\t\t GR\t\t GB\t\t B\n");
    for (MUINT32 frame_num = 0;
        frame_num < mean_list.mean_table.size(); frame_num++) {
        LOG_MSG("%d\t %.2f\t\t%.2f\t\t%.2f\t\t%.2f\n",
            frame_num,
            mean_list.mean_table.at(frame_num).pixel.R,
            mean_list.mean_table.at(frame_num).pixel.GR,
            mean_list.mean_table.at(frame_num).pixel.GB,
            mean_list.mean_table.at(frame_num).pixel.B);
    }
}

MBOOL get_gain_table_offset(const MUINT32 gain_value, MUINT32& target_idx) {
    drl_sensorCfg *sensorCfg = NULL;
    NSCam::IHalSensor* pHalSensor = NULL;
    MUINT32 *gain_table = NULL;
    MUINT32 gain_table_size = 0;
    MUINT32 sensor_command_index = 0;

    sensorCfg = drl_sensorCfg::getInstance();
    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        return MTRUE;
    }

    pHalSensor = sensorCfg->pHalSensor;
    if (pHalSensor == NULL) {
        LOG_ERR("pHalSensor is NULL !\n");

        return MTRUE;
    }

    sensor_command_index = sensorCfg->sensorIndex;
    pHalSensor->sendCommand(
        sensor_command_index,
        NSCam::SENSOR_CMD_GET_ANA_GAIN_TABLE,
        (MUINTPTR)&gain_table_size,
        (MUINTPTR)&gain_table, 0);

    if (gain_table_size == 0) {
        LOG_ERR(
            "[Gain] Gain table size is 0, plz check the sensor driver code\n");
        return MTRUE;
    } else {
        gain_table = new MUINT32[gain_table_size / 4];
        pHalSensor->sendCommand(
            sensor_command_index,
            NSCam::SENSOR_CMD_GET_ANA_GAIN_TABLE,
            (MUINTPTR)&gain_table_size,
            (MUINTPTR)&gain_table, 0);
        gain_table_size /= 4;
    }

    for (MUINT32 i = 0; i < gain_table_size; i++) {
        if (gain_value == gain_table[i]) {
            target_idx = i;
            delete [] gain_table;
            return MFALSE;
        }
    }

    LOG_ERR("not target gain_value %d in gain table list\n", gain_value);
    delete [] gain_table;
    return MTRUE;
}


MBOOL perframe_cfg_composer(MDOUBLE input_exp_us,
    MUINT32 input_gain_val, sensor_cfg& config) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg *sensorCfg = NULL;
    MDOUBLE exp_us_NE = input_exp_us;
    MDOUBLE exp_us_ME = input_exp_us;
    MDOUBLE exp_us_SE = input_exp_us;
    MUINT64 exp_NE_line = 0;
    MUINT64 exp_ME_line = 0;
    MUINT64 exp_SE_line = 0;
    MBOOL is_target_ne_max = MFALSE;
    MBOOL is_target_me_max = MFALSE;
    MBOOL is_target_se_max = MFALSE;
    MDOUBLE gain_ratio = 0;
    sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        return MTRUE;
    }

    /* init boundary_recorder*/
    sensorCfg->boundary_recorder = boundary_recorder();

    /* check if given NE shutter is exceed hw limit */
    if (exp_us_NE > sensorCfg->max_exp_NE_in_us) {
        is_target_ne_max = MTRUE;
        exp_us_NE = sensorCfg->max_exp_NE_in_us;
    }

    /* check if given ME shutter is exceed hw limit */
    if (exp_us_ME > sensorCfg->max_exp_ME_in_us) {
        is_target_me_max = MTRUE;
        exp_us_ME = sensorCfg->max_exp_ME_in_us;
    }

    /* check if given SE shutter is exceed hw limit */
    if (exp_us_SE > sensorCfg->max_exp_SE_in_us) {
        is_target_se_max = MTRUE;
        exp_us_SE = sensorCfg->max_exp_SE_in_us;
    }

    if (exp_setting_checker(exp_us_NE, exp_NE_line)) {
        LOG_ERR("exp_setting_checker for NE is failed!\n");
        ret|= MTRUE;
    }

    if (exp_setting_checker(exp_us_ME, exp_ME_line)) {
        LOG_ERR("exp_setting_checker for ME is failed!\n");
        ret|= MTRUE;
    }

    if (exp_setting_checker(exp_us_SE, exp_SE_line)) {
        LOG_ERR("exp_setting_checker for SE is failed!\n");
        ret|= MTRUE;
    }

    gain_ratio = (MDOUBLE)sensorCfg->dcg_gain_ratio / DEFAULT_DCG_RATIO;

    config.exp_NE = exp_us_NE;
    config.exp_line_NE = exp_NE_line;
    config.a_gain_NE = input_gain_val;

    switch (sensorCfg->ae_exp_cnt) {
        case 2:
            config.exp_SE = exp_us_SE;
            config.exp_line_SE = exp_SE_line;
            config.a_gain_SE = input_gain_val;

            if (sensorCfg->is_dcg)
                config.a_gain_SE = input_gain_val /
                        (sensorCfg->dcg_gain_ratio / DEFAULT_DCG_RATIO);

            break;
        case 3:
            config.exp_ME = exp_us_ME;
            config.exp_SE = exp_us_SE;

            config.exp_line_ME = exp_ME_line;
            config.exp_line_SE = exp_SE_line;

            config.a_gain_ME = input_gain_val;
            config.a_gain_SE = input_gain_val;
            break;
        default:
            break;
    }

    if ((sensorCfg->dcg_gain_mode == IMGSENSOR_DCG_RATIO_MODE) && gain_ratio)
        config.a_gain_ME = input_gain_val / gain_ratio;

    if (is_target_ne_max)
        sensorCfg->boundary_recorder.ne_exp_line = exp_NE_line;

    if (is_target_me_max)
        sensorCfg->boundary_recorder.me_exp_line = exp_ME_line;

    if (is_target_se_max)
        sensorCfg->boundary_recorder.se_exp_line = exp_SE_line;

    LOG_MSG("boundary_recorder NE(%lu), ME(%lu), SE(%lu)\n",
            sensorCfg->boundary_recorder.ne_exp_line,
            sensorCfg->boundary_recorder.me_exp_line,
            sensorCfg->boundary_recorder.se_exp_line);

    return ret;
}

MBOOL get_max_valid_frame(void) {
    drl_sensorCfg *sensorCfg = NULL;
    struct boundary_recorder b_recorder;
    sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        return MTRUE;
    }

    b_recorder = sensorCfg->boundary_recorder;

    /* set default max valid frame */
    sensorCfg->max_valid_ne_frame = sensorCfg->setting_list.size();
    sensorCfg->max_valid_me_frame = sensorCfg->setting_list.size();
    sensorCfg->max_valid_se_frame = sensorCfg->setting_list.size();

    for (MUINT32 i = 0; i < sensorCfg->setting_list.size(); i++) {
        if (b_recorder.ne_exp_line &&
            (sensorCfg->max_valid_ne_frame == sensorCfg->setting_list.size()) &&
            (sensorCfg->setting_list.at(i).exp_line_NE ==
                b_recorder.ne_exp_line))
            sensorCfg->max_valid_ne_frame = i;

        if (b_recorder.me_exp_line &&
            (sensorCfg->max_valid_me_frame == sensorCfg->setting_list.size()) &&
            (sensorCfg->setting_list.at(i).exp_line_ME ==
                b_recorder.me_exp_line))
            sensorCfg->max_valid_me_frame = i;

        if (b_recorder.se_exp_line &&
            (sensorCfg->max_valid_se_frame == sensorCfg->setting_list.size()) &&
            (sensorCfg->setting_list.at(i).exp_line_SE ==
                b_recorder.se_exp_line))
            sensorCfg->max_valid_se_frame = i;
    }

    LOG_MSG("valid frame NE(%u), ME(%u), SE(%u)\n",
            sensorCfg->max_valid_ne_frame,
            sensorCfg->max_valid_me_frame,
            sensorCfg->max_valid_se_frame);
    return MFALSE;
}

MBOOL check_if_support_long_exp_reg(void) {
    MBOOL ret = MFALSE;
    drl_sensorCfg *sensorCfg = drl_sensorCfg::getInstance();
    MUINT32 max_shutter_line = 0;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        return MFALSE;
    }

    const MUINT32 max_shutter_NE = sensorCfg->max_exp_line_NE;
    const MUINT32 max_shutter_ME = sensorCfg->max_exp_line_ME;
    const MUINT32 max_shutter_SE = sensorCfg->max_exp_line_SE;

    switch (sensorCfg->exposure_num) {
        case STAG_2_EXP:
            max_shutter_line = (sensorCfg->is_dcg) ?
                                max_shutter_NE :
                                std::min(max_shutter_NE, max_shutter_SE);
            break;
        case STAG_3_EXP:
            max_shutter_line =
                std::min(max_shutter_NE,
                    std::min(max_shutter_ME, max_shutter_SE));
            break;
        default:
            max_shutter_line = max_shutter_NE;
            break;
    }

    if (max_shutter_line > LONG_EXP_LINE)
        ret |= MTRUE;

    if ((max_shutter_line * sensorCfg->line_timeNs / 1000) > LONG_EXP_US)
        ret |= MTRUE;

    return ret;
}

static MBOOL get_min_gain(sensor_stream_test_cfg& test_cfg) {
    MBOOL ret = MFALSE;
    MUINT32 min_gain = 0;
    MUINT32 max_gain = 0;

    if (test_cfg.pHalSensor== NULL) {
        LOG_ERR("pHalSensor is NULL\n");
        return MTRUE;
    }

    if (test_cfg.pHalSensor->sendCommand(
                test_cfg.sensor_hal_id,
                NSCam::SENSOR_CMD_GET_GAIN_RANGE_BY_SCENARIO,
                (MUINTPTR)&test_cfg.scenario,
                (MUINTPTR)&min_gain,
                (MUINTPTR)&max_gain)) {
                LOG_ERR("SENSOR_CMD_GET_GAIN_RANGE_BY_SCENARIO fail\n");
                ret |= MTRUE;
    }

    test_cfg.min_gain_ne = min_gain;
    test_cfg.min_gain_me = min_gain;
    test_cfg.min_gain_se = min_gain;
    return ret;
}

static MBOOL get_min_shutter_line(sensor_stream_test_cfg& test_cfg) {
    MBOOL ret = MFALSE;
    mtk_multi_exp_shutter_range shutter_info;
    MUINT32 exp_cnt = 0;

    if (test_cfg.pHalSensor== NULL) {
        LOG_ERR("pHalSensor is NULL\n");
        return MTRUE;
    }

    if (test_cfg.pHalSensor->sendCommand(
                test_cfg.sensor_hal_id,
                NSCam::SENSOR_CMD_GET_MULTI_EXP_SHUTTER_RANGE_BY_SCENARIO,
                (MUINTPTR)&test_cfg.scenario,
                (MUINTPTR)&test_cfg.exp_cnt,
                (MUINTPTR)&shutter_info)) {
                LOG_ERR("GET_MULTI_EXP_SHUTTER_RANGE_BY_SCENARIO fail\n");
                ret |= MTRUE;
    }

    test_cfg.min_exp_ne = shutter_info.exposure[0].min;
    test_cfg.min_exp_me = shutter_info.exposure[1].min;
    test_cfg.min_exp_se = shutter_info.exposure[2].min;
    return ret;
}

static MBOOL get_default_ae_info(sensor_stream_test_cfg& test_cfg) {
    MBOOL ret = MFALSE;

    ret|= get_min_shutter_line(test_cfg);
    ret|= get_min_gain(test_cfg);
    return ret;
}

MBOOL set_default_ae_ctrl(sensor_stream_test_cfg& test_cfg) {
    MBOOL ret = MFALSE;
    struct mtk_hdr_ae ae_ctrl;
    struct v4l2_ext_control ext_ctrl;

    memset(&ext_ctrl, 0, sizeof(ext_ctrl));
    memset(&ae_ctrl, 0, sizeof(ae_ctrl));

    if (test_cfg.min_exp_ne == NULL || test_cfg.min_gain_ne) {
        if (get_default_ae_info(test_cfg)) {
            LOG_ERR("get_default_ae_info reutrn fail\n");
            return MTRUE;
        }
    }

    ae_ctrl.exposure.arr[IMGSENSOR_STAGGER_EXPOSURE_LE]  = test_cfg.min_exp_ne;
    ae_ctrl.exposure.arr[IMGSENSOR_STAGGER_EXPOSURE_ME]  = test_cfg.min_exp_me;
    ae_ctrl.exposure.arr[IMGSENSOR_STAGGER_EXPOSURE_SE]  = test_cfg.min_exp_se;

    ae_ctrl.gain.arr[IMGSENSOR_STAGGER_EXPOSURE_LE] = test_cfg.min_gain_ne;
    ae_ctrl.gain.arr[IMGSENSOR_STAGGER_EXPOSURE_ME] = test_cfg.min_gain_me;
    ae_ctrl.gain.arr[IMGSENSOR_STAGGER_EXPOSURE_SE] = test_cfg.min_gain_se;

    ext_ctrl.id = V4L2_CID_MTK_STAGGER_AE_CTRL;
    ext_ctrl.size = sizeof(ae_ctrl);
    ext_ctrl.ptr = &ae_ctrl;

    ret = test_s_ctrl(test_cfg.sensor_fd, &ext_ctrl);

    return ret;
}

MBOOL set_max_fps(sensor_stream_test_cfg& test_cfg) {
    MBOOL ret = MFALSE;

    if (set_ext_ctrls(test_cfg.sensor_fd,
            V4L2_CID_MTK_MAX_FPS,
            test_cfg.sensorStaticInfo.mode_stats[test_cfg.scenario].fps)) {
        LOG_ERR("set_ext_ctrls V4L2_CID_MTK_MAX_FPS failed\n");
        ret|= MTRUE;
    }

    return ret;
}

MBOOL dump_gain_table(const char* sensor_name) {
    MUINT32 gain_table_size = 0;
    MUINT32 *gain_table = NULL;
    MUINT32 ret = MFALSE;
    drl_sensorCfg *sensorCfg = NULL;
    NSCam::IHalSensor* pHalSensor = NULL;
    FILE *gain_table_info = NULL;
    char gain_table_name[CHAR_MAXLEN];

    sensorCfg = drl_sensorCfg::getInstance();

    if (snprintf(gain_table_name, sizeof(gain_table_name),
             "%s_ana_gain_table.txt", sensor_name) < 0) {
        LOG_ERR("snprintf compose gain_table_name failed\n");
        return MTRUE;
    }

    gain_table_info = file_create(CSV_PATH, gain_table_name, "w");

    if (gain_table_info == NULL) {
        LOG_ERR("gain_table_info is NULL\n");
        return MTRUE;
    }

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        file_close(gain_table_name, gain_table_info);
        return MTRUE;
    }

    pHalSensor = sensorCfg->pHalSensor;
    if (pHalSensor == NULL) {
        LOG_ERR("pHalSensor is NULL !\n");
        file_close(gain_table_name, gain_table_info);
        return MTRUE;
    }

    pHalSensor->sendCommand(
        sensorCfg->sensorIndex,
        NSCam::SENSOR_CMD_GET_ANA_GAIN_TABLE,
        (MUINTPTR)&gain_table_size,
        (MUINTPTR)&gain_table, 0);

    if (gain_table_size == 0) {
        LOG_ERR(
            "[Gain] Gain table size is 0, plz check the sensor driver code\n");
        file_close(gain_table_name, gain_table_info);
        return MTRUE;
    } else {
        gain_table = new MUINT32[gain_table_size / 4];
        pHalSensor->sendCommand(
            sensorCfg->sensorIndex,
            NSCam::SENSOR_CMD_GET_ANA_GAIN_TABLE,
            (MUINTPTR)&gain_table_size,
            (MUINTPTR)&gain_table, 0);
        gain_table_size /= 4;
    }

    for (MUINT32 i = 0; i < gain_table_size; i++) {
        if (fprintf(gain_table_info, "%f\n",
            ((MDOUBLE)gain_table[i] / BASE_GAIN)) < 0) {
            LOG_ERR("fprintf failed\n");
            ret |= MTRUE;
        }
    }

    file_close(gain_table_name, gain_table_info);
    delete[] gain_table;
    return ret;
}

MUINT32 get_max_exp_line(void) {
    MUINT32 max_exp_line = 0;
    drl_sensorCfg *sensorCfg = NULL;

    sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        return 0;
    }

    switch (sensorCfg->ae_exp_cnt) {
        case STAG_2_EXP:
            max_exp_line = (sensorCfg->is_dcg) ?
                                sensorCfg->max_exp_line_NE :
                                std::min(sensorCfg->max_exp_line_NE,
                                         sensorCfg->max_exp_line_SE);
            break;
        case STAG_3_EXP:
            max_exp_line =
                std::min(sensorCfg->max_exp_line_NE,
                    std::min(sensorCfg->max_exp_line_ME,
                             sensorCfg->max_exp_line_SE));
            break;
        default:
            max_exp_line = sensorCfg->max_exp_line_NE;
            break;
    }

    return max_exp_line;
}
