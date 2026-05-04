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


#include <time.h>
#include <stdio.h>
#include <kernel-headers/mtk_cam_seninf_control.h>
#include <test/drl_sensor_test_case.h>
#include <test/drl_utility.h>
#include <include/sensor-ctrl.h>
#include <algorithm>
#include <vector>
#include <ctime>
#include <chrono>
#include <cstdlib>

#include "include/sensor-entity_test.h"

#define MAX_EXP_NUM 3
#define MAX_EXP_RANGE 1000000
#define MAX_GAIN_RANGE 64000
#define EN_BAYER_ODER_CHECK 0

extern int streamon(int sensor_idx);
extern int streamoff(int sensor_idx, int seninf_fd);
extern int set_ext_ctrls(int fd, __u32 cid, int val);

// DRL test function
MBOOL gain_linearity_init(const drl_test_cfg test_cfg) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg *sensorCfg = NULL;
    sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        ret = MTRUE;
        return ret;
    }
    sensorCfg->setting_list.clear();
    const MUINT32 max_shutter_NE = sensorCfg->max_exp_line_NE;
    const MUINT32 max_shutter_ME = sensorCfg->max_exp_line_ME;
    const MUINT32 max_shutter_SE = sensorCfg->max_exp_line_SE;
    const MUINT32 min_exp_line = sensorCfg->min_exp_line;
    const MUINT32 min_exp_step = sensorCfg->min_exp_step;
    const MUINT32 max_gain = sensorCfg->max_gain;
    const MUINT32 min_gain = sensorCfg->min_gain;
    const MUINT32 line_time = sensorCfg->line_timeNs;
    const MUINT32 step_size = test_cfg.step_size;
    MUINT32 start_val = test_cfg.start_val;
    MUINT32 end_val = test_cfg.end_val;
    MUINT32 exp_val = test_cfg.drl_fix_value;
    MUINT32 max_shutter_line = 0;
    MUINT32 max_shutter_us = 0;
    MUINT32 min_shutter_us = 0;

    switch (sensorCfg->ae_exp_cnt) {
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

    max_shutter_us = (MUINT32)(((MDOUBLE)line_time / 1000) * max_shutter_line);
    min_shutter_us = (MUINT32)(((MDOUBLE)line_time / 1000) * min_exp_line);
    LOG_MSG(
        "max_shutter: %d (us), min_shutter: %d (us)\n"
        , max_shutter_us, min_shutter_us);
    LOG_MSG(
        "max_gain: %d (us), min_gain: %d (us)\n"
        , max_gain, min_gain);

    if (max_shutter_us < min_shutter_us) {
        LOG_ERR(
            "min_shutter_us(%d) is larger than max_shutter_us(%d)\n",
            max_shutter_us,
            min_shutter_us);
        return MTRUE;
    }

    if (exp_val > max_shutter_us)
        exp_val = max_shutter_us;

    if (exp_val <= min_shutter_us)
        exp_val = min_shutter_us;

    if ((step_size == 0) || (start_val == 0) && (end_val == 0)) {
        LOG_MSG("[Gain] Default config\n");
        sensor_cfg config;
        MUINT64 fix_exp_line = 0;
        MUINT32 fix_exp_us = 0;
        MUINT32 default_step_size = 512;
        MUINT32 gain = min_gain;
        MDOUBLE exp_us = (MDOUBLE)exp_val;
        MDOUBLE gain_ratio =
                        (MDOUBLE)sensorCfg->dcg_gain_ratio / DEFAULT_DCG_RATIO;

        exp_setting_checker(exp_us, fix_exp_line);

        sensorCfg->min_gain_step = default_step_size;

        while (gain < max_gain) {
            sensor_cfg config;

            if (dcg_min_gain_checker(gain)) {
                gain += default_step_size;
                continue;
            }

            if (perframe_cfg_composer(exp_us, gain, config)) {
                LOG_ERR("perframe_cfg_composer!\n");
                return MTRUE;
            }

            sensorCfg->setting_list.push_back(config);
            gain += default_step_size;
        }
    } else {
        MUINT64 fix_exp_line = 0;
        MUINT32 fix_exp_us = 0;
        MUINT32 gain = start_val;
        MDOUBLE exp_us = (MDOUBLE)exp_val;
        LOG_MSG("[Gain] Manual config\n");

        if (start_val < min_gain)
            start_val = min_gain;

        if (end_val > max_gain)
            end_val = max_gain;

        sensorCfg->min_gain_step = step_size;
        exp_setting_checker(exp_us, fix_exp_line);

        LOG_MSG(
            "[Gain] step_start_val: %d, step_end_val: %d (us),"
            , start_val
            , end_val);

        LOG_MSG(
            " step_size: %d, exp_time %d\n"
            , step_size
            , fix_exp_us);

        if (end_val < start_val) {
            LOG_ERR("[Gain] step_start_val is larger than step_end_val\n");
            return NULL;
        }

        while (gain < end_val) {
            sensor_cfg config;

            if (perframe_cfg_composer(exp_us, gain, config)) {
                LOG_ERR("perframe_cfg_composer!\n");
                return MTRUE;
            }

            sensorCfg->setting_list.push_back(config);
            gain += step_size;
        }
    }
    for (MUINT32 idx = 0; idx < sensorCfg->setting_list.size(); idx++) {
        LOG_MSG(
            "[EXP] exp idx: %d, gain: %d, "
            , idx
            , (MUINT32)sensorCfg->setting_list.at(idx).a_gain_NE);

        LOG_MSG(
            "exp_time: %d (us) exp_line: %d (line)\n"
            , (MUINT32)sensorCfg->setting_list.at(idx).exp_NE
            , (MUINT32)sensorCfg->setting_list.at(idx).exp_line_NE);
    }
    return ret;
}


MBOOL gain_table_linearity_init(const drl_test_cfg test_cfg) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg *sensorCfg = NULL;
    NSCam::IHalSensor* pHalSensor = NULL;
    sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        ret = MTRUE;
        return ret;
    }

    pHalSensor = sensorCfg->pHalSensor;
    if (pHalSensor == NULL) {
        LOG_ERR("pHalSensor is NULL !\n");
        ret = MTRUE;
        return ret;
    }

    sensorCfg->setting_list.clear();
    const MUINT32 max_shutter_NE = sensorCfg->max_exp_line_NE;
    const MUINT32 max_shutter_ME = sensorCfg->max_exp_line_ME;
    const MUINT32 max_shutter_SE = sensorCfg->max_exp_line_SE;
    const MUINT32 min_exp_line = sensorCfg->min_exp_line;
    const MUINT32 min_exp_step = sensorCfg->min_exp_step;
    const MUINT32 max_gain = sensorCfg->max_gain;
    const MUINT32 min_gain = sensorCfg->min_gain;
    const MUINT32 line_time = sensorCfg->line_timeNs;
    const MUINT32 step_size = test_cfg.step_size;
    MUINT32 start_val = test_cfg.start_val;
    MUINT32 end_val = test_cfg.end_val;
    MUINT32 exp_val_us = test_cfg.drl_fix_value;
    MUINT32 max_shutter_line = 0;
    MUINT32 max_shutter_us = 0;
    MUINT32 min_shutter_us = 0;
    MUINT32 gain_table_size = 0;
    MUINT32 *gain_table = NULL;
    MUINT32 sensor_command_index = 0;

    switch (sensorCfg->ae_exp_cnt) {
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

    max_shutter_us =
        (MUINT32)(line_time * max_shutter_line / 1000);
    min_shutter_us =
        (MUINT32)(line_time * min_exp_line / 1000);

    LOG_MSG(
        "max_shutter: %d (us), min_shutter: %d (us)\n"
        , max_shutter_us
        , min_shutter_us);

    if (max_shutter_us < min_shutter_us) {
        LOG_ERR("min_shutter_us(%d) is larger than max_shutter_us(%d)\n",
            max_shutter_us,
            min_shutter_us);
        ret = MTRUE;
        return ret;
    }

    if (exp_val_us < min_shutter_us)
        exp_val_us = min_shutter_us;

    if (exp_val_us > max_shutter_us)
        exp_val_us = max_shutter_us;

    sensor_command_index = sensorCfg->sensorIndex;
    pHalSensor->sendCommand(
        sensor_command_index,
        NSCam::SENSOR_CMD_GET_ANA_GAIN_TABLE,
        (MUINTPTR)&gain_table_size,
        (MUINTPTR)&gain_table, 0);

    if (gain_table_size == 0) {
        LOG_ERR(
            "[Gain] Gain table size is 0, plz check the sensor driver code\n");
        ret = MTRUE;
        return ret;
    } else {
        gain_table = new MUINT32[gain_table_size / 4];
        pHalSensor->sendCommand(
            sensor_command_index,
            NSCam::SENSOR_CMD_GET_ANA_GAIN_TABLE,
            (MUINTPTR)&gain_table_size,
            (MUINTPTR)&gain_table, 0);
        gain_table_size /= 4;
    }

    if ((step_size == 0) || (start_val == 0) && (end_val == 0)) {
        LOG_MSG("[Gain] Default config (Gain table)\n");
        MUINT64 fix_exp_line = 0;
        MDOUBLE exp_us = 1000.0;
        exp_setting_checker(exp_us, fix_exp_line);

        sensorCfg->min_gain_step = 1;
        LOG_MSG("gain_table_size = %d\n", gain_table_size);
        for (MUINT32 i = 0; i < gain_table_size; i++) {
            sensor_cfg config;
            MUINT32 local_gain = 0;
            MUINT32 multiple = 0;

            local_gain = gain_table[i];

            if (dcg_min_gain_checker(local_gain))
                continue;

            if (local_gain > sensorCfg->max_gain)
                break;

            config.exp_NE = exp_us;
            config.exp_ME = exp_us;
            config.exp_SE = exp_us;
            config.exp_line_NE = fix_exp_line;
            config.exp_line_ME = fix_exp_line;
            config.exp_line_SE = fix_exp_line;
            config.a_gain_NE = local_gain;
            config.a_gain_ME = local_gain;
            config.a_gain_SE = local_gain;

            sensorCfg->setting_list.push_back(config);
        }

        LOG_MSG(
                "[Gain] start_val: %f, end_val: %f (us)"
                , sensorCfg->setting_list.at(0).a_gain_NE
                , sensorCfg->setting_list.back().a_gain_NE);

         LOG_MSG(
                " step_size: %u, exp_time %f\n"
                , sensorCfg->min_gain_step
                , exp_us);
    } else {
        MUINT64 fix_exp_line = 0;
        MDOUBLE exp_us = (MDOUBLE)exp_val_us;
        MUINT32 gain = start_val;
        LOG_MSG("[Gain] Manual Gain table config\n");

        if (end_val > gain_table_size)
            end_val = gain_table_size;

        sensorCfg->min_gain_step = step_size;
        exp_setting_checker(exp_us, fix_exp_line);

        LOG_MSG(
                "[Gain] step_start table index: %u, step_end table index: %u,"
                , start_val
                , end_val);

        LOG_MSG(
                " step_size: %u, exp_time %f (us)"
                , sensorCfg->min_gain_step
                , exp_us);

        if (end_val < start_val) {
            LOG_ERR("[Gain] start_val is larger than end_val\n");
            ret = MTRUE;
            delete[] gain_table;
            return ret;
        }

        for (MUINT32 i = start_val; i < end_val; i+= sensorCfg->min_gain_step) {
            sensor_cfg config;
            MUINT32 local_gain = 0;
            MUINT32 multiple = 0;

            local_gain = gain_table[i];
            if (dcg_min_gain_checker(local_gain))
                continue;

            config.exp_NE = exp_us;
            config.exp_ME = exp_us;
            config.exp_SE = exp_us;
            config.exp_line_NE = fix_exp_line;
            config.exp_line_ME = fix_exp_line;
            config.exp_line_SE = fix_exp_line;
            config.a_gain_NE = local_gain;
            config.a_gain_ME = local_gain;
            config.a_gain_SE = local_gain;
            sensorCfg->setting_list.push_back(config);
        }
    }

    for (MUINT32 idx = 0; idx < sensorCfg->setting_list.size(); idx++) {
        LOG_MSG(
            "[EXP] exp idx: %d, gain: %d, "
            , idx
            , (MUINT32)sensorCfg->setting_list.at(idx).a_gain_NE);

        LOG_MSG(
            "exp_time: %d (us) exp_line: %d (line)\n"
            , (MUINT32)sensorCfg->setting_list.at(idx).exp_NE
            , (MUINT32)sensorCfg->setting_list.at(idx).exp_line_NE);
    }
    delete[] gain_table;
    return ret;
}

MBOOL se_exp_linearity_init(const drl_test_cfg test_cfg) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg *sensorCfg = NULL;
    sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        ret = MTRUE;
        return ret;
    }

    sensorCfg->setting_list.clear();
    const MUINT32 max_shutter_NE = sensorCfg->max_exp_line_NE;
    const MUINT32 max_shutter_ME = sensorCfg->max_exp_line_ME;
    const MUINT32 max_shutter_SE = sensorCfg->max_exp_line_SE;
    const MUINT32 min_exp_line = sensorCfg->min_exp_line;
    const MUINT32 min_exp_step = sensorCfg->min_exp_step;
    const MUINT32 max_gain = sensorCfg->max_gain;
    const MUINT32 min_gain = sensorCfg->min_gain;
    const MUINT32 line_time = sensorCfg->line_timeNs;
    const MUINT32 step_size = test_cfg.step_size;
    MUINT32 max_shutter_line = 0;
    MUINT32 max_shutter_us = 0;
    MUINT32 min_shutter_us = 0;
    MUINT32 step_size_us = 0;
    MUINT32 gain_val = min_gain;

    switch (sensorCfg->exposure_num) {
        case STAG_2_EXP:
            max_shutter_line = std::min(max_shutter_NE, max_shutter_SE);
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

    max_shutter_us = (MUINT32)(line_time * max_shutter_line / 1000);
    min_shutter_us = (MUINT32)(line_time * min_exp_line / 1000);
    min_shutter_us = (MUINT32)(line_time * min_exp_line / 1000);
    step_size_us = (MUINT32)(line_time * step_size_us / 1000);

    LOG_MSG(
        "max_shutter: %d (us), min_shutter: %d (us)\n"
        , max_shutter_us, min_shutter_us);

    if (max_shutter_us < min_shutter_us) {
        LOG_ERR(
            "min_shutter_us(%d) is larger than max_shutter_us(%d)\n",
            max_shutter_us,
            min_shutter_us);
        return MTRUE;
    }

    if (!step_size_us) {
        LOG_ERR("step_size_us is zero\n");
        return MTRUE;
    }


    MDOUBLE exp_us = (MDOUBLE)min_shutter_us;
    MUINT32 acc_point = 0;


    LOG_MSG("[EXP] Default config\n");
    while (acc_point < MAX_SE_TEST_STEP) {
        sensor_cfg config;
        if (perframe_cfg_composer(exp_us, gain_val, config)) {
            LOG_ERR("perframe_cfg_composer!\n");
            return MTRUE;
        }

        // check if the fix_line setting result is alreadly in the vector
        if (sensorCfg->setting_list.size()) {
            if (config.exp_line_NE  ==
                sensorCfg->setting_list.back().exp_line_NE) {
                exp_us += step_size_us;
                continue;
            }
        }

        sensorCfg->setting_list.push_back(config);
        exp_us += step_size_us;

        // add the dummy setting for skip frist two frame
        if (sensorCfg->setting_list.size() == 1) {
            for (MUINT32 j = 0; j < START_DUMP_FRAME; j++)
                sensorCfg->setting_list.push_back(config);
        }
        acc_point++;
    }


    for (MUINT32 idx = 0; idx < sensorCfg->setting_list.size(); idx++) {
        LOG_MSG(
            "[EXP] idx: %d, gain: %d, exp_time: %d (us) exp_line: %d (line)\n"
            , idx
            , (MUINT32)sensorCfg->setting_list.at(idx).a_gain_NE
            , (MUINT32)sensorCfg->setting_list.at(idx).exp_NE
            , (MUINT32)sensorCfg->setting_list.at(idx).exp_line_NE);
    }
    return ret;
}

MBOOL exp_linearity_init(const drl_test_cfg test_cfg) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg *sensorCfg = NULL;
    sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        ret = MTRUE;
        return ret;
    }

    sensorCfg->setting_list.clear();
    const MUINT32 max_shutter_NE = sensorCfg->max_exp_line_NE;
    const MUINT32 max_shutter_ME = sensorCfg->max_exp_line_ME;
    const MUINT32 max_shutter_SE = sensorCfg->max_exp_line_SE;
    const MUINT32 min_exp_line = sensorCfg->min_exp_line;
    const MUINT32 min_exp_step = sensorCfg->min_exp_step;
    const MUINT32 max_gain = sensorCfg->max_gain;
    const MUINT32 min_gain = sensorCfg->min_gain;
    const MUINT32 line_time = sensorCfg->line_timeNs;
    const MUINT32 step_size = test_cfg.step_size;
    MUINT32 start_val = test_cfg.start_val;
    MUINT32 end_val = test_cfg.end_val;
    MUINT32 gain_val = test_cfg.drl_fix_value;
    MUINT32 max_shutter_line = 0;
    MUINT32 max_shutter_us = 0;
    MUINT32 min_shutter_us = 0;

    if (gain_val <= min_gain)
        gain_val = min_gain;

    if (gain_val >= max_gain)
        gain_val = max_gain;

    if (dcg_min_gain_checker(gain_val)) {
        if (get_check_dcg_min_gain(gain_val)) {
            LOG_ERR("get_check_dcg_min_gain is failed\n");
            return MTRUE;
        }
    }

    switch (sensorCfg->ae_exp_cnt) {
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

    max_shutter_us = (MUINT32)(((MDOUBLE)line_time / 1000) * max_shutter_line);
    min_shutter_us = (MUINT32)(((MDOUBLE)line_time / 1000) * min_exp_line);
    LOG_MSG("max_shutter: %d (us), min_shutter: %d (us)\n"
        , max_shutter_us, min_shutter_us);

    if (max_shutter_us < min_shutter_us) {
        LOG_ERR(
            "min_shutter_us(%d) is larger than max_shutter_us(%d)\n",
            max_shutter_us,
            min_shutter_us);
        return MTRUE;
    }

    if ((step_size == 0) || (start_val == 0) && (end_val == 0)) {
        MDOUBLE exp_us = (MDOUBLE)min_shutter_us;
        MUINT32 test_range = EXP_DEFAULT_TEST_RANGE;
        MUINT32 default_step_size =
                    EXP_DEFAULT_TEST_RANGE / EXP_DEFAULT_TEST_POINT;

        if (sensorCfg->exposure_num == STAG_2_EXP ||
            sensorCfg->exposure_num == STAG_3_EXP) {
            test_range = STAGGER_MAX_EXP_RANGE;
            default_step_size = test_range / EXP_DEFAULT_TEST_POINT;
            LOG_MSG("exposure_num %d\n", sensorCfg->exposure_num);
        }

        LOG_MSG("[EXP] Default config\n");
        while (exp_us <= test_range) {   // 80 ms
            sensor_cfg config;

            if (perframe_cfg_composer(exp_us, gain_val, config)) {
                LOG_ERR("perframe_cfg_composer!\n");
                return MTRUE;
            }

            // check if the fix_line setting result is already in the vector
            if (sensorCfg->setting_list.size() != 0) {
                if (config.exp_line_NE  ==
                    sensorCfg->setting_list.back().exp_line_NE) {
                    exp_us += default_step_size;
                    continue;
                }
            }

            sensorCfg->setting_list.push_back(config);
            exp_us += default_step_size;

            // add the dummy setting for skip frist two frame
            if (sensorCfg->setting_list.size() == 1) {
                for (MUINT32 j = 0; j < START_DUMP_FRAME; j++)
                    sensorCfg->setting_list.push_back(config);
            }
        }
    } else {
        LOG_MSG("[EXP] Manual config\n");

        if (start_val < min_shutter_us)
            start_val = min_shutter_us;

        if (end_val > max_shutter_us)
            end_val = max_shutter_us;

        LOG_MSG(
            "[EXP] start_val: %d, end_val: %d (micro second), step_size: %d\n"
            , start_val
            , end_val
            , step_size);

        if (end_val < start_val) {
            LOG_ERR("[EXP] step_start_val is larger than end_val\n");
            ret = MTRUE;
            return ret;
        }

        MDOUBLE exp_us = (MDOUBLE)start_val;
        while (exp_us <= end_val) {
            sensor_cfg config;

            if (perframe_cfg_composer(exp_us, gain_val, config)) {
                LOG_ERR("perframe_cfg_composer!\n");
                return MTRUE;
            }

            // check if the fix_line result is alreadly in the vector
            if (sensorCfg->setting_list.size() != 0) {
                if (config.exp_line_NE  ==
                    sensorCfg->setting_list.back().exp_line_NE) {
                    exp_us += step_size;
                    continue;
                }
            }

            sensorCfg->setting_list.push_back(config);
            exp_us += step_size;

            // add the dummy setting for skip frist two frame
            if (sensorCfg->setting_list.size() == 1) {
                for (MUINT32 j = 0; j < START_DUMP_FRAME; j++)
                    sensorCfg->setting_list.push_back(config);
            }
        }
    }

    for (MUINT32 idx = 0; idx < sensorCfg->setting_list.size(); idx++) {
        LOG_MSG(
            "idx:%d, gain: %d, exp_time: %d (us) exp_line: %d %d %d\n"
            , idx
            , (MUINT32)sensorCfg->setting_list.at(idx).a_gain_NE
            , (MUINT32)sensorCfg->setting_list.at(idx).exp_NE
            , (MUINT32)sensorCfg->setting_list.at(idx).exp_line_NE
            , (MUINT32)sensorCfg->setting_list.at(idx).exp_line_ME
            , (MUINT32)sensorCfg->setting_list.at(idx).exp_line_SE);
    }
    return ret;
}

MBOOL pure_raw_dump_init(const drl_test_cfg test_cfg) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg *sensorCfg = NULL;
    NSCam::IHalSensor* pHalSensor = NULL;

    sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        ret = MTRUE;
        return ret;
    }

    pHalSensor = sensorCfg->pHalSensor;
    if (pHalSensor == NULL) {
        LOG_ERR("pHalSensor is NULL !\n");
        ret = MTRUE;
        return ret;
    }

    sensorCfg->setting_list.clear();

#if DRL_DEBUG_EN
    LOG_MSG("Target lower point with exp(%lu) gain(%f)\n",
                    sensorCfg->valid_region.exp_lower_line,
                    sensorCfg->valid_region.gain);
    LOG_MSG("Target middle point with exp(%lu) gain(%f)\n",
                    sensorCfg->valid_region.exp_middle_line,
                    sensorCfg->valid_region.gain);
    LOG_MSG("Target upper point with exp(%lu) gain(%f)\n",
                    sensorCfg->valid_region.exp_upper_line,
                    sensorCfg->valid_region.gain);
#endif

    // test case 3  keep luma modify gain & shutter
    {
        sensor_cfg config;
        MUINT64 fix_exp_line = 0;
        MDOUBLE exp_us = 1000.0;
        MUINT32 dump_num = 10;
        MUINT32 gain = sensorCfg->min_gain;

        if (test_cfg.drl_fix_value)
            exp_us = test_cfg.drl_fix_value;

        if (get_check_dcg_min_gain(gain)) {
            LOG_ERR("get_check_dcg_min_gain is failed\n");
            return MTRUE;
        }

        if (perframe_cfg_composer(exp_us, gain, config)) {
            LOG_ERR("perframe_cfg_composer!\n");
            return MTRUE;
        }

        // total dump 5 frame for verfiy only
        if (test_cfg.start_val)
            dump_num = test_cfg.start_val;

        for (MUINT32 i = 0; i < dump_num; i++)
            sensorCfg->setting_list.push_back(config);
    }

    for (MUINT32 idx = 0; idx < sensorCfg->setting_list.size(); idx++) {
        LOG_MSG(
            "[EXP] idx: %d, gain: %d, exp_time: %d (us) exp_line: %d (line)\n"
            , idx
            , (MUINT32)sensorCfg->setting_list.at(idx).a_gain_NE
            , (MUINT32)sensorCfg->setting_list.at(idx).exp_NE
            , (MUINT32)sensorCfg->setting_list.at(idx).exp_line_NE);
    }
    return MFALSE;
}

MBOOL long_exp_linearity_init(const drl_test_cfg test_cfg) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg *sensorCfg = NULL;
    sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        ret = MTRUE;
        return ret;
    }

    sensorCfg->setting_list.clear();
    const MUINT32 max_shutter_NE = sensorCfg->max_exp_line_NE;
    const MUINT32 max_shutter_ME = sensorCfg->max_exp_line_ME;
    const MUINT32 max_shutter_SE = sensorCfg->max_exp_line_SE;
    const MUINT32 min_exp_line = sensorCfg->min_exp_line;
    const MUINT32 min_exp_step = sensorCfg->min_exp_step;
    const MUINT32 max_gain = sensorCfg->max_gain;
    const MUINT32 min_gain = sensorCfg->min_gain;
    const MUINT32 line_time = sensorCfg->line_timeNs;
    const MUINT32 step_size = test_cfg.step_size;
    MUINT32 start_val = test_cfg.start_val;
    MUINT32 end_val = test_cfg.end_val;
    MUINT32 gain_val = test_cfg.drl_fix_value;
    MUINT32 max_shutter_line = 0;
    MUINT32 max_shutter_us = 0;
    MUINT32 min_shutter_us = 0;

    if (gain_val <= min_gain)
        gain_val = min_gain;

    if (gain_val >= max_gain)
        gain_val = max_gain;

    if (dcg_min_gain_checker(gain_val)) {
        if (get_check_dcg_min_gain(gain_val)) {
            LOG_ERR("get_check_dcg_min_gain is failed\n");
            return MTRUE;
        }
    }

    switch (sensorCfg->ae_exp_cnt) {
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

    max_shutter_us = (MUINT32)(((MDOUBLE)line_time / 1000) * max_shutter_line);
    min_shutter_us = (MUINT32)(((MDOUBLE)line_time / 1000) * min_exp_line);
    LOG_MSG(
        "max_shutter: %d (us), min_shutter: %d (us)\n"
        , max_shutter_us, min_shutter_us);

    if (max_shutter_us < min_shutter_us) {
        LOG_ERR(
            "min_shutter_us(%d) is larger than max_shutter_us(%d)\n"
            , max_shutter_us
            , min_shutter_us);
        return MTRUE;
    }

    if ((step_size == 0) || (start_val == 0) && (end_val == 0)) {
        LOG_MSG("[EXP] Default config\n");
        sensor_cfg parsing_config;
        max_shutter_parser((MUINT32)sensorCfg->scenario, parsing_config);

        MDOUBLE exp_us = (MDOUBLE)parsing_config.exp_NE;
        end_val = LONG_EXP_DEFAULT_MAX;

        if (start_val < min_shutter_us)
            start_val = min_shutter_us;

        if (end_val > max_shutter_us)
            end_val = max_shutter_us;

        LOG_MSG(
            "[EXP] start_val: %d, end_val: %d (micro second), step_size: %d\n"
            , start_val
            , end_val
            , LONG_EXP_DEFAULT_STEP_SIZE);

        if (end_val < start_val) {
            LOG_ERR("[EXP] step_start_val is larger than end_val\n");
            ret = MTRUE;
            return ret;
        }

        while (exp_us <= end_val) {
            sensor_cfg config;
            if (perframe_cfg_composer(exp_us, gain_val, config)) {
                LOG_ERR("perframe_cfg_composer!\n");
                return MTRUE;
            }

            // check if the fix_line result is alreadly in the vector
            if (sensorCfg->setting_list.size() != 0) {
                if (config.exp_line_NE  ==
                    sensorCfg->setting_list.back().exp_line_NE) {
                    exp_us += LONG_EXP_DEFAULT_STEP_SIZE;
                    continue;
                }
            }

            sensorCfg->setting_list.push_back(config);
            exp_us += LONG_EXP_DEFAULT_STEP_SIZE;
        }
    } else {
        LOG_MSG("[EXP] Manual config\n");
        if (start_val < min_shutter_us)
            start_val = min_shutter_us;

        if (end_val > max_shutter_us)
            end_val = max_shutter_us;

        LOG_MSG(
            "[EXP] start_val: %d, end_val: %d (micro second), step_size: %d\n",
            start_val,
            end_val,
            step_size);

        if (end_val < start_val) {
            LOG_ERR("[EXP] step_start_val is larger than end_val\n");
            ret = MTRUE;
            return ret;
        }

        MDOUBLE exp_us = (MDOUBLE)start_val;
        while (exp_us <= end_val) {
            sensor_cfg config;

            if (perframe_cfg_composer(exp_us, gain_val, config)) {
                LOG_ERR("perframe_cfg_composer!\n");
                return MTRUE;
            }

            // check if the fix_line result is alreadly in the vector
            if (sensorCfg->setting_list.size() != 0) {
                if (config.exp_line_NE  ==
                    sensorCfg->setting_list.back().exp_line_NE) {
                    exp_us += LONG_EXP_DEFAULT_STEP_SIZE;
                    continue;
                }
            }

            sensorCfg->setting_list.push_back(config);
            exp_us += step_size;
        }
    }

    for (MUINT32 idx = 0; idx < sensorCfg->setting_list.size(); idx++) {
        LOG_MSG(
            "[EXP] exp idx: %d, gain: %d, ",
            idx,
            (MUINT32)sensorCfg->setting_list.at(idx).a_gain_NE);

        LOG_MSG(
            "exp_time: %d (us) exp_line: %d (line)\n",
            (MUINT32)sensorCfg->setting_list.at(idx).exp_NE,
            (MUINT32)sensorCfg->setting_list.at(idx).exp_line_NE);
    }
    return ret;
}

MBOOL bining_ratio_init(const drl_test_cfg test_cfg) {
    drl_sensorCfg *sensorCfg = NULL;
    sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        return MTRUE;
    }

    sensorCfg->setting_list.clear();

#if DRL_DEBUG_EN
    LOG_MSG("Target lower point with exp(%lu) gain(%f)\n",
                    sensorCfg->valid_region.exp_lower_line,
                    sensorCfg->valid_region.gain);
    LOG_MSG("Target middle point with exp(%lu) gain(%f)\n",
                    sensorCfg->valid_region.exp_middle_line,
                    sensorCfg->valid_region.gain);
    LOG_MSG("Target upper point with exp(%lu) gain(%f)\n",
                    sensorCfg->valid_region.exp_upper_line,
                    sensorCfg->valid_region.gain);
#endif

#define binning_repeat 5
     {
        MDOUBLE local_exp = sensorCfg->valid_region.exp_middle;
        MUINT32 local_gain = sensorCfg->valid_region.gain;
        MUINT64 fix_exp_line = 0;
        sensor_cfg config;


        /* check if original gain is  smaller than dcg min gain
        * if true, using dcg min gain as testing gain , and decrease the
        * shutter with the gain_variation ratio
        */
        if (sensorCfg->is_dcg) {
            MUINT32 dcg_fix_gain = 0;
            MDOUBLE fix_gain_ratio = 0.0;
            get_check_dcg_min_gain(dcg_fix_gain);

            LOG_MSG("dcg_fix_gain (%u) local_gain %u\n",
                    dcg_fix_gain, local_gain);

            if (local_gain < dcg_fix_gain) {
                local_gain = dcg_fix_gain;

                fix_gain_ratio = (MDOUBLE)(dcg_fix_gain) /
                                        sensorCfg->valid_region.gain;

                if (sensorCfg->dcg_merge_mode == IMGSENSOR_DCG_RAW)
                    local_exp /= fix_gain_ratio;
            }
        }

        if (perframe_cfg_composer(local_exp, local_gain, config)) {
            LOG_ERR("perframe_cfg_composer!\n");
            return MTRUE;
        }

        for (MUINT32 i = 0; i < binning_repeat; i++)
            sensorCfg->setting_list.push_back(config);
    }

    for (MUINT32 idx = 0; idx < sensorCfg->setting_list.size(); idx++) {
        LOG_MSG(
            "[EXP] idx: %d, gain: %d, exp_time: %d (us) exp_line: %d (line)\n"
            , idx
            , (MUINT32)sensorCfg->setting_list.at(idx).a_gain_NE
            , (MUINT32)sensorCfg->setting_list.at(idx).exp_NE
            , (MUINT32)sensorCfg->setting_list.at(idx).exp_line_NE);
    }
    return MFALSE;
}

MBOOL perframe_ctl_init(const drl_test_cfg test_cfg) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg *sensorCfg = NULL;
    NSCam::IHalSensor* pHalSensor = NULL;

    sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        ret = MTRUE;
        return ret;
    }

    pHalSensor = sensorCfg->pHalSensor;
    if (pHalSensor == NULL) {
        LOG_ERR("pHalSensor is NULL !\n");
        ret = MTRUE;
        return ret;
    }

    sensorCfg->setting_list.clear();

#if DRL_DEBUG_EN
    LOG_MSG("Target lower point with exp(%lu) gain(%f)\n",
                    sensorCfg->valid_region.exp_lower_line,
                    sensorCfg->valid_region.gain);
    LOG_MSG("Target middle point with exp(%lu) gain(%f)\n",
                    sensorCfg->valid_region.exp_middle_line,
                    sensorCfg->valid_region.gain);
    LOG_MSG("Target upper point with exp(%lu) gain(%f)\n",
                    sensorCfg->valid_region.exp_upper_line,
                    sensorCfg->valid_region.gain);
#endif

#define repeat 3
    // test case 1  keep gain modify shutter
    {
        sensor_cfg config;

        if (perframe_cfg_composer(sensorCfg->valid_region.exp_lower,
                sensorCfg->valid_region.gain, config)) {
            LOG_ERR("perframe_cfg_composer!\n");
            return MTRUE;
        }

        for (MUINT32 i = 0; i < repeat; i++)
            sensorCfg->setting_list.push_back(config);

        if (perframe_cfg_composer(sensorCfg->valid_region.exp_middle,
                sensorCfg->valid_region.gain, config)) {
            LOG_ERR("perframe_cfg_composer!\n");
            return MTRUE;
        }

        for (MUINT32 i = 0; i < repeat; i++)
            sensorCfg->setting_list.push_back(config);
    }


    // test case 2  keep shutter modify gain
    {
        MUINT64 total_luma = 0;
        MDOUBLE new_gain = 0.0;
        sensor_cfg config;

        if (perframe_cfg_composer(sensorCfg->valid_region.exp_lower,
                sensorCfg->valid_region.gain, config)) {
            LOG_ERR("perframe_cfg_composer!\n");
            return MTRUE;
        }

        for (MUINT32 i = 0; i < repeat; i++)
            sensorCfg->setting_list.push_back(config);

        total_luma = sensorCfg->valid_region.gain *
                        sensorCfg->valid_region.exp_middle_line;
        LOG_MSG("total_luma(%lu) gain(%f) exp_line(%lu)\n",
                total_luma,
                sensorCfg->valid_region.gain,
                sensorCfg->valid_region.exp_middle_line);

        new_gain = total_luma / sensorCfg->valid_region.exp_lower_line;
        find_from_gain_table(new_gain);

        if (perframe_cfg_composer(sensorCfg->valid_region.exp_lower,
                new_gain, config)) {
            LOG_ERR("perframe_cfg_composer!\n");
            return MTRUE;
        }

        for (MUINT32 i = 0; i < repeat; i++)
            sensorCfg->setting_list.push_back(config);
    }


    // test case 3  keep luma modify gain & shutter
    {
        MUINT64 total_luma = 0;
        MDOUBLE new_gain = 0.0;
        sensor_cfg config;

        if (perframe_cfg_composer(sensorCfg->valid_region.exp_middle,
                sensorCfg->valid_region.gain, config)) {
            LOG_ERR("perframe_cfg_composer!\n");
            return MTRUE;
        }

        for (MUINT32 i = 0; i < repeat; i++)
            sensorCfg->setting_list.push_back(config);

        total_luma = sensorCfg->valid_region.gain *
                        sensorCfg->valid_region.exp_middle_line;
        LOG_MSG("total_luma(%lu) gain(%f) exp_line(%lu)\n",
                total_luma,
                sensorCfg->valid_region.gain,
                sensorCfg->valid_region.exp_middle_line);

        new_gain = total_luma / sensorCfg->valid_region.exp_lower_line;
        find_from_gain_table(new_gain);

        if (perframe_cfg_composer(sensorCfg->valid_region.exp_lower,
                new_gain, config)) {
            LOG_ERR("perframe_cfg_composer!\n");
            return MTRUE;
        }

        for (MUINT32 i = 0; i < repeat; i++)
            sensorCfg->setting_list.push_back(config);


        if (perframe_cfg_composer(sensorCfg->valid_region.exp_middle,
                sensorCfg->valid_region.gain, config)) {
            LOG_ERR("perframe_cfg_composer!\n");
            return MTRUE;
        }

        for (MUINT32 i = 0; i < repeat; i++)
            sensorCfg->setting_list.push_back(config);
    }

    for (MUINT32 idx = 0; idx < sensorCfg->setting_list.size(); idx++) {
        LOG_MSG(
            "[EXP] idx: %d, gain: %d, exp_time: %d (us) exp_line: %d (line)\n"
            , idx
            , (MUINT32)sensorCfg->setting_list.at(idx).a_gain_NE
            , (MUINT32)sensorCfg->setting_list.at(idx).exp_NE
            , (MUINT32)sensorCfg->setting_list.at(idx).exp_line_NE);
    }
    return MFALSE;
}

MBOOL gain_linearity_eval(mean_list_struct* mean_list,
        MUINT32 exp_tpye, MUINT32 const drl_test_case) {
    MUINT32 ret = MFALSE;
    ret |= check_piexl_increase(mean_list, exp_tpye);
#if EN_BAYER_ODER_CHECK
    ret |= check_bayer_order_correction(mean_list);
#endif
    ret |= check_drl_linearity(mean_list, exp_tpye, drl_test_case);
    return ret;
}

MBOOL exp_linearity_eval(mean_list_struct* mean_list,
        MUINT32 exp_tpye, MUINT32 const drl_test_case) {
    MUINT32 ret = MFALSE;
    ret |= check_piexl_increase(mean_list, exp_tpye);
#if EN_BAYER_ODER_CHECK
    ret |= check_bayer_order_correction(mean_list);
#endif
    ret |= check_drl_linearity(mean_list, exp_tpye, drl_test_case);
    return ret;
}

MBOOL IQ_linearity_eval(mean_list_struct* mean_list,
        MUINT32 exp_tpye, MUINT32 const drl_test_case) {
    MUINT32 ret = MFALSE;
    ret |= check_IQ_linearity(exp_tpye, mean_list);
#if EN_BAYER_ODER_CHECK
    ret |= check_bayer_order_correction(mean_list);
#endif
    return ret;
}

MBOOL IQ_bining_type_eval(mean_list_struct* mean_list,
        MUINT32 exp_tpye, MUINT32 const drl_test_case) {
    MUINT32 ret = MFALSE;
    ret |= check_IQ_linearity(exp_tpye, mean_list);
#if EN_BAYER_ODER_CHECK
    ret |= check_bayer_order_correction(mean_list);
#endif
    ret |= check_bining_ratio(exp_tpye, mean_list);
    return ret;
}

MBOOL IQ_bining_type_based_eval(mean_list_struct* mean_list,
        MUINT32 exp_tpye, MUINT32 const drl_test_case) {
    MUINT32 ret = MFALSE;
    ret |= check_IQ_linearity(exp_tpye, mean_list);
    ret |= cal_binning_ratio_base(mean_list);
#if EN_BAYER_ODER_CHECK
    ret |= check_bayer_order_correction(mean_list);
#endif
    return ret;
}

MBOOL is_vailed_vc_dt(const sensor_stream_test_cfg& test_cfg,
        mux_debug_result mux_result) {
    for (MUINT32 i = 0; i < test_cfg.cur_vc_info.size(); i++) {
        SINGLE_VC_INFO2 vc = test_cfg.cur_vc_info.at(i);

        if ((vc.VC_ID == mux_result.vc) &&
            (vc.VC_DataType == mux_result.dt))
            return MFALSE;
    }
    return MTRUE;
}

MBOOL sensor_stability_eval(sensor_stream_test_cfg& test_cfg,
        const mtk_seninf_debug_result& result) {
    MUINT32 ret = MFALSE;

    LOG_MSG(
    "csi_port %d seninf %d cphy %d lanes %d, mac_irq 0x%08x, csi_irq 0x%08x\n",
        result.csi_port,
        result.seninf,
        result.is_cphy,
        result.data_lanes,
        result.csi_mac_irq_status,
        result.csi_irq_status);

    if (result.csi_irq_status & (0x10000000)) {
        LOG_ERR("seninf occur overrun with irq value: 0x%08x\n",
            result.csi_irq_status);
        ret |= MTRUE;
    }

    if ((result.csi_mac_irq_status) & ~(0xFFFFF325))  {
        LOG_ERR("csi_mac_irq_status is error with irq value: 0x%08x\n",
            result.csi_mac_irq_status);
        ret |= MTRUE;
    }

    if (result.packet_status_err) {
        LOG_ERR("packet_cnt occur error\n");
        ret |= MTRUE;
    }

    for (MUINT32 i = 0; i <= result.mux_result_cnt; i++) {
        mux_debug_result mux_result;

        if (i >= MAX_MUX_DEBUG_RESULT) {
            LOG_ERR("vc_cnt is exceed MAX_MUX_DEBUG_RESULT (%d)\n",
                MAX_MUX_DEBUG_RESULT);
            continue;
        }

        mux_result = result.mux_result[i];

        if (is_vailed_vc_dt(test_cfg, mux_result))
            continue;

        LOG_MSG("[%u] vc 0x%x dt 0x%x mux %d cam %d\n",
            i,
            mux_result.vc,
            mux_result.dt,
            mux_result.seninf_mux,
            mux_result.cam_mux);

        LOG_MSG("\t\tmux[%d] en %d src %d irq_stat 0x%x\n",
            mux_result.seninf_mux,
            mux_result.seninf_mux_en,
            mux_result.seninf_mux_src,
            mux_result.seninf_mux_irq);

        LOG_MSG(
            "\t\tcam[%d] en %d src %d exp 0x%x res 0x%x err 0x%x irq 0x%x\n",
            mux_result.cam_mux,
            mux_result.cam_mux_en,
            mux_result.cam_mux_src,
            mux_result.exp_size,
            mux_result.rec_size,
            mux_result.frame_mointor_err,
            mux_result.cam_mux_irq);

        if (mux_result.seninf_mux_irq & ~(0x0c)) {
            LOG_ERR("seninf_mux_irq is error with irq value: 0x%08x\n",
                mux_result.seninf_mux_irq);
            ret |= MTRUE;
        }

        if ((mux_result.cam_mux_irq & (0x003))) {
            LOG_ERR("cam_mux_irq (0x%08x) frame size occur error\n",
                mux_result.cam_mux_irq);
            ret |= MTRUE;
        }

        if (!(mux_result.cam_mux_irq & (0x100))) {
            LOG_ERR("cam_mux_irq (0x%08x) no vsync irq!!\n",
                mux_result.cam_mux_irq);
            ret |= MTRUE;
        }

        if ((mux_result.cam_mux_irq & (0x11))) {
            LOG_ERR(
                "cam_mux size error with exp_size 0x%02x, rsc_size 0x%02x\n",
                mux_result.exp_size, mux_result.rec_size);
            ret |= MTRUE;
        }
    }
    LOG_MSG("\n\n");

    return ret;
}


MVOID linearity_deq(deq_ops_param param,
    mean_list_struct *mean_list, MUINT32 *ret) {
    MUINT32 buf_size = 0;
    drl_sensorCfg *sensorCfg = NULL;
    unsigned char *buf_addr = NULL;
    MUINT32 exp_tpye = 0;
    char dumppath[CHAR_MAXLEN];
    char filename[CHAR_MAXLEN];
    char pad_name[PORT_NAME_SIZE];
    sal_config config = param.config;
    MUINT16 vc_feature = param.vc_feature;
    MVOID *addr = param.addr;
    MUINT32 frame_idx = param.frame_idx;

    dumppath[0] = '\0';
    filename[0] = '\0';
    pad_name[0] = '\0';
    sensorCfg = drl_sensorCfg::getInstance();

    if (ret == NULL) {
        LOG_ERR("ret is null\n");
        return;
    }

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is null\n");
        *ret |= MTRUE;
        return;
    }

    if (frame_idx < START_DUMP_FRAME) {
        LOG_MSG("skip dump frame\n");
        return;
    }

    if (calcluate_raw_mean(addr, mean_list)) {
        LOG_ERR("snprintf compose dumppath failed\n");
        *ret |= MTRUE;
        return;
    }

    if (param.config.test_id != TEST_002) {
        LOG_MSG("skip save to file for Test0%02u\n", param.config.test_id);
        return;
    }

    if (snprintf(dumppath, sizeof(dumppath),
        "%s%s/", DUMP_PREFIX, "camio") < 0) {
        LOG_ERR("snprintf compose dumppath failed\n");
        *ret |= MTRUE;
        return;
    }

    if (mkdir(dumppath, S_IRWXU | S_IRWXG | S_IROTH | S_IXOTH) < 0) {
         LOG_MSG("path(%s) mkdir return < 0\n", dumppath);
    }

    if (snprintf(filename, sizeof(filename),
        "%s%04d_%dx%d_%d",
        dumppath,
        frame_idx,
        config.width,
        config.height,
        config.stride) < 0) {
        LOG_ERR("snprintf compose filename failed\n");
        *ret |= MTRUE;
        return;
    }

    if (vc_to_exp_type(vc_feature, sensorCfg->exposure_num, exp_tpye)) {
        LOG_ERR("vc_to_exp_type failed\n");
        *ret |= MTRUE;
        return;
    }

    switch (exp_tpye) {
    case NE:
        if (snprintf(filename + strlen(filename), CHAR_MAXLEN - strlen(filename)
            , "__%d__%d"
            , (MUINT32)sensorCfg->setting_list.at(frame_idx).exp_NE
            , (MUINT32)sensorCfg->setting_list.at(frame_idx).a_gain_NE) < 0) {
            LOG_ERR("snprintf compose filename failed\n");
            *ret |= MTRUE;
            return;
        }
        break;
    case ME:
        if (snprintf(filename + strlen(filename), CHAR_MAXLEN - strlen(filename)
            , "__%d__%d"
            , (MUINT32)sensorCfg->setting_list.at(frame_idx).exp_ME
            , (MUINT32)sensorCfg->setting_list.at(frame_idx).a_gain_ME) < 0) {
            LOG_ERR("snprintf compose filename failed\n");
            *ret |= MTRUE;
            return;
        }
        break;
    case SE:
        if (snprintf(filename + strlen(filename), CHAR_MAXLEN - strlen(filename)
            , "__%d__%d"
            , (MUINT32)sensorCfg->setting_list.at(frame_idx).exp_SE
            , (MUINT32)sensorCfg->setting_list.at(frame_idx).a_gain_SE) < 0) {
            LOG_ERR("snprintf compose filename failed\n");
            *ret |= MTRUE;
            return;
        }
        break;
    default:
        LOG_ERR("exp_tpye(%u) is invalid\n", exp_tpye);
        *ret |= MTRUE;
        return;
    }

    if (vc_to_pad_name(vc_feature, sensorCfg->exposure_num, pad_name)) {
        LOG_ERR("vc_to_pad_name fail\n");
        *ret |= MTRUE;
        return;
    }

    if (snprintf(filename + strlen(filename), CHAR_MAXLEN - strlen(filename),
        "_%s_.%s",
        pad_name,
        "raw") < 0) {
        LOG_ERR("snprintf compose filename failed\n");
        *ret |= MTRUE;
        return;
    }

    buf_size = config.stride * config.height;
    *ret |= onDumpBuffer(reinterpret_cast<void*>(addr),
                        filename, buf_size);

    return;
}

MVOID manual_setting_dump_deq_ops(deq_ops_param param,
    mean_list_struct *mean_list, MUINT32 *ret) {
    MUINT32 buf_size = 0;
    MUINT32 exp_tpye = 0;
    drl_sensorCfg *sensorCfg = NULL;
    unsigned char *buf_addr = NULL;
    char dumppath[256];
    char filename[256];
    char filename_tail[256];
    char appendix_name[PORT_NAME_SIZE];
    static MINT32 dump_img_id = -1;
    static MBOOL dump_caopture_before = MFALSE;
    sal_config config = param.config;
    MUINT16 vc_feature = param.vc_feature;
    MVOID *addr = param.addr;
    MUINT32 frame_idx = param.frame_idx;
    MUINT32 dump_delay_id = 0;

#define DUMP_PREFIX "/data/cameradump_"

    dumppath[0] = '\0';
    filename[0] = '\0';
    filename_tail[0] = '\0';
    appendix_name[0] = '\0';
    sensorCfg = drl_sensorCfg::getInstance();

    if (ret == NULL) {
        LOG_ERR("ret is null\n");
        return;
    }

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is null\n");
        *ret |= MTRUE;
        return;
    }

    if (!dump_caopture_before) {
        *ret |= dump_captured_info(config.sensorInfo_name,
                              config.dumpPath);
        dump_caopture_before = MTRUE;
    }

    if (frame_idx < START_DUMP_FRAME) {
        LOG_MSG("skip dumping dummy frame %u\n", frame_idx);
        return;
    }

    if (sensorCfg->setting_list.front().skip_frame)
        dump_delay_id = 1;

    if (sensorCfg->setting_list.at(frame_idx).skip_frame != dump_delay_id) {
        LOG_MSG(" delay frame %u\n",
            sensorCfg->setting_list.at(frame_idx).skip_frame);
        return;
    }

    if (config.dumpPath == NULL) {
        // default dump path
        if (snprintf(dumppath, sizeof(dumppath), "%s%s/",
            DUMP_PREFIX, "camio") < 0) {
            LOG_ERR("snprintf compose dumppath failed\n");
            *ret |= MTRUE;
            return;
        }
    } else {
        if (snprintf(dumppath, sizeof(dumppath), "%s/", config.dumpPath) < 0) {
            LOG_ERR("snprintf compose dumppath failed\n");
            *ret |= MTRUE;
            return;
        }
    }

    if (_mkdir_p(dumppath)) {
        LOG_ERR("mkdir fail (%s)\n", dumppath);
        *ret |= MTRUE;
        return;
    }

    if (vc_feature >= VC_RAW_NE_W_DATA &&
        vc_feature <= VC_RAW_SE_W_DATA) {
        if (snprintf(appendix_name,
            sizeof(appendix_name), "_W_") < 0) {
            LOG_ERR("snprintf compose appendix_name failed\n");
            *ret |= MTRUE;
            return;
        }
    }

    // Only increase when next frame
    if (vc_feature == VC_STAGGER_NE || vc_feature == VC_NONE)
        dump_img_id++;

    if (snprintf(filename_tail, sizeof(filename_tail),
        "%ux%u_%u_%u%s.%s",
        config.width,
        config.height,
        sensorCfg->bit_depth,
        sensorCfg->bayer_order,
        appendix_name,
        "raw") < 0) {
        LOG_ERR("snprintf compose filename failed\n");
        *ret |= MTRUE;
        return;
    }

    if (vc_to_exp_type(vc_feature, sensorCfg->exposure_num, exp_tpye)) {
        LOG_ERR("vc_to_exp_type failed\n");
        *ret |= MTRUE;
        return;
    }

    switch (exp_tpye) {
    case NE:
        if (snprintf(filename, sizeof(filename),
            "%s%04d-%d-%.1f-%.1f-%.1f__%s",
            dumppath,
            dump_img_id,
            NE,   // NE
            sensorCfg->setting_list.at(frame_idx + START_DUMP_FRAME).exp_NE,
            sensorCfg->setting_list.at(frame_idx + START_DUMP_FRAME).a_gain_NE
                / sensorCfg->min_gain,
            sensorCfg->setting_list.at(frame_idx + START_DUMP_FRAME).d_gain,
            filename_tail) < 0) {
            LOG_ERR("snprintf compose filename failed\n");
            *ret |= MTRUE;
            return;
        }
        break;
    case ME:
        if (snprintf(filename, sizeof(filename),
            "%s%04d-%d-%.1f-%.1f-%.1f__%s",
            dumppath,
            dump_img_id,
            ME,
            sensorCfg->setting_list.at(frame_idx + START_DUMP_FRAME).exp_ME,
            sensorCfg->setting_list.at(frame_idx + START_DUMP_FRAME).a_gain_ME /
                    sensorCfg->min_gain,
            sensorCfg->setting_list.at(frame_idx + START_DUMP_FRAME).d_gain,
            filename_tail) < 0) {
            LOG_ERR("snprintf compose filename failed\n");
            *ret |= MTRUE;
            return;
        }
        break;
    case SE:
        if (snprintf(filename, sizeof(filename),
            "%s%04d-%d-%.1f-%.1f-%.1f__%s",
            dumppath,
            dump_img_id,
            SE,
            sensorCfg->setting_list.at(frame_idx + START_DUMP_FRAME).exp_SE,
            sensorCfg->setting_list.at(frame_idx + START_DUMP_FRAME).a_gain_SE /
                    sensorCfg->min_gain,
            sensorCfg->setting_list.at(frame_idx + START_DUMP_FRAME).d_gain,
            filename_tail) < 0) {
            LOG_ERR("snprintf compose filename failed\n");
            *ret |= MTRUE;
            return;
        }
        break;
    default:
        LOG_ERR("exp_tpye(%u) is invalid\n", exp_tpye);
        *ret |= MTRUE;
        return;
    }

    buf_size = config.stride * config.height;
    *ret |= onDumpBuffer(reinterpret_cast<void*>(addr),
                        filename, buf_size);
    return;
}

MBOOL flicker_enq(MUINT32 frame_id) {
    drl_sensorCfg *sensorCfg = NULL;
    NSCam::IHalSensor* pHalSensor = NULL;
    MUINT32 u4FlickerInfo = 1;
#ifdef flicker_time_stamp
    MUINT32 sec = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::high_resolution_clock::now().time_since_epoch())
            .count();
    static MUINT32 prev_sec = 0;
#endif

    static MUINT32 set_flicker = MFALSE;

    if (set_flicker == 0) {
            sensorCfg = drl_sensorCfg::getInstance();
        if (sensorCfg == NULL) {
            LOG_ERR("sensorCfg is null\n");
            return MTRUE;
        }

        pHalSensor = sensorCfg->pHalSensor;
        if (sensorCfg == NULL) {
            LOG_ERR("sensorCfg is null\n");
            return MTRUE;
        }

        if (pHalSensor->sendCommand(NSCam::SENSOR_DEV_MAIN,
                                NSCam::SENSOR_CMD_SET_FLICKER_FRAME_RATE,
                                (MUINTPTR)&u4FlickerInfo,
                                0,
                                0)) {
            LOG_ERR("SENSOR_CMD_SET_FLICKER_FRAME_RATE fail\n");
        }
        set_flicker = MTRUE;
    }

#ifdef flicker_time_stamp
    LOG_MSG("filcker_en %d  time_stamp: %lu (ms)  sec: %lu prev_sec %lu\n",
        u4FlickerInfo,
        (prev_sec != 0)?(sec-prev_sec):sec,
        sec,
        prev_sec);
    prev_sec = sec;
#endif
    return MFALSE;
}

template<typename VALTYPE>
MBOOL set_ctrl_s_cid_ptr(int fd, __u32 cid, VALTYPE& val) {
    MBOOL ret = MFALSE;
    struct v4l2_ext_control ext_ctrl;
    struct v4l2_ext_controls ext_ctrls;

    memset(&ext_ctrl, 0, sizeof(ext_ctrl));
    memset(&ext_ctrls, 0, sizeof(ext_ctrls));

    ext_ctrl.id = cid;
    ext_ctrl.size = sizeof(VALTYPE);
    ext_ctrl.ptr = &val;
    ext_ctrls.count = 1;
    ext_ctrls.controls = &ext_ctrl;

    if (fd <= 0)
        LOG_ERR("fd is invalid\n");

    ret |= ::ioctl(fd, VIDIOC_S_EXT_CTRLS, &ext_ctrls);

    if (ret)
        LOG_ERR("ioctl VIDIOC_S_EXT_CTRLS return failed\n");

    return ret;
}

MBOOL set_random_shutter_gain(sensor_stream_test_cfg& test_cfg) {
    MBOOL ret = MFALSE;
    MUINT32 exposure_num = 0;
    struct mtk_hdr_ae ae_ctrl;
    unsigned int seed = time(NULL);

    memset(&ae_ctrl, 0, sizeof(ae_ctrl));
    exposure_num = (rand_r(&seed) % MAX_EXP_NUM) + 1;

    for (MUINT32 i = 0; i < exposure_num; i++) {
        ae_ctrl.gain.arr[i] = rand_r(&seed) % MAX_GAIN_RANGE;

        ae_ctrl.w_gain.arr[i] = rand_r(&seed) % MAX_GAIN_RANGE;
    }

    ret |= set_ctrl_s_cid_ptr(test_cfg.sensor_fd,
                       V4L2_CID_MTK_STAGGER_AE_CTRL,
                       ae_ctrl);

    if (ret == 0) {
        for (MUINT32 i = 0; i < exposure_num; i++) {
            LOG_MSG("  exposure.arr[%u] %lu\n", i, ae_ctrl.exposure.arr[i]);
            LOG_MSG("w_exposure.arr[%u] %lu\n", i, ae_ctrl.w_exposure.arr[i]);
        }

        for (MUINT32 i = 0; i < exposure_num; i++) {
            LOG_MSG("  gain.arr[%u] %u\n", i, ae_ctrl.gain.arr[i]);
            LOG_MSG("w_gain.arr[%u] %u\n", i, ae_ctrl.w_gain.arr[i]);
        }
        LOG_MSG("ioctl set V4L2_CID_MTK_STAGGER_AE_CTRL successful\n");
    }

    return ret;
}

MBOOL set_mbus(const int sensor_fd, MUINT32 scneario) {
    struct v4l2_subdev_format sf;
    ::memset(&sf, 0, sizeof(sf));

    sf.pad = 0;
    sf.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    sf.format.width = 0;
    sf.format.height = 0;
    sf.format.code = 0x10000000 | (scneario << 16);

    if (sensor_fd <= 0) {
        LOG_ERR("sensor_fd is invalid\n");
        return MTRUE;
    }

    if (::ioctl(sensor_fd, VIDIOC_SUBDEV_S_FMT, &sf)) {
        LOG_ERR("set VIDIOC_SUBDEV_S_FMT is failed\n");
        return MTRUE;
    }

    LOG_MSG("set sensor mode %u with format code 0x%08x\n",
            scneario,
            sf.format.code);
    return MFALSE;
}

MBOOL set_ctrl_s_cid_val(int fd, __u32 cid, __u32 val) {
    MBOOL ret = MFALSE;
    struct v4l2_ext_control ext_ctrl;
    struct v4l2_ext_controls ext_ctrls;

    memset(&ext_ctrl, 0, sizeof(ext_ctrl));
    memset(&ext_ctrls, 0, sizeof(ext_ctrls));

    ext_ctrl.id = cid;
    ext_ctrl.value64 = val;

    ext_ctrls.count = 1;
    ext_ctrls.controls = &ext_ctrl;

    if (fd <= 0)
        LOG_ERR("fd is invalid\n");

    ret |= ::ioctl(fd, VIDIOC_S_EXT_CTRLS, &ext_ctrls);

    if (ret)
        LOG_ERR("ioctl VIDIOC_S_EXT_CTRLS return failed\n");

    return ret;
}

MBOOL try_get_seninf_info(const sensor_stream_test_cfg& test_cfg) {
    MUINT32 const tried_run_repeat_num = 3;
    mtk_seninf_debug_result seninf_debug_result;

    for (MUINT32 j = 0; j < tried_run_repeat_num; j++) {
        if (get_seninf_debug_info(test_cfg.seninf_fd,
            seninf_debug_result) < 0) {
            LOG_ERR("get_seninf_debug_info\n");
            return MTRUE;
        }
    }
    return MFALSE;
}

MBOOL set_random_anti_flicker(sensor_stream_test_cfg& test_cfg) {
    MBOOL ret = MFALSE;
    unsigned int seed = time(NULL);
    MUINT32 const max_en_range = 2;  // only 1 or 0
    MUINT64 flicker_en = rand_r(&seed) % max_en_range;

    ret |= set_ctrl_s_cid_val(test_cfg.sensor_fd,
                              V4L2_CID_MTK_ANTI_FLICKER,
                              flicker_en);

    if (ret == 0) {
        LOG_MSG("flicker_en %lu\n", flicker_en);
        LOG_MSG("ioctl set V4L2_CID_MTK_ANTI_FLICKER successful\n");
    }
    return ret;
}

void delay(MUINT32 milliseconds) {
    MUINT64 pause = 1;
    clock_t now, then;
    pause *= (CLOCKS_PER_SEC / 1000);
    pause *= milliseconds;
    now = then = clock();
    while ((now - then) < pause)
        now = clock();
}

MBOOL set_random_max_frame_rate(sensor_stream_test_cfg& test_cfg) {
    unsigned int seed = time(NULL);
    MUINT32 const max_fps_range = 3000;  // fps 300
    MBOOL ret = MFALSE;
    MUINT64 fps = 0;
    MUINT32 last_long_frame_druation = 0;
    MUINT32 frame_duration_in_ms_temp = 0;
    MUINT32 frame_duration_in_ms = 1;
    auto const time_stamp_begin = std::chrono::system_clock::now();
    auto time_stamp_end = std::chrono::system_clock::now();
    std::chrono::duration<double> duration =
                time_stamp_end - time_stamp_begin;

    fps = rand_r(&seed) % max_fps_range;
    ret |= set_ctrl_s_cid_val(test_cfg.sensor_fd,
                              V4L2_CID_MTK_MAX_FPS,
                              fps);

    if (fps != 0) {
        frame_duration_in_ms_temp = (1000 * 10) / fps;
        LOG_MSG("frame_duration_in_ms %u\n", frame_duration_in_ms_temp);
    }

    if (last_long_frame_druation > frame_duration_in_ms_temp)
        frame_duration_in_ms = last_long_frame_druation;

    if (ret == 0) {
        LOG_MSG("fps %lu\n", fps);
        LOG_MSG("ioctl set V4L2_CID_MTK_MAX_FPS successful\n");
        delay(3 * frame_duration_in_ms);
        frame_duration_in_ms = frame_duration_in_ms_temp;
    }

    return ret;
}

MBOOL seamless_init(sensor_stream_test_cfg& test_cfg) {
    MBOOL ret = MFALSE;
    NSCam::IHalSensor* pHalSensor = test_cfg.pHalSensor;
    struct mtk_seamless_target_scenarios seamless_target;
    std::vector<MUINT32> target_scenario;

    if (pHalSensor == NULL) {
        LOG_ERR("pHalSensor is NULL\n");
        return MTRUE;
    }

    /* set adaptor to merge vc_info */
    pHalSensor->sendCommand(test_cfg.sensor_hal_id,
                            NSCam::SENSOR_CMD_GET_SEAMLESS_SCENARIOS,
                            (MUINTPTR)&test_cfg.scenario,
                            (MUINTPTR)&target_scenario,
                            0);

    for (MUINT32 i =0; i< target_scenario.size(); i++) {
        LOG_MSG("target_scenario[%u] = %u\n", i, target_scenario.at(i));
    }


    memset(&seamless_target, 0, sizeof(seamless_target));
    seamless_target.count = target_scenario.size();
    seamless_target.target_scenario_ids = target_scenario.data();

    ret |= set_ctrl_s_cid_ptr(test_cfg.sensor_fd,
                              V4L2_CID_SEAMLESS_SCENARIOS,
                              seamless_target);

    if (ret == 0) {
        LOG_MSG("ioctl set V4L2_CID_SEAMLESS_SCENARIOS, VC merge successful\n");
    }

    return ret;
}

MBOOL set_random_seamless(sensor_stream_test_cfg& test_cfg) {
    MBOOL ret = MFALSE;
    unsigned int seed = time(NULL);
    NSCam::IHalSensor* pHalSensor = test_cfg.pHalSensor;
    struct mtk_seamless_switch_param seamless_cfg;
    MUINT32 exp_num = 0;

    memset(&seamless_cfg, 0, sizeof(seamless_cfg));

    seamless_cfg.target_scenario_id = rand_r(&seed) % SENSOR_SCENARIO_ID_MAX;
    exp_num = rand_r(&seed) % MAX_EXP_NUM;

    for (MUINT32 i = 0; i < exp_num; i++) {
        seamless_cfg.ae_ctrl[0].exposure.arr[i]= rand_r(&seed) % MAX_EXP_RANGE;
        seamless_cfg.ae_ctrl[0].w_exposure.arr[i]=
                                            rand_r(&seed) % MAX_EXP_RANGE;
        seamless_cfg.ae_ctrl[0].gain.arr[i]= rand_r(&seed) % MAX_GAIN_RANGE;
        seamless_cfg.ae_ctrl[0].w_gain.arr[i]= rand_r(&seed) % MAX_GAIN_RANGE;

        seamless_cfg.ae_ctrl[1].exposure.arr[i]= rand_r(&seed) % MAX_EXP_RANGE;
        seamless_cfg.ae_ctrl[1].w_exposure.arr[i]=
                                                rand_r(&seed) % MAX_EXP_RANGE;
        seamless_cfg.ae_ctrl[1].gain.arr[i]= rand_r(&seed) %  MAX_GAIN_RANGE;
        seamless_cfg.ae_ctrl[1].w_gain.arr[i]= rand_r(&seed) % MAX_GAIN_RANGE;
    }

    ret |= set_ctrl_s_cid_ptr(test_cfg.sensor_fd,
                              V4L2_CID_START_SEAMLESS_SWITCH,
                              seamless_cfg);

    if (ret == 0) {
        for (MUINT32 i = 0; i < 2; i++) {
            for (MUINT32 j = 0; j < exp_num; j++) {
                LOG_MSG("frame %u  exposure.arr[%u] %lu\n", i, j,
                    seamless_cfg.ae_ctrl[i].exposure.arr[j]);
                LOG_MSG("frame %u w_exposure.arr[%u] %lu\n", i, j,
                    seamless_cfg.ae_ctrl[i].w_exposure.arr[j]);
                LOG_MSG("frame %u gain.arr[%u] %u\n", i, j,
                    seamless_cfg.ae_ctrl[i].gain.arr[j]);
                LOG_MSG("frame %u w_gain.arr[%u] %u\n", i, j,
                    seamless_cfg.ae_ctrl[i].w_gain.arr[j]);
            }
        }

        test_cfg.scenario = seamless_cfg.target_scenario_id;
        LOG_MSG("set seamless scenario %u successful\n",
            seamless_cfg.target_scenario_id);
        LOG_MSG("ioctl set V4L2_CID_START_SEAMLESS_SWITCH successful\n");
    }

    try_get_seninf_info(test_cfg);

    return ret;
}

MBOOL get_vcinfo_by_scenario(sensor_stream_test_cfg& test_cfg) {
    // Reference: vendor/mediatek/proprietary/hardware/mtkcam-core/ \
    // hw/sensor/imgsensor_drv.cpp
    struct SENSOR_VC_INFO2_STRUCT vcInfo2;
    struct mtk_vcinfo_by_scenario info;
    MUINT32 fd = 0;

    fd = test_cfg.sensor_fd;
    info.scenario_id = test_cfg.scenario;
    info.p_vcinfo = &vcInfo2;
    ::memset(&vcInfo2, 0, sizeof(vcInfo2));

    if (::ioctl(fd, VIDIOC_MTK_G_VCINFO_BY_SCENARIO, &info) < 0) {
        LOG_ERR("VIDIOC_MTK_G_VCINFO_BY_SCENARIO failed: %s", strerror(errno));
        return MTRUE;
    }

    // prevent calling this api several times
    test_cfg.cur_vc_info.clear();

    for (int i = 0; i < 8; i++) {
        if (vcInfo2.vc_info[i].VC_FEATURE < VC_MAX_NUM &&
            vcInfo2.vc_info[i].VC_SIZEH_PIXEL != 0 &&
            vcInfo2.vc_info[i].VC_SIZEV != 0) {
            test_cfg.cur_vc_info.push_back(vcInfo2.vc_info[i]);
        }
    }

  return MFALSE;
}

MBOOL set_random_sensor_mode(sensor_stream_test_cfg& test_cfg) {
    int new_seninf_fd;
    MUINT32 new_scenario = 0;
    unsigned int seed;
    int _seed = time(NULL);

    if (_seed < 0) {
        LOG_ERR("time() return failed\n");
        return MTRUE;
    }
    seed = _seed;

    //  streamoff seninf
    if (streamoff(test_cfg.sensor_fix_id, test_cfg.seninf_fd)) {
        LOG_ERR("streamoff return failed\n");
        return MTRUE;
    }

    for (MUINT32 i = 0; i < test_cfg.opened_seninf_fd.size(); i++) {
        int _seninf = test_cfg.opened_seninf_fd.at(i);
        if (_seninf == test_cfg.seninf_fd) {
            ::close(_seninf);
            test_cfg.opened_seninf_fd.erase(
                        test_cfg.opened_seninf_fd.begin() + i);
        }
    }

    new_scenario = rand_r(&seed) % SENSOR_SCENARIO_ID_MAX;

    /*temp for skip DCG AP merge mode due to sof issue*/
    while ((new_scenario == 28) || (new_scenario == 29))
            new_scenario = rand_r(&seed) % SENSOR_SCENARIO_ID_MAX;

    // set new sensor mode
    if (set_mbus(test_cfg.sensor_fd, new_scenario)) {
        LOG_ERR("set_mbus return failed\n");
        return MTRUE;
    }

    /*update new sensor mode*/
    test_cfg.scenario = new_scenario;

    if (set_max_fps(test_cfg)) {
        LOG_ERR("set_max_fps return failed\n");
        return MTRUE;
    }

    if (set_default_ae_ctrl(test_cfg)) {
        LOG_ERR("set_max_fps return failed\n");
        return MTRUE;
    }

    /*update seeamless merge scenario*/
    seamless_init(test_cfg);

    new_seninf_fd = streamon(test_cfg.sensor_fix_id);

    if (new_seninf_fd < 0) {
        LOG_ERR("streamon return failed\n");
        return MTRUE;
    }
    LOG_MSG("streamon new scenario %u is successful\n", new_scenario);

    test_cfg.opened_seninf_fd.push_back(new_seninf_fd);
    test_cfg.seninf_fd = new_seninf_fd;

    try_get_seninf_info(test_cfg);

    return MFALSE;
}

MBOOL do_random_sensor_setting(sensor_stream_test_cfg& test_cfg) {
    MUINT32 ret = MFALSE;
    MUINT32 target_ops = 0;
    unsigned int seed = time(NULL);
    steam_on_test_ops random_ctrl_table[] = {
        set_random_shutter_gain,
        set_random_max_frame_rate,
        set_random_anti_flicker,
        // set_random_seamless,
        set_random_sensor_mode,
    };
    MUINT32 const table_len =
            sizeof(random_ctrl_table) / sizeof (steam_on_test_ops);

    target_ops = rand_r(&seed) % table_len;

    if (random_ctrl_table[target_ops](test_cfg)) {
        LOG_ERR("do random_ctrl_table[%u] failed \n", target_ops);
        ret |= MTRUE;
    }

    return ret;
}

MBOOL test_sensor_stability(sensor_stream_test_cfg& test_cfg) {
    mtk_seninf_debug_result seninf_debug_result;
    MUINT64 _target_test_period = 0;
    MUINT32 ret = MFALSE;
    MUINT32 cust_target_test_period = test_cfg.arg_1;
    MUINT32 const test_case = test_cfg.arg_2;

#define target_testing_period_in_sec 1800.00  // 30 min

    try_get_seninf_info(test_cfg);

    auto const time_stamp_begin = std::chrono::system_clock::now();
    auto time_stamp_end = std::chrono::system_clock::now();
    std::chrono::duration<double> duration =
                time_stamp_end - time_stamp_begin;

    // start evalueation
    LOG_MSG("sensor stress test start !!\n");
    _target_test_period = (cust_target_test_period) ?
                cust_target_test_period : target_testing_period_in_sec;

    while (duration.count() < _target_test_period) {
        switch (test_case) {
            case TEST_STABILITY_MONKEY: {
                if (do_random_sensor_setting(test_cfg)) {
                    LOG_ERR("sensor_stability_eval return failed\n");
                    ret |= MTRUE;
                }
                break;
            }
            default:
                break;
        }

        get_vcinfo_by_scenario(test_cfg);

        if (get_seninf_debug_info(test_cfg.seninf_fd,
            seninf_debug_result) < 0) {
            LOG_ERR("get_seninf_debug_info\n");
            return MTRUE;
        }

        time_stamp_end = std::chrono::system_clock::now();
        duration = time_stamp_end - time_stamp_begin;

        LOG_MSG("testing period %f sec, target test period %llu sec\n",
                duration.count(), _target_test_period);

        ret |= sensor_stability_eval(test_cfg, seninf_debug_result);

        if (ret) {
            LOG_ERR("sensor_stability_eval return failed\n");
            break;
        }
    }
    return ret;
}

MBOOL sensor_profile_eval(mtk_sensor_profile sensor_profile) {
    MBOOL ret = MFALSE;
    MDOUBLE i2c_expected_time_ms;
    MDOUBLE const i2c_pass_tol = 0.3;  // 30% for tol
    MDOUBLE i2c_upper_buget;
    MDOUBLE i2c_lower_buget;
    MDOUBLE i2c_estimate_ms;

    LOG_MSG("---------sensor profile dum---------\n");
    LOG_MSG("i2c_init_period: %llu ns, table_len: %d\n",
            sensor_profile.i2c_init_period,
            sensor_profile.i2c_init_table_len);

    LOG_MSG("i2c_cfg_period: %llu ns, table_len: %d\n",
            sensor_profile.i2c_cfg_period,
            sensor_profile.i2c_cfg_table_len);

    LOG_MSG("hw_power_on_period: %llu ns\n",
            sensor_profile.hw_power_on_period);

    LOG_MSG("-----------------------------------\n\n\n");

    i2c_expected_time_ms =
        get_i2c_expected_time(sensor_profile.i2c_init_table_len);

    i2c_upper_buget = (1 + i2c_pass_tol) * i2c_expected_time_ms;
    i2c_lower_buget = (1 - i2c_pass_tol) * i2c_expected_time_ms;
    i2c_estimate_ms = (MDOUBLE)sensor_profile.i2c_init_period / 1000000;

    if (i2c_estimate_ms > i2c_upper_buget ||
        i2c_estimate_ms < i2c_lower_buget) {
        LOG_ERR("i2c_init_period (%f ms) exceed excepted time (%f ms)\n",
            i2c_estimate_ms,
            i2c_expected_time_ms);
        ret |= MTRUE;
    } else {
        LOG_MSG(
            "i2c_init_period (%f ms), excepted time (%f ms) --- checked pass\n",
            i2c_estimate_ms,
            i2c_expected_time_ms);
    }


    i2c_expected_time_ms =
        get_i2c_expected_time(sensor_profile.i2c_cfg_table_len);

    i2c_upper_buget = (1 + i2c_pass_tol) * i2c_expected_time_ms;
    i2c_lower_buget = (1 - i2c_pass_tol) * i2c_expected_time_ms;
    i2c_estimate_ms = (MDOUBLE)sensor_profile.i2c_cfg_period / 1000000;

    if (i2c_estimate_ms > i2c_upper_buget ||
        i2c_estimate_ms < i2c_lower_buget) {
        LOG_ERR("i2c_cfg_period (%f ms) exceed excepted time (%f ms)\n",
            i2c_estimate_ms,
            i2c_expected_time_ms);
        ret |= MTRUE;
    } else {
        LOG_MSG(
            "i2c_cfg_period (%f ms), excepted time (%f ms) ---- checked pass\n",
            i2c_estimate_ms,
            i2c_expected_time_ms);
    }

    return ret;
}

MBOOL get_framelength_us(MINT32 seninf_fd,
    MINT32 sensor_idx, MINT64 *framelength_us) {
    MBOOL ret = MFALSE;
    MINT64 *ts[4]={0};
    static MINT64 last_ts0 = (MINT64)ts[0];
    MINT64 current_framelength_us = 0;
    while (((MINT64)ts[0] == 0) |
           ((MINT64)ts[1] == 0) |
           ((MINT64)ts[0] - (MINT64)ts[1] < 0) |
           (last_ts0 == (MINT64)ts[0]) ) {
        if (get_tsrec_timestamp(seninf_fd, sensor_idx, ts)) {
            LOG_ERR("get_tsrec_timestamp return failed\n");
            ret |= MTRUE;
        }
    }

    last_ts0 = (MINT64)ts[0];  // avoid getting the same ts with the last time.
    current_framelength_us = (MINT64)ts[0] - (MINT64)ts[1];
    *framelength_us = current_framelength_us;

    LOG_MSG("ts=%lld %lld %lld %lld ts[0]-ts[1]=%lld\n",
            (MINT64)ts[0],
            (MINT64)ts[1],
            (MINT64)ts[2],
            (MINT64)ts[3],
            current_framelength_us);
    return ret;
}

MBOOL test_flicker(sensor_stream_test_cfg& test_cfg) {
    MBOOL ret = MFALSE;
    MINT32 fps;
    MINT64 *ts[4]={0};
    static MINT64 last_ts0 = (MINT64)ts[0];
    MINT64 framelength_us_before, framelength_us_after;

    if (get_sensor_default_maxframerate(
            test_cfg.sensor_fd, test_cfg.scenario, &fps)) {
        LOG_ERR("get_sensor_default_maxframerate return failed\n");
        ret |= MTRUE;
    }

    for (MUINT32 i = 0; i < 10; i++) {
        LOG_MSG("[TEST_FLICKER %u ]", i);
        // framelength before auto flicker
        while (((MINT64)ts[0] == 0) |
               ((MINT64)ts[1] == 0) |
               ((MINT64)ts[0] - (MINT64)ts[1] < 0) |
               (last_ts0 == (MINT64)ts[0]) ) {
            if (get_tsrec_timestamp(
                    test_cfg.seninf_fd, test_cfg.sensor_fix_id, ts)) {
                LOG_ERR("get_tsrec_timestamp return failed\n");
                ret |= MTRUE;
            }
        }
        last_ts0 = (MINT64)ts[0];
        framelength_us_before = (MINT64)ts[0] - (MINT64)ts[1];
        LOG_MSG("ts=%lld %lld %lld %lld frame_length before=%lld\n",
            (MINT64)ts[0],
            (MINT64)ts[1],
            (MINT64)ts[2],
            (MINT64)ts[3],
            framelength_us_before);

        // enable flicker
        if (set_ctrl_s_cid_val(
                test_cfg.sensor_fd, V4L2_CID_MTK_ANTI_FLICKER, 1)) {
            LOG_ERR("ioctl set V4L2_CID_MTK_ANTI_FLICKER failed\n");
            ret |= MTRUE;
        }
        // set shutter
        if (sensor_ctrl_s_ae_ctrl(
                test_cfg.sensor_fd, 20, 19, 18, 15, 14, 13))  {
            LOG_ERR("ioctl set ae ctrl VIDIOC_S_EXT_CTRLS failed\n");
            ret |= MTRUE;
        }

        // delay until auto flicker enable
        while (((MINT64)ts[0] == 0) |
               ((MINT64)ts[1] == 0) |
               ((MINT64)ts[0] - (MINT64)ts[1] < 0) |
               (last_ts0 - (MINT64)ts[3] >= 0)) {
            if (get_tsrec_timestamp(test_cfg.seninf_fd,
                test_cfg.sensor_fix_id, ts)) {
                LOG_ERR("get_tsrec_timestamp return failed\n");
                ret |= MTRUE;
            }
        }
        last_ts0 = (MINT64)ts[0];
        framelength_us_after = (MINT64)ts[0] - (MINT64)ts[1];


        // framelength before auto flicker
        while (((MINT64)ts[0] == 0) |
               ((MINT64)ts[1] == 0) |
               ((MINT64)ts[0] - (MINT64)ts[1] < 0) |
               (last_ts0 == (MINT64)ts[0]) ) {
            if (get_tsrec_timestamp(test_cfg.seninf_fd,
                test_cfg.sensor_fix_id, ts)) {
                LOG_ERR("get_tsrec_timestamp return failed\n");
                ret |= MTRUE;
            }
        }
        last_ts0 = (MINT64)ts[0];
        LOG_MSG("ts=%lld %lld %lld %lld framerate after=%lld \n",
            (MINT64)ts[0],
            (MINT64)ts[1],
            (MINT64)ts[2],
            (MINT64)ts[3],
            framelength_us_after);

        // disable flicker
        if (set_ctrl_s_cid_val(test_cfg.sensor_fd,
                               V4L2_CID_MTK_ANTI_FLICKER,
                               0)) {
            LOG_ERR("ioctl set V4L2_CID_MTK_ANTI_FLICKER failed\n");
            ret |= MTRUE;
        }

        // set max fps to default value
        if (set_ctrl_s_cid_val(test_cfg.sensor_fd,
                               V4L2_CID_MTK_MAX_FPS,
                               fps)) {
            LOG_ERR("ioctl set V4L2_CID_MTK_MAX_FPS failed\n");
            ret |= MTRUE;
        }

        // delay until max fps enable
        while (((MINT64)ts[0] == 0) |
               ((MINT64)ts[1] == 0) |
               ((MINT64)ts[0] - (MINT64)ts[1] < 0) |
               (last_ts0 - (MINT64)ts[3] >= 0)) {
            if (get_tsrec_timestamp(test_cfg.seninf_fd,
                                    test_cfg.sensor_fix_id,
                                    ts)) {
                LOG_ERR("get_tsrec_timestamp return failed\n");
                ret |= MTRUE;
            }
        }

        last_ts0 = (MINT64)ts[0];

        // evaluation
        if (auto_flicker_eval(
                framelength_us_before, framelength_us_after)) {
            ret |= MTRUE;
            LOG_MSG("------ This frame test fail (%u) ------ \n", i);
            break;
        }
    }
    return ret;
}

MBOOL auto_flicker_eval(
    MINT64 framelength_us_before, MINT64 framelength_us_after) {
    MBOOL ret = MFALSE;
    MDOUBLE framerate_before, framerate_after, target_framerate_after;
    MDOUBLE fl_upper_bound, fl_lower_bound;
    MDOUBLE fl_tol = 0.005;

    framerate_before = (MDOUBLE)(10 * 1 / (framelength_us_before*0.000001));
    framerate_after = (MDOUBLE)(10 * 1 / (framelength_us_after*0.000001));
    target_framerate_after = framerate_after;

    if (framerate_before > 592 && framerate_before <= 607)
        target_framerate_after = 592;

    else if (framerate_before > 296 && framerate_before <= 305)
        target_framerate_after = 296;

    else if (framerate_before > 246 && framerate_before <= 253)
        target_framerate_after = 246;

    else if (framerate_before > 236 && framerate_before <= 243)
        target_framerate_after = 236;

    else if (framerate_before > 146 && framerate_before <= 153)
        target_framerate_after = 146;

    fl_upper_bound = (MDOUBLE)((1 + fl_tol) * (MDOUBLE)target_framerate_after);
    fl_lower_bound = (MDOUBLE)((1 - fl_tol) * (MDOUBLE)target_framerate_after);

    if (!((framerate_after <= fl_upper_bound) &&
            (framerate_after >= fl_lower_bound))) {
        LOG_ERR("target_framerate_after varition is invalid\n");
        ret |= MTRUE;
    }

    LOG_MSG("[evaluation auto flicker]before=%f, after=%f, Expected=(%f,%f)\n",
            framerate_before,
            framerate_after,
            fl_lower_bound, fl_upper_bound);

    return ret;
}

MBOOL sensor_fps_eval(sensor_stream_test_cfg& test_cfg,
                      MINT64 fll_result) {
    MBOOL ret = MFALSE;
    MDOUBLE const fps_tol = 0.02;
    MINT32 fps = 0;
    MDOUBLE fps_upper_buget;
    MDOUBLE fps_lower_buget;
    MUINT64 exp_framelength_us;

    if (get_sensor_default_maxframerate(
            test_cfg.sensor_fd, test_cfg.scenario, &fps)) {
        LOG_ERR("get_sensor_default_maxframerate return failed\n");
        ret |= MTRUE;
    }

    LOG_MSG("expected fps %d\n", fps);

    exp_framelength_us = (MINT64)(1000000 / ((MINT32)fps * 0.1));
    fps_upper_buget = (MDOUBLE)((1 + fps_tol) * exp_framelength_us);
    fps_lower_buget = (MDOUBLE)((1 - fps_tol) * exp_framelength_us);

    if (fll_result > fps_upper_buget ||
        fll_result < fps_lower_buget) {
        ret |= MTRUE;
        LOG_ERR(
                "fll (%lld) exceed accept range %f - %f ---- checked failed\n",
                fll_result,
                fps_upper_buget,
                fps_lower_buget);
    } else {
        LOG_MSG(
                "fll (%lld) accept range %f - %f ---- checked pass\n"
                , fll_result
                , fps_upper_buget
                , fps_lower_buget);
    }

    return ret;
}

MBOOL test_sensor_fps(sensor_stream_test_cfg& test_cfg) {
    MBOOL ret = MFALSE;
    MINT64 framelength_us;

    for (MUINT32 i = 0; i < 100; i++) {
        if (get_framelength_us(
                test_cfg.seninf_fd,
                test_cfg.sensor_fix_id,
                &framelength_us)) {
            LOG_ERR("get_framelength_us return failed\n");
            ret |= MTRUE;
        }

        if (sensor_fps_eval(test_cfg, framelength_us)) {
            LOG_ERR("sensor_fps_eval failed\n");
            ret |= MTRUE;
        }
    }
    return ret;
}

MBOOL sensor_mipi_eval(sensor_stream_test_cfg& test_cfg,
        const mtk_seninf_debug_result& result) {
    MDOUBLE const mipi_tol = 0.02;
    MUINT32 ret = MFALSE;
    MUINT32 expect_mipi_rate;
    MDOUBLE mipi_upper_buget;
    MDOUBLE mipi_lower_buget;
    NSCam::IHalSensor* pHalSensor = NULL;

    if (&test_cfg == NULL) {
        LOG_ERR("test_cfg is NULL\n");
        return MTRUE;
    }

    pHalSensor = test_cfg.pHalSensor;
    if (pHalSensor == NULL) {
        LOG_ERR("pHalSensor is NULL\n");
        return MTRUE;
    }

    pHalSensor->sendCommand(test_cfg.sensor_hal_id,
                            NSCam::SENSOR_CMD_GET_MIPI_PIXEL_RATE,
                            (MUINTPTR)&test_cfg.scenario,
                            (MUINTPTR)&expect_mipi_rate,
                            0);
    LOG_MSG("---------sensor info dum---------\n");

    mipi_upper_buget = (MDOUBLE)((1 + mipi_tol) * (MDOUBLE)expect_mipi_rate);
    mipi_lower_buget = (MDOUBLE)((1 - mipi_tol) * (MDOUBLE)expect_mipi_rate);

     LOG_MSG("expect_mipi_rate %u accept range %f - %f\n"
            , expect_mipi_rate
            , mipi_upper_buget
            , mipi_lower_buget);

    for (MUINT32 i = 0; i <= result.mux_result_cnt; i++) {
        mux_debug_result mux_result;

        if (i >= MAX_MUX_DEBUG_RESULT) {
            LOG_ERR("vc_cnt is exceed MAX_MUX_DEBUG_RESULT (%d)\n",
                MAX_MUX_DEBUG_RESULT);
            continue;
        }

        mux_result = result.mux_result[i];

        if (!(mux_result.vc_feature == VC_RAW_DATA))
                continue;

        LOG_MSG(
        "[%u] vc 0x%x dt 0x%x mipi_rate %llu vb: %llu(us), hb: %llu(us)\n",
            i,
            mux_result.vc,
            mux_result.dt,
            mux_result.mipi_pixel_rate,
            mux_result.vb_in_us,
            mux_result.hb_in_us);

        if (mux_result.mipi_pixel_rate > mipi_upper_buget ||
            mux_result.mipi_pixel_rate < mipi_lower_buget) {
            LOG_ERR(
                "mipi_rate (%llu) exceed accept range %f - %f\n",
                mux_result.mipi_pixel_rate,
                mipi_upper_buget,
                mipi_lower_buget);
            ret |= MTRUE;
        } else {
            LOG_MSG(
                "mipi_rate (%llu) accept range %f - %f ---- checked pass\n"
                , mux_result.mipi_pixel_rate
                , mipi_upper_buget
                , mipi_lower_buget);
        }
    }
    LOG_MSG("-----------------------------------\n\n\n");

    return ret;
}

MBOOL test_mipi_warm(sensor_stream_test_cfg& test_cfg) {
    mtk_seninf_debug_result seninf_debug_result;

    for (MUINT32 i = 0; i < 10; i ++) {
        if (get_seninf_debug_info(test_cfg.seninf_fd,
            seninf_debug_result) < 0) {
            LOG_ERR("get_seninf_debug_info failed\n");
            return MTRUE;
        }
    }
    return MFALSE;
}


MBOOL test_sensor_mipi(sensor_stream_test_cfg& test_cfg) {
#define target_testing_period_in_sec 30.00  // 30 sec
    mtk_seninf_debug_result seninf_debug_result;
    MUINT64 _target_test_period = 0;
    MUINT32 ret = MFALSE;
    MUINT32 cust_target_test_period = test_cfg.arg_1;
    MUINT32 const test_case = test_cfg.arg_2;

    auto const time_stamp_begin = std::chrono::system_clock::now();
    auto time_stamp_end = std::chrono::system_clock::now();
    std::chrono::duration<double> duration =
                time_stamp_end - time_stamp_begin;

    LOG_MSG("sensor mipi test start !!\n");
    _target_test_period = (cust_target_test_period) ?
                cust_target_test_period : target_testing_period_in_sec;

    if (test_mipi_warm(test_cfg)) {
        LOG_ERR("test_mipi_warm failed\n");
        return MTRUE;
    }

    while (duration.count() < _target_test_period) {
        get_vcinfo_by_scenario(test_cfg);

        if (get_seninf_debug_info(test_cfg.seninf_fd,
            seninf_debug_result) < 0) {
            LOG_ERR("get_seninf_debug_info failed\n");
            return MTRUE;
        }

        time_stamp_end = std::chrono::system_clock::now();
        duration = time_stamp_end - time_stamp_begin;

        LOG_MSG("testing period %f sec, target test period %llu sec\n",
                duration.count(), _target_test_period);

        if (sensor_mipi_eval(test_cfg, seninf_debug_result)) {
            LOG_ERR("sensor_stability_eval return failed\n");
            ret |= MTRUE;
            break;
        }
    }

    return ret;
}


MBOOL test_sensor_performance(sensor_stream_test_cfg& test_cfg) {
    MBOOL ret = MFALSE;
    mtk_sensor_profile sensor_profile;

    if (set_sensor_profile_en(test_cfg.sensor_fd, true)) {
        LOG_ERR("set_sensor_profile_en return failed\n");
        ret |= MTRUE;
    }

    if (get_sensor_profile(test_cfg.sensor_fd, sensor_profile)) {
        LOG_ERR("get_sensor_profile return failed\n");
        ret |= MTRUE;
    }

    memset(&sensor_profile, 0, sizeof(sensor_profile));

    if (sensor_profile_eval(sensor_profile)) {
        LOG_ERR("eval_sensor_profile return failed\n");
        ret |= MTRUE;
    }

    return ret;
}

MBOOL test_sensor_stream_on(sensor_test_struct& test_plan) {
    MBOOL ret = MFALSE;
    NSCam::IHalSensorList* const pHalSensorList = NSCam::IHalSensorList::get();
    NSCam::IHalSensor* pHalSensor = NULL;

    char const* const szCallerName = "R1";
    MINT32 seninf_fd = 0;
    MINT32 sensor_fd = 0;
    sensor_stream_test_cfg *cfg = &test_plan.cfg;

    pHalSensorList->searchSensors();
    MUINT32 const sensorNum = pHalSensorList->queryNumberOfSensors();

    for (MUINT32 i = 0; i < sensorNum; i++) {
        struct sensor_entity_info *sensor_info;
        struct subdev_entity_info *seninf_info;

        MINT32 sensorIndex = 0;
        MINT32 sensorFixIndex = 0;
        MINT32 sensorIndexDual = pHalSensorList->querySensorDevIdx(i);
        if (!(test_plan.sensor_dev & sensorIndexDual))
            continue;

        sensorIndex = i;
        pHalSensor = pHalSensorList->createSensor(szCallerName, sensorIndex);

        pHalSensorList->querySensorStaticInfo(
                            sensorIndexDual, &cfg->sensorStaticInfo);

        if (pHalSensor == NULL) {
            LOG_MSG("pHalSensor is null\n");
            return MTRUE;
        }

        sensorFixIndex = IMGSENSOR_SENSOR_DUAL2IDX(sensorIndexDual);

        const struct sensor_entity_info *info =
                        sensor_entity_get_info_by_idx(sensorFixIndex);

        if (info == NULL) {
            LOG_MSG("info is null\n");
            return MTRUE;
        }

        sensor_fd = ::open(info->devpath, O_RDWR);
        if (sensor_fd < 0) {
            LOG_MSG("open dev %s fd failed\n", info->devpath);
            return MTRUE;
        }

        if (set_sensor_profile_en(sensor_fd, true)) {
            LOG_ERR("set_sensor_profile_en return failed\n");
            ::close(sensor_fd);
            return MTRUE;
        }

        pHalSensor->powerOn(szCallerName, 1,
            reinterpret_cast<MUINT*>(&sensorIndex));

        //  disable the last setup link for update coming frmae desc

        cfg->pHalSensor = pHalSensor;
        cfg->sensor_fix_id = (MUINT32)sensorFixIndex;
        cfg->sensor_hal_id = (MUINT32)sensorIndexDual;
        cfg->sensor_fd = sensor_fd;

        if (set_mbus(sensor_fd, cfg->scenario)) {
            LOG_ERR("set_mbus return failed\n");
            ::close(sensor_fd);
            return MTRUE;
        }

        if (set_max_fps(test_plan.cfg)) {
            LOG_ERR("set_max_fps return failed\n");
            return MTRUE;
        }

        if (set_default_ae_ctrl(test_plan.cfg)) {
            LOG_ERR("set_max_fps return failed\n");
            return MTRUE;
        }

        seamless_init(test_plan.cfg);

        if (s_streamon(sensorFixIndex, seninf_fd, test_plan.test_id)) {
            LOG_ERR("s_streamon failed\n");
            ::close(sensor_fd);
            ::close(seninf_fd);
            return MTRUE;
        }

        if (seninf_fd == NULL) {
            LOG_ERR("seninf_fd failed\n");
            return MTRUE;
        }

        if (test_plan.test_id == TEST_001) {
            if (set_single_raw_streaming_en(seninf_fd , MFALSE)) {
                LOG_ERR("set_single_raw_streaming_en failed\n");
                ::close(sensor_fd);
                ::close(seninf_fd);
                return MTRUE;
            }
        }

        cfg->opened_seninf_fd.push_back(seninf_fd);
        cfg->seninf_fd = seninf_fd;

        ret |= test_plan.test_ops(test_plan.cfg);

        pHalSensor->powerOff(szCallerName, 1,
            reinterpret_cast<MUINT*>(&sensorIndex));
    }

    while (!cfg->opened_seninf_fd.empty()) {
        int fd = cfg->opened_seninf_fd.back();
        streamoff(cfg->sensor_fix_id, fd);
        ::close(fd);
        LOG_MSG("seninf_fd is stream off\n");
        cfg->opened_seninf_fd.pop_back();
    }

    ::close(sensor_fd);
    return ret;
}

MBOOL run_drl(MUINT32 sensor_dev, MUINT32 scenario,
    struct drl_test& test_instance,
    std::vector<mean_list_struct>& raw_mean_table) {
    timestamp segment_stamp;
    MUINT32 ret = MFALSE;
    drl_test_cfg test_cfg = test_instance.test_cfg;
    MUINT32 drl_test_case = test_cfg.drl_test_case;
    FILE *csv_file = NULL;
    drl_sensorCfg *sensorCfg = NULL;
    sal_config salCfg;
    char csv_name[100] = "\0";

    sensorCfg = drl_sensorCfg::getInstance();

    /* init raw mean table for each round */
    raw_mean_table.clear();

    if (check_input_scenario_is_vaild(sensor_dev, scenario)) {
        LOG_WRN("scen (%u) is invalid, skip the test\n", scenario);
        return MFALSE;
    }


    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        goto error_return;
    }

    if (&test_instance == 0) {
        LOG_ERR("test_instance dereference null pointers\n");
        goto error_return;
    }

    if (query_sensor_info(sensor_dev, scenario)) {
        LOG_ERR("query_sensor_info failed !\n");
        goto error_return;
    }

    if (test_instance.init(test_cfg)) {
        LOG_ERR("test_instance.init failed !\n");
        goto error_return;
    }

    if (get_max_valid_frame()) {
        LOG_ERR("get_max_valid_cfg_frame failed !\n");
        goto error_return;
    }

    if (bayer_order_mapping(sensorCfg->bayer_order,
                              sensorCfg->bit_depth,
                              salCfg.pixelformate)) {
        LOG_ERR("fail at bayer_order_mapping\n");
        goto error_return;
    }

    if (sal_sensor_dev_mapping(sensorCfg->sensorIndex, salCfg)) {
        LOG_ERR("sal_sensor_dev_mapping fail\n");
        goto error_return;
    }

    if (sensor_id_mapping(sensorCfg->sensorIndex, salCfg.sensor_idx)) {
        LOG_ERR("sal_sensor_dev_mapping fail\n");
        goto error_return;
    }

    if (set_isp_clk_ctrl_flow_en(sensorCfg->seninf_fd, true)) {
        LOG_ERR("set_isp_clk_ctrl_flow_en fail\n");
        goto error_return;
    }

    if (set_advance_control_by_scenario()) {
        LOG_ERR("set_advance_control_by_scenario fail\n");
        goto error_return;
    }

    salCfg.test_id = drl_test_case;
    salCfg.width = sensorCfg->img_w;
    salCfg.height = sensorCfg->img_h;
    salCfg.stride = 2 * sensorCfg->img_w;
    salCfg.scenario = sensorCfg->scenario;
    salCfg.dump_num = sensorCfg->setting_list.size();


    segment_stamp.start();
    ret |= dump_pure_raw(salCfg,
                test_instance.deq_ops,
                test_instance.enq_ops,
                raw_mean_table);
    LOG_MSG("[TimeStamp]  dump raw  %f\n", segment_stamp.get_druation());

    /* start evaluate the result and csv dump */
    switch (drl_test_case) {
        case IQ_SE_LINEARITY_REGION_TEST:
        case IQ_GAIN_TABLE_BY_SCENARIO:
        case IQ_BINNING_RATIO:
        case TEST_005:
        case TEST_006:
        case TEST_009:
        case TEST_010: {
            if (test_instance.test_cfg.trial_run) {
                    if (snprintf(csv_name, sizeof(csv_name),
                        "%s_Test0%02d_Scen_%d_Try_test.csv",
                        sensorCfg->sensor_name,
                        drl_test_case,
                        sensorCfg->scenario) < 0) {
                        LOG_ERR("snprintf compose csv_name failed\n");
                        goto error_return;
                    }
                } else {
                    if (snprintf(csv_name, sizeof(csv_name),
                        "%s_Test0%02d_Scen_%d__%d_to_%d.csv",
                        sensorCfg->sensor_name,
                        drl_test_case,
                        sensorCfg->scenario,
                        test_instance.test_cfg.start_val,
                        test_instance.test_cfg.end_val) < 0) {
                        LOG_ERR("snprintf compose csv_name failed\n");
                        goto error_return;
                    }
                }

            if (raw_mean_table.size()) {
                if (raw_mean_table.at(0).mean_table.size()
                    < MIN_COMPARE_FRAME_SIZE)
                    goto run_drl_return;
            }

            csv_file = file_create(CSV_PATH, csv_name, "w");

            for (MUINT32 i = 0; i < raw_mean_table.size(); i++) {
                MUINT32 exp_type = 0;
                char pad_name[PORT_NAME_SIZE];
                pad_name[0] = '\0';

                if (!is_valid_data_type(raw_mean_table.at(i).vc_feature))
                    continue;

                if (vc_to_pad_name(
                        raw_mean_table.at(i).vc_feature,
                        sensorCfg->exposure_num,
                        pad_name)) {
                    LOG_ERR("vc_to_pad_name fail\n");
                    goto error_return_1;
                }

                if (vc_to_exp_type(
                        raw_mean_table.at(i).vc_feature,
                        sensorCfg->exposure_num,
                        exp_type)) {
                    LOG_ERR("vc_to_exp_type fail\n");
                    goto error_return_1;
                }

                dump_mean_list_result(raw_mean_table.at(i));

                if (!test_instance.test_cfg.trial_run) {
                    if (test_instance.eval == NULL) {
                        LOG_ERR("test_instance.eval is null\n");
                        goto error_return_1;
                    }

                    segment_stamp.start();
                    if (test_instance.eval(
                        &raw_mean_table.at(i), exp_type, drl_test_case)) {
                        LOG_ERR("test_instance.eval failed !\n");
                        ret |= MTRUE;
                    }
                    LOG_MSG("[TimeStamp]  test_instance.eval  %f\n",
                        segment_stamp.get_druation());
                }

                switch (drl_test_case) {
                case TEST_009:
                    if (dump_CSV(csv_file, sensorCfg->scenario, drl_test_case,
                        raw_mean_table.at(i), exp_type, pad_name, IQ)) {
                        LOG_ERR("dump_CSV failed !\n");
                        ret |= MTRUE;
                    }
                    break;
                default:
                    if (dump_CSV(csv_file, sensorCfg->scenario, drl_test_case,
                        raw_mean_table.at(i), exp_type, pad_name, ITS)) {
                        LOG_ERR("dump_CSV failed !\n");
                        ret |= MTRUE;
                    }
                    break;
                }
            }
            file_close(csv_name, csv_file);
            break;
        }
        case MANUAL_SETTING:
        case TEST_002:
        default:
            break;
    }

run_drl_return:
    free_sensor_cfg_resoure(sensorCfg);
    return ret;

error_return_1:
    file_close(csv_name, csv_file);

error_return:
    free_sensor_cfg_resoure(sensorCfg);
    return MTRUE;
}
