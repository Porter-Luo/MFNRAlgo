// Copyright (c) 2020 MediaTek Inc.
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


#ifndef HW_SENSOR_TEST_DRL_SENSOR_TEST_CASE_H_
#define HW_SENSOR_TEST_DRL_SENSOR_TEST_CASE_H_

#include <kernel-headers/mtk_cam_seninf_control.h>
#include <drl_sensor_header.h>

#include <vector>

// DRL test function
MBOOL gain_linearity_init(const drl_test_cfg test_cfg);

MBOOL gain_table_linearity_init(const drl_test_cfg test_cfg);

MBOOL se_exp_linearity_init(const drl_test_cfg test_cfg);

MBOOL exp_linearity_init(const drl_test_cfg test_cfg);

MBOOL pure_raw_dump_init(const drl_test_cfg test_cfg);

MBOOL long_exp_linearity_init(const drl_test_cfg test_cfg);

MBOOL brightness_align_init(const drl_test_cfg test_cfg);

MBOOL bining_ratio_init(const drl_test_cfg test_cfg);

MBOOL perframe_ctl_init(const drl_test_cfg test_cfg);


// DRL evaluation function
MBOOL gain_linearity_eval(mean_list_struct* mean_list,
                          MUINT32 exp_tpye,
                          MUINT32 const drl_test_case);

MBOOL exp_linearity_eval(mean_list_struct* mean_list,
                         MUINT32 exp_tpye,
                         MUINT32 const drl_test_case);

MBOOL IQ_linearity_eval(mean_list_struct* mean_list,
                        MUINT32 exp_tpye,
                        MUINT32 const drl_test_case);

MBOOL IQ_bining_type_eval(mean_list_struct* mean_list,
                          MUINT32 exp_tpye,
                          MUINT32 const drl_test_case);

MBOOL IQ_bining_type_based_eval(mean_list_struct* mean_list,
                                MUINT32 exp_tpye,
                                MUINT32 const drl_test_case);

MBOOL sensor_stability_eval(sensor_stream_test_cfg& test_cfg,
        const mtk_seninf_debug_result& result);


// DRL deque function
MVOID linearity_deq(deq_ops_param param,
                    mean_list_struct *mean_list,
                    MUINT32 *ret);

MVOID manual_setting_dump_deq_ops(deq_ops_param param,
                                  mean_list_struct *mean_list,
                                  MUINT32 *ret);

MBOOL test_sensor_stability(sensor_stream_test_cfg& test_cfg);

MBOOL get_framelength_us(MINT32 seninf_fd,
                        MINT32 sensor_idx,
                        MINT64 *framelength_us);

MBOOL auto_flicker_eval(MINT64 framelength_us_before,
                        MINT64 framelength_us_after);

MBOOL test_flicker(sensor_stream_test_cfg& test_cfg);

MBOOL test_sensor_fps(sensor_stream_test_cfg& test_cfg);

MBOOL test_sensor_performance(sensor_stream_test_cfg& test_cfg);

MBOOL test_sensor_mipi(sensor_stream_test_cfg& test_cfg);

MBOOL test_sensor_stream_on(sensor_test_struct& test_plan);

MBOOL flicker_enq(MUINT32 frame_id);

MBOOL run_drl(MUINT32 sensor_dev,
                MUINT32 scenario,
                struct drl_test& test_instance,
                std::vector<mean_list_struct>& raw_mean_table);

#endif  // HW_SENSOR_TEST_DRL_SENSOR_TEST_CASE_H_
