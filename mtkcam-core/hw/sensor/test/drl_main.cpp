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

#include <test/drl_main.h>

#ifndef SENTEST_LEGACY
#include <test/drl_sensor_test_case.h>
#include <test/drl_utility.h>
#else
#include <test/sentest_legacy/drl_sensor_test.h>
#endif  // SENTEST_LEGACY

#include <vector>
#include <chrono>
#include <thread>

#define BUF_SIZE 4096

FILE *report   = NULL;
FILE *log_file = NULL;

MBOOL sentest_v2(int argc, char** argv) {
  MUINT32 ret = MFALSE;
  MUINT32 sensorDev = 0;
  MUINT32 scenario = 0;
  MUINT32 drl_test_case = 0;
  MUINT32 arg_1 = 0;
  MUINT32 arg_2 = 0;
  MUINT32 arg_3 = 0;
  MUINT32 arg_4 = 0;
  timestamp main_stamp;
  timestamp segment_stamp;
  char log_name[40] = "\0";
  char fileName[256] = "\0";

  if (argc > DEVICES_ID)
    sensorDev = atoi(argv[DEVICES_ID]);
  if (argc > SCENARIO)
    scenario = atoi(argv[SCENARIO]);
  if (argc > DRL_TEST_ID)
    drl_test_case = atoi(argv[DRL_TEST_ID]);
  if (argc > ARG_1) {
    arg_1 = atoi(argv[ARG_1]);

    if (snprintf(fileName, sizeof(fileName),
        "%s", argv[ARG_1]) < 0) {
        LOG_ERR("snprintf compose fileName failed\n");
    }
  }

  if (argc > ARG_2)
    arg_2 = atoi(argv[ARG_2]);
  if (argc > ARG_3)
    arg_3 = atoi(argv[ARG_3]);
  if (argc > ARG_4)
    arg_4 = atoi(argv[ARG_4]);

  if (snprintf(log_name, sizeof(log_name), "Test%03d_%d.log",
            drl_test_case, scenario) < 0) {
     printf("[ERROR] file create report failed\n");
     return MTRUE;
  }

  report = file_create(CSV_PATH, "report.txt", "w");
  log_file = file_create(CSV_PATH, log_name, "w");

  if (report == NULL) {
    printf("[ERROR]  file create report failed\n");
    return MTRUE;
  }

  if (log_file == NULL) {
    printf("[ERROR]  file create log_file failed\n");
    return MTRUE;
  }

  LOG_WRN("This is using SAL2.0 version\n");

  if (setvbuf(stdout, NULL, _IOLBF, 0))
    LOG_ERR("setvbuf for stdout failed\n");

  main_stamp.start();

  switch (drl_test_case) {
    case TEST_001: {
      struct sensor_test_struct test_plan;
      memset(&test_plan, 0, sizeof(test_plan));
      test_plan.test_id = TEST_001;
      test_plan.sensor_dev = sensorDev;
      test_plan.test_ops = test_sensor_mipi;
      test_plan.cfg.scenario = scenario;
      test_plan.cfg.arg_1 = (MUINT32)arg_1;
      test_plan.cfg.arg_2 = (MUINT32)drl_test_case;
      ret |= test_sensor_stream_on(test_plan);
      break;
    }

    case TEST_002: {
      std::vector<mean_list_struct> raw_mean_table;
      struct drl_test test_instance = {
        .init = pure_raw_dump_init,
        .enq_ops = NULL,
        .deq_ops = linearity_deq,
        .eval = NULL,
        .test_cfg {
          .drl_test_case = TEST_002,
          .drl_fix_value = arg_1,
          .start_val = arg_2,
          .end_val   = 0,
          .step_size = 0,
          .trial_run = MFALSE,
        }
      };
      initial_dump_folder();

      if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
        test_instance, raw_mean_table)) {
        LOG_WRN("scenario %d pre_test_dump is Fail\n", scenario);
        ret |= MTRUE;
      }
      break;
    }

    case TEST_003: {
      struct sensor_test_struct test_plan;
      memset(&test_plan, 0, sizeof(test_plan));
      test_plan.test_id = TEST_003;
      test_plan.sensor_dev = sensorDev;
      test_plan.test_ops = test_sensor_fps;
      test_plan.cfg.scenario = scenario;
      test_plan.cfg.arg_1 = (MUINT32)arg_1;
      test_plan.cfg.arg_2 = (MUINT32)drl_test_case;
      ret |= test_sensor_stream_on(test_plan);
      break;
    }

    case TEST_005: {
      std::vector<mean_list_struct> raw_mean_table;

      for (MUINT32 scen = scenario;
        scen <= scenario; scen++) {
        struct drl_test test_instance = {
          .init = gain_linearity_init,
          .enq_ops = NULL,
          .deq_ops = linearity_deq,
          .eval = gain_linearity_eval,
          .test_cfg {
            .drl_test_case = TEST_005,
            .drl_fix_value = arg_1,
            .start_val = arg_2,
            .step_size = arg_3,
            .end_val   = arg_4,
            .trial_run = MTRUE,
          }
        };
        std::vector<drl_test_cfg> test_stamp;

        initial_dump_folder();

        if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
          test_instance, raw_mean_table)) {
          LOG_WRN("scenario %d pre_test_dump is Fail\n", scen);
          ret |= MTRUE;
        }

        if (gain_linear_separator(raw_mean_table,
            test_stamp, DRL_TEST_ITEM_GAIN_LINEARITY) == MTRUE) {
            LOG_ERR("gain_linear_separator is Fail\n");
            ret |= MTRUE;
        }

        for (MUINT32 i = 0; i < test_stamp.size(); i++) {
          drl_test_cfg config = test_stamp.at(i);
          test_instance.test_cfg.start_val = config.start_val;
          test_instance.test_cfg.end_val = config.end_val;
          test_instance.test_cfg.step_size = config.step_size;
          test_instance.test_cfg.drl_fix_value = config.drl_fix_value;
          test_instance.test_cfg.trial_run = MFALSE;

          initial_dump_folder();
          if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
            test_instance, raw_mean_table)) {
            LOG_ERR("scenario %d test_dump is Fail\n", scen);
            ret |= MTRUE;
          }
        }
      }
      break;
    }

    case TEST_006: {
      std::vector<mean_list_struct> raw_mean_table;

      for (MUINT32 scen = scenario;
        scen <= scenario; scen++) {
        struct drl_test test_instance = {
          .init = exp_linearity_init,
          .enq_ops = NULL,
          .deq_ops = linearity_deq,
          .eval = exp_linearity_eval,
          .test_cfg {
            .drl_test_case = TEST_006,
            .drl_fix_value = arg_1,
            .start_val = arg_2,
            .step_size = arg_3,
            .end_val   = arg_4,
            .trial_run = MTRUE,
          }
        };
        std::vector<drl_test_cfg> test_stamp;

        initial_dump_folder();


        segment_stamp.start();
        if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
          test_instance, raw_mean_table)) {
          LOG_WRN("scenario %d pre_test_dump is Fail\n", scen);
        }

        LOG_MSG("[TimeStamp]  Env observation  %f\n",
          segment_stamp.get_druation());

        if (ne_linear_separator(raw_mean_table, test_stamp,
              DRL_TEST_ITEM_EXP_LINEARITY) == MTRUE) {
            LOG_ERR("ne_linear_separator is Fail\n");
            ret |= MTRUE;
        }

        segment_stamp.start();
        for (MUINT32 i = 0; i < test_stamp.size(); i++) {
          drl_test_cfg config = test_stamp.at(i);
          test_instance.test_cfg.start_val = config.start_val;
          test_instance.test_cfg.end_val = config.end_val;
          test_instance.test_cfg.step_size = config.step_size;
          test_instance.test_cfg.drl_fix_value = config.drl_fix_value;
          test_instance.test_cfg.trial_run = MFALSE;
          initial_dump_folder();
          if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
            test_instance, raw_mean_table)) {
            LOG_ERR("scenario %d test_dump is Fail\n", scen);
            ret |= MTRUE;
          }
        }
        LOG_MSG("[TimeStamp]  shutter linearity test  %f\n",
          segment_stamp.get_druation());
        max_shutter_writer((MUINT32)scen);
      }
      break;
    }

    case TEST_007: {
      struct sensor_test_struct test_plan;
      memset(&test_plan, 0, sizeof(test_plan));
      test_plan.test_id = TEST_007;
      test_plan.sensor_dev = sensorDev;
      test_plan.test_ops = test_flicker;
      test_plan.cfg.scenario = scenario;
      test_plan.cfg.arg_1 = (MUINT32)arg_1;
      test_plan.cfg.arg_2 = (MUINT32)drl_test_case;
      ret |= test_sensor_stream_on(test_plan);
      break;
    }

    case TEST_009: {
      std::vector<mean_list_struct> raw_mean_table;
      MUINT64 valid_exp_line = 0;
      MUINT32 valid_gain = 0;
      for (MUINT32 scen = scenario;
        scen <= scenario; scen++) {
        struct drl_test test_instance = {
          .init = exp_linearity_init,
          .enq_ops = NULL,
          .deq_ops = linearity_deq,
          .eval = exp_linearity_eval,
          .test_cfg {
            .drl_test_case = TEST_006,
            .drl_fix_value = arg_1,
            .start_val = arg_2,
            .step_size = arg_3,
            .end_val   = arg_4,
            .trial_run = MTRUE,
          }
        };
        std::vector<drl_test_cfg> test_stamp;
        initial_dump_folder();

        segment_stamp.start();
        if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
          test_instance, raw_mean_table)) {
          LOG_WRN("scenario %d pre_test_dump is Fail\n", scen);
        }
        LOG_MSG("[TimeStamp]  Env observation  %f\n",
          segment_stamp.get_druation());

        if (find_min_valid_linearity_point(raw_mean_table)) {
          LOG_ERR("can not target an valid test point\n");
          ret |= MTRUE;
          break;
        }

        test_instance.init = perframe_ctl_init;
        test_instance.eval = IQ_linearity_eval;
        test_instance.test_cfg.drl_test_case = TEST_009;
        test_instance.test_cfg.trial_run = MFALSE;
        initial_dump_folder();
        segment_stamp.start();
        if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
          test_instance, raw_mean_table)) {
          LOG_ERR("scenario %d test_dump is Fail\n", scen);
          ret |= MTRUE;
        }
        LOG_MSG("[TimeStamp]  shutter linearity test  %f\n",
          segment_stamp.get_druation());
      }
      break;
    }

    case TEST_010: {
      std::vector<mean_list_struct> raw_mean_table;
      struct drl_test test_instance = {
        .init = long_exp_linearity_init,
        .enq_ops = NULL,
        .deq_ops = linearity_deq,
        .eval = exp_linearity_eval,
        .test_cfg = {
          .drl_test_case = TEST_010,
          .drl_fix_value = arg_1,
          .start_val = arg_2,
          .step_size = arg_3,
          .end_val   = arg_4,
          .trial_run = MTRUE,
        }
      };


      std::vector<drl_test_cfg> test_stamp;

      initial_dump_folder();
      if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
        test_instance, raw_mean_table)) {
        LOG_WRN("scenario %d pre_test_dump is Fail\n", scenario);
      }

      if (!check_if_support_long_exp_reg()) {
        LOG_WRN("scenario %d is not support long_exp\n", scenario);
        break;
      }

      if (ne_linear_separator(raw_mean_table, test_stamp,
            DRL_TEST_ITEM_EXP_LINEARITY) == MTRUE) {
          LOG_ERR("ne_linear_separator is Fail\n");
          ret |= MTRUE;
      }

      for (MUINT32 i = 0; i < test_stamp.size(); i++) {
        drl_test_cfg config = test_stamp.at(i);
        test_instance.test_cfg.start_val = config.start_val;
        test_instance.test_cfg.end_val = config.end_val;
        test_instance.test_cfg.step_size = config.step_size;
        test_instance.test_cfg.drl_fix_value = config.drl_fix_value;
        test_instance.test_cfg.trial_run = MFALSE;

        initial_dump_folder();
        if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
          test_instance, raw_mean_table)) {
          LOG_ERR("scenario %d test_dump is Fail\n", scenario);
          ret |= MTRUE;
        }
      }

      break;
    }

    case TEST_011: {
        struct sensor_test_struct test_plan;
        memset(&test_plan, 0, sizeof(test_plan));
        test_plan.test_id = TEST_011;
        test_plan.sensor_dev = sensorDev;
        test_plan.test_ops = test_sensor_performance;
        test_plan.cfg.scenario = scenario;
        test_plan.cfg.arg_1 = (MUINT32)arg_1;
        test_plan.cfg.arg_2 = (MUINT32)drl_test_case;

        for (int i = 0 ; i < 30; i ++)
          ret |= test_sensor_stream_on(test_plan);
      break;
    }

    default:
      ret = sentest_v2_extention(argc, argv);
      break;
  }

  LOG_MSG("[TimeStamp] Total duration %f\n", main_stamp.get_druation());

  LOG_MSG("\n");
  LOG_MSG("\n");
  LOG_MSG("\t***************************\n");
  LOG_MSG("\t* Test_%d result: %s  *\n",
            drl_test_case, (ret)? "Failed" : "Pass  ");
  LOG_MSG("\t***************************\n");
  LOG_MSG("\n");
  LOG_MSG("\n");
  file_close("report.txt", report);
  file_close(log_name, log_file);
  return ret;
}

MBOOL sentest_v2_extention(int argc, char** argv) {
    MUINT32 ret = MFALSE;
    MUINT32 sensorDev = 0;
    MUINT32 scenario = 0;
    MUINT32 drl_test_case = 0;
    MUINT32 arg_1 = 0;
    MUINT32 arg_2 = 0;
    MUINT32 arg_3 = 0;
    MUINT32 arg_4 = 0;
    char fileName[256] = "\0";
    timestamp segment_stamp;

    if (argc > DEVICES_ID)
        sensorDev = atoi(argv[DEVICES_ID]);
    if (argc > SCENARIO)
        scenario = atoi(argv[SCENARIO]);
    if (argc > DRL_TEST_ID)
        drl_test_case = atoi(argv[DRL_TEST_ID]);

    if (argc > ARG_1) {
        arg_1 = atoi(argv[ARG_1]);
        if (snprintf(fileName, sizeof(fileName),
            "%s", argv[ARG_1]) < 0) {
            LOG_ERR("snprintf compose fileName failed\n");
            return 0;
        }
    }

    if (argc > ARG_2)
        arg_2 = atoi(argv[ARG_2]);
    if (argc > ARG_3)
        arg_3 = atoi(argv[ARG_3]);
    if (argc > ARG_4)
        arg_4 = atoi(argv[ARG_4]);

    switch (drl_test_case) {
        case TEST_STABILITY_MONKEY:
        case TEST_STABILITY: {
          struct sensor_test_struct test_plan;
          memset(&test_plan, 0, sizeof(test_plan));
          test_plan.test_id = TEST_011;
          test_plan.sensor_dev = sensorDev;
          test_plan.test_ops = test_sensor_stability;
          test_plan.cfg.scenario = scenario;
          test_plan.cfg.arg_1 = (MUINT32)arg_1;
          test_plan.cfg.arg_2 = (MUINT32)drl_test_case;
          ret |= test_sensor_stream_on(test_plan);
          break;
        }

        case GET_CAMERA_MODE_INFO: {
            ret |= dump_camera_scen_info();
            break;
        }

        case MANUAL_GAIN_LINEARITY: {
            std::vector<mean_list_struct> raw_mean_table;
            std::vector<drl_test_cfg> test_stamp;
            struct drl_test test_instance = {
                .init = gain_linearity_init,
                .enq_ops = NULL,
                .deq_ops = linearity_deq,
                .eval = gain_linearity_eval,
                .test_cfg {
                    .drl_test_case = MANUAL_GAIN_LINEARITY,
                    .drl_fix_value = arg_1,
                    .start_val = arg_2,
                    .step_size = arg_3,
                    .end_val   = arg_4,
                    .trial_run = MTRUE,
                }
            };
            initial_dump_folder();
            if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
                test_instance, raw_mean_table)) {
                LOG_WRN("scenario %d pre_test_dump is Fail\n", scenario);
                ret |= MTRUE;
            }

            if (gain_linear_separator(raw_mean_table, test_stamp,
                DRL_TEST_ITEM_GAIN_LINEARITY) == MTRUE) {
                LOG_ERR("gain_linear_separator is Fail\n");
                ret |= MTRUE;
            }

            for (MUINT32 i = 0; i < test_stamp.size(); i++) {
                drl_test_cfg config = test_stamp.at(i);
                test_instance.test_cfg.start_val = config.start_val;
                test_instance.test_cfg.end_val = config.end_val;
                test_instance.test_cfg.step_size = config.step_size;
                test_instance.test_cfg.drl_fix_value = config.drl_fix_value;
                test_instance.test_cfg.trial_run = MFALSE;

                initial_dump_folder();
                if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
                    test_instance, raw_mean_table)) {
                    LOG_ERR("scenario %d test_dump is Fail\n", scenario);
                    ret |= MTRUE;
                }
            }
          break;
        }

        case MANUAL_EXP_LINEARITY: {
            std::vector<drl_test_cfg> test_stamp;
            std::vector<mean_list_struct> raw_mean_table;
            struct drl_test test_instance = {
                .init = exp_linearity_init,
                .enq_ops = NULL,
                .deq_ops = linearity_deq,
                .eval = exp_linearity_eval,
                .test_cfg {
                    .drl_test_case = TEST_006,
                    .drl_fix_value = arg_1,
                    .start_val = arg_2,
                    .step_size = arg_3,
                    .end_val   = arg_4,
                    .trial_run = MFALSE,
                }
            };

            initial_dump_folder();
            if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
                test_instance, raw_mean_table)) {
                LOG_WRN("scenario %d pre_test_dump is Fail\n", scenario);
                ret |= MTRUE;
            }
            break;
        }

        case IQ_SE_LINEARITY_REGION_TEST: {
            MUINT32 acc_point = 0;
            std::vector<drl_test_cfg> test_stamp;
            std::vector<mean_list_struct> raw_mean_table;
            struct drl_test test_instance = {
                .init = exp_linearity_init,
                .enq_ops = NULL,
                .deq_ops = linearity_deq,
                .eval = exp_linearity_eval,
                .test_cfg {
                    .drl_test_case = IQ_SE_LINEARITY_REGION_TEST,
                    .drl_fix_value = 0,
                    .start_val = arg_1,
                    .step_size = arg_2,
                    .end_val   = arg_3,
                    .trial_run = MTRUE,
                }
            };

            initial_dump_folder();
            if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
                test_instance, raw_mean_table)) {
                LOG_WRN("scenario %d pre_test_dump is Fail\n", scenario);
            }

            drl_test_cfg config;
            memset(&config, 0, sizeof(config));
            if (se_linear_separator(raw_mean_table, config, acc_point)) {
                test_stamp.push_back(config);
            }

            for (MUINT32 i = 0; i < test_stamp.size(); i++) {
                drl_test_cfg _config = test_stamp.at(i);
                test_instance.test_cfg.start_val = _config.start_val;
                test_instance.test_cfg.end_val = _config.end_val;
                test_instance.test_cfg.step_size = _config.step_size;
                test_instance.test_cfg.drl_fix_value = _config.drl_fix_value;
                test_instance.test_cfg.trial_run = MFALSE;

                if (acc_point < 20 || i == 0) {
                    initial_dump_folder();
                    if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
                        test_instance, raw_mean_table)) {
                        LOG_ERR("scenario %d test_dump is Fail\n", scenario);
                        ret |= MTRUE;
                        continue;
                    }

                    drl_test_cfg next_config = {
                      .start_val = 0,
                      .end_val = 0,
                      .step_size = 0,
                      .drl_fix_value = 0,
                      .drl_test_case = 0,
                      .totoal_test_point = 0,
                      .trial_run = 0,
                      .on_the_fly_dump_en = 0,
                    };

                    if (se_linear_separator(
                          raw_mean_table, next_config, acc_point)) {
                        test_stamp.push_back(next_config);
                    }
                }
            }
          break;
        }

        case IQ_GAIN_TABLE_BY_SCENARIO: {
            MUINT32 acc_point = 0;
            std::vector<drl_test_cfg> test_stamp;
            std::vector<mean_list_struct> raw_mean_table;
            struct drl_test test_instance = {
                .init = gain_table_linearity_init,
                .enq_ops = NULL,
                .deq_ops = linearity_deq,
                .eval = gain_linearity_eval,
                .test_cfg {
                    .drl_test_case = IQ_GAIN_TABLE_BY_SCENARIO,
                    .drl_fix_value = arg_1,
                    .start_val = arg_2,
                    .step_size = arg_3,
                    .end_val   = arg_4,
                    .trial_run = MTRUE,
                }
            };

            initial_dump_folder();

            segment_stamp.start();
            if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
                test_instance, raw_mean_table)) {
                LOG_WRN("scenario %d pre_test_dump is Fail\n", scenario);
                ret |= MTRUE;
            }
            LOG_MSG("[TimeStamp]  Env observation  %f\n",
              segment_stamp.get_druation());

            if (gain_table_linear_separator(
                raw_mean_table, test_stamp) == MTRUE) {
                LOG_ERR("gain_table_linear_separator is Fail\n");
                ret |= MTRUE;
            }

            segment_stamp.start();
            for (MUINT32 i = 0; i < test_stamp.size(); i++) {
                drl_test_cfg config = test_stamp.at(i);
                test_instance.test_cfg.start_val = config.start_val;
                test_instance.test_cfg.end_val = config.end_val;
                test_instance.test_cfg.step_size = config.step_size;
                test_instance.test_cfg.drl_fix_value = config.drl_fix_value;
                test_instance.test_cfg.trial_run = MFALSE;

                initial_dump_folder();
                if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
                    test_instance, raw_mean_table)) {
                    LOG_ERR("scenario %d test_dump is Fail\n", scenario);
                    ret |= MTRUE;
                }
            }
            LOG_MSG("[TimeStamp]  shutter linearity test  %f\n",
              segment_stamp.get_druation());
            break;
        }

        case IQ_BINNING_RATIO: {
            std::vector<mean_list_struct> raw_mean_table;
            MUINT64 valid_exp_line = 0;
            MUINT32 valid_gain = 0;
            MUINT32 based_scen = 0;

            struct drl_test test_instance = {
                .init = exp_linearity_init,
                .enq_ops = NULL,
                .deq_ops = linearity_deq,
                .eval = exp_linearity_eval,
                .test_cfg {
                    .drl_test_case = TEST_006,
                    .drl_fix_value = arg_1,
                    .start_val = arg_2,
                    .step_size = arg_3,
                    .end_val   = arg_4,
                    .trial_run = MTRUE,
                }
            };

            if (target_min_bining_tpye_scenario(
                (MUINT32)sensorDev, (MUINT32&)based_scen)) {
                LOG_ERR("target_min_bining_tpye_scenario failed\n");
                break;
            }

            std::vector<drl_test_cfg> test_stamp;
            initial_dump_folder();
            if (run_drl((MUINT32)sensorDev, (MUINT32)based_scen,
                test_instance, raw_mean_table)) {
                LOG_WRN("scenario %d pre_test_dump is Fail\n", based_scen);
            }

            if (find_min_valid_linearity_point(raw_mean_table)) {
            LOG_ERR("can not target an valid test point\n");
            ret |= MTRUE;
            break;
            }


            {  // run the scenario with based bining type first
                test_instance.init = bining_ratio_init;
                test_instance.eval = IQ_bining_type_based_eval;
                test_instance.test_cfg.drl_test_case = IQ_BINNING_RATIO;
                test_instance.test_cfg.trial_run = MFALSE;

                initial_dump_folder();
                if (run_drl((MUINT32)sensorDev, (MUINT32)based_scen,
                     test_instance, raw_mean_table)) {
                     LOG_ERR("scenario %d pre_test_dump is Fail\n", based_scen);
                     ret |= MTRUE;
                }
            }

            for (MUINT32 scen = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
                    scen < SENSOR_SCENARIO_ID_MAX; scen++) {
                if (scen == based_scen)
                    continue;

                if (scen == SENSOR_SCENARIO_ID_CUSTOM26)
                    continue;

                test_instance.init = bining_ratio_init;
                test_instance.eval = IQ_bining_type_eval;
                test_instance.test_cfg.drl_test_case = IQ_BINNING_RATIO;
                initial_dump_folder();
                if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
                    test_instance, raw_mean_table)) {
                    LOG_ERR("scenario %d bining ratio test is Fail\n", scen);
                    ret |= MTRUE;
                }
            }
            break;
        }

        case MANUAL_SETTING: {
            initial_dump_folder();

            ret |= manual_setting_dump(fileName,
                                sensorDev,
                                scenario);
            break;
        }

        default: {
            LOG_MSG("Test_%u ID not support\n", drl_test_case);
            ret = MFALSE;
            break;
        }
    }
    return ret;
}

