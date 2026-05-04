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
#define LOG_TAG "MtkCam/drl_sensor_test"

#include <drl_sensor_test.h>
#include <sal_mgr/SALMgr.h>
#include <sal_mgr/ut_utils.h>
#include <sys/stat.h>
#include <chrono>
#include <vector>
#include <algorithm>

#define START_DUMP_FRAME 1


FILE *report   = NULL;
FILE *log_file = NULL;
FILE *csv_file = NULL;

mean_list_struct::~mean_list_struct() {
}

mean_list_struct::mean_list_struct(const mean_list_struct& other) {
    this->mean_table = other.mean_table;
    this->mean_avg = other.mean_avg;
    this->std = other.std;
    this->mean_diff = other.mean_diff;
    this->max_frame = other.max_frame;
}

mean_list_struct& mean_list_struct::operator=(const mean_list_struct& other) {
    if (this == &other)
        return *this;

    this->mean_table = other.mean_table;
    this->mean_avg = other.mean_avg;
    this->std = other.std;
    this->mean_diff = other.mean_diff;
    this->max_frame = other.max_frame;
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

MBOOL run_drl(MUINT32 sensor_dev, MUINT32 scenario,
    struct drl_test& test_instance, mean_list_struct& user_mean_list) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg *sensorCfg = drl_sensorCfg::getInstance();
    drl_test_cfg test_cfg = test_instance.test_cfg;
    sal_config salCfg;
    MUINT32 drl_test_case = test_cfg.drl_test_case;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg getInstance failed !\n");
        ret = MTRUE;
        return ret;
    }
    if (test_instance.init(sensor_dev, scenario, test_cfg)) {
        LOG_ERR("test_instance.init failed !\n");
        return MTRUE;
    }

    if (bayer_order_mapping(sensorCfg->bayer_order,
                              sensorCfg->bit_depth,
                              salCfg.pixelformate) == MTRUE) {
        LOG_ERR("fail at bayer_order_mapping\n");
        return MTRUE;
    }

    if (sal_sensor_dev_mapping(sensorCfg->sensorIndex, salCfg)) {
        LOG_ERR("sal_sensor_dev_mapping fail\n");
        return MTRUE;
    }

    if (sensor_id_mapping(sensorCfg->sensorIndex, salCfg.sensor_idx)) {
        LOG_ERR("sal_sensor_dev_mapping fail\n");
        return MTRUE;
    }

    salCfg.width = sensorCfg->img_w;
    salCfg.height = sensorCfg->img_h;
    salCfg.scenario = sensorCfg->scenario;
    salCfg.dump_num = sensorCfg->setting_list.size();
    salCfg.first_round = test_cfg.first_round;

    switch (sensorCfg->exposure_num) {
        case STAG_2_EXP: {
            MUINT32 stride_temp = 0;
            stride_temp = sensorCfg->img_w * sensorCfg->bit_depth / byte_length;

            if ((stride_temp % default_pixel_mode) != 0) {
                stride_temp += (default_pixel_mode -
                          (stride_temp % default_pixel_mode));
            }

            salCfg.stride = stride_temp;
            LOG_MSG("2 Exp stagger dump !\n");
            if (dump_pure_raw_2exp(salCfg,
                test_instance.deq_ops,
                test_instance.enq_ops)) {
                LOG_ERR("dump_raw_stagger_mode failed !\n");
                return MTRUE;
            }
            break;
        }
        case STAG_3_EXP: {
            MUINT32 stride_temp = 0;
            stride_temp = sensorCfg->img_w * sensorCfg->bit_depth / byte_length;

            if ((stride_temp % default_pixel_mode) != 0) {
                stride_temp += (default_pixel_mode -
                          (stride_temp % default_pixel_mode));
            }

            salCfg.stride = stride_temp;
            LOG_MSG("3 Exp stagger dump !\n");
            if (dump_pure_raw_3exp(salCfg,
                test_instance.deq_ops, test_instance.enq_ops)) {
                LOG_ERR("dump_raw_stagger_mode failed !\n");
                return MTRUE;
            }
            break;
        }
        default: {
            LOG_MSG("Normal dump !\n");
            salCfg.stride = sensorCfg->img_w * 2;
            if (dump_pure_raw(salCfg,
                test_instance.deq_ops, test_instance.enq_ops)) {
                LOG_ERR("dump_raw_normal_mode failed !\n");
                return MTRUE;
            }
            break;
        }
    }

    switch (drl_test_case) {
        case IQ_SE_LINEARITY_REGION_TEST:
        case IQ_GAIN_TABLE_BY_SCENARIO:
        case IQ_BINNING_RATIO:
        case TEST_005:
        case TEST_006:
        case TEST_009:
        case TEST_010: {
            char csv_name[100] = "\0";
            if (test_instance.test_cfg.start_val == 0 &&
                test_instance.test_cfg.end_val == 0 &&
                test_instance.test_cfg.step_size == 0) {
                    if (snprintf(csv_name, sizeof(csv_name),
                        "%s_Test0%02d_Scen_%d_Try_test.csv",
                        sensorCfg->sensor_name,
                        drl_test_case,
                        sensorCfg->scenario) < 0) {
                        LOG_ERR("snprintf compose csv_name failed\n");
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
                    }
                }

            csv_file = file_create(CSV_PATH, csv_name, "w");
            for (MUINT32 exp_num = 1; exp_num <=
                sensorCfg->exposure_num; exp_num++) {
                mean_list_struct mean_list;
                MUINT32 err = MFALSE;
                MUINT32 exp_tpye = 0;
                char port_id[4] = "\0";
                switch (exp_num) {
                    case STAG_2_EXP:
                        exp_tpye = SE;
                        err |= cal_raw_means(
                                    linearity,
                                    mean_list,
                                    PACK,
                                    "SE");
                        if (snprintf(port_id, sizeof(port_id), "SE") < 0) {
                            LOG_ERR("snprintf compose port_id failed\n");
                        }
                        break;
                    case STAG_3_EXP:
                        exp_tpye = ME;
                        err |= cal_raw_means(
                                    linearity,
                                    mean_list,
                                    PACK,
                                    "ME");
                        if (snprintf(port_id, sizeof(port_id), "ME") < 0) {
                            LOG_ERR("snprintf compose port_id failed\n");
                        }
                        break;
                    default: {
                        exp_tpye = NE;
                        if (sensorCfg->exposure_num == NORMAL_EXP) {
                            err |=cal_raw_means(
                                linearity,
                                mean_list,
                                UNPACK,
                                "NE");
                        } else {
                            err |=cal_raw_means(
                                linearity,
                                mean_list,
                                PACK,
                                "NE");
                        }
                        if (snprintf(port_id, sizeof(port_id), "NE") < 0) {
                            LOG_ERR("snprintf compose port_id failed\n");
                        }
                        break;
                    }
                }
                user_mean_list = mean_list;

                if (err) {
                    LOG_ERR(
                        "cal_raw_means at %s is failed !\n"
                        , port_id);
                    ret |= MTRUE;
                }

                if (test_instance.eval == NULL) {
                    LOG_ERR(
                          "test_instance.eval dereference null pointers\n");
                        ret |= MTRUE;
                } else if (test_instance.eval(
                      &mean_list, exp_tpye, drl_test_case)) {
                        LOG_ERR("test_instance.eval failed !\n");
                        ret |= MTRUE;
                }

                if (drl_test_case == TEST_009) {
                    if (dump_CSV(csv_file, sensorCfg->scenario, drl_test_case,
                        mean_list, sensorCfg->exposure_num, port_id, IQ)) {
                        LOG_ERR("dump_CSV failed !\n");
                        ret |= MTRUE;
                    }
                } else {
                    if (dump_CSV(csv_file, sensorCfg->scenario, drl_test_case,
                        mean_list, sensorCfg->exposure_num, port_id, ITS)) {
                        LOG_ERR("dump_CSV failed !\n");
                        ret |= MTRUE;
                    }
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

MBOOL dump_pure_raw_2exp(const sal_config& config,
                          drl_case_deq_ops deq_ops,
                          drl_case_enq_ops enq_ops) {
    MBOOL ret = MFALSE;
    MGR_SAL* pTEST1 = new MGR_SAL();
    drl_sensorCfg *sensorCfg = NULL;
    pTEST1->timer_clear = false;
    pTEST1->test_is_running = true;
    LOG_MSG("SingleStreamWithStagger2+\n");

    sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("drl_sensorCfg::getInstance faill\n");
        return MTRUE;
    }

    std::thread main([=, &ret]() {
        int media_index;
        int requestfd_idx = 0;
        struct SALVideoNodeInfo imgoInfo;
        std::vector<struct SALVideoNodeInfo> streamInfos;
        int exp_num = 2;
        struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

        PipeDepolymemt* pPipe1 = new PipeDepolymemt(config.pipeId);
        pPipe1->rawUsage = SINGLE_RAW;
        pPipe1->svUsage = NO_CAMSV;

        // raw imgo
        imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
        imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
        imgoInfo.width = config.width;
        imgoInfo.height = config.height;
        imgoInfo.stride = config.stride;  // need query
        imgoInfo.sizeimage = config.width *
                         config.height * 3 * 3;  // need query
        imgoInfo.pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10;
        imgoInfo.mPrvIMemInfo = NULL;
        imgoInfo.request_fd = 0;
        streamInfos.push_back(imgoInfo);

        pTEST1->Int();  // do one time only
        pTEST1->mSensorMode = NORMAL;
        pTEST1->m_num_buffers = 5;
        pTEST1->m_capture_num = config.dump_num;
        pTEST1->staggerExposureNums = exp_num;
        pTEST1->hasdumpbuf = 0;

        pPipe1->sensorInfo.id = config.pipe_sensorid;
        pPipe1->sensorInfo.size.w = config.width;
        pPipe1->sensorInfo.size.h = config.height;
        pPipe1->sensorInfo.sensorMode = NORMAL;
        pPipe1->sensorInfo.fps = 30;
        // IMX766 for 2 stagger
        pPipe1->sensorInfo.sensorScenario = config.scenario;
        LOG_MSG("imgoInfo.width %d\n", imgoInfo.width);
        LOG_MSG("imgoInfo.height %d\n", imgoInfo.height);
        LOG_MSG("imgoInfo.stride %d\n", imgoInfo.stride);
        LOG_MSG("config.first_round %d\n", config.first_round);
        LOG_MSG("pPipe1->sensorInfo.sensorScenario %d\n",
                pPipe1->sensorInfo.sensorScenario);

        pTEST1->ConfigPipe(pPipe1, streamInfos);
        pTEST1->ConfigRes(pPipe1);
        pTEST1->ConfigSensor(pPipe1);

        pTEST1->InitIon();
        pTEST1->ConfigStreamBuffer(pPipe1);
        pTEST1->AllocateStreamBuffers(pPipe1);
        pTEST1->SetupStreamBuffer(pPipe1);
        pTEST1->AllocateRequestFDs();
        pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

       if (sensorCfg->setting_list.size() > 0) {
           exp_table[L_EXPOSURE].shutter =
                (MUINT32)sensorCfg->setting_list.at(0).exp_line_NE;
           exp_table[L_EXPOSURE].gain =
                (MUINT32)sensorCfg->setting_list.at(0).a_gain_NE;

           exp_table[M_EXPOSURE].shutter =
                (MUINT32)sensorCfg->setting_list.at(0).exp_line_SE;
           exp_table[M_EXPOSURE].gain =
                (MUINT32)sensorCfg->setting_list.at(0).a_gain_SE;

           pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                            exp_table, IMMEDIATEMODE);

            LOG_MSG("[Frame/Total %d/%d] [Exp(line)] %d %d [Gain] %d %d\n",
                0,
                pTEST1->m_capture_num,
                exp_table[L_EXPOSURE].shutter,
                exp_table[M_EXPOSURE].shutter,
                exp_table[L_EXPOSURE].gain,
                exp_table[M_EXPOSURE].gain);
       }

        pTEST1->StreamOn(pPipe1);

        /* enque sensor setting until run out of buffer */
        for (int i = 1; i < pTEST1->m_num_buffers; i++) {
            if (i < sensorCfg->setting_list.size()) {
                exp_table[L_EXPOSURE].shutter =
                    (MUINT32)sensorCfg->setting_list.at(i).exp_line_NE;
                exp_table[L_EXPOSURE].gain =
                    (MUINT32)sensorCfg->setting_list.at(i).a_gain_NE;

                exp_table[M_EXPOSURE].shutter =
                    (MUINT32)sensorCfg->setting_list.at(i).exp_line_SE;
                exp_table[M_EXPOSURE].gain =
                    (MUINT32)sensorCfg->setting_list.at(i).a_gain_SE;

                pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                                        exp_table, NORMALMODE);
                pTEST1->QueBuf(pPipe1);
                pTEST1->QueueRequestFD();

                LOG_MSG(
                    "[Frame/Total %d/%d] [Exp(line)] %d %d [Gain] %d %d\n",
                    i,
                    pTEST1->m_capture_num,
                    exp_table[L_EXPOSURE].shutter,
                    exp_table[M_EXPOSURE].shutter,
                    exp_table[L_EXPOSURE].gain,
                    exp_table[M_EXPOSURE].gain);
            }
        }

        std::thread capture([=, &ret]() {
            MUINT32 img_id = 0;
            while (pTEST1->test_is_running ||
                (pTEST1->enqueued_request_num > 0)) {
                LOG_MSG("is_running %u, used_ring_buf %u / %u\n"
                        , pTEST1->test_is_running
                        , pTEST1->enqueued_request_num
                        , pTEST1->m_num_buffers);

                if (pTEST1->enqueued_request_num > 0) {
                    int buffer_index;
                    void* vaddr;
                    buffer_index = pTEST1->DeqBuf(pPipe1);
                    if (buffer_index != -1) {
                        vaddr = pTEST1->GetBufVa(pPipe1, buffer_index,
                                          NODE_ID_MAIN_STREAM);
                        if (vaddr != NULL) {
                            LOG_MSG("vaddr:%p\n", vaddr);

                            /* drop first frame*/
                            if (img_id > START_DUMP_FRAME) {
                                ret |= deq_ops(img_id, vaddr, config,
                                                STAG_2_EXP);
                            } else {
                                LOG_MSG("Drop frmae %d\n", img_id);
                            }
                            img_id++;
                            LOG_MSG("frmae %d Done\n\n\n", img_id);
                        }
                        pTEST1->UpdateRequestFDs(buffer_index);
                    }
                } else {
                    ret |= (usleep(3000)) ? MTRUE : MFALSE;
                }
            }
        });

        std::thread sof([=, &ret]() {
            for (MUINT32 i = pTEST1->m_num_buffers;
                    i < pTEST1->m_capture_num; i++) {
                pTEST1->ProcEgnDequeueEvent(pPipe1);
                if (enq_ops != NULL)
                    enq_ops(i);
            }
        });

        for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
            pTEST1->ProcEgnDequeueEvent(pPipe1);  // wait sof
            while (!(pTEST1->IsRequestFDAvailable())) {
                ret |= (usleep(1000)) ? MTRUE : MFALSE;
            }

            if (i < sensorCfg->setting_list.size()) {
                exp_table[L_EXPOSURE].shutter =
                    (MUINT32)sensorCfg->setting_list.at(i).exp_line_NE;
                exp_table[L_EXPOSURE].gain =
                    (MUINT32)sensorCfg->setting_list.at(i).a_gain_NE;

                exp_table[M_EXPOSURE].shutter =
                    (MUINT32)sensorCfg->setting_list.at(i).exp_line_SE;
                exp_table[M_EXPOSURE].gain =
                    (MUINT32)sensorCfg->setting_list.at(i).a_gain_SE;

                pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                                  exp_table, NORMALMODE);
                pTEST1->QueBuf(pPipe1);
                pTEST1->QueueRequestFD();

                LOG_MSG(
                    "[Frame/Total %d/%d] [Exp(line)] %d %d [Gain] %d %d\n",
                    i,
                    pTEST1->m_capture_num,
                    exp_table[L_EXPOSURE].shutter,
                    exp_table[M_EXPOSURE].shutter,
                    exp_table[L_EXPOSURE].gain,
                    exp_table[M_EXPOSURE].gain);
            }
        }
        LOG_MSG("[test]End Enque loop\n");
        pTEST1->test_is_running = false;
        capture.join();
        LOG_MSG("[test]End Deque loop\n");

        sof.join();
        LOG_MSG("[test]End Sof loop\n");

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
    pTEST1->SetTimerTimeout(12000);

    delete pTEST1;
    return ret;
}

MBOOL dump_pure_raw_3exp(const sal_config& config,
                          drl_case_deq_ops deq_ops,
                          drl_case_enq_ops enq_ops) {
    MBOOL ret = MFALSE;
    MGR_SAL* pTEST1 = new MGR_SAL();
    drl_sensorCfg *sensorCfg = NULL;
    pTEST1->timer_clear = false;
    pTEST1->test_is_running = true;
    LOG_MSG("SingleStreamWithStagger3+\n");

    sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("drl_sensorCfg::getInstance faill\n");
        return MTRUE;
    }

    std::thread main([=, &ret]() {
        int media_index;
        int requestfd_idx = 0;
        struct SALVideoNodeInfo imgoInfo;
        std::vector<struct SALVideoNodeInfo> streamInfos;
        int exp_num = 3;
        struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

        PipeDepolymemt* pPipe1 = new PipeDepolymemt(config.pipeId);
        pPipe1->rawUsage = SINGLE_RAW;
        pPipe1->svUsage = NO_CAMSV;

        // raw imgo
        imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
        imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
        imgoInfo.width = config.width;
        imgoInfo.height = config.height;
        imgoInfo.stride = 0;  // need query
        imgoInfo.sizeimage = config.width *
                         config.height * 3 * 3;  // need query
        imgoInfo.pixelformat = config.pixelformate;
        imgoInfo.mPrvIMemInfo = NULL;
        imgoInfo.request_fd = 0;
        streamInfos.push_back(imgoInfo);

        pTEST1->Int();  // do one time only
        pTEST1->mSensorMode = NORMAL;
        pTEST1->m_num_buffers = 3;
        pTEST1->m_capture_num = config.dump_num;
        pTEST1->staggerExposureNums = exp_num;
        pTEST1->hasdumpbuf = 1;
        LOG_MSG("config.first_round %d\n", config.first_round);

        pPipe1->sensorInfo.id = config.pipe_sensorid;
        pPipe1->sensorInfo.size.w = config.width;
        pPipe1->sensorInfo.size.h = config.height;
        pPipe1->sensorInfo.sensorMode = NORMAL;
        pPipe1->sensorInfo.fps = 30;
        // IMX766 for 3 stagger
        pPipe1->sensorInfo.sensorScenario = config.scenario;

        pTEST1->ConfigPipe(pPipe1, streamInfos);
        pTEST1->ConfigRes(pPipe1);
        pTEST1->ConfigSensor(pPipe1);

        pTEST1->InitIon();
        pTEST1->ConfigStreamBuffer(pPipe1);
        pTEST1->AllocateStreamBuffers(pPipe1);
        pTEST1->SetupStreamBuffer(pPipe1);
        pTEST1->AllocateRequestFDs();
        pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event

        if (sensorCfg->setting_list.size() > 0) {
            exp_table[L_EXPOSURE].shutter =
                (MUINT32)sensorCfg->setting_list.at(0).exp_line_NE;
            exp_table[L_EXPOSURE].gain =
                (MUINT32)sensorCfg->setting_list.at(0).a_gain_NE;

            exp_table[M_EXPOSURE].shutter =
                (MUINT32)sensorCfg->setting_list.at(0).exp_line_ME;
            exp_table[M_EXPOSURE].gain =
                (MUINT32)sensorCfg->setting_list.at(0).a_gain_ME;

            exp_table[S_EXPOSURE].shutter =
                (MUINT32)sensorCfg->setting_list.at(0).exp_line_SE;
            exp_table[S_EXPOSURE].gain =
                (MUINT32)sensorCfg->setting_list.at(0).a_gain_SE;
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
        for (int i = 0; i < pTEST1->m_num_buffers; i++) {
            if (i < sensorCfg->setting_list.size()) {
                exp_table[L_EXPOSURE].shutter =
                    (MUINT32)sensorCfg->setting_list.at(i).exp_line_NE;
                exp_table[L_EXPOSURE].gain =
                    (MUINT32)sensorCfg->setting_list.at(i).a_gain_NE;

                exp_table[M_EXPOSURE].shutter =
                    (MUINT32)sensorCfg->setting_list.at(i).exp_line_ME;
                exp_table[M_EXPOSURE].gain =
                    (MUINT32)sensorCfg->setting_list.at(i).a_gain_ME;

                exp_table[S_EXPOSURE].shutter =
                    (MUINT32)sensorCfg->setting_list.at(i).exp_line_SE;
                exp_table[S_EXPOSURE].gain =
                    (MUINT32)sensorCfg->setting_list.at(i).a_gain_SE;

                pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                                    exp_table, NORMALMODE);
                pTEST1->QueBuf(pPipe1);
                pTEST1->QueueRequestFD();

                LOG_MSG(
                "[Frame/Total %d/%d] [Exp(line)] %d %d %d [Gain] %d %d %d\n",
                i,
                pTEST1->m_capture_num,
                exp_table[L_EXPOSURE].shutter,
                exp_table[M_EXPOSURE].shutter,
                exp_table[S_EXPOSURE].shutter,
                exp_table[L_EXPOSURE].gain,
                exp_table[M_EXPOSURE].gain,
                exp_table[S_EXPOSURE].gain);
            }
        }
        std::thread capture([=, &ret]() {
            MUINT32 img_id = 0;
            while (pTEST1->test_is_running ||
                (pTEST1->enqueued_request_num > 0)) {
                LOG_MSG("is_running %u, used_ring_buf %u / %u\n"
                    , pTEST1->test_is_running
                    , pTEST1->enqueued_request_num
                    , pTEST1->m_num_buffers);

                if (pTEST1->enqueued_request_num > 0) {
                    int buffer_index;
                    void* vaddr;
                    buffer_index = pTEST1->DeqBuf(pPipe1);
                    if (buffer_index != -1) {
                        vaddr = pTEST1->GetBufVa(pPipe1, buffer_index,
                                          NODE_ID_MAIN_STREAM);
                        if (vaddr != NULL) {
                            LOG_MSG("vaddr:%p\n", vaddr);
                            ret |= deq_ops(img_id, vaddr, config, STAG_3_EXP);
                            img_id++;
                        }
                        pTEST1->UpdateRequestFDs(buffer_index);
                    }
                } else {
                    ret |= (usleep(3000)) ? MTRUE : MFALSE;
                }
            }
        });

        std::thread sof([=, &ret]() {
            for (MUINT32 i = pTEST1->m_num_buffers;
                    i < pTEST1->m_capture_num; i++) {
                pTEST1->ProcEgnDequeueEvent(pPipe1);
                if (enq_ops != NULL)
                    enq_ops(i);
            }
        });

        for (int i = pTEST1->m_num_buffers; i < pTEST1->m_capture_num; i++) {
            pTEST1->ProcEgnDequeueEvent(pPipe1);  // wait sof
            while (!(pTEST1->IsRequestFDAvailable())) {
                LOG_MSG("request_fd is not available now\n");
                ret |= (usleep(1000)) ? MTRUE : MFALSE;
            }

            if (i < sensorCfg->setting_list.size()) {
                exp_table[L_EXPOSURE].shutter =
                    (MUINT32)sensorCfg->setting_list.at(i).exp_line_NE;
                exp_table[L_EXPOSURE].gain =
                    (MUINT32)sensorCfg->setting_list.at(i).a_gain_NE;

                exp_table[M_EXPOSURE].shutter =
                    (MUINT32)sensorCfg->setting_list.at(i).exp_line_ME;
                exp_table[M_EXPOSURE].gain =
                    (MUINT32)sensorCfg->setting_list.at(i).a_gain_ME;

                exp_table[S_EXPOSURE].shutter =
                    (MUINT32)sensorCfg->setting_list.at(i).exp_line_SE;
                exp_table[S_EXPOSURE].gain =
                    (MUINT32)sensorCfg->setting_list.at(i).a_gain_SE;

                pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                                    exp_table, NORMALMODE);
                pTEST1->QueBuf(pPipe1);
                pTEST1->QueueRequestFD();

                LOG_MSG(
                  "[Frame/Total %d/%d] [Exp(line)] %d %d %d [Gain] %d %d %d\n",
                  i,
                  pTEST1->m_capture_num,
                  exp_table[L_EXPOSURE].shutter,
                  exp_table[M_EXPOSURE].shutter,
                  exp_table[S_EXPOSURE].shutter,
                  exp_table[L_EXPOSURE].gain,
                  exp_table[M_EXPOSURE].gain,
                  exp_table[S_EXPOSURE].gain);
            }
        }
        LOG_MSG("[test]End Enque loop\n\n");
        pTEST1->test_is_running = false;
        capture.join();
        LOG_MSG("[test]End Deque loop\n");

        sof.join();
        LOG_MSG("[test]End Sof loop\n");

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
    pTEST1->SetTimerTimeout(12000);

    delete pTEST1;
    return ret;
}


MBOOL dump_pure_raw(const sal_config& config,
                     drl_case_deq_ops deq_ops,
                     drl_case_enq_ops enq_ops) {
    drl_sensorCfg *sensorCfg = NULL;
    MBOOL ret = MFALSE;
    sensorCfg = drl_sensorCfg::getInstance();
    MGR_SAL* pTEST1 = new MGR_SAL();
    pTEST1->timer_clear = false;
    pTEST1->test_is_running = true;
    LOG_MSG("SingleStreamWithSensor1+\n");

    if (sensorCfg == NULL) {
        LOG_ERR("drl_sensorCfg::getInstance faill\n");
        return MTRUE;
    }

    std::thread main([=, &ret]() {
        int media_index;
        MUINT ret;
        int requestfd_idx = 0;
        struct SALVideoNodeInfo imgoInfo;
        std::vector<struct SALVideoNodeInfo> streamInfos;
        int exp_num = 1;
        struct ExposureTable exp_table[MAX_EXPOSURE_NUM];

        PipeDepolymemt* pPipe1 = new PipeDepolymemt(config.pipeId);
        pPipe1->rawUsage = NO_RAW;
        pPipe1->svUsage = SINGLE_CAMSV;

        imgoInfo.memory_type = V4L2_MEMORY_DMABUF;
        imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
        imgoInfo.width = config.width;
        imgoInfo.height = config.height;
        imgoInfo.stride = 0;  // need query
        imgoInfo.sizeimage = config.width * config.height;  // need query
        imgoInfo.pixelformat = config.pixelformate;  // V4L2_PIX_FMT_SGRBG10;
        imgoInfo.mPrvIMemInfo = NULL;
        imgoInfo.request_fd = 0;
        streamInfos.push_back(imgoInfo);

        pTEST1->Int();  // do one time only
        pTEST1->mSensorMode = NORMAL;
        pTEST1->m_num_buffers = 5;
        pTEST1->m_capture_num = config.dump_num;
        pTEST1->staggerExposureNums = exp_num;
        pTEST1->hasdumpbuf = 0;
        LOG_MSG("config.first_round %d\n", config.first_round);

        pPipe1->sensorInfo.id = config.pipe_sensorid;
        pPipe1->sensorInfo.size.w = config.width;
        pPipe1->sensorInfo.size.h = config.height;
        pPipe1->sensorInfo.sensorMode = NORMAL;
        pPipe1->sensorInfo.sensorScenario = config.scenario;

        pTEST1->ConfigPipe(pPipe1, streamInfos);
        // pTEST1->ConfigRes(pPipe1);
        pTEST1->ConfigSensor(pPipe1);

        pTEST1->InitIon();
        pTEST1->ConfigStreamBuffer(pPipe1);
        pTEST1->AllocateStreamBuffers(pPipe1);
        pTEST1->SetupStreamBuffer(pPipe1);
        pTEST1->AllocateRequestFDs();
        pTEST1->ProcEgnSubscribeEvent(pPipe1);  // set vsync(sof) event


        if (sensorCfg->setting_list.size() > 0) {
            exp_table[L_EXPOSURE].shutter =
                (MUINT64)sensorCfg->setting_list.at(0).exp_line_NE;
            exp_table[L_EXPOSURE].gain =
                (MUINT32)sensorCfg->setting_list.at(0).a_gain_NE;
            pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                                    exp_table, IMMEDIATEMODE);
            LOG_MSG("[Frame/Total %u/%u] [Exp(line)] %lu [Gain] %.1f\n",
               0,
               pTEST1->m_capture_num,
               (MUINT64)sensorCfg->setting_list.at(0).exp_line_NE,
               sensorCfg->setting_list.at(0).a_gain_NE);
        }

        pTEST1->StreamOn(pPipe1);
        if (sensorCfg->setting_list.size() > 0) {
            pTEST1->QueBuf(pPipe1);
            pTEST1->QueueRequestFD();
        }

        for (MUINT32 i = 1; i < pTEST1->m_num_buffers; i++) {
            if (i < sensorCfg->setting_list.size()) {
                exp_table[L_EXPOSURE].shutter =
                    (MUINT64)sensorCfg->setting_list.at(i).exp_line_NE;
                exp_table[L_EXPOSURE].gain =
                    (MUINT32)sensorCfg->setting_list.at(i).a_gain_NE;
                pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                                        exp_table, NORMALMODE);

                pTEST1->QueBuf(pPipe1);
                pTEST1->QueueRequestFD();

                LOG_MSG("[Frame/Total %u/%u] [Exp(line)] %u [Gain] %.1f\n",
                    i,
                    pTEST1->m_capture_num,
                    (MUINT32)sensorCfg->setting_list.at(i).exp_line_NE,
                    sensorCfg->setting_list.at(i).a_gain_NE);
            }
        }
        std::thread capture([=, &ret]() {
            MUINT32 img_id = 0;
            while (pTEST1->test_is_running ||
                (pTEST1->enqueued_request_num > 0)) {
                LOG_MSG("is_running %u, used_ring_buf %u / %u\n"
                        , pTEST1->test_is_running
                        , pTEST1->enqueued_request_num
                        , pTEST1->m_num_buffers);
                if (pTEST1->enqueued_request_num > 0) {
                    int buffer_index;
                    void* vaddr;
                    buffer_index = pTEST1->DeqBuf(pPipe1);
                    // LOG_MSG("buffer_index:%d\n", buffer_index);
                    if (buffer_index != -1) {
                        vaddr = pTEST1->GetBufVa(pPipe1, buffer_index,
                                                 NODE_ID_SV_MAIN_STREAM);
                        if (vaddr != NULL) {
                            LOG_MSG("vaddr:%p\n", vaddr);

                            /* drop first frame*/
                            if (img_id > START_DUMP_FRAME) {
                                ret |= deq_ops(img_id, vaddr,
                                                config, NORMAL_EXP);
                            } else {
                                LOG_MSG("Drop frmae %d\n", img_id);
                            }
                            img_id++;
                             LOG_MSG("frmae %d Done\n\n\n", img_id);
                        }
                        pTEST1->UpdateRequestFDs(buffer_index);
                    }
                } else {
                    ret |= (usleep(3000)) ? MTRUE : MFALSE;
                }
            }
        });

        std::thread sof([=, &ret]() {
            for (MUINT32 i = pTEST1->m_num_buffers;
                    i < pTEST1->m_capture_num; i++) {
                pTEST1->ProcEgnDequeueEvent(pPipe1);
                if (enq_ops != NULL)
                    enq_ops(i);
            }
        });

        for (MUINT32 i = pTEST1->m_num_buffers;
                i < pTEST1->m_capture_num; i++) {
            pTEST1->ProcEgnDequeueEvent(pPipe1);  // wait sof

            while (!(pTEST1->IsRequestFDAvailable())) {
                // LOG_MSG("request_fd is not available now\n");
                ret |= (usleep(1000)) ? MTRUE : MFALSE;
            }

            if (i < sensorCfg->setting_list.size()) {
                exp_table[L_EXPOSURE].shutter =
                    (MUINT64)sensorCfg->setting_list.at(i).exp_line_NE;
                exp_table[L_EXPOSURE].gain =
                    (MUINT32)sensorCfg->setting_list.at(i).a_gain_NE;
                pTEST1->QueSensorCtrl(pPipe1, V4L2_CID_MTK_STAGGER_AE_CTRL,
                                        exp_table, NORMALMODE);
                pTEST1->QueBuf(pPipe1);
                pTEST1->QueueRequestFD();

                LOG_MSG("[Frame/Total %u/%u] [Exp(line)] %lu [Gain] %.1f\n",
                    i,
                    pTEST1->m_capture_num,
                    (MUINT64)sensorCfg->setting_list.at(i).exp_line_NE,
                    sensorCfg->setting_list.at(i).a_gain_NE);
            }
        }
        LOG_MSG("[test]End Enque loop\n\n");
        pTEST1->test_is_running = false;
        capture.join();
        LOG_MSG("[test]End Deque loop\n");

        sof.join();
        LOG_MSG("[test]End Sof loop\n");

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
    pTEST1->SetTimerTimeout(12000);

    delete pTEST1;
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
      LOG_ERR("failed to write to file [%s] at written %d bytes\n"
        , fname
        , written);
      ret = false;
      break;
    }
    written += nw;
    cnt++;
  }
//   LOG_INF(
//  "done writing %d bytes to file [%s] in %d passes\n",
//  size, fname, cnt);
  ret |= (::fsync(fd)) ? MTRUE : MFALSE;
  ret |= (::close(fd)) ? MTRUE : MFALSE;
  return ret;
}

static MBOOL onDumpBuffer(void* vaddr,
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
    if (input_sensor_id > DUAL_CAMERA_MAIN_3_SENSOR) {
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
        return MTRUE;
    }

    if (manual_cfg_mapping(config_list) == MTRUE) {
        LOG_ERR("fail at manual_cfg_mapping\n");
        return MTRUE;
    }

    if (bayer_order_mapping(sensorCfg->bayer_order,
                               sensorCfg->bit_depth,
                               salCfg.pixelformate) == MTRUE) {
        LOG_ERR("fail at bayer_order_mapping\n");
        return MTRUE;
    }

    if (sal_sensor_dev_mapping(sensorDev, salCfg)) {
        LOG_ERR("sal_sensor_dev_mapping fail\n");
        return MTRUE;
    }

    if (sensor_id_mapping(sensorCfg->sensorIndex, salCfg.sensor_idx)) {
        LOG_ERR("sal_sensor_dev_mapping fail\n");
        return MTRUE;
    }

    salCfg.width = sensorCfg->img_w;
    salCfg.height = sensorCfg->img_h;

    salCfg.dumpPath = dumpfile;
    salCfg.scenario = sensorCfg->scenario;
    salCfg.sensorInfo_name = config_file_name;
    salCfg.dump_num = sensorCfg->setting_list.size();
    salCfg.first_round = MTRUE;

#if DRL_DEBUG_EN
    LOG_MSG("salCfg.sensor_idx = %d \n", salCfg.sensor_idx);
    LOG_MSG("salCfg.width = %d \n", salCfg.width);
    LOG_MSG("salCfg.height = %d \n", salCfg.height);
    LOG_MSG("salCfg.dumpPath = %s \n", salCfg.dumpPath);
    LOG_MSG("salCfg.scenario = %d \n", salCfg.scenario);
    LOG_MSG("salCfg.sensorInfo_name = %s \n", salCfg.sensorInfo_name);
    LOG_MSG("salCfg.dump_num = %d \n", salCfg.dump_num);
#endif

    switch (sensorCfg->exposure_num) {
        case STAG_2_EXP : {
            stride_temp = sensorCfg->img_w * sensorCfg->bit_depth / byte_length;

            if ((stride_temp % default_pixel_mode) != 0) {
                stride_temp += (default_pixel_mode -
                          (stride_temp % default_pixel_mode));
            }

            salCfg.stride = stride_temp;
            LOG_MSG("2 Exp stagger dump !\n");
            ret |= dump_pure_raw_2exp(salCfg,
                                      manual_setting_dump_deq_ops,
                                      NULL);
            break;
        }

        case STAG_3_EXP : {
            stride_temp = sensorCfg->img_w * sensorCfg->bit_depth / byte_length;

            if ((stride_temp % default_pixel_mode) != 0) {
                stride_temp += (default_pixel_mode -
                          (stride_temp % default_pixel_mode));
            }

            salCfg.stride = stride_temp;
            LOG_MSG("3 Exp stagger dump !\n");
            ret |= dump_pure_raw_3exp(salCfg,
                                      manual_setting_dump_deq_ops,
                                      NULL);
            break;
        }
        default:
            LOG_MSG("Normal dump !\n");
            salCfg.stride = salCfg.width * 2;
            ret |= dump_pure_raw(salCfg, manual_setting_dump_deq_ops, NULL);
            break;
    }

    return ret;
}

static MBOOL _mkdir_p(const char *dumppath) {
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

    // for (ptr = temp_path + 1; ((ptr != NULL) ? *ptr : 0); ptr++) {
    for (ptr = temp_path + 1; *ptr ; ptr++) {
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

MBOOL manual_setting_dump_deq_ops(MUINT32 frame_idx,
            MVOID *addr, const sal_config& config, EXP_MODE exp_num) {
    MUINT32 ret = MFALSE;
    MUINT32 buf_size = 0;
    drl_sensorCfg *sensorCfg = NULL;
    unsigned char *buf_addr = NULL;
    char dumppath[256];
    char filename[256];
    static MUINT32 dump_img_id = 0;
    static MBOOL dump_caopture_before = MFALSE;
#define DUMP_PREFIX "/data/cameradump_"

    dumppath[0] = '\0';
    filename[0] = '\0';
    sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is null\n");
        return MTRUE;
    }

    if (!dump_caopture_before) {
        ret |= dump_captured_info(config.sensorInfo_name,
                              config.dumpPath);
        dump_caopture_before = MTRUE;
    }

    if (sensorCfg->setting_list.at(frame_idx).skip_frame != 0) {
        return ret;
    }

    if (config.dumpPath == NULL) {
        // default dump path
        if (snprintf(dumppath, sizeof(dumppath), "%s%s/",
            DUMP_PREFIX, "camio") < 0) {
            LOG_ERR("snprintf compose dumppath failed\n");
        }
    } else {
        if (snprintf(dumppath, sizeof(dumppath), "%s/", config.dumpPath) < 0) {
            LOG_ERR("snprintf compose dumppath failed\n");
        }
    }

    if (_mkdir_p(dumppath)) {
        LOG_ERR("mkdir fail (%s)\n", dumppath);
        return MTRUE;
    }

    for (MUINT32 i = 0; i < (MUINT32)exp_num; i++) {
        if (exp_num == NORMAL_EXP) {
            if (snprintf(filename, sizeof(filename),
                "%s%04u-%d-%.1f-%.1f-%.1f__%ux%u_%u_%u.%s",
                dumppath,
                dump_img_id,
                0,   // NE
                sensorCfg->setting_list.at(frame_idx).exp_NE,
                sensorCfg->setting_list.at(frame_idx).a_gain_NE
                    / sensorCfg->min_gain,
                sensorCfg->setting_list.at(frame_idx).d_gain,
                config.width,
                config.height,
                sensorCfg->bit_depth,
                sensorCfg->bayer_order,
                "raw") < 0) {
                LOG_ERR("snprintf compose filename failed\n");
            }
        } else {  // stagger raw dump
            switch ((EXP_NUM_ORDER)i) {
                case SE: {
                    MUINT32 exp_type = 1;
                    if (exp_num == STAG_3_EXP)
                        exp_type = 2;
                    if (snprintf(filename, sizeof(filename),
                    "%s%04u-%d-%.1f-%.1f-%.1f-PW%u-PH%u-BW%u__%ux%u_%u_%u.%s",
                        dumppath,
                        dump_img_id,
                        exp_type,   // SE
                        sensorCfg->setting_list.at(frame_idx).exp_SE,
                        sensorCfg->setting_list.at(frame_idx).a_gain_SE
                            / sensorCfg->min_gain,
                        sensorCfg->setting_list.at(frame_idx).d_gain,
                        config.width,
                        config.height,
                        config.stride,
                        config.width,
                        config.height,
                        sensorCfg->bit_depth,
                        sensorCfg->bayer_order,
                        "packed_word") < 0) {
                        LOG_ERR("snprintf compose filename failed\n");
                    }
                    break;
                }
                case ME: {
                    if (snprintf(filename, sizeof(filename),
                    "%s%04u-%d-%.1f-%.1f-%.1f-PW%u-PH%u-BW%u__%ux%u_%u_%u.%s",
                        dumppath,
                        dump_img_id,
                        1,   // ME
                        sensorCfg->setting_list.at(frame_idx).exp_ME,
                        sensorCfg->setting_list.at(frame_idx).a_gain_ME
                            / sensorCfg->min_gain,
                        sensorCfg->setting_list.at(frame_idx).d_gain,
                        config.width,
                        config.height,
                        config.stride,
                        config.width,
                        config.height,
                        sensorCfg->bit_depth,
                        sensorCfg->bayer_order,
                        "packed_word") < 0) {
                        LOG_ERR("snprintf compose filename failed\n");
                    }
                    break;
                }
                case NE: {
                    if (snprintf(filename, sizeof(filename),
                    "%s%04u-%d-%.1f-%.1f-%.1f-PW%u-PH%u-BW%u__%ux%u_%u_%u.%s",
                        dumppath,
                        dump_img_id,
                        0,   // NE
                        sensorCfg->setting_list.at(frame_idx).exp_NE,
                        sensorCfg->setting_list.at(frame_idx).a_gain_NE
                            / sensorCfg->min_gain,
                        sensorCfg->setting_list.at(frame_idx).d_gain,
                        config.width,
                        config.height,
                        config.stride,
                        config.width,
                        config.height,
                        sensorCfg->bit_depth,
                        sensorCfg->bayer_order,
                        "packed_word") < 0) {
                        LOG_ERR("snprintf compose filename failed\n");
                    }
                    break;
                }
                default:
                    LOG_ERR("invalid exp_num(%d) \n", exp_num);
                    return MTRUE;
            }
        }

        buf_size = config.stride * config.height;
        buf_addr = reinterpret_cast<unsigned char*>(addr) +
                        (i * buf_size * sizeof(unsigned char));

        LOG_MSG("base_addr: %p, buf_addr: %p\n", addr, buf_addr);
        ret |= onDumpBuffer(reinterpret_cast<void*>(buf_addr),
                            filename, buf_size);
    }
    dump_img_id++;

    return ret;
}

// DRL test function
MBOOL gain_linearity_init(MUINT32 sensor_dev,
    MUINT32 scenario, drl_test_cfg test_cfg) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg *sensorCfg = NULL;
    sensorCfg = drl_sensorCfg::getInstance();

    if (query_sensor_info(sensor_dev, scenario)) {
        LOG_ERR("query_sensor_info failed !\n");
        return MTRUE;
    }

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
        exp_setting_checker(exp_us, fix_exp_line);

        sensorCfg->min_gain_step = default_step_size;

        while (gain < max_gain) {
            sensor_cfg config;
            config.exp_NE = exp_us;
            config.exp_ME = exp_us;
            config.exp_SE = exp_us;
            config.exp_line_NE = fix_exp_line;
            config.exp_line_ME = fix_exp_line;
            config.exp_line_SE = fix_exp_line;
            config.a_gain_NE = gain;
            config.a_gain_ME = gain;
            config.a_gain_SE = gain;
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
            config.exp_NE = exp_us;
            config.exp_ME = exp_us;
            config.exp_SE = exp_us;
            config.exp_line_NE = fix_exp_line;
            config.exp_line_ME = fix_exp_line;
            config.exp_line_SE = fix_exp_line;
            config.a_gain_NE = gain;
            config.a_gain_ME = gain;
            config.a_gain_SE = gain;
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

static MBOOL manual_cfg_mapping(
     const std::vector<manual_cfg>& config_list) {
    drl_sensorCfg *sensorCfg = NULL;
    sensorCfg = drl_sensorCfg::getInstance();
    MUINT32 index = 0;
    MUINT32 fine_integ_line = 0;
    MBOOL is_stagger_mode = MFALSE;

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
                is_stagger_mode = MTRUE;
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

        // add for skip first frame
        if (sensorCfg->setting_list.empty()) {
            for (MUINT32 copy = 0; copy <= START_DUMP_FRAME; copy++)
                sensorCfg->setting_list.push_back(sensor_config);
        }

        // copy extra setting for skiping frame use
        for (; sensor_config.skip_frame > 0; sensor_config.skip_frame--)
            sensorCfg->setting_list.push_back(sensor_config);

        sensorCfg->setting_list.push_back(sensor_config);
    }

    // work adound for forgetting dump the last frame only stagger mode
    if (is_stagger_mode)
        sensorCfg->setting_list.push_back(sensorCfg->setting_list.back());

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
            }
            // coverity: The condition "ptr != NULL" must be true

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

static MBOOL dump_captured_info(char* dumppath , char* img_dumppath) {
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

    // coverity: Execution cannot reach this statement
    // if (dump_ptr == NULL) {
    //     LOG_ERR("dump_ptr is NULL\n");
    //     return MTRUE;
    // }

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

MBOOL exp_linearity_init(MUINT32 sensor_dev,
    MUINT32 scenario, const drl_test_cfg test_cfg) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg *sensorCfg = NULL;
    sensorCfg = drl_sensorCfg::getInstance();

    if (query_sensor_info(sensor_dev, scenario)) {
        LOG_ERR("query_sensor_info failed !\n");
        return MTRUE;
    }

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
            MUINT64 fix_exp_line = 0;
            exp_setting_checker(exp_us, fix_exp_line);

            // check if the fix_line result is alreadly in the vector
            if (sensorCfg->setting_list.size() != 0) {
                if (fix_exp_line  ==
                    sensorCfg->setting_list.back().exp_line_NE) {
                    exp_us += default_step_size;
                    continue;
                }
            }

            config.exp_NE = exp_us;
            config.exp_ME = exp_us;
            config.exp_SE = exp_us;
            config.exp_line_NE = fix_exp_line;
            config.exp_line_ME = fix_exp_line;
            config.exp_line_SE = fix_exp_line;
            config.a_gain_NE = gain_val;
            config.a_gain_ME = gain_val;
            config.a_gain_SE = gain_val;
            sensorCfg->setting_list.push_back(config);
            exp_us += default_step_size;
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
            MUINT64 fix_exp_line = 0;
            exp_setting_checker(exp_us, fix_exp_line);

            // check if the fix_line result is alreadly in the vector
            if (sensorCfg->setting_list.size() != 0) {
                if (fix_exp_line  ==
                    sensorCfg->setting_list.back().exp_line_NE) {
                    exp_us += step_size;
                    continue;
                }
            }

            config.exp_NE = exp_us;
            config.exp_ME = exp_us;
            config.exp_SE = exp_us;
            config.exp_line_NE = fix_exp_line;
            config.exp_line_ME = fix_exp_line;
            config.exp_line_SE = fix_exp_line;
            config.a_gain_NE = gain_val;
            config.a_gain_ME = gain_val;
            config.a_gain_SE = gain_val;
            sensorCfg->setting_list.push_back(config);
            exp_us += step_size;
        }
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

MBOOL long_exp_linearity_init(MUINT32 sensor_dev,
    MUINT32 scenario, const drl_test_cfg test_cfg) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg *sensorCfg = NULL;
    sensorCfg = drl_sensorCfg::getInstance();

    if (query_sensor_info(sensor_dev, scenario)) {
        LOG_ERR("query_sensor_info failed !\n");
        return MTRUE;
    }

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
        end_val = max_shutter_us;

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
            MUINT64 fix_exp_line = 0;
            exp_setting_checker(exp_us, fix_exp_line);

            // check if the fix_line result is alreadly in the vector
            if (sensorCfg->setting_list.size() != 0) {
                if (fix_exp_line  ==
                    sensorCfg->setting_list.back().exp_line_NE) {
                    exp_us += LONG_EXP_DEFAULT_STEP_SIZE;
                    continue;
                }
            }

            config.exp_NE = exp_us;
            config.exp_ME = exp_us;
            config.exp_SE = exp_us;
            config.exp_line_NE = fix_exp_line;
            config.exp_line_ME = fix_exp_line;
            config.exp_line_SE = fix_exp_line;
            config.a_gain_NE = gain_val;
            config.a_gain_ME = gain_val;
            config.a_gain_SE = gain_val;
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
            MUINT64 fix_exp_line = 0;
            exp_setting_checker(exp_us, fix_exp_line);

            // check if the fix_line result is alreadly in the vector
            if (sensorCfg->setting_list.size() != 0) {
                if (fix_exp_line  ==
                    sensorCfg->setting_list.back().exp_line_NE) {
                    exp_us += step_size;
                    continue;
                }
            }

            config.exp_NE = exp_us;
            config.exp_ME = exp_us;
            config.exp_SE = exp_us;
            config.exp_line_NE = fix_exp_line;
            config.exp_line_ME = fix_exp_line;
            config.exp_line_SE = fix_exp_line;
            config.a_gain_NE = gain_val;
            config.a_gain_ME = gain_val;
            config.a_gain_SE = gain_val;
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

MBOOL brightness_align_init(MUINT32 sensor_dev, MUINT32 scenario,
    const drl_test_cfg test_cfg) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg *sensorCfg = NULL;
    sensorCfg = drl_sensorCfg::getInstance();

    if (query_sensor_info(sensor_dev, scenario)) {
        LOG_ERR("query_sensor_info failed !\n");
        return MTRUE;
    }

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
    MUINT32 fix_exp_line = 0;
    MUINT32 fix_exp_us = 0;
    sensor_cfg config;

    if (gain_val <= min_gain)
        gain_val = min_gain;

    if (gain_val >= max_gain)
        gain_val = max_gain;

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

    // setting exp = 1000
    check_shutter_setting(
        1000,
        TIME,
        min_exp_line,
        min_exp_step,
        line_time,
        fix_exp_line,
        fix_exp_us);

    config.exp_NE = fix_exp_us;
    config.exp_ME = fix_exp_us;
    config.exp_SE = fix_exp_us;
    config.exp_line_NE = fix_exp_line;
    config.exp_line_ME = fix_exp_line;
    config.exp_line_SE = fix_exp_line;
    config.a_gain_NE = gain_val;
    config.a_gain_ME = gain_val;
    config.a_gain_SE = gain_val;
    sensorCfg->setting_list.push_back(config);

    check_shutter_setting(
        (max_shutter_us - 50000),
        TIME,
        min_exp_line,
        min_exp_step,
        line_time,
        fix_exp_line,
        fix_exp_us);

    config.exp_NE = fix_exp_us;
    config.exp_ME = fix_exp_us;
    config.exp_SE = fix_exp_us;
    config.exp_line_NE = fix_exp_line;
    config.exp_line_ME = fix_exp_line;
    config.exp_line_SE = fix_exp_line;
    config.a_gain_NE = gain_val;
    config.a_gain_ME = gain_val;
    config.a_gain_SE = gain_val;
    sensorCfg->setting_list.push_back(config);

    check_shutter_setting(
        1000,
        TIME,
        min_exp_line,
        min_exp_step,
        line_time,
        fix_exp_line,
        fix_exp_us);

    config.exp_NE = fix_exp_us;
    config.exp_ME = fix_exp_us;
    config.exp_SE = fix_exp_us;
    config.exp_line_NE = fix_exp_line;
    config.exp_line_ME = fix_exp_line;
    config.exp_line_SE = fix_exp_line;
    config.a_gain_NE = gain_val;
    config.a_gain_ME = gain_val;
    config.a_gain_SE = gain_val;
    sensorCfg->setting_list.push_back(config);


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

MBOOL bining_ratio_init(MUINT32 sensor_dev,
        MUINT32 scenario, const drl_test_cfg test_cfg) {
    drl_sensorCfg *sensorCfg = NULL;
    sensorCfg = drl_sensorCfg::getInstance();

    if (query_sensor_info(sensor_dev, scenario)) {
        LOG_ERR("query_sensor_info failed !\n");
        return MTRUE;
    }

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
        MDOUBLE local_exp = 0.0;
        MUINT64 fix_exp_line = 0;
        sensor_cfg config;
        local_exp = sensorCfg->valid_region.exp_middle;
        exp_setting_checker(local_exp, fix_exp_line);
        config.exp_NE = local_exp;
        config.exp_ME = local_exp;
        config.exp_SE = local_exp;
        config.exp_line_NE = fix_exp_line;
        config.exp_line_ME = fix_exp_line;
        config.exp_line_SE = fix_exp_line;
        config.a_gain_NE = sensorCfg->valid_region.gain;
        config.a_gain_ME = sensorCfg->valid_region.gain;
        config.a_gain_SE = sensorCfg->valid_region.gain;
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

MBOOL flicker_init(MUINT32 sensor_dev,
        MUINT32 scenario, const drl_test_cfg test_cfg) {
    drl_sensorCfg *sensorCfg = NULL;
    NSCam::IHalSensor* pHalSensor = NULL;

    if (query_sensor_info(sensor_dev, scenario)) {
        LOG_ERR("query_sensor_info failed !\n");
        return MTRUE;
    }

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

    sensorCfg->setting_list.clear();

    if (sensorCfg->fps == 0) {
        LOG_ERR("sensorCfg->fps is 0 (prevent 0 divide)\n");
        return MTRUE;
    }

    if (sensorCfg->valid_region.exp_lower > ((MDOUBLE)1000 / sensorCfg->fps)) {
        LOG_ERR("exp_lower(%f) is larger than flikcer frame length\n",
                sensorCfg->valid_region.exp_lower);
        return MTRUE;
    }

#define flicker_repeat 40

    {
        sensor_cfg config;
        config.exp_NE = sensorCfg->valid_region.exp_lower;
        config.exp_ME = sensorCfg->valid_region.exp_lower;
        config.exp_SE = sensorCfg->valid_region.exp_lower;
        config.exp_line_NE = sensorCfg->valid_region.exp_lower_line;
        config.exp_line_ME = sensorCfg->valid_region.exp_lower_line;
        config.exp_line_SE = sensorCfg->valid_region.exp_lower_line;
        config.a_gain_NE = sensorCfg->valid_region.gain;
        config.a_gain_ME = sensorCfg->valid_region.gain;
        config.a_gain_SE = sensorCfg->valid_region.gain;
        for (MUINT32 i = 0; i < flicker_repeat; i++)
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

MBOOL pure_raw_dump_init(MUINT32 sensor_dev,
        MUINT32 scenario, const drl_test_cfg test_cfg) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg *sensorCfg = NULL;
    NSCam::IHalSensor* pHalSensor = NULL;

    sensorCfg = drl_sensorCfg::getInstance();

    if (query_sensor_info(sensor_dev, scenario)) {
        LOG_ERR("query_sensor_info failed !\n");
        return MTRUE;
    }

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

        if (test_cfg.drl_fix_value)
            exp_us = test_cfg.drl_fix_value;

        exp_setting_checker(exp_us, fix_exp_line);

        if (fix_exp_line > sensorCfg->max_exp_line_NE)
            fix_exp_line = sensorCfg->max_exp_line_NE;

        if (fix_exp_line < sensorCfg->min_exp_line)
            fix_exp_line = sensorCfg->min_exp_line;

        config.exp_NE = exp_us;
        config.exp_ME = exp_us;
        config.exp_SE = exp_us;
        config.exp_line_NE = fix_exp_line;
        config.exp_line_ME = fix_exp_line;
        config.exp_line_SE = fix_exp_line;
        config.a_gain_NE = sensorCfg->min_gain;
        config.a_gain_ME = sensorCfg->min_gain;
        config.a_gain_SE = sensorCfg->min_gain;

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

MBOOL perframe_ctl_init(MUINT32 sensor_dev,
        MUINT32 scenario, const drl_test_cfg test_cfg) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg *sensorCfg = NULL;
    NSCam::IHalSensor* pHalSensor = NULL;

    sensorCfg = drl_sensorCfg::getInstance();

    if (query_sensor_info(sensor_dev, scenario)) {
        LOG_ERR("query_sensor_info failed !\n");
        return MTRUE;
    }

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
        config.exp_NE = sensorCfg->valid_region.exp_lower;
        config.exp_ME = sensorCfg->valid_region.exp_lower;
        config.exp_SE = sensorCfg->valid_region.exp_lower;
        config.exp_line_NE = sensorCfg->valid_region.exp_lower_line;
        config.exp_line_ME = sensorCfg->valid_region.exp_lower_line;
        config.exp_line_SE = sensorCfg->valid_region.exp_lower_line;
        config.a_gain_NE = sensorCfg->valid_region.gain;
        config.a_gain_ME = sensorCfg->valid_region.gain;
        config.a_gain_SE = sensorCfg->valid_region.gain;
        for (MUINT32 i = 0; i < repeat; i++)
            sensorCfg->setting_list.push_back(config);

        config.exp_NE = sensorCfg->valid_region.exp_middle;
        config.exp_ME = sensorCfg->valid_region.exp_middle;
        config.exp_SE = sensorCfg->valid_region.exp_middle;
        config.exp_line_NE = sensorCfg->valid_region.exp_middle_line;
        config.exp_line_ME = sensorCfg->valid_region.exp_middle_line;
        config.exp_line_SE = sensorCfg->valid_region.exp_middle_line;
        config.a_gain_NE = sensorCfg->valid_region.gain;
        config.a_gain_ME = sensorCfg->valid_region.gain;
        config.a_gain_SE = sensorCfg->valid_region.gain;
        for (MUINT32 i = 0; i < repeat; i++)
            sensorCfg->setting_list.push_back(config);
    }


    // test case 2  keep shutter modify gain
    {
        MUINT64 total_luma = 0;
        MDOUBLE new_gain = 0.0;
        sensor_cfg config;

        config.exp_NE = sensorCfg->valid_region.exp_lower;
        config.exp_ME = sensorCfg->valid_region.exp_lower;
        config.exp_SE = sensorCfg->valid_region.exp_lower;
        config.exp_line_NE = sensorCfg->valid_region.exp_lower_line;
        config.exp_line_ME = sensorCfg->valid_region.exp_lower_line;
        config.exp_line_SE = sensorCfg->valid_region.exp_lower_line;
        config.a_gain_NE = sensorCfg->valid_region.gain;
        config.a_gain_ME = sensorCfg->valid_region.gain;
        config.a_gain_SE = sensorCfg->valid_region.gain;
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

        config.exp_NE = sensorCfg->valid_region.exp_lower;
        config.exp_ME = sensorCfg->valid_region.exp_lower;
        config.exp_SE = sensorCfg->valid_region.exp_lower;
        config.exp_line_NE = sensorCfg->valid_region.exp_lower_line;
        config.exp_line_ME = sensorCfg->valid_region.exp_lower_line;
        config.exp_line_SE = sensorCfg->valid_region.exp_lower_line;
        config.a_gain_NE = new_gain;
        config.a_gain_ME = new_gain;
        config.a_gain_SE = new_gain;
        for (MUINT32 i = 0; i < repeat; i++)
            sensorCfg->setting_list.push_back(config);
    }


    // test case 3  keep luma modify gain & shutter
    {
        MUINT64 total_luma = 0;
        MDOUBLE new_gain = 0.0;
        sensor_cfg config;

        config.exp_NE = sensorCfg->valid_region.exp_middle;
        config.exp_ME = sensorCfg->valid_region.exp_middle;
        config.exp_SE = sensorCfg->valid_region.exp_middle;
        config.exp_line_NE = sensorCfg->valid_region.exp_middle_line;
        config.exp_line_ME = sensorCfg->valid_region.exp_middle_line;
        config.exp_line_SE = sensorCfg->valid_region.exp_middle_line;
        config.a_gain_NE = sensorCfg->valid_region.gain;
        config.a_gain_ME = sensorCfg->valid_region.gain;
        config.a_gain_SE = sensorCfg->valid_region.gain;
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

        config.exp_NE = sensorCfg->valid_region.exp_lower;
        config.exp_ME = sensorCfg->valid_region.exp_lower;
        config.exp_SE = sensorCfg->valid_region.exp_lower;
        config.exp_line_NE = sensorCfg->valid_region.exp_lower_line;
        config.exp_line_ME = sensorCfg->valid_region.exp_lower_line;
        config.exp_line_SE = sensorCfg->valid_region.exp_lower_line;
        config.a_gain_NE = new_gain;
        config.a_gain_ME = new_gain;
        config.a_gain_SE = new_gain;
        for (MUINT32 i = 0; i < repeat; i++)
            sensorCfg->setting_list.push_back(config);

        config.exp_NE = sensorCfg->valid_region.exp_middle;
        config.exp_ME = sensorCfg->valid_region.exp_middle;
        config.exp_SE = sensorCfg->valid_region.exp_middle;
        config.exp_line_NE = sensorCfg->valid_region.exp_middle_line;
        config.exp_line_ME = sensorCfg->valid_region.exp_middle_line;
        config.exp_line_SE = sensorCfg->valid_region.exp_middle_line;
        config.a_gain_NE = sensorCfg->valid_region.gain;
        config.a_gain_ME = sensorCfg->valid_region.gain;
        config.a_gain_SE = sensorCfg->valid_region.gain;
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

MBOOL gain_table_linearity_init(MUINT32 sensor_dev,
    MUINT32 scenario, const drl_test_cfg test_cfg) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg *sensorCfg = NULL;
    NSCam::IHalSensor* pHalSensor = NULL;
    sensorCfg = drl_sensorCfg::getInstance();

    if (query_sensor_info(sensor_dev, scenario)) {
        LOG_ERR("query_sensor_info failed !\n");
        return MTRUE;
    }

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
        LOG_MSG("[Gain] Default config (Gain table)");
        MUINT64 fix_exp_line = 0;
        MDOUBLE exp_us = 1000.0;
        exp_setting_checker(exp_us, fix_exp_line);

        sensorCfg->min_gain_step = 1;
        LOG_MSG("gain_table_size = %d", gain_table_size);
        for (MUINT32 i = 0; i < gain_table_size; i++) {
            sensor_cfg config;
            MDOUBLE gain_ratio = 0;
            MUINT32 local_gain = 0;
            MUINT32 multiple = 0;
            local_gain = gain_table[i];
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
        LOG_MSG("[Gain] Manual Gain table config");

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
            LOG_ERR("[Gain] start_val is larger than end_val");
            ret = MTRUE;
            delete[] gain_table;
            return ret;
        }

        for (MUINT32 i = start_val; i <end_val; i+= sensorCfg->min_gain_step) {
            sensor_cfg config;
            MDOUBLE gain_ratio = 0;
            MUINT32 local_gain = 0;
            MUINT32 multiple = 0;

            local_gain = gain_table[i];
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
        // coverity: Execution cannot reach this statement
        // if (sensorCfg == NULL) {
        //     LOG_ERR("sensorCfg is null\n");
        //     return MTRUE;
        // }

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

MBOOL linearity_deq(MUINT32 frame_idx, MVOID *addr,
                    const sal_config& config, EXP_MODE exp_num) {
    MUINT32 ret = MFALSE;
    MUINT32 buf_size = 0;
    drl_sensorCfg *sensorCfg = NULL;
    unsigned char *buf_addr = NULL;
    MUINT32 exp_Num = (MUINT32)exp_num;
    char dumppath[256];
    char filename[256];

    dumppath[0] = '\0';
    filename[0] = '\0';
    sensorCfg = drl_sensorCfg::getInstance();

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is null\n");
        return MTRUE;
    }

    if (snprintf(dumppath, sizeof(dumppath),
        "%s%s/", DUMP_PREFIX, "camio") < 0) {
        LOG_ERR("snprintf compose dumppath failed\n");
    }

    if (mkdir(dumppath, S_IRWXU | S_IRWXG | S_IROTH | S_IXOTH) < 0) {
         LOG_MSG("path(%s) mkdir return < 0\n", dumppath);
    }

    for (MUINT32 i = 0; i < exp_Num; i++) {
        switch ((EXP_NUM_ORDER)i) {
            case SE: {
                if (snprintf(filename, sizeof(filename),
                   "%s%04d_%dx%d_%d__%d__%d_SE_.%s",
                   dumppath,
                   frame_idx,
                   config.width,
                   config.height,
                   config.stride,
                   (MUINT32)sensorCfg->setting_list.at(frame_idx).exp_SE,
                   (MUINT32)sensorCfg->setting_list.at(frame_idx).a_gain_SE,
                   "raw") < 0) {
                    LOG_ERR("snprintf compose filename failed\n");
                }
                break;
            }
            case ME: {
                if (snprintf(filename, sizeof(filename),
                   "%s%04d_%dx%d_%d__%d__%d_ME_.%s",
                   dumppath,
                   frame_idx,
                   config.width,
                   config.height,
                   config.stride,
                   (MUINT32)sensorCfg->setting_list.at(frame_idx).exp_ME,
                   (MUINT32)sensorCfg->setting_list.at(frame_idx).a_gain_ME,
                   "raw") < 0) {
                    LOG_ERR("snprintf compose filename failed\n");
                }
                break;
            }
            case NE: {
                if (snprintf(filename, sizeof(filename),
                   "%s%04d_%dx%d_%d__%d__%d_NE_.%s",
                   dumppath,
                   frame_idx,
                   config.width,
                   config.height,
                   config.stride,
                   (MUINT32)sensorCfg->setting_list.at(frame_idx).exp_NE,
                   (MUINT32)sensorCfg->setting_list.at(frame_idx).a_gain_NE,
                   "raw") < 0) {
                    LOG_ERR("snprintf compose filename failed\n");
                }
                break;
            }
            default:
                LOG_ERR("invalid exp_num(%d) \n", exp_num);
                return MTRUE;
        }

        buf_size = config.stride * config.height;
        buf_addr = reinterpret_cast<unsigned char*>(addr) +
                        (i * buf_size * sizeof(unsigned char));
        LOG_MSG("base_addr: %p, buf_addr: %p\n", addr, buf_addr);
        ret |= onDumpBuffer(reinterpret_cast<void*>(buf_addr),
                            filename, buf_size);
    }
    return ret;
}

MBOOL gain_linearity_eval(mean_list_struct* mean_list,
        MUINT32 const exp_tpye, MUINT32 const drl_test_case) {
    MUINT32 ret = MFALSE;
    ret |= check_piexl_increase(mean_list);
    ret |= check_drl_linearity(mean_list, exp_tpye, drl_test_case);
    return ret;
}

MBOOL exp_linearity_eval(mean_list_struct* mean_list,
        MUINT32 const exp_tpye, MUINT32 const drl_test_case) {
    MUINT32 ret = MFALSE;
    ret |= check_piexl_increase(mean_list);
    ret |= check_drl_linearity(mean_list, exp_tpye, drl_test_case);
    return ret;
}

MBOOL IQ_linearity_eval(mean_list_struct* mean_list,
        MUINT32 const exp_tpye, MUINT32 const drl_test_case) {
    MUINT32 ret = MFALSE;
    ret |= check_IQ_linearity(mean_list);
    return ret;
}

MBOOL IQ_bining_type_eval(mean_list_struct* mean_list,
        MUINT32 const exp_tpye, MUINT32 const drl_test_case) {
    MUINT32 ret = MFALSE;
    ret |= check_IQ_linearity(mean_list);
    ret |= check_bining_ratio(mean_list);
    return ret;
}

MBOOL IQ_bining_type_based_eval(mean_list_struct* mean_list,
        MUINT32 const exp_tpye, MUINT32 const drl_test_case) {
    MUINT32 ret = MFALSE;
    ret |= check_IQ_linearity(mean_list);
    ret |= cal_binning_ratio_base(mean_list);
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

MBOOL query_sensor_info(MUINT32 sensor_dev,
    MUINT32 scenario) {
    MUINT32 ret = MFALSE;
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    NSCam::IHalSensorList* const pHalSensorList = NSCam::IHalSensorList::get();
    NSCam::SensorStaticInfo sensorStaticInfo;
    NSCam::IHalSensor* pHalSensor = NULL;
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
        if (sensor_dev & sensorIndexDual) {
            MUINT32 sensorIndex = i;
            MUINT32 min_exp_line = 0;
            MUINT32 max_exp_line_NE = 0;
            MUINT32 max_exp_line_ME = 0;
            MUINT32 max_exp_line_SE = 0;
            MUINT32 min_step_size = 1;
            MUINT32 fine_integ_line = 0;
            MUINT32 min_gain = 0;
            MUINT32 max_gain = 0;
            MUINT32 line_time = 0;
            MUINT32 frame_line = 0;
            MUINT32 frame_length = 0;
            MUINT32 line_length = 0;
            MUINT64 pixel_clock = 0;
            MBOOL is_4cell = 0;
            MBOOL hdr_support = 0;
            MUINT32 stagger_scenario;
            MUINT32 bit_depth = 0;
            MUINT32 img_w = 0;
            MUINT32 img_h = 0;
            MUINT32 bayer_order = 0;
            MUINT32 fps = 0;
            MUINT32 bin_sum_ratio = 0;
            MUINT32 exposure_num = 0;
            NSCam::SensorVCInfo2 vc_info;
            NSCam::IHalSensor::ConfigParam sensor_cfg;
            pHalSensorList->querySensorStaticInfo(
                    sensorIndexDual, &sensorStaticInfo);

            if (sensorStaticInfo.HDR_Support >= HDR_SUPPORT_STAGGER_MIN &&
                sensorStaticInfo.HDR_Support <= HDR_SUPPORT_STAGGER_MAX) {
                hdr_support = MTRUE;
            }

            if (NSCam::SENSOR_RAW_4CELL == sensorStaticInfo.rawFmtType ||
               NSCam::SENSOR_RAW_4CELL_BAYER == sensorStaticInfo.rawFmtType) {
                is_4cell = MTRUE;
            }

            pHalSensor =
                pHalSensorList->createSensor(szCallerName, sensorIndex);

            if (pHalSensor == NULL) {
                LOG_ERR("pHalSensor is null\n");
                return MTRUE;
            }

            if (pHalSensor->sendCommand(sensorIndexDual,
                        NSCam::SENSOR_CMD_GET_SENSOR_VC_INFO2,
                        (MUINTPTR)&vc_info,
                        (MUINTPTR)&scenario,
                        0)) {
                        LOG_ERR("SENSOR_CMD_GET_SENSOR_VC_INFO2 fail\n");
                        ret |= MTRUE;
            }

            // get vcfin by scenario
            for (MUINT32 j = 0; j < vc_info.vcInfo2s.size(); j++) {
                switch (vc_info.vcInfo2s[j].VC_FEATURE) {
                    case VC_RAW_DATA:
                    case VC_RAW_DATA_MAX:
                    case VC_STAGGER_NE:
                         exposure_num++;
                        LOG_MSG("vc_info get NE\n");
                        break;
                    case VC_STAGGER_SE:
                         exposure_num++;
                        LOG_MSG("vc_info get SE\n");
                        break;
                    case VC_STAGGER_ME:
                         exposure_num++;
                        LOG_MSG("vc_info get ME\n");
                        break;
                    default:
                        break;
                }
            }

            if (vc_info.vcInfo2s.size() == 0)
                exposure_num = 1;

            LOG_MSG("Exposure Num = %u at scenario %u\n",
                    exposure_num, scenario);


            if (pHalSensor->sendCommand( sensorIndexDual,
                        NSCam::SENSOR_CMD_GET_MIN_SHUTTER_BY_SCENARIO,
                        (MUINTPTR)&scenario,
                        (MUINTPTR)&min_exp_line,
                        (MUINTPTR)&min_step_size)) {
                        LOG_ERR("GET_MIN_SHUTTER_BY_SCENARIO fail\n");
                        ret |= MTRUE;
            }

            switch (exposure_num) {
                case STAG_2_EXP: {
                    MUINT32 exp_type = VC_STAGGER_NE;
                    if (pHalSensor->sendCommand(sensorIndexDual,
                        NSCam::SENSOR_CMD_GET_MAX_EXP_LINE_BY_SCENARIO,
                        (MUINTPTR)&scenario,
                        (MUINTPTR)&exp_type,
                        (MUINTPTR)&max_exp_line_NE)) {
                            LOG_ERR("GET_MAX_EXP_LINE_BY_SCENARIO fail\n");
                            ret |= MTRUE;
                    }

                    exp_type = VC_STAGGER_ME;
                    if (pHalSensor->sendCommand(sensorIndexDual,
                    NSCam::SENSOR_CMD_GET_MAX_EXP_LINE_BY_SCENARIO,
                    (MUINTPTR)&scenario,
                    (MUINTPTR)&exp_type,
                    (MUINTPTR)&max_exp_line_SE)) {
                        LOG_ERR("GET_MAX_EXP_LINE_BY_SCENARIO fail\n");
                        ret |= MTRUE;
                    }

                    if (max_exp_line_NE < min_exp_line) {
                        LOG_ERR("max_exp_line_NE (%d) query invaild \n",
                            max_exp_line_NE);
                        ret |= MTRUE;
                    }

                    if (max_exp_line_SE < min_exp_line) {
                        LOG_ERR("max_exp_line_SE (%d) query invaild \n",
                            max_exp_line_SE);
                        ret |= MTRUE;
                    }
                    break;
                }
                case STAG_3_EXP: {
                    MUINT32 exp_type = VC_STAGGER_NE;
                    if (pHalSensor->sendCommand(sensorIndexDual,
                        NSCam::SENSOR_CMD_GET_MAX_EXP_LINE_BY_SCENARIO,
                        (MUINTPTR)&scenario,
                        (MUINTPTR)&exp_type,
                        (MUINTPTR)&max_exp_line_NE)) {
                            LOG_ERR("GET_MAX_EXP_LINE_BY_SCENARIO fail\n");
                            ret |= MTRUE;
                    }

                    exp_type = VC_STAGGER_ME;
                    if (pHalSensor->sendCommand(sensorIndexDual,
                            NSCam::SENSOR_CMD_GET_MAX_EXP_LINE_BY_SCENARIO,
                            (MUINTPTR)&scenario,
                            (MUINTPTR)&exp_type,
                            (MUINTPTR)&max_exp_line_ME)) {
                                LOG_ERR("GET_MAX_EXP_LINE_BY_SCENARIO fail\n");
                                ret |= MTRUE;
                    }

                    exp_type = VC_STAGGER_SE;
                    if (pHalSensor->sendCommand(sensorIndexDual,
                        NSCam::SENSOR_CMD_GET_MAX_EXP_LINE_BY_SCENARIO,
                        (MUINTPTR)&scenario,
                        (MUINTPTR)&exp_type,
                        (MUINTPTR)&max_exp_line_SE)) {
                            LOG_ERR("GET_MAX_EXP_LINE_BY_SCENARIO fail\n");
                            ret |= MTRUE;
                    }

                    if (max_exp_line_NE < min_exp_line) {
                        LOG_ERR("max_exp_line_NE (%d) query invaild \n",
                            max_exp_line_NE);
                        ret |= MTRUE;
                    }

                    if (max_exp_line_ME < min_exp_line) {
                        LOG_ERR("max_exp_line_ME (%d) query invaild \n",
                            max_exp_line_ME);
                        ret |= MTRUE;
                    }

                    if (max_exp_line_SE < min_exp_line) {
                        LOG_ERR("max_exp_line_SE (%d) query invaild \n",
                            max_exp_line_SE);
                        ret |= MTRUE;
                    }
                    break;
                }
                default: {
                    MUINT32 exp_type = VC_STAGGER_NE;
                    if (pHalSensor->sendCommand(sensorIndexDual,
                            NSCam::SENSOR_CMD_GET_MAX_EXP_LINE_BY_SCENARIO,
                            (MUINTPTR)&scenario,
                            (MUINTPTR)&exp_type,
                            (MUINTPTR)&max_exp_line_NE)) {
                            LOG_ERR("GET_MAX_EXP_LINE_BY_SCENARIO fail\n");
                            ret |= MTRUE;
                            }

                    if (max_exp_line_NE < min_exp_line) {
                        LOG_ERR("max_exp_line_NE (%d) query invaild \n",
                            max_exp_line_NE);
                        ret |= MTRUE;
                    }
                    break;
                }
            }

            if (pHalSensor->sendCommand( sensorIndexDual,
                    NSCam::SENSOR_CMD_GET_FINE_INTEGRATION_LINE,
                    (MUINTPTR)&scenario,
                    (MUINTPTR)&fine_integ_line,
                    0)) {
                    LOG_ERR("SENSOR_CMD_GET_FINE_INTEGRATION_LINE fail\n");
                    ret |= MTRUE;
                    }

            if (pHalSensor->sendCommand( sensorIndexDual,
                    NSCam::SENSOR_CMD_GET_GAIN_RANGE_BY_SCENARIO,
                    (MUINTPTR)&scenario,
                    (MUINTPTR)&min_gain,
                    (MUINTPTR)&max_gain)) {
                    LOG_ERR("GET_GAIN_RANGE_BY_SCENARIO fail\n");
                    ret |= MTRUE;
                    }

            if (pHalSensor->sendCommand( sensorIndexDual,
                    NSCam::SENSOR_CMD_GET_FRAME_SYNC_PIXEL_LINE_NUM_BY_SCENARIO,
                    (MUINTPTR)&scenario,
                    (MUINTPTR)&line_length,
                    0)) {
                    LOG_ERR(
                        "GET_FRAME_SYNC_PIXEL_LINE_NUM_BY_SCENARIO fail\n");
                    ret |= MTRUE;
                    }

            sensor_cfg.scenarioId = scenario;
            if (pHalSensor->sendCommand( sensorIndexDual,
                    NSCam::SENSOR_CMD_GET_BINNING_TYPE,
                    (MUINTPTR)&bin_sum_ratio,
                    (MUINTPTR)&sensor_cfg,
                    0)) {
                    LOG_ERR(
                        "GET_BINNING_TYPE fail\n");
                    ret |= MTRUE;
                    }

            line_length = line_length & 0xFFFF;
            if (pHalSensor->sendCommand( sensorIndexDual,
                    NSCam::SENSOR_CMD_GET_PIXEL_CLOCK_FREQ_BY_SCENARIO,
                    (MUINTPTR)&scenario,
                    (MUINTPTR)&pixel_clock,
                    0)) {
                    LOG_ERR("GET_FRAME_SYNC_PIXEL_LINE_NUM_BY_SCENARIO fail\n");
                    ret |= MTRUE;
                    }

            line_time =
                (MUINT32)(((MUINT64)line_length * 1000000 +
                    ((pixel_clock / 1000) - 1)) / (pixel_clock / 1000));

            if (line_time == 0) {
                LOG_ERR("line_time is NULL\n");
                ret |= MTRUE;
            }

            if (pHalSensor->sendCommand(sensorIndexDual,
                    NSCam::SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
                    (MUINTPTR)&scenario,
                    (MUINTPTR)&sensorStaticInfo.mode_stats[scenario].cropInfo,
                    0)) {
                    LOG_ERR("SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO fail\n");
                    ret |= MTRUE;
            }

            img_w = sensorStaticInfo.mode_stats[scenario].cropInfo.w2_tg_size;
            if (img_w == 0) {
                LOG_ERR("img_w is NULL\n");
                ret |= MTRUE;
            }

            img_h = sensorStaticInfo.mode_stats[scenario].cropInfo.h2_tg_size;
            if (img_h == 0) {
                LOG_ERR("img_h is NULL\n");
                ret |= MTRUE;
            }

            if (pHalSensor->sendCommand(sensorIndexDual,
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

            bayer_order = sensorStaticInfo.sensorFormatOrder;
            switch (sensorStaticInfo.rawSensorBit) {
                case NSCam::RAW_SENSOR_8BIT:   bit_depth = 8;  break;
                case NSCam::RAW_SENSOR_10BIT:  bit_depth = 10; break;
                case NSCam::RAW_SENSOR_12BIT:  bit_depth = 12; break;
                case NSCam::RAW_SENSOR_14BIT:  bit_depth = 14; break;
                default: {
                    LOG_ERR("Err sen raw fmt(%d) err\n",
                        sensorStaticInfo.rawSensorBit);
                    ret |= MTRUE;
                    break;
                }
            }


            sensorCfg->max_exp_line_NE = max_exp_line_NE;
            sensorCfg->max_exp_line_ME = max_exp_line_ME;
            sensorCfg->max_exp_line_SE = max_exp_line_SE;
            sensorCfg->min_exp_line = min_exp_line;
            sensorCfg->min_exp_step = min_step_size;
            sensorCfg->fine_integ_line = fine_integ_line;
            sensorCfg->max_gain = max_gain;
            sensorCfg->min_gain = min_gain;
            sensorCfg->line_timeNs = line_time;
            sensorCfg->is_4cell = is_4cell;
            sensorCfg->hdr_support = hdr_support;
            sensorCfg->exposure_num = exposure_num;
            sensorCfg->sensorIndex = sensorIndexDual;
            sensorCfg->scenario = scenario;
            sensorCfg->pHalSensor = pHalSensor;
            sensorCfg->img_w = img_w;
            sensorCfg->img_h = img_h;
            sensorCfg->fps = fps;
            sensorCfg->bit_depth = bit_depth;
            sensorCfg->bayer_order = bayer_order;
            sensorCfg->bin_sum_ratio = (bin_sum_ratio > 1000)?
                (MDOUBLE)bin_sum_ratio / 1000: (MDOUBLE)bin_sum_ratio;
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
            LOG_MSG("min_exp_line       = %d\n", sensorCfg->min_exp_line);
            LOG_MSG("min_exp_step       = %d\n", sensorCfg->min_exp_step);
            LOG_MSG("fine_integ_line    = %f\n",
                    (MDOUBLE)sensorCfg->fine_integ_line / 1000.0);

            LOG_MSG("max_gain           = %d\n", sensorCfg->max_gain);
            LOG_MSG("min_gain           = %d\n", sensorCfg->min_gain);
            LOG_MSG("line_timeNs        = %d\n", sensorCfg->line_timeNs);
            LOG_MSG("is_4cell           = %d\n", sensorCfg->is_4cell);
            LOG_MSG("sensorIndex        = %d\n", sensorCfg->sensorIndex);
            LOG_MSG("scenario           = %d\n", sensorCfg->scenario);
            LOG_MSG("hdr_support        = %d\n", sensorCfg->hdr_support);
            LOG_MSG("exposure_num       = %d\n", sensorCfg->exposure_num);
            LOG_MSG("pHalSensor addr    = 0x%p\n", sensorCfg->pHalSensor);
            LOG_MSG("img_w              = %d\n", sensorCfg->img_w);
            LOG_MSG("img_h              = %d\n", sensorCfg->img_h);
            LOG_MSG("fps                = %d\n", sensorCfg->fps);
            LOG_MSG("bit_depth          = %d\n", sensorCfg->bit_depth);
            LOG_MSG("bayer_order        = %d\n", sensorCfg->bayer_order);
            LOG_MSG("bin_sum_ratio      = %f\n", sensorCfg->bin_sum_ratio);
            LOG_MSG("pixel_clock        = %llu\n", pixel_clock);
#endif
            return ret;
        }
    }
    LOG_ERR("sensor not found with given sensor_dev %d\n", sensor_dev);
    return MTRUE;
}

static MVOID check_shutter_setting(MUINT32 exp_input,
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

FILE *file_create(const char* path, const char* file_name , const char* mode) {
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

MUINT file_close(const char* file_name, FILE *file) {
    MUINT ret = MFALSE;
    if (file != NULL) {
        if (fclose(file) == NULL) {
            printf("%s file close !\n", file_name);
        } else {
            LOG_ERR("%s file close fail!\n", file_name);
            ret = MTRUE;
        }
    }
    return ret;
}

static int seninf_init(void) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    int sensorFixIndex = IMGSENSOR_SENSOR_DUAL2IDX(sensorCfg->sensorIndex);
    return streamon(sensorFixIndex, 1);
}

MBOOL cal_raw_means(const MUINT32 test_case, mean_list_struct& mean_list,
        MUINT32 pack_en, const char* type) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    struct dirent **file_name_list = NULL;
    MDOUBLE max_mean_diff = 0.0;
    MDOUBLE min_mean_diff = 65535.0;
    MDOUBLE std_temp = 0.0;
    MUINT16 RAW_size_w = 0;
    MUINT16 RAW_size_h = 0;
    MUINT8 *read_buf = NULL;
    MUINT16 *pOutBuf = NULL;
    MUINT16 bayer_order = 0;
    MUINT16 img_id = START_DUMP_FRAME;
    MUINT16 parse_w = 0;
    MUINT16 parse_h = 0;
    MUINT16 parse_stride = 0;
    MUINT32 parse_exp = 0;
    MUINT32 parse_gain = 0;
    MBOOL target_file = MFALSE;
    char parse_exp_type[256];
    char fmt[256];
    MINT16 const file_count = scandir(dirName,
        &file_name_list, NULL, alphasort);

    LOG_MSG("file_count %d\n", file_count);

    if (mean_list.mean_table.size())
        mean_list.deallocate_mean_table();

    if (file_count < NULL) {
        LOG_MSG(
            "Cannot open %s(no raw file: %s)\n", dirName, ::strerror(errno));
        return MTRUE;
    }

    if (file_name_list == NULL) {
        LOG_ERR("file_name_list is null\n");
        return MTRUE;
    }

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is null\n");
        return MTRUE;
    }
    RAW_size_w = sensorCfg->img_w;
    RAW_size_h = sensorCfg->img_h;
    bayer_order = sensorCfg->bayer_order;

#if DRL_DEBUG_EN
    LOG_MSG("===========File name List==============\n");
    for (MUINT32 i = 0; i < file_count ; i++)
        LOG_MSG("file_name_list[%d] = %s\n", i, file_name_list[i]->d_name);
#endif

    // check if target to the img with corresponding port
    for (MUINT16 i = 0; i < file_count; i++) {
        if (file_name_list[i]->d_name[0] != '.') {
            if (sscanf(file_name_list[i]->d_name, "%d_%dx%d_%d__%d__%d_%2s",
                &img_id, &parse_w, &parse_h, &parse_stride, &parse_exp,
                &parse_gain, &parse_exp_type) < 7) {
                    LOG_ERR("file: %s skip for parsing\n",
                        file_name_list[i]->d_name);
                    continue;
                }

            if ((parse_w == RAW_size_w) &&
                (parse_h == RAW_size_h) &&
                (strcmp(parse_exp_type, type) == 0)) {
                target_file = MTRUE;
                LOG_MSG(
                    "Target file:id = %d, width(%d) height(%d), tpye(%s)\n"
                    , img_id
                    , parse_w
                    , parse_h
                    , parse_exp_type);
                break;
            }
        }
    }

    if (target_file == MFALSE) {
        if (RAW_size_w != parse_w)
            LOG_ERR(
                "width is not match: expect width: %d, receive width: %d\n"
                , RAW_size_w, parse_w);

        if (RAW_size_h != parse_h)
            LOG_ERR(
                "height is not match: expect height: %d, receive height: %d\n"
                , RAW_size_h, parse_h);
        delete file_name_list;
        return MTRUE;
    }

    if (parse_w * 2 != parse_stride) {
        MUINT32 stride_temp = 0;
        stride_temp = sensorCfg->img_w * sensorCfg->bit_depth / byte_length;

        if ((stride_temp % default_pixel_mode) != 0) {
            stride_temp += (default_pixel_mode -
                      (stride_temp % default_pixel_mode));
        }

        if (stride_temp  != parse_stride) {
            LOG_ERR(
                "Expected stride(%d)  Receivce stride(%d)\n"
                , stride_temp, parse_stride);
        }

        if (pack_en != PACK) {
            LOG_MSG("parse_w(%d) parse_stride(%d) -> [Run packed mode]\n",
                parse_w,
                parse_stride);
        }
        pack_en = PACK;
    }
    // Allocate read_buf for loading img
    read_buf = new MUINT8[(MUINT64)(parse_stride * RAW_size_h)];
    pOutBuf = new MUINT16[(MUINT64)(RAW_size_w * RAW_size_h)];

    if (read_buf == NULL) {
        LOG_ERR("read_buf allocate buffer fail\n");
        return MTRUE;
    }
    if (pOutBuf == NULL) {
        LOG_ERR("pOutBuf allocate buffer fail\n");
        return MTRUE;
    }

    // coverity:
    // Using uninitialized value "*pOutBuf" when calling "get_roi_means"
    void* pret = reinterpret_cast<void*>(
            memset(pOutBuf, 0,
                (sizeof(MUINT16) * ((MUINT64)(RAW_size_w * RAW_size_h)))));
    if (pret == NULL) {
        LOG_ERR("init pOutBuf fail\n");
    }

    // img_id_counter is used for target which id is the firt frame to cal mean
    MUINT32 img_id_counter = START_DUMP_FRAME + 1;
    for (MUINT16 i = 0; i < file_count; i++) {
        FILE *fp = NULL;
        if ((file_name_list[i]->d_name[0] >= '0') &&
            file_name_list[i]->d_name[0] <= '9') {
            if (sscanf(file_name_list[i]->d_name, "%d_%dx%d_%d__%d__%d_%2s",
                &img_id, &parse_w, &parse_h, &parse_stride, &parse_exp,
                &parse_gain, &parse_exp_type) < 7) {
                LOG_ERR("file: %s sscanf parse fail\n",
                    file_name_list[i]->d_name);
            }

            if ((img_id_counter == img_id) &&
                (parse_w == RAW_size_w) &&
                (parse_h == RAW_size_h) &&
                (strcmp(parse_exp_type, type) == 0)) {
                char full_filename[256] = "\0";
                size_t raw_size, read_size;

                img_id_counter++;
#if DRL_DEBUG_EN
                LOG_MSG("processing file: %s\n", file_name_list[i]->d_name);
#endif
                if (snprintf(full_filename,
                    sizeof(full_filename),
                    "%s/%s",
                    dirName,
                    file_name_list[i]->d_name) < 0) {
                        LOG_ERR("snprintf fail\n");
                    }

                fp = fopen(full_filename, "rb");
                if (fp != NULL) {
                    if (pack_en == PACK) {
                        raw_size = sizeof(MUINT8)*parse_stride * RAW_size_h;
                        read_size = fread(read_buf, 1, raw_size, fp);
                        convert_to_unpacked(
                            pOutBuf, read_buf, sensorCfg->bit_depth,
                            RAW_size_w, RAW_size_h, parse_stride);
                    } else {
                        raw_size = sizeof(MUINT16)*RAW_size_w * RAW_size_h;
                        read_size = fread(pOutBuf, 1, raw_size, fp);
                    }
                    if (read_size == 0) {
                        LOG_ERR("read_size == 0 (fread fail)\n");
                    }

                    MUINT16 roi_w = RAW_size_w / 10;
                    MUINT16 roi_h = RAW_size_h / 10;
                    MUINT16 roi_x_pos = (RAW_size_w - roi_w) / 2;
                    MUINT16 roi_y_pos = (RAW_size_h - roi_h) / 2;
                    if (get_roi_means(
                        pOutBuf, RAW_size_w, RAW_size_h, roi_x_pos, roi_y_pos,
                        roi_w, roi_h, bayer_order, mean_list)) {
                            if (fclose(fp) == NULL) {
                                LOG_ERR("fclose fail with fileName: %s\n",
                                    full_filename);
                            }
                            delete[] pOutBuf;
                            delete[] read_buf;
                            delete file_name_list;
                            return MTRUE;
                        }

                    if (test_case == OB) {
                        std_temp += mean_list.mean_table.back().mean_diff;
                        mean_list.mean_avg.R  +=
                            mean_list.mean_table.back().pixel.R;

                        mean_list.mean_avg.GR +=
                            mean_list.mean_table.back().pixel.GR;

                        mean_list.mean_avg.GB +=
                            mean_list.mean_table.back().pixel.GB;

                        mean_list.mean_avg.B  +=
                            mean_list.mean_table.back().pixel.B;
                    }
                } else {
                    LOG_MSG("no such raw data\n");
                }
                if (fp != NULL) {
                    if (fclose(fp) != NULL) {
                        LOG_ERR("fclose fail with fileName: %s\n",
                            full_filename);
                    }
                }
            }
        }
    }
    mean_list.max_frame = mean_list.mean_table.size();
    if (test_case == OB) {
        MDOUBLE avg = 0.0;
        MDOUBLE variance = 0.0;

        avg  = std_temp  / mean_list.max_frame;
        mean_list.mean_avg.R  /= mean_list.max_frame;
        mean_list.mean_avg.GR /= mean_list.max_frame;
        mean_list.mean_avg.GB /= mean_list.max_frame;
        mean_list.mean_avg.B  /= mean_list.max_frame;

        for (MUINT32 frame_num = 0; frame_num < mean_list.max_frame;
            frame_num++) {
            variance +=
            pow(abs(mean_list.mean_table.at(frame_num).mean_diff - avg),
                2);
        }

        mean_list.std = sqrt(variance / mean_list.max_frame);
    }

    LOG_MSG("====mean_list Table  Print ====\n");
    LOG_MSG("Num\t R\t\t GR\t\t GB\t\t B\n");
    for (MUINT32 frame_num = 0; frame_num < mean_list.mean_table.size();
        frame_num++) {
        LOG_MSG("%d\t %.2f\t\t%.2f\t\t%.2f\t\t%.2f\n",
        frame_num,
        mean_list.mean_table.at(frame_num).pixel.R,
        mean_list.mean_table.at(frame_num).pixel.GR,
        mean_list.mean_table.at(frame_num).pixel.GB,
        mean_list.mean_table.at(frame_num).pixel.B);
    }
    LOG_MSG("get_roi_means_done\n");

    delete[] pOutBuf;
    delete[] read_buf;
    delete file_name_list;
    return MFALSE;
}

MBOOL sal_sensor_dev_mapping(const MUINT32 senDev, sal_config& salCfg) {
    MBOOL ret = MFALSE;
    switch (senDev) {
    case DUAL_CAMERA_MAIN_SENSOR:
        salCfg.pipeId = PIPE1;
        salCfg.pipe_sensorid = MAIN_CAM;
        break;
    case DUAL_CAMERA_SUB_SENSOR:
        salCfg.pipeId = PIPE2;
        salCfg.pipe_sensorid = SUB_CAM;
        break;
    case DUAL_CAMERA_MAIN_2_SENSOR:
        salCfg.pipeId = PIPE3;
        salCfg.pipe_sensorid = MAIN2_CAM;
        break;
    case DUAL_CAMERA_MAIN_3_SENSOR:
        salCfg.pipeId = PIPE5;
        salCfg.pipe_sensorid = MAIN3_CAM;
        break;
    default:
        LOG_ERR("senDev(%d) is invalid\n", senDev);
        ret |= MTRUE;
        break;
    }
    return ret;
}

static MBOOL get_roi_means(MUINT16 *buffer, MUINT16 RAW_size_w,
    MUINT16 RAW_size_h, MUINT16 roi_x_pos, MUINT16 roi_y_pos,
    MUINT16 roi_w, MUINT16 roi_h, MUINT16 const BayerOrder,
    mean_list_struct& mean_list) {
    MUINT32 ret = MFALSE;
    MUINT64 x = 0, y = 0;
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

    if (buffer == NULL) {
        LOG_ERR("buffer is NULL\n");
        return MTRUE;
    }

    if (roi_x_pos % 2 != 0)
        roi_x_pos++;
    if (roi_y_pos % 2 != 0)
        roi_y_pos++;

    if (roi_w % 2 != 0)
        roi_w++;
    if (roi_h % 2 != 0)
        roi_h++;

    for (x = roi_x_pos; x < roi_x_pos + roi_w; x++) {
        for (y = roi_y_pos; y < roi_y_pos + roi_h; y++) {
            if (x % 2 == 0 && y % 2 == 0) {
                SUM_Channel_1 += buffer[x + (y * RAW_size_w)];
                counter_1++;
            } else if (x % 2 == 0 && y % 2 == 1) {
                SUM_Channel_2 += buffer[x + (y * RAW_size_w)];
                counter_2++;
            } else if (x % 2 == 1 && y % 2 == 0) {
                SUM_Channel_3 += buffer[x + (y * RAW_size_w)];
                counter_3++;
            } else if (x % 2 == 1 && y % 2 == 1) {
                SUM_Channel_4 += buffer[x + (y * RAW_size_w)];
                counter_4++;
            }
        }
    }

    if ((counter_4 == 0) || (counter_3 == 0) ||
        (counter_2 == 0) || (counter_1 == 0)) {
        LOG_ERR(
            "zero divide, count_1 %lu count_2 %lu count_3 %lu count_4 %lu",
            counter_1,
            counter_2,
            counter_3,
            counter_4);
        return MTRUE;
    }

    switch (BayerOrder) {
        case NSCam::SENSOR_FORMAT_ORDER_RAW_B: {
            frame_mean.pixel.R  = ((MDOUBLE)SUM_Channel_4 / counter_4);
            frame_mean.pixel.GR = ((MDOUBLE)SUM_Channel_3 / counter_3);
            frame_mean.pixel.GB = ((MDOUBLE)SUM_Channel_2 / counter_2);
            frame_mean.pixel.B  = ((MDOUBLE)SUM_Channel_1 / counter_1);
            break;
        }
        case NSCam::SENSOR_FORMAT_ORDER_RAW_Gb: {
            frame_mean.pixel.R  = ((MDOUBLE)SUM_Channel_4 / counter_4);
            frame_mean.pixel.GR = ((MDOUBLE)SUM_Channel_3 / counter_3);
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
            LOG_ERR("Cannot find the BayerOrder %d", BayerOrder);
            return MTRUE;
            break;
    }

    // Get Max mean
    max_val = std::max(frame_mean.pixel.R,
                std::max(frame_mean.pixel.GR,
                    std::max(frame_mean.pixel.GB,
                        frame_mean.pixel.B)));

    min_val = std::min(frame_mean.pixel.R,
                std::min(frame_mean.pixel.GR,
                    std::min(frame_mean.pixel.GB,
                        frame_mean.pixel.B)));

    frame_mean.mean_diff = max_val - min_val;
    mean_list.mean_table.push_back(frame_mean);

#if DRL_DEBUG_EN
    LOG_MSG("mean_avg_B  %.2f\n", mean_list.mean_table.back().pixel.R);
    LOG_MSG("mean_avg_GB %.2f\n", mean_list.mean_table.back().pixel.GR);
    LOG_MSG("mean_avg_GR %.2f\n", mean_list.mean_table.back().pixel.GB);
    LOG_MSG("mean_avg_R  %.2f\n", mean_list.mean_table.back().pixel.B);
    LOG_MSG("Max = %.2f, Min = %.2f Diff = %.2f\n",
        max_val, min_val, mean_list.mean_table.back().mean_diff);
#endif
    return ret;
}

static MBOOL check_piexl_increase(mean_list_struct const *mean_list) {
    MUINT32 ret = MFALSE, max_value = 0;
    MUINT32 total_frame = mean_list->mean_table.size();
    pixel current_mean;
    pixel prev_mean;

    LOG_MSG("  start\n");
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

        if (i >= 1) {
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

static MBOOL check_drl_linearity(mean_list_struct *mean_list,
                    MUINT32 const exp_tpye, MUINT32 const drl_test_case) {
    drl_sensorCfg *sensorCfg = drl_sensorCfg::getInstance();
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

    if (mean_list->mean_table.size() < MIN_COMPARE_FRAME_SIZE) {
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

    for (MUINT32 i = 0; i < mean_list->mean_table.size(); i++) {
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
                switch (exp_tpye) {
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
                    exp_line /= fne_integ_base;

                x.push_back(exp_line);
                break;
            }
            case IQ_GAIN_TABLE_BY_SCENARIO:
            case TEST_005: {
                switch (exp_tpye) {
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
    MBOOL ret = FALSE;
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

static MBOOL dump_CSV(FILE *file, MUINT32 scenario,
    MUINT32 drl_Test_Item, mean_list_struct& mean_list,
    MUINT32 max_exp_mum, const char* portName, MUINT32 test_type) {
    char tiltePreFix[256] = "\0";
    char tilteName[256] = "\0";
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    MINT32 cfg_offset = 0;


    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MTRUE;
    }

    if (file == NULL) {
        LOG_ERR("file is NULL\n");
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
        "%s_EXP_%d_%s", tiltePreFix, max_exp_mum, portName) < 0) {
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

        if (strcmp(portName, "NE") == 0) {
            gain =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).a_gain_NE):0;

            exp =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).exp_NE):0;

            exp_line =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).exp_line_NE):0;

        } else if (strcmp(portName, "ME") == 0) {
            gain =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).a_gain_ME):0;

            exp =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).exp_ME):0;

            exp_line =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).exp_line_ME):0;

        } else if (strcmp(portName, "SE") == 0) {
            gain =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).a_gain_SE):0;

            exp =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).exp_SE):0;

            exp_line =
            (sensorCfg->setting_list.size() >= (frame_num + cfg_offset))?
            (sensorCfg->setting_list.at(frame_num + cfg_offset).exp_line_SE):0;

        } else {
            LOG_ERR("Invaild portName (%s)\n", portName);
        }

        if (sensorCfg->fine_integ_line)
            exp_line /= fne_integ_base;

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
    return MFALSE;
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

MBOOL se_linear_separator(mean_list_struct const & mean_list,
    drl_test_cfg &test_stamp, MUINT32 test_type, MUINT32& acc_point,
    MUINT32 exp_num, MBOOL const region_num) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    static MUINT32 exp_line_end_range;
    static MUINT32 acc_test_point;
    MUINT32 max_exp_line = 0;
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
    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MFALSE;
    }

    max_exp_line = sensorCfg->max_exp_line_NE;
    min_exp_line = sensorCfg->min_exp_line;
    min_exp_step = sensorCfg->min_exp_step;
    min_gain = sensorCfg->min_gain;
    max_gain = sensorCfg->max_gain;
    line_timeNs = sensorCfg->line_timeNs;
    cur_fix_value = (MUINT32)sensorCfg->setting_list.front().a_gain_NE;

    if (region_num) {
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
    } else {
        min_mean = std::min(mean_list.mean_table.at(0).pixel.R,
                    std::min(mean_list.mean_table.at(0).pixel.GR,
                        std::min(mean_list.mean_table.at(0).pixel.GB,
                            mean_list.mean_table.at(0).pixel.B)));

        max_mean = std::max(mean_list.mean_table.at(0).pixel.R,
                        std::max(mean_list.mean_table.at(0).pixel.GR,
                            std::max(mean_list.mean_table.at(0).pixel.GB,
                                mean_list.mean_table.at(0).pixel.B)));
        cur_exp_line = sensorCfg->setting_list.at(0).exp_line_NE;

        exp_line_end_range = max_exp_line;
        acc_test_point = 0;

        if (exp_line_end_range > max_exp_line) {
            LOG_ERR(
            "The test end point range is larger than the sensor ability\n");
            return MFALSE;
        }
    }
    min_mean -= DEFAULT_OB_PEDESTAL;
    max_mean -= DEFAULT_OB_PEDESTAL;

    fix_value_ratio = (MDOUBLE)MIN_LINEARITY_REGION / min_mean;

    // round up to the multiple of min_exp
    new_fix_value =
        (MUINT32)ceil(
            (MDOUBLE)(fix_value_ratio * cur_fix_value) / min_gain)* min_gain;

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
        "exp_max_line %d, line_timeNs %d\n",
        exp_line_end_range,
        line_timeNs);
#endif

    while (end_exp_line <= start_exp_line) {
        // check new min_mean can target the MIN_LINEARITY_REGION reange

        // start check the vaild region from min line
        start_exp_line = min_exp_line;
        while (1) {
            if (start_exp_line > exp_line_end_range) {
                LOG_ERR(
                    "Can not find any start point with the fix_value (%d)\n"
                    , new_fix_value);
                return MFALSE;
            }
            pred_start_mean =
                min_mean *
                scale_factor *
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
            pred_end_mean =
                max_mean *
                scale_factor *
                (MDOUBLE)end_exp_line / cur_exp_line;

            if (pred_end_mean > MAX_LINEARITY_REGION) {
                end_exp_line -= min_exp_step;
                pred_end_mean = max_mean * scale_factor *
                    (MDOUBLE)end_exp_line / cur_exp_line;
                break;
            }
            end_exp_line += min_exp_step;
            if (end_exp_line > exp_line_end_range) {
                end_exp_line = exp_line_end_range;
                break;
            }
        }
    }

    if (new_fix_value > min_gain * 2)
        new_fix_value = min_gain * 2;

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

    if (acc_test_point > 30) {
        end_exp_line = min_exp_step * 30 + start_exp_line;
        acc_test_point = 30;
    }

    acc_point = acc_test_point;
    LOG_MSG("acc_test_point = %d\n", acc_test_point);
    switch (test_type) {
        case DRL_TEST_ITEM_LONG_EXP:
        case DRL_TEST_ITEM_EXP_LINEARITY: {
            MUINT32 start_exp_us =
                (MUINT32)ceil((MDOUBLE)(line_timeNs * start_exp_line) / 1000);

            MUINT32 end_exp_us =
                (MUINT32)ceil((MDOUBLE)(line_timeNs * end_exp_line) / 1000);

            MUINT32 step_size_us =
                (MUINT32)ceil((MDOUBLE)(line_timeNs * min_exp_step) / 1000);

            test_stamp.start_val = start_exp_us;
            test_stamp.end_val = end_exp_us;
            test_stamp.step_size = step_size_us;
            break;
        }
        case DRL_TEST_ITEM_EXP_LINEARITY_BY_LINE: {
            if (exp_num > 1) {
                MUINT32 start_exp_us =
                    (MUINT32)ceil(
                        (MDOUBLE)(line_timeNs * start_exp_line) / 1000);

                MUINT32 end_exp_us =
                    (MUINT32)ceil(
                        (MDOUBLE)(line_timeNs * end_exp_line) / 1000);

                MUINT32 step_size_us =
                    (MUINT32)ceil(
                        (MDOUBLE)(line_timeNs * min_exp_step) / 1000);

                test_stamp.start_val = start_exp_us;
                test_stamp.end_val = end_exp_us;
                test_stamp.step_size = step_size_us;
            } else {
                test_stamp.start_val = start_exp_line;
                test_stamp.end_val = end_exp_line;
                test_stamp.step_size = min_exp_step;
            }
            break;
        }
        default: {
            LOG_ERR("test type (%d) is invalid\n", test_type);
            return MFALSE;
        }
    }

    test_stamp.drl_fix_value = new_fix_value;
    test_stamp.totoal_test_point = end_exp_line / start_exp_line;

    LOG_MSG(
        "[Config] start_val %d, end_val %d, step_size %d, drl_fix_value %d\n"
        , test_stamp.start_val
        , test_stamp.end_val
        , test_stamp.step_size
        , test_stamp.drl_fix_value);

    if (start_exp_line >= exp_line_end_range)
        return MFALSE;
    return MTRUE;
}

MBOOL find_min_valid_linearity_point(mean_list_struct const& mean_list) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    MDOUBLE min_mean = 0.0;
    MDOUBLE max_mean = 0.0;
    MUINT32 min_exp_line = 0;
    MUINT32 min_exp_step = 0;
    MUINT32 line_timeNs = 0;
    MUINT32 fix_exp_line = 0;
    MUINT32 fix_exp_us = 0;
    MBOOL if_forget = MFALSE;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MTRUE;
    }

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

MBOOL ne_linear_separator(mean_list_struct const & mean_list,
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

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MTRUE;
    }

    if (sensorCfg->setting_list.size() == 0) {
        LOG_ERR("setting_list.size() is NULL (line:%d)\n", __LINE__);
        return MTRUE;
    }

    max_exp_line = sensorCfg->max_exp_line_NE;
    min_exp_line = sensorCfg->min_exp_line;
    min_exp_step = sensorCfg->min_exp_step;
    min_gain = sensorCfg->min_gain;
    max_gain = sensorCfg->max_gain;
    line_timeNs = sensorCfg->line_timeNs;
    cur_fix_value = (MUINT32)sensorCfg->setting_list.front().a_gain_NE;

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
        cur_exp_line /= fne_integ_base;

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
            return MTRUE;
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
            .drl_exp_num = 0,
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

MBOOL gain_linear_separator(mean_list_struct const & mean_list,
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

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MTRUE;
    }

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
        cur_fix_value /= fne_integ_base;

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
            .drl_exp_num = 0,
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
#ifdef ALL_LOG_EN
        pred_start_mean *= ((MDOUBLE)new_fix_value / cur_fix_value);
#endif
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

MBOOL gain_table_linear_separator(mean_list_struct const & mean_list,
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

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        return MTRUE;
    }

    max_exp_line = sensorCfg->max_exp_line_NE;
    min_exp_line = sensorCfg->min_exp_line;
    min_exp_step = sensorCfg->min_exp_step;
    min_gain = sensorCfg->min_gain;
    max_gain = sensorCfg->max_gain;
    gain_step = sensorCfg->min_gain_step;
    line_timeNs = sensorCfg->line_timeNs;
    cur_fix_value = (MUINT32)sensorCfg->setting_list.front().exp_line_NE;

    if (sensorCfg->fine_integ_line)
        cur_fix_value /= fne_integ_base;

    if (cur_fix_value < min_exp_line)
        cur_fix_value = min_exp_line;

    while (curr_frame < mean_list.mean_table.size()) {
        drl_test_cfg config = {
            .start_val = 0,
            .end_val = 0,
            .step_size = 0,
            .drl_fix_value = 0,
            .drl_exp_num = 0,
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
        config.start_val = curr_frame;
        config.end_val = end_frame;
        config.step_size = 1;

        LOG_MSG(
            "drl_fix_value = %d, start_val = %d, "
            , config.drl_fix_value
            , config.start_val);

        LOG_MSG(
            "end_val = %d, step_size = %d\n"
            , config.end_val
            , config.step_size);

        test_stamp.push_back(config);
        if (end_frame == curr_frame)
            curr_frame++;
        else
            curr_frame = end_frame;
    }
    return MFALSE;
}

static MBOOL cal_binning_ratio_base(mean_list_struct* mean_list) {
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
    bining_based->exp_us = sensorCfg->setting_list[0].exp_NE;

    LOG_MSG("prev_avg.R  mean: (%f)\n", bining_based->prev_avg_brightness.R);
    LOG_MSG("prev_avg.GR mean: (%f)\n", bining_based->prev_avg_brightness.GR);
    LOG_MSG("prev_avg.GB mean: (%f)\n", bining_based->prev_avg_brightness.GB);
    LOG_MSG("prev_avg.B  mean: (%f)\n", bining_based->prev_avg_brightness.B);
    LOG_MSG("using shutter (%f us)  gain (%f)\n",
        sensorCfg->setting_list[0].exp_NE,
        sensorCfg->setting_list[0].a_gain_NE);
    return FALSE;
}

static MBOOL check_bining_ratio(mean_list_struct* mean_list) {
    bining_based_mean* bining_based = bining_based_mean::getInstance();
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    MDOUBLE exp_ratio = 0.0;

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

    exp_ratio = sensorCfg->setting_list[0].exp_NE /
            bining_based->exp_us;

    for (MUINT32 i = 0; i < mean_list->mean_table.size(); i++) {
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

        LOG_MSG(
            "ratio_.R  (%f) prev_avg (%f), expect ratio(%f) total ratio (%f)\n",
            ratio_R,
            bining_based->prev_avg_brightness.R,
            sensorCfg->bin_sum_ratio / bining_based->bining_sum_type,
            exp_ratio * ratio_R);
        LOG_MSG(
            "ratio_.GR (%f) prev_avg (%f), expect ratio(%f) total ratio (%f)\n",
            ratio_GR,
            bining_based->prev_avg_brightness.GR,
            sensorCfg->bin_sum_ratio / bining_based->bining_sum_type,
            exp_ratio * ratio_GR);
        LOG_MSG(
            "ratio_.GB (%f) prev_avg (%f), expect ratio(%f) total ratio (%f)\n",
            ratio_GB,
            bining_based->prev_avg_brightness.GB,
            sensorCfg->bin_sum_ratio / bining_based->bining_sum_type,
            exp_ratio * ratio_GB);
        LOG_MSG(
            "ratio_.B  (%f) prev_avg (%f), expect ratio(%f) total ratio (%f)\n",
            ratio_B,
            bining_based->prev_avg_brightness.B,
            sensorCfg->bin_sum_ratio / bining_based->bining_sum_type,
            exp_ratio * ratio_B);
    }
    return FALSE;
}


static MBOOL check_IQ_linearity(mean_list_struct* mean_list) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    MINT32 cfg_offset = 0;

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
    MUINT32 base_exp_line = sensorCfg->setting_list.at(cfg_offset).exp_line_NE;
    const MDOUBLE base_gain = sensorCfg->setting_list.at(cfg_offset).a_gain_NE;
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
        MUINT32 exp_line =
            sensorCfg->setting_list.at(i + cfg_offset).exp_line_NE;

        MDOUBLE gain =
            sensorCfg->setting_list.at(i + cfg_offset).a_gain_NE;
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
                LOG_ERR("frame: i %d, R_err:%f GR_err:%f GB_err:%f B_err:%f\n",
                    i,
                    (mean_list->mean_table.at(i).linearity_diff.R  /
                        mean_list->mean_table.at(i).predict.R),
                    (mean_list->mean_table.at(i).linearity_diff.GR /
                        mean_list->mean_table.at(i).predict.GR),
                    (mean_list->mean_table.at(i).linearity_diff.GB /
                        mean_list->mean_table.at(i).predict.GB),
                    (mean_list->mean_table.at(i).linearity_diff.B  /
                        mean_list->mean_table.at(i).predict.B));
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
    MUINT16 ret = MFALSE;

    if (sensorCfg == NULL) {
        LOG_ERR("sensorCfg is NULL\n");
        ret |= MTRUE;
        return ret;
    }

    if (sensorCfg->setting_list.size() == NULL) {
        LOG_ERR("Can not target last exposure test point\n");
        ret |= MTRUE;
        return ret;
    }

    max_exp_recorder = file_create(dirName, fileName, "w");
    if (max_exp_recorder == NULL) {
        LOG_ERR("file is NULL\n");
        ret |= MTRUE;
        return ret;
    }

    if (fprintf(max_exp_recorder, "scenario = %d max_shutter = %d us %d line\n",
        scenario,
        (MUINT32)sensorCfg->setting_list.back().exp_NE,
        (MUINT32)sensorCfg->setting_list.back().exp_line_NE) < 0) ret |= MTRUE;
    if (file_close(fileName, max_exp_recorder) != 0) ret |= MTRUE;
    return ret;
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
        LOG_ERR("max_exp_recorder file is NULL\n");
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

        if (fprintf(cam_info, "\n[SenTest_Info]\n") < 0) {
            LOG_ERR("fprintf fail\n");
            ret |= MTRUE;
        }

        if (fprintf(cam_info, "Version\t= 2.0\n") < 0) {
            LOG_ERR("fprintf fail\n");
            ret |= MTRUE;
        }

        if (fprintf(cam_info, "Partname\t= %s\n",
            pHalSensorList->queryDriverName(sensorIndex)) < 0) {
            LOG_ERR("fprintf fail\n");
            ret |= MTRUE;
        }


        if ((fprintf(cam_info, "SensorDevIdx\t= %d\n",
            pHalSensorList->querySensorDevIdx(sensorIndex))) < 0) {
            LOG_ERR("fprintf fail\n");
            ret |= MTRUE;
        }


        pHalSensor = pHalSensorList->createSensor(szCallerName, sensorIndex);

        if (pHalSensor == NULL) {
            LOG_ERR("pHalSensor is NULL\n");
            ret |= file_close("CameraModeInfo.txt", cam_info);
            return MTRUE;
        }

        pHalSensor->powerOn(szCallerName, 1,
            reinterpret_cast<MUINT *>(&sensorIndex));

        ret |= (sleep(1)) ? MTRUE : MFALSE;

        if (pHalSensor->sendCommand(sensorIndexDual,
            NSCam::SENSOR_CMD_GET_TEMPERATURE_VALUE,
            (MUINTPTR)&temperature, 0, 0)) {
            LOG_ERR("GET_TEMPERATURE_VALUE fail\n");
            ret |= MTRUE;
        }

        if (fprintf(cam_info, "temperature\t= %d degree\n\n", temperature) < 0)
          LOG_ERR("fprintf temperature fail\n");

        for (MUINT32 scenario = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
            scenario < SENSOR_SCENARIO_ID_MAX; scenario ++) {
            drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();

            if (query_sensor_info(sensorIndexDual, scenario)) {
                LOG_ERR("query_sensor_info failed at sensor_dev = %d!\n"
                    , sensorIndexDual);
            }

            if (sensorCfg == NULL) {
                LOG_ERR("sensorCfg is NULL\n");
                return MTRUE;
            }

            // skip as this scenario is not porting ready ->  so skip this info
            if ((sensorCfg->img_w == 0) || (sensorCfg->img_h == 0)
                || (sensorCfg->fps == 0))
                continue;

            if (dump_sensor_info(cam_info)) {
                LOG_ERR("dump_sensor_info fail at sensor_dev %d scenario %d\n"
                    , sensorIndexDual, scenario);
                ret |= MTRUE;
            }
        }
        pHalSensor->powerOff(szCallerName, 1,
            reinterpret_cast<MUINT *>(&sensorIndex));
    }
    if (file_close("CameraModeInfo.txt", cam_info)) {
        ret |= MTRUE;
        LOG_ERR("file_close fail\n");
    }
    return ret;
}

MBOOL dump_sensor_info(FILE *cam_info) {
    drl_sensorCfg* sensorCfg = drl_sensorCfg::getInstance();
    MBOOL ret = MFALSE;
    MUINT32 num_output = 1;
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
    char mode_name[50] = "\0";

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

    file_w("[%s]\n", mode_name);
    file_w("CameraMode = %d\n", scenario);
    file_w("Type_Num_Exposure    \t= %d ;exposure value control number\n",
            sensorCfg->exposure_num);
    file_w("Type_Num_Output      \t= %d ;output data number\n",
            sensorCfg->exposure_num);
    file_w("HDR_support          \t= %d ;\n", sensorCfg->hdr_support);
    file_w("Max_Exposure_Line_NE \t= %d ;line\n", sensorCfg->max_exp_line_NE);

    if (sensorCfg->exposure_num > NORMAL_EXP) {
        if (sensorCfg->exposure_num == STAG_3_EXP) {
            file_w("Max_Exposure_Line_ME \t= %d ;line\n",
                sensorCfg->max_exp_line_ME);
        }
        file_w("Max_Exposure_Line_SE \t= %d ;line\n",
                sensorCfg->max_exp_line_SE);
    }
    file_w("Min_Exposure_Line    \t= %d ;line\n", sensorCfg->min_exp_line);
    file_w("Exposure_Step_Size   \t= %d ;line\n", sensorCfg->min_exp_step);
    file_w("Fine_integ_line      \t= %f ;line\n",
        (MDOUBLE)sensorCfg->fine_integ_line / 1000.0);
    file_w("Exposure_Line_Time   \t= %.6f ;us\n", line_timeUs);
    file_w("Exposure MarginInUs  \t= %d ;us\n", marginInUs);
    file_w("Binning Ratio        \t= %f ;\n", sensorCfg->bin_sum_ratio);
    file_w("Img_w                \t= %d ;pixel\n", sensorCfg->img_w);
    file_w("Img_h                \t= %d ;pixel\n", sensorCfg->img_h);
    file_w("Frame_Rate           \t= %.6f ;fps\n",
        (MDOUBLE)sensorCfg->fps / 10);

    file_w("Analog_Gain_Max      \t= %.6f ;times\n",
        (MDOUBLE)sensorCfg->max_gain / BASE_GAIN);

    file_w("Analog_Gain_Min      \t= %.6f ;times\n",
        (MDOUBLE)sensorCfg->min_gain / BASE_GAIN);

    file_w("Ana_Gain_table_size  \t= %d ;\n", gain_table_size / 4);
    file_w("Digital_Gain_Max     \t= %.1f ;times\n",
        (MDOUBLE)dgain_max / BASE_GAIN);
    file_w("Digital_Gain_Min     \t= %.1f ;times\n",
        (MDOUBLE)dgain_min / BASE_GAIN);
    file_w("Sensor_Bit_Depth     \t= %d ;bits\n", sensorCfg->bit_depth);
    file_w("OB_Pedestal          \t= %d ;\n", ob_pedestal);
    file_w("rolling_shutter      \t= %d ;\n\n", rolling_shutter);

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
        input_exp_us /= fne_integ_base;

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
    delete gain_table;
    return MFALSE;
}

MBOOL sentest_v2_extention(int argc, char** argv) {
    MUINT32 ret = MFALSE;
    MUINT32 sensorDev = 0;
    MUINT32 scenario = 0;
    MUINT32 drl_test_case = 0;
    MUINT32 drl_fix_value = 0;
    MUINT32 drl_exp_num = 1;
    MUINT32 del_start_val = 0;
    MUINT32 del_end_val = 0;
    MUINT32 del_step_size = 0;
    char fileName[256] = "\0";

    if (argc > DEVICES_ID)
        sensorDev = atoi(argv[DEVICES_ID]);
    if (argc > SCENARIO)
        scenario = atoi(argv[SCENARIO]);
    if (argc > DRL_TEST_ID)
        drl_test_case = atoi(argv[DRL_TEST_ID]);
    if (argc > DRL_FIX_VAL)
        drl_fix_value = atoi(argv[DRL_FIX_VAL]);
    if (argc > DRL_FIX_VAL) {
        if (snprintf(fileName, sizeof(fileName),
            "%s", argv[CONFIG_FILE_NAME]) < 0) {
            LOG_ERR("snprintf compose fileName failed\n");
            return 0;
        }
    }

    if (argc > DRL_STAG_EN)
        drl_exp_num = atoi(argv[DRL_STAG_EN]);
    if (argc > START_VAL)
        del_start_val = atoi(argv[START_VAL]);
    if (argc > STEP_SIZE)
        del_step_size = atoi(argv[STEP_SIZE]);
    if (argc > END_VAL)
        del_end_val = atoi(argv[END_VAL]);

    switch (drl_test_case) {
        case GET_CAMERA_MODE_INFO: {
            ret |= dump_camera_scen_info();
            break;
        }

        case MANUAL_GAIN_LINEARITY: {
            std::vector<drl_test_cfg> test_stamp;
            mean_list_struct mean_list;
            struct drl_test test_instance = {
                .init = gain_linearity_init,
                .enq_ops = NULL,
                .deq_ops = linearity_deq,
                .eval = gain_linearity_eval,
                .test_cfg {
                .start_val = del_start_val,
                .end_val   = del_end_val,
                .step_size = del_step_size,
                .drl_fix_value = drl_fix_value,
                .drl_exp_num = drl_exp_num,
                .drl_test_case = drl_test_case,
                .first_round = MTRUE,
                }
            };
            initial_dump_folder();
            if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
              test_instance, mean_list)) {
              LOG_WRN("scenario %d pre_test_dump is Fail\n", scenario);
              ret |= MTRUE;
            }

            if (gain_linear_separator(mean_list, test_stamp,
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
                test_instance.test_cfg.first_round = MFALSE;

                initial_dump_folder();
                if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
                    test_instance, mean_list)) {
                    LOG_ERR("scenario %d test_dump is Fail\n", scenario);
                    ret |= MTRUE;
                }
            }
          break;
        }

        case MANUAL_EXP_LINEARITY: {
          std::vector<drl_test_cfg> test_stamp;
          mean_list_struct mean_list;
          struct drl_test test_instance = {
            .init = exp_linearity_init,
            .enq_ops = NULL,
            .deq_ops = linearity_deq,
            .eval = exp_linearity_eval,
            .test_cfg {
              .start_val = del_start_val,
              .end_val   = del_end_val,
              .step_size = del_step_size,
              .drl_fix_value = drl_fix_value,
              .drl_exp_num = drl_exp_num,
              .drl_test_case = drl_test_case,
              .first_round = MTRUE,
            }
          };

          initial_dump_folder();
          if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
            test_instance, mean_list)) {
            LOG_WRN("scenario %d pre_test_dump is Fail\n", scenario);
            ret |= MTRUE;
          }

          if (ne_linear_separator(mean_list,
              test_stamp, DRL_TEST_ITEM_EXP_LINEARITY) == MTRUE) {
                LOG_ERR("ne_linear_separator\n");
                ret |= MTRUE;
          }

          for (MUINT32 i = 0; i < test_stamp.size(); i++) {
            drl_test_cfg config = test_stamp.at(i);
            test_instance.test_cfg.start_val = config.start_val;
            test_instance.test_cfg.end_val = config.end_val;
            test_instance.test_cfg.step_size = config.step_size;
            test_instance.test_cfg.drl_fix_value = config.drl_fix_value;
            test_instance.test_cfg.first_round = MFALSE;

            initial_dump_folder();
            if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
              test_instance, mean_list)) {
              LOG_ERR("scenario %d test_dump is Fail\n", scenario);
              ret |= MTRUE;
            }
          }
          break;
        }

        case IQ_SE_LINEARITY_REGION_TEST: {
          MUINT32 acc_point = 0;
          std::vector<drl_test_cfg> test_stamp;
          mean_list_struct mean_list;
          struct drl_test test_instance = {
            .init = exp_linearity_init,
            .enq_ops = NULL,
            .deq_ops = linearity_deq,
            .eval = exp_linearity_eval,
            .test_cfg {
              .start_val = del_start_val,
              .end_val   = del_end_val,
              .step_size = del_step_size,
              .drl_fix_value = 0,
              .drl_exp_num = drl_exp_num,
              .drl_test_case = IQ_SE_LINEARITY_REGION_TEST,
              .first_round = MTRUE,
            }
          };

          initial_dump_folder();
          if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
            test_instance, mean_list)) {
            LOG_WRN("scenario %d pre_test_dump is Fail\n", scenario);
          }

          drl_test_cfg config;
          if (se_linear_separator(mean_list, config,
            DRL_TEST_ITEM_EXP_LINEARITY, acc_point)) {
              test_stamp.push_back(config);
          }

          for (MUINT32 i = 0; i < test_stamp.size(); i++) {
            drl_test_cfg _config = test_stamp.at(i);
            test_instance.test_cfg.start_val = _config.start_val;
            test_instance.test_cfg.end_val = _config.end_val;
            test_instance.test_cfg.step_size = _config.step_size;
            test_instance.test_cfg.drl_fix_value = _config.drl_fix_value;
            test_instance.test_cfg.first_round = MFALSE;

            if (acc_point < 20 || i == 0) {
              initial_dump_folder();
              if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
                test_instance, mean_list)) {
                LOG_ERR("scenario %d test_dump is Fail\n", scenario);
                ret |= MTRUE;
              }

              drl_test_cfg next_config;
              if (se_linear_separator(mean_list, next_config,
                  DRL_TEST_ITEM_EXP_LINEARITY, acc_point, 1, 1)) {
                test_stamp.push_back(next_config);
              }
            }
          }
          break;
        }

        case IQ_GAIN_TABLE_BY_SCENARIO: {
          MUINT32 acc_point = 0;
          std::vector<drl_test_cfg> test_stamp;
          mean_list_struct mean_list;
          struct drl_test test_instance = {
            .init = gain_table_linearity_init,
            .enq_ops = NULL,
            .deq_ops = linearity_deq,
            .eval = gain_linearity_eval,
            .test_cfg {
              .start_val = del_start_val,
              .end_val   = del_end_val,
              .step_size = del_step_size,
              .drl_fix_value = 0,
              .drl_exp_num = drl_exp_num,
              .drl_test_case = IQ_GAIN_TABLE_BY_SCENARIO,
              .first_round = MTRUE,
            }
          };
          initial_dump_folder();
          if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
            test_instance, mean_list)) {
            LOG_WRN("scenario %d pre_test_dump is Fail\n", scenario);
            ret |= MTRUE;
          }

          if (gain_table_linear_separator(mean_list, test_stamp) == MTRUE) {
            LOG_ERR("gain_table_linear_separator is Fail\n");
            ret |= MTRUE;
          }

          for (MUINT32 i = 0; i < test_stamp.size(); i++) {
            drl_test_cfg config = test_stamp.at(i);
            test_instance.test_cfg.start_val = config.start_val;
            test_instance.test_cfg.end_val = config.end_val;
            test_instance.test_cfg.step_size = config.step_size;
            test_instance.test_cfg.drl_fix_value = config.drl_fix_value;
            test_instance.test_cfg.first_round = MFALSE;

            initial_dump_folder();
            if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
              test_instance, mean_list)) {
              LOG_ERR("scenario %d test_dump is Fail\n", scenario);
              ret |= MTRUE;
            }
          }
          break;
        }

        case IQ_BINNING_RATIO: {
          mean_list_struct mean_list;
          MUINT64 valid_exp_line = 0;
          MUINT32 valid_gain = 0;
          MUINT32 based_scen = 0;

          struct drl_test test_instance = {
            .init = exp_linearity_init,
            .enq_ops = NULL,
            .deq_ops = linearity_deq,
            .eval = exp_linearity_eval,
            .test_cfg {
              .start_val = del_start_val,
              .end_val   = del_end_val,
              .step_size = del_step_size,
              .drl_fix_value = drl_fix_value,
              .drl_exp_num = drl_exp_num,
              .drl_test_case = TEST_006,
              .first_round = MTRUE,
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
            test_instance, mean_list)) {
            LOG_WRN("scenario %d pre_test_dump is Fail\n", based_scen);
          }

          if (find_min_valid_linearity_point(mean_list)) {
            LOG_ERR("can not target an valid test point\n");
            ret |= MTRUE;
            break;
          }
          based_scen = 0;
          { // run the scenario with based bining type first
            test_instance.init = bining_ratio_init;
            test_instance.eval = IQ_bining_type_based_eval;
            test_instance.test_cfg.drl_test_case = IQ_BINNING_RATIO;
            test_instance.test_cfg.first_round = MFALSE;

            initial_dump_folder();
            if (run_drl((MUINT32)sensorDev, (MUINT32)based_scen,
              test_instance, mean_list)) {
              LOG_ERR("scenario %d pre_test_dump is Fail\n", based_scen);
              ret |= MTRUE;
            }
          }

          for (MUINT32 scen = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
                  scen <= SENSOR_SCENARIO_ID_CUSTOM8; scen++) {
            if (scen == based_scen)
              continue;

            test_instance.init = bining_ratio_init;
            test_instance.eval = IQ_bining_type_eval;
            test_instance.test_cfg.drl_test_case = IQ_BINNING_RATIO;
            initial_dump_folder();
            if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
              test_instance, mean_list)) {
              LOG_ERR("scenario %d test_dump is Fail\n", scen);
              ret |= MTRUE;
            }
          }
          break;
        }

        case MANUAL_SETTING: {
          initial_dump_folder();

          manual_setting_dump(fileName,
                              sensorDev,
                              scenario);
          break;
        }

        default: {
#if DRL_DEBUG_EN
            sentest_v2_debug(argc, argv);
#else
            LOG_MSG("Test_%u ID not support\n", drl_test_case);
            ret = MFALSE;
#endif
            break;
        }
    }
    return ret;
}

MBOOL sentest_v2_debug(int argc, char** argv) {
    MUINT32 sensorDev = 0;
    MUINT32 scenario = 0;
    MUINT32 drl_test_case = 0;
    MUINT32 drl_fix_value = 0;
    MUINT32 drl_exp_num = 1;
    MUINT32 del_start_val = 0;
    MUINT32 del_end_val = 0;
    MUINT32 del_step_size = 0;
    char fileName[256] = "\0";

    if (argc > DEVICES_ID)
      sensorDev = atoi(argv[DEVICES_ID]);
    if (argc > SCENARIO)
      scenario = atoi(argv[SCENARIO]);
    if (argc > DRL_TEST_ID)
      drl_test_case = atoi(argv[DRL_TEST_ID]);
    if (argc > DRL_FIX_VAL)
      drl_fix_value = atoi(argv[DRL_FIX_VAL]);
    if (argc > DRL_FIX_VAL) {
        if (snprintf(fileName, sizeof(fileName),
            "%s", argv[CONFIG_FILE_NAME]) < 0) {
            LOG_ERR("snprintf compose fileName failed\n");
            return 0;
        }
    }

    if (argc > DRL_STAG_EN)
      drl_exp_num = atoi(argv[DRL_STAG_EN]);
    if (argc > START_VAL)
      del_start_val = atoi(argv[START_VAL]);
    if (argc > STEP_SIZE)
      del_step_size = atoi(argv[STEP_SIZE]);
    if (argc > END_VAL)
      del_end_val = atoi(argv[END_VAL]);

    switch (drl_test_case) {
        case RAW_DUMP: {
          drl_sensorCfg *sensorCfg = NULL;
          sal_config salCfg;
          sensorCfg = drl_sensorCfg::getInstance();
          query_sensor_info(sensorDev, scenario);

          if (sensorCfg == NULL) {
            LOG_ERR("drl_sensorCfg::getInstance fail\n");
            return 0;
          }

          bayer_order_mapping(sensorCfg->bayer_order,
                                   sensorCfg->bit_depth,
                                   sensorCfg->bayer_order);

          if (sensorCfg->pHalSensor == NULL) {
            LOG_ERR("sensorCfg->pHalSensor failed !\n");
            return MTRUE;
          }

          for (MUINT32 i = 0; i < 10; i++) {
            sensor_cfg sensor_config;
            sensor_config.exp_NE = 1000.0;  // us

            if (exp_setting_checker(sensor_config.exp_NE,
                sensor_config.exp_line_NE) == MTRUE) {
              LOG_ERR("exp_setting_checker failed !\n");
              return MTRUE;
            }

            sensor_config.a_gain_NE = 2048;
            sensorCfg->setting_list.push_back(sensor_config);
          }

          if (sal_sensor_dev_mapping(sensorDev, salCfg)) {
            LOG_ERR("sal_sensor_dev_mapping fail\n");
            return 0;
          }

          salCfg.sensor_idx = sensorDev;
          salCfg.width = sensorCfg->img_w;
          salCfg.height = sensorCfg->img_h;
          salCfg.stride = sensorCfg->img_w * 2;
          salCfg.pixelformate = V4L2_PIX_FMT_SGRBG10;
          salCfg.scenario = scenario;
          salCfg.dump_num = sensorCfg->setting_list.size();

          initial_dump_folder();
          dump_pure_raw(salCfg, linearity_deq, NULL);

          break;
        }

        case STAGGER_766_2EXP: {
          drl_sensorCfg *sensorCfg = NULL;
          sal_config salCfg;
          MUINT32 stride_temp = 0;
          sensorCfg = drl_sensorCfg::getInstance();
          query_sensor_info(sensorDev, scenario);

          if (sensorCfg == NULL) {
            LOG_ERR("drl_sensorCfg::getInstance fail\n");
            return 0;
          }

          bayer_order_mapping(sensorCfg->bayer_order,
                                   sensorCfg->bit_depth,
                                   sensorCfg->bayer_order);

          if (sensorCfg->pHalSensor == NULL) {
            LOG_ERR("sensorCfg->pHalSensor failed !\n");
            return MTRUE;
          }

          for (MUINT32 i = 0; i < 10; i++) {
            sensor_cfg sensor_config;
            sensor_config.exp_NE = 1000.0;  // us
            sensor_config.exp_ME = 800.0;   // us
            sensor_config.exp_SE = 600.0;   // us

            if (exp_setting_checker(sensor_config.exp_NE,
                sensor_config.exp_line_NE) == MTRUE) {
              LOG_ERR("exp_NE exp_setting_checker failed !\n");
              return MTRUE;
            }

            if (exp_setting_checker(sensor_config.exp_ME,
                sensor_config.exp_line_ME) == MTRUE) {
              LOG_ERR("exp_ME exp_setting_checker failed !\n");
              return MTRUE;
            }

            if (exp_setting_checker(sensor_config.exp_SE,
                sensor_config.exp_line_SE) == MTRUE) {
              LOG_ERR("exp_SE exp_setting_checker failed !\n");
              return MTRUE;
            }

            sensor_config.a_gain_NE = 2048;
            sensor_config.a_gain_ME = 2048;
            sensor_config.a_gain_SE = 2048;
            sensorCfg->setting_list.push_back(sensor_config);
          }

          if (sal_sensor_dev_mapping(sensorDev, salCfg)) {
            LOG_ERR("sal_sensor_dev_mapping fail\n");
            return 0;
          }
          salCfg.sensor_idx = sensorDev;
          salCfg.width = sensorCfg->img_w;
          salCfg.height = sensorCfg->img_h;

          stride_temp = sensorCfg->img_w * sensorCfg->bit_depth / byte_length;
          if ((stride_temp % default_pixel_mode) != 0) {
            stride_temp += (default_pixel_mode -
                        (stride_temp % default_pixel_mode));
          }

          salCfg.stride = stride_temp;
          LOG_MSG("salCfg.stride %d\n", salCfg.stride);

          salCfg.pixelformate = V4L2_PIX_FMT_SGRBG10;
          salCfg.scenario = scenario;
          salCfg.dump_num = sensorCfg->setting_list.size();
          initial_dump_folder();
          dump_pure_raw_2exp(salCfg, linearity_deq, NULL);
          break;
        }

        case STAGGER_766_3EXP: {
          drl_sensorCfg *sensorCfg = NULL;
          sal_config salCfg;
          MUINT32 stride_temp = 0;
          sensorCfg = drl_sensorCfg::getInstance();
          query_sensor_info(sensorDev, scenario);

          if (sensorCfg == NULL) {
            LOG_ERR("drl_sensorCfg::getInstance fail\n");
            return 0;
          }

          bayer_order_mapping(sensorCfg->bayer_order,
                                   sensorCfg->bit_depth,
                                   sensorCfg->bayer_order);

          if (sensorCfg->pHalSensor == NULL) {
            LOG_ERR("sensorCfg->pHalSensor failed !\n");
            return MTRUE;
          }

          for (MUINT32 i = 0; i < 10; i++) {
            sensor_cfg sensor_config;
            sensor_config.exp_NE = 1000.0;  // us
            sensor_config.exp_ME = 800.0;   // us
            sensor_config.exp_SE = 600.0;   // us

            if (exp_setting_checker(sensor_config.exp_NE,
                sensor_config.exp_line_NE) == MTRUE) {
              LOG_ERR("exp_NE exp_setting_checker failed !\n");
              return MTRUE;
            }

            if (exp_setting_checker(sensor_config.exp_ME,
                sensor_config.exp_line_ME) == MTRUE) {
              LOG_ERR("exp_ME exp_setting_checker failed !\n");
              return MTRUE;
            }

            if (exp_setting_checker(sensor_config.exp_SE,
                sensor_config.exp_line_SE) == MTRUE) {
              LOG_ERR("exp_SE exp_setting_checker failed !\n");
              return MTRUE;
            }

            sensor_config.a_gain_NE = 2048;
            sensor_config.a_gain_ME = 2048;
            sensor_config.a_gain_SE = 2048;
            sensorCfg->setting_list.push_back(sensor_config);
          }

          if (sal_sensor_dev_mapping(sensorDev, salCfg)) {
            LOG_ERR("sal_sensor_dev_mapping fail\n");
            return 0;
          }

          salCfg.sensor_idx = sensorDev;
          salCfg.width = sensorCfg->img_w;
          salCfg.height = sensorCfg->img_h;
          stride_temp = sensorCfg->img_w * sensorCfg->bit_depth / byte_length;

          if ((stride_temp % default_pixel_mode) != 0) {
            stride_temp += (default_pixel_mode -
                        (stride_temp % default_pixel_mode));
          }

          salCfg.stride = stride_temp;
          salCfg.pixelformate = V4L2_PIX_FMT_SGRBG10;
          salCfg.scenario = scenario;
          salCfg.dump_num = sensorCfg->setting_list.size();
          initial_dump_folder();
          dump_pure_raw_3exp(salCfg, linearity_deq, NULL);
          break;
        }

        case CAL_MEAN_TEST: {
          struct drl_test test_instance = {
            .init = exp_linearity_init,
            .enq_ops = NULL,
            .deq_ops = linearity_deq,
            .eval = exp_linearity_eval,
            .test_cfg {
              .start_val = del_start_val,
              .end_val   = del_end_val,
              .step_size = del_step_size,
              .drl_fix_value = drl_fix_value,
              .drl_exp_num = drl_exp_num,
              .drl_test_case = drl_test_case,
            }
          };

          exp_linearity_init(sensorDev, scenario, test_instance.test_cfg);
          mean_list_struct mean_list;
          cal_raw_means(
                 linearity,
                 mean_list,
                 UNPACK,
                 "NE");
          break;
        }

        case QUERY_SCENARIO_INFO_TEST: {
          drl_sensorCfg *sensorCfg = NULL;
          sensorCfg = drl_sensorCfg::getInstance();
          query_sensor_info(sensorDev, scenario);
          break;
        }

        default:
            break;
    }
    return 0;
}

MBOOL sentest_v2(int argc, char** argv) {
  MUINT32 ret = MFALSE;
  MUINT32 sensorDev = 0;
  MUINT32 scenario = 0;
  MUINT32 drl_test_case = 0;
  MUINT32 drl_fix_value = 0;
  MUINT32 drl_exp_num = 1;
  MUINT32 dump_num = 0;
  MUINT32 del_start_val = 0;
  MUINT32 del_end_val = 0;
  MUINT32 del_step_size = 0;
  char log_name[40] = "\0";
  char fileName[256] = "\0";

  if (argc > DEVICES_ID)
    sensorDev = atoi(argv[DEVICES_ID]);
  if (argc > SCENARIO)
    scenario = atoi(argv[SCENARIO]);
  if (argc > DRL_TEST_ID)
    drl_test_case = atoi(argv[DRL_TEST_ID]);
  if (argc > DRL_FIX_VAL)
    drl_fix_value = atoi(argv[DRL_FIX_VAL]);
  if (argc > CONFIG_FILE_NAME) {
    if (snprintf(fileName, sizeof(fileName),
        "%s", argv[CONFIG_FILE_NAME]) < 0) {
        LOG_ERR("snprintf compose fileName failed\n");
    }
  }

  if (argc > DRL_STAG_EN)
    drl_exp_num = atoi(argv[DRL_STAG_EN]);
  if (argc > DRL_DUMP_NUM)
    dump_num = atoi(argv[DRL_DUMP_NUM]);
  if (argc > START_VAL)
    del_start_val = atoi(argv[START_VAL]);
  if (argc > STEP_SIZE)
    del_step_size = atoi(argv[STEP_SIZE]);
  if (argc > END_VAL)
    del_end_val = atoi(argv[END_VAL]);

  if (snprintf(log_name, sizeof(log_name), "Test0%02d_%d.log",
            drl_test_case,
            scenario) < 0) {
                LOG_ERR("snprintf return error\n");
                ret |= MTRUE;
            }
  report = file_create(CSV_PATH, "report.txt", "a+");
  log_file = file_create(CSV_PATH, log_name, "w");

  switch (drl_test_case) {
    case TEST_002: {
      mean_list_struct mean_list;
      struct drl_test test_instance = {
        .init = pure_raw_dump_init,
        .enq_ops = NULL,
        .deq_ops = linearity_deq,
        .eval = NULL,
        .test_cfg {
          .start_val = dump_num,
          .end_val   = del_end_val,
          .step_size = del_step_size,
          .drl_fix_value = drl_fix_value,
          .drl_exp_num = drl_exp_num,
          .drl_test_case = drl_test_case,
          .trial_run = MFALSE,
        }
      };
        initial_dump_folder();
        if (run_drl((MUINT32)sensorDev, (MUINT32)scenario,
          test_instance, mean_list)) {
          LOG_WRN("scenario %d pre_test_dump is Fail\n", scenario);
          ret |= MTRUE;
        }
      break;
    }
    case TEST_005: {
      mean_list_struct mean_list;

      for (MUINT32 scen = scenario;
        scen <= scenario; scen++) {
        struct drl_test test_instance = {
          .init = gain_linearity_init,
          .enq_ops = NULL,
          .deq_ops = linearity_deq,
          .eval = gain_linearity_eval,
          .test_cfg {
            .start_val = del_start_val,
            .end_val   = del_end_val,
            .step_size = del_step_size,
            .drl_fix_value = drl_fix_value,
            .drl_exp_num = drl_exp_num,
            .drl_test_case = drl_test_case,
            .trial_run = MTRUE,
          }
        };
        std::vector<drl_test_cfg> test_stamp;
        initial_dump_folder();
        if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
          test_instance, mean_list)) {
          LOG_WRN("scenario %d pre_test_dump is Fail\n", scen);
          ret |= MTRUE;
        }

        if (gain_linear_separator(mean_list,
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
            test_instance, mean_list)) {
            LOG_ERR("scenario %d test_dump is Fail\n", scen);
            ret |= MTRUE;
          }
        }
      }
      break;
    }

    case TEST_006: {
      mean_list_struct mean_list;

      for (MUINT32 scen = scenario;
        scen <= scenario; scen++) {
        struct drl_test test_instance = {
          .init = exp_linearity_init,
          .enq_ops = NULL,
          .deq_ops = linearity_deq,
          .eval = exp_linearity_eval,
          .test_cfg {
            .start_val = del_start_val,
            .end_val   = del_end_val,
            .step_size = del_step_size,
            .drl_fix_value = drl_fix_value,
            .drl_exp_num = drl_exp_num,
            .drl_test_case = drl_test_case,
            .trial_run = MTRUE,
          }
        };
        std::vector<drl_test_cfg> test_stamp;
        initial_dump_folder();
        if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
          test_instance, mean_list)) {
          LOG_WRN("scenario %d pre_test_dump is Fail\n", scen);
        }

        if (ne_linear_separator(mean_list, test_stamp,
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
          if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
            test_instance, mean_list)) {
            LOG_ERR("scenario %d test_dump is Fail\n", scen);
            ret |= MTRUE;
          }
        }
        max_shutter_writer((MUINT32)scen);
      }
      break;
    }

    case TEST_007: {
      mean_list_struct mean_list;
      MUINT64 valid_exp_line = 0;
      MUINT32 valid_gain = 0;
      for (MUINT32 scen = scenario;
        scen <= scenario; scen++) {
        struct drl_test test_instance = {
          .init = exp_linearity_init,
          .deq_ops = linearity_deq,
          .enq_ops = NULL,
          .eval = exp_linearity_eval,
          .test_cfg {
            .start_val = del_start_val,
            .end_val   = del_end_val,
            .step_size = del_step_size,
            .drl_fix_value = drl_fix_value,
            .drl_exp_num = drl_exp_num,
            .drl_test_case = TEST_006,
            .trial_run = MTRUE,
          }
        };
        std::vector<drl_test_cfg> test_stamp;
        initial_dump_folder();
        if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
          test_instance, mean_list)) {
          LOG_WRN("scenario %d pre_test_dump is Fail\n", scen);
        }

        if (find_min_valid_linearity_point(mean_list)) {
          LOG_ERR("can not target an valid test point\n");
          ret |= MTRUE;
          break;
        }

        test_instance.init = flicker_init;
        test_instance.enq_ops = flicker_enq;
        test_instance.eval = IQ_linearity_eval;
        test_instance.test_cfg.drl_test_case = TEST_007;
        test_instance.test_cfg.trial_run = MFALSE;
        initial_dump_folder();
        if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
          test_instance, mean_list)) {
          LOG_ERR("scenario %d test_dump is Fail\n", scen);
          ret |= MTRUE;
        }
      }
      break;
    }

    case TEST_009: {
      mean_list_struct mean_list;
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
            .start_val = del_start_val,
            .end_val   = del_end_val,
            .step_size = del_step_size,
            .drl_fix_value = drl_fix_value,
            .drl_exp_num = drl_exp_num,
            .drl_test_case = TEST_006,
            .trial_run = MTRUE,
          }
        };
        std::vector<drl_test_cfg> test_stamp;
        initial_dump_folder();
        if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
          test_instance, mean_list)) {
          LOG_WRN("scenario %d pre_test_dump is Fail\n", scen);
        }

        if (find_min_valid_linearity_point(mean_list)) {
          LOG_ERR("can not target an valid test point\n");
          ret |= MTRUE;
          break;
        }

        test_instance.init = perframe_ctl_init;
        test_instance.eval = IQ_linearity_eval;
        test_instance.test_cfg.drl_test_case = TEST_009;
        test_instance.test_cfg.trial_run = MFALSE;
        initial_dump_folder();
        if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
          test_instance, mean_list)) {
          LOG_ERR("scenario %d test_dump is Fail\n", scen);
          ret |= MTRUE;
        }
      }
      break;
    }

    case TEST_010: {
      mean_list_struct mean_list;
      struct drl_test test_instance = {
        .init = long_exp_linearity_init,
        .enq_ops = NULL,
        .deq_ops = linearity_deq,
        .eval = exp_linearity_eval,
        .test_cfg {
          .start_val = del_start_val,
          .end_val   = del_end_val,
          .step_size = del_step_size,
          .drl_fix_value = drl_fix_value,
          .drl_exp_num = drl_exp_num,
          .drl_test_case = drl_test_case,
          .trial_run = MTRUE,
        }
      };

      for (MUINT32 scen = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
        scen <= SENSOR_SCENARIO_ID_SLIM_VIDEO; scen++) {
        std::vector<drl_test_cfg> test_stamp;

        initial_dump_folder();
        if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
          test_instance, mean_list)) {
          LOG_WRN("scenario %d pre_test_dump is Fail\n", scen);
        }

        if (ne_linear_separator(mean_list, test_stamp,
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
          if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
            test_instance, mean_list)) {
            LOG_ERR("scenario %d test_dump is Fail\n", scen);
            ret |= MTRUE;
          }
        }

        // brightness align test
        test_instance.eval = mean_stable_eval;
        test_instance.init = brightness_align_init;
        test_instance.test_cfg.drl_test_case = BRIGHTNESS_ALIGN;
        test_instance.test_cfg.start_val = 0;
        test_instance.test_cfg.end_val   = 0;
        test_instance.test_cfg.step_size = 0;
        test_instance.test_cfg.trial_run = MFALSE;

        initial_dump_folder();
        if (run_drl((MUINT32)sensorDev, (MUINT32)scen,
          test_instance, mean_list)) {
          LOG_ERR("scenario %d test_dump is Fail\n", scen);
          ret |= MTRUE;
        }
      }
      break;
    }

    default:
      ret = sentest_v2_extention(argc, argv);
      break;
  }

  if (ret == MFALSE) {
    LOG_MSG("Test_%d is Pass\n", drl_test_case);
  } else {
    LOG_MSG("Test_%d is Fail\n", drl_test_case);
  }

  if (file_close("report.txt", report)) {
    ret |= MTRUE;
    LOG_ERR("file_close(\"report.txt\", report) fail\n");
  }
  if (file_close(log_name, log_file)) {
    ret |= MTRUE;
    LOG_ERR("file_close(log_name, log_file) fail\n");
  }
  return ret;
}
