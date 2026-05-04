/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE") RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION,
 *     TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS PRINCIPLES.
 ************************************************************************************************/

#define LOG_TAG "test_halblackboard"

#include <memory>
#include <cassert>
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHalBlackBoard.h"
#include "mtkcam-core/aaa/aaahal/source/Hal3AFlowCtrl/v1.0/EventObserver.h"
#include "metadata_helper/MetadataHelper.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "gtest/gtest.h"

using mtk::hal3a::EventObserver;
using mtk::hal3a::IHalBlackboard;
using mtk::hal3a::v1_0::mtk_hal3a_metaset;
using mtk::hal3a::UPDATE_ENTRY_SINGLE;
using mtk::hal3a::QUERY_ENTRY_SINGLE;
using mtk::hal3a::mtk_hal3a_flash_info;

EventObserver* m_evt_observer;
uint64_t REQ_ID = 0x500000004;
uint64_t STT_ID = REQ_ID - (mtk::hal3a::ALGO_CYCLE_PERIOD << 32);

void TEST_RW_METADATA() {
    if (printf("\n1) Test for Read/Write Metadata:\n") < 0)
        return;
    // 1) get metadata from blackboard slot
    mtk_hal3a_metaset& metaset =
            (*IHalBlackboard::getInstance(0)).getBoardMeta(REQ_ID);

    // 2) writeMetadata
    UPDATE_ENTRY_SINGLE(&metaset.appMeta, MTK_CONTROL_AWB_MODE, (MUINT8)2);
    metaset.appMeta.burstWrite([&](IMetadata::BurstEntry& entry) {
        entry.writeEntry<uint8_t>(MTK_CONTROL_AE_MODE, 1);
    });

    // 3) read Metadata
    uint8_t awb_mode = 0;
    QUERY_ENTRY_SINGLE(metaset.appMeta, MTK_CONTROL_AWB_MODE, &awb_mode);
    uint8_t ae_mode = 0;
    metaset.appMeta.burstRead([&](const IMetadata::BurstEntry& entry) {
        entry.readEntry<uint8_t>(MTK_CONTROL_AE_MODE, ae_mode);
        return 0;  // must return 0, or will build fail
    });

    if (awb_mode == 2) {
        if (printf("\nUpdate Success: awb_mode = %d\n", awb_mode) < 0)
            return;
    } else {
        if (printf("\nUpdate Fail: awb_mode = %d\n", awb_mode) < 0)
            return;
    }

    if (ae_mode == 1) {
        if (printf("Update Success: ae_mode = %d\n", ae_mode) < 0)
            return;
    } else {
        if (printf("Update Fail: ae_mode = %d\n", ae_mode) < 0)
            return;
    }
    return;
}

void TEST_READ_STTINFO() {
    if (printf("\n2) Test for Read AAO/AFO:\n") < 0)
        return;
    // 1) get const blackboard slot
    const auto& slot = (*IHalBlackboard::getInstance(0)).readBoard(REQ_ID);

    // 2) reinterpret_cast AAO/AFO
    const mtk_hal3a_stt_info& AAO_info =
        *reinterpret_cast<const mtk_hal3a_stt_info*>(slot.AAOgroup.data());

    // 3) read AAO/AFO
    uint64_t readOut =  AAO_info.flag.request_id;
    if (readOut == STT_ID) {
        if (printf("\nUpdate Success: request_id = #%#lx\n", readOut) < 0)
            return;
    } else {
        if (printf("\nUpdate Fail: request_id = #%#lx\n", readOut) < 0)
            return;
    }
    return;
}

void TEST_3A_ENGINE() {
    if (printf("\n3) Test For 3A Engine Update:\n") < 0)
        return;
    // 1) prepare Metadata Tag and update struct
    mtk_hal3a_flash_info flash_perframe = {
        .pv_exp = 5,
        .pv_afe = 10,
        .pv_isp = 15,
    };

    // 2) call HalBlackboard Function,
    // tag-value will be updated to the next calculated slot
    uint32_t ret = IHalBlackboard::getInstance(0)->\
        UpdateAppMetaInfo<mtk_hal3a_flash_info>(
                        MTK_3A_FLASH_PERFRAME_RESULT, flash_perframe);

    // 3) ret = 0: success, 1: failed
    if (ret == 0) {
        if (printf("\n3A Engine Update Success!\n") < 0)
            return;
    } else {
        if (printf("\n3A Engine Update Fail!\n") < 0)
             return;
    }
    return;
}

void TEST_READ_STATIC() {
    if (printf("\n4) Test for Read Static Board:\n")) return;
    // 1) prepare init sensor info
    std::array<mtk::hal3a::BySensorModeInfo,
                SENSOR_SCENARIO_ID_MAX> mock_info;
    mock_info[0].pd_blk_info.i4OffsetX = 10;
    mock_info[0].pd_blk_info.i4OffsetY = 20;
    mock_info[0].pd_blk_info.i4PitchX = 30;
    mock_info[0].pd_blk_info.i4PitchY = 40;

    mtk::hal3a::SensorInitialDynamicInfo mock_sensor_init_info = {
        .by_sensor_mode_info = mock_info,
    };

    // 2) write sensor info to static board
    (*IHalBlackboard::getInstance(0))
    .initBoardStaticSensor(reinterpret_cast<void*>(&mock_sensor_init_info));

    // 3) get const blackboard slot
    const auto& board_static = (*IHalBlackboard::getInstance(0))
                              .readBoardStatic();
    if (board_static.pd_blk_info[0].i4OffsetX == 10 &&
        board_static.pd_blk_info[0].i4OffsetY == 20 &&
        board_static.pd_blk_info[0].i4PitchX == 30 &&
        board_static.pd_blk_info[0].i4PitchY == 40) {
        if (printf("\nRead Success: i4OffsetX(%d), i4OffsetY(%d),"\
               "i4PitchX(%d), i4PitchY(%d)\n",
        board_static.pd_blk_info[0].i4OffsetX,
        board_static.pd_blk_info[0].i4OffsetY,
        board_static.pd_blk_info[0].i4PitchX,
        board_static.pd_blk_info[0].i4PitchY)) return;
    } else {
        if (printf("\nRead Fail: i4OffsetX(%d), i4OffsetY(%d),"\
               "i4PitchX(%d), i4PitchY(%d)\n",
        board_static.pd_blk_info[0].i4OffsetX,
        board_static.pd_blk_info[0].i4OffsetY,
        board_static.pd_blk_info[0].i4PitchX,
        board_static.pd_blk_info[0].i4PitchY)) return;
    }
    return;
}

void TEST_AT_BLACKBOARD_SLOT() {
    if (printf("\n5) Test for At Latest Meta Slot:\n") < 0)
        return;
    // 1) get const blackboard slot
    const auto& slot = (*IHalBlackboard::getInstance(0)).
                                        at(mtk_dependency_type::kMetaDep, 0);
    if (slot.request_id == REQ_ID) {
        if (printf("\nRead Success: request_id = #%#lx\n",
            slot.request_id) < 0)
            return;
    } else {
        if (printf("\nRead Fail: request_id = #%#lx\n", slot.request_id) < 0)
            return;
    }
    return;
}

/*******************************************************************************
 *  Main Function
 ********************************************************************************/
int main() {
    if (printf("===== Test Start! =====\n") < 0)
        return 0;
    m_evt_observer = EventObserver::getInstance();
    mtk_hal3a_metaset metaset = mtk_hal3a_metaset();
    m_evt_observer->setControl(0, REQ_ID, metaset);

    mtk_hal3a_stt_info stt_info = {
        .flag.stt_active_items = mtk::hal3a::Mtk3ASttTypeId::kAAO,
        .flag.request_id = STT_ID,
    };
    m_evt_observer->setSttBuffer(0, stt_info);

    TEST_RW_METADATA();
    if (printf("=======================\n") < 0)
        return 0;
    TEST_READ_STTINFO();
    if (printf("=======================\n") < 0)
        return 0;
    TEST_3A_ENGINE();
    if (printf("=======================\n") < 0)
        return 0;
    TEST_AT_BLACKBOARD_SLOT();

    if (printf("====== Test End! ======\n") < 0)
        return 0;
    return 0;
}
