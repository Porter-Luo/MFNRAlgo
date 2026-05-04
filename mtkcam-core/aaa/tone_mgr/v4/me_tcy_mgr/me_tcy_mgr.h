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
 * MediaTek Inc. (C) 2020. All rights reserved.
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
#ifndef AAA_TONE_MGR_V4_ME_TCY_MGR_ME_TCY_MGR_H_
#define AAA_TONE_MGR_V4_ME_TCY_MGR_ME_TCY_MGR_H_
// common tone util
#include <tone_mgr_struct.h>
// dynamic algo
#include <isp7_fw_me_tcy_dll.h>
// custom
#include <camera_custom_isp_nvram.h>
#include <TuningDataProvider.h>
#include <ITuningDataProvider.h>

// c system
#include <array>
#include <memory>
#include <vector>

#include "BasicModule/auto/isp/isp_db_Type.h"

namespace NSIspTuning {
#define FW_ME_TCY_RING_BUF 8
#define TCYSO_SIZE 17
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ME TCY Manager
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class MeTcyMgr {
 public:
    static MeTcyMgr* getInstance(const uint32_t sensor_idx);
    virtual void destroyInstance() {}

 private:
    uint32_t m_eSensorDev;
    uint32_t m_sensor_idx;
    uint32_t m_sensor_id;
    uint32_t m_RingIdx;
    uint8_t m_fw_me_tcy_workingbuf[FW_ME_TCY_WORKING_BUFFER_SIZE];
    uint8_t
      m_prev_workingbuf[FW_ME_TCY_RING_BUF][FW_ME_TCY_WORKING_BUFFER_SIZE];
    int32_t m_tcyso_ring[FW_ME_TCY_RING_BUF][TCYSO_SIZE];
    int32_t mLogEn;
    uint32_t mMockMode;
    bool m_MeTcyEn;
    int32_t m_stt_req_id;
    int32_t m_isp_request_num;
    FW_ME_TCY_FST_T m_MeTcyFst[FW_ME_TCY_RING_BUF];
    isp_fwmetcy_Param m_algo_exif;
    std::shared_ptr<NSIspTuning::IspTuningCustom> m_ispTuningCustom;
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7 m_qry_info;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:     ////
    explicit MeTcyMgr(const uint32_t sensor_idx);
    virtual ~MeTcyMgr();
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    /**
     * @Do some heavy loading stuffs (eg: load DB) when boot up
     */
    void DoHeavyLoadStuffs();
    void Init(const tone_init_info& init_info);
    void Config(const tone_config_info& config_info);
    void Start(const tone_start_info& start_info);
    void SetParams(const tone_input_info& input_info);
    void Calculate(const tone_calc_info& calc_info);
    void GetInfo(std::vector<uint8_t>* const output_info);
    void Stop(const tone_stop_info& stop_info);
    void Uninit(const tone_uninit_info& uninit_info);
    void NotifyEventDue(const uint64_t& request_id);

 private:
    uint32_t* getTcysStt(const tone_calc_info& calc_info);
    void fwAlgoCalculateMeTcy(
      mtk::isphal::v1_0::IspGroupType_ME_TCY::DBType* db_data,
      uint32_t* tcys_stt);
};
};  // namespace NSIspTuning
#endif  // AAA_TONE_MGR_V4_ME_TCY_MGR_ME_TCY_MGR_H_
