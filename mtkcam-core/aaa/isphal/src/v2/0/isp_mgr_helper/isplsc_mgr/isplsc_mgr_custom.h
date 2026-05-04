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
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#ifndef AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_ISPLSC_MGR_ISPLSC_MGR_CUSTOM_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_ISPLSC_MGR_ISPLSC_MGR_CUSTOM_H_

#include <stdint.h>

#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <BasicModule/auto/isp/isp_db_Type.h>
#include <ispblocks/IspBlockControls.h>
#include <lsc/ILscTable.h>
#include <camsys/mtk_cam_metabuf.h>  // metabuffer
#include <imgsys/mtk_img_metabuf.h>  // metabuffer

#include <fw_ra/fw_ra.h>

#include <memory>
#include <vector>

namespace NSIspTuning {

struct SW_SHADING_CUSTOM_EXIF {
  int32_t SW_SHADING_CUSTOM_reserved[70];
};

typedef struct {
  mtk::isphal::v1_0::IspBlockControl* ctrl;
  isp_tsfparaextbl_Param& db_data;
  std::unique_ptr<int[]>& workingBuffer;
  bool& workingBufferIsInit;
  const uint32_t& sensorIndex;
  uint32_t& dumpCount;
} CALC_CUSTOM_SHADING_TABLE_INPUT_T;

typedef struct {
  uint8_t*& shading_table;
  uint32_t*& init_hw_coef;
  uint8_t*& tsfo_buffer;
  ILscTable::Config& rCfg;
  uint32_t& width;
  uint32_t& height;
  uint32_t& grid_x;
  uint32_t& grid_y;
  SW_SHADING_CUSTOM_EXIF*& p_exif;
} PREPARE_DATA_FOR_CUSTOM_SHADING_INOUT_T;

typedef struct {
  const uint32_t& sensorIndex;
  const uint32_t& magicNumber;
  const uint32_t& width;
  const uint32_t& height;
  uint32_t& dumpCount;
  const std::vector<uint8_t>& outputCoefTable;
} DUMP_CUSTOM_SHADING_TABLE_INOUT_T;

typedef struct {
  std::vector<unsigned int>& resultGainTable;
  uint32_t& gain_grid_x;
  uint32_t& gain_grid_y;
  uint32_t& third_party_gain_1x;
  const uint32_t& width;
  const uint32_t& height;
  const uint8_t* tsfo_buffer;
  SW_SHADING_CUSTOM_EXIF* p_exif;
  bool& cap_enable;
} CALCULATE_CUSTOM_SHADING_IMP_INOUT_T;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ISP LSC Manager for Customization
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class IspLscMgrCustom {
 public:
  static IspLscMgrCustom* createInstance(uint32_t const sensor_idx,
                                         uint64_t const user_id);
  static IspLscMgrCustom* getInstance(uint32_t const sensor_idx,
                                      uint64_t const user_id);
  virtual void destroyInstance() {}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Index
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

 private:
  uint32_t m_sensor_idx;
  uint64_t m_user_id;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  ISP LSC Manager
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////
  explicit IspLscMgrCustom(uint32_t const sensor_idx, uint64_t const user_id)
      : m_sensor_idx(sensor_idx),
        m_user_id(user_id),
        m_transformWorkingBuffer(),
        m_transformWorkingBufferIsInit(false),
        m_dumpCount(0),
        m_debug(false) {
    m_debug = mtk::isphal::GET_PROP("vendor.debug.isp.lsc_mgr_custom.log", 0);
  }

  virtual ~IspLscMgrCustom() {}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  isp_fwra_out calculateCustomRA(FW_RA_INPUT_INFO_T& fwRaInput,
                                 mtk::isphal::v1_0::IspBlockControl* ctrl);

  void calculateCustomShadingTable(mtk::isphal::v1_0::IspBlockControl* ctrl,
                                   isp_tsfparaextbl_Param& db_data,
                                   uint8_t* output);

 private:
  void prepareDataForCustomShading(
      CALC_CUSTOM_SHADING_TABLE_INPUT_T& input,
      PREPARE_DATA_FOR_CUSTOM_SHADING_INOUT_T& inout);

  void dumpCustomShadingTable(DUMP_CUSTOM_SHADING_TABLE_INOUT_T& inout);

  void calculateCustomShadingImp(CALC_CUSTOM_SHADING_TABLE_INPUT_T& input,
                                 CALCULATE_CUSTOM_SHADING_IMP_INOUT_T& inout);

  std::unique_ptr<int[]> m_transformWorkingBuffer;
  bool m_transformWorkingBufferIsInit;
  uint32_t m_dumpCount;
  bool m_debug;
};

};  // namespace NSIspTuning

#endif  // AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_ISPLSC_MGR_ISPLSC_MGR_CUSTOM_H_
