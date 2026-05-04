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
#ifndef AAA_IPC_HALISP_INC_HALISPPARAM_V2_0_H_
#define AAA_IPC_HALISP_INC_HALISPPARAM_V2_0_H_

#include <HalIspParam_Common.h>

namespace mtk {
namespace ipc {
namespace isphal {
namespace v2_0 {

struct ImageBuffer {
  mtk::ipc::isphal::Buffer m_buffer;  // buffers

  size_t m_width;   // unit: pixel
  size_t m_height;  // unit: pixel
  size_t m_bit_depth;
  mtk::isphal::ImageDomain m_image_domain;

  ImageBuffer& operator=(const mtk::isphal::ImageBuffer& imgBuffer);
  void copyTo(mtk::isphal::ImageBuffer& imgBuffer);
};

/**
 * Cam Tuning Param
 */
struct TuningParamP1 {
  int32_t magic_num;
  int32_t subsample_count;
  int32_t is_need_exif;

  mtk::isphal::v1_0::CaptureMode capture_mode;
  mtk::isphal::v1_0::IspPerframeControl cam_info;
  mtk::isphal::v1_0::IspReadOnlyControl cam_info_3a;
  mtk::isphal::v1_0::FrontalBinInfo frontal_bin_info;

  mtk::ipc::isphal::IspTuningStatisticsP1 tuning_stat;

  /**
   * Additional variable to check member status
   */
  bool bCamInfoValid;
  bool bCamInfo3AValid;
  bool bTuningStatValid;

  TuningParamP1& operator=(const mtk::isphal::v1_0::TuningParamP1* tuningParam);
  void copyTo(mtk::isphal::v1_0::TuningParamP1& tuningParam);
} MTK_ISPHAL_ALIGN_DEFAULT;

/**
 * Cam Return Param
 */
struct ReturnParamP1 {
  mtk::ipc::isphal::IspTuningBufferP1 tuning_data;
  mtk::isphal::v1_0::ExifInfo exif;
  mtk::isphal::v1_0::ColorCorrectionTransform color_correction_transform;

  /**
   * Additional variable to check member status
   */
  bool bTuningDataValid;

  ReturnParamP1& operator=(const mtk::isphal::v1_0::ReturnParamP1& returnParam);
  void copyToClient(mtk::isphal::v1_0::ReturnParamP1* returnParam);
  void copyToServer(mtk::isphal::v1_0::ReturnParamP1* returnParam);
};

/**
 * Dip Tuning Param
 */
struct TuningParamDip {
  bool is_batch;
  uint8_t is_need_exif;

  mtk::isphal::v1_0::CaptureMode capture_mode;

  mtk::isphal::v1_0::HalIspInputSetup camsys_history;

  mtk::isphal::v1_0::IspPerframeControl cam_info;
  mtk::isphal::v1_0::IspReadOnlyControl cam_info_3a;
  uint8_t* shading_table;
  uint32_t shading_table_size;

  std::array<mtk::isphal::v1_0::IspImgSysControl,
             MAX_TUNING_PARAM_DIP_IMGSYS_INFO_NUM>
      imgsys_info;
  std::array<mtk::ipc::isphal::IspTuningStatisticsP2,
             MAX_TUNING_PARAM_DIP_TUNING_STAT_NUM>
      tuning_stat;

  /**
   * Additional variable to check member status
   */
  bool bTuningStatValid;
  bool bCamInfo3AValid;
  bool bShadingTableValid;
  int32_t shading_table_handle;
  uint32_t imgsys_info_size;
  uint32_t tuning_stat_size;

  TuningParamDip& operator=(
      const mtk::isphal::v1_0::TuningParamDip* tuningParam);
  void copyTo(mtk::isphal::v1_0::TuningParamDip& tuningParam);
  uint32_t getTuningStatNum();
} MTK_ISPHAL_ALIGN_DEFAULT;  // struct TuningParam

/**
 * Dip Return Param
 */
struct ReturnParamDip {
  std::array<mtk::ipc::isphal::IspTuningBufferP2,
             MAX_RETTURN_PARAM_DIP_TUNING_DATA_NUM>
      tuning_data;
  mtk::isphal::v1_0::ExifInfo exif;
  mtk::isphal::v1_0::ToneMapCurve tone_map_curve;

  /**
   * Additional variable to check member status
   */
  uint32_t tuning_data_size;

  ReturnParamDip& operator=(
      const mtk::isphal::v1_0::ReturnParamDip& returnParam);
  void copyToClient(mtk::isphal::v1_0::ReturnParamDip* returnParam);
  void copyToServer(mtk::isphal::v1_0::ReturnParamDip* returnParam);
} MTK_ISPHAL_ALIGN_DEFAULT;

/**
 * IspCtrl
 */
struct IspCtrl {
#define MAX_SIZE_ARG1 4096
#define MAX_SIZE_ARG2 4096
  mtk::isphal::v1_0::kISPCtrl_HalIsp_T eISPCtrl;

  uint32_t sizeArg1;
  uint32_t sizeArg2;
  uint8_t arg1Buf[MAX_SIZE_ARG1];
  uint8_t arg2Buf[MAX_SIZE_ARG2];

  void setForServer(mtk::isphal::v1_0::kISPCtrl_HalIsp_T ctrl,
                    intptr_t arg1,
                    uint32_t size1,
                    intptr_t arg2,
                    uint32_t size2);

  void getFromServer(mtk::isphal::v1_0::kISPCtrl_HalIsp_T& ctrl,
                     intptr_t& arg1,
                     uint32_t& size1,
                     intptr_t& arg2,
                     uint32_t& size2);

  void getFromClient(mtk::isphal::v1_0::kISPCtrl_HalIsp_T& ctrl,
                     intptr_t& arg1,
                     uint32_t& size1,
                     intptr_t& arg2,
                     uint32_t& size2);
};

}  // namespace v2_0
}  // namespace isphal
}  // namespace ipc
}  // namespace mtk

#endif  // AAA_IPC_HALISP_INC_HALISPPARAM_V2_0_H_
