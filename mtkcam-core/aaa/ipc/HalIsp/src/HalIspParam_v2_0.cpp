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
#define LOG_TAG "HalIspParam_v2_0"

#include <HalIspIPCCommon.h>
#include <HalIspParam_v2_0.h>
#include <IPCCommon.h>
#include <IPCLog.h>
#include <algorithm>
#include <vector>

namespace mtk {
namespace ipc {
namespace isphal {
namespace v2_0 {

/**
 * ImageBuffer
 */
ImageBuffer& ImageBuffer::operator=(const mtk::isphal::ImageBuffer& imgBuffer) {
  m_buffer = imgBuffer.getBuffer();
  m_width = imgBuffer.getWidth();
  m_height = imgBuffer.getHeight();
  m_bit_depth = imgBuffer.getBitDepth();
  m_image_domain = imgBuffer.getImageDomain();

  return *this;
}

void ImageBuffer::copyTo(mtk::isphal::ImageBuffer& imgBuffer) {
  m_buffer.copyTo(imgBuffer.getRefBuffer());
  imgBuffer.set(m_width, m_height, m_bit_depth, m_image_domain);
}

/**
 * TuningParamP1
 */
TuningParamP1& TuningParamP1::operator=(
    const mtk::isphal::v1_0::TuningParamP1* tuningParam) {
  magic_num = tuningParam->magic_num;
  subsample_count = tuningParam->subsample_count;
  is_need_exif = tuningParam->is_need_exif;

  capture_mode = tuningParam->capture_mode;
  if (tuningParam->cam_info != nullptr) {
    memcpy(&cam_info, tuningParam->cam_info, sizeof(cam_info));
    bCamInfoValid = true;
  } else {
    bCamInfoValid = false;
  }
  if (tuningParam->cam_info_3a != nullptr) {
    memcpy(&cam_info_3a, tuningParam->cam_info_3a, sizeof(cam_info_3a));
    bCamInfo3AValid = true;
  } else {
    bCamInfo3AValid = false;
  }
  frontal_bin_info = tuningParam->frontal_bin_info;

  if (tuningParam->tuning_stat != nullptr) {
    tuning_stat = *(tuningParam->tuning_stat);
    bTuningStatValid = true;
  } else {
    bTuningStatValid = false;
  }

  return *this;
}

void TuningParamP1::copyTo(mtk::isphal::v1_0::TuningParamP1& tuningParam) {
  tuningParam.magic_num = magic_num;
  tuningParam.subsample_count = subsample_count;
  tuningParam.is_need_exif = is_need_exif;

  tuningParam.capture_mode = capture_mode;
  if (bCamInfoValid == true && tuningParam.cam_info != nullptr) {
    memcpy(tuningParam.cam_info, &cam_info, sizeof(cam_info));
  } else {
    tuningParam.cam_info = nullptr;
  }
  if (bCamInfo3AValid == true && tuningParam.cam_info_3a != nullptr) {
    memcpy(tuningParam.cam_info_3a, &cam_info_3a, sizeof(cam_info_3a));
  } else {
    tuningParam.cam_info_3a = nullptr;
  }
  tuningParam.frontal_bin_info = frontal_bin_info;

  if (bTuningStatValid == true && tuningParam.tuning_stat != nullptr) {
    tuning_stat.copyTo(*(const_cast<mtk::isphal::IspTuningStatisticsP1*>(
        tuningParam.tuning_stat)));
  } else {
    tuningParam.tuning_stat = nullptr;
  }
}

/**
 * ReturnParamP1
 */
ReturnParamP1& ReturnParamP1::operator=(
    const mtk::isphal::v1_0::ReturnParamP1& returnParam) {
  if (returnParam.tuning_data != nullptr) {
    tuning_data = returnParam.tuning_data;
    bTuningDataValid = true;
  } else {
    bTuningDataValid = false;
  }

  memcpy(&exif, &(returnParam.exif), sizeof(returnParam.exif));
  memcpy(&color_correction_transform, &(returnParam.color_correction_transform),
         sizeof(returnParam.color_correction_transform));

  return *this;
}

void ReturnParamP1::copyToClient(
    mtk::isphal::v1_0::ReturnParamP1* returnParam) {
  if (bTuningDataValid == true) {
    tuning_data.copyTo(
        const_cast<mtk::isphal::IspTuningBufferP1*>(returnParam->tuning_data));
  } else {
    returnParam->tuning_data = nullptr;
  }

  memcpy(&(returnParam->exif), &exif, sizeof(returnParam->exif));
  memcpy(&(returnParam->color_correction_transform),
         &color_correction_transform,
         sizeof(returnParam->color_correction_transform));
}

void ReturnParamP1::copyToServer(
    mtk::isphal::v1_0::ReturnParamP1* returnParam) {
  if (returnParam->tuning_data != nullptr) {
    tuning_data.p1_meta_buffer.copyTo(const_cast<mtk::isphal::Buffer&>(
        returnParam->tuning_data->p1_meta_buffer));
  }
}

/**
 * TuningParamDip
 */
TuningParamDip& TuningParamDip::operator=(
    const mtk::isphal::v1_0::TuningParamDip* tuningParam) {
  uint32_t idx;

  is_batch = tuningParam->is_batch;
  is_need_exif = tuningParam->is_need_exif;

  capture_mode = tuningParam->capture_mode;

  camsys_history = tuningParam->camsys_history;
  memcpy(&cam_info, &(tuningParam->cam_info), sizeof(cam_info));

  if (tuningParam->cam_info_3a != nullptr) {
    cam_info_3a = *(tuningParam->cam_info_3a);
    bCamInfo3AValid = true;
  }

  // Shading Table
  if (shading_table != nullptr && tuningParam->shading_table != nullptr) {
    std::copy(tuningParam->shading_table,
              (tuningParam->shading_table) + MAX_SHADING_TABLE_SIZE,
              shading_table);
    bShadingTableValid = true;
  }

  if (tuningParam->imgsys_info.size() <= MAX_TUNING_PARAM_DIP_IMGSYS_INFO_NUM) {
    std::copy(
        tuningParam->imgsys_info.begin(),
        tuningParam->imgsys_info.begin() + tuningParam->imgsys_info.size(),
        imgsys_info.begin());
    imgsys_info_size = tuningParam->imgsys_info.size();
  } else {
    IPC_LOGE("size mismatch, TuningParamDip imgsys_info, %d<%zu",
             MAX_TUNING_PARAM_DIP_IMGSYS_INFO_NUM,
             tuningParam->imgsys_info.size());
    assert(0);
  }

  // tuning_stat
  if (tuningParam->tuning_stat.size() > MAX_TUNING_PARAM_DIP_TUNING_STAT_NUM) {
    IPC_LOGE("size mismatch, TuningParamDip tuning_stat, %d<%zu",
             MAX_TUNING_PARAM_DIP_TUNING_STAT_NUM,
             tuningParam->tuning_stat.size());
    assert(0);
  }

  idx = 0;
  for (const mtk::isphal::IspTuningStatisticsP2* item :
       tuningParam->tuning_stat) {
    if (item != nullptr) {
      tuning_stat[idx] = item;
    }
    idx++;
  }
  tuning_stat_size = tuningParam->tuning_stat.size();

  return *this;
}

void TuningParamDip::copyTo(mtk::isphal::v1_0::TuningParamDip& tuningParam) {
  tuningParam.is_batch = is_batch;
  tuningParam.is_need_exif = is_need_exif;

  tuningParam.capture_mode = capture_mode;
  tuningParam.camsys_history = camsys_history;

  memcpy(&(tuningParam.cam_info), &cam_info, sizeof(tuningParam.cam_info));

  if (bCamInfo3AValid == true && tuningParam.cam_info_3a == nullptr) {
    // Link cam_info_3a
    tuningParam.cam_info_3a = &cam_info_3a;
  } else if (tuningParam.cam_info_3a != nullptr) {
    IPC_LOGE("cam_info_3a buffer already exist, cam_info_3a:%p",
             tuningParam.cam_info_3a);
  }

  if (bShadingTableValid == true && tuningParam.shading_table == nullptr) {
    // Link shading buffer
    tuningParam.shading_table = shading_table;
  } else if (tuningParam.shading_table != nullptr) {
    IPC_LOGE("shading table buffer already exist, shading_table:%p",
             tuningParam.shading_table);
  }

  // imgsys_info_size
  if (imgsys_info_size > 0) {
    tuningParam.imgsys_info.resize(imgsys_info_size);
    std::copy(imgsys_info.begin(), imgsys_info.begin() + imgsys_info_size,
              tuningParam.imgsys_info.begin());
  }

  // tuning_stat
  for (uint32_t i = 0; i < tuning_stat_size; i++) {
    if (tuningParam.tuning_stat[i] != nullptr) {
      tuning_stat[i].copyTo(const_cast<mtk::isphal::IspTuningStatisticsP2*>(
          tuningParam.tuning_stat[i]));
    } else {
      IPC_LOGE("TuningParamDip, tuning_stat, buffer(%d) is null", i);
    }
  }
}

uint32_t TuningParamDip::getTuningStatNum() {
  return tuning_stat_size;
}

/**
 * ReturnParamDip
 */
ReturnParamDip& ReturnParamDip::operator=(
    const mtk::isphal::v1_0::ReturnParamDip& returnParam) {
  uint32_t idx = 0;

  // tuning_data
  if (returnParam.tuning_data.size() > MAX_RETTURN_PARAM_DIP_TUNING_DATA_NUM) {
    IPC_LOGE("size mismatch, TuningParamDip tuning_stat, %d<%zu",
             MAX_RETTURN_PARAM_DIP_TUNING_DATA_NUM,
             returnParam.tuning_data.size());
    assert(0);
  }

  for (const mtk::isphal::IspTuningBufferP2* item : returnParam.tuning_data) {
    if (item != nullptr) {
      tuning_data[idx] = item;
    }
    idx++;
  }

  tuning_data_size = returnParam.tuning_data.size();
  return *this;
}

void ReturnParamDip::copyToClient(
    mtk::isphal::v1_0::ReturnParamDip* returnParam) {
  // tuning_data
  for (uint32_t i = 0; i < tuning_data_size; i++) {
    if (returnParam->tuning_data[i] != nullptr) {
      tuning_data[i].copyTo(const_cast<mtk::isphal::IspTuningBufferP2*>(
          returnParam->tuning_data[i]));
    } else {
      IPC_LOGE("ReturnParamDip, tuning_data, buffer(%d) is null", i);
    }
  }

  memcpy(&(returnParam->exif), &exif, sizeof(returnParam->exif));
  memcpy(&(returnParam->tone_map_curve), &tone_map_curve,
         sizeof(returnParam->tone_map_curve));
}

void ReturnParamDip::copyToServer(
    mtk::isphal::v1_0::ReturnParamDip* returnParam) {
  // tuning_data
  for (uint32_t i = 0; i < tuning_data_size; i++) {
    if (returnParam->tuning_data[i] != nullptr) {
      tuning_data[i].copyTo(const_cast<mtk::isphal::IspTuningBufferP2*>(
          returnParam->tuning_data[i]));
    } else {
      IPC_LOGE("ReturnParamDip, tuning_data, buffer(%d) is null", i);
    }
  }
}

/**
 * IspCtrl
 */
void IspCtrl::setForServer(mtk::isphal::v1_0::kISPCtrl_HalIsp_T ctrl,
                           intptr_t arg1,
                           uint32_t size1,
                           intptr_t arg2,
                           uint32_t size2) {
  eISPCtrl = ctrl;
  sizeArg1 = size1;
  sizeArg2 = size2;

  switch (ctrl) {
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_GetP2TuningInfo: {
      break;
    }
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_GetLCEGain: {
      break;
    }
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_GetAINRParam: {
      memcpy(arg1Buf, reinterpret_cast<void*>(arg1), size1);
      break;
    }
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_GetMaxRrzRatio: {
      *(reinterpret_cast<bool*>(arg1Buf)) = arg1;
      *(reinterpret_cast<bool*>(arg2Buf)) = arg2;
      break;
    }
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_SetDynamicBypass: {
      *(reinterpret_cast<bool*>(arg1Buf)) = arg1;
      break;
    }
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_SetDynamicCCM: {
      *(reinterpret_cast<bool*>(arg1Buf)) = arg1;
      break;
    }
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_GetDynamicCCM: {
      break;
    }
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_PutCCM: {
      *(reinterpret_cast<uint8_t*>(arg1Buf)) = arg1;
      memcpy(arg2Buf, reinterpret_cast<void*>(arg2), size2);
      break;
    }
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_GetCCM: {
      *(reinterpret_cast<uint8_t*>(arg1Buf)) = arg1;
      break;
    }
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_SetCCTOBCEnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_IsCCTOBCEnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_SetCCTBPCEnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_IsCCTBPCEnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_SetCCTDMEnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_IsCCTDMEnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_SetCCTLDNREnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_IsCCTLDNREnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_SetCCTCCMEnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_IsCCTCCMEnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_SetCCTYNREnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_IsCCTYNREnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_SetCCTGGMEnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_IsCCTGGMEnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_SetCCTEEEnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_IsCCTEEEnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_SetCCTCNREnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_IsCCTCNREnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_SetCCTCOLOREnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_IsCCTCOLOREnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_SetCCTLPCNREnable:
    case mtk::isphal::v1_0::kISPCtrl_HalIsp_IsCCTLPCNREnable:
    default:
      IPC_LOGE("unimplemented ctrl:%d", ctrl);
      assert(0);
      break;
  }
}

void IspCtrl::getFromServer(mtk::isphal::v1_0::kISPCtrl_HalIsp_T& ctrl,
                            intptr_t& arg1,
                            uint32_t& size1,
                            intptr_t& arg2,
                            uint32_t& size2) {}

void IspCtrl::getFromClient(mtk::isphal::v1_0::kISPCtrl_HalIsp_T& ctrl,
                            intptr_t& arg1,
                            uint32_t& size1,
                            intptr_t& arg2,
                            uint32_t& size2) {
  ctrl = this->eISPCtrl;
  size1 = this->sizeArg1;
  size2 = this->sizeArg2;
  arg1 = (intptr_t)(this->arg1Buf);
  arg2 = (intptr_t)(this->arg2Buf);
}

}  // namespace v2_0
}  // namespace isphal
}  // namespace ipc
}  // namespace mtk
