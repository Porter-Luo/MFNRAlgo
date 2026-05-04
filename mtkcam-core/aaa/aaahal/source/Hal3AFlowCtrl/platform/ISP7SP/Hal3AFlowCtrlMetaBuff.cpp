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
 * THAT THE SOFTWAREm_info_list_size/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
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
#define LOG_TAG "Hal3AFlowCtrl_v1.0"

// aaa folder
#include <common/include/3a_hal_log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <common/include/Property.h>

#include <include/ICamSysSettingStorage.h>

// trace
#include <aaa_trace.h>

#include <IHal3AFlowCtrlImp.h>

// std lib
#include <semaphore.h>
#include <functional>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>


namespace mtk {
namespace hal3a {

void Hal3ANode::setMetaBufferLayout(
  mtk_hal3a_setting& hal3a_setting, const mtk_3a_param& param) {
  mtk_cam_uapi_meta_raw_stats_cfg *meta_buf =
    reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      hal3a_setting.raw_meta_va);
#if (CAM3_CAC_DISABLE != 1)
  // CAC table size
  meta_buf->cac_param.caci_buf.size = hal3a_setting.cac_info.caci_table_size;
  // CAC/PDE table offset
  if (param.sensor_rgbw_mode == MTK_SENSOR_RGBW_DUAL) {
    meta_buf->cac_param.caci_buf.offset =
      sizeof(mtk_cam_uapi_meta_raw_stats_rgbw_cfg);
    hal3a_setting.pde_info.pdi_table_offset =
      sizeof(mtk_cam_uapi_meta_raw_stats_rgbw_cfg) +
      hal3a_setting.cac_info.caci_table_size;
  } else {
    meta_buf->cac_param.caci_buf.offset =
      sizeof(mtk_cam_uapi_meta_raw_stats_cfg);
    hal3a_setting.pde_info.pdi_table_offset =
      sizeof(mtk_cam_uapi_meta_raw_stats_cfg) +
      hal3a_setting.cac_info.caci_table_size;
  }
  HAL_LLSD2_IF(m_debug_log, "table size/offset: CAC(%u/%u), PD(%u/%u)",
               meta_buf->cac_param.caci_buf.size,
               meta_buf->cac_param.caci_buf.offset,
               hal3a_setting.pde_info.pdi_table_size,
               hal3a_setting.pde_info.pdi_table_offset);
#endif
}

}  // namespace hal3a
}  // namespace mtk
