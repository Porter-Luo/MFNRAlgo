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

#ifndef AAA_ISP_FW_INTERPRETER_V4_LTM_INTERPRETER_LTM_INTERPRETER_H_
#define AAA_ISP_FW_INTERPRETER_V4_LTM_INTERPRETER_LTM_INTERPRETER_H_

#include <cpu_ltm_algo_ctrl.h>
#include <aaa_types.h>
#include <camsys/mtk_cam_metabuf.h>
#include <camera_custom_isp_nvram.h>
#include <camera_custom_nvram.h>

#define LTM_BLK_XNUM_MAX (12)
#define LTM_BLK_YNUM_MAX (9)
#define LTM_CURVE_BIN (33)
#define _33bin_ofs (LTM_BLK_XNUM_MAX * LTM_BLK_YNUM_MAX * (LTM_CURVE_BIN>>1))

namespace mtk {
namespace isphal {
namespace v1_0 {

/**
 * Get blk_num of LTMS which will be set by camsys driver.
 *  @width: input width of LTMS from camsys driver.
 *  @height: input height of LTMS from camsys driver.
 *  @blk_num_x: output LTMS block number x.
 *  @blk_num_y: output LTMS block number y.
 */
uint32_t getBLK_NUM(const uint32_t width,
                    const uint32_t height,
                    uint32_t* blk_num_x,
                    uint32_t* blk_num_y);

void pack_ltms2reg(bool rgbwm_en,
                   ltm_ltms_main_out* fw_output,
                   mtk_cam_uapi_regmap_raw_ltms* hw_reg,
                   mtk_cam_uapi_regmap_raw_ltms* hw_reg_w);

void pack_ltm2reg(bool rgbwm_en, bool hdr_en,
                  const uint32_t p2_ct,
                  const uint32_t p2_ct_w,
                  const int32_t ActWinXStart,
                  const int32_t ActWinXEnd,
                  const int32_t ActWinYStart,
                  const int32_t ActWinYEnd,
                  ltm_ltms_main_out* fw_output,
                  mtk_cam_uapi_regmap_raw_ltm* hw_rag_p1,
                  mtk_cam_uapi_regmap_raw_ltm* hw_reg_p2,
                  mtk_cam_uapi_regmap_raw_ltm* hw_rag_p1_w,
                  mtk_cam_uapi_regmap_raw_ltm* hw_reg_p2_w);

void transformAlgo2MAXDiv(uint32_t u4LTM_CLIP_TH,
                          uint32_t& u4ALPHA_BASE,
                          uint32_t& u4ALPHA_BASE_SHIFT_BIT);

}  // namespace v1_0
}  // namespace isphal
}  // namespace mtk
#endif  // AAA_ISP_FW_INTERPRETER_V4_LTM_INTERPRETER_LTM_INTERPRETER_H_
