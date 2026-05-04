/********************************************************************************************
 *     LEGAL DISCLAIMER
 *     Copyright [2020] <MediaTek>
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
#define LOG_TAG "TsfInputStat"

#include "lsc_mtk/TsfInputStat.h"

#include <memory>

#include "lsc_util/LscUtil.h"
#include "ShadingTblTransform.h"

static_assert(TSFSO_R1_SIZE == (TSFS_BLOCK_WIDTH * TSFS_BLOCK_HEIGHT * 3 * 4),
    "TSFSO size check fail !");

bool TSF_INPUT_STAT_T::put(const TSF_INPUT_INFO_T& info,
    const std::unique_ptr<ILscMgrAsst>& lsc_asst) {
  bool fgRet = true;

  if (info.is_sw_tsfs) {
    LSC_ASSERT(info.out_tsfso_r1.size == TSFSO_R1_SIZE,
               "TSFSO_R1 Size check failed ! real(%u)/exp(%u)",
               info.out_tsfso_r1.size, TSFSO_R1_SIZE);
    LSC_ASSERT(info.out_tsfso_r2.size == TSFSO_R2_SIZE,
               "TSFSO_R2 Size check failed ! real(%u)/exp(%u)",
               info.out_tsfso_r2.size, TSFSO_R2_SIZE);
    void* dst = memcpy(vecStatR1.data(), info.out_tsfso_r1.ptr, TSFSO_R1_SIZE);
    dst = memcpy(vecStatR2.data(), info.out_tsfso_r2.ptr, TSFSO_R2_SIZE);
  } else {
    info.out_tsfso_r1 = { .ptr = vecStatR1.data(),
                          .size = (uint32_t)vecStatR1.size() };
    info.out_tsfso_r2 = { .ptr = vecStatR2.data(),
                          .size = (uint32_t)vecStatR2.size() };
    lsc_asst->ProcessTsfInputInfo(info);
  }

  // Set data
  u4FrmId = info.u4FrmId;
  stt_id = info.driver_frame_id;
  rTsf3AInfo = info.rTsf3AInfo;
  if (info.oisPositionX) {
    oisPositionX = *(info.oisPositionX);
  }
  if (info.oisPositionY) {
    oisPositionY = *(info.oisPositionY);
  }
  featureMode = (E_TSF_CMD_HQC == info.eCmd) ? MTK_FEATURE_SHAD_CAPTURE
                                                : MTK_FEATURE_SHAD_PREVIEW;
  lsc_asst->GetFromMappingInfo(info.mapping_info, param);

  return fgRet;
}
