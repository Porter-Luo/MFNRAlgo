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
#define LOG_TAG "LscMgrAsstISP7sp"

#include "lsc_mtk/LscMgrAsst.h"

#include "lsc_util/LscUtil.h"
#include "ShadingTblTransform.h"

/******************************************************************************
 * Private Function (ISP Dependency)
 ******************************************************************************/
static int32_t SeparateTsfsoCore(SepTsfsoInOut& in_out,
                                 LSC_SEP_TSFSO_STRUCT& algo_in_out) {
  algo_in_out.en_log = in_out.log_en;
  algo_in_out.tsfso_width = TSFS_BLOCK_WIDTH;
  algo_in_out.tsfso_height = TSFS_BLOCK_HEIGHT;
  algo_in_out.in_tsfso_size = MTK_CAM_UAPI_TSFSO_SIZE;
  algo_in_out.p_in_tsfso = reinterpret_cast<const int*>(in_out.p_tsfso_buf);
  algo_in_out.out_r1_size = TSFSO_R1_SIZE;
  algo_in_out.p_out_tsfso_r1 = reinterpret_cast<int*>(in_out.out_tsfso_r1.ptr);
  algo_in_out.out_r2_size = TSFSO_R2_SIZE;
  algo_in_out.p_out_tsfso_r2 = reinterpret_cast<int*>(in_out.out_tsfso_r2.ptr);

  LSC_RESULT sep_ret = shading_sep_tsfso(&algo_in_out);

  if (sep_ret != S_LSC_CONVERT_OK) {
    LSC_ASSERT(!(sep_ret == E_LSC_CONVERT_BITS_OVERFLOW),
        "[shading_sep_tsfso] E_LSC_CONVERT_BITS_OVERFLOW(%d)", sep_ret);
    LSC_ASSERT(!(sep_ret == E_LSC_CONVERT_WRONG_INPUT),
        "[shading_sep_tsfso] E_LSC_CONVERT_WRONG_INPUT(%d)", sep_ret);
    LSC_ASSERT(!(sep_ret == E_LSC_CONVERT_OUT_OF_WORKING_MEM),
        "[shading_sep_tsfso] E_LSC_CONVERT_OUT_OF_WORKING_MEM(%d)", sep_ret);
    LSC_ASSERT(false, "[shading_sep_tsfso] Unknown error(%d)", sep_ret);
  }

  return 0;
}

/******************************************************************************
 *  ILscMgrAsst Public API (ISP Dependency)
 ******************************************************************************/
int32_t LscMgrAsst::GetFromMappingInfo(
                          const CAM_IDX_QRY_COMB_ISP7& mapping_info,
                          TsfParam& target) const {
  target.isTripod = (mapping_info.eTripod[0] == ETripod_Yes);
  target.lvIdx = (int32_t)mapping_info.eLV[0];
  target.ctIdx = (int32_t)mapping_info.eCT[0];

  return 0;
}

int32_t LscMgrAsst::ProcessTsfInputInfo(const TSF_INPUT_INFO_T& info) const {
  CheckSttBuffer(info.stt_buf);

  // After ISP7SP, tsfo r2 merge into r1 buffer
  const uint8_t* tsfso_ptr = GetTsfsoBuffer(info.stt_buf);

  SepTsfsoInOut in_out = {
    .log_en = info.log_en,
    .p_tsfso_buf = tsfso_ptr,
    .out_tsfso_r1 = info.out_tsfso_r1,
    .out_tsfso_r2 = info.out_tsfso_r2
  };
  CheckSepTsfsoInOut(in_out);

  LSC_SEP_TSFSO_STRUCT algo_in_out = {};
  SeparateTsfsoCore(in_out, algo_in_out);

  DumpByNDD(info.ndd_category,
      NSCam::TuningUtils::eModule::kFW_TSF_TSFSOSEP_OUTINFO,
      info.ndd_data, &algo_in_out, sizeof(algo_in_out));

  return 0;
}

int32_t LscMgrAsst::SeparateTsfso(SepTsfsoInOut& in_out) const {
  CheckSepTsfsoInOut(in_out);

  LSC_SEP_TSFSO_STRUCT algo_in_out = {};
  SeparateTsfsoCore(in_out, algo_in_out);

  in_out.is_r2_valid = true;

  return 0;
}
