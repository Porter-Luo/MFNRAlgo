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
#define LOG_TAG "LscMgrAsst"

#include "lsc_mtk/LscMgrAsst.h"

#include <memory>

#include "lsc_util/LscUtil.h"

using NSCam::TuningUtils::INdd;

/******************************************************************************
 *  ILscMgrAsst Public API (ISP Common)
 ******************************************************************************/
std::unique_ptr<ILscMgrAsst>
ILscMgrAsst::CreateInstance(const char* user_name) {
  LSC_LOG("user(%s)", user_name);
  return std::make_unique<LscMgrAsst>();
}

int32_t LscMgrAsst::DumpByNDD(NSCam::TuningUtils::eCategory ndd_category,
                              NSCam::TuningUtils::eModule module,
                              NSCam::TuningUtils::NddData& ndd_data,
                              void* buffer, int size) const {
  INdd* ndd = INdd::getInstance();
  if (ndd && ndd->is_enable_ndd()) {
    LSC_ASSERT(buffer != nullptr, "Input buffer is null!");
    ndd->submit_request(ndd_category,
                        module, ndd_data,
                        buffer, size);
  }

  return 0;
}

const uint8_t* LscMgrAsst::GetTsfsoBuffer(
    const mtk_cam_uapi_meta_raw_stats_0* stt_buf) const {
  if (stt_buf->tsf_stats.tsfo_r1_buf.size != MTK_CAM_UAPI_TSFSO_SIZE) {
    LSC_ERR("Invalid camsys statistic input. Force return.");
    return nullptr;
  }
  uint32_t buf_offset_r1 = stt_buf->tsf_stats.tsfo_r1_buf.offset;
  const uint8_t* ptr_r1 = reinterpret_cast<const uint8_t*>(stt_buf) +
                          buf_offset_r1 / sizeof(uint8_t);

  return ptr_r1;
}

/******************************************************************************
 *  LscMgrAsst Common Function
 ******************************************************************************/
int32_t LscMgrAsst::CheckSttBuffer(
                      const mtk_cam_uapi_meta_raw_stats_0* stt_buf) const {
  LSC_ASSERT(stt_buf, "Stt Buffer ptr is null !");
  LSC_ASSERT(stt_buf->tsf_stats.tsfo_r1_buf.size == MTK_CAM_UAPI_TSFSO_SIZE,
             "TSFSO Size check failed ! real(%u)/exp(%u)",
             (uint32_t)stt_buf->tsf_stats.tsfo_r1_buf.size,
             (uint32_t)MTK_CAM_UAPI_TSFSO_SIZE);
  return 0;
}

int32_t LscMgrAsst::CheckSepTsfsoInOut(const SepTsfsoInOut& in_out) const {
  LSC_ASSERT(in_out.p_tsfso_buf, "TSFSO_R1 ptr is null !");
  LSC_ASSERT(in_out.out_tsfso_r1.ptr, "TSFSO_R1 ptr is null !");
  LSC_ASSERT(in_out.out_tsfso_r2.ptr, "TSFSO_R2 ptr is null !");
  LSC_ASSERT(in_out.out_tsfso_r1.size == TSFSO_R1_SIZE,
             "TSFSO_R1 Size check failed ! real(%u)/exp(%u)",
             in_out.out_tsfso_r1.size, TSFSO_R1_SIZE);
  LSC_ASSERT(in_out.out_tsfso_r2.size == TSFSO_R2_SIZE,
             "TSFSO_R2 Size check failed ! real(%u)/exp(%u)",
             in_out.out_tsfso_r2.size, TSFSO_R2_SIZE);
  return 0;
}


/******************************************************************************
 *  ILscMgrAsst Public API (ISP Dependency)
 ******************************************************************************/
#if ((LSC_VER == ISP7) || (LSC_VER == ISP7S))
static const uint8_t* GetTsfsoBufferR2(
                      const mtk_cam_uapi_meta_raw_stats_0* stt_buf) {
  uint32_t buf_offset_r2 = stt_buf->tsf_stats.tsfo_r2_buf.offset;
  const uint8_t* ptr_r2 = reinterpret_cast<const uint8_t*>(stt_buf) +
                          buf_offset_r2 / sizeof(uint8_t);

  return ptr_r2;
}

int32_t LscMgrAsst::ProcessTsfInputInfo(const TSF_INPUT_INFO_T& info) const {
  CheckSttBuffer(info.stt_buf);

  const uint8_t* tsfso_ptr_r1 = GetTsfsoBuffer(info.stt_buf);
  const uint8_t* tsfso_ptr_r2 = GetTsfsoBufferR2(info.stt_buf);

  SepTsfsoInOut in_out = {
    .log_en = info.log_en,
    .p_tsfso_buf = tsfso_ptr_r1,
    .out_tsfso_r1 = info.out_tsfso_r1,
    .out_tsfso_r2 = info.out_tsfso_r2
  };
  CheckSepTsfsoInOut(in_out);

  SeparateTsfso(in_out);

  memcpy(info.out_tsfso_r2.ptr, tsfso_ptr_r2, TSFSO_R2_SIZE);

  return 0;
}

int32_t LscMgrAsst::SeparateTsfso(SepTsfsoInOut& in_out) const {
  CheckSepTsfsoInOut(in_out);

  memcpy(in_out.out_tsfso_r1.ptr, in_out.p_tsfso_buf, TSFSO_R1_SIZE);

  return 0;
}
#endif
