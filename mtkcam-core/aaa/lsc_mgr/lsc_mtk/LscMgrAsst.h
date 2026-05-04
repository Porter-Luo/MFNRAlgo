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
#ifndef AAA_LSC_MGR_LSC_MTK_LSCMGRASST_H_
#define AAA_LSC_MGR_LSC_MTK_LSCMGRASST_H_

#include "lsc_mtk/ILscMgrAsst.h"

/*******************************************************************************
 * LSC Manager Assistant
 *******************************************************************************/
class LscMgrAsst :public ILscMgrAsst {
 public:
  LscMgrAsst() {}
  virtual ~LscMgrAsst() = default;

  /*+++++++++++ ILscMgrAsst Public API +++++++++++*/
  virtual int32_t DumpByNDD(NSCam::TuningUtils::eCategory ndd_category,
                            NSCam::TuningUtils::eModule module,
                            NSCam::TuningUtils::NddData& ndd_data,
                            void* buffer, int size) const;

  // ISP Dependency
  virtual int32_t GetFromMappingInfo(const CAM_IDX_QRY_COMB_ISP7& mapping_info,
                                     TsfParam& target) const;
  virtual int32_t ProcessTsfInputInfo(const TSF_INPUT_INFO_T& info) const;
  virtual int32_t SeparateTsfso(SepTsfsoInOut& in_out) const;
  virtual const uint8_t* GetTsfsoBuffer(
      const mtk_cam_uapi_meta_raw_stats_0* in_out) const;
  /*----------- ILscMgrAsst Public API -----------*/

 private:
  /*+++++++++++ LscMgrAsst Common Function +++++++++++*/
  virtual int32_t CheckSttBuffer(
                    const mtk_cam_uapi_meta_raw_stats_0* stt_buf) const;
  virtual int32_t CheckSepTsfsoInOut(const SepTsfsoInOut& in_out) const;
};

#endif  // AAA_LSC_MGR_LSC_MTK_LSCMGRASST_H_
