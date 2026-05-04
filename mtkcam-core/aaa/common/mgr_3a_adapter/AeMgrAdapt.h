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
#ifndef AAA_COMMON_MGR_3A_ADAPTER_AEMGRADAPT_H_
#define AAA_COMMON_MGR_3A_ADAPTER_AEMGRADAPT_H_

/* for AI-Shutter */
#include <hardware/libcamera_3a/libcommon_lib/lib3a.feature/aaa_feature/include/feature_ctrl_if.h>
#include <mtkcam-interfaces/thirdparty/mtk/mtk_feature_type.h>
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <vector>
#include <memory>
#include <string>
#include <utility>
#include "mtkcam-interfaces/custom/aaa/aaa/ae/cus_ae_flow/custom_ae_flow_if.h"
#include "mtkcam-core/aaa/aaahal/include/Mgr3AParam.h"
#include "custom/common/hal/inc/camera_custom_ae.h"

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#define AE_property_get_int32(key, default_value) \
  NSCam::Utils::Properties::property_get_int32(key, default_value)

// using namespace mtk::hal3a;
// using namespace std;
using NSCam::IMetadata;
using NSCam::Type2Type;
using mtk::hal3a::mgr3a::AeInfo;
using mtk::hal3a::mgr3a::Mgr3AParam;
using mtk::hal3a::v1_0::mtk_me_buf_info;
using mtk::hal3a::v1_0::mtk_me_result;
using mtk::hal3a::v1_0::mtk_3a_config;
using mtk::hal3a::v1_0::mtk_3a_init;
using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_3a_request;
using mtk::hal3a::v1_0::mtk_3a_start;
using mtk::hal3a::v1_0::mtk_3a_stop;
using mtk::hal3a::v1_0::mtk_3a_uninit;
using mtk::hal3a::v1_0::mtk_result_event;

// for SendAEAdaptCtrl
typedef enum {
  AEAdaptCtrl_doPrepareCapAE,
} eAEAdaptCtrl;

typedef struct ae_adapt_Unit {
    int type;
    void *data;
    int size;
} ae_adapt_Unit;

typedef struct ae_adapt_Group {
    int number;
    ae_adapt_Unit *units;
} ae_adapt_Group;

class AeMgrAdapt {
 public:
  AeMgrAdapt() {}
  ~AeMgrAdapt() {}

  static int32_t GetStaticInfo(const uint32_t idx, ae_static_info& static_info);
  static int32_t Init(const mtk_3a_init& init,
                      const Mgr3AParam& mgr_param,
                      AeInfo* const info_out);
  static int32_t PrepareConfigInfo(const mtk_3a_config& config,
                                   const Mgr3AParam& mgr_param,
                                   AeInfo* const info_out);
  static int32_t Config(const mtk_3a_config& config,
                        const Mgr3AParam& mgr_param,
                        AeInfo* const info_out);
  static void ReadFeatureDB(const Mgr3AParam& mgr_param,
                            MVOID* pFeatureDB);
  static int32_t LightWeightReConfig(const mtk_3a_config& config,
                        const Mgr3AParam& mgr_param,
                        AeInfo* const info_out);
  static int32_t Pause(const Mgr3AParam& mgr_param);
  static int32_t Resume(const Mgr3AParam& mgr_param);
  static int32_t Start(const mtk_3a_start& start,
                       const Mgr3AParam& mgr_param,
                       AeInfo* const info_out);
  static int32_t GetInitSetting(const mtk_3a_config& config,
                       const Mgr3AParam& mgr_param,
                       AeInfo* const info_out);
  static int32_t SetParams(const mtk_3a_param& param,
                           const Mgr3AParam& mgr_param,
                           AeInfo* const info_out);
  static int32_t Calculate(const mtk_3a_request& request,
                           const Mgr3AParam& mgr_param,
                           AeInfo* const info_out);
  static void handleFlashAE(const mtk_3a_request& request,
                            const Mgr3AParam& mgr_param,
                            AeInfo* const info_out);
  static int32_t ParseAEResult(std::vector<uint8_t>* const ae_output,
                            AE_RESULT_T* pAEResult, int64_t req_id);
  static int32_t CheckAEResult(std::vector<uint8_t>* const ae_output,
                            int64_t req_id);
  static int32_t GetInfo(const Mgr3AParam& mgr_param,
                         const mtk_result_event& mgr_event,
                         ae_output_ctrl* const out);
  static int32_t PrepareCaptureParams(const Mgr3AParam& mgr_param,
                                      int32_t* ae_output);
  static int32_t Stop(const mtk_3a_stop& stop,
                      const Mgr3AParam& mgr_param,
                      AeInfo* const info_out);
  static int32_t Uninit(const mtk_3a_uninit& uninit,
                        const Mgr3AParam& mgr_param,
                        AeInfo* const info_out);
  static int32_t FastSwitchTransform(const mtk_3a_param& param,
                                     const Mgr3AParam& mgr_param,
                                     AeInfo* const info_out,
                                     ae_output_ctrl* const out);
  static int32_t PrepareCalcBuffer(const Mgr3AParam& mgr_param,
                                   AeInfo* const info_out);
  static int32_t NotifyEventDue(const Mgr3AParam& mgr_param,
                                const uint64_t request_id);
  static int32_t GetCapPline(const mtk_3a_config& config,
                             const Mgr3AParam& mgr_param,
                             ae_pline_anchor_table* cap_pline);
  static void parseMeData(MINTPTR pSrc, MINTPTR pDst);
  static int32_t UpdateAISMotion(const Mgr3AParam& mgr_param,
                                 MINTPTR iArg1, MINTPTR iArg2);
  static int32_t UpdateOTMotion(int32_t idx, MINTPTR iArg1);
  static int32_t GetSensorModeInfo(const Mgr3AParam& mgr_param,
                        mtk::hal3a::SensorInitialDynamicInfo& InitialInfo,
                                   MINTPTR sensor_mode, MINTPTR bIsConfig,
                                   MINTPTR sSensorModeInfo);
  static int32_t SetCusInitParam(const mtk_3a_init& init,
                                 const Mgr3AParam& mgr_param);
  static int32_t SetCusPerframeParam(const mtk_3a_param& param,
                                     const Mgr3AParam& mgr_param);
  static int32_t SetCusInitSettingParam(const mtk_3a_config& config,
                                        const Mgr3AParam& mgr_param);
  static int32_t SetCusStartParam(const mtk_3a_config& config,
                                  const Mgr3AParam& mgr_param);
  static int32_t SetCusRequest(const mtk_3a_request& request,
                               const Mgr3AParam& mgr_param);
  static int32_t GetCusResult(const Mgr3AParam& mgr_param,
                              std::vector<uint8_t>* const ae_output);
  static int32_t SetCusStopParam(const mtk_3a_stop& stop,
                                 const Mgr3AParam& mgr_param);
  static int32_t SetCusUninitParam(const mtk_3a_uninit& uninit,
                                   const Mgr3AParam& mgr_param);
  static int32_t SetCusPauseParam(const Mgr3AParam& mgr_param);
  static int32_t SetCusResumeParam(const Mgr3AParam& mgr_param);
  static int32_t SendAEAdaptCtrl(eAEAdaptCtrl ctrl_enum,
                                 void* ctrl_in, int size_in,
                                 void* ctrl_out, int size_out);
  static int32_t PostConfig(const mtk_3a_param& param,
                            const Mgr3AParam& mgr_param,
                            AeInfo* const info_out);

 private:
  static int32_t m_i4AELogLevel;
  static bool m_bgetAlgoDebugInfo_en;
  static FeatureUtil_Helper m_FeatureHelper[20];
  // AeMgrAdaptCustom m_pAeMgrAdaptCustom;。
};

#endif  // AAA_COMMON_MGR_3A_ADAPTER_AEMGRADAPT_H_
