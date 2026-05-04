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

#define LOG_TAG "Hal3ATest"

#include <common/include/Log.h>

#include "mtkcam-core/aaa/aaahal/include/public/aaa_hal/IHal3A.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_3A_FRAMEWORK);
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGMF("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

#define MY_ASSERT(x)                                                    \
  do {                                                                  \
    bool __x = (x);                                                     \
    if (!__x) {                                                         \
      MY_LOGE("[%s:%d] ASSERT FAILED: %s", __FUNCTION__, __LINE__, #x); \
    }                                                                   \
  } while (0);

using mtk::hal3a::kAFNormal;
using mtk::hal3a::kAFTrigger;
using mtk::hal3a::kCapture;
using mtk::hal3a::kFlashTouchBack;
using mtk::hal3a::kFlashTouchFront;
using mtk::hal3a::kPostCapture;
using mtk::hal3a::kPreCapture;
using mtk::hal3a::kPreview;
using mtk::hal3a::kTouch;
using mtk::hal3a::Mtk3AScenario;
using mtk::hal3a::Mtk3AActiveItem::kAE;
using mtk::hal3a::Mtk3AActiveItem::kAF;
using mtk::hal3a::Mtk3AActiveItem::kAWB;
using mtk::hal3a::Mtk3AActiveItem::kFlash;
using mtk::hal3a::Mtk3AActiveItem::kFlicker;
using mtk::hal3a::Mtk3AActiveItem::kShading;
using mtk::hal3a::v1_0::mtk_3a_config;
using mtk::hal3a::v1_0::mtk_3a_ext_request;
using mtk::hal3a::v1_0::mtk_3a_ext_result;
using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_3a_request;
using mtk::hal3a::v1_0::mtk_3a_result;
using mtk::hal3a::v1_0::mtk_3a_start;
using mtk::hal3a::v1_0::mtk_3a_stop;

const Mtk3AScenario scenario_arr[] = {kPreview,     kCapture, kPreCapture,
                                      kPostCapture, kTouch,   kAFNormal,
                                      kAFTrigger};

const auto scenario_size = sizeof(scenario_arr) / sizeof(Mtk3AScenario);

/*******************************************************************************
 *  Main Function
 ********************************************************************************/
int main(int argc, char* argv[]) {
  auto ret = 0;

  mtk_3a_result result_arr[sizeof(scenario_arr) / sizeof(Mtk3AScenario)] = {};

  mtk_3a_config config = {};
  mtk_3a_start start = {};
  mtk_3a_stop stop = {};

  mtk::hal3a::IHal3A* hal3_0 = mtk::hal3a::IHal3A::GetInstance(0);
  mtk::hal3a::IHal3A* hal3_1 = mtk::hal3a::IHal3A::GetInstance(1);

  config.sensor_idx = 0;
  config.sensor_dev = 1;
  hal3_0->Config(config);
  hal3_0->Start(start);

  MY_LOGI("[%s:%d] sizeof(scenario_arr): %d", __FUNCTION__, __LINE__,
          scenario_size);
  // Do calculation with each scenario
  for (auto i = 0; i < scenario_size; i++) {
    mtk_3a_param param = {};
    mtk_3a_request request = {};
    mtk_3a_result result = {};

    request.scenario = scenario_arr[i];
    uint32_t active_items_all =
        (kAE | kAWB | kAF | kFlash | kFlicker | kShading);
    request.active_items = active_items_all;

    param.request_id = i;
    hal3_0->SetParam(param);
    hal3_0->DoCalculation(request);
    hal3_0->GetResult(&result);
    result_arr[i] = result;
  }

  // Check result of each scenario
  for (auto i = 0; i < scenario_size; i++) {
    MY_LOGI("[%s:%d] ae_state(%d), awb_state(%d), af_state(%d)", __FUNCTION__,
            __LINE__, result_arr[i].ae_result.ae_state,
            result_arr[i].awb_result.awb_state,
            result_arr[i].af_result.af_state);

    switch (scenario_arr[i]) {
      case kPreview: {
        MY_ASSERT(result_arr[i].ae_result.ae_state ==
                  MTK_CONTROL_AE_STATE_SEARCHING);
        MY_ASSERT(result_arr[i].awb_result.awb_state ==
                  MTK_CONTROL_AWB_STATE_SEARCHING);
      } break;
      case kCapture: {
        MY_ASSERT(result_arr[i].ae_result.ae_state ==
                  MTK_CONTROL_AE_STATE_CONVERGED);
        MY_ASSERT(result_arr[i].awb_result.awb_state ==
                  MTK_CONTROL_AWB_STATE_CONVERGED);
      } break;
      case kPreCapture: {
        MY_ASSERT(result_arr[i].ae_result.ae_state ==
                  MTK_CONTROL_AE_STATE_PRECAPTURE);
        MY_ASSERT(result_arr[i].awb_result.awb_state ==
                  MTK_CONTROL_AWB_STATE_CONVERGED);
      } break;
      case kPostCapture: {
        MY_ASSERT(result_arr[i].ae_result.ae_state ==
                  MTK_CONTROL_AE_STATE_CONVERGED);
      } break;
      case kTouch: {
        MY_ASSERT(result_arr[i].af_result.af_state ==
                  MTK_CONTROL_AF_STATE_FOCUSED_LOCKED);
      } break;
      case kAFNormal: {
        MY_ASSERT(result_arr[i].af_result.af_state ==
                  MTK_CONTROL_AF_STATE_PASSIVE_FOCUSED);
      } break;
      case kAFTrigger: {
        MY_ASSERT(result_arr[i].af_result.af_state ==
                  MTK_CONTROL_AF_STATE_ACTIVE_SCAN);
      } break;
      default:
        break;
    }
  }

  hal3_0->Stop(stop);

  return ret;
}
