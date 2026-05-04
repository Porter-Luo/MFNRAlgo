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


// public headers
#include <mtkcam-interfaces/isphal/Buffer.h>
#include <isphal/utils/ImageBuffer.h>
#include <isphal/utils/ImageFormats.h>
#include <mtkcam-interfaces/isphal/Predefines.h>
#include <isphal/utils/PropertyStrings.h>
#include <isphal/utils/Size.h>
#include <isphal/utils/VersionInfo.h>

// private headers
#include <isphalimp/utils/BaseObject.h>
#define LOG_TAG "test_tuningcontrolflow"
#include <isphalimp/utils/Log.h>
#include <Log_util.h>
#include <isphalimp/utils/Properties.h>
#include <isphalimp/utils/TuningBuffer.h>
#include <TuningControlFlow.h>

// stl
#include <array>    // std::array
#include <cstddef>  // offsetof
#include <cstdint>  // uint64_t
#include <cstdio>
#include <cstdlib>  // std::rand
#include <cstring>  // ::memcmp
#include <ctime>    // std::time
#include <iostream>
#include <memory>
#include <string>    // std::string
#include <typeinfo>  // std::type_info

#define LOGD HAL_LLD1
#define LOGE HAL_LLE1
inline void newline() {
  LOGD("");
}

// using namespace std;

int test_TuningControlFlow();

/* main program */
int main(int argc, char** argv) {
  std::srand(std::time(nullptr));  // update random seed

  int result = 0;
  LOGD("[  Test TuningControlFlow  ]");
  result |= test_TuningControlFlow();
  newline();

  // ------------------------------------------------------------------------
  // Result
  // ------------------------------------------------------------------------
  if (result == 0) {
    std::cout << "[PASS]" << endl;
  } else {
    std::cout << "[FAILED]" << endl;
  }
  std::cout << endl;
  return 0;
}

int test_TuningControlFlow() {
  int result = 0;
  {  // test TuningControlFlow::config
    mtk::isphal::v1::TuningControlFlow tcf(mtk::isphal::v1_0::kIspPipe_Pass1);
    mtk::isphal::v1_0::IspBlockConfig isp_cfg = {};

    tcf.config(isp_cfg);
  }
  {  // test TuningControlFlow::perframe
    mtk::isphal::TuningBuffer tbuf(
        mtk::isphal::TuningBuffer::toCount(sizeof(cam_reg_t)),
        typeid(cam_reg_t));
    mtk::isphal::v1::TuningControlFlow tcf(mtk::isphal::v1_0::kIspPipe_Pass1);
    mtk::isphal::v1_0::IspBlockControl isp_ctrl = {};

    tcf.perframe(&tbuf, &isp_ctrl);
  }
  return result;
}
