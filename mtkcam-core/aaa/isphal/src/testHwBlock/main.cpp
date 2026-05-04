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

#include <ispblocks/HwBlockOBC.h>
#include <regs/cam_reg.h>
#include <regs/dip_reg.h>

#include <errno.h>  // EINVAL
#include <cstdlib>
#include <cstring>  // std::memcmp
#include <ctime>
#include <functional>
#include <iostream>
#include <memory>
#include <type_traits>
#include <vector>

template <class StructType>
int testHwBlockOBC();

std::vector<std::function<int()> > test_cases = {
    testHwBlockOBC<v1_0::cam_obc_r1>, testHwBlockOBC<v1_0::cam_obc_r2>};

int main(int argc, char** argv) {
  std::srand(std::time(nullptr));

  int result = 0;
  for (auto&& el : test_cases)
    result |= el();

  if (result != 0) {
    cout << "[FAILED]" << endl;
  } else {
    cout << "[SUCCEED]" << endl;
  }

  return 0;
}

//
// HwBlockOBC
//
template <class StructType>
int testHwBlockOBC() {
  OOXX using HwBlockType = typename v1_0::HwBlockOBC<StructType>;

  int result = 0;
  auto golden_reg = std::make_shared<StructType>();
  auto hwblk_obc = std::make_shared<HwBlockType>();

  v1_0::IspBlockControl isp_ctrl = {};
  TuningBuffer tbuf(
      TuningBuffer::toCount(sizeof(typename HwBlockType::BaseType)));

  // generate random value
  golden_reg->OBC_CTL.Raw = std::rand();
  golden_reg->OBC_DBS.Raw = std::rand();
  golden_reg->OBC_GRAY_BLD_0.Raw = std::rand();
  golden_reg->OBC_GRAY_BLD_1.Raw = std::rand();
  golden_reg->OBC_GRAY_BLD_2.Raw = std::rand();
  golden_reg->OBC_BIAS_LUT_R0.Raw = std::rand();
  golden_reg->OBC_BIAS_LUT_R1.Raw = std::rand();
  golden_reg->OBC_BIAS_LUT_R2.Raw = std::rand();
  golden_reg->OBC_BIAS_LUT_R3.Raw = std::rand();
  golden_reg->OBC_BIAS_LUT_G0.Raw = std::rand();
  golden_reg->OBC_BIAS_LUT_G1.Raw = std::rand();
  golden_reg->OBC_BIAS_LUT_G2.Raw = std::rand();
  golden_reg->OBC_BIAS_LUT_G3.Raw = std::rand();
  golden_reg->OBC_BIAS_LUT_B0.Raw = std::rand();
  golden_reg->OBC_BIAS_LUT_B1.Raw = std::rand();
  golden_reg->OBC_BIAS_LUT_B2.Raw = std::rand();
  golden_reg->OBC_BIAS_LUT_B3.Raw = std::rand();
  golden_reg->OBC_WBG_RB.Raw = std::rand();
  golden_reg->OBC_WBG_G.Raw = std::rand();
  golden_reg->OBC_WBIG_RB.Raw = std::rand();
  golden_reg->OBC_WBIG_G.Raw = std::rand();
  golden_reg->OBC_OBG_RB.Raw = std::rand();
  golden_reg->OBC_OBG_G.Raw = std::rand();
  golden_reg->OBC_OFFSET_R.Raw = std::rand();
  golden_reg->OBC_OFFSET_GR.Raw = std::rand();
  golden_reg->OBC_OFFSET_GB.Raw = std::rand();
  golden_reg->OBC_OFFSET_B.Raw = std::rand();
  golden_reg->OBC_HDR.Raw = std::rand();

  // copy data to TuningBuffer
  tbuf.setChunk(HwBlockType::kRegisterIndex, HwBlockType::kRegisterCount,
                reinterpret_cast<const uint32_t*>(golden_reg.get()));

  // apply
  result = hwblk_obc->apply(&tbuf, &isp_ctrl);
  if (result != 0) {
    cout << "error: HwBlockOBC::apply returns fail code " << result << endl;
    return result;
  }

  // check the regster data
  if (std::is_same<v1_0::cam_obc_r1, StructType>::value) {
    auto p_data = reinterpret_cast<const cam_reg_t*>(tbuf.getData());
    result = std::memcmp((const void*)&p_data->OBC_R1_OBC_CTL.Raw,
                         reinterpret_cast<void*>(golden_reg.get()),
                         sizeof(v1_0::cam_obc_r1));
  } else if (std::is_same<v1_0::cam_obc_r2, StructType>::value) {
    auto p_data = reinterpret_cast<const cam_reg_t*>(tbuf.getData());
    result = std::memcmp((const void*)&p_data->OBC_R2_OBC_CTL.Raw,
                         reinterpret_cast<void*>(golden_reg.get()),
                         sizeof(v1_0::cam_obc_r2));
  } else {
    cout << "error: unsupported test case." << endl;
    return -EINVAL;
  }

  if (result != 0) {
    cout << "error: validated TuningBuffer data was not as expected one."
         << endl;
    return result;
  }

  return result;
}
