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

#include <ispblocks/SwBlockDCE.h>

#define LOG_TAG "SwBlockDCE"
#include <isphalimp/utils/Log.h>

namespace mtk {
namespace isphal {
namespace v1_0 {

SwBlockDCE::SwBlockDCE() : mtk::isphal::v1::SwBlock() {
}


int SwBlockDCE::config(const IspBlockConfig& cfg) {
    m_sensor_size = cfg.sensor_size;
    return 0;
}


int SwBlockDCE::get(TuningBuffer* tbuf) const {
    return 0;
}


int SwBlockDCE::apply(
        mtk::isphal::TuningBuffer* tbuf,
        IspBlockControl* ctrl) {
    // TODO(MTK): Choo invoke DCE algorithm

/*
    dip_a_reg_t* p = reinterpret_cast<dip_a_reg_t*>(tbuf->getData());
    p->DCE_D1A_DCE_TC_G1.Bits.DCE_TC_P1         = 0;
    p->DCE_D1A_DCE_TC_G1.Bits.DCE_TC_P2         = 0;
    p->DCE_D1A_DCE_TC_G2.Bits.DCE_TC_P3         = 0;
    p->DCE_D1A_DCE_TC_G2.Bits.DCE_TC_P4         = 0;
    p->DCE_D1A_DCE_TC_G3.Bits.DCE_TC_P5         = 0;
    p->DCE_D1A_DCE_TC_G3.Bits.DCE_TC_P6         = 0;
*/
    // TODO(MTK): Choo assign all registers

    return 0;
}

int SwBlockDCE::sendcmd(IspBlockCmd cmd,
        intptr_t arg1, intptr_t arg2,
        size_t arg1_size /* = sizeof(intptr_t) */,
        size_t arg2_size /* = sizeof(intptr_t) */) {
    switch (cmd) {
    case kCmdSetMtkAeInfo:
        break;
    default: break;
    }
    return -ENOTSUP;
}


};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk

