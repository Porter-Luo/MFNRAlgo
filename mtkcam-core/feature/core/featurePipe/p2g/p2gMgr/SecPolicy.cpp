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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#include "p2gMgr/SecPolicy.h"
#include "mtkcam-core/hw/imgstream/IImgStream.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "SecPolicy"
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

SecPolicy::SecPolicy() {
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.p2g.secure.loglevel", 0);
  initPolicy();
}

void SecPolicy::initPolicy() {
  MUINT32 ispVersion = 0;
  NSImgStream::IImgStream::queryImgsysInfo(
    NSImgStream::IMG_SYS_INFO_DIPVERSION, ispVersion);

  if (ispVersion == NSImgStream::IMG_DIP_HW_VERSION_71) {
    mPolicyTable = create71();
  } else if (ispVersion == NSImgStream::IMG_DIP_HW_VERSION_7S) {
    mPolicyTable = create7s();
  } else if (ispVersion == NSImgStream::IMG_DIP_HW_VERSION_7SP) {
    mPolicyTable = create7sp();
  } else {
    MY_LOGF("sec: !!fatal: no ISP(0x%x) Policy Table", ispVersion);
  }

  if (mLogLevel) {
    printTable();
  }
}

SecPolicy::SecTable SecPolicy::create71() {
  SecTable table = {
  { PoolEnum::Full, true },
  { PoolEnum::WMP_F1, true },
  { PoolEnum::WMP_ME, true },

  { PoolEnum::P1_F0, true },
  { PoolEnum::P1_F1, true },

  { PoolEnum::Odt_P1_F0, true },
  { PoolEnum::Odt_P1_F1, true },
  { PoolEnum::Odt_P1_ME, true },

  { PoolEnum::Odt_WMP_F0, true },
  { PoolEnum::Odt_WMP_F1, true },
  { PoolEnum::Odt_WMP_ME, true },

  { PoolEnum::FWME_FST, false },
  { PoolEnum::MM_FST, false },
  { PoolEnum::MM_MIL, false },

  { PoolEnum::ME_GYRO, false },
  { PoolEnum::ME_IN, true },

  { PoolEnum::ME_MV0, false },
  { PoolEnum::ME_MV1, false },

  { PoolEnum::ME_CONF, false },
  { PoolEnum::ME_MMAP, false },

  { PoolEnum::ME_FST, false },
  { PoolEnum::ME_FMB0, false },
  { PoolEnum::ME_FMB1, false },

  { PoolEnum::IDI, true },
  { PoolEnum::WT0, false },
  { PoolEnum::WT1, false },
  { PoolEnum::TNR_SO, false },
  { PoolEnum::F0DS_WPEO, true },
  { PoolEnum::IMG4O_F0, true },
  { PoolEnum::IMG4O_F1, true },
  { PoolEnum::IMG2O_INK, false },
  { PoolEnum::WPEO, true },
  { PoolEnum::F0_MASKO, false },
  { PoolEnum::IMG3O_FN, true },
  { PoolEnum::TNRMO_FN, false },
  { PoolEnum::VBI_FN, true },

  { PoolEnum::DIP_STT, false },
  { PoolEnum::TRAW_STT, false },
  { PoolEnum::WPE_STT, false },

  { PoolEnum::DIP_TUN, false },
  { PoolEnum::PQDIP_TUN, false },
  { PoolEnum::ME_TUN, false },
  { PoolEnum::TRAW_TUN, false },
  { PoolEnum::WPE_TUN, false },

  { PoolEnum::SW_HIST, false },
  };
  return table;
}

SecPolicy::SecTable SecPolicy::create7s() {
  SecTable table = {
  { PoolEnum::Full, true },
  { PoolEnum::WMP_F1, true },
  { PoolEnum::WMP_ME, true },

  { PoolEnum::P1_F0, true },
  { PoolEnum::P1_F1, true },

  { PoolEnum::Odt_P1_F0, true },
  { PoolEnum::Odt_P1_F1, true },
  { PoolEnum::Odt_P1_ME, true },
  { PoolEnum::Odt_P1_ME_PREV, true },

  { PoolEnum::Odt_WMP_F0, true },
  { PoolEnum::Odt_WMP_F1, true },
  { PoolEnum::Odt_WMP_ME, true },

  { PoolEnum::FWME_FST, false },
  { PoolEnum::MM_FST, false },
  { PoolEnum::MM_MIL, false },

  { PoolEnum::ME_GYRO, false },
  { PoolEnum::ME_IN, true },

  { PoolEnum::ME_MV0, false },
  { PoolEnum::ME_MV1, false },

  { PoolEnum::ME_CONF, false },
  { PoolEnum::ME_MMAP, false },

  { PoolEnum::ME_FST, false },
  { PoolEnum::ME_FMB0, false },
  { PoolEnum::ME_FMB1, false },

  { PoolEnum::IDI, true },
  { PoolEnum::WT0, false },
  { PoolEnum::WT1, false },
  { PoolEnum::TNR_SO, false },
  { PoolEnum::F0DS_WPEO, true },
  { PoolEnum::IMG4O_F0, true },
  { PoolEnum::IMG4O_F1, true },
  { PoolEnum::IMG2O_INK, false },
  { PoolEnum::IMG2O_PFT, true },
  { PoolEnum::WPEO, true },
  { PoolEnum::F0_MASKO, false },
  { PoolEnum::IMG3O_FN, true },
  { PoolEnum::TNRMO_FN, false },
  { PoolEnum::VBI_FN, true },

  { PoolEnum::DIP_STT, false },
  { PoolEnum::TRAW_STT, false },
  { PoolEnum::WPE_STT, false },

  { PoolEnum::DIP_TUN, false },
  { PoolEnum::PQDIP_TUN, false },
  { PoolEnum::ME_TUN, false },
  { PoolEnum::TRAW_TUN, false },
  { PoolEnum::WPE_TUN, false },

  { PoolEnum::SW_HIST, false },

  { PoolEnum::NRX, true },
  };
  return table;
}

SecPolicy::SecTable SecPolicy::create7sp() {
  SecTable table = {
  { PoolEnum::Full, true },
  { PoolEnum::WMP_F1, true },
  { PoolEnum::WMP_ME, true },
  { PoolEnum::WMP_AISEG, true},

  { PoolEnum::P1_F0, true },
  { PoolEnum::P1_F1, true },

  { PoolEnum::Odt_P1_F0, true },
  { PoolEnum::Odt_P1_F1, true },
  { PoolEnum::Odt_P1_ME, true },
  { PoolEnum::Odt_AISEGMAP, true},
  { PoolEnum::Odt_P1_ME_PREV, true },

  { PoolEnum::Odt_WMP_F0, true },
  { PoolEnum::Odt_WMP_F1, true },
  { PoolEnum::Odt_WMP_ME, true },
  { PoolEnum::Odt_WMP_AISEG, true},

  { PoolEnum::FWME_FST, false },
  { PoolEnum::MM_FST, false },
  { PoolEnum::MM_MIL, false },

  { PoolEnum::ME_GYRO, false },
  { PoolEnum::ME_GYRO_FST, false},
  { PoolEnum::ME_IN, true },

  { PoolEnum::ME_MV0, false },
  { PoolEnum::ME_MV1, false },

  { PoolEnum::ME_CONF, false },
  { PoolEnum::ME_MMAP, false },
  { PoolEnum::ME_MMAP_HACK, false},
  { PoolEnum::ME_MMAP_DIP, false},

  { PoolEnum::ME_FST, false },
  { PoolEnum::ME_FMB0, false },
  { PoolEnum::ME_FMB1, false },

  { PoolEnum::TNR_CONF, false},
  { PoolEnum::TNR_MMAP, false},
  { PoolEnum::IDI, true },
  { PoolEnum::WT0, false },
  { PoolEnum::WT1, false },
  { PoolEnum::TNR_SO, false },
  { PoolEnum::F0DS_WPEO, true },
  { PoolEnum::IMG4O_F0, true },
  { PoolEnum::IMG4O_F1, true },
  { PoolEnum::IMG2O_INK, false },
  { PoolEnum::IMG2O_PFT, true },
  { PoolEnum::IMG3O_RECI, true},
  { PoolEnum::CSMCSO, false},
  { PoolEnum::WPEO, true },
  { PoolEnum::WPEO_F1, true},
  { PoolEnum::WPEO_AISEG, false},
  { PoolEnum::F0_MASKO, false },
  { PoolEnum::IMG2O_FN, true},
  { PoolEnum::IMG3O_FN, true },
  { PoolEnum::TNRMO_FN, false },
  { PoolEnum::VBI_FN, true },

  { PoolEnum::DIP_STT, false },
  { PoolEnum::TRAW_STT, false },
  { PoolEnum::WPE_STT, false },

  { PoolEnum::DIP_TUN, false },
  { PoolEnum::PQDIP_TUN, false },
  { PoolEnum::ME_TUN, false },
  { PoolEnum::TRAW_TUN, false },
  { PoolEnum::WPE_TUN, false },

  { PoolEnum::SW_HIST, false },

  { PoolEnum::NRX, true },
  };
  return table;
}

bool SecPolicy::needSecure(PoolEnum poolEnum) const {
  bool ret = false;
  bool found = false;
  if (mPolicyTable.find(poolEnum) != mPolicyTable.end()) {
    // !!NOTES: can't use the following line to get value
    // ret = mPolicyTable[poolEnum]
    // due to  error: no viable overloaded operator[],
    // Use at(..) API to replace instead
    ret = mPolicyTable.at(poolEnum);
    found = true;
  }
  MY_LOGD_IF(mLogLevel >= 1, "sec: pool(%s:%d) in SecMap %s found",
             toName(poolEnum), poolEnum, found ? "" : "NOT");
  TRACE_FUNC_EXIT();
  return ret;
}

void SecPolicy::printTable() {
  MY_LOGD("sec: --- PolicyTable: start ---");
  for (auto& it : mPolicyTable) {
    MY_LOGD("sec:  %s(%d): secure: %d", toName(it.first), it.first, it.second);
  }
  MY_LOGD("sec: --- PolicyTable: end ---");
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam


