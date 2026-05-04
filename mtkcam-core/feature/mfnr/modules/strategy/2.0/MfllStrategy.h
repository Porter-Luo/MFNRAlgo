/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2018. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
#ifndef FEATURE_MFNR_MODULES_STRATEGY_2_0_MFLLSTRATEGY_H_
#define FEATURE_MFNR_MODULES_STRATEGY_2_0_MFLLSTRATEGY_H_

#include <MfllImageBuffer.h>
#include <mtkcam-core/feature/featurePipe/CaptureTuningProvider.h>
#include <mtkcam-core/feature/mfnr/IMfllStrategy.h>

// ALGORITHM
#include <MTKAis.h>

// STL
#include <atomic>
#include <future>
#include <memory>

#include "BasicModule/auto/isp/isp_db_Type.h"

namespace mfll {
class MfllStrategy : public IMfllStrategy {
 public:
  MfllStrategy();

 public:
  enum MfllErr init(int openId);
  enum MfllErr queryStrategy(const MfllStrategyConfig_t& cfg,
                             MfllStrategyConfig_t* out);

  /**
   *  Attributes
   */
 private:
  std::atomic<bool> m_mtkAisInited;
  std::shared_ptr<MTKAis> m_mtkAis;
  int m_captureFrameNum;
  int m_blendFrameNum;
  int m_isFullSizeMc;
  int m_openId;

  std::shared_future<int> m_futureWorkingBuffer;
  std::shared_ptr<IMfllImageBuffer> m_imgWorkingBuf;
  std::shared_ptr<isp_mfnr_Param> m_mfnrParam;
  std::shared_ptr<isp_mfnrthres_Param> m_mfnrThresParam;

 public:
  ~MfllStrategy(void);
};
};      /* namespace mfll */
#endif  // FEATURE_MFNR_MODULES_STRATEGY_2_0_MFLLSTRATEGY_H_
