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
 * MediaTek Inc. (C) 2023. All rights reserved.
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

#ifndef AAA_AAAHAL_SOURCE_TEST_BASICFUNCTION_H_
#define AAA_AAAHAL_SOURCE_TEST_BASICFUNCTION_H_

#include <thread>
#include <functional>
#include <string>
#include <list>
#include <condition_variable>
#include <mutex>
#include <vector>
#include <memory>
#include <type_traits>
#include "mtkcam-core/aaa/aaahal/source/test/Hal3AUTMetadata.h"
#include "mtkcam-core/aaa/aaahal/source/Hal3AFlowCtrl/v1.0/IHal3AFlowCtrlImp.h"

namespace mtk {
namespace hal3a {

const uint64_t PRIMARY_REQ = 0x500000000;
const uint64_t FIRST_REAL_REQ = 0x800000003;
const uint64_t REQ_DIFF = 0x100000001;
const uint64_t NON_HQC_PREFIX = 0x300000000;

const std::vector<int32_t>& getMultiCamId();

class basicThread {
 protected:
  std::string m_thread_name;
  std::thread mThread;
  uint32_t m_rand_seed;
  std::condition_variable mCV;
  std::list<uint64_t> m_task_queue;
  bool m_program_running;
  std::mutex m_lock;

  // write the task you want to do
  virtual void execute() = 0;
 public:
  explicit basicThread(std::string thread_name);
  virtual ~basicThread();
  void pushTask(uint64_t delayed_time);
  void clearTask();
};

}  // namespace hal3a
}  // namespace mtk

#endif  // AAA_AAAHAL_SOURCE_TEST_BASICFUNCTION_H_
