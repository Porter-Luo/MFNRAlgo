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
#ifndef PIPELINE_HWNODE_P1_INCLUDE_FRAMESTATE_H_
#define PIPELINE_HWNODE_P1_INCLUDE_FRAMESTATE_H_

#define LOG_TAG "MtkCam/P1NodeImp"

#include <iostream>
#include <memory>
#include <vector>
#include <type_traits>

#include "P1Common.h"

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

class Frame;
class SubFrame;
struct FrameJob;

class FrameState {
  friend class Frame;
 public:
  FrameState() = default;
  FrameState(const FrameState&) = delete;
  FrameState& operator=(const FrameState&) = delete;
  // Make FrameState abstract
  virtual ~FrameState() = 0;

  virtual int32_t prepare(Frame&) const { return 0; }
  virtual int32_t execute(Frame&) const { return 0; }
  // TBD
  virtual int32_t terminate(Frame&) const { return 0; }
  virtual bool isAbleToDrop() const { return false; }

 protected:
  virtual const char* getClassName() const { return "FrameState"; }

  // variable template for singleton
  template <typename T>
  static const std::enable_if_t<std::is_base_of<FrameState, T>::value, T>
      instance;
};
inline FrameState::~FrameState() = default;
// variable template definition
template <typename T>
const std::enable_if_t<std::is_base_of<FrameState, T>::value, T>
    FrameState::instance;

// create SubFrame and its frameInfo
// tryEnq to camCtrl
class S_Queue : public FrameState {
  friend class S_Store;
 public:
  int32_t prepare(Frame&) const override;
  int32_t execute(Frame&) const override;

 private:
  const char* getClassName() const override { return "S_Queue"; }
  static int32_t prepareTryEnQ(std::shared_ptr<FrameJob>&,
                        std::vector<std::shared_ptr<SubFrame>>&);
  int32_t procOpaqueReprocessing(Frame&) const;
  int32_t procYuvReprocessing(Frame&) const;
  int32_t procZslReprocessing(Frame&) const;
  void portSelect(Frame&) const;
};

class S_PreQueue : public FrameState {
 public:
  int32_t prepare(Frame&) const override;
  int32_t execute(Frame&) const override;
  bool isAbleToDrop() const override { return true; }

 private:
  const char* getClassName() const override { return "S_PreQueue"; }
  int32_t preparePreQ(std::shared_ptr<FrameJob>&,
                      std::vector<std::shared_ptr<SubFrame>>&) const;
};

class S_Enque : public FrameState {
 public:
  int32_t prepare(Frame&) const override;
  int32_t execute(Frame&) const override;

 private:
  const char* getClassName() const override { return "S_Enque"; }
};

class S_Deque : public FrameState {
 public:
  int32_t prepare(Frame&) const override;
  int32_t execute(Frame&) const override;
  bool isAbleToDrop() const override { return false; }

 private:
  const char* getClassName() const override { return "S_Deque"; }
  // used in OPAQUE
  int32_t generateAppTagIndex(IMetadata& appMetadata, IMetadata& appTagIndex)
    const;

 protected:
  int32_t generateAppMeta(Frame&, std::shared_ptr<SubFrame>& sub) const;
  int32_t generateHalMeta(Frame&, std::shared_ptr<SubFrame>& sub) const;
  int32_t generatePartialHalMeta(Frame&, std::shared_ptr<SubFrame>& sub) const;
  int32_t generateOpaqueBuffer(std::shared_ptr<SubFrame>& sub, int idx) const;
  int32_t setTimestamp(Frame&) const;
  int32_t queryStartExpTs(Frame&, MINT32, MUINT32, MINT64, MINT64,
    MINT64&) const;
  int32_t dumpImageBuffer(Frame&, std::shared_ptr<SubFrame>& sub) const;
  int32_t dumpNDD(Frame&) const;
  int32_t drawLine(Frame&) const;
};

class S_EarlyCallback : public S_Deque {
 public:
  int32_t execute(Frame&) const override;

 private:
  const char* getClassName() const override { return "S_EarlyCallback"; }
};

class S_Deque_LowLatency : public S_Deque {
 public:
  int32_t execute(Frame&) const override;
  bool isAbleToDrop() const override { return true; }

 private:
  const char* getClassName() const override { return "S_Deque_LowLatency"; }
};

class S_EarlyDispatch_Deque : public S_Deque {
 public:
  int32_t prepare(Frame&) const override;
  int32_t execute(Frame&) const override;
  bool isAbleToDrop() const override { return true; }

 private:
  const char* getClassName() const override { return "S_EarlyDispatch_Deque"; }
};

class S_Flush : public FrameState {
 public:
  int32_t prepare(Frame&) const override;
  int32_t execute(Frame&) const override;

 private:
  const char* getClassName() const override { return "S_Flush"; }
};

class S_Drop : public FrameState {
 public:
  int32_t prepare(Frame&) const override;
  int32_t execute(Frame&) const override;

 private:
  const char* getClassName() const override { return "S_Drop"; }
};

class S_Deliver : public S_Deque {
 public:
  int32_t prepare(Frame&) const override;
  int32_t execute(Frame&) const override;
  bool isAbleToDrop() const override { return false; }

 private:
  const char* getClassName() const override { return "S_Deliver"; }
};

class S_Store : public FrameState {
 public:
  int32_t execute(Frame&) const override;
  bool isAbleToDrop() const override { return true; }

 private:
  const char* getClassName() const override { return "S_Store"; }
};

};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

#endif  // PIPELINE_HWNODE_P1_INCLUDE_FRAMESTATE_H_
