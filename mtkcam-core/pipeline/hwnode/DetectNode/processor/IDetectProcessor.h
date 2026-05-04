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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#ifndef PIPELINE_HWNODE_DETECTNODE_PROCESSOR_IDETECTPROCESSOR_H_
#define PIPELINE_HWNODE_DETECTNODE_PROCESSOR_IDETECTPROCESSOR_H_

#include <IDetectParams.h>

#include <memory>
namespace NSCam {
namespace v3 {
namespace pipeline {

/**
 * This is the common interface for the processor of detection algorithm.
 * Any algorithm which wants to be put in DetectNode should implement this
 * interfaces. It defines how a processor be constructed, destructed, and the
 * basic operations for processing.
 */
class IDetectProcessor {
 public:
  virtual ~IDetectProcessor() = default;
  /**
   * Init function will be invoked when DetectNode is initializing.
   * It creates the working thread for executing algorithm.
   */
  virtual void init(IDetectInitParams const& params) = 0;
  /**
   * Bring the config time setting of DetectNode to the processor.
   * Each processor can store the setting it needs.
   */
  virtual void config(IDetectConfigParams const& params) = 0;
  /**
   * Flush the waiting requests in processor.
   */
  virtual void flush() = 0;
  /**
   * Release the resource hold by processor.
   */
  virtual void uninit() = 0;
  /**
   * Queue in request to the processor.
   */
  virtual void queue(std::shared_ptr<IDetectFrame> pFrame) = 0;

 protected:
  /**
   * Deque the request from request queue before processing.
   */
  virtual void onDequeRequest(std::shared_ptr<IDetectFrame>& rpFrame) = 0;
  /**
   * Process a request.
   */
  virtual void onProcessFrame(std::shared_ptr<IDetectFrame> pFrame) = 0;
};

}  // namespace pipeline
}  // namespace v3
}  // namespace NSCam

#endif  // PIPELINE_HWNODE_DETECTNODE_PROCESSOR_IDETECTPROCESSOR_H_
