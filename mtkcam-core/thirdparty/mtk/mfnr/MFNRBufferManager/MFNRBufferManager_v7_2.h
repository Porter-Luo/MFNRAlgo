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
 * MediaTek Inc. (C) 2018. All rights reserved.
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
#ifndef THIRDPARTY_MTK_MFNR_MFNRBUFFERMANAGER_MFNRBUFFERMANAGER_V7_2_H_
#define THIRDPARTY_MTK_MFNR_MFNRBUFFERMANAGER_MFNRBUFFERMANAGER_V7_2_H_

#include <MFNRBufferManager/MFNRBufferManager_Basic.h>

#include <stdlib.h>
#include <memory>
#include <string>

namespace NSCam {
namespace plugin {

typedef shared_ptr<mfll::IMfllImageBuffer> mfllBufPtr;
typedef shared_ptr<mcam::IImageBuffer> imgBufPtr;
/******************************************************************************
 *
 ******************************************************************************/
class MFNRBufferManager_v7_2 : public MFNRBufferManager_Basic {
  // Constructor & destructor
 public:
  MFNRBufferManager_v7_2();
  virtual ~MFNRBufferManager_v7_2();

 public:
  mfllBufPtr getMfllBuffer(MfllBufferParam param,
                           MfllBufferType buftype,
                           unsigned int index,
                           unsigned int scale = 0) override;
  imgBufPtr getImgBuffer(MfllBufferParam param,
                         MfllBufferType buftype,
                         unsigned int index,
                         unsigned int scale = 0) override;

  void triggerClearBuffer(int time = 0);

  void process(MSize size) override;
  void finish() override;

 private:
  bool getMfllBuffer(mfllBufPtr& pImg,
                     MfllBufferParam param,
                     MfllBufferType buftype,
                     unsigned int index,
                     unsigned int scale = 0);

  bool getImgBuffer(imgBufPtr& pImg,
                     MfllBufferParam param,
                     MfllBufferType buftype,
                     unsigned int index,
                     unsigned int scale = 0);

  mfllBufPtr getMemberBuffer(MfllBufferType buftype,
                             unsigned int index,
                             unsigned int scale = 0);

  imgBufPtr getMemberImgBuffer(MfllBufferType buftype,
                             unsigned int index,
                             unsigned int scale = 0);

  std::string getBufferName(MfllBufferType buftype,
                            unsigned int index,
                            unsigned int scale = 0);

  void setMemberBuffer(MfllBufferType buftype,
                       mfllBufPtr& pImg,
                       unsigned int index,
                       unsigned int scale = 0);

  void setMemberBuffer(MfllBufferType buftype,
                       imgBufPtr& pImg,
                       unsigned int index,
                       unsigned int scale = 0);

  void clear_loop();

  void reset_buffer();

  void wait_cleared();

 private:
  MSize m_fullImgSize;
  int m_waitTime;
  int m_defaultWaitTime;
  bool m_isProcessing;
  bool m_isBufferCleared;
  bool m_abort;

  std::thread m_thread;
  std::mutex mProcessMx;
  std::mutex mBufferMx;
  std::condition_variable m_conVar;
  std::condition_variable m_conClear;

 private:
  mfllBufPtr m_imgBfmeYuvs[MFLL_MAX_FRAMES];
  mfllBufPtr m_imgMeWorkingBuf[MFLL_MAX_FRAMES];
  mfllBufPtr m_imgMeConfMap[MFLL_MAX_FRAMES];
  mfllBufPtr m_imgMeMotionVector[MFLL_MAX_FRAMES];
  mfllBufPtr m_imgMeWarpMap[MFLL_MAX_FRAMES];
  mfllBufPtr m_imgBlendDifference[MFLL_MAX_FRAMES];

  // Pyramid Image
  mfllBufPtr m_imgDsYuvs[MFLL_MAX_FRAMES][MFLL_MAX_PYRAMID_SIZE];
  mfllBufPtr m_ImgValidBits[MFLL_MAX_FRAMES][MFLL_MAX_PYRAMID_SIZE];
  mfllBufPtr m_ImgTnrSta[2][MFLL_MAX_PYRAMID_SIZE];
  mfllBufPtr m_imgWeightings[2][MFLL_MAX_PYRAMID_SIZE];
  mfllBufPtr m_ImgTnrMotion[MFLL_MAX_PYRAMID_SIZE];
  mfllBufPtr m_imgMsBlended[3][MFLL_MAX_PYRAMID_SIZE];

  // tuning buffers
  imgBufPtr m_tuningBufBFME[MFLL_MAX_FRAMES];
  imgBufPtr m_tuningBufDS[MFLL_MAX_FRAMES * 2];
  imgBufPtr m_tuningBufVB[MFLL_MAX_FRAMES * 2];
  imgBufPtr m_tuningBufMSBLD[MFLL_MAX_FRAMES][MFLL_MAX_PYRAMID_SIZE];
  // imgBufPtr m_tuningBufAFBLD[MFLL_MAX_PYRAMID_SIZE];
};  // class MFNRBufferManager_v7_2
}  // namespace plugin
}  // namespace NSCam

#endif  // THIRDPARTY_MTK_MFNR_MFNRBUFFERMANAGER_MFNRBUFFERMANAGER_V7_2_H_
