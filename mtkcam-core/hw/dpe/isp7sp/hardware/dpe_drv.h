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
#ifndef HW_DPE_ISP7SP_HARDWARE_DPE_DRV_H_
#define HW_DPE_ISP7SP_HARDWARE_DPE_DRV_H_

#include <linux/media.h>
#include <linux/v4l2-mediabus.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
//  #include <linux/ion_4.19.h>
#include <mtkcam-interfaces/utils/std/Format.h>
#include <mtkcam-interfaces/utils/std/common.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
// For NDD
#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileReadRule.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>

#include <ion/ion.h>
#include <linux/mtk_ion.h>
//  #include <ion.h> /*vendor\mediatek\proprietary\external\libion_mtk\include*/
#include <poll.h>
#include <linux/string.h>
#include <sys/prctl.h>
#include <semaphore.h>
#include <vector>
#include <mutex>
//  #include "linux/videodev2.h"
#include <condition_variable>
#include <queue>
#include <memory>
#include <thread>

//  #include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>

//  for ldvt feature/3a/mw build pass only, should be removed after ldvt phase
//  #include "condition_variable"
//  #include "./engine_drv.h"
//  #include "imgsys/mtk_img_metabuf.h"

#include "../../../../../../../../../device/mediatek/vendor/camera/kernel-headers/camera_v4l2_dpe_isp7sp.h"
#include "utils/Mutex.h"    // android mutex


namespace android {};
namespace std {};
namespace NSCam {};


namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {


#define CHECKSUM_BUFSIZE 6
constexpr const uint32_t COOKIE_CHECKSUM1 = 0xC00C1E01;
constexpr const uint32_t COOKIE_CHECKSUM2 = 0xC00C1E02;
constexpr const uint32_t COOKIE_CHECKSUM3 = 0xC00C1E03;
constexpr const uint32_t COOKIE_CHECKSUM4 = 0xC00C1E04;
constexpr const uint32_t COOKIE_CHECKSUM5 = 0xC00C1E05;
constexpr const uint32_t COOKIE_CHECKSUM6 = 0xC00C1E06;

struct DPEConfigBuffer {
  mcam::IImageBuffer* Dpe_InBuf_SrcImg_Y_L = nullptr;
  mcam::IImageBuffer* Dpe_InBuf_SrcImg_Y_R = nullptr;
  mcam::IImageBuffer* Dpe_InBuf_SrcImg_C = nullptr;
  mcam::IImageBuffer* Dpe_InBuf_SrcImg_Y = nullptr;
  mcam::IImageBuffer* Dpe_InBuf_ValidMap_L = nullptr;
  mcam::IImageBuffer* Dpe_InBuf_ValidMap_R = nullptr;
  mcam::IImageBuffer* Dpe_InBuf_SrcImg_C_Pre = nullptr;
  mcam::IImageBuffer* Dpe_InBuf_SrcImg_Y_Pre = nullptr;
  mcam::IImageBuffer* Dpe_OutBuf_CONF = nullptr;
  mcam::IImageBuffer* Dpe_OutBuf_OCC = nullptr;
  mcam::IImageBuffer* Dpe_OutBuf_OCC_Ext = nullptr;
  mcam::IImageBuffer* Dpe_InBuf_OCC = nullptr;
  mcam::IImageBuffer* Dpe_InBuf_OCC_Ext = nullptr;
  mcam::IImageBuffer* Dpe_OutBuf_CRM = nullptr;
  mcam::IImageBuffer* Dpe_OutBuf_WMF_RD = nullptr;
  mcam::IImageBuffer* Dpe_OutBuf_WMF_RD_Ext = nullptr;
  mcam::IImageBuffer* Dpe_OutBuf_ASF_RM = nullptr;
  mcam::IImageBuffer* Dpe_OutBuf_ASF_RM_Ext = nullptr;
  mcam::IImageBuffer* Dpe_OutBuf_ASF_RD = nullptr;
  mcam::IImageBuffer* Dpe_OutBuf_ASF_RD_Ext = nullptr;
  mcam::IImageBuffer* Dpe_OutBuf_ASF_HF = nullptr;
  mcam::IImageBuffer* Dpe_OutBuf_ASF_HF_Ext = nullptr;
  mcam::IImageBuffer* Dpe_OutBuf_WMF_FILT = nullptr;
  mcam::IImageBuffer* Dpe_InBuf_SrcImg_Y_L_Pre = nullptr;
  mcam::IImageBuffer* Dpe_InBuf_SrcImg_Y_R_Pre = nullptr;
  mcam::IImageBuffer* Dpe_InBuf_P4_L_DV = nullptr;
  mcam::IImageBuffer* Dpe_InBuf_P4_R_DV = nullptr;
  mcam::IImageBuffer* Dpe_OutBuf_OCC_Hist = nullptr;
  mcam::IImageBuffer* Dpe_OutBuf_WT_Fnl = nullptr;
  mcam::IImageBuffer* Dpe_OutBuf_RW_IIR = nullptr;
  mcam::IImageBuffer* Dpe_Config_Meta = nullptr;
};

struct dpe_ctrl_meta {
  TuningUtils::eCategory category;
  TuningUtils::NddData nddData;
  char nddfp[512];
  bool needDump;
};

class DPEParamV4L2 {
 public:
  DPEParamV4L2() : __checkBuffer1{}, __checkBuffer2{} {
    __checksum1 = COOKIE_CHECKSUM1;
    __checksum2 = COOKIE_CHECKSUM2;
    __checksum3 = COOKIE_CHECKSUM3;
    __checksum4 = COOKIE_CHECKSUM4;
    __checksum5 = COOKIE_CHECKSUM5;
    __checksum6 = COOKIE_CHECKSUM6;
  }
  virtual ~DPEParamV4L2() {}
  // ++++++++++++++++++++++++++++++++++++++++++++++++++++
  // Data Member
  // ++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  typedef MVOID (*PFN_CALLBACK_T)(DPEParamV4L2& rParams);

  // we do not use atomic or volatile to sepcify checksum because we want to
  // check visible side-effect problem too.
  uint32_t __checkBuffer1[CHECKSUM_BUFSIZE][4];
  uint32_t __checksum1;
  DPE_Request mDpeRequest = {};
  uint32_t __checksum2;
  DPE_Config_V2 mDpeConfig = {};
  DPEConfigBuffer ConfigBuffer = {};
  dpe_ctrl_meta ctrl_meta = {};
  DPE_Kernel_Config m_pKernel_DpeConfig = {};
  uint32_t __checksum3;
  struct v4l2_buffer mV4L2Buf = {};
  uint32_t __checksum4;
  MVOID* mpCookie = NULL;
  uint32_t __checksum5;
  PFN_CALLBACK_T mpfnCallback = NULL;  // callback function
  int DPEtemp = 1122;
  int request_FN = 0;
  // we do not use atomic or volatile to sepcify checksum because we want to
  // check visible side-effect problem too.
  uint32_t __checksum6;
  uint32_t __checkBuffer2[CHECKSUM_BUFSIZE][4];
};

class DPEV4L2Stream {
 public:
  DPEV4L2Stream();
  virtual ~DPEV4L2Stream();
  static DPEV4L2Stream* createInstance();
  virtual MVOID destroyInstance();
  // ++++++++++++++++++++++++++++++++++++++++++++++++++++
  // Interface
  // ++++++++++++++++++++++++++++++++++++++++++++++++++++
  MBOOL init();
  MBOOL uninit();
  MBOOL EGNenque(DPEParamV4L2& enqueData);
  // ++++++++++++++++++++++++++++++++++++++++++++++++++++
  // Internal Operaion
  // ++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  int open_device(const char* dev_name, int non_block);
  int v4l2_query_cap(v4l2_capability* cap);
  int v4l2_find_video_open_dev();
  void close_device(int fd);

  // ++++++++++++++++++++++++++++++++++++++++++++++++++++
  // Data Members
  // ++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  MBOOL mInitState = MFALSE;
  int mVideoFd = -1;
  // sem_t               mEnque;
  // ++++++++++++++++++++++++++++++++++++++++++++++++++++
  // V4L2 deque thread class
  // ++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  class DequeThread {
   public:
    explicit DequeThread(int videoFd);
    virtual ~DequeThread();
    MVOID signalDeque(const DPEParamV4L2& enqueData);
    MVOID signalStop();
    void run();
    void join();

   private:
    void threadEntry();
    bool readyToRun();
    bool threadLoop();

   public:
    MBOOL polling();
    MBOOL waitParam(DPEParamV4L2& param);
    MVOID processParam(DPEParamV4L2& param);
    // sem_t               mEnque;
    bool DPE_Kernel_DumpReg(struct DPE_Config_V2 * cfg,
                            struct dpe_ctrl_meta * ctrl_meta);
   private:
    nfds_t m_nfds = 1;
    int mVideoFd = -1;
    MBOOL mStop = MFALSE;
    std::queue<DPEParamV4L2> mParamQueue;
    std::mutex mThreadMutex;
    std::condition_variable mThreadCondition;
    std::thread mThread;
  };
  std::shared_ptr<DequeThread> mDequeThread = NULL;
};

void checkSumDump(DPEParamV4L2& c);
bool isValidCookie(DPEParamV4L2& c);

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam


#endif  //  HW_DPE_ISP7SP_HARDWARE_DPE_DRV_H_
