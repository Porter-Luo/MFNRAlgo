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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_MSNR_IMSNR_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_MSNR_IMSNR_H_

// STD
#include <memory>

#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"

using mcam::IImageBuffer;
using NSCam::IMetadata;
using NSCam::MSize;

enum MsnrErr {
  MsnrErr_Ok = 0,
  MsnrErr_Shooted,
  MsnrErr_AlreadyExist,
  MsnrErr_NotInited,
  MsnrErr_BadArgument,
};

enum MsnrMode {
  MsnrMode_Disable = 0,
  MsnrMode_Raw,
  MsnrMode_YUV,
};

class IMsnr {
 public:
  struct ConfigParams {
    unsigned int openId;
    MSize buffSize;
    MBOOL isPhysical;
    MBOOL isDualMode;
    MBOOL isBayerBayer;
    MBOOL isBayerMono;
    MBOOL isMasterIndex;
    MBOOL hasDCE;
    IMetadata* appMeta;
    IMetadata* halMeta;
    IMetadata* appDynamic;  // P1 dynamic app
    mcam::IImageBuffer* inputBuff;
    mcam::IImageBuffer* inputRSZBuff;
    mcam::IImageBuffer* inputLCSBuff;
    mcam::IImageBuffer* inputLCESHOBuff;
    mcam::IImageBuffer* outputBuff;
    void* bufLce2Caltm;
    ConfigParams()
        : openId(0),
          appMeta(nullptr),
          halMeta(nullptr),
          appDynamic(nullptr),
          inputBuff(nullptr),
          inputRSZBuff(nullptr),
          inputLCSBuff(nullptr),
          inputLCESHOBuff(nullptr),
          outputBuff(nullptr),
          bufLce2Caltm(nullptr),
          isPhysical(MFALSE),
          isDualMode(MFALSE),
          isBayerBayer(MFALSE),
          isBayerMono(MFALSE),
          isMasterIndex(MTRUE),
          hasDCE(MTRUE) {}
  };
  // input parameters for getMsnrMode API
  struct ModeParams {
    MINT32 openId = 0;
    MBOOL isRawInput = MTRUE;
    MBOOL isHidlIsp = MFALSE;
    MBOOL isPhysical = MTRUE;
    MBOOL isDualMode = MFALSE;
    MBOOL isBayerBayer = MFALSE;
    MBOOL isBayerMono = MFALSE;
    MBOOL isMaster = MTRUE;
    MINT32 multiframeType = -1;
    IMetadata* pHalMeta = nullptr;
    IMetadata* pDynMeta = nullptr;
    IMetadata* pAppMeta = nullptr;
    IMetadata* pSesMeta = nullptr;
  };
  // input parameters for decideMsnrMode API
  struct DecideModeParams {
    MBOOL isRawInput = MTRUE;
    MINT32 multiframeType = -1;
    IMetadata* pHalMeta = nullptr;
    IMetadata* pAppMeta = nullptr;
  };

 public:
  /**
   *  Caller should always create instance via INTERFACE::createInstance method.
   *  The lifetime of instance is controlled by the shared_ptr.
   *
   *  @return             - An IMsnr instance, caller has responsibility to
   * manager it's lifetime.
   */
  static std::shared_ptr<IMsnr> createInstance(
      enum MsnrMode mode = MsnrMode_Raw);
  /**
   *  getMsnrMode() will call decideMsnrMode() to decide Raw or YUV mode or Off
   * mode
   *
   *  @return             - Msnrmode that indicates current msnrmode is off /raw
   * in /yuv in.
   */
  static enum MsnrMode getMsnrMode(const ModeParams& param);
  /**
   *  decideMsnrMode() only decide Raw or YUV mode, it's simple version of
   * getMsnrMode() This API is expected to be used only inside msnr algorithm
   * flow.
   *
   *  @return             - Msnrmode that indicates current msnrmode is raw in
   * /yuv in.
   */
  static enum MsnrMode decideMsnrMode(const DecideModeParams& decideparam);

 public:
  /**
   *  Init MsnrCore, if using MrpMode_BestPerformance, a thread will be create
   *  to allocate memory chunks, notice that, this thread will be joined while
   *  destroying MsnrCore.
   *  @param cfg          - MsnrConfig_t structure to describe usage
   *  @return             - Returns MsnrErr_Ok if works
   */
  virtual enum MsnrErr init(const ConfigParams& cfg) = 0;
  virtual enum MsnrErr doMsnr() = 0;
  virtual enum MsnrErr makeDebugInfo(IMetadata* metadata) = 0;

 protected:
  virtual ~IMsnr(void) {}
};      /* class IMsnr */
#endif  // INCLUDE_MTKCAM_CORE_FEATURE_MSNR_IMSNR_H_
