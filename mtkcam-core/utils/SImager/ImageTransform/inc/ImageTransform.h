/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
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

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#ifndef UTILS_SIMAGER_IMAGETRANSFORM_INC_IMAGETRANSFORM_H_
#define UTILS_SIMAGER_IMAGETRANSFORM_INC_IMAGETRANSFORM_H_
//
#include <semaphore.h>
#include <atomic>
#include <map>
#include <memory>
#include <string>
#include <vector>
//
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
//
#include "mtkcam-core/hw/imgstream/IImgStream.h"
#include "mtkcam-core/hw/imgstream/IImgStreamDef.h"
#include "mtkcam-core/hw/imgstream/ImgPortDef.h"
#include "mtkcam-core/hw/imgstream/eightcc.h"
#include "mtkcam-core/utils/SImager/IImageTransform.h"

using mtk::ispcf::IHalISPAdapter;
using NSCam::NSImgStream::IImgStream;
using NSCam::NSImgStream::ImgParams;
using NSCam::NSImgStream::WPEInfo;
using NSIspTuning::EStage_T;

/*******************************************************************************
 *
 ********************************************************************************/
namespace NSCam {
namespace NSSImager {

////////////////////////////////////////////////////////////////////////////////

/*******************************************************************************
 * Interface of Image Transform
 ********************************************************************************/
class ImageTransform {
 public:  ////    Constructor/Destructor.
  explicit ImageTransform(const char* sUserName = "", MINT iSensorIdx = -1);
  virtual ~ImageTransform();

 public:  ////    Attributes
  virtual MINT32 getLastErrorCode() const { return mi4ErrorCode; }

 public:  ////    Operations.
  /*
   *  Image transform , the functionality is such as bitblt function
   *
   *  Params:
   *      rSrcBufInfo
   *      [I] The image buffer info of the input image
   *
   *
   *      rDstBufInfo
   *      [I] The image buffer info of the output image
   *
   *      rROI
   *      [I] The crop of region of the input image
   *
   *      u4Rotation
   *      [I] The rotation operation
   *
   *      u4Flip
   *      [I] The flip operation
   *
   *      bLastOut
   *      [I] indicate last out for 1-in-2-out case,
   *          because only 1-in-1-out for 1 port MDP, shouldn't set dre command
   * to "UnInitialize" for first out
   *
   *  Return:
   *      MTRUE indicates success; MFALSE indicates failure, and an error code
   *      can be retrived by getLastErrorCode().
   */
  virtual MBOOL execute(mcam::IImageBuffer const* pSrcBuf,
                        mcam::IImageBuffer const* pDstBuf_0,
                        mcam::IImageBuffer const* pDstBuf_1,
                        MRect const rROI,
                        MUINT32 const u4Transform_0,
                        MUINT32 const u4TimeOutInMs,
                        MBOOL const bLastOut = MTRUE,
                        MBOOL bHWSharing = MTRUE,
                        MUINT32 u4Fps = 0,
                        MBOOL const bNeedDump = MTRUE);

  virtual MBOOL execute(mcam::IImageBuffer const* pSrcBuf,
                        mcam::IImageBuffer const* pDstBuf_0,
                        mcam::IImageBuffer const* pDstBuf_1,
                        MRect const rROI_0,
                        MRect const rROI_1,
                        MUINT32 const u4Transform_0,
                        MUINT32 const u4Transform_1,
                        MUINT32 const u4TimeOutInMs,
                        MBOOL bHWSharing = MTRUE,
                        MUINT32 u4Fps = 0,
                        MBOOL const bNeedDump = MTRUE);

  virtual MBOOL setPQParameter(const IImageTransform::PQParam& p
                               __attribute__((unused)));
  virtual MBOOL setSensorIndex(MINT32 iSensorIdx);
  virtual MVOID setDumpInfo(const IImageTransform::DumpInfos& info);
  virtual MVOID setInfo(NSCam::NSImgStream::FrameParams& frameParam);

  virtual const std::map<int, IImageTransform::PQParam>&
    getPQParameter() const;

  virtual MBOOL executeByPassISP(mcam::IImageBuffer const* pSrcBuf,
                                 mcam::IImageBuffer const* pDstBuf_0,
                                 mcam::IImageBuffer const* pDstBuf_1,
                                 MRect const rROI_0,
                                 MRect const rROI_1,
                                 MUINT32 const u4Transform_0,
                                 MUINT32 const u4Transform_1,
                                 MUINT32 const u4TimeOutInMs,
                                 EStage_T const stage = EStage_Default,
                                 MBOOL bHWSharing = MTRUE,
                                 MUINT32 u4Fps = 0,
                                 MBOOL const bNeedDump = MTRUE);
  virtual MBOOL executeByPassISP(mcam::IImageBuffer const* pSrcBuf,
                                 mcam::IImageBuffer const* pDstBuf_0,
                                 mcam::IImageBuffer const* pDstBuf_1,
                                 MRect const rROI_0,
                                 MUINT32 const u4Transform_0,
                                 MUINT32 const u4TimeOutInMs,
                                 EStage_T const stage = EStage_Default,
                                 MBOOL bHWSharing = MTRUE,
                                 MUINT32 u4Fps = 0,
                                 MBOOL const bNeedDump = MTRUE);
  virtual MBOOL executeWPEDLMDP(mcam::IImageBuffer const* pSrcBuf,
                                mcam::IImageBuffer const* pDstBuf_0,
                                mcam::IImageBuffer const* pDstBuf_1,
                                MRect const rROI_0,
                                MUINT32 const u4Transform_0,
                                MUINT32 const u4TimeOutInMs,
                                MBOOL const bNeedDump = MTRUE,
                                MBOOL const bUseHalfWPEConfigSize = MFALSE);
  virtual MBOOL executeWPEDLMDP(mcam::IImageBuffer const* pSrcBuf,
                                mcam::IImageBuffer const* pDstBuf_0,
                                mcam::IImageBuffer const* pDstBuf_1,
                                MRect const rROI_0,
                                MRect const rROI_1,
                                MUINT32 const u4Transform_0,
                                MUINT32 const u4Transform_1,
                                MUINT32 const u4TimeOutInMs,
                                MBOOL const bNeedDump = MTRUE,
                                MBOOL const bUseHalfWPEConfigSize = MFALSE);
  virtual MBOOL executeWPEDLMDP(mcam::IImageBuffer const* pSrcBuf,
                                mcam::IImageBuffer const* pSrcWarpMapX,
                                mcam::IImageBuffer const* pSrcWarpMapY,
                                mcam::IImageBuffer const* pDstBuf_0,
                                mcam::IImageBuffer const* pDstBuf_1,
                                MRect const rROI_0,
                                MRect const rROI_1,
                                MUINT32 const u4Transform_0,
                                MUINT32 const u4Transform_1,
                                MUINT32 const u4TimeOutInMs,
                                MBOOL const bNeedDump = MTRUE,
                                MBOOL const bUseHalfWPEConfigSize = MFALSE);
  virtual MBOOL prepareWPEParam(WPEInfo& rWPEParam,
                                mcam::IImageBuffer const* pInputImg,
                                MBOOL const bUseHalfWPEConfigSize);

 private:
  struct EnqueCookie {
   public:
    EnqueCookie(ImageTransform* pUser, void* pData, int iTaskID)
        : mpUser(pUser),
          mpTuningData(pData),
          miTaskID(iTaskID),
          mbResult(MFALSE) {}
    MVOID updateResult(bool bResult) { mbResult = bResult; }
    MBOOL isSuccess() { return mbResult; }

   public:
    ImageTransform* mpUser;
    void* mpTuningData;
    int miTaskID;
    bool mbResult;
  };

 private:
  MINT32 mi4ErrorCode;

  std::map<int, IImageTransform::PQParam> mvPQParam;

  std::shared_ptr<mtk::ispcf::IHalISPAdapter> mpIspHal;
  std::shared_ptr<IImgStream> mpImgStream;
  char mUserId[8] = "ImgTrsf";
  MINT32 miSensorIndex;
  sem_t mSemaphore;
  static std::atomic<int> miTaskID;
  std::string msUserName;
  MINT32 miUniqueKey;
  IImageTransform::DumpInfos mDumpInfo;
  MBOOL mbAddIMG3ODump;
  MBOOL mbEnableLog = MFALSE;

 private:
  //
  MBOOL lock(MUINT32 const u4TimeOutInMs = 0xFFFFFFFF);
  MBOOL unlock();
  /**
   * @brief NormalStream success callback function
   * @param [in] rParams dequeued QParams
   */
  static MVOID onP2Callback(const std::shared_ptr<const ImgParams> rParams);
  static MVOID onWPECallback(const std::shared_ptr<const ImgParams> rParams);
};

////////////////////////////////////////////////////////////////////////////////
};  // namespace NSSImager
};  // namespace NSCam

#endif  //  UTILS_SIMAGER_IMAGETRANSFORM_INC_IMAGETRANSFORM_H_
