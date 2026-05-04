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
#ifndef INCLUDE_MTKCAM_CORE_UTILS_SIMAGER_ISIMAGER_H_
#define INCLUDE_MTKCAM_CORE_UTILS_SIMAGER_ISIMAGER_H_

//
//
#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/std/common.h"
#include "tuning_mapping/cam_idx_struct_ext.h"

#include "ISImagerDataTypes.h"

using NSIspTuning::EStage_T;
using NSIspTuning::EStage_Default;
/*******************************************************************************
 *
 ********************************************************************************/
namespace NSCam {
namespace NSSImager {
////////////////////////////////////////////////////////////////////////////////

/**
 * @class ISImager
 * @brief Interface of SImager (Simple Imager)
 * @detail
 *  The data path will be MEM --> MDP --> MEM (resize, format convert,
 * rotate..etc) or MEM --> MDP --> JPEG Enc --> MEM or MEM --> Jpeg Enc --> MEM
 */
class ISImager {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Instantiation.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:  ////    Constructor/Destructor.
  virtual ~ISImager() {}

 public:  ////    Instantiation.
  /**
   * @brief create the ISImager instance
   *
   * @details
   *
   * @note
   *
   * @param[in] rImageBuffer: the input image buffer
   * @param[in] iSensorIdx: sensor idx, used in bypass ISP for 10bits flow
   *
   * @return
   * -   The instance of the ISImager
   *
   */
  static ISImager* createInstance(mcam::IImageBuffer const* pImageBuffer,
                                  MINT32 iSensorIdx = -1);

  /**
   * @brief destroy the ISImager instance
   *
   * @details
   *
   * @note
   *
   *
   * @return
   *
   */
  virtual MVOID destroyInstance() = 0;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////
  /**
   * @brief Start to execute the image process w/ timeout
   *
   * @details
   *
   * @note Sync function, it will block until done
   *
   * @param[in] u4TimeoutMs: the time out in ms.
   *
   * @return
   * -   MTRUE indicates the notify message type is enable;
   * -   MFALSE indicates the notify message type is disable
   *
   */
  virtual MBOOL execute(MBOOL bHWSharing = MTRUE,
                        MUINT32 u4Fps = 0,
                        EStage_T const stage = EStage_Default,
                        MUINT32 const u4TimeoutMs = 0xFFFFFFFF) = 0;

  /**
   * @brief Get Heif output working buffer size by input size
   *
   * @details
   *
   * @note
   *
   * @param[in] srcSize: input size
   * @param[in] imgFmt: input format
   *
   * @return
   * -   output buffer size
   *
   */
  static unsigned int getHeifDstBufferSize(MSize srcSize, EImageFormat imgFmt);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Attributes.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////
  /**
   * @brief Get the last error code
   *
   * @details
   *
   * @note
   *
   *
   * @return
   * -   The error code
   *
   */
  virtual MINT32 getLastErrorCode() const = 0;

 public:  ////
  /**
   * @brief Get the grid info offset at heic dst buffer
   *
   * @details
   *
   * @note
   *
   *
   * @return
   * -   Grid info offset at heic dst buffer
   *
   */
  virtual MUINT32 getGridInfoOffset() const = 0;

 public:  ////    Settings
  /**
   * @brief Set the source image buffer
   *
   * @details
   *
   * @note
   *
   * @param[in] rImgBuffer: The buffer info of source
   *
   * @return
   * -   MTRUE indicates the notify message type is enable;
   * -   MFALSE indicates the notify message type is disable
   *
   */
  virtual MBOOL setSourceImgBuffer(mcam::IImageBuffer const* pImgBuffer) = 0;

  /**
   * @brief Set the target image buffer
   *
   * @details
   *
   * @note
   *
   * @param[in] rImgBuffer: The buffer info of target
   *
   * @return
   * -   MTRUE indicates the notify message type is enable;
   * -   MFALSE indicates the notify message type is disable
   *
   */
  virtual MBOOL setTargetImgBuffer(mcam::IImageBuffer const* pImgBuffer) = 0;

  /**
   * @brief Set the target image buffer
   *
   * @details
   *
   * @note
   *
   * @param[in] rImgBuffer: The buffer info of target
   * @param[in] rImgBuffer2: The buffer info of target2
   *
   * @return
   * -   MTRUE indicates the notify message type is enable;
   * -   MFALSE indicates the notify message type is disable
   *
   */
  virtual MBOOL setTargetImgBuffer(mcam::IImageBuffer const* pImgBuffer,
                                   mcam::IImageBuffer const* pImgBuffer2) = 0;

  /**
   * @brief Set the transformation operation of the target image
   *
   * @details
   *
   * @note
   *
   * @param[in] u4Transform: The tranformation of the iamge
   *
   * @return
   * -   MTRUE indicates the notify message type is enable;
   * -   MFALSE indicates the notify message type is disable
   *
   */
  virtual MBOOL setTransform(MUINT32 const u4Transform) = 0;

  /**
   * @brief Set the transformation operation of the target image
   *
   * @details
   *
   * @note
   *
   * @param[in] u4Transform: The tranformation of the iamge
   * @param[in] u4Transform2: The tranformation of the iamge2
   *
   * @return
   * -   MTRUE indicates the notify message type is enable;
   * -   MFALSE indicates the notify message type is disable
   *
   */
  virtual MBOOL setTransform(MUINT32 const u4Transform,
                             MUINT32 const u4Transform2) = 0;

  /**
   * @brief Set the crop ROI of the source image
   *
   * @details
   *
   * @note
   *
   * @param[in] rCropRect: The region of interest of the source image
   *
   * @return
   * -   MTRUE indicates the notify message type is enable;
   * -   MFALSE indicates the notify message type is disable
   *
   */
  virtual MBOOL setCropROI(MRect const rCropRect) = 0;

  /**
   * @brief Set the crop ROI of the source image
   *
   * @details
   *
   * @note
   *
   * @param[in] rCropRect: The region of interest of the source image
   * @param[in] rCropRect2: The region2 of interest of the source image
   *
   * @return
   * -   MTRUE indicates the notify message type is enable;
   * -   MFALSE indicates the notify message type is disable
   *
   */
  virtual MBOOL setCropROI(MRect const rCropRect,
                           MRect const rCropRect2) = 0;

  /**
   * @brief Set the encode param of the jpeg
   *
   * @details
   * This function only need to call if the target image is eImgFmt_JPEG
   * @note
   *
   * @param[in] u4IsSOI: Is embedded the start of image header into Jpeg
   * @param[in] u4Quality: The jpeg encode quality factory 0 ~ 100
   * @param[in] eCodecType: one of JPEGENC_HW_FIRST or JPEGENC_SW
   *                        should be set
   *                        If JPEGENC_HW_FIRST is set, SImager will check
   *                        if hw codec available and then use it. If not,
   *                        sw codec is used instead.
   *                        Once the JPEGENC_SW is set, it will use sw codec
   *                        to encode.
   * @param[in] u4BsOffset: When encoder uses fd as input parameter, it needs to
   * know the offset of the start image container address.
   *
   * @return
   * -   MTRUE indicates the notify message type is enable;
   * -   MFALSE indicates the notify message type is disable
   *
   */
  virtual MBOOL setEncodeParam(MUINT32 const u4IsSOI,
                               MUINT32 const u4Quality,
                               MUINT32 const eCodecType = JPEGENC_HW_FIRST,
                               MBOOL const isSrcBufNeedFlush = MTRUE,
                               size_t const u4BsOffset = 0) = 0;

 public:  //// info
};

////////////////////////////////////////////////////////////////////////////////
};      // namespace NSSImager
};      // namespace NSCam
#endif  //  INCLUDE_MTKCAM_CORE_UTILS_SIMAGER_ISIMAGER_H_
