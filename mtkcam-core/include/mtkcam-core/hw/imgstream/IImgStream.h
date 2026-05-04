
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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_IIMGSTREAM_H_
#define INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_IIMGSTREAM_H_
//
#include <mtkcam-core/hw/imgstream/IImgStreamDef.h>
#include <mtkcam-core/hw/imgstream/ImgPortDef.h>
#include <mtkcam-core/hw/imgstream/eightcc.h>
#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <list>
#include <map>
#include <memory>
#include <vector>

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 * @class IImgStream
 * @brief Post Processing Interface for IMG Stream.
 * @details
 * The data path will be Mem --> IMG --> Mem.
 *
 ******************************************************************************/
class IImgStream {
 protected:  ////                    Instantiation.
  virtual ~IImgStream() {}

 public:
  /**
   * @brief Create the instance
   *
   * @details
   *
   * @note
   *
   * @return
   * An instance to this class.
   *
   */
  static std::shared_ptr<IImgStream> createInstance(const EIGHTCC& UserId);

  template <size_t N>
  static std::shared_ptr<IImgStream> createInstance(const char (&UserId)[N]) {
    return createInstance(EIGHTCC(UserId));
  }

  /**
   * @brief init the pipe
   *
   * @details
   *
   * @note
   *
   * @param[in] mSecTag of UserParam: info driver to allocate security working
   * buffer
   *
   * @param[in] mBatchNum of UserParam: SMVR memory batch Number
   *
   * @return
   * - MTRUE indicates success;
   * - MFALSE indicates failure
   */
  virtual MBOOL init(const ImgInitParam& rUserParam = ImgInitParam()) = 0;

  /**
   * @brief uninit the pipe
   *
   * @details
   *
   * @note
   *
   * @param[in] szCallerName: caller name.
   *
   * @return
   * - MTRUE indicates success;
   * - MFALSE indicates failure
   */
  virtual MBOOL uninit() = 0;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  // Buffer Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  /**
   * @brief getFrameSyncToken
   *
   * @details
   *   if the token is not enough, the user will wait for avaiable frame sync.
   * the user will be blocked by this function
   *
   * @note
   *
   * @param[in] NONE
   * buffer
   *
   * @return
   * - if value is -1, the token is invalid. the others is valid.
   */
  static MUINT32 getFrameSyncToken();

  /**
   * @brief getFrameSyncToken
   *
   * @details
   *   if the token is not enough, the user will wait for avaiable frame sync.
   * the user will be blocked by this function
   *
   * @note
   *
   * @param[in] NeedTokenNum: how many frame sync token you need
   *
   * @return
   * - TokenList: a list is empty if frame sync is not enough. or a list include
   * a number of frame sync whihch you provide
   */
  static std::list<MUINT32> getFrameSyncToken(MUINT32 NeedTokenNum);

  /**
   * @brief En-queue a request into the pipe.
   *
   * @details
   *
   * @note
   *
   * @param[in] rParams: Reference to a request of IMGParams structure.
   *
   * @return
   * - MTRUE indicates success;
   * - MFALSE indicates failure
   */
  virtual MBOOL enque(const std::shared_ptr<const ImgParams>& pParams) = 0;

  /**
   * @query  IMG_PORT_ME_IMGSTATI size
   *
   * @details
   *     you can get buffer size of IMG_PORT_ME_IMGSTATI to allocate related
   * ImgageBuffer
   *
   * @return
   * - if the ImgPortIdx doesn't be supported in this function, we will return
   * 0.
   */
  static MUINT32 querySttPortByteSize(IMG_PORT ImgPortIdx);

  /**
   * @registerImgFd fd to set up dma buffer in cahce list of kernel
   *  It can help you increase the speed when the Imgage buffer first is
   * used in ImgStream
   * @details
   * We use the fd to get dma buffer and We use dma buffer to get iova address.
   * Record the iova address in cache list of kernel. When user call enque
   * functoin , the kernel part will check fd is existed in cache list or not.
   * If the fd is register already, the enque function will use it directly to
   * save coversion time
   *
   * @return
   * - NONE
   *
   */

  static void registerImgFd(int fd);
  /**
   * @unregister fd to clean dma buffer in cahce list of kernel
   * It can avoid to meet iova leakage when you run mtbf or stress test
   * @details
   *
   * @return
   * - NONE
   */

  static void unRegisterImgFd(int fd);

  /**
   * @register image buffer to do pre map in kernel in order to reduce enque
   * time. It can help you increase the speed when the Imgage buffer first is
   * used in ImgStream
   * @details
   * We use the fd to get dma buffer and We use dma buffer to get iova address.
   * Record the iova address in cache list of kernel. When user call enque
   * functoin , the kernel part will check fd is existed in cache list or not.
   * If the fd is register already, the enque function will use it directly to
   * save coversion time
   *
   * @return
   * - NONE
   *
   */
  static void registerImgBuf(const mcam::IImageBuffer* Img);
  /**
   * @unregister image buffer to clean dma buffer in cahce list of kernel
   * It can avoid to meet iova leakage when you run mtbf or stress test
   * @details
   *
   * @return
   * - NONE
   */
  static void unRegisterImgBuf(const mcam::IImageBuffer* Img);

  /*
   * @register image buffer vector to do pre map in kernel in order to reduce
   * enque time. It can help you increase the speed when the Imgage buffer first
   * is used in ImgStream
   * @details
   * We use the fd to get dma buffer and We use dma buffer to get iova address.
   * Record the iova address in cache list of kernel. When user call enque
   * functoin , the kernel part will check fd is existed in cache list or not.
   * If the fd is register already, the enque function will use it directly to
   * save coversion time
   *
   * @return
   * - NONE
   *
   */
  static void registerImgBufVec(const std::vector<mcam::IImageBuffer*>& Imgvec);

  /**
   * @unregister image buffer vector to clean dma buffer in cahce list of kernel
   * It can avoid to meet iova leakage when you run mtbf or stress test
   * @details
   *
   * @return
   * - NONE
   */
  static void unRegisterImgBufVec(
      const std::vector<mcam::IImageBuffer*>& Imgvec);

  /**
     * @register SMVR image buffer to nofity imgstream prepare SMVR working buffer.
     * Let Imgsys do dynamic memory switch
     * @details
     * We use the param to decide the imgsys working buffer size for normal flow
     * or SMVR flow. We can reasonable control of memory to avoid the waste
     * of memory.
     * @return
     * - NONE
     *
     */
    static int NotifyImgConfigure(ImgNotify mNorifyParam);

  /**
   * @query IMGSYS information, include DIP version...etc
   *
   * @details
   *
   * @note
   *
   *
   * @return
   * - get a map which inlcudes all imginfoenum and mapping value.
   * - if you can't get the value from this map, it represents that this enum is
   * not supported.
   */
  static std::map<IMG_SYS_INFO_ENUM, MUINT32> queryImgsysInfo();

  /**
   * @query IMGSYS information by using specific IMG_SYS_INFO_ENUM
   *
   * @details
   *
   * @note
   *
   * @ImgInfo
   *    Input enum value(ImgInfo)
   *
   * @Value
   *    According to input enum value(ImgInfo) to return corresponding value
   *
   * @return
   * - MTRUE  indicates this enum is support according to differ chip.
   * - MFALSE indicates this enum is not support according to differ chip.
   */
  static MBOOL queryImgsysInfo(const IMG_SYS_INFO_ENUM ImgInfo, MUINT32& Value);

  /**
   * @query Port information, include whether need secuirty buffer or not,
   * support source crop or destination crop ...etc
   *
   * @details
   *
   * @note
   *
   *
   * @return
   * - MTRUE  indicates success;
   * - MFALSE indicates failure;
   */
  static std::map<IMG_PORT, PortCaps> queryPortInfo();

  /**
   * @query Port information, by using specific IMGPortIdx
   *
   * @details
   *
   * @note
   *
   *
   * @return
   * - MTRUE  indicates success;
   * - MFALSE indicates failure;
   */
  static PortCaps queryPortInfo(IMG_PORT PortIdx);

  /**
   * @query Port Align Size, by using specific IMGPortIdx, Format and X(width)
   * Size(unit: pixel)
   *
   * @details
   *
   * @note
   *
   *
   * @return
   * - PortAlignment
   * -
   */
  static PortAlignment queryPortFmtAlignment(IMG_PORT PortIdx,
                                             NSCam::EImageFormat eImgFmt,
                                             MUINT32 Width = 0,
                                             MUINT32 Height = 0);

  /**
   * @query Port format support or not by using specific IMGPortIdx and Format
   *
   * @details
   *
   * @note
   *
   *
   * @return
   * - MTRUE indicates this format is support in specific PortIdx;
   * - MFALSE indicates this format is not support in specific PortIdx;
   */
  static MBOOL queryPortFmtSupport(IMG_PORT PortIdx,
                                   NSCam::EImageFormat eImgFmt);
};

/******************************************************************************
 *
 ******************************************************************************/
};      // namespace NSImgStream
};      // namespace NSCam
#endif  // INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_IIMGSTREAM_H_
