/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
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
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek Software")
 * have been modified by MediaTek Inc. All revisions are subject to any receiver's
 * applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE") RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION,
TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS PRINCIPLES.
 ************************************************************************************************/
#ifndef UTILS_SIMAGER_HEIFCODEC_HEIFCODEC_H_
#define UTILS_SIMAGER_HEIFCODEC_HEIFCODEC_H_

#include <memory>

#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-halif/def/BuiltinTypes.h"
#include "mtkcam-halif/def/UITypes.h"
#include "mtkcam-halif/def/ImageFormat.h"
#include "heic_enc_pipe.h"  // NOLINT

namespace mcam {
class IImageBuffer;
}  // namespace mcam
namespace NSCam {
namespace NSSImager {
/******************************************************************************
 * Interface of Heif Codec
 ******************************************************************************/
class HeifCodec {
 public:  ////    Constructor/Destructor.
    HeifCodec();

 public:  ////    Operations.
    /*
     *  Heif Codec , the functionality is used to encode heif
     *
     *  Params:
     *      rSrcBufInfo
     *      [I] The image buffer info of the input image
     *
     *      rDstBufInfo
     *      [I] The image buffer info of the output image
     *
     *      u4Quality
     *      [I] The Heif quality 1~100
     *
     *  Return:
     *      MTRUE indicates success; MFALSE indicates failure, and an error code
     *      can be retrived by getLastErrorCode().
     */
    MBOOL    encode(const mcam::IImageBuffer* pSrcBufInfo,
                    const mcam::IImageBuffer* pDstBufInfo,
                    MUINT32 u4Quality);
    MINT32   getLastErrorCode() const { return mi4ErrorCode; }
    MUINT32  getGridInfoOffset() const { return mu4GridInfoOffset; }

    static unsigned int getDstBufferSize(MSize srcSize, EImageFormat imgFmt);

 private:
    MBOOL encodeImpl(const mcam::IImageBuffer* pSrcBufInfo,
        MSize imgSize,
        const mcam::IImageBuffer* pDstBufInfo,
        MUINT32 u4Quality);
    MUINT32  mapToV4L2ColorPrimaries(mcam::Dataspace colorSpace);
    MUINT32  mapToV4L2ColorTransfer(mcam::Dataspace colorSpace);
    MUINT32  mapToV4L2ColorRange(mcam::Dataspace colorSpace);
    static MBOOL     mapToFmt(EImageFormat imgFmt,
        HEICEncHal::SrcFormat& encFmt);
    static MBOOL getAlignment(EImageFormat eFmt,
                        MUINT32* width,
                        MUINT32* height,
                        MUINT32* stride_width,
                        MUINT32* stride_height);
    static MBOOL checkIfNeedImgTransform(mcam::IImageBuffer const* pSrcBufInfo);
    static MBOOL allocYuvMem(std::shared_ptr<mcam::IImageBuffer>& pBuf,
        MSize const& align_imgSize,
        int const format,
        MSize const& imgSize,
        MINT32 const colorSpace);

 private:
    MINT32   mi4ErrorCode;
    MUINT32  mu4DumpFlag;
    MUINT32  mu4GridInfoOffset;
    MBOOL    mEnableLog;
};

}  // namespace NSSImager
}  // namespace NSCam

#endif  // UTILS_SIMAGER_HEIFCODEC_HEIFCODEC_H_
