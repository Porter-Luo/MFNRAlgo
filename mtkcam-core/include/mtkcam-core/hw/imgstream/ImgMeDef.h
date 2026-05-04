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

#ifndef INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_IMGMEDEF_H_
#define INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_IMGMEDEF_H_

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {

enum ME_SCENARIO { EME_MODE_3PASS = 0, EME_MODE_1PASS, EME_MODE_BATCH };

enum ME_MODE { EME_MODE_0 = 0, EME_MODE_1, EME_MODE_2, EME_MODE_3 };

/*
enum ME_PORTIDX
{
    IMG_PORT_L0_IMG0 = 0,
    IMG_PORT_L0_IMG1,
    IMG_PORT_L0_IMG2,
    IMG_PORT_L0_IMG3,
    IMG_PORT_L0_IMG4,
    IMG_PORT_L1_IMG0,
    IMG_PORT_L1_IMG1,
    IMG_PORT_L1_IMG2,
    IMG_PORT_L1_IMG3,
    IMG_PORT_L1_IMG4,
    IMG_PORT_MMG_MIL,
    IMG_PORT_L0_FMB,
    IMG_PORT_L1_FMB,
    IMG_PORT_L0_RMV,
    IMG_PORT_L1_RMV,
    IMG_PORT_L0_WMV0,
    IMG_PORT_L0_WMV1,
    IMG_PORT_L0_WMV2,
    IMG_PORT_L0_WMV3,
    IMG_PORT_L1_WMV0,
    IMG_PORT_L1_WMV1,
    IMG_PORT_L1_WMV2,
    IMG_PORT_L1_WMV3,
    IMG_PORT_CONF0,
    IMG_PORT_CONF1,
    IMG_PORT_CONF2,
    IMG_PORT_CONF3,
    IMG_PORT_WMAPX0,
    IMG_PORT_WMAPX1,
    IMG_PORT_WMAPX2,
    IMG_PORT_WMAPX3,
    IMG_PORT_WMAPY0,
    IMG_PORT_WMAPY1,
    IMG_PORT_WMAPY2,
    IMG_PORT_WMAPY3,
    IMG_PORT_FMV0,
    IMG_PORT_FMV1,
    IMG_PORT_FMV2,
    IMG_PORT_FMV3,
    IMG_PORT_LCM,
    IMG_PORT_STA,
};
*/

/******************************************************************************
 *
 ******************************************************************************/
};      // namespace NSImgStream
};      // namespace NSCam
#endif  // INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_IMGMEDEF_H_
