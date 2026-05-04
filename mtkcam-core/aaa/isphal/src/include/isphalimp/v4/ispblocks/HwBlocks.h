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

#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_ISPBLOCKS_HWBLOCKS_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_ISPBLOCKS_HWBLOCKS_H_

#include <ispblocks/HwBlockAKS.h>
#include <ispblocks/HwBlockBPC.h>
#include <ispblocks/HwBlockC2G.h>
#include <ispblocks/HwBlockCAC.h>
#include <ispblocks/HwBlockCCM.h>
#include <ispblocks/HwBlockCNR.h>
#include <ispblocks/HwBlockBOK.h>
#include <ispblocks/HwBlockDVGF.h>
#include <ispblocks/HwBlockDVP.h>
#include <ispblocks/HwBlockDVS.h>

#include <ispblocks/HwBlockCSMC.h>
#include <ispblocks/HwBlockCSMCS.h>

#include <ispblocks/HwBlockDGN.h>
#include <ispblocks/HwBlockDM.h>
#include <ispblocks/HwBlockRNR.h>
#include <ispblocks/HwBlockRGBWM.h>

#include <ispblocks/HwBlockDRZF2N.h>
#include <ispblocks/HwBlockDRZH2N.h>
#include <ispblocks/HwBlockDRZS4N.h>
#include <ispblocks/HwBlockDRZS8T.h>
#include <ispblocks/HwBlockDRZ8T.h>
#include <ispblocks/HwBlockTCC.h>
#include <ispblocks/HwBlockURZ6T.h>

#include <ispblocks/HwBlockEE.h>

#include <ispblocks/HwBlockFUS.h>
#include <ispblocks/HwBlockG2C.h>
#include <ispblocks/HwBlockGGM.h>
#include <ispblocks/HwBlockHLR.h>
#include <ispblocks/HwBlockHPX.h>

#include <ispblocks/HwBlockIGGM.h>

#include <ispblocks/HwBlockLSC.h>
#include <ispblocks/HwBlockLTM.h>
#include <ispblocks/HwBlockLTMS.h>

#include <ispblocks/HwBlockCBN.h>

#include <ispblocks/HwBlockNDG.h>
#include <ispblocks/HwBlockOBC.h>
#include <ispblocks/HwBlockOBCSYNC.h>
#include <ispblocks/HwBlockQBPC.h>
#include <ispblocks/HwBlockHDBPC.h>
#include <ispblocks/HwBlockNBPC.h>
#include <ispblocks/HwBlockHDRM.h>
#include <ispblocks/HwBlockNRM.h>
#include <ispblocks/HwBlockQRM.h>

#include <ispblocks/HwBlockREC.h>

#include <ispblocks/HwBlockSNR.h>
#include <ispblocks/HwBlockSNRS.h>
#include <ispblocks/HwBlockTCY.h>
#include <ispblocks/HwBlockCGN.h>
#include <ispblocks/HwBlockTDSHP.h>

#include <ispblocks/HwBlockTNC.h>
#include <ispblocks/HwBlockTNCS.h>
#include <ispblocks/HwBlockTCYS.h>
#include <ispblocks/HwBlockME.h>
#include <ispblocks/HwBlockMM.h>
#include <ispblocks/HwBlockMSYUV.h>
#include <ispblocks/HwBlockTNR.h>

#include <ispblocks/HwBlockSLK.h>

#include <ispblocks/HwBlockDFE.h>
#include <ispblocks/HwBlockFM.h>
#include <ispblocks/HwBlockQMLS.h>
#include <ispblocks/HwBlockHDQMLS.h>

#include <ispblocks/HwBlockTypeHelper.h>
#include <ispblocks/HwBlockWB.h>

#include <ispblocks/HwBlockWPE.h>

#include <ispblocks/HwBlockFBW.h>

#include <ispblocks/SwBlockFace.h>
#include <ispblocks/SwBlockToneGain.h>
#include <ispblocks/SwBlockQueryIdx.h>

#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_ISPBLOCKS_HWBLOCKS_H_
