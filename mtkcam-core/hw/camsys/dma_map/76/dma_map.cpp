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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#include "include/mtkcam-core/hw/camsys/dma_map/dma_map.h"

#include <stdint.h>
#include <unordered_map>

#include "mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h"
#include "mtkcam-interfaces/hw/camsys/P1_dma.h"
#include "mtkcam-core/hw/camsys/dma_map/private_dma.h"

namespace NSCam {
namespace camsys {
namespace p1dma {

const std::unordered_map<uint16_t, NSCam::camsys::pipemgr::isp7::NodeId>
  StreamPortMap = {
    {FULL_RAW   , NSCam::camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM },
    {FD         , NSCam::camsys::pipemgr::isp7::NODE_ID_RZH1N2TO_1  },
    {ME         , NSCam::camsys::pipemgr::isp7::NODE_ID_DRZS4NO_3   },
#if (!NO_DPE)
    {DEPTH      , NSCam::camsys::pipemgr::isp7::NODE_ID_DRZS4NO_1   },
#endif
    {AI_TRACKING, NSCam::camsys::pipemgr::isp7::NODE_ID_RZH1N2TO_3  },
    {YUV_R1     , NSCam::camsys::pipemgr::isp7::NODE_ID_YUVO_1      },
    {YUV_R2     , NSCam::camsys::pipemgr::isp7::NODE_ID_YUVO_2      },
    {YUV_R3     , NSCam::camsys::pipemgr::isp7::NODE_ID_YUVO_3      },
    {YUV_R4     , NSCam::camsys::pipemgr::isp7::NODE_ID_YUVO_4      },
    {YUV_R5     , NSCam::camsys::pipemgr::isp7::NODE_ID_YUVO_5      },
    {FULL_YUV   , NSCam::camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM },
    {RAWI       , NSCam::camsys::pipemgr::isp7::NODE_ID_RAWI_2      },
    {SV_IMGO_1  , NSCam::camsys::pipemgr::isp7::NODE_ID_SVIMGO_1    },
    {RGBW_BAYER , NSCam::camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM },
    {RGBW_W     , NSCam::camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM },
    {DRZB2N_R1  , NSCam::camsys::pipemgr::isp7::NODE_ID_DRZB2NO_1   },
    {CAMSV_MAIN , NSCam::camsys::pipemgr::isp7::NODE_ID_SV_MAIN_STREAM },
    {CAMSV_EXT_MAIN0, NSCam::camsys::pipemgr::isp7::NODE_ID_SV_EXT_STREAM },
    {CAMSV_EXT_MAIN1, NSCam::camsys::pipemgr::isp7::NODE_ID_SV_EXT_STREAM },
  };

const std::unordered_map<uint16_t, NSCam::camsys::pipemgr::isp7::NodeId>
  PrivateDmaMap = {
    {camcoordinator::CFG,     pipemgr::isp7::NODE_ID_META_STATS_CFG },
    {camcoordinator::Meta0,   pipemgr::isp7::NODE_ID_META_STATS_0 },
    {camcoordinator::Meta1,   pipemgr::isp7::NODE_ID_META_STATS_1 },
    {camcoordinator::AiAwb,   pipemgr::isp7::NODE_ID_RZH1N2TO_2 },
    {camcoordinator::CamSV,   pipemgr::isp7::NODE_ID_SV_MAIN_STREAM },
    {camcoordinator::RAWI,    pipemgr::isp7::NODE_ID_RAWI_2 },
    {camcoordinator::MRaw0,   pipemgr::isp7::NODE_ID_MRAW_META_STATS_0 },
    {camcoordinator::MRawCFG, pipemgr::isp7::NODE_ID_MRAW_META_STATS_CFG },
    {camcoordinator::ExtMeta0, pipemgr::isp7::NODE_ID_EXTMETA_STATS_0},
    {camcoordinator::IMGO,     pipemgr::isp7::NODE_ID_PURE_RAW},
  };

const std::unordered_map<uint16_t, const char*>
  NodeIdName = {
    {FULL_RAW   , "MAIN_STREAM" },
    {FD         , "RZH1N2TO_1"  },
    {ME         , "DRZS4NO_3"   },
#if (!NO_DPE)
    {DEPTH      , "DRZS4NO_1"   },
#endif
    {AI_TRACKING, "RZH1N2TO_3"  },
    {YUV_R1     , "YUVO_1"      },
    {YUV_R2     , "YUVO_2"      },
    {YUV_R3     , "YUVO_3"      },
    {YUV_R4     , "YUVO_4"      },
    {YUV_R5     , "YUVO_5"      },
    {RGBW_BAYER , "MAIN_STREAM_BAYER" },
    {RGBW_W     , "MAIN_STREAM_W"     },
    {CAMSV_QBIN , "CAMSV_QBIN"  },
  };

const bool MultiFDDeviceSupport = true;
#if (!NO_RGBW)
const bool IsRGBWSupport = true;
#else
const bool IsRGBWSupport = false;
#endif

bool isPureRawDeviceSupported() {
  return true;
}

#if (!NO_ADL)
const bool IsADLSupport = true;
#else
const bool IsADLSupport = false;
#endif

}  // namespace p1dma
}  // namespace camsys
}  // namespace NSCam
