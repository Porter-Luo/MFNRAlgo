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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#ifndef PIPELINE_HWNODE_P2_P2_HEADER_H_
#define PIPELINE_HWNODE_P2_P2_HEADER_H_

#include <camera_custom_eis.h>
#include <camera_custom_nvram.h>
#include <isphal/IspControls.h>               // IspPerframeControl

#include <list>
#include <map>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <vector>

#include "mtkcam-core/custom/ExifFactory.h"
#include "mtkcam-interfaces/feature/utils/DebugTimer.h"
#include "mtkcam-core/feature/utils/p2/P2Trace.h"
#include "mtkcam-core/utils/SImager/IImageTransform.h"
#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/feature/eis/eis_type.h"
#include "mtkcam-interfaces/feature/lmv/lmv_ext.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/pipeline/hwnode/StreamId.h"
#include "mtkcam-interfaces/pipeline/pipeline/IPipelineNode.h"
#include "mtkcam-interfaces/utils/exif/DebugExifUtils.h"
#include "mtkcam-interfaces/utils/hw/HwTransform.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/DebugDrawID.h"
#include "mtkcam-interfaces/utils/std/DebugScanLine.h"
#include "mtkcam-interfaces/utils/std/common.h"

#include "mtkcam-core/feature/utils/log/ILogger.h"
#include "mtkcam-core/feature/utils/log/LogString.h"
#include "mtkcam-core/feature/utils/p2/P2Pack.h"
#include "mtkcam-core/feature/utils/p2/P2Util.h"

#if MTK_CAM_NEW_NVRAM_SUPPORT
#include "mtkcam-core/utils/mapping_mgr/cam_idx_mgr.h"
#endif

#pragma push_macro("LOG_TAG")
#undef LOG_TAG
#define LOG_TAG "MtkCam/P2"
#include "../MyUtils.h"
#pragma pop_macro("LOG_TAG")

#include "P2_DebugControl.h"

#ifndef NEW_NODE
#define EIS_REGION_INDEX_MAX_GMV (EIS_REGION_INDEX_LWTS + 1)
#endif  // NEW_NODE

using NSCam::DebugExifUtils;
using NSCam::eTransform_ROT_90;
using mcam::IImageBuffer;
using mcam::IImageBufferHeap;
using NSCam::IMetadata;
using NSCam::MPoint;
using NSCam::MPointF;
using NSCam::MRect;
using NSCam::MRectF;
using NSCam::MSize;
using NSCam::MSizeF;
using NSCam::SENSOR_VHDR_MODE_NONE;
using NSCam::Type2Type;

using NSCam::StreamId_T;
using NSCam::v3::div_round;
using NSCam::v3::IImageStreamBuffer;
using NSCam::v3::IImageStreamInfo;
using NSCam::v3::IMetaStreamBuffer;
using NSCam::v3::IMetaStreamInfo;
using NSCam::v3::IStreamBuffer;
using NSCam::v3::IStreamBufferSet;
using NSCam::v3::IStreamInfo;
using NSCam::v3::IUsersManager;
using NSCam::v3::OpaqueReprocUtil;
using NSCam::v3::simpleTransform;
using NSCam::v3::STREAM_BUFFER_STATUS;
using NSCam::v3::vector_f;
using NSCam::v3::pipeline::IPipelineFrame;
using NSCam::v3::pipeline::IPipelineNode;
using NSCam::v3::pipeline::IPipelineNodeCallback;
using IOMap = NSCam::v3::pipeline::IOMap;
using StreamIdSets = NSCam::v3::pipeline::StreamIdSets;

using NSCam::NSSImager::IImageTransform;

using mtk::isphal::v1_0::IspPerframeControl;

using NSCamHW::HwMatrix;
using NSCamHW::HwTransHelper;

using NSCam::Feature::ILog;
using NSCam::Feature::spToILog;
using NSCam::Feature::P2Util::Cropper;
using NSCam::NSCamFeature::LogString;

using NSCam::Feature::P2Util::allocateRegBuffer;
using NSCam::Feature::P2Util::CROP_IMG2O;
using NSCam::Feature::P2Util::CROP_IMG3O;
using NSCam::Feature::P2Util::CROP_IMGO;
using NSCam::Feature::P2Util::CROP_WDMAO;
using NSCam::Feature::P2Util::CROP_WROTO;
using NSCam::Feature::P2Util::DMAConstrain;
using NSCam::Feature::P2Util::IMG_TYPE;
using NSCam::Feature::P2Util::IMG_TYPE_DISPLAY;
using NSCam::Feature::P2Util::IMG_TYPE_EXTRA;
using NSCam::Feature::P2Util::IMG_TYPE_FD;
using NSCam::Feature::P2Util::IMG_TYPE_FULL;
using NSCam::Feature::P2Util::IMG_TYPE_PHYSICAL;
using NSCam::Feature::P2Util::IMG_TYPE_RECORD;
using NSCam::Feature::P2Util::IMG_TYPE_VSS;
using NSCam::Feature::P2Util::IMG_TYPE_THUMBNAIL;
using NSCam::Feature::P2Util::IMG_TYPE_UNKNOWN;
using NSCam::Feature::P2Util::P2_BATCH_SMVR;
using NSCam::Feature::P2Util::P2_CAPTURE;
using NSCam::Feature::P2Util::P2_DUMMY;
using NSCam::Feature::P2Util::P2_DUMP_DEBUG;
using NSCam::Feature::P2Util::P2_DUMP_NDD;
using NSCam::Feature::P2Util::P2_DUMP_NONE;
using NSCam::Feature::P2Util::P2_DUMP_PER_FRAME;
using NSCam::Feature::P2Util::P2_HS_VIDEO;
using NSCam::Feature::P2Util::P2_PHOTO;
using NSCam::Feature::P2Util::P2_PREVIEW;
using NSCam::Feature::P2Util::P2_TIMESHARE_CAPTURE;
using NSCam::Feature::P2Util::P2_UNKNOWN;
using NSCam::Feature::P2Util::P2_VIDEO;
using NSCam::Feature::P2Util::P2AppStreamInfo;
using NSCam::Feature::P2Util::P2ConfigInfo;
using NSCam::Feature::P2Util::P2Data;
using NSCam::Feature::P2Util::P2DataObj;
using NSCam::Feature::P2Util::P2DumpType;
using NSCam::Feature::P2Util::P2Flag;
using NSCam::Feature::P2Util::P2FrameData;
using NSCam::Feature::P2Util::P2Info;
using NSCam::Feature::P2Util::P2InfoObj;
using NSCam::Feature::P2Util::P2IO;
using NSCam::Feature::P2Util::P2IOPack;
using NSCam::Feature::P2Util::P2Res;
using NSCam::Feature::P2Util::P2DebugData;
using NSCam::Feature::P2Util::P2NDD;
using NSCam::Feature::P2Util::DrawIDData;
using NSCam::Feature::P2Util::P2Pack;
using NSCam::Feature::P2Util::P2PlatInfo;
using NSCam::Feature::P2Util::P2SensorData;
using NSCam::Feature::P2Util::P2SensorInfo;
using NSCam::Feature::P2Util::P2Type;
using NSCam::Feature::P2Util::P2UsageHint;
using NSCam::Feature::P2Util::PQCtrl;
using NSCam::Feature::P2Util::readbackBuf;
using NSCam::Feature::P2Util::releaseRegBuffer;

using NSCam::Feature::P2Util::GroupInID;
using NSCam::Feature::P2Util::GroupInSize;
using NSCam::Feature::P2Util::P2InInfo;

// #define CROP_IMGO  1
// #define CROP_IMG2O 1
// #define CROP_IMG3O 1
// #define CROP_WDMAO 2
// #define CROP_WROTO 3

#endif  // PIPELINE_HWNODE_P2_P2_HEADER_H_
