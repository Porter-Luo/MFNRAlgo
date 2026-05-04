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

#include "../utils/ulog/ULogTable.h"  // cpplint's rule

#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <cstring>

#include "mtkcam-interfaces/utils/std/ULogDef.h"

// #define ULOG_EVALUATE_HASH

namespace NSCam {
namespace Utils {
namespace ULog {

alignas(256) constexpr ModuleNameItem MODULE_NAME_TABLE[] = {
    // Module name must be match regular expression [A-Za-z0-9_]+
    // Please group by layers

    /* Operation Shepherd Annoncement: PLEASE BE NOTED!!!
     * The ULog_IDs in this category are no longer in use due to
     * re-categorization, whichever files used this tag indicates
     * that you haven't migrate your ULog_ID to new category yet,
     * hence no logs are allowed to be printed
     */
    {MOD_PHASED_OUT, "PhasedOut"},
    // These are legacy ulog moduleIds, should be modified or phase out
    {MOD_CAMDEV3_IMP, "CameraDevice3"},
    {MOD_APP_STREAM_MGR, "AppStreamMgr"},
    {MOD_DPTZ_DEVICE, "DPTZ"},
    {MOD_LOWLATENCY_DEVICE, "LowLatency"},
    {MOD_POSTPROC_DEVICE, "PostProcDevice"},
    {MOD_PIPELINE_MODEL_CAPTURE, "PipelineModelCapture"},
    {MOD_SMVR_PIPELINE_MODEL, "SMVRPipelineModel"},
    {MOD_STREAM_PIPELINE_MODEL, "StreamPipelineModel"},
    {MOD_HW_NODE, "HwNode_unknown"},
    {MOD_P1_NODE, "P1Node"},
    {MOD_P1_NODE_2, "P1Node_2"},
    {MOD_P1_NODE_3, "P1Node_3"},
    {MOD_JPEG_NODE, "JpegNode"},
    {MOD_PREPROC_NODE, "PreProcNode"},
    {MOD_BASE_NODE, "BaseNode"},
    {MOD_3A_FRAMEWORK, "Hal3Av3"},
    {MOD_3A_FRAMEWORK_THREAD, "Hal3AFlowCtrl_thread"},
    {MOD_3A_FRAMEWORK_FLOW, "Hal3AFlowCtrl"},
    {MOD_3A_FRAMEWORK_RESULT, "ResultPool"},
    {MOD_3A_FRAMEWORK_IP_BASE, "Hal3ARaw"},
    {MOD_P2_CAP_PROC, "P2_CaptureProcessor"},
    {MOD_FPIPE_CAPTURE, "CaptureFeaturePipe"},
    {MOD_P2_BASIC_PROC, "P2_BasicProcessor"},
    {MOD_CAPTURE_ROOT, "C_Root"},
    {MOD_CAPTURE_RAW, "C_RAW"},
    {MOD_CAPTURE_BSS, "C_BSS"},
    {MOD_CAPTURE_P2A, "C_P2A"},
    {MOD_CAPTURE_MULTIFRAME, "C_MultiFrame"},
    {MOD_CAPTURE_DEPTH, "C_Depth"},
    {MOD_CAPTURE_BOKEH, "C_Bokeh"},
    {MOD_CAPTURE_FUSION, "C_Fusion"},
    {MOD_CAPTURE_MDP, "C_MDP"},
    {MOD_CAPTURE_FD, "C_FD"},
    {MOD_CAPTURE_YUV, "C_YUV"},
    {MOD_CAPTURE_YUV_1, "C_YUV_1"},
    {MOD_CAPTURE_YUV_2, "C_YUV_2"},
    {MOD_CAPTURE_YUV_3, "C_YUV_3"},
    {MOD_STREAMING_P2NR, "S_P2NR"},
    {MOD_STREAMING_P2SW, "S_P2SW"},
    {MOD_STREAMING_RSC, "S_RSC"},
    {MOD_STREAMING_MSS, "S_MSS"},
    {MOD_STREAMING_MSF, "S_MSF"},
    {MOD_STREAMING_FOV, "S_FOV"},
    {MOD_STREAMING_FOV_FEFM, "S_FOVFEFM"},
    {MOD_STREAMING_FOV_WARP, "S_FOVWarp"},
    {MOD_STREAMING_MDP, "S_MDP"},
    {MOD_FPNODE_SEQ_QUEUE, "SeqUtil"},
    {MOD_SFPIPE_DEPTH_ROOT, "D_ROOT"},
    {MOD_SFPIPE_DEPTH_P2A, "D_P2A"},
    {MOD_SFPIPE_DEPTH_FEFM, "D_FEFM"},
    {MOD_SFPIPE_DEPTH_N3D, "D_N3D"},
    {MOD_SFPIPE_DEPTH_ME, "D_ME"},
    {MOD_SFPIPE_DEPTH_WPE, "D_WPE"},
    {MOD_SFPIPE_DEPTH_DPE, "D_DPE"},
    {MOD_SFPIPE_DEPTH_DLDEPTH, "D_DLDEPTH"},
    {MOD_SFPIPE_DEPTH_GF, "D_GF"},
    {MOD_SFPIPE_DEPTH_GFAF, "D_GFAF"},
    {MOD_SFPIPE_DEPTH_SLANT, "D_SLANT"},
    {MOD_PD_HAL, "PD_HAL"},
    {MOD_LMV_HAL, "LMV"},
    {MOD_ASD_HAL, "ASD"},
    {MOD_LIB_MFNR, "Mfll"},
    {MOD_LIB_AINR, "Ainr"},
    {MOD_LIB_SWNR, "Swnr"},
    {MOD_LIB_HDR, "HDR"},
    {MOD_LIB_ZSDHDR, "ZSDHDR"},
    {MOD_LIB_DEPTH, "Depth"},
    {MOD_LIB_BOKEH, "Bokeh"},
    {MOD_LIB_FUSION, "Fusion"},
    {MOD_LIB_PUREBOKEH, "PureBokeh"},
    {MOD_ABF_ADAPT, "AbfAdapt"},
    {MOD_LIB_FB, "FaceBeautify"},
    {MOD_LIB_MSNR, "MSNR"},
    {MOD_LIB_AICOLOR, "AIColor"},
    {MOD_LIB_FR, "FaceRelight"},
    {MOD_FSC_HAL, "FSC"},
    {MOD_RSS_HAL, "RSS"},
    {MOD_HDR10, "HDR10"},
    {MOD_VENDOR_LIB_COMMON, "VendorLib"},
    {MOD_DRV_NORMAL_PIPE, "NormalPipe"},
    {MOD_DRV_CAMCAL, "DrvCamCal"},
    {MOD_DRV_RSC, "DrvRSC"},
    {MOD_DRV_FD, "DrvFD"},
    {MOD_DRV_DPE, "DrvDPE"},
    {MOD_DRV_WPE, "DrvWPE"},
    {MOD_DRV_OWE, "DrvOWE"},
    {MOD_DRV_MFB, "DrvMFB"},
    {MOD_DRV_MSS, "DrvMSS"},
    {MOD_DRV_MSF, "DrvMSF"},
    {MOD_DRV_LPCNR, "DrvLPCNR"},
    {MOD_DRV_COMMON, "Driver"},
    {MOD_IOPIPE_EVENT, "IoPipeEvent"},
    {MOD_MODULE_REGISTRY, "ModuleRegistry"},
    {MOD_CA, "CameraAlgorithm"},

    /* Let the legacy ULOG_IDs terminate here
     * Operation Shepherd ( After MT6985 ) is on duty since
     */

    {MOD_CAMERA_DEVICE, "CameraDevice"},
    {MOD_VSDOF_HAL, "VSDOFHal"},
    {MOD_VAINR_HAL, "VAINRHal"},
    {MOD_AOV_HAL, "AovHal"},
    {MOD_CUST_ZONE, "CustZone"},
    {MOD_CAMERA_HAL_SERVER, "CameraHalServer"},
    {MOD_SENSOR_CONTROL, "SensorControl"},
    {MOD_FEATURE_SETTING_POLICY, "FeatureSettingPolicy"},
    {MOD_PIPELINE_POLICY, "PipelinePolicy"},
    {MOD_PIPELINE_MODEL, "PipelineModel"},
    {MOD_PIPELINE_CONTEXT, "PipelineContext"},
    {MOD_PIPELINE_UTILITY, "PipelineUtility"},
    {MOD_DEFAULT_PIPELINE_MODEL, "DefaultPipelineModel"},
    {MOD_4CELL_PIPELINE_MODEL, "4CellPipelineModel"},
    {MOD_MULTICAM_PIPELINE_MODEL, "MulticamPipelineModel"},
    {MOD_MULTICAM_PROVIDER, "MulticamProvider"},
    {MOD_PIPELINE_ZSL, "Zsl"},
    {MOD_PIPELINE_BASE_NODE, "BaseNode"},
    {MOD_PIPELINE_JPEG_NODE, "JpegNode"},
    {MOD_PIPELINE_JPS_NODE, "JpsNode"},
    {MOD_PIPELINE_P1RAWPACK_NODE, "P1RawPackNode"},
    {MOD_PIPELINE_P2RAWPACK_NODE, "P2RawPackNode"},
    {MOD_PIPELINE_P2YUVPACK_NODE, "P2YuvPackNode"},
    {MOD_PIPELINE_PRERELEASE, "PreRelease"},
    {MOD_PIPELINE_HW_NODE, "HwNode_unknown"},
    {MOD_SFPIPE_DEPTH, "SFPipeDepth"},
    {MOD_ISP_PIPELINE_MODEL, "ISPPipelineModel"},
    {MOD_POSTPROC_BASE, "PostProcBase"},
    {MOD_POSTPROC_STREAM, "PostProcStream"},
    {MOD_POSTPROC_CAP, "PostProcCap"},
    {MOD_POSTPROC_WPE, "PostProcWPE"},
    {MOD_POSTPROC_BOKEH, "PostProcBokeh"},
    {MOD_POSTPROC_UTILITY, "PostProcUtility"},
    {MOD_POSTPROC_AIMEMC, "PostProcAIMemc"},
    {MOD_P1NODE_BASIC, "P1Node"},
    {MOD_P1NODE_BASIC + 1, "P1Node"},
    {MOD_P1NODE_BASIC + 2, "P1Node"},
    {MOD_P1NODE_BASIC + 3, "P1Node"},
    {MOD_P1NODE_BASIC + 4, "P1Node"},
    {MOD_P1NODE_BASIC + 5, "P1Node"},
    {MOD_P1NODE_BASIC + 6, "P1Node"},
    {MOD_P1NODE_BASIC + 7, "P1Node"},
    {MOD_PREPROC_NODE_BASIC, "PreProcNode"},
    {MOD_PREPROC_NODE_BASIC + 1, "PreProcNode"},
    {MOD_PREPROC_NODE_BASIC + 2, "PreProcNode"},
    {MOD_PREPROC_NODE_BASIC + 3, "PreProcNode"},
    {MOD_PREPROC_NODE_BASIC + 4, "PreProcNode"},
    {MOD_PREPROC_NODE_BASIC + 5, "PreProcNode"},
    {MOD_PREPROC_NODE_BASIC + 6, "PreProcNode"},
    {MOD_PREPROC_NODE_BASIC + 7, "PreProcNode"},
    {MOD_RAW16_NODE, "Raw16Node"},
    {MOD_RAW16_NODE + 1, "Raw16Node"},
    {MOD_RAW16_NODE + 2, "Raw16Node"},
    {MOD_RAW16_NODE + 3, "Raw16Node"},
    {MOD_RAW16_NODE + 4, "Raw16Node"},
    {MOD_RAW16_NODE + 5, "Raw16Node"},
    {MOD_RAW16_NODE + 6, "Raw16Node"},
    {MOD_RAW16_NODE + 7, "Raw16Node"},
    {MOD_CAMCTRL_BASIC, "CamCtrl"},
    {MOD_P1_SYNCHELPER, "SyncHelper"},
    {MOD_PIPEMGR_BASIC, "pipemgr"},
    {MOD_PIPEMGR_MC_BASIC, "pipemgr_mc"},
    {MOD_IPC_BASIC, "ipc"},
    {MOD_CA_BASIC, "ca"},
    {MOD_P1NODE_INTEGRITY, "P1Node"},
    {MOD_CAMCTRL_INTEGRITY, "CamCtrl"},
    {MOD_PREPROC_NODE_INTEGRITY, "PreProcNode"},
    {MOD_PIPEMGR_INTEGRITY, "pipemgr"},
    {MOD_PIPEMGR_MC_INTEGRITY, "pipemgr_mc"},
    {MOD_IPC_INTEGRITY, "ipc"},
    {MOD_CA_INTEGRITY, "ca"},
    {MOD_P1NODE_QUALITY, "P1Node"},
    {MOD_CAMCTRL_QUALITY, "CamCtrl"},
    {MOD_PREPROC_NODE_QUALITY, "PreProcNode"},
    {MOD_PIPEMGR_QUALITY, "pipemgr"},
    {MOD_PIPEMGR_MC_QUALITY, "pipemgr_mc"},
    {MOD_IPC_QUALITY, "ipc"},
    {MOD_CA_QUALITY, "ca"},
    {MOD_P1NODE_REQUEST, "P1Node"},
    {MOD_CAMCTRL_REQUEST, "CamCtrl"},
    {MOD_PREPROC_NODE_REQUEST, "PreProcNode"},
    {MOD_PIPEMGR_REQUEST, "pipemgr"},
    {MOD_PIPEMGR_MC_REQUEST, "pipemgr_mc"},
    {MOD_IPC_REQUEST, "ipc"},
    {MOD_CA_REQUEST, "ca"},
    {MOD_P1NODE_RESULT, "P1Node"},
    {MOD_CAMCTRL_RESULT, "CamCtrl"},
    {MOD_PREPROC_NODE_RESULT, "PreProcNode"},
    {MOD_PIPEMGR_RESULT, "pipemgr"},
    {MOD_PIPEMGR_MC_RESULT, "pipemgr_mc"},
    {MOD_IPC_RESULT, "ipc"},
    {MOD_CA_RESULT, "ca"},
    {MOD_P1NODE_CAT, "P1Node"},
    {MOD_CAMCTRL_CAT, "CamCtrl"},
    {MOD_PREPROC_NODE_CAT, "PreProcNode"},
    {MOD_PIPEMGR_CAT, "pipemgr"},
    {MOD_PIPEMGR_MC_CAT, "pipemgr_mc"},
    {MOD_IPC_CAT, "ipc"},
    {MOD_CA_CAT, "ca"},
    {MOD_HAL3A_BASIC, "Hal3ABasic"},
    {MOD_ISP_HAL_SERVER, "HalIspHalServer"},
    {MOD_HALIPC_BASIC, "HalIPCBasic"},
    {MOD_IMGSENSOR_BASIC, "ImgsensorBasic"},
    {MOD_ISP_PSD_BASIC, "IspPsdBasic"},
    {MOD_HAL3A_INTEGRITY, "Hal3AIntegrity"},
    {MOD_HALISP_INTEGRITY, "HalIspIntegrity"},
    {MOD_HALIPC_INTEGRITY, "HalIPCIntegrity"},
    {MOD_HALFLICKER_INTEGRITY, "HalFlickerIntegrity"},
    {MOD_HALSENSOR_INTEGRITY, "HalSensorIntegrity"},
    {MOD_HALFLASH_INTEGRITY, "HalFlashIntegrity"},
    {MOD_AF_INTEGRITY, "AFIntegrity"},
    {MOD_PDAF_INTEGRITY, "PDAFIntegrity"},
    {MOD_ISP_PSD_INTEGRITY, "IspPsdIntegrity"},
    {MOD_HAL3A_QUALITY, "Hal3AQuality"},
    {MOD_HALISP_QUALITY, "HalIspQuality"},
    {MOD_HALIPC_QUALITY, "HalIPCQuality"},
    {MOD_HALFLICKER_QUALITY, "HalFlickerQuality"},
    {MOD_HALSENSOR_QUALITY, "HalSensorQuality"},
    {MOD_HALFLASH_QUALITY, "HalFlashQuality"},
    {MOD_AF_QUALITY, "AFQuality"},
    {MOD_PDAF_QUALITY, "PDAFQuality"},
    {MOD_ISP_PSD_QUALITY, "IspPsdQuality"},
    {MOD_HAL3A_REQUEST, "Hal3ARequest"},
    {MOD_HALISP_REQUEST, "HalIspRequest"},
    {MOD_HALIPC_REQUEST, "HalIPCRequest"},
    {MOD_HALFLICKER_REQUEST, "HalFlickerRequest"},
    {MOD_HALSENSOR_REQUEST, "HalSensorRequest"},
    {MOD_HALFLASH_REQUEST, "HalFlashRequest"},
    {MOD_AF_REQUEST, "AFRequest"},
    {MOD_PDAF_REQUEST, "PDAFRequest"},
    {MOD_IMGSENSOR_REQUEST, "ImgsensorRequest"},
    {MOD_ISP_PSD_REQUEST, "IspPsdRequest"},
    {MOD_HAL3A_RESULT, "Hal3AResult"},
    {MOD_HALISP_RESULT, "HalIspResult"},
    {MOD_HALIPC_RESULT, "HalIPCResult"},
    {MOD_HALFLICKER_RESULT, "HalFlickerResult"},
    {MOD_HALSENSOR_RESULT, "HalSensorResult"},
    {MOD_HALFLASH_RESULT, "HalFlashResult"},
    {MOD_AF_RESULT, "AFResult"},
    {MOD_PDAF_RESULT, "PDAFResult"},
    {MOD_IMGSENSOR_RESULT, "ImgsensorResult"},
    {MOD_CAMCAL_RESULT, "CamCalResult"},
    {MOD_ISP_PSD_RESULT, "IspPsdResult"},
    {MOD_HALISP_CAT, "HalIsp"},
    {MOD_HALIPC_CAT, "HalIPCCat"},
    {MOD_HALFLICKER_CAT, "HalFlickerCat"},
    {MOD_HALSENSOR_CAT, "HalSensorCat"},
    {MOD_HALFLASH_CAT, "HalFlashCat"},
    {MOD_AF_CAT, "AFCat"},
    {MOD_PDAF_CAT, "PDAFCat"},
    {MOD_AE_CAT, "AECAT"},
    {MOD_AWB_CAT, "AWBCAT"},
    {MOD_ISP_PSD_CAT, "IspPsdCat"},
    {MOD_HALISP_BASIC, "HalIspBasic"},
    {MOD_HALFLICKER_BASIC, "HalFlickerBasic"},
    {MOD_HALSENSOR_BASIC, "HalSensorBasic"},
    {MOD_HALFLASH_BASIC, "HalFlashBasic"},
    {MOD_AF_BASIC, "AFBasic"},
    {MOD_PDAF_BASIC, "PDAFBasic"},
    {MOD_AE_BASIC, "AEBasic"},
    {MOD_CCT_BASIC, "CCTBasic"},
    {MOD_AWB_BASIC, "AWBBasic"},
    {MOD_STT_BASIC, "STTBasic"},
    {MOD_AISEG_BASIC, "AISEGBasic"},

    {MOD_TUNING_UTIL_BASIC, "TuningUtil"},
    {MOD_METADATA, "Metadata"},
    {MOD_UTILITY_FILE_DESCRIPTOR, "FileDescriptor"},
    {MOD_UTILITY_SHARED_MEMORY, "SharedMemory"},
    {MOD_DRAW_UTIL_BASIC, "DrawBasic"},
    {MOD_IMAGE_BUFFER, "ImageBuffer"},
    {MOD_UNIFIED_LOG, "ULog"},
    {MOD_UTILITY, "Utils"},
    {MOD_MTK_FEATURE_MAPPER, "FeatureMapper"},
    {MOD_MTK_SENSOR_MODE_HELPER, "SensorModeHelper"},
    {MOD_UTILITY_JOBQUEUE, "JobQueue"},
    {MOD_PIPINFO, "PipInfo"},
    {MOD_SIMAGER, "SImager"},
    {MOD_EXIF, "Exif"},
    {MOD_CAM_PERF_CTRL, "Cam3PerfCtrl"},
    {MOD_UTILITY_SCENARIORECORDER, "ScenarioRecorder"},
    {MOD_TUNING_UTIL_INTEGRITY, "TuningUtilIntegrity"},
    {MOD_TUNING_UTIL_QUALITY, "TuningUtilQuality"},
    {MOD_CENTRAL_TASK_MGR, "CentralTaskMgr"},
    {MOD_TUNING_UTIL_REQUEST, "TuningUtilRequest"},
    {MOD_TUNING_UTIL_RESULT, "TuningUtilResult"},
    {MOD_AUTOTEST_UTILITY_CAT, "AutoTestPipelineCAT"},
    {MOD_TUNING_UTIL_CAT, "TuningUtil"},
    {MOD_FD_NODE, "FDNode"},
    {MOD_FD_NODE + 1, "FDNode"},
    {MOD_FD_NODE + 2, "FDNode"},
    {MOD_FD_NODE + 3, "FDNode"},
    {MOD_FD_NODE + 4, "FDNode"},
    {MOD_FD_NODE + 5, "FDNode"},
    {MOD_FD_NODE + 6, "FDNode"},
    {MOD_FD_NODE + 7, "FDNode"},
    {MOD_FD_HAL, "FDHal"},
    {MOD_FD_ADAPTER, "FDAdapter"},
    {MOD_VRP, "VRP"},
    {MOD_VRP_P2A, "VRP_P2A"},
    {MOD_VRP_YUVMCNR, "VideoReprocPipeYuvMcnr"},
    {MOD_VRP_YUVMCNR_LT, "VideoReprocPipeYuvMcnrLT"},
    {MOD_P2_CAP_NODE, "P2CaptureNode"},
    {MOD_P2_CAPTURE_FPIPE, "CaptureFeaturePipe"},
    {MOD_P2_CAPTURE_LIB_HDR, "HDR"},
    {MOD_P2_CAPTURE_LIB_FB, "FaceBeautify"},
    {MOD_P2_CAPTURE_LIB_LPNR, "LPNR"},
    {MOD_P2_CAPTURE_LIB_CSHOT, "CShot"},
    {MOD_P2_CAPTURE_LIB_MFNR, "MFNR"},
    {MOD_P2_CAPTURE_LIB_AICAPTURE, "AICapture"},
    {MOD_P2_CAPTURE_LIB_FR, "FaceRelight"},
    {MOD_P2_CAPTURE_LIB_FUSION, "CaptureFusion"},
    {MOD_P2_CAPTURE_LIB_ZSDHDR, "CaptureZSDHDR"},
    {MOD_P2_CAPTURE_LIB_BSS, "BSS"},
    {MOD_P2_CAPTURE_UTILS, "CaptureUtils"},
    {MOD_P2_CAPTURE_LIB_AICOLOR, "AIColor"},
    {MOD_P2_CAPTURE_LIB_REMOSAIC, "RemosaicCapture"},
    {MOD_P2_STR_NODE, "P2StreamingNode"},
    {MOD_P2N_COMMON, "P2Node"},
    {MOD_P2_STR_PROC, "P2_StreamingProcessor"},
    {MOD_FPIPE_STREAMING, "StreamingFeaturePipe"},
    {MOD_P2_PROC_COMMON, "P2_Processor"},
    {MOD_FPIPE_COMMON, "FeaturePipe"},
    {MOD_STREAMING_ROOT, "S_Root"},
    {MOD_STREAMING_P2A, "S_P2A"},
    {MOD_STREAMING_ME, "S_ME"},
    {MOD_STREAMING_DS, "S_DS"},
    {MOD_STREAMING_DIP, "S_DIP"},
    {MOD_STREAMING_P2SM, "S_P2SM"},
    {MOD_STREAMING_P2A_MDP, "S_P2A_MDP"},
    {MOD_STREAMING_DEPTH, "S_Depth"},
    {MOD_STREAMING_DEPTH_POST, "S_Depth_Post"},
    {MOD_STREAMING_BOKEH, "S_Bokeh"},
    {MOD_STREAMING_VENDOR_MDP, "S_VendorMDP"},
    {MOD_STREAMING_EIS, "S_EISNode"},
    {MOD_STREAMING_EIS_WARP, "S_EISWarp"},
    {MOD_STREAMING_HELPER, "S_Helper"},
    {MOD_STREAMING_TPI, "S_TPI"},
    {MOD_STREAMING_TPI_DISP, "S_TPIDisp"},
    {MOD_STREAMING_TPI_ASYNC, "S_TPIAsync"},
    {MOD_STREAMING_TPI_PLUGIN, "S_TPIPlugin"},
    {MOD_STREAMING_TPI_APP, "S_TPIApp"},
    {MOD_P2G_COMMON, "P2GCommon"},
    {MOD_P2G_P2GMGR, "P2GMgr"},
    {MOD_P2G_ME_PROVIDER, "MEProvider"},
    {MOD_P2G_STT_PROVIDER, "STTProvider"},
    {MOD_FPNODE_UNKNOWN, "FPNode_unknown"},
    {MOD_CHDR_HAL, "cHDR"},
    {MOD_VHDR_HAL, "vHDR"},
    {MOD_EIS_HAL, "EisHal"},
    {MOD_3DNR_HAL, "NR3D"},
    {MOD_FWMVP, "FWMVP"},
    {MOD_MCNR, "MCNR"},
    {MOD_THIRDPARTY_CORE, "ThirdPartyCore"},
    {MOD_P2_STREAMING_HDR10, "S_HDR10"},
    {MOD_P2_STREAMING_TPI_APP, "S_TPIApp"},
    {MOD_P2_STREAMING_TPI_APP_DISP, "S_TPIApp_Disp"},
    {MOD_P2_STREAMING_TPI_APP_REC, "S_TPIApp_Rec"},
    {MOD_P2_STREAMING_TRACKING_RESULT, "AiTracking"},
    {MOD_DRV_IMGSTREAM, "Imgstream"},
    {MOD_DRV_IMGSTREAM_V4L2, "Imgstream_V4L2"},
    {MOD_DRV_IMGSYS_KERNEL, "Imgsys_Kernel"},
    {MOD_DRV_AIE, "AIE_Driver"},
    {MOD_DRV_DIP, "DrvDIP"},
};

constexpr RequestTypeItem REQUEST_TYPE_NAME_TABLE[] = {
    {REQ_INVALID_ID, "INVALID"},
    {REQ_APP_REQUEST, "AppRequest"},
    {REQ_ISP_REQUEST, "IspRequest"},
    {REQ_PIPELINE_FRAME, "PipelineFrame"},
    {REQ_P2_CAP_REQUEST, "C_P2Request"},
    {REQ_P2_STR_REQUEST, "S_P2Request"},
    {REQ_CAP_FPIPE_REQUEST, "CaptureRequest"},
    {REQ_STR_FPIPE_REQUEST, "StreamingFeatureRequest"},
    {REQ_DEPTH_REQUEST, "DepthMapRequest"},
    {REQ_IMGSTREAM_REQUEST, "ImgstreamRequest"},
    {REQ_QBUF_INFO, "QBufInfo"},
    {REQ_QPARAMS, "QParams"},
    // Please add before here and in order
    {REQUEST_TYPE_END, "END"},
};

constexpr size_t MODULE_NAME_TABLE_SIZE =
    sizeof(MODULE_NAME_TABLE) / sizeof(MODULE_NAME_TABLE[0]);

template <int index>
struct VerifyModNameTable {
  static constexpr bool isSorted = (MODULE_NAME_TABLE[index].moduleId >
                                    MODULE_NAME_TABLE[index - 1].moduleId) &&
                                   VerifyModNameTable<index - 1>::isSorted;
};

template <>
struct VerifyModNameTable<0> {
  static constexpr bool isSorted = true;
};

// MODULE_NAME_TABLE[] MUST be sorted when fill
static_assert(
    VerifyModNameTable<MODULE_NAME_TABLE_SIZE - 1>::isSorted,
    "MODULE_NAME_TABLE[] was not filled in monotonic increasing (sorted)");

static_assert(REQUEST_TYPE_NAME_TABLE[REQUEST_TYPE_END].requestTypeId ==
                  REQUEST_TYPE_END,
              "REQUEST_TYPE_NAME_TABLE[] must be filled with the names of all "
              "request types");

template <int index>
struct VerifyReqNameTable {
  static constexpr bool allFilled =
      (REQUEST_TYPE_NAME_TABLE[index].requestTypeId == index) &&
      VerifyReqNameTable<index - 1>::allFilled;
};

template <>
struct VerifyReqNameTable<-1> {
  static constexpr bool allFilled = true;
};

static_assert(
    VerifyReqNameTable<REQUEST_TYPE_END>::allFilled,
    "REQUEST_TYPE_NAME_TABLE[] was not filled in order or entry lost");

inline unsigned int ULogTable::getCacheSlot(ModuleId moduleId) {
  unsigned int hash =
      (moduleId ^ (moduleId >> 7) ^ ((moduleId >> 16) | (moduleId >> 20)));
  return (hash & (CACHE_SIZE - 1));
}

void ULogTable::init() {
#ifdef ULOG_EVALUATE_HASH
  for (size_t i = 0; i < MODULE_NAME_TABLE_SIZE; i++) {
    ModuleId moduleId = MODULE_NAME_TABLE[i].moduleId;
    printf("%08x -> %u\n", moduleId, getCacheSlot(moduleId));
  }
#endif
}

const char* ULogTable::getModuleName(ModuleId moduleId) const {
  const ModuleNameItem* moduleNameTable = MODULE_NAME_TABLE;

  // Hash cache to accelerate name look-up
  unsigned int slotIndex = getCacheSlot(moduleId);
  // mModuleNameIndexCache is not atomic, but we don't care
  unsigned int tableIndex =
      static_cast<unsigned int>(mModuleNameIndexCache[slotIndex]);
  if (tableIndex < MODULE_NAME_TABLE_SIZE &&
      moduleNameTable[tableIndex].moduleId == moduleId) {
    return moduleNameTable[tableIndex].moduleName;
  }

  // Standard library is not suitable here, we implemented our binary search.
  // We have maken sure MODULE_NAME_TABLE[] is sorted by VerifyModNameTable<>
  int lower = 0, upper = MODULE_NAME_TABLE_SIZE - 1;

  while (lower <= upper) {
    if (lower == upper) {
      if (moduleNameTable[lower].moduleId == moduleId) {
        mModuleNameIndexCache[slotIndex] = static_cast<std::int16_t>(lower);
        return moduleNameTable[lower].moduleName;
      } else {
        return nullptr;
      }
    }

    int mid = (lower + upper) / 2;
    const ModuleNameItem* midEntry = &moduleNameTable[mid];
    if (midEntry->moduleId < moduleId) {
      lower = mid + 1;
    } else if (midEntry->moduleId > moduleId) {
      upper = mid - 1;
    } else {
      mModuleNameIndexCache[slotIndex] = static_cast<std::int16_t>(mid);
      return midEntry->moduleName;
    }
  }

  return nullptr;
}

const char* ULogTable::getRequestTypeName(RequestTypeId requestTypeId) const {
  if (0 <= requestTypeId && requestTypeId < REQUEST_TYPE_END) {
    // We have verified the table by VerifyReqNameTable<>
    return REQUEST_TYPE_NAME_TABLE[requestTypeId].requestName;
  }

  return nullptr;
}

// ULogTable is invisiable to modules, we add a query API
const char* getULogReqNameById(RequestTypeId req) {
  const char* requestName = ULogTable::getSingleton().getRequestTypeName(req);
  return (requestName != nullptr) ? requestName : "?";
}
}  // namespace ULog
}  // namespace Utils
}  // namespace NSCam
