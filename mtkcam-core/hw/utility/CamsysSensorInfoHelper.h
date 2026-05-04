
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
#ifndef HW_UTILITY_CAMSYSSENSORINFOHELPER_H_
#define HW_UTILITY_CAMSYSSENSORINFOHELPER_H_
//
#include <unordered_map>
#include <mutex>
#include <memory>
#include <vector>
//
#include "mtkcam-interfaces/hw/utility/ICamsysSensorInfoHelper.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/ICamCoordinator.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
//
using NSCam::camsys::camcoordinator::ICamCoordinator;
using NSCam::camsys::camcoordinator::SensorInfo;
using NSCam::camsys::camcoordinator::DmaSizeInfoMap;
using NSCam::camsys::camcoordinator::PixelMode;
using NSCam::camsys::camcoordinator::DmaSizeInfoInputParams;
using NSCam::camsys::camcoordinator::DmaSizeInfoOutputParams;
using NSCam::camsys::camcoordinator::TryBuildState;
using NSCam::camsys::camcoordinator::SensorType;
//
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace utility {
class CamsysSensorInfoHelper : public ICamsysSensorInfoHelper {
 public:
  CamsysSensorInfoHelper();
  ~CamsysSensorInfoHelper();

 public:
  auto querySensorStaticInfo(
                      int32_t const sensorId,
                      SensorStaticInfo& sensorStaticInfo) const
                      -> bool override;
  // get general sensor info
  auto getSensorSize(
                      int32_t const sensorId,
                      uint32_t const sensorMode,
                      MSize& size) const
                      -> bool override;
  auto getSensorPureRawSize(
                      int32_t const sensorId,
                      uint32_t const sensorMode,
                      MSize& size) const
                      -> bool override;
  auto getSensorOutputSize(
                      int32_t const sensorId,
                      uint32_t const sensorMode,
                      MSize& size) const
                      -> bool override;
  auto getSensorFps(
                      int32_t const sensorId,
                      uint32_t const sensorMode,
                      int32_t& fps) const
                      -> bool override;
  auto getSensorRgbwOutputMode(
                        int32_t const sensorId,
                        uint32_t const sensorMode,
                        SensorRgbwMode& mode) const
                        -> bool override;
  auto getSensorVBTime(
                      int32_t const sensorId,
                      uint32_t sensorMode,
                      uint32_t& VBTime) const
                      -> bool override;
  auto getSensorType(
                      int32_t const sensorId,
                      uint32_t& type) const
                      -> bool override;
  auto getSensorFormatOrder(
                      int32_t const sensorId,
                      uint32_t& order) const
                      -> bool override;
  // get PD info
  auto getSensorPDSize(
                      int32_t const sensorId,
                      uint32_t sensorMode,
                      uint32_t& PDSize) const
                      -> bool override;
  //
  auto getSensorFeatureList(
                      int32_t const sensorId) const
                      -> uint32_t override;
  auto get4CellSensorSupported(
                      int32_t const sensorId) const
                      -> bool override;
  // To query the 4 cell sensor pattern. If the sensor is not a 4 cell sensor,
  // this method returns e4CellSensorPattern_Unknown.
  //  @return                 The pattern that this sensor is using.
  //  @note                   If the sensor is not 4 cell sensor, this method
  //                          returns e4CellSensorPattern_Unknown.
  auto get4CellSensorPattern(
                      int32_t const sensorId) const
                      -> ICamsysSensorInfoHelper::e4CellSensorPattern override;
  // get seamless switch supoorted
  auto getSeamlessSwitchSupported(
                      int32_t const sensorId) const
                      -> bool override;
  // get seamless switch scenarios
  auto getSeamlessSwitchScenarios(
                      int32_t const sensorId,
                      std::vector<uint32_t>& seamlessSceneList) const
                      -> bool override;
  // seamless modules need it
  auto getSeamlessSwitchScenarios(
                      int32_t const sensorId,
                      std::vector<uint32_t>& seamlessSceneList,
                      SeamlessSceneParams& params,
                      bool const videoMode) const
                      -> bool override;
  // remosaic plugin need it
  auto getRemosaicScenarios(
                      int32_t const sensorId,
                      RemosaicSceneParams& params) const
                      -> bool override;
  // sensor mode is sensor output Ncell pattern or not
  auto getSensorOutputNCell(
                      int32_t const sensorId,
                      uint32_t const sensorMode) const
                      -> bool override;
  /**
   * Get the cell type of sensor NCell RAW output
   *
   * Get the cell type of sensor NCell RAW output
   *
   * @return the cell type
   */
  virtual auto getSensorOutputCellType(
                      int32_t const sensorId,
                      uint32_t const sensorMode) const
                      -> IMGSENSOR_OUTPUT_FORMAT_CELL_TYPE;
  // get sensor windows size (before sensor crop)
  auto getSensorCropWindowSize(
                      int32_t const sensorId,
                      uint32_t const sensorMode,
                      MSize& size) const
                      -> bool override;
  // get sensor Crop after sensor 1st resize
  auto getSensorCropOffset1(
                      int32_t const sensorId,
                      uint32_t const sensorMode,
                      MPoint& offset) const
                      -> bool override;
  auto getSensorRawFmtType(
                      int32_t const sensorId,
                      uint32_t& u4RawFmtType) const
                      -> bool override;
  auto getSensorModeRawFmtType(
                      int32_t const sensorId,
                      uint32_t const sensorMode,
                      uint32_t& u4RawFmtType) const
                      -> bool override;
  auto getSensorRawBit(
                      int32_t const sensorId,
                      uint32_t const sensorMode,
                      uint32_t& u4RawBit) const
                      -> bool override;
  auto convertSensorRawFormatToMwFormat(
                      MUINT16 const imageFormat,
                      int32_t& convertedFormat) const
                      -> bool override;
  // convert PipeMgr imageFormat to FWK imageFormat.
  static uint32_t convertImageFormatToFWKFormat(
                      uint32_t const& format);
  // check current image format if raw format or not.
  static bool isRawBayerImageFormat(
                                uint32_t const& format);
  // opened query function
  auto queryFormat(
                      camsys::camcoordinator::NodeId_T nodeId) const
                      -> std::vector<uint32_t> override;
  auto queryFormat(
                      camsys::pipemgr::isp7::NodeId drvNodeId) const
                      -> std::vector<uint32_t>;
  // Pixel based max image width.
  auto queryImageMaxWidth(
                      camsys::camcoordinator::NodeId_T nodeId,
                      uint32_t imageFormat,
                      uint32_t &maxWidth) const
                      -> bool override;
  auto queryMetaFormat(
                      camsys::camcoordinator::NodeId_T nodeId,
                      uint32_t &dataformat,
                      uint32_t &buffersize) const
                      -> bool override;
  auto queryRrzRatioLimitation(
                      uint32_t &max,
                      uint32_t &min) const
                      -> bool override;
  auto queryFrzRatioLimitation(
                      uint32_t &max,
                      uint32_t &min) const
                      -> bool override;
  /**
   * Query the total RAW resource number
   *
   * The total RAW resource number means how many RAW engines of the
   * current ISP generation.
   *
   * @return the total RAW resource number
   */
  auto queryTotalRawNum() const
                      -> uint32_t override;
  auto queryCamsysCapability(
                      const SensorMap<SensorInfo> sensorInfoMap,
                      const CamsysCapabilityInputParams &input,
                      CamsysCapabilityOutputParams &output) const
                      -> uint32_t override;
  auto getSttDataInfo(int32_t& sttDataFormat,
                      size_t& sttDataSize) const
                      -> bool override;
  auto getDefaultBufPlanes(
                      BufPlanes& bufPlanes, /* out */
                      int32_t format,
                      MSize const& imgSize,
                      size_t imgStride) const
                      -> bool override;
  auto getDefaultBufPlanes_withQueryStride(
                      BufPlanes& bufPlanes,
                      SensorInfo const& sensorInfo,
                      camsys::camcoordinator::NodeId_T const nodeId,
                      DmaSizeInfoInputParams const& inParams
                      )
                      -> bool override;
  auto getDmaPortFormat(
                      camsys::camcoordinator::NodeId_T const nodeId,
                      uint32_t const bitDepth,
                      int32_t const formatType,
                      int32_t& resultFormat) const
                      -> bool override;
  auto queryPreISPFormat() const
                      -> SensorType override;
  auto checkAndQueryDMAInfo(
            SensorInfo const& sensorInfo,
            DmaSizeInfoMap<DmaSizeInfoInputParams>const& in,
            DmaSizeInfoMap<DmaSizeInfoOutputParams>& out)
                       -> TryBuildState override;
  auto getRGBWSensorSupported(
            int32_t const sensorId) const
                       -> bool;
  auto getHDRSensorSupported(
            int32_t const sensorId) const
                       -> bool;

 private:
  std::mutex mLock;
  std::shared_ptr<ICamCoordinator> mpCamCoordinator;
};
}  // namespace utility
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/
#endif  // HW_UTILITY_CAMSYSSENSORINFOHELPER_H_
