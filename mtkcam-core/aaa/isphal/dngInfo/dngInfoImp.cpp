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

#define LOG_TAG "mtkcam-dngInfo"

#include <aaa_hal_private.h>
#include <aaa_types.h>
#include <camera_custom_isp_nvram.h>
#include <camera_custom_nvram.h>
#include <isp_tuning_custom.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOG
#include <Log_util.h>
#include <math.h>
#include <mtkcam-core/aaa/lsc_mgr/include/ILscMgrApi.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/isphal/IDngInfo.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/hw/mem/cam_cal_drv.h>
#include <nvbuf_util.h>
#include <private/aaa_utils.h>
#include <isphalimp/utils/Properties.h>
#include <NvBufIPCClient.h>
#include <tuning/TuningDataProvider.h>

#include <array>
#include <memory>
#include <vector>
#include <string>

// 2'comp, using ASL and ASR to do sign extension
#define TO_INT(a, bit) ((MINT32)((MINT32)(a)) << (32 - (bit)) >> (32 - (bit)))
#define OB_TO_INT(a, ofstBit) (-(TO_INT((a), (ofstBit))))
#define OB_NORMALIZE(a, gap) ((a) / ((MINT32)(pow(2.0, (gap)))))

#undef MIN
#define MIN(a, b) ((a) < (b)) ? (a) : (b)
#undef MAX
#define MAX(a, b) ((a) >= (b)) ? (a) : (b)

namespace NS3Av3 {

static MBOOL gen_CM_FM(AWB_GAIN_T const& rCurrent,
                       double in_CCM[3][3],
                       double out_CM[3][3],
                       double out_FM[3][3]);
inline static AWB_GAIN_T _getAwbGain(
    UINT8 eIdx_CCM,
    const NVRAM_CAMERA_ISP_PARAM_STRUCT& rIspParam);
inline static UINT8 _cvtRefIllum(UINT8 eIdx_CCM);

class DngInfoImp : public IDngInfo {
 public:
  static DngInfoImp* getInstance(MINT32 i4SensorIdx);

  virtual NSCam::IMetadata getStaticMetadata() const;
  virtual NSCam::IMetadata getDynamicNoiseProfile(MUINT32 iso) const;

  virtual NSCam::IMetadata getShadingMapFromMem(
      MBOOL fgShadOn,
      const NSCam::IMetadata::Memory& lscData,
      const bool clip1 = true) const;
  virtual NSCam::IMetadata getShadingMapFromHal(
      const NSCam::IMetadata& halMeta,
      const NSCam::IMetadata& appMeta) const;
  virtual MUINT32 getRawBitDepth() const;
  virtual MVOID setDngBitDepth(MUINT32 bitDepth);

 public:
  explicit DngInfoImp(MINT32 i4SensorIdx, MUINT32 bitDepth = 12);
  virtual ~DngInfoImp();

 private:
  MUINT8 convertColorTransform(const NVRAM_CAMERA_ISP_PARAM_STRUCT& rIspParam);
  MUINT32 getOBCOffsetBit();
  MBOOL getOB();
  void updateDummyShadingMeta(NSCam::IMetadata& rshadingMeta) const;

  // DNG related
  MINT32 i4SensorOB[4];
  double fColorMatrix1[3][3];
  double fForwardMatrix1[3][3];
  double fColorMatrix2[3][3];
  double fForwardMatrix2[3][3];
  MUINT8 u1RefIlluminant1;
  MUINT8 u1RefIlluminant2;
  MBOOL fgSupport2ColorMatrices;
  MBOOL fgOK;
  MUINT32 m_u4DngBitDepth;
  MUINT32 m_u4ObcBitDepth;
  MINT32  m_sensor_index;
  MINT32  m_i4SensorId;
  MUINT32 m_u4SensorDev;

  DngNoiseProile_T rNoiseProfile[4];

  NSCam::MSize rShadingMapSize;
};

#define MY_INST NS3Av3::INST_T<DngInfoImp>
static std::array<MY_INST, SENSOR_IDX_MAX> gMultiton;

IDngInfo* IDngInfo::getInstance(char const* /*szCallerName*/,
                                MUINT const sensorIndex) {
  return DngInfoImp::getInstance(static_cast<MINT32>(sensorIndex));
}

DngInfoImp* DngInfoImp::getInstance(MINT32 i4SensorIdx) {
  if (i4SensorIdx >= SENSOR_IDX_MAX || i4SensorIdx < 0) {
    HAL_LLE0("Unsupport sensor Index: %d\n", i4SensorIdx);
    return NULL;
  }

  MY_INST& rSingleton = gMultiton[i4SensorIdx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<DngInfoImp>(i4SensorIdx);
  });

  return rSingleton.instance.get();
}

#define SENSOR_DRVNAME_PREFIX std::string("SENSOR_DRVNAME_")

DngInfoImp::DngInfoImp(MINT32 i4SensorIdx, MUINT32 bitDepth)
    : u1RefIlluminant1(0),
      u1RefIlluminant2(0),
      fgSupport2ColorMatrices(MFALSE),
      fgOK(MFALSE),
      m_u4DngBitDepth(bitDepth),
      m_u4ObcBitDepth(0),
      m_sensor_index(i4SensorIdx),
      rNoiseProfile{} {
  m_u4SensorDev =
      static_cast<MUINT32>(NS3Av3::mapSensorIdxToDev(i4SensorIdx));
  m_i4SensorId =
      static_cast<MUINT32>(NS3Av3::mapSensorIdxToSensorId(i4SensorIdx));

  int32_t ipc_enabled =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.cameraipc.mode", 0);

  // get raw bit depth
  NSCam::IHalSensorList* const pHalSensorList = NSCam::IHalSensorList::get();
  NSCam::SensorStaticInfo sensorStaticInfo;
  MUINT32 rawBit = 0;

  if (pHalSensorList) {
    pHalSensorList->querySensorStaticInfo(m_u4SensorDev, &sensorStaticInfo);
    switch (sensorStaticInfo.rawSensorBit) {
      case NSCam::RAW_SENSOR_8BIT:
        rawBit = 8;
        break;
      case NSCam::RAW_SENSOR_10BIT:
        rawBit = 10;
        break;
      case NSCam::RAW_SENSOR_12BIT:
        rawBit = 12;
        break;
      case NSCam::RAW_SENSOR_14BIT:
        rawBit = 14;
        break;
      default:
        HAL_LLSE0("rawSensorBit unexpected");
        break;
    }

    auto pName = pHalSensorList->queryDriverName(i4SensorIdx);
    std::string s = (pName) ? pName : "";
    size_t prefixPos = s.find(SENSOR_DRVNAME_PREFIX);
    if (prefixPos != std::string::npos) {
      s.erase(prefixPos, SENSOR_DRVNAME_PREFIX.length());
    }
    HAL_LLSD0("sensorName(%s)", s.c_str());

    CAM_CAL_DATA_STRUCT pCalData;
    int ret = CamCalDrvBase::createInstance()->GetCamCalCalData(m_u4SensorDev,
           CAMERA_CAM_CAL_DATA_PART_NUMBER, reinterpret_cast<void*>(&pCalData));
    HAL_LLSD0("PartNumber: VID:%x %x, SID: %x %x, LID %x %x, VCM_ID %x %x\n",
              pCalData.PartNumber[0], pCalData.PartNumber[1],
              pCalData.PartNumber[6], pCalData.PartNumber[7],
              pCalData.PartNumber[8], pCalData.PartNumber[9],
              pCalData.PartNumber[10], pCalData.PartNumber[11]);

    int u4ModuleId = (pCalData.PartNumber[8] << 8) + pCalData.PartNumber[9];
    NS3Av3::setModuleIdBySensorIdx(i4SensorIdx, (uint32_t)u4ModuleId);
    HAL_LLSD0("Read moduleId (string: %s, int %x, dev %d) was got",
              pCalData.PartNumber, u4ModuleId, m_u4SensorDev);

    NVRAM_SENSOR_IDX_INFO _sensorIdxInfo;
    _sensorIdxInfo.sensorDev = m_u4SensorDev;
    _sensorIdxInfo.sensorId = sensorStaticInfo.sensorDevID;
    _sensorIdxInfo.facing = sensorStaticInfo.facingDirection;
    // _sensorIdxInfo.facingNum = 0;
    _sensorIdxInfo.moduleId = u4ModuleId;
    _sensorIdxInfo.sensorName = s;

    /* if (ipc_enabled > 0)
      mtk::ipc::NvBufIPCClient::initSensorInfo(i4SensorIdx, _sensorIdxInfo);
    else */
      NvBufUtil::initSensorInfo(i4SensorIdx, _sensorIdxInfo);

  } else {
    HAL_LLSE0("pHalSensorList is NULL");
  }

  m_u4ObcBitDepth = rawBit + 2;
  HAL_LLSD0("m_u4ObcBitDepth(%d)", m_u4ObcBitDepth);

  NVRAM_CAMERA_ISP_PARAM_STRUCT* pNvram_Isp = MNULL;

  auto tuning_provider =
    mtk::isphal::v1::ITuningDataProvider::createInstance(i4SensorIdx,
                                                         m_u4SensorDev,
                                                         0,
                                                         m_i4SensorId);

  int err;
  /* if (ipc_enabled > 0)
    err = mtk::ipc::NvBufIPCClient::getInstance().getBufAndRead(
        CAMERA_NVRAM_DATA_ISP, u4SensorDev, (void*&)pNvram_Isp);
  else */
    err = NvBufUtil::getInstance().getBufAndRead(CAMERA_NVRAM_DATA_ISP,
                                                 m_u4SensorDev,
                                                 (void*&)pNvram_Isp);
  if (err != 0) {
    HAL_LLSE0("NvBufUtil getBufAndRead fail");
  } else {
    getOB();
    ::memcpy(rNoiseProfile, pNvram_Isp->DngMetadata.rNoiseProfile,
             sizeof(DngNoiseProile_T) * 4);
    HAL_LLSD0(
        "S0(%f,%f) O0(%f,%f) S1(%f,%f) O1(%f,%f) "
        "S2(%f,%f) O2(%f,%f) S3(%f,%f) O3(%f,%f)",
        rNoiseProfile[0].S.a, rNoiseProfile[0].S.b,
        rNoiseProfile[0].O.a, rNoiseProfile[0].O.b, rNoiseProfile[1].S.a,
        rNoiseProfile[1].S.b, rNoiseProfile[1].O.a, rNoiseProfile[1].O.b,
        rNoiseProfile[2].S.a, rNoiseProfile[2].S.b, rNoiseProfile[2].O.a,
        rNoiseProfile[2].O.b, rNoiseProfile[3].S.a, rNoiseProfile[3].S.b,
        rNoiseProfile[3].O.a, rNoiseProfile[3].O.b);
    if (0 == convertColorTransform(*pNvram_Isp)) {
      fgOK = MTRUE;
      HAL_LLSD0("Correctly converted color transform");
    }
  }

  CAM_IDX_QRY_COMB_ISP7 qry = {};
  isp_lscconfig_Param LSC_CFG_Tuning = {};

  tuning_provider.get()
    ->readDataForFeature(reinterpret_cast<void*>(&LSC_CFG_Tuning),
                         sizeof(isp_lscconfig_Param),
                         NSIspTuning::EModuleDB_LSC_CONFIG, qry);

  rShadingMapSize.w = LSC_CFG_Tuning.LSC_GridXNum;
  rShadingMapSize.h = LSC_CFG_Tuning.LSC_GridYNum;

  HAL_LLSD0("ShadingMapSize(%d,%d)", rShadingMapSize.w, rShadingMapSize.h);

  bool _isReleaseDBEnabled =
      mtk::isphal::FORCE_GET_PROP("vendor.camera.dng.release_db.enable", 0);

  if (_isReleaseDBEnabled)
    tuning_provider.get()->setDNGisReleaseDBEnabled(_isReleaseDBEnabled);
}

DngInfoImp::~DngInfoImp() {}

template <typename T>
static void _M2R(const T* ptrM, NSCam::MRational* ptrR, int den) {
  int i;
  for (i = 0; i < 9; i++)
    *ptrR++ = NSCam::MRational((*ptrM++) * den, den);
}

NSCam::IMetadata DngInfoImp::getStaticMetadata() const {
  NSCam::IMetadata rMeta;
  NSCam::MRational rMat[9];

  const float I[9] = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};

  if (fgOK) {
    UPDATE_ENTRY_SINGLE(rMeta, MTK_SENSOR_REFERENCE_ILLUMINANT1,
                        u1RefIlluminant1);
    _M2R(&fColorMatrix1[0][0], rMat, 65536);
    UPDATE_ENTRY_ARRAY(rMeta, MTK_SENSOR_COLOR_TRANSFORM1, rMat, 9);
    _M2R(&fForwardMatrix1[0][0], rMat, 65536);
    UPDATE_ENTRY_ARRAY(rMeta, MTK_SENSOR_FORWARD_MATRIX1, rMat, 9);
    _M2R(I, rMat, 65536);
    UPDATE_ENTRY_ARRAY(rMeta, MTK_SENSOR_CALIBRATION_TRANSFORM1, rMat, 9);
    if (fgSupport2ColorMatrices) {
      UPDATE_ENTRY_SINGLE(rMeta, MTK_SENSOR_REFERENCE_ILLUMINANT2,
                          u1RefIlluminant2);
      _M2R(&fColorMatrix2[0][0], rMat, 65536);
      UPDATE_ENTRY_ARRAY(rMeta, MTK_SENSOR_COLOR_TRANSFORM2, rMat, 9);
      _M2R(&fForwardMatrix2[0][0], rMat, 65536);
      UPDATE_ENTRY_ARRAY(rMeta, MTK_SENSOR_FORWARD_MATRIX2, rMat, 9);
      _M2R(I, rMat, 65536);
      UPDATE_ENTRY_ARRAY(rMeta, MTK_SENSOR_CALIBRATION_TRANSFORM2, rMat, 9);
    }

    MINT32 normalizeOB[4];
    for (int i = 0; i < 4; ++i) {
      normalizeOB[i] =
          OB_NORMALIZE(i4SensorOB[i], m_u4ObcBitDepth - m_u4DngBitDepth);
    }
    UPDATE_ENTRY_ARRAY(rMeta, MTK_SENSOR_BLACK_LEVEL_PATTERN, normalizeOB, 4);

    // black level & white level, proc raw DNG_BIT_DEPTH bit
    // no longer used, it will be updated by MW
    // UPDATE_ENTRY_SINGLE(rMeta, MTK_SENSOR_INFO_WHITE_LEVEL,
    //    ((MINT32)(pow(2.0, (double)m_u4DngBitDepth) - 1)));

    // shading map size
    UPDATE_ENTRY_SINGLE(rMeta, MTK_LENS_INFO_SHADING_MAP_SIZE, rShadingMapSize);
  }

  return rMeta;
}

NSCam::IMetadata DngInfoImp::getDynamicNoiseProfile(MUINT32 iso) const {
  NSCam::IMetadata rMeta;
  double noise_profile[8] = {0.0};
  int i;
  for (i = 0; i < 4; i++) {
    double s, o;
    s = rNoiseProfile[i].S.a * iso + rNoiseProfile[i].S.b;
    o = rNoiseProfile[i].O.a * iso + rNoiseProfile[i].O.b;
    noise_profile[i * 2 + 0] = s < 0.0 ? 0.0 : s;
    noise_profile[i * 2 + 1] = o < 0.0 ? 0.0 : o;
  }
  UPDATE_ENTRY_ARRAY(rMeta, MTK_SENSOR_NOISE_PROFILE, noise_profile, 8);
  return rMeta;
}

MUINT32
DngInfoImp::getOBCOffsetBit() {
  REG_R_OBC_OFFSET_R ofst_r = {};

  MUINT32 result = 0;
  MUINT32 value = 0;

  ofst_r.bits.OBC_OFST_R = ~0;
  value = ofst_r.bits.OBC_OFST_R;

  while (value) {
    value &= (value - 1);
    ++result;
  }

  return result;
}

MBOOL
DngInfoImp::getOB() {
  auto tuning_provider =
    mtk::isphal::v1::ITuningDataProvider::createInstance(m_sensor_index,
                                                         m_u4SensorDev,
                                                         0,
                                                         m_i4SensorId);

  tuning_provider.get()->getStaticObcOfst(i4SensorOB[0],
                                          i4SensorOB[1],
                                          i4SensorOB[2],
                                          i4SensorOB[3]);

  HAL_LLSD1("OB(%d,%d,%d,%d)",
            i4SensorOB[0], i4SensorOB[1], i4SensorOB[2], i4SensorOB[3]);

  return MTRUE;
}

MUINT8
DngInfoImp::convertColorTransform(
    const NVRAM_CAMERA_ISP_PARAM_STRUCT& rIspParam) {
  MUINT8 u1Ret = 0;
  MINT32 in_CCM_int[3][3];
  MINT32 in_CCM_row_sum[3];
  double in_CCM[3][3];

  MINT32 i4RefIllum1 = rIspParam.DngMetadata.i4RefereceIlluminant1;
  MINT32 i4RefIllum2 = rIspParam.DngMetadata.i4RefereceIlluminant2;

  i4RefIllum1 = MIN(MAX(i4RefIllum1, 0), ISP_NVRAM_DYNAMIC_CCM_NUM - 1);
  i4RefIllum2 = MIN(MAX(i4RefIllum2, 0), ISP_NVRAM_DYNAMIC_CCM_NUM - 1);

  if (i4RefIllum1 == i4RefIllum2) {
    fgSupport2ColorMatrices = MFALSE;
    HAL_LLSD1("Support Only one color trasform for DNG, "
              "NVRAM CCM index(%d)", i4RefIllum1);
  } else {
    fgSupport2ColorMatrices = MTRUE;
    HAL_LLSD1("Support two color trasform for DNG, "
              "NVRAM CCM idx1(%d), idx2(%d)", i4RefIllum1, i4RefIllum2);
  }

  // convert to android metadata reference illuminant

  u1RefIlluminant1 = _cvtRefIllum(i4RefIllum1);
  u1RefIlluminant2 = _cvtRefIllum(i4RefIllum2);

  // convert to android metadata color matrix and forward matrix
  const ISP_NVRAM_CCM_T& ccm1 =
      rIspParam.ISPColorTbl.COMM.CCM.dynamic_CCM[i4RefIllum1];

  in_CCM_int[0][0] = TO_INT(ccm1.cnv_1.bits.CCM_CNV_00, 13);
  in_CCM_int[0][1] = TO_INT(ccm1.cnv_1.bits.CCM_CNV_01, 13);
  in_CCM_int[0][2] = TO_INT(ccm1.cnv_2.bits.CCM_CNV_02, 13);
  in_CCM_int[1][0] = TO_INT(ccm1.cnv_3.bits.CCM_CNV_10, 13);
  in_CCM_int[1][1] = TO_INT(ccm1.cnv_3.bits.CCM_CNV_11, 13);
  in_CCM_int[1][2] = TO_INT(ccm1.cnv_4.bits.CCM_CNV_12, 13);
  in_CCM_int[2][0] = TO_INT(ccm1.cnv_5.bits.CCM_CNV_20, 13);
  in_CCM_int[2][1] = TO_INT(ccm1.cnv_5.bits.CCM_CNV_21, 13);
  in_CCM_int[2][2] = TO_INT(ccm1.cnv_6.bits.CCM_CNV_22, 13);

  in_CCM_int[0][0] =
    mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm1_00", in_CCM_int[0][0]);
  in_CCM_int[0][1] =
    mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm1_01", in_CCM_int[0][1]);
  in_CCM_int[0][2] =
    mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm1_02", in_CCM_int[0][2]);
  in_CCM_int[1][0] =
    mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm1_10", in_CCM_int[1][0]);
  in_CCM_int[1][1] =
    mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm1_11", in_CCM_int[1][1]);
  in_CCM_int[1][2] =
    mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm1_12", in_CCM_int[1][2]);
  in_CCM_int[2][0] =
    mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm1_20", in_CCM_int[2][0]);
  in_CCM_int[2][1] =
    mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm1_21", in_CCM_int[2][1]);
  in_CCM_int[2][2] =
    mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm1_22", in_CCM_int[2][2]);

  in_CCM_row_sum[0] = in_CCM_int[0][0] + in_CCM_int[0][1] + in_CCM_int[0][2];
  in_CCM_row_sum[1] = in_CCM_int[1][0] + in_CCM_int[1][1] + in_CCM_int[1][2];
  in_CCM_row_sum[2] = in_CCM_int[2][0] + in_CCM_int[2][1] + in_CCM_int[2][2];

  if (in_CCM_row_sum[0] != 512 || in_CCM_row_sum[1] != 512 ||
      in_CCM_row_sum[2] != 512) {
    HAL_LLSE1(
        "CCM1 row sum check fail, it will lead to dng validate fail!"
        " RowSum1(%d, %d, %d), CCM1: [%d, %d, %d][%d, %d, %d][%d, %d, %d]",
        in_CCM_row_sum[0], in_CCM_row_sum[1], in_CCM_row_sum[2],
        in_CCM_int[0][0], in_CCM_int[0][1], in_CCM_int[0][2], in_CCM_int[1][0],
        in_CCM_int[1][1], in_CCM_int[1][2], in_CCM_int[2][0], in_CCM_int[2][1],
        in_CCM_int[2][2]);
  }

  in_CCM[0][0] = static_cast<double>(in_CCM_int[0][0]) / 512;
  in_CCM[0][1] = static_cast<double>(in_CCM_int[0][1]) / 512;
  in_CCM[0][2] = static_cast<double>(in_CCM_int[0][2]) / 512;
  in_CCM[1][0] = static_cast<double>(in_CCM_int[1][0]) / 512;
  in_CCM[1][1] = static_cast<double>(in_CCM_int[1][1]) / 512;
  in_CCM[1][2] = static_cast<double>(in_CCM_int[1][2]) / 512;
  in_CCM[2][0] = static_cast<double>(in_CCM_int[2][0]) / 512;
  in_CCM[2][1] = static_cast<double>(in_CCM_int[2][1]) / 512;
  in_CCM[2][2] = static_cast<double>(in_CCM_int[2][2]) / 512;

  AWB_GAIN_T awb1 = _getAwbGain(i4RefIllum1, rIspParam);
  awb1.i4R = mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.awb1_r", awb1.i4R);
  awb1.i4G = mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.awb1_g", awb1.i4G);
  awb1.i4B = mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.awb1_b", awb1.i4B);

  if (gen_CM_FM(awb1, in_CCM, fColorMatrix1, fForwardMatrix1)) {
    HAL_LLSD1("CCM1: [%f, %f, %f][%f, %f, %f][%f, %f, %f]", in_CCM[0][0],
                   in_CCM[0][1], in_CCM[0][2], in_CCM[1][0], in_CCM[1][1],
                   in_CCM[1][2], in_CCM[2][0], in_CCM[2][1], in_CCM[2][2]);
    HAL_LLSD1(
        "CM1: [%f, %f, %f][%f, %f, %f][%f, %f, %f]", fColorMatrix1[0][0],
        fColorMatrix1[0][1], fColorMatrix1[0][2], fColorMatrix1[1][0],
        fColorMatrix1[1][1], fColorMatrix1[1][2], fColorMatrix1[2][0],
        fColorMatrix1[2][1], fColorMatrix1[2][2]);
    HAL_LLSD1(
        "FM1: [%f, %f, %f][%f, %f, %f][%f, %f, %f]", fForwardMatrix1[0][0],
        fForwardMatrix1[0][1], fForwardMatrix1[0][2], fForwardMatrix1[1][0],
        fForwardMatrix1[1][1], fForwardMatrix1[1][2], fForwardMatrix1[2][0],
        fForwardMatrix1[2][1], fForwardMatrix1[2][2]);
  } else {
    u1Ret = 1;
    fColorMatrix1[0][0] = 1.0f;
    fColorMatrix1[0][1] = 0.0f;
    fColorMatrix1[0][2] = 0.0f;
    fColorMatrix1[1][0] = 0.0f;
    fColorMatrix1[1][1] = 1.0f;
    fColorMatrix1[1][2] = 0.0f;
    fColorMatrix1[2][0] = 0.0f;
    fColorMatrix1[2][1] = 0.0f;
    fColorMatrix1[2][2] = 1.0f;
    ::memcpy(&fForwardMatrix1[0][0], &fColorMatrix1[0][0], sizeof(double) * 9);
    HAL_LLSE1(
        "Fail to generate CM1 & FM1 due to invertible in_CCM1!,"
        " use identity matrix.");
  }

  if (fgSupport2ColorMatrices) {
    const ISP_NVRAM_CCM_T& ccm2 =
        rIspParam.ISPColorTbl.COMM.CCM.dynamic_CCM[i4RefIllum2];

    in_CCM_int[0][0] = TO_INT(ccm2.cnv_1.bits.CCM_CNV_00, 13);
    in_CCM_int[0][1] = TO_INT(ccm2.cnv_1.bits.CCM_CNV_01, 13);
    in_CCM_int[0][2] = TO_INT(ccm2.cnv_2.bits.CCM_CNV_02, 13);
    in_CCM_int[1][0] = TO_INT(ccm2.cnv_3.bits.CCM_CNV_10, 13);
    in_CCM_int[1][1] = TO_INT(ccm2.cnv_3.bits.CCM_CNV_11, 13);
    in_CCM_int[1][2] = TO_INT(ccm2.cnv_4.bits.CCM_CNV_12, 13);
    in_CCM_int[2][0] = TO_INT(ccm2.cnv_5.bits.CCM_CNV_20, 13);
    in_CCM_int[2][1] = TO_INT(ccm2.cnv_5.bits.CCM_CNV_21, 13);
    in_CCM_int[2][2] = TO_INT(ccm2.cnv_6.bits.CCM_CNV_22, 13);

    in_CCM_int[0][0] =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm2_00", in_CCM_int[0][0]);
    in_CCM_int[0][1] =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm2_01", in_CCM_int[0][1]);
    in_CCM_int[0][2] =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm2_02", in_CCM_int[0][2]);
    in_CCM_int[1][0] =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm2_10", in_CCM_int[1][0]);
    in_CCM_int[1][1] =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm2_11", in_CCM_int[1][1]);
    in_CCM_int[1][2] =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm2_12", in_CCM_int[1][2]);
    in_CCM_int[2][0] =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm2_20", in_CCM_int[2][0]);
    in_CCM_int[2][1] =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm2_21", in_CCM_int[2][1]);
    in_CCM_int[2][2] =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.ccm2_22", in_CCM_int[2][2]);

    in_CCM_row_sum[0] = in_CCM_int[0][0] + in_CCM_int[0][1] + in_CCM_int[0][2];
    in_CCM_row_sum[1] = in_CCM_int[1][0] + in_CCM_int[1][1] + in_CCM_int[1][2];
    in_CCM_row_sum[2] = in_CCM_int[2][0] + in_CCM_int[2][1] + in_CCM_int[2][2];

    if (in_CCM_row_sum[0] != 512 || in_CCM_row_sum[1] != 512 ||
        in_CCM_row_sum[2] != 512) {
      HAL_LLSE1(
          "CCM2 row sum check fail, it will lead to dng validate fail!"
          " RowSum2(%d, %d, %d),"
          " CCM2: [%d, %d, %d][%d, %d, %d][%d, %d, %d]",
          in_CCM_row_sum[0], in_CCM_row_sum[1], in_CCM_row_sum[2],
          in_CCM_int[0][0], in_CCM_int[0][1], in_CCM_int[0][2],
          in_CCM_int[1][0], in_CCM_int[1][1], in_CCM_int[1][2],
          in_CCM_int[2][0], in_CCM_int[2][1], in_CCM_int[2][2]);
    }

    in_CCM[0][0] = static_cast<double>(in_CCM_int[0][0]) / 512;
    in_CCM[0][1] = static_cast<double>(in_CCM_int[0][1]) / 512;
    in_CCM[0][2] = static_cast<double>(in_CCM_int[0][2]) / 512;
    in_CCM[1][0] = static_cast<double>(in_CCM_int[1][0]) / 512;
    in_CCM[1][1] = static_cast<double>(in_CCM_int[1][1]) / 512;
    in_CCM[1][2] = static_cast<double>(in_CCM_int[1][2]) / 512;
    in_CCM[2][0] = static_cast<double>(in_CCM_int[2][0]) / 512;
    in_CCM[2][1] = static_cast<double>(in_CCM_int[2][1]) / 512;
    in_CCM[2][2] = static_cast<double>(in_CCM_int[2][2]) / 512;

    AWB_GAIN_T awb2 = _getAwbGain(i4RefIllum2, rIspParam);
    awb2.i4R = mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.awb2_r", awb2.i4R);
    awb2.i4G = mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.awb2_g", awb2.i4G);
    awb2.i4B = mtk::isphal::FORCE_GET_PROP("vendor.debug.dng.awb2_b", awb2.i4B);

    if (gen_CM_FM(awb2, in_CCM, fColorMatrix2, fForwardMatrix2)) {
      HAL_LLSD1("CCM2: [%f, %f, %f][%f, %f, %f][%f, %f, %f]", in_CCM[0][0],
                     in_CCM[0][1], in_CCM[0][2], in_CCM[1][0], in_CCM[1][1],
                     in_CCM[1][2], in_CCM[2][0], in_CCM[2][1], in_CCM[2][2]);
      HAL_LLSD1(
          "CM2: [%f, %f, %f][%f, %f, %f][%f, %f, %f]", fColorMatrix2[0][0],
          fColorMatrix2[0][1], fColorMatrix2[0][2], fColorMatrix2[1][0],
          fColorMatrix2[1][1], fColorMatrix2[1][2], fColorMatrix2[2][0],
          fColorMatrix2[2][1], fColorMatrix2[2][2]);
      HAL_LLSD1(
          "FM2: [%f, %f, %f][%f, %f, %f][%f, %f, %f]", fForwardMatrix2[0][0],
          fForwardMatrix2[0][1], fForwardMatrix2[0][2], fForwardMatrix2[1][0],
          fForwardMatrix2[1][1], fForwardMatrix2[1][2], fForwardMatrix2[2][0],
          fForwardMatrix2[2][1], fForwardMatrix2[2][2]);
    } else {
      u1Ret |= 2;
      fColorMatrix2[0][0] = 1.0f;
      fColorMatrix2[0][1] = 0.0f;
      fColorMatrix2[0][2] = 0.0f;
      fColorMatrix2[1][0] = 0.0f;
      fColorMatrix2[1][1] = 1.0f;
      fColorMatrix2[1][2] = 0.0f;
      fColorMatrix2[2][0] = 0.0f;
      fColorMatrix2[2][1] = 0.0f;
      fColorMatrix2[2][2] = 1.0f;
      ::memcpy(&fForwardMatrix2[0][0], &fColorMatrix2[0][0],
               sizeof(double) * 9);
      HAL_LLSE1(
          "Fail to generate CM2 & FM2 due to invertible in_CCM2!,"
          " use identity matrix.");
    }
  }
  return u1Ret;
}

inline static AWB_GAIN_T _getAwbGain(
    UINT8 eIdx_CCM,
    const NVRAM_CAMERA_ISP_PARAM_STRUCT& rIspParam) {
  AWB_GAIN_T awb;
  awb = rIspParam.ISPColorTbl.COMM.CCM.dynamic_CCM_AWBGain[eIdx_CCM];

  return awb;
}

typedef enum EIndex_CCM {
  eIDX_CCM_D65 = 0,
  eIDX_CCM_TL84,
  eIDX_CCM_CWF,
  eIDX_CCM_A,
  eIDX_CCM_NUM
} EIndex_CCM_T;

inline static UINT8 _cvtRefIllum(UINT8 eIdx_CCM) {
  UINT8 u1RefIllum = MTK_SENSOR_REFERENCE_ILLUMINANT1_D65;
  switch (eIdx_CCM) {
    case eIDX_CCM_D65:
      u1RefIllum = MTK_SENSOR_REFERENCE_ILLUMINANT1_D65;
      break;
    case eIDX_CCM_TL84:
      u1RefIllum = MTK_SENSOR_REFERENCE_ILLUMINANT1_COOL_WHITE_FLUORESCENT;
      break;
    case eIDX_CCM_CWF:
      u1RefIllum = MTK_SENSOR_REFERENCE_ILLUMINANT1_COOL_WHITE_FLUORESCENT;
      break;
    case eIDX_CCM_A:
      u1RefIllum = MTK_SENSOR_REFERENCE_ILLUMINANT1_STANDARD_A;
      break;
  }
  return u1RefIllum;
}

static MBOOL gen_CM_FM(AWB_GAIN_T const& rCurrent,
                       double in_CCM[3][3],
                       double out_CM[3][3],
                       double out_FM[3][3]) {
  int i, j;
  double CA[3][3] = {{1.0478112, 0.0228866, -0.0501270},
                     {0.0295424, 0.9904844, -0.0170491},
                     {-0.0092345, 0.0150436, 0.7521316}};
  double inv_CA[3][3] = {{0.9555766, -0.0230393, 0.0631636},
                         {-0.0282895, 1.0099416, 0.0210077},
                         {0.0122982, -0.0204830, 1.3299098}};
  double M[3][3] = {{3.2404542, -1.5371385, -0.4985314},
                    {-0.9692660, 1.8760108, 0.0415560},
                    {0.0556434, -0.2040259, 1.0572252}};
  double inv_M[3][3] = {{0.4124564, 0.3575761, 0.1804375},
                        {0.2126729, 0.7151522, 0.0721750},
                        {0.0193339, 0.1191920, 0.9503041}};

  // Generate new diagonal CCM entries by multiplying WB gains
  double wb_CCM[3][3] = {
      {in_CCM[0][0] * static_cast<double>(rCurrent.i4R) / 512.0,
       in_CCM[0][1] * static_cast<double>(rCurrent.i4G) / 512.0,
       in_CCM[0][2] * static_cast<double>(rCurrent.i4B) / 512.0},
      {in_CCM[1][0] * static_cast<double>(rCurrent.i4R) / 512.0,
       in_CCM[1][1] * static_cast<double>(rCurrent.i4G) / 512.0,
       in_CCM[1][2] * static_cast<double>(rCurrent.i4B) / 512.0},
      {in_CCM[2][0] * static_cast<double>(rCurrent.i4R) / 512.0,
       in_CCM[2][1] * static_cast<double>(rCurrent.i4G) / 512.0,
       in_CCM[2][2] * static_cast<double>(rCurrent.i4B) / 512.0}};

  double det = wb_CCM[0][0] *
                   (wb_CCM[1][1] * wb_CCM[2][2] - wb_CCM[2][1] * wb_CCM[1][2]) -
               wb_CCM[0][1] *
                   (wb_CCM[1][0] * wb_CCM[2][2] - wb_CCM[1][2] * wb_CCM[2][0]) +
               wb_CCM[0][2] *
                   (wb_CCM[1][0] * wb_CCM[2][1] - wb_CCM[1][1] * wb_CCM[2][0]);

  if (det == 0.0) {
    HAL_LLE1("Fail to inverse the matrix");
    return MFALSE;
  }

  double invdet = 1.0 / det;

  double inv_CCM[3][3];

  // inv_CCM[0][0] =
  //    (in_CCM[1][1] * in_CCM[2][2] - in_CCM[2][1] * in_CCM[1][2]) * invdet;
  // inv_CCM[0][1] =
  //    (in_CCM[0][2] * in_CCM[2][1] - in_CCM[0][1] * in_CCM[2][2]) * invdet;
  // inv_CCM[0][2] =
  //    (in_CCM[0][1] * in_CCM[1][2] - in_CCM[0][2] * in_CCM[1][1]) * invdet;
  // inv_CCM[1][0] =
  //    (in_CCM[1][2] * in_CCM[2][0] - in_CCM[1][0] * in_CCM[2][2]) * invdet;
  // inv_CCM[1][1] =
  //    (in_CCM[0][0] * in_CCM[2][2] - in_CCM[0][2] * in_CCM[2][0]) * invdet;
  // inv_CCM[1][2] =
  //    (in_CCM[1][0] * in_CCM[0][2] - in_CCM[0][0] * in_CCM[1][2]) * invdet;
  // inv_CCM[2][0] =
  //    (in_CCM[1][0] * in_CCM[2][1] - in_CCM[2][0] * in_CCM[1][1]) * invdet;
  // inv_CCM[2][1] =
  //    (in_CCM[2][0] * in_CCM[0][1] - in_CCM[0][0] * in_CCM[2][1]) * invdet;
  // inv_CCM[2][2] =
  //    (in_CCM[0][0] * in_CCM[1][1] - in_CCM[1][0] * in_CCM[0][1]) * invdet;
  inv_CCM[0][0] =
      (wb_CCM[1][1] * wb_CCM[2][2] - wb_CCM[2][1] * wb_CCM[1][2]) * invdet;
  inv_CCM[0][1] =
      (wb_CCM[0][2] * wb_CCM[2][1] - wb_CCM[0][1] * wb_CCM[2][2]) * invdet;
  inv_CCM[0][2] =
      (wb_CCM[0][1] * wb_CCM[1][2] - wb_CCM[0][2] * wb_CCM[1][1]) * invdet;
  inv_CCM[1][0] =
      (wb_CCM[1][2] * wb_CCM[2][0] - wb_CCM[1][0] * wb_CCM[2][2]) * invdet;
  inv_CCM[1][1] =
      (wb_CCM[0][0] * wb_CCM[2][2] - wb_CCM[0][2] * wb_CCM[2][0]) * invdet;
  inv_CCM[1][2] =
      (wb_CCM[1][0] * wb_CCM[0][2] - wb_CCM[0][0] * wb_CCM[1][2]) * invdet;
  inv_CCM[2][0] =
      (wb_CCM[1][0] * wb_CCM[2][1] - wb_CCM[2][0] * wb_CCM[1][1]) * invdet;
  inv_CCM[2][1] =
      (wb_CCM[2][0] * wb_CCM[0][1] - wb_CCM[0][0] * wb_CCM[2][1]) * invdet;
  inv_CCM[2][2] =
      (wb_CCM[0][0] * wb_CCM[1][1] - wb_CCM[1][0] * wb_CCM[0][1]) * invdet;

  for (i = 0; i < 3; i++) {
    for (j = 0; j < 3; j++) {
      out_CM[i][j] = inv_CCM[i][0] * M[0][j] + inv_CCM[i][1] * M[1][j] +
                     inv_CCM[i][2] * M[2][j];
    }
  }

  double CA_inv_M[3][3];

  for (i = 0; i < 3; i++) {
    for (j = 0; j < 3; j++) {
      CA_inv_M[i][j] = CA[i][0] * inv_M[0][j] + CA[i][1] * inv_M[1][j] +
                       CA[i][2] * inv_M[2][j];
    }
  }

  for (i = 0; i < 3; i++) {
    for (j = 0; j < 3; j++) {
      out_FM[i][j] = CA_inv_M[i][0] * in_CCM[0][j] +
                     CA_inv_M[i][1] * in_CCM[1][j] +
                     CA_inv_M[i][2] * in_CCM[2][j];
    }
  }

  return MTRUE;
}

MUINT32
DngInfoImp::getRawBitDepth() const {
  return m_u4DngBitDepth;
}

void DngInfoImp::updateDummyShadingMeta(NSCam::IMetadata& rshadingMeta) const {
  HAL_LLSD1("prepare dummy table sizeX %d, sizeY %d",
            rShadingMapSize.w, rShadingMapSize.h);
  MINT32 i4Cnt = rShadingMapSize.w * rShadingMapSize.h * 4;
  NSCam::IMetadata::IEntry entry(MTK_STATISTICS_LENS_SHADING_MAP);
  for (MINT32 i = i4Cnt; i != 0; i--) {
    entry.push_back(1.0f, NSCam::Type2Type<float>());
  }
  rshadingMeta.update(MTK_STATISTICS_LENS_SHADING_MAP, entry);
}

NSCam::IMetadata DngInfoImp::getShadingMapFromMem(
    MBOOL fgShadOn,
    const NSCam::IMetadata::Memory& lscData,
    const bool clip1) const {
  NSCam::IMetadata shadingMeta;
  ILscMgrApi* pLscMgrApi = ILscMgrApi::GetInstance(m_sensor_index);
  const bool byPassSwra = false;
  bool swraEnable = lscData.size() && (fgShadOn != 0) && (pLscMgrApi != nullptr)
                    && (!byPassSwra);
  if (swraEnable) {
    auto uniq_ptr = std::make_unique<std::vector<float>>();
    if (pLscMgrApi->getRaTable(lscData.array(), uniq_ptr.get(),
                            ILscTable::GAIN_FLOAT, clip1)) {
      UPDATE_ENTRY_ARRAY<float>(shadingMeta, MTK_STATISTICS_LENS_SHADING_MAP,
                                (const float*)uniq_ptr->data(),
                                uniq_ptr->size());
    } else {
      HAL_LLSE1("fail to calculate SW RA table");
      updateDummyShadingMeta(shadingMeta);
    }
  } else {
    updateDummyShadingMeta(shadingMeta);
  }
  return shadingMeta;
}

NSCam::IMetadata DngInfoImp::getShadingMapFromHal(
    const NSCam::IMetadata& halMeta,
    const NSCam::IMetadata& appMeta) const {
  NSCam::IMetadata shadingMeta;
  NSCam::IMetadata::Memory prLscData;
  if (QUERY_ENTRY_SINGLE<NSCam::IMetadata::Memory>(halMeta, MTK_LSC_TBL_DATA,
                                                   prLscData)) {
    MUINT8 u1ShadingMode = 0;
    int32_t regen_lsc = 0;
    QUERY_ENTRY_SINGLE(appMeta, MTK_SHADING_MODE, u1ShadingMode);
    QUERY_ENTRY_SINGLE(appMeta, MTK_CONTROL_CAPTURE_REGEN_SHADING_MAP,
                       regen_lsc);
    const bool clip1 =
        (regen_lsc == MTK_CONTROL_CAPTURE_REGEN_SHADING_MAP_ON_CLIP1);
    shadingMeta = getShadingMapFromMem(u1ShadingMode, prLscData, clip1);
  }
  return shadingMeta;
}

MVOID
DngInfoImp::setDngBitDepth(MUINT32 bitDepth) {
  HAL_LLSD1("(old, new) = (%d, %d)", m_u4DngBitDepth, bitDepth);
  m_u4DngBitDepth = bitDepth;
}

};  // namespace NS3Av3
