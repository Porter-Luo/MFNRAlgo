/********************************************************************************************
 *     Copyright [2020] <MediaTek>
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
#define LOG_TAG "LscTuningProvider"
#include <aaa/lsc_mgr/lsc_mtk/LscTuningProvider.h>

#include <LscUtil.h>
#include <aaa_hal_private.h>
#include <private/aaa_utils.h>
#include <memory>
#include <unordered_map>
#include <utility>

#if ((LSC_VER == ISP7) || (LSC_VER == ISP7S))
  typedef isp_tsfparaextbl_Param type_tsfplus_param;
#else
  typedef isp_tsfplus_Param type_tsfplus_param;
#endif

// aka v1_0::TuningDataProvider
typedef mtk::isphal::v1::TuningDataProviderTypeHelper<
    mtk::isphal::v1_0::TuningDataProvider::Ver>::Type TuningProviderType;

#define MY_INST NS3Av3::INST_T<LscTuningProvider>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultiton;
static std::mutex g_lock;

LscTuningProvider* LscTuningProvider::getInstance(uint32_t const sensor_idx,
                                                  uint64_t const user_id) {
  if (sensor_idx >= SENSOR_IDX_MAX) {
    LSC_ERR("Unsupport sensor Index: %d", sensor_idx);
    return nullptr;
  }
  MY_INST& rSingleton = gMultiton[std::make_pair(sensor_idx, user_id)];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance =
        std::make_unique<LscTuningProvider>(sensor_idx, user_id);
  });
  return rSingleton.instance.get();
}

LscTuningProvider::LscTuningProvider(uint32_t sensorIdx, uint64_t user_id)
    : m_sensorIdx(sensorIdx),
      m_user_id(user_id),
      m_sensor_name("NA"),
      m_bLogEn(false),
      m_mappingInfo(),
      m_ShadingLut(),
      m_ZoomLensPara(),
      m_TsfExtPara(),
      m_TsfPara{},
      m_TsfData{} {
        m_dev_id = NS3Av3::mapSensorIdxToDev(m_sensorIdx);
      }

void LscTuningProvider::updateTuningData(
    const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rmapping_info) {

  auto tuning_provider = mtk::isphal::v1::ITuningDataProvider::createInstance(
      m_sensorIdx, m_dev_id, CAMSYS_USER_ID);
  auto _provider = static_cast<TuningProviderType*>(tuning_provider.get());
  m_mappingInfo = rmapping_info;
  int32_t ret = 0;
  m_sensor_name = _provider->get_DB_sensor_name();
  ret |=
      _provider->readData<mtk::isphal::v1_0::IspGroupType_LSC_CONFIG,
                          mtk::isphal::v1_0::IspGroupType_LSC_CONFIG::DBType>(
          reinterpret_cast<isp_lscconfig_Param*>(&m_ShadingLut), m_mappingInfo,
          NSIspTuning::IDXCACHE_STAGE_P1);
  ret |=
      _provider
          ->readData<mtk::isphal::v1_0::IspGroupType_LSC_ENRESERVE,
                     mtk::isphal::v1_0::IspGroupType_LSC_ENRESERVE::DBType>(
              reinterpret_cast<isp_lscen_Param*>(m_ShadingLut.EnableReserved),
              m_mappingInfo, NSIspTuning::IDXCACHE_STAGE_P1);
  ret |=
      _provider
          ->readData<mtk::isphal::v1_0::IspGroupType_LSC_PARARESERVE,
                     mtk::isphal::v1_0::IspGroupType_LSC_PARARESERVE::DBType>(
              reinterpret_cast<isp_lscpara_Param*>(m_ShadingLut.ParaReserved),
              m_mappingInfo, NSIspTuning::IDXCACHE_STAGE_P1);
  ret |=
      _provider->readData<mtk::isphal::v1_0::IspGroupType_LSC_CAPTBL0,
                          mtk::isphal::v1_0::IspGroupType_LSC_CAPTBL0::DBType>(
          reinterpret_cast<isp_lsccapct0tbl_Param*>(m_ShadingLut.CapTable[0]),
          m_mappingInfo, NSIspTuning::IDXCACHE_STAGE_P1);
  ret |=
      _provider->readData<mtk::isphal::v1_0::IspGroupType_LSC_CAPTBL1,
                          mtk::isphal::v1_0::IspGroupType_LSC_CAPTBL1::DBType>(
          reinterpret_cast<isp_lsccapct1tbl_Param*>(m_ShadingLut.CapTable[1]),
          m_mappingInfo, NSIspTuning::IDXCACHE_STAGE_P1);
  ret |=
      _provider->readData<mtk::isphal::v1_0::IspGroupType_LSC_CAPTBL2,
                          mtk::isphal::v1_0::IspGroupType_LSC_CAPTBL2::DBType>(
          reinterpret_cast<isp_lsccapct2tbl_Param*>(m_ShadingLut.CapTable[2]),
          m_mappingInfo, NSIspTuning::IDXCACHE_STAGE_P1);
  ret |=
      _provider->readData<mtk::isphal::v1_0::IspGroupType_LSC_CAPTBL3,
                          mtk::isphal::v1_0::IspGroupType_LSC_CAPTBL3::DBType>(
          reinterpret_cast<isp_lsccapct3tbl_Param*>(m_ShadingLut.CapTable[3]),
          m_mappingInfo, NSIspTuning::IDXCACHE_STAGE_P1);
  ret |= _provider
             ->readData<mtk::isphal::v1_0::IspGroupType_LSC_OTPCONFIG,
                        mtk::isphal::v1_0::IspGroupType_LSC_OTPCONFIG::DBType>(
                 reinterpret_cast<isp_lscotpconfig_Param*>(
                     &m_ShadingLut.SensorGoldenCalTable),
                 m_mappingInfo, NSIspTuning::IDXCACHE_STAGE_P1);
  ret |=
      _provider->readData<mtk::isphal::v1_0::IspGroupType_LSC_OTPTBL,
                          mtk::isphal::v1_0::IspGroupType_LSC_OTPTBL::DBType>(
          reinterpret_cast<isp_lscotptbl_Param*>(
              m_ShadingLut.SensorGoldenCalTable.GainTable),
          m_mappingInfo, NSIspTuning::IDXCACHE_STAGE_P1);
  ret |=
      _provider->readData<mtk::isphal::v1_0::IspGroupType_LSC_ZOOMPARA,
                          mtk::isphal::v1_0::IspGroupType_LSC_ZOOMPARA::DBType>(
          reinterpret_cast<isp_lsczoom_Param*>(&m_ZoomLensPara), m_mappingInfo,
          NSIspTuning::IDXCACHE_STAGE_P1);
  ret |=
      _provider->readData<mtk::isphal::v1_0::IspGroupType_LSC_ZOOMTBL,
                          mtk::isphal::v1_0::IspGroupType_LSC_ZOOMTBL::DBType>(
          reinterpret_cast<isp_lsczoomtbl_Param*>(m_ZoomLensPara.para),
          m_mappingInfo, NSIspTuning::IDXCACHE_STAGE_P1);
  ret |=
      _provider->readData<mtk::isphal::v1_0::IspGroupType_LSC_TSFEXTBL,
                          mtk::isphal::v1_0::IspGroupType_LSC_TSFEXTBL::DBType>(
          reinterpret_cast<type_tsfplus_param*>(&m_TsfExtPara),
          m_mappingInfo, NSIspTuning::IDXCACHE_STAGE_P1);
  updateTsfTuningData(rmapping_info);
  LSC_ASSERT(0 == ret, "get LSC tuning data failed!");

  controlTuningData();

  LSC_LOG("db_sensor_name:%s", m_sensor_name.c_str());
}

void LscTuningProvider::updateTsfTuningData(
    const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rmapping_info) {
  std::lock_guard<std::mutex> lock(g_lock);
  auto tuning_provider =
      mtk::isphal::v1::ITuningDataProvider::createInstance(
      m_sensorIdx, m_dev_id, CAMSYS_USER_ID);
  auto _provider = static_cast<TuningProviderType*>(tuning_provider.get());
  m_mappingInfo = rmapping_info;
  int32_t ret = 0;
  ret |= _provider->readData<mtk::isphal::v1_0::IspGroupType_TSF_PARA,
                             mtk::isphal::v1_0::IspGroupType_TSF_PARA::DBType>(
      reinterpret_cast<isp_tsfparatbl_Param*>(m_TsfPara), m_mappingInfo,
      NSIspTuning::IDXCACHE_STAGE_P1);
  ret |= _provider->readData<mtk::isphal::v1_0::IspGroupType_TSF_DATA,
                             mtk::isphal::v1_0::IspGroupType_TSF_DATA::DBType>(
      reinterpret_cast<isp_tsfdatatbl_Param*>(m_TsfData), m_mappingInfo,
      NSIspTuning::IDXCACHE_STAGE_P1);
  LSC_ASSERT(0 == ret, "get TSF tuning data failed!");
}

void LscTuningProvider::controlTuningData() {
  // adb control tuning data
  m_ShadingLut.EnableReserved[LSC_EN_REV_BY_DAC] =
      NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.lsc_mgr.dac.enable",
          m_ShadingLut.EnableReserved[LSC_EN_REV_BY_DAC]);
  m_ShadingLut.DacStep = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.lsc_mgr.dac.step", m_ShadingLut.DacStep);
  m_ShadingLut.Dac_interval = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.lsc_mgr.dac.interval", m_ShadingLut.Dac_interval);
  m_ShadingLut.EnableReserved[LSC_EN_REV_OTP_ALIGN] =
      NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.GuOtpAlign.enable",
          m_ShadingLut.EnableReserved[LSC_EN_REV_OTP_ALIGN]);
  m_TsfExtPara.para[0] = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.preview_cns.enable", m_TsfExtPara.para[0]);
}

void LscTuningProvider::setInitInfo(const LSC_INIT_INFO_T& initInfo) {
  std::lock_guard<std::mutex> lock(g_lock);
  void* dst;
  auto& sensorInitInfo = m_initInfo[m_sensorIdx];
  sensorInitInfo.calData = initInfo.CalData;
  sensorInitInfo.calData_16_9 = initInfo.CalData_16_9 ?
      std::make_unique<CAM_CAL_LSC_DATA_STRUCT>(*initInfo.CalData_16_9) :
      nullptr;
  dst = memcpy(&sensorInitInfo.sensorCropWin,
         &initInfo.sensorResolution.rSensorCropWin,
         sizeof(sensorInitInfo.sensorCropWin));
  sensorInitInfo.fullSensorMode = initInfo.sensorResolution.eFullSensorMode;
  sensorInitInfo.numSensorModes = initInfo.sensorResolution.numSensorModes;
  sensorInitInfo.rawFmtType = initInfo.sensorResolution.rawFmtType;
  dst = memcpy(&sensorInitInfo.transformCfg, &initInfo.transformCfg,
         sizeof(sensorInitInfo.transformCfg));
  sensorInitInfo.isValid = true;
}

LscTuningProviderInitInfo_T* LscTuningProvider::getInitInfo() {
  auto& sensorInitInfo = m_initInfo[m_sensorIdx];
  if (!sensorInitInfo.isValid) {
    LSC_ERR("Init info invalid! please init LscMgr in first place");
    return nullptr;
  }
  return &sensorInitInfo;
}
