// Copyright (c) 2020 MediaTek Inc.
#define LOG_TAG "CamCalHelper"

// #include <cam_cal_helper.h>
#include "include/cam_cal_helper.h"
#include <mtkcam-interfaces/hw/mem/cam_cal_drv.h>
#include <mtkcam-interfaces/hw/mem/icam_cal_custom.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

typedef unsigned char u8;
typedef uint16_t u16;
typedef unsigned int u32;

#include <kernel-headers/cam_cal.h>
#include <kernel-headers/cam_cal_define.h>
#include <kernel-headers/cam_cal_format.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <string>

CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMCAL_RESULT);

#define MY_CALLER_NAME "cam_cal"
#define LEGACY_V1_KERNEL_DEV_NAME "/dev/CAM_CAL_DRV"

#define CAM_CAL_SHOW_LOG

#ifdef CAM_CAL_SHOW_LOG
#define CAM_CAL_DRV_LOG(fmt, arg...) CAM_ULOGMD(LOG_TAG " " fmt, ##arg)
#define CAM_CAL_DRV_ERR(fmt, arg...) \
  CAM_ULOGME(LOG_TAG "Err: %5d: " fmt, __LINE__, ##arg)
#else
#define CAM_CAL_DRV_LOG(fmt, arg...) void(0)
#define CAM_CAL_DRV_ERR(fmt, arg...) void(0)
#endif

#define CAM_CAL_DRV_LOG_IF(cond, ...) \
  do {                                \
    if ((cond)) {                     \
      CAM_CAL_DRV_LOG(__VA_ARGS__);   \
    }                                 \
  } while (0)

NSCam::CamCalHelper::CamCalHelper() : mpCamCalCustom(NULL) {
  CAM_CAL_DRV_LOG("Construct");

  for (int i = 0; i < IDX_MAX_CAM_NUMBER; ++i) {
    mpHalSensor[i] = NULL;
    mpEepromPreload[i] = NULL;
  }
}

NSCam::CamCalHelper::~CamCalHelper() {
  CAM_CAL_DRV_LOG("Destruct");

  if (mpCamCalCustom != NULL) {
    delete mpCamCalCustom;
    mpCamCalCustom = NULL;
  }
  for (int i = 0; i < IDX_MAX_CAM_NUMBER; ++i) {
    if (mpHalSensor[i] != NULL) {
      mpHalSensor[i]->powerOff(MY_CALLER_NAME, 1, reinterpret_cast<MUINT*>(&i));
      mpHalSensor[i]->destroyInstance(MY_CALLER_NAME);
      mpHalSensor[i] = NULL;
    }
    if (mpEepromPreload[i] != NULL) {
      delete mpEepromPreload[i];
      mpEepromPreload[i] = NULL;
    }
  }
}

NSCam::CamCalHelper* NSCam::CamCalHelper::getInstance() {
static NSCam::CamCalHelper singleton;

  return &singleton;
}

unsigned int NSCam::CamCalHelper::getEepromDevIdx(unsigned int devId) {
  unsigned int idx = IMGSENSOR_SENSOR_IDX_MAP(devId);
  IHalSensorList* const pHalSensorList = IHalSensorList::get();
  NSCam::SensorStaticInfo sensorStaticInfo;

  if (pHalSensorList != NULL) {
    pHalSensorList->querySensorStaticInfo(devId, &sensorStaticInfo);
    idx = sensorStaticInfo.sensorDtsIdx;
  }

  return idx;
}

unsigned int NSCam::CamCalHelper::getCamCalData(
    unsigned int* pGetSensorCalData) {
  unsigned int ret = CAM_CAL_ERR_NO_DEVICE;
  enum ENUM_CAM_CAL_DATA_VER_ENUM temp = CAM_CAL_TYPE_NUM;
  std::string eeprom_dev("/dev/camera_eeprom");
  int CamcamFID;
  PCAM_CAL_DATA_STRUCT pGetCalData = (PCAM_CAL_DATA_STRUCT)pGetSensorCalData;
  CAM_CAL_NEED_POWER_ON needPowerOn;
  PCAM_CAL_NEED_POWER_ON pNeedPowerOn = &needPowerOn;

  init();
  if (mpCamCalCustom == NULL) {
    return CAM_CAL_ERR_NO_DEVICE;
  }

  eeprom_dev += std::to_string(getEepromDevIdx(pGetCalData->deviceID));
  CamcamFID = open(eeprom_dev.c_str(), O_RDWR);

  CAM_CAL_DRV_LOG("Get cal data. open dev %s\n", eeprom_dev.c_str());

  if (CamcamFID < 0) {
    CAM_CAL_DRV_ERR("fd open fail! (%s)", strerror(errno));
    return CAM_CAL_ERR_NO_DEVICE;
  }

  if (ioctl(CamcamFID, CAM_CALIOC_G_GKI_QUERY, pGetSensorCalData) == 0) {
    /* GKI path */
    pNeedPowerOn->Command = pGetCalData->Command;
    pNeedPowerOn->sensorID = pGetCalData->sensorID;
    pNeedPowerOn->deviceID = pGetCalData->deviceID;
    if (ioctl(CamcamFID, CAM_CALIOC_G_GKI_NEED_POWER_ON, pNeedPowerOn) == 0) {
      // Try to read cam_cal without power on
      temp = pGetCalData->DataVer;
      ret = ioctl(CamcamFID, CAM_CALIOC_G_GKI_READ, pGetSensorCalData);
      CAM_CAL_DRV_LOG("Try to read cam_cal without power on, ret = %u", ret);
      // Read cam_cal with power on
      if (ICamCalCustom::sDrvConfig.enableAutoPowerOn &&
          pNeedPowerOn->needPowerOn && ret) {
        if (!sensorPowerOn(pGetCalData->deviceID, pGetCalData->sensorID)) {
          CAM_CAL_DRV_ERR("Power on sensor dev 0x%x failed",
                          pGetCalData->deviceID);
          close(CamcamFID);
          return CAM_CAL_ERR_NO_DEVICE;
        }
        pGetCalData->DataVer = CAM_CAL_TYPE_NUM;
        ret = ioctl(CamcamFID, CAM_CALIOC_G_GKI_READ, pGetSensorCalData);
        if (pGetCalData->DataVer == CAM_CAL_TYPE_NUM) {
          pGetCalData->DataVer = temp;
        }
        sensorPowerOff(pGetCalData->deviceID, pGetCalData->sensorID);
        close(CamcamFID);
        return ret;
      }
    } else {
      // (forced to) Read cam_cal with power on
      if (ICamCalCustom::sDrvConfig.enableAutoPowerOn) {
        if (!sensorPowerOn(pGetCalData->deviceID, pGetCalData->sensorID)) {
          CAM_CAL_DRV_ERR("Power on sensor dev 0x%x failed",
                          pGetCalData->deviceID);
          close(CamcamFID);
          return CAM_CAL_ERR_NO_DEVICE;
        }
        ret = ioctl(CamcamFID, CAM_CALIOC_G_GKI_READ, pGetSensorCalData);
      }
    }
  } else {
    /* legacy path */
    ret = mpCamCalCustom->getCalData(pGetSensorCalData);
  }

  if (ICamCalCustom::sDrvConfig.enableAutoPowerOn) {
    sensorPowerOff(pGetCalData->deviceID, pGetCalData->sensorID);
  }

  close(CamcamFID);
  return ret;
}

void NSCam::CamCalHelper::init() {
  if (mpCamCalCustom == NULL)
    mpCamCalCustom = ICamCalCustom::createInstance(this);
}

int NSCam::CamCalHelper::getSensorIndexByDev(unsigned int devId) {
  IHalSensorList* const pHalSensorList = IHalSensorList::get();

  if (pHalSensorList == NULL)
    return -1;

  unsigned int const sensorNum = pHalSensorList->queryNumberOfSensors();

  for (unsigned int i = 0; i < sensorNum; ++i) {
    auto deviceId = pHalSensorList->sensorIdx2PhyDeviceId(i);
    if (pHalSensorList->querySensorDevIdx(deviceId) == devId)
      return deviceId;
  }

  // not found
  return -1;
}

bool NSCam::CamCalHelper::sensorPowerOn(unsigned int sensorDev,
                                 unsigned int sensorId) {
  unsigned int devId = mpCamCalCustom->getEepromSensorDev(sensorDev, sensorId);
  CAM_CAL_DRV_LOG("Sensor dev 0x%x, EEPROM dev 0x%x", sensorDev, devId);

  unsigned int idx = getSensorIndexByDev(devId);

  if (idx >= IDX_MAX_CAM_NUMBER) {
    CAM_CAL_DRV_ERR("Bad dev id 0x%x and index %d", devId, idx);
    return false;
  }
  if (mpHalSensor[idx] == NULL) {
    CAM_CAL_DRV_LOG("Power on sensor index %u", idx);
    IHalSensorList* const pHalSensorList = IHalSensorList::get();
    if (pHalSensorList == NULL)
      return false;
    mpHalSensor[idx] = pHalSensorList->createSensor(MY_CALLER_NAME, idx);
    if (!mpHalSensor[idx]->powerOn(MY_CALLER_NAME, 1,
          reinterpret_cast<MUINT*>(&idx))) {
      mpHalSensor[idx]->destroyInstance(MY_CALLER_NAME);
      mpHalSensor[idx] = NULL;
      return false;
    }
  }
  return true;
}

bool NSCam::CamCalHelper::sensorPowerOff(unsigned int sensorDev,
                                  unsigned int sensorId) {
  unsigned int devId = mpCamCalCustom->getEepromSensorDev(sensorDev, sensorId);
  CAM_CAL_DRV_LOG("Sensor dev 0x%x, EEPROM dev 0x%x", sensorDev, devId);

  unsigned int idx = getSensorIndexByDev(devId);

  if (idx >= IDX_MAX_CAM_NUMBER) {
    CAM_CAL_DRV_ERR("Bad dev id 0x%x and index %d", devId, idx);
    return false;
  }
  if (mpHalSensor[idx] != NULL) {
    CAM_CAL_DRV_LOG("Power off sensor index %u", idx);
    mpHalSensor[idx]->powerOff(MY_CALLER_NAME, 1,
      reinterpret_cast<MUINT*>(&idx));
    mpHalSensor[idx]->destroyInstance(MY_CALLER_NAME);
    mpHalSensor[idx] = NULL;
  }
  return true;
}

int NSCam::CamCalHelper::readData(unsigned int sensorId,
                           unsigned int deviceId,
                           unsigned int offset,
                           unsigned int length,
                           unsigned char* data) {
  int preloadIndex = IMGSENSOR_SENSOR_DUAL2IDX(deviceId);

  if (preloadIndex < 0 || preloadIndex >= IDX_MAX_CAM_NUMBER) {
    CAM_CAL_DRV_LOG("Invalid DeviceID ID: 0x%x", deviceId);
    return -1;
  }

  unsigned int bufSize = ICamCalCustom::sDrvConfig.preloadSizeLimit;

  if (bufSize == 0) {
    bufSize = ICamCalCustom::sDrvConfig.preloadSizeLimitByIndex[preloadIndex];
  }

  if (ICamCalCustom::sDrvConfig.enablePreload) {
    // Preloading to memory and read from memory
    if (mpEepromPreload[preloadIndex] == NULL) {
      CAM_CAL_DRV_LOG("Preloading data %u bytes", bufSize);
      mpEepromPreload[preloadIndex] = new unsigned char[bufSize];
      if (readDataFromEeprom(sensorId, deviceId, 0, bufSize,
                             mpEepromPreload[preloadIndex]) != bufSize) {
        CAM_CAL_DRV_LOG("Preload data failed");
        delete mpEepromPreload[preloadIndex];
        mpEepromPreload[preloadIndex] = NULL;
      }
    }
    if ((mpEepromPreload[preloadIndex] != NULL) &&
        (offset + length <= bufSize)) {
      CAM_CAL_DRV_LOG("Read data from memory[%d]", preloadIndex);
      memcpy(data, mpEepromPreload[preloadIndex] + offset, length);
      return length;
    }
  }
  // Read data from EEPROM
  CAM_CAL_DRV_LOG("Read data from EEPROM");
  return readDataFromEeprom(sensorId, deviceId, offset, length, data);
}

int NSCam::CamCalHelper::readDataFromEeprom(unsigned int sensorId,
                                     unsigned int deviceId,
                                     unsigned int offset,
                                     unsigned int length,
                                     unsigned char* data) {
  int ret = 0;
  std::string eeprom_dev("/dev/camera_eeprom");
  int CamcamFID;
  stCAM_CAL_INFO_STRUCT cam_calCfg;
  struct CAM_CAL_SENSOR_INFO sensor_info;
  bool isLegacy = (access(LEGACY_V1_KERNEL_DEV_NAME, F_OK) == 0);

  if (isLegacy) {
    CamcamFID = open(LEGACY_V1_KERNEL_DEV_NAME, O_RDWR);
  } else {
    eeprom_dev += std::to_string((getEepromDevIdx(deviceId)));
    CamcamFID = open(eeprom_dev.c_str(), O_RDWR);
  }

  if (CamcamFID < 0) {
    CAM_CAL_DRV_ERR("fd open fail! (%s)", strerror(errno));
    return 0;
  }

  if (ICamCalCustom::sDrvConfig.enableAutoPowerOn) {
    // power on eeprom
    if (!sensorPowerOn(deviceId, sensorId)) {
      CAM_CAL_DRV_ERR("Power on sensor dev 0x%x failed", deviceId);
      close(CamcamFID);
      return 0;
    }
  }

  if (isLegacy) {
    cam_calCfg.u4Offset = offset;
    cam_calCfg.u4Length = length;
    cam_calCfg.pu1Params = reinterpret_cast<u8*>(data);
    cam_calCfg.sensorID = sensorId;
    cam_calCfg.deviceID = deviceId;

    ret = ioctl(CamcamFID, CAM_CALIOC_G_READ, &cam_calCfg);
  } else {
    sensor_info.sensor_id = sensorId;
    ioctl(CamcamFID, CAM_CALIOC_S_SENSOR_INFO, &sensor_info);

    if (lseek(CamcamFID, offset, SEEK_SET) >= 0)
      ret = read(CamcamFID, data, length);
  }

  close(CamcamFID);

  CAM_CAL_DRV_LOG("read return %d", ret);
  if (ret > 0)
    return ret;
  return 0;
}
