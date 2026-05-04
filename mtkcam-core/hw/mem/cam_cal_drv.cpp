// Copyright (c) 2020 MediaTek Inc.
#define LOG_TAG "CamCalDrv"
#define MTK_LOG_ENABLE 1

#include <fcntl.h>
#include <mtkcam-interfaces/hw/mem/cam_cal_drv.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <unistd.h>
#include <string>
#include "include/cam_cal_drv_imp.h"
#include "include/cam_cal_helper.h"



#include "inc/camera_custom_cam_cal.h"

#define VIRTUAL_DUMP_SUPPORT

CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMCAL_RESULT);
#define PROPERTY_VALUE_MAX 92  //  follow the number in cutils/properties.h

/*******************************************************************************
 *
 ********************************************************************************/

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

/*******************************************************************************
 * PTHREAD_MUTEX
 ********************************************************************************/
static pthread_mutex_t mCam_Cal_Mutex = PTHREAD_MUTEX_INITIALIZER;

/*******************************************************************************
 *
 ********************************************************************************/
CAM_CAL_DATA_STRUCT CamCalDrv::StCamCalCaldata;

/*******************************************************************************
 *
 ********************************************************************************/
CamCalDrvBase* CamCalDrvBase::createInstance() {
  return CamCalDrv::getInstance();
}

/*******************************************************************************
 *
 ********************************************************************************/
CamCalDrvBase* CamCalDrv::getInstance() {
  static CamCalDrv singleton;
  return &singleton;
}

/*******************************************************************************
 *
 ********************************************************************************/
void CamCalDrv::destroyInstance() {}

/*******************************************************************************
 *
 ********************************************************************************/
CamCalDrv::CamCalDrv() : CamCalDrvBase() {}

/*******************************************************************************
 *
 ********************************************************************************/
CamCalDrv::~CamCalDrv() {}

int CamCalDrv::getDumpEnable() {
  char value[PROPERTY_VALUE_MAX] = {'\0'};

  NSCam::Utils::Properties::property_get("vendor.camcaldrv.log", value, "0");
  return atoi(value);
}

int CamCalDrv::getVirtualMode() {
  char value[PROPERTY_VALUE_MAX] = {'\0'};

  NSCam::Utils::Properties::property_get(
          "vendor.debug.virtual.eeprom", value, "0");
  return atoi(value);
}

int CamCalDrv::GetCamCalCalDataBase(uint32_t i4SensorDevId,
                                    CAMERA_CAM_CAL_TYPE_ENUM a_eCamCalDataType,
                                    PCAM_CAL_DATA_STRUCT pCamCalData) {
  unsigned int result;
  MINT32 i4CurrSensorId;
  MINT32 dumpEnable = getDumpEnable();
  MINT32 virtualMode = getVirtualMode();

  CAM_CAL_DRV_LOG_IF(dumpEnable, "CamCalDrv::GetCamCalCalDataBase().");
  CAM_CAL_DRV_LOG_IF(dumpEnable, "CAMERA_CAM_CAL_TYPE_ENUM: %d",
                     a_eCamCalDataType);

  // Check parameter
  if ((a_eCamCalDataType >= CAMERA_CAM_CAL_DATA_LIST) ||
      (pCamCalData == NULL)) {
    CAM_CAL_DRV_ERR(
        "[CAM_CAL_ERR_NO_CMD] "
        "i4SensorDevId(%u),a_eCamCalDataType(%u),pCamCalData(%p)",
        i4SensorDevId, a_eCamCalDataType, pCamCalData);

    return CAM_CAL_ERR_NO_CMD;
  }

  // Get sensor id
  CAM_CAL_DRV_LOG_IF(dumpEnable, "Get the sensor id of sensor dev: %u",
                     i4SensorDevId);

  NSCam::IHalSensorList* const pSensorList = NSCam::IHalSensorList::get();
  NSCam::SensorStaticInfo senStaticInfo;

  if (pSensorList == NULL)
    return CAM_CAL_ERR_NO_DEVICE;

  switch (i4SensorDevId) {
    case NSCam::SENSOR_DEV_MAIN_3D:
      pSensorList->querySensorStaticInfo(NSCam::SENSOR_DEV_MAIN
        , &senStaticInfo);
      i4CurrSensorId = senStaticInfo.sensorDevID;
      CAM_CAL_DRV_LOG_IF(dumpEnable, "i4CurrSensorId 0x%x...", i4CurrSensorId);
      break;
    default:
      if ((IMGSENSOR_SENSOR_IDX_MAP(i4SensorDevId)) !=
          IMGSENSOR_SENSOR_IDX_NONE) {
        pSensorList->querySensorStaticInfo(i4SensorDevId, &senStaticInfo);
        i4CurrSensorId = senStaticInfo.sensorDevID;
        CAM_CAL_DRV_LOG_IF(dumpEnable, "i4CurrSensorId 0x%x...",
                           i4CurrSensorId);
      } else {
        CAM_CAL_DRV_ERR("[CAM_CAL_ERR_NO_DEVICE] i4SensorDevId = %u",
                        i4SensorDevId);
        return CAM_CAL_ERR_NO_DEVICE;
      }
      break;
  }

  // Get cal data
  CAM_CAL_DRV_LOG_IF(
      dumpEnable,
      "Start to get CamCal data!! CamCalDrv::GetCamCalCalDataBase().....");
#ifdef VIRTUAL_DUMP_SUPPORT
  /* 2020.8.14 Virtual EEPROM */ /* 2020.11.19 Virtual EEPROM add check flow */
  switch (virtualMode) {
    case 1:  //  Dump parsed cal data to .bin
      CAM_CAL_DRV_LOG_IF(dumpEnable, "virtual dump mode 1: Started.");
      if (dumpEepromToFile(i4SensorDevId, i4CurrSensorId))
        CAM_CAL_DRV_LOG_IF(dumpEnable, "virtual dump mode 1: Done.");
      else
        CAM_CAL_DRV_LOG_IF(dumpEnable, "virtual dump mode 1: Failed.");
      break;
    case 2:  //  Read parsed cal data from .bin
      CAM_CAL_DRV_LOG_IF(dumpEnable, "virtual dump mode 2: Started.");
      if (readEepromFromFile(i4SensorDevId,
          i4CurrSensorId, pCamCalData, a_eCamCalDataType)) {
        CAM_CAL_DRV_LOG_IF(dumpEnable, "virtual dump mode 2: Done.");
        return CAM_CAL_ERR_NO_ERR;
      } else {
        CAM_CAL_DRV_LOG_IF(dumpEnable, "virtual dump mode 2: Failed.");
        return CamCalReturnErr[a_eCamCalDataType];
      }
      break;
    case 0:
      break;
    default:
      CAM_CAL_DRV_ERR("Not supported mode of virtual dump!");
      break;
  }
#endif
  pCamCalData->deviceID = i4SensorDevId;
  pCamCalData->Command = a_eCamCalDataType;
#ifdef CAM_CAL_SUPPORT  // 20170616
  pCamCalData->sensorID = i4CurrSensorId;
  result =
      NSCam::CamCalHelper::getInstance()
        ->getCamCalData((unsigned int*)pCamCalData);
#else
  result = CamCalReturnErr[a_eCamCalDataType];
#endif

  return result;
}

int CamCalDrv::GetCamCalCalData(uint32_t i4SensorDevId,
                                CAMERA_CAM_CAL_TYPE_ENUM a_eCamCalDataType,
                                void* a_pCamCalData) {
  unsigned int result;
  PCAM_CAL_DATA_STRUCT la_pCamCalData = (PCAM_CAL_DATA_STRUCT)a_pCamCalData;
  PCAM_CAL_DATA_STRUCT pCamcalData = &StCamCalCaldata;
  MINT32 dumpEnable = getDumpEnable();

  //  Check parameter
  if (a_pCamCalData == NULL) {
    CAM_CAL_DRV_ERR(
        "[CAM_CAL_ERR_NO_CMD] "
        "i4SensorDevId(%u),a_eCamCalDataType(%u),a_pCamCalData(%p)",
        i4SensorDevId, a_eCamCalDataType, a_pCamCalData);

    return CAM_CAL_ERR_NO_CMD;
  }

  pthread_mutex_lock(&mCam_Cal_Mutex);

  result = GetCamCalCalDataBase(i4SensorDevId, a_eCamCalDataType, pCamcalData);

  if (result == CAM_CAL_ERR_NO_ERR)
    memcpy((unsigned char*)la_pCamCalData, (unsigned char*)pCamcalData,
           sizeof(CAM_CAL_DATA_STRUCT));

  pthread_mutex_unlock(&mCam_Cal_Mutex);

  //  Dump error messages
  CAM_CAL_DRV_LOG_IF(dumpEnable, "All CAM_CAL ERROR if any.");
  for (MUINT32 mulIdx = 0; mulIdx < CAMERA_CAM_CAL_DATA_LIST; mulIdx++) {
    if (result & CamCalReturnErr[mulIdx])
      CAM_CAL_DRV_LOG_IF(dumpEnable, "Return ERROR %s",
                         CamCalErrString[mulIdx]);
  }

  CAM_CAL_DRV_LOG_IF(
      dumpEnable, "Done get CamCal data!! CamCalDrv::GetCamCalCalData().....");

  return result;
}

int CamCalDrv::GetCamCalCalDataV2(uint32_t i4SensorDevId,
                                  CAMERA_CAM_CAL_TYPE_ENUM a_eCamCalDataType,
                                  void* a_pCamCalData,
                                  unsigned int calDataSize) {
  unsigned int result;
  PCAM_CAL_DATA_STRUCT pCamcalData = &StCamCalCaldata;
  MINT32 dumpEnable = getDumpEnable();
  unsigned int expectSize = 0;

  switch (a_eCamCalDataType) {
    case CAMERA_CAM_CAL_DATA_MODULE_VERSION:
      expectSize = sizeof(CAM_CAL_MODULE_VERSION_STRUCT);
      break;
    case CAMERA_CAM_CAL_DATA_PART_NUMBER:
      expectSize = sizeof(CAM_CAL_PART_NUM_STRUCT);
      break;
    case CAMERA_CAM_CAL_DATA_SHADING_TABLE:
    case CAMERA_CAM_CAL_DATA_SHADING_TABLE_16_9:
      expectSize = sizeof(CAM_CAL_LSC_DATA_STRUCT);
      break;
    case CAMERA_CAM_CAL_DATA_3A_GAIN:
      expectSize = sizeof(CAM_CAL_2A_DATA_STRUCT);
      break;
    case CAMERA_CAM_CAL_DATA_STEREO_DATA:
      expectSize = sizeof(CAM_CAL_STEREO_DATA_STRUCT);
      break;
    case CAMERA_CAM_CAL_DATA_PDAF:
      expectSize = sizeof(CAM_CAL_PDAF_DATA_STRUCT);
      break;
    case CAMERA_CAM_CAL_DATA_DUMP:
      expectSize = sizeof(CAM_CAL_DATA_STRUCT);
      break;
    case CAMERA_CAM_CAL_DATA_LENS_ID:
      expectSize = sizeof(CAM_CAL_LENS_ID_STRUCT);
      break;
    default:
      CAM_CAL_DRV_ERR("[CAM_CAL_ERR_NO_CMD] a_eCamCalDataType(0x%8x)",
                      a_eCamCalDataType);
      return CAM_CAL_ERR_NO_CMD;
  }

  // Check parameter
  if (a_pCamCalData == NULL || expectSize != calDataSize) {
    CAM_CAL_DRV_ERR(
        "[CAM_CAL_ERR_NO_CMD] "
        "i4SensorDevId(%u),a_eCamCalDataType(%u),a_pCamCalData(%p), "
        "calDataSize(%u)",
        i4SensorDevId, a_eCamCalDataType, a_pCamCalData, calDataSize);

    return CAM_CAL_ERR_NO_CMD;
  }

  pthread_mutex_lock(&mCam_Cal_Mutex);

  result = GetCamCalCalDataBase(i4SensorDevId, a_eCamCalDataType, pCamcalData);

  // Copy result
  if (result == CAM_CAL_ERR_NO_ERR) {
    switch (a_eCamCalDataType) {
      case CAMERA_CAM_CAL_DATA_MODULE_VERSION: {
        PCAM_CAL_MODULE_VERSION_STRUCT pRetData =
            (PCAM_CAL_MODULE_VERSION_STRUCT)a_pCamCalData;
        memcpy(&(pRetData->DataVer), &(pCamcalData->DataVer),
               sizeof(CAM_CAL_DATA_VER_ENUM));
      } break;
      case CAMERA_CAM_CAL_DATA_PART_NUMBER: {
        PCAM_CAL_PART_NUM_STRUCT pRetData =
            (PCAM_CAL_PART_NUM_STRUCT)a_pCamCalData;
        memcpy(&(pRetData->PartNumber), &(pCamcalData->PartNumber),
               sizeof(pCamcalData->PartNumber));
      } break;
      case CAMERA_CAM_CAL_DATA_SHADING_TABLE:
      case CAMERA_CAM_CAL_DATA_SHADING_TABLE_16_9: {
        PCAM_CAL_LSC_DATA_STRUCT pRetData =
            (PCAM_CAL_LSC_DATA_STRUCT)a_pCamCalData;
        memcpy(&(pRetData->SingleLsc), &(pCamcalData->SingleLsc),
               sizeof(CAM_CAL_SINGLE_LSC_STRUCT));
      } break;
      case CAMERA_CAM_CAL_DATA_3A_GAIN: {
        PCAM_CAL_2A_DATA_STRUCT pRetData =
            (PCAM_CAL_2A_DATA_STRUCT)a_pCamCalData;
        memcpy(&(pRetData->Single2A), &(pCamcalData->Single2A),
               sizeof(CAM_CAL_SINGLE_2A_STRUCT));
      } break;
      case CAMERA_CAM_CAL_DATA_STEREO_DATA: {
        PCAM_CAL_STEREO_DATA_STRUCT pRetData =
            (PCAM_CAL_STEREO_DATA_STRUCT)a_pCamCalData;
        memcpy(&(pRetData->Stereo_Data), &(pCamcalData->Stereo_Data),
               sizeof(CAM_CAL_Stereo_Data_STRUCT));
      } break;
      case CAMERA_CAM_CAL_DATA_PDAF: {
        PCAM_CAL_PDAF_DATA_STRUCT pRetData =
            (PCAM_CAL_PDAF_DATA_STRUCT)a_pCamCalData;
        memcpy(&(pRetData->PDAF), &(pCamcalData->PDAF),
               sizeof(CAM_CAL_PDAF_STRUCT));
      } break;
      case CAMERA_CAM_CAL_DATA_DUMP: {
        PCAM_CAL_DATA_STRUCT pRetData = (PCAM_CAL_DATA_STRUCT)a_pCamCalData;
        memcpy(pRetData, pCamcalData, sizeof(CAM_CAL_DATA_STRUCT));
      } break;
      case CAMERA_CAM_CAL_DATA_LENS_ID: {
        PCAM_CAL_LENS_ID_STRUCT pRetData =
            (PCAM_CAL_LENS_ID_STRUCT)a_pCamCalData;
        memcpy(&(pRetData->LensDrvId), &(pCamcalData->LensDrvId),
               sizeof(CAM_CAL_LENS_ID_STRUCT));
      } break;
      default:
        result = CAM_CAL_ERR_NO_CMD;
        break;
    }
  }

  pthread_mutex_unlock(&mCam_Cal_Mutex);

  // Dump error messages
  CAM_CAL_DRV_LOG_IF(dumpEnable, "All CAM_CAL ERROR if any.");
  for (MUINT32 mulIdx = 0; mulIdx < CAMERA_CAM_CAL_DATA_LIST; mulIdx++) {
    if (result & CamCalReturnErr[mulIdx])
      CAM_CAL_DRV_LOG_IF(dumpEnable, "Return ERROR %s",
                         CamCalErrString[mulIdx]);
  }

  CAM_CAL_DRV_LOG_IF(
      dumpEnable,
      "Done get CamCal data!! CamCalDrv::GetCamCalCalDataV2().....");

  return result;
}

#ifdef VIRTUAL_DUMP_SUPPORT
bool CamCalDrv::dumpEepromToFile(unsigned int SensorDevId, MINT32 SensorId) {
  MINT32 dumpEnable = getDumpEnable();
  unsigned int cmdIdx = 0;
  unsigned int filelen = 0;
  unsigned int len = sizeof(CAM_CAL_VIRTUAL_DUMP_STRUCT);
  unsigned int devIdx = IMGSENSOR_SENSOR_IDX_MAP(SensorDevId);
  unsigned int offset = 0;
  unsigned int size = 0;
  CAM_CAL_VIRTUAL_DUMP_STRUCT VirtualDump;
  PCAM_CAL_VIRTUAL_DUMP_STRUCT pVirtualDump = &VirtualDump;
  PCAM_CAL_DATA_STRUCT pCamCalData = &(pVirtualDump->cali_data);
  std::string bin_file = "/data/eeprom_virtual_dump_"
    + std::to_string(devIdx) + ".bin";
  int BinFileFID = open(bin_file.c_str(), O_RDWR|O_CREAT, 0666);

  if (BinFileFID < 0) {
    CAM_CAL_DRV_ERR(
      "[%d][0x%04x]binary file open failed %d\n",
      devIdx, SensorId, BinFileFID);
    return false;
  }
  filelen = lseek(BinFileFID, 0L, SEEK_END);
  CAM_CAL_DRV_LOG_IF(
    dumpEnable, "[%d][0x%04x]binary file size = 0x%04x Bytes\n",
    devIdx, SensorId, filelen);
  memset(pVirtualDump, 0, len);
  if (filelen > 0) {
    CAM_CAL_DRV_LOG_IF(
      dumpEnable, "[%d][0x%04x]no need to dump\n", devIdx, SensorId);
    close(BinFileFID);
    return true;
  }
  // Need to dump
  CAM_CAL_DRV_LOG_IF(
      dumpEnable, "[%d][0x%04x]need to dump\n", devIdx, SensorId);
  pVirtualDump->size_of_cmd = CAMERA_CAM_CAL_DATA_LIST;
  pVirtualDump->size_of_data = sizeof(CAM_CAL_DATA_STRUCT);
  pCamCalData->deviceID = SensorDevId;
  pCamCalData->sensorID = SensorId;
  for (cmdIdx = CAMERA_CAM_CAL_DATA_MODULE_VERSION;
      cmdIdx < CAMERA_CAM_CAL_DATA_LIST; cmdIdx++) {
    pCamCalData->Command = (CAMERA_CAM_CAL_TYPE_ENUM)cmdIdx;
    if (NSCam::CamCalHelper::getInstance()->getCamCalData(
          (unsigned int*)pCamCalData) == CAM_CAL_ERR_NO_ERR)
      pVirtualDump->has_cmd[cmdIdx] = 1;
  }
  pVirtualDump->has_cmd[CAMERA_CAM_CAL_DATA_DUMP] = 0;
  CAM_CAL_DRV_LOG_IF(dumpEnable, "[%d][0x%04x]write file\n", devIdx, SensorId);
  offset = 0;
  size = 4;
  if (lseek(BinFileFID, offset, SEEK_SET) != offset ||
      write(BinFileFID, &pVirtualDump->size_of_cmd, size) != size) {
    CAM_CAL_DRV_ERR(
      "[%d][0x%04x]write command size failed\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  offset += size;
  size = pVirtualDump->size_of_cmd;
  if (lseek(BinFileFID, offset, SEEK_SET) != offset ||
      write(BinFileFID, pVirtualDump->has_cmd, size) != size) {
    CAM_CAL_DRV_ERR("[%d][0x%04x]write has_command failed\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  offset += size;
  size = 4;
  if (lseek(BinFileFID, offset, SEEK_SET) != offset ||
      write(BinFileFID, &pVirtualDump->size_of_data, size) != size) {
    CAM_CAL_DRV_ERR("[%d][0x%04x]write struct size failed\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  offset += size;
  size = pVirtualDump->size_of_data;
  if (lseek(BinFileFID, offset, SEEK_SET) != offset ||
      write(BinFileFID, pCamCalData, size) != size) {
    CAM_CAL_DRV_ERR("[%d][0x%04x]write data struct failed\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  close(BinFileFID);
  return true;
}

bool CamCalDrv::readEepromFromFile(unsigned int SensorDevId, MINT32 SensorId,
    PCAM_CAL_DATA_STRUCT pDumpData, CAMERA_CAM_CAL_TYPE_ENUM CommandType) {
  MINT32 dumpEnable = getDumpEnable();
  unsigned int cmdIdx = 0;
  unsigned int filelen = 0;
  unsigned int len = sizeof(CAM_CAL_VIRTUAL_DUMP_STRUCT);
  unsigned int datalen = sizeof(CAM_CAL_DATA_STRUCT);
  unsigned int devIdx = IMGSENSOR_SENSOR_IDX_MAP(SensorDevId);
  unsigned int offset = 0;
  unsigned int size = 0;
  unsigned int uint_commandtype = 0;
  CAM_CAL_VIRTUAL_DUMP_STRUCT VirtualDump;
  PCAM_CAL_VIRTUAL_DUMP_STRUCT pVirtualDump = &VirtualDump;
  PCAM_CAL_DATA_STRUCT pCamCalData = &(pVirtualDump->cali_data);
  std::string bin_file = "/data/eeprom_virtual_dump_"
  + std::to_string(devIdx) + ".bin";
  int BinFileFID;

  static bool isCompared = false;
  static bool comparedPass = false;

  uint_commandtype = CommandType;

  if (CommandType >= CAMERA_CAM_CAL_DATA_LIST) {
    CAM_CAL_DRV_ERR(
      "[%d][0x%04x]Not supported command %d\n",
      devIdx, SensorId, CommandType);
    return false;
  }
  BinFileFID = open(bin_file.c_str(), O_RDONLY);
  if (BinFileFID < 0) {
    CAM_CAL_DRV_ERR(
      "[%d][0x%04x]binary file open failed %d\n",
      devIdx, SensorId, BinFileFID);
    return false;
  }
  filelen = lseek(BinFileFID, 0L, SEEK_END);
  CAM_CAL_DRV_LOG_IF(
    dumpEnable, "[%d][0x%04x]binary file size = 0x%04x Bytes\n",
    devIdx, SensorId, filelen);
  if (filelen <= 0) {
    CAM_CAL_DRV_ERR("[%d][0x%04x]empty file\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  // Start to read
  CAM_CAL_DRV_LOG_IF(dumpEnable, "[%d][0x%04x]read file\n", devIdx, SensorId);
  memset(pVirtualDump, 0, len);
  offset = 0;
  size = 4;
  if (lseek(BinFileFID, offset, SEEK_SET) != offset ||
      read(BinFileFID, &pVirtualDump->size_of_cmd, size) != size) {
    CAM_CAL_DRV_ERR("[%d][0x%04x]read command size failed\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  offset += size;
  size = pVirtualDump->size_of_cmd;
  if (pVirtualDump->size_of_cmd > CAMERA_CAM_CAL_DATA_LIST)
    pVirtualDump->size_of_cmd = CAMERA_CAM_CAL_DATA_LIST;
  if (lseek(BinFileFID, offset, SEEK_SET) != offset ||
      read(BinFileFID, pVirtualDump->has_cmd, pVirtualDump->size_of_cmd)
      != pVirtualDump->size_of_cmd) {
    CAM_CAL_DRV_ERR("[%d][0x%04x]read has_command failed\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  for (cmdIdx = CAMERA_CAM_CAL_DATA_MODULE_VERSION;
          cmdIdx < CAMERA_CAM_CAL_DATA_LIST; cmdIdx++)
    if (pVirtualDump->has_cmd[cmdIdx] != 0)
      break;
  if (pVirtualDump->has_cmd[uint_commandtype] == 0) {
    if (cmdIdx == CAMERA_CAM_CAL_DATA_LIST)
      CAM_CAL_DRV_ERR(
        "[%d][0x%04x]no any command in virtual eeprom plz check bin file\n",
        devIdx, SensorId);
    else
      CAM_CAL_DRV_ERR(
        "[%d][0x%04x]no this command in virtual eeprom\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  offset += size;
  size = 4;
  if (lseek(BinFileFID, offset, SEEK_SET) != offset ||
    read(BinFileFID, &pVirtualDump->size_of_data, size) != size) {
    CAM_CAL_DRV_ERR("[%d][0x%04x]read struct size failed\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  offset += size;
  size = pVirtualDump->size_of_data;
  if (pVirtualDump->size_of_data > datalen)
    pVirtualDump->size_of_data = datalen;
  if (lseek(BinFileFID, offset, SEEK_SET) != offset ||
      read(BinFileFID, pCamCalData,
        pVirtualDump->size_of_data) != pVirtualDump->size_of_data) {
    CAM_CAL_DRV_ERR("[%d][0x%04x]read data struct failed\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  pVirtualDump->size_of_cmd = CAMERA_CAM_CAL_DATA_LIST;
  pVirtualDump->size_of_data = sizeof(CAM_CAL_DATA_STRUCT);
  if (dumpDataToFile(SensorDevId, SensorId, pVirtualDump) || !isCompared) {
    comparedPass = compareFiles(SensorDevId, SensorId);
    isCompared = true;
  }
  if (!comparedPass) {
    CAM_CAL_DRV_ERR(
      "[%d][0x%04x]not compared successfully\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  pCamCalData->Command = CommandType;
  memcpy(pDumpData, pCamCalData, datalen);
  close(BinFileFID);
  return true;
}

/**** Check Virtual Dump Data ****/

bool CamCalDrv::dumpDataToFile(unsigned int SensorDevId,
  MINT32 SensorId, PCAM_CAL_VIRTUAL_DUMP_STRUCT pVirtualDump) {
  MINT32 dumpEnable = getDumpEnable();
  unsigned int filelen = 0;
  unsigned int len = sizeof(CAM_CAL_VIRTUAL_DUMP_STRUCT);
  unsigned int devIdx = IMGSENSOR_SENSOR_IDX_MAP(SensorDevId);
  unsigned int offset = 0;
  std::string bin_file = "/data/eeprom_virtual_dump_"
    + std::to_string(devIdx) + "_dup.bin";
  int BinFileFID = open(bin_file.c_str(), O_RDWR|O_CREAT, 0666);

  if (BinFileFID < 0) {
    CAM_CAL_DRV_ERR(
      "[%d][0x%04x]dup binary file open failed %d\n",
      devIdx, SensorId, BinFileFID);
    return false;
  }
  filelen = lseek(BinFileFID, 0L, SEEK_END);
  CAM_CAL_DRV_LOG_IF(dumpEnable,
    "[%d][0x%04x]dup binary file size = 0x%04x Bytes\n",
    devIdx, SensorId, filelen);
  if (filelen == len) {
    CAM_CAL_DRV_LOG_IF(
      dumpEnable, "[%d][0x%04x]no need to dump dup\n", devIdx, SensorId);
    close(BinFileFID);
    // return false: because there is no need to compare files once again
    return false;
  }
  // Need to dump
  CAM_CAL_DRV_LOG_IF(dumpEnable,
    "[%d][0x%04x]need to dump dup\n", devIdx, SensorId);
  if (lseek(BinFileFID, offset, SEEK_SET) != offset ||
    write(BinFileFID, pVirtualDump, len) != len) {
    CAM_CAL_DRV_ERR(
      "[%d][0x%04x]write dup binary file failed\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  close(BinFileFID);
  return true;
}

bool CamCalDrv::compareFiles(unsigned int SensorDevId, MINT32 SensorId) {
  MINT32 dumpEnable = getDumpEnable();
  unsigned int filelen = 0;
  unsigned int len = sizeof(CAM_CAL_VIRTUAL_DUMP_STRUCT);
  unsigned int datalen = sizeof(CAM_CAL_DATA_STRUCT);
  unsigned int devIdx = IMGSENSOR_SENSOR_IDX_MAP(SensorDevId);
  unsigned int offset = 0;
  unsigned int size = 0;
  unsigned int i = 0;
  // data struct from original dump
  CAM_CAL_VIRTUAL_DUMP_STRUCT VirtualDump;
  PCAM_CAL_VIRTUAL_DUMP_STRUCT pVirtualDump = &VirtualDump;
  PCAM_CAL_DATA_STRUCT pCamCalData = &(pVirtualDump->cali_data);
  unsigned char *pData = (unsigned char *)pCamCalData;
  // data struct from dup dump
  CAM_CAL_VIRTUAL_DUMP_STRUCT VirtualDump_dup;
  PCAM_CAL_VIRTUAL_DUMP_STRUCT pVirtualDump_dup = &VirtualDump_dup;
  PCAM_CAL_DATA_STRUCT pCamCalData_dup = &(pVirtualDump_dup->cali_data);
  unsigned char *pData_dup = (unsigned char *)pCamCalData_dup;
/*** Read File ***/
  std::string bin_file = "/data/eeprom_virtual_dump_"
    + std::to_string(devIdx) + ".bin";
  int BinFileFID = open(bin_file.c_str(), O_RDONLY);

  if (BinFileFID < 0) {
    CAM_CAL_DRV_ERR(
      "[%d][0x%04x]binary file open failed %d\n",
      devIdx, SensorId, BinFileFID);
    return false;
  }
  filelen = lseek(BinFileFID, 0L, SEEK_END);
  CAM_CAL_DRV_LOG_IF(dumpEnable,
    "[%d][0x%04x]binary file size = 0x%04x Bytes\n",
    devIdx, SensorId, filelen);
  if (filelen <= 0) {
    CAM_CAL_DRV_ERR("[%d][0x%04x]empty file\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  // Start to read
  CAM_CAL_DRV_LOG_IF(dumpEnable, "[%d][0x%04x]read file\n", devIdx, SensorId);
  memset(pVirtualDump, 0, len);
  offset = 0;
  size = 4;
  if (lseek(BinFileFID, offset, SEEK_SET) != offset ||
    read(BinFileFID, &pVirtualDump->size_of_cmd, size) != size) {
    CAM_CAL_DRV_ERR(
      "[%d][0x%04x]read command size failed\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  offset += size;
  size = pVirtualDump->size_of_cmd;
  if (pVirtualDump->size_of_cmd > CAMERA_CAM_CAL_DATA_LIST)
    pVirtualDump->size_of_cmd = CAMERA_CAM_CAL_DATA_LIST;
  if (lseek(BinFileFID, offset, SEEK_SET) != offset ||
      read(BinFileFID, pVirtualDump->has_cmd,
        pVirtualDump->size_of_cmd) != pVirtualDump->size_of_cmd) {
    CAM_CAL_DRV_ERR(
        "[%d][0x%04x]read has_command failed\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  offset += size;
  size = 4;
  if (lseek(BinFileFID, offset, SEEK_SET) != offset ||
    read(BinFileFID, &pVirtualDump->size_of_data, size) != size) {
    CAM_CAL_DRV_ERR(
      "[%d][0x%04x]read struct size failed\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  offset += size;
  // size = pVirtualDump->size_of_data;
  if (pVirtualDump->size_of_data > datalen)
    pVirtualDump->size_of_data = datalen;
  if (lseek(BinFileFID, offset, SEEK_SET) != offset ||
      read(BinFileFID, pCamCalData, pVirtualDump->size_of_data)
      != pVirtualDump->size_of_data) {
    CAM_CAL_DRV_ERR(
      "[%d][0x%04x]read data struct failed\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  close(BinFileFID);
/*** Read File (dup) ***/
  bin_file = "/data/eeprom_virtual_dump_"
          + std::to_string(devIdx) + "_dup.bin";
  BinFileFID = open(bin_file.c_str(), O_RDONLY);

  if (BinFileFID < 0) {
    CAM_CAL_DRV_ERR(
        "[%d][0x%04x]binary dup file open failed %d\n",
        devIdx, SensorId, BinFileFID);
    return false;
  }
  filelen = lseek(BinFileFID, 0L, SEEK_END);
  CAM_CAL_DRV_LOG_IF(dumpEnable,
    "[%d][0x%04x]binary dup file size = 0x%04x Bytes\n",
    devIdx, SensorId, filelen);
  if (filelen <= 0) {
    CAM_CAL_DRV_ERR("[%d][0x%04x]empty dup file\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  // Start to read
  CAM_CAL_DRV_LOG_IF(dumpEnable,
    "[%d][0x%04x]read dup file\n", devIdx, SensorId);
  memset(pVirtualDump_dup, 0, len);
  offset = 0;
  size = 4;
  if (lseek(BinFileFID, offset, SEEK_SET) != offset ||
    read(BinFileFID, &pVirtualDump_dup->size_of_cmd, size) != size) {
    CAM_CAL_DRV_ERR(
      "[%d][0x%04x]read dup command size failed\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  offset += size;
  size = pVirtualDump_dup->size_of_cmd;
  if (pVirtualDump_dup->size_of_cmd > CAMERA_CAM_CAL_DATA_LIST)
    pVirtualDump_dup->size_of_cmd = CAMERA_CAM_CAL_DATA_LIST;
  if (lseek(BinFileFID, offset, SEEK_SET) != offset ||
      read(BinFileFID, pVirtualDump_dup->has_cmd,
        pVirtualDump_dup->size_of_cmd)!= pVirtualDump_dup->size_of_cmd) {
    CAM_CAL_DRV_ERR(
        "[%d][0x%04x]read dup has_command failed\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  offset += size;
  size = 4;
  if (lseek(BinFileFID, offset, SEEK_SET) != offset ||
    read(BinFileFID, &pVirtualDump_dup->size_of_data, size) != size) {
    CAM_CAL_DRV_ERR(
        "[%d][0x%04x]read dup struct size failed\n", devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  offset += size;
  size = pVirtualDump_dup->size_of_data;
  if (pVirtualDump_dup->size_of_data > datalen)
    pVirtualDump_dup->size_of_data = datalen;
  if (lseek(BinFileFID, offset, SEEK_SET) != offset ||
      read(BinFileFID, pCamCalData_dup, pVirtualDump_dup->size_of_data)
        != pVirtualDump_dup->size_of_data) {
    CAM_CAL_DRV_ERR("[%d][0x%04x]read dup data struct failed\n",
      devIdx, SensorId);
    close(BinFileFID);
    return false;
  }
  close(BinFileFID);
/*** Check Data ***/
  for (i = 0; i < datalen; i++) {
    if (*(pData + i) != *(pData_dup + i)) {
      CAM_CAL_DRV_ERR("[%d][0x%04x]check data CamCalData[%d] failed!!!\n",
        devIdx, SensorId, i);
      return false;
    }
  }
  CAM_CAL_DRV_LOG_IF(dumpEnable, "[%d][0x%04x]check data done!\n",
      devIdx, SensorId);
  return true;
}
#endif

/*******************************************************************************
 *
 ********************************************************************************/

int CamCalDrv::Init(uint32_t u4SensorID, void* a_pCamCalData) {
  u4SensorID = 0;
  a_pCamCalData = NULL;

  return CAM_CAL_ERR_NO_ERR;
}
