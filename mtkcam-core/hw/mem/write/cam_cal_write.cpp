// Copyright (c) 2020 MediaTek Inc.
#define LOG_TAG "EEPROM_Write"

#include <fcntl.h>
#include <mtkcam-interfaces/hw/mem/cam_cal_drv.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <stdio.h>
#include <stdlib.h>

typedef unsigned char u8;
typedef uint16_t u16;
typedef unsigned int u32;

#include <kernel-headers/cam_cal.h>
#include <kernel-headers/cam_cal_define.h>
// eeprom_driver.c
// #include <linux/cdev.h>
// #include <linux/fs.h>
// #include <linux/i2c.h>
// #include <linux/init.h>
// #include <linux/module.h>
// #include <linux/platform_device.h>
// #include <linux/uaccess.h>
// #include <linux/string.h>

// #include <linux/of.h>
// #include <linux/of_address.h>
// #include <linux/of_irq.h>

#include <sys/ioctl.h>
#include <unistd.h>
#include <string>

#define PRINT_MSG(fmt, arg...) printf("[%s]" fmt, __FUNCTION__, ##arg)
#define PRINT_WRN(fmt, arg...) \
  printf("[%s]Warning(%5d):" fmt, __FUNCTION__, __LINE__, ##arg)
#define PRINT_ERR(fmt, arg...) \
  printf("[%s]Err(%5d):" fmt, __FUNCTION__, __LINE__, ##arg)

/*******************************************************************************
 * write_EEPROM
 ********************************************************************************/
int write_EEPROM(unsigned int deviceIndex, unsigned int maxlen) {
  char const* const szCallerName = "R1";
  int ret = 0;
  unsigned int sensorId = 0xFFFF;
  unsigned int deviceId = 1;;  // deviceId = 1,2,4,8,...
  unsigned int sensorNum = 0;
  unsigned int offset = 0x0000;
  unsigned int length = maxlen;
  unsigned int filelen = 0;
  char* data;
  char* data_r;
  int DataFID, CamcamFID;
  std::string eeprom_dev("/dev/camera_eeprom");
  std::string binary_file("/sdcard/cal.bin");
  struct CAM_CAL_SENSOR_INFO sensor_info;

  NSCam::IHalSensor* pHalSensor = NULL;
  NSCam::IHalSensor::ConfigParam configParam;
  NSCam::SensorStaticInfo sensorStaticInfo;
  NSCam::SensorDynamicInfo sensorDynamicInfo;

  NSCam::IHalSensorList* const pHalSensorList = NSCam::IHalSensorList::get();
  pHalSensorList->searchSensors();
  sensorNum = pHalSensorList->queryNumberOfSensors();
  deviceId = pHalSensorList->querySensorDevIdx(deviceIndex);
  pHalSensorList->querySensorStaticInfo(deviceId, &sensorStaticInfo);
  pHalSensor = pHalSensorList->createSensor(szCallerName, deviceIndex);
  sensorId = sensorStaticInfo.sensorDevID;
  if (!pHalSensor) {
    PRINT_MSG("createSensor fail");
    return -1;
  }
  if (!pHalSensorList->isPhysicalDevice(deviceIndex)) {
    PRINT_MSG("No device:%d\n", deviceIndex);
    return -1;
  }
  PRINT_MSG("deviceId = %d, sensor ID = 0x%04x\n", deviceId, sensorId);

  /*Read Binary File*/
  DataFID = open(binary_file.c_str(), O_RDONLY);
  if (DataFID < 0) {
    PRINT_MSG("binary file open failed\n");
    return -1;
  }
  ret = lseek(DataFID, 0L, SEEK_END);
  if (ret < 0) {
    PRINT_MSG("lseek(DataFID, 0L, SEEK_END) err\n");
    if (close(DataFID) != 0) PRINT_MSG("close(DataFID) failed\n");
    return -1;
  } else {
    filelen = (unsigned int)ret;
  }
  if (filelen > maxlen) {
    PRINT_MSG("error: file size 0x%x exceed the limit 0x%x\n", filelen, maxlen);
    if (maxlen >= 0x4000) {
      PRINT_MSG("Please check binary file\n");
    }
    PRINT_MSG("Please check setting of max EEPROM size\n");
    if (close(DataFID) != 0) PRINT_MSG("close(DataFID) failed\n");
    return -1;
  }
  PRINT_MSG("binary file size = 0x%x Bytes\n", filelen);
  length = ((filelen - offset) > 0) ? (filelen - offset) : 0;
  if (length == 0) {
    PRINT_MSG("filelen - offset < 0 may cause err\n");
    if (close(DataFID) != 0) PRINT_MSG("close(DataFID) failed\n");
    return -1;
  }
  if (lseek(DataFID, offset, SEEK_SET) != offset) {
    PRINT_MSG("lseek binary file failed\n");
    if (close(DataFID) != 0) PRINT_MSG("close(DataFID) failed\n");
    return -1;
  }
  data = new char[length];
  PRINT_MSG("binary file read start\n");
  ret = read(DataFID, data, length);
  if (close(DataFID) != 0) PRINT_MSG("close(DataFID) failed\n");
  if (ret < 0) {
    PRINT_MSG("binary file read failed return %d\n", ret);
    delete[] data;
    return -1;
  } else if (ret != length) {
    PRINT_MSG("binary file read failed return %d\n", ret);
    delete[] data;
    return -1;
  }
  PRINT_MSG("binary file read end\n");

  /*Write EEPROM*/
  eeprom_dev += std::to_string(deviceIndex);
  CamcamFID = open(eeprom_dev.c_str(), O_RDWR);
  if (CamcamFID < 0) {
    PRINT_MSG("eeprom fd open failed\n");
    delete[] data;
    return -1;
  }
  PRINT_MSG("sensor power on\n");
  pHalSensor->powerOn(szCallerName, 1, reinterpret_cast<MUINT*>(&deviceIndex));
  sensor_info.sensor_id = sensorId;
  ioctl(CamcamFID, CAM_CALIOC_S_SENSOR_INFO, &sensor_info);
  if (lseek(CamcamFID, offset, SEEK_SET) != offset) {
    PRINT_MSG("lseek EEPROM failed\n");
    if (close(CamcamFID) != 0) PRINT_MSG("close(CamcamFID) failed\n");
    delete[] data;
    return -1;
  }
  PRINT_MSG("write EEPROM start from address: 0x%04x\n", offset);
  ret = write(CamcamFID, data, length);
  if (ret < 0) {
    PRINT_MSG("write EEPROM failed\n");
    if (close(CamcamFID) != 0) PRINT_MSG("close(CamcamFID) failed\n");
    delete[] data;
    return -1;
  } else if (ret != length) {
    PRINT_MSG("write EEPROM failed\n");
    if (close(CamcamFID) != 0) PRINT_MSG("close(CamcamFID) failed\n");
    delete[] data;
    return -1;
  }
  PRINT_MSG("write EEPROM end in address    : 0x%04x\n", length);

  /*Test EEPROM*/
  data_r = new char[length];
  ioctl(CamcamFID, CAM_CALIOC_S_SENSOR_INFO, &sensor_info);
  if (lseek(CamcamFID, offset, SEEK_SET) != offset) {
    PRINT_MSG("test EEPROM lseek failed\n");
    if (close(CamcamFID) != 0) PRINT_MSG("close(CamcamFID) failed\n");
    delete[] data;
    delete[] data_r;
    return -1;
  }
  ret = read(CamcamFID, data_r, length);
  if (ret < 0) {
    PRINT_MSG("test EEPROM read failed\n");
    if (close(CamcamFID) != 0) PRINT_MSG("close(CamcamFID) failed\n");
    delete[] data;
    delete[] data_r;
    return -1;
  } else if (ret != length) {
    PRINT_MSG("test EEPROM read failed\n");
    if (close(CamcamFID) != 0) PRINT_MSG("close(CamcamFID) failed\n");
    delete[] data;
    delete[] data_r;
    return -1;
  }
  for (int i = 0; i < length; i++) {
    if (data[i] != data_r[i]) {
      PRINT_MSG("test EEPROM verified failed [0x%04x] 0x%02x 0x%02x\n", i,
                data[i], data_r[i]);
      // close(CamcamFID);
      // delete[] data;
      // delete[] data_r;
      // return -1;
    }
  }
  PRINT_MSG("Success\n");
  if (close(CamcamFID) != 0) PRINT_MSG("close(CamcamFID) failed\n");
  delete[] data;
  delete[] data_r;
  return ret;
}
/*******************************************************************************
 *                 Main Function
 ********************************************************************************/
int main(int argc, char** argv) {
  int ret = 0;
  unsigned int Idx = 0;
  unsigned int maxlen = 0x2000;
  /*parse input*/
  /*  1: device index  */
  if (argc > 1) {  // argc = 2,3,4,... parse device index
    Idx = atoi(argv[1]);
    // if (Idx != 0) {
    // Idx = 0; //20200720: only support Idx = 0
    // PRINT_MSG("Not Support: device:%d Change to device:0\n", Idx);
    // }
    // else {
    // PRINT_MSG("device:0\n");
    // }
  }
  PRINT_MSG("device:%d\n", Idx);
  /*  2: length  */
  if (argc > 2) {  // argc = 3,4,... parse length
    maxlen = atoi(argv[2]);
    if (maxlen > 0x4000) {
      maxlen = 0x4000;
    }
  }
  PRINT_MSG("max EEPROM size: 0x%04x Bytes\n", maxlen);
  ret = write_EEPROM(Idx, maxlen);
  PRINT_MSG("done\n");

  return ret;
}
