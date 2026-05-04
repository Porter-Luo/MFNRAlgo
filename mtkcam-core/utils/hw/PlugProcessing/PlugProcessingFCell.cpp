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
 * MediaTek Inc. (C) 2017. All rights reserved.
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

#define LOG_TAG "MtkCam/HwUtils/PlugProcessingFCell"
//
#include "PlugProcessing/PlugProcessingFCell.h"

#include <fstream>
#include <memory>

#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/hw/IPlugProcessing.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/ULog.h"


#define PLUG_DEBUG_DUMP_PATH "/data/vendor/camera_dump"
#define BUFFER_DEFAULT_SIZE 3072 + 2
// Debug
#define XTALK_DATA "data/vendor/camera_dump/xtalk_otp.dat"
#define OTPDPC_DATA "data/vendor/camera_dump/dpc_otp.dat"
#define OTPFDDPC_DATA "data/vendor/camera_dump/fd_dpc_otp.dat"
/******************************************************************************
 *
 ******************************************************************************/
static inline int64_t getSystemTime() {
  struct timeval sysTime;
  gettimeofday(&sysTime, NULL);
  return sysTime.tv_sec * 1000000000 + sysTime.tv_usec * 1000;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::PlugProcessingFCell::PlugProcessingFCell(MUINT32 id)
    : mpInitFun(NULL),
      mpSendCommandFuc(NULL),
      mpDeinitFun(NULL),
      mDeviceId(-1),
      muEEPROMSize(0),
      mDebugQuerySensorData(0),
      mOrder(0) {
  FUNC_BGN;
  mDebugQuerySensorData = NSCam::Utils::Properties::property_get_int32(
      "debug.camera.4cell.querydata", 0);
  mOpenID = id;  // must set OpenID
  mspDlFunc =
      std::make_shared<DlFunc>("libcameracustom.plugin.so", mOpenID, mLogLevel);
  //
  if (mspDlFunc != NULL && mspDlFunc->isValid()) {
#define getFuc(_funcName_, _funcType_, _funcPointer_)      \
  do {                                                     \
    MVOID* getFn = NULL;                                   \
    mspDlFunc->getFunction(_funcName_, &getFn);            \
    if (getFn != NULL)                                     \
      _funcPointer_ = reinterpret_cast<_funcType_>(getFn); \
    else                                                   \
      MY_LOGE("can't get func(%s)", _funcName_);           \
  } while (0)

    getFuc("plugfastening_init", pfnInit_T, mpInitFun);
    getFuc("plugfastening_sendCommand", pfnSendCommand_T, mpSendCommandFuc);
    getFuc("plugfastening_uninit", pfnDeinit_T, mpDeinitFun);
  } else {
    MY_LOGW("dlopen fail");
  }
  //
  FUNC_END;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::PlugProcessingFCell::~PlugProcessingFCell() {
  FUNC_BGN;
  //
  // add implementation here
  //
  FUNC_END;
}

/******************************************************************************
 * init function implementation
 ******************************************************************************/
NSCam::MERROR
NSCam::PlugProcessingFCell::initImp(void) {
  if (!mspDlFunc->isValid() || !mpInitFun) {
    MY_LOGE("init fail. check valid: Dpfunc(%d) InitFun(%p) ",
            mspDlFunc->isValid(), mpInitFun);
    return -EINVAL;
  }

  FUNC_BGN;
  MERROR res = 0;
  int64_t startTime = getSystemTime();
  //
  if (mDeviceId < 0)
    MY_LOGE("Need sendCommand IPlugProcessing::SET_PARAM to set OpenId!");
  if (muEEPROMSize == 0) {
    PlugStaticInfo info;
    mpSendCommandFuc(mDeviceId, NSCam::NSCamPlug::GET_PARAM, (MINTPTR)&info,
                     (MINTPTR)&mOrder, 0, 0);
    MY_LOGD("get eeprom size: %zu bayer order : %d", info.eep_buf_size, mOrder);
    muEEPROMSize = info.eep_buf_size;
  }

#define addBuffer2Vector(v, type, size)                                    \
  do {                                                                     \
    bufferInfo info;                                                       \
    info.bufSize = size;                                                   \
    info.bufAddr = reinterpret_cast<char*>(::malloc(size));                \
    if (info.bufAddr == NULL) {                                            \
      MY_LOGE("alloc eeprom buffer fail");                                 \
      return -ENOMEM;                                                      \
    }                                                                      \
    ::memset(reinterpret_cast<char*>(info.bufAddr), 0, size);              \
    v.emplace(type, info);                                                 \
    MY_LOGD_IF(mLogLevel >= 0,                                             \
               "add type(%s) buffer addr(%p) size(%zu) to vector.", #type, \
               info.bufAddr, info.bufSize);                                \
  } while (0)

  addBuffer2Vector(mvWorkingBuffer, FOUR_CELL_CAL_TYPE_GAIN_TBL,
                   BUFFER_DEFAULT_SIZE);
  addBuffer2Vector(mvWorkingBuffer, FOUR_CELL_CAL_TYPE_DPC,
                   BUFFER_DEFAULT_SIZE);
  addBuffer2Vector(mvWorkingBuffer, FOUR_CELL_CAL_TYPE_FD_DPC,
                   BUFFER_DEFAULT_SIZE);

  IHalSensorList* const pIHalSensorList = IHalSensorList::get();
  if (!pIHalSensorList) {
    MY_LOGE("pHalSensorList == NULL");
    return -EPIPE;
  }
  IHalSensor* pIHalSensor = pIHalSensorList->createSensor("LOG_TAG", mDeviceId);
  if (pIHalSensor == NULL) {
    MY_LOGE("pIHalSensor is NULL");
    return -EPIPE;
  }
  MY_LOGD_IF(mLogLevel > 0, "DEBUG openid %d  queryId %d", mDeviceId,
             pIHalSensorList->querySensorDevIdx(mDeviceId));
  MINT sensorMode = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
  SensorCropWinInfo cropInfo;
  pIHalSensor->sendCommand(pIHalSensorList->querySensorDevIdx(mDeviceId),
                           SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
                           (MUINTPTR)&sensorMode, (MUINTPTR)&cropInfo, 0);
  mInitParam.full_w = cropInfo.full_w;
  mInitParam.full_h = cropInfo.full_h;
  mInitParam.img_w = cropInfo.w0_size;
  mInitParam.img_h = cropInfo.h0_size;
  mInitParam.offset_x = cropInfo.x0_offset;
  mInitParam.offset_y = cropInfo.y0_offset;
  MY_LOGD("winInfo full(%dx%d) img(%dx%d) offset(%d,%d)", mInitParam.full_w,
          mInitParam.full_h, mInitParam.img_w, mInitParam.img_h,
          mInitParam.offset_x, mInitParam.offset_y);
  if (mDebugQuerySensorData == 0) {
    unsigned char* pbuffer = nullptr;
    pbuffer = (unsigned char*)::malloc(BUFFER_DEFAULT_SIZE);
    if (pbuffer == nullptr) {
      MY_LOGE("malloc buffer fail");
    } else {
      std::unordered_map<MINT32, bufferInfo>::iterator iter;
      for (iter = mvWorkingBuffer.begin(); iter != mvWorkingBuffer.end();
           iter++) {
        MINT32 bufferType = iter->first;
        {}
        size_t bufferSize = iter->second.bufSize;

        struct FourCellSensorInfo sSensor4CellInfo;
        ::memset((unsigned char*)(pbuffer), 0, BUFFER_DEFAULT_SIZE);
        MY_LOGD("alloc temp buffer bufferType(%d) addr(%p) size(%zu)",
                bufferType, pbuffer, bufferSize);
        pIHalSensor->sendCommand(pIHalSensorList->querySensorDevIdx(mDeviceId),
                                 SENSOR_CMD_GET_4CELL_SENSOR,
                                 (MUINTPTR)&bufferType, (MUINTPTR)&pbuffer,
                                 (MUINTPTR)&bufferSize);
        MY_LOGD("query sensor type(%d) addr(%p) size(%zu).", bufferType,
                pbuffer, bufferSize);
        if (iter->second.bufSize < (bufferSize)) {
          MY_LOGE(
              "buffer size not match: return size(%zu+2) need smaller than "
              "alloc size(%zu) ",
              bufferSize, iter->second.bufSize);
          continue;
        }
        sSensor4CellInfo.iNum = (pbuffer[0] | (pbuffer[1] << 8));
        sSensor4CellInfo.iBuffer = (unsigned char*)iter->second.bufAddr;
        ::memcpy(sSensor4CellInfo.iBuffer, pbuffer + 2, bufferSize - 2);
        MY_LOGD("memcpy dst addr(%p) src addr(%p) size(%zu) num(%d).",
                sSensor4CellInfo.iBuffer, pbuffer + 2, bufferSize,
                sSensor4CellInfo.iNum);
        //
        switch (bufferType) {
          case FOUR_CELL_CAL_TYPE_GAIN_TBL: {
            mInitParam.eep_buf_size = sSensor4CellInfo.iNum;
            mInitParam.eep_buf_addr =
                              reinterpret_cast<void*>(sSensor4CellInfo.iBuffer);
            break;
          }
          case FOUR_CELL_CAL_TYPE_DPC: {
            mInitParam.dpc_num = sSensor4CellInfo.iNum;
            mInitParam.dpc_addr =
                              reinterpret_cast<void*>(sSensor4CellInfo.iBuffer);
            break;
          }
          case FOUR_CELL_CAL_TYPE_FD_DPC: {
            mInitParam.fd_dpc_num = sSensor4CellInfo.iNum;
            mInitParam.fd_dpc_addr =
                              reinterpret_cast<void*>(sSensor4CellInfo.iBuffer);
            break;
          }
          default: {
            MY_LOGE("not defined type.");
            break;
          }
        }
      }
      ::free(pbuffer);
    }
  } else {
    if (mDebugQuerySensorData & 0x01) {
      MY_LOGI("DEBUG : read gain table from sdcard");
      bufferInfo& info = mvWorkingBuffer[FOUR_CELL_CAL_TYPE_GAIN_TBL];
      char* pbuffer = info.bufAddr;
      int file_fd = open(XTALK_DATA, O_RDONLY);
      if (file_fd < 0) {
        MY_LOGD("EEPROM data file open failed %s with rc = %d \n",
                strerror(errno), file_fd);
      } else {
        MY_LOGD("EEPROM data file open succeed, shared fd=%d", file_fd);
        int result = 0;
        result = read(file_fd, pbuffer, info.bufSize);
        if (result <= 0) {
          MY_LOGE("read fail");
        }
        close(file_fd);
        info.bufSize = muEEPROMSize;
        mInitParam.eep_buf_size = muEEPROMSize;
        mInitParam.eep_buf_addr = reinterpret_cast<void*>(pbuffer);
      }

    } else {
      mInitParam.eep_buf_size = 0;
      mInitParam.eep_buf_addr = nullptr;
    }

    if (mDebugQuerySensorData & 0x02) {
      MY_LOGI("DEBUG: read dpc[2] from sdcard");
      FILE* odf = fopen(OTPDPC_DATA, "rb");
      if (odf != NULL) {
        if (fseek(odf, 0, SEEK_END) != 0) {
          MY_LOGE("Fseek failed!");
        }
        bufferInfo& info = mvWorkingBuffer[FOUR_CELL_CAL_TYPE_DPC];
        int32_t file_size = ftell(odf);
        if (file_size < 0) {
          MY_LOGE("File size should > 0");
          if (fclose(odf) != 0) {
            MY_LOGE("Close file failed!");
          }
          pIHalSensor->destroyInstance(LOG_TAG);
          return -EINVAL;
        }
        MY_LOGI("DEBUG: dpc ftell num: %d", file_size);
        if (fseek(odf, 0, SEEK_SET) != 0) {
          MY_LOGE("Fseek failed!");
        }
        char* pbuffer = info.bufAddr;
        size_t result = fread(pbuffer, file_size, 1, odf);
        if (result != 1) {
          MY_LOGE("fread 1 element(%d bytes for element) is failed", file_size);
        }
        if (fclose(odf) != 0) {
          MY_LOGE("Close file failed!");
          pIHalSensor->destroyInstance(LOG_TAG);
          return -EINVAL;
        }
        info.bufSize = file_size;
        mInitParam.dpc_num = file_size;
        mInitParam.dpc_addr = reinterpret_cast<void*>(pbuffer);
      } else {
        MY_LOGE("Open file failed!");
      }
    } else {
      mInitParam.dpc_num = 0;
      mInitParam.dpc_addr = nullptr;
    }

    if (mDebugQuerySensorData & 0x04) {
      MY_LOGI("DEBUG: read fd dpc[4] from sdcard");
      FILE* odf = fopen(OTPFDDPC_DATA, "rb");
      if (odf != NULL) {
        if (fseek(odf, 0, SEEK_END) != 0) {
          MY_LOGE("Fseek failed!");
        }
        bufferInfo& info = mvWorkingBuffer[FOUR_CELL_CAL_TYPE_FD_DPC];
        int32_t file_size = ftell(odf);
        if (file_size < 0) {
          MY_LOGE("File size should > 0");
          if (fclose(odf) != 0) {
            MY_LOGE("Close file failed!");
          }
          pIHalSensor->destroyInstance(LOG_TAG);
          return -EINVAL;
        }
        MY_LOGI("DEBUG: fd dpc ftell num: %d", file_size);
        if (fseek(odf, 0, SEEK_SET) != 0) {
          MY_LOGE("Fseek failed!");
        }
        char* pbuffer = info.bufAddr;
        size_t result = fread(pbuffer, file_size, 1, odf);
        if (result != 1) {
          MY_LOGE("fread 1 element(%d bytes for element) is failed", file_size);
        }
        if (fclose(odf) != 0) {
          MY_LOGE("Close file failed!");
          pIHalSensor->destroyInstance(LOG_TAG);
          return -EINVAL;
        }
        info.bufSize = file_size;
        mInitParam.fd_dpc_num = file_size;
        mInitParam.fd_dpc_addr = reinterpret_cast<void*>(pbuffer);
      } else {
        MY_LOGE("Open file failed!");
      }
    } else {
      mInitParam.fd_dpc_num = 0;
      mInitParam.fd_dpc_addr = nullptr;
    }
  }
  pIHalSensor->destroyInstance(LOG_TAG);
  if (mLogLevel >= 2) {
    if (!NSCam::Utils::makePath(PLUG_DEBUG_DUMP_PATH, 0660))
      MY_LOGW("makePath[%s] fails", PLUG_DEBUG_DUMP_PATH);
    char filename[100] = {0};

    std::unordered_map<MINT32, bufferInfo>::iterator iter;
    for (iter = mvWorkingBuffer.begin(); iter != mvWorkingBuffer.end();
         iter++) {
      MINT32 bufferType = iter->first;
      size_t bufferSize = iter->second.bufSize;
      if (bufferSize == 0)
        continue;
      const char* pbuf = iter->second.bufAddr;
      int snpret = 0;
      if (bufferType == FOUR_CELL_CAL_TYPE_GAIN_TBL) {
        snpret = snprintf(filename, sizeof(filename), PLUG_DEBUG_DUMP_PATH
                                                "/gainTbl_%lu.dat", bufferSize);
      } else if (bufferType == FOUR_CELL_CAL_TYPE_DPC) {
        snpret = snprintf(filename, sizeof(filename), PLUG_DEBUG_DUMP_PATH
                                                    "/dpc_%lu.dat", bufferSize);
      } else if (bufferType == FOUR_CELL_CAL_TYPE_FD_DPC) {
        snpret = snprintf(filename, sizeof(filename), PLUG_DEBUG_DUMP_PATH
                                                 "/fd_dpc_%lu.dat", bufferSize);
      }
      if (snpret < 0) {
        MY_LOGE("snprintf failed.");
      }
      std::ofstream out(filename);
      out.write(pbuf, bufferSize);
    }
  }
  CAM_TRACE_END();
  CAM_TRACE_BEGIN("REMOSAIC - GenData");

  // if(mLogLevel > 0) mInitParam.dump();
  if (!mpInitFun(mDeviceId, mInitParam))
    MY_LOGE("init fail.");
  CAM_TRACE_END();
  int64_t processTime = getSystemTime() - startTime;
  MY_LOGI("PlugRemosaic - init - %" PRId64 " ns", processTime);
  FUNC_END;
  return res;
}

/******************************************************************************
 * uninit function implementation
 ******************************************************************************/
NSCam::MERROR
NSCam::PlugProcessingFCell::uninitImp(void) {
  if (!mspDlFunc->isValid() || !mpDeinitFun)
    return -EINVAL;
  FUNC_BGN;
  MERROR res = 0;
  int64_t startTime = getSystemTime();
  //
  std::unordered_map<MINT32, bufferInfo>::iterator iter;
  for (iter = mvWorkingBuffer.begin(); iter != mvWorkingBuffer.end(); iter++) {
    char* pbuffer = iter->second.bufAddr;
    ::free(pbuffer);
    pbuffer = NULL;
  }
  mvWorkingBuffer.clear();
  // add implementation here

  mpDeinitFun(mDeviceId);
  int64_t processTime = getSystemTime() - startTime;
  MY_LOGI("PlugRemosaic - uninit - %" PRId64 " ns", processTime);
  FUNC_END;
  return res;
}

/******************************************************************************
 * send command function implementation
 ******************************************************************************/
NSCam::MERROR
NSCam::PlugProcessingFCell::sendCommandImp(MINT32 const cmd,
                                         MINTPTR arg1,
                                         MINTPTR arg2,
                                         MINTPTR arg3,
                                         MINTPTR arg4) {
  FUNC_BGN;
  MY_LOGI_IF(mLogLevel > 0,
             "CMD[%d]"
             "(%" PRIxPTR ", %" PRIxPTR ", %" PRIxPTR ", %" PRIxPTR ")",
             cmd, arg1, arg2, arg3, arg4);

  if (cmd == NSCam::NSCamPlug::ACK) {
    MBOOL* pbRet = reinterpret_cast<MBOOL*>(arg1);
    *pbRet = mspDlFunc->isValid();
    return 0;
  }
  //
  if (!mspDlFunc->isValid() || !mpSendCommandFuc)
    return -EINVAL;

  MERROR res = 0;
  //
  switch (cmd) {
    case NSCam::NSCamPlug::GET_PARAM: {
      *(reinterpret_cast<MINT32*>(arg1)) = mOrder;
      break;
    }
    case NSCam::NSCamPlug::SET_PARAM: {
      PARAM_TYPE _type = (PARAM_TYPE)arg1;

      if (_type == PARAM_INIT) {
        PlugInitParam param = *(reinterpret_cast<PlugInitParam*>(arg2));
        mDeviceId = param.openId;
        mInitParam.openId = param.openId;
        mInitParam.img_w = param.img_w;
        mInitParam.img_h = param.img_h;
        MY_LOGD("openId(%d) img(%dx%d)", mDeviceId, mInitParam.img_w,
                mInitParam.img_h);
      } else if (_type == PARAM_PROCESSING) {
        PlugProcessingParam param =
                                *(reinterpret_cast<PlugProcessingParam*>(arg2));
        mProcessingParam = param;
      }
      break;
    }
    case NSCam::NSCamPlug::PROCESS:  // process
    {
      CAM_TRACE_BEGIN("REMOSAIC - processing");
      int64_t startTime = getSystemTime();
      NSCam::PlugProcessingParam _param = *(NSCam::PlugProcessingParam*)arg1;
      // if(mLogLevel > 0) _param.dump();
      if (mpSendCommandFuc(mDeviceId, NSCam::NSCamPlug::PROCESS, arg1, arg2,
                           arg3, arg4) == false)
        res = -EINVAL;
      int64_t processTime = getSystemTime() - startTime;
      MY_LOGI("Plugremosaic - processing -  %" PRId64 "ns", processTime);
      CAM_TRACE_END();
      break;
    }
    default: {
      MY_LOGE("not defined cmd.");
      break;
    }
  }
  FUNC_END;
  return res;
}
