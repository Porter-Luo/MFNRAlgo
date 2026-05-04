/********************************************************************************************
 *     LEGAL DISCLAIMER
 *     Copyright [2020] <MediaTek>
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

#ifndef AAA_INCLUDE_NVBUF_UTIL_H_
#define AAA_INCLUDE_NVBUF_UTIL_H_

#include <mtkcam-core/nvram/INvBufUtil.h>
#include <mutex>
#include <string>

#ifdef WIN32
#define DEF_CriticalSection_Win(cs) CRITICAL_SECTION cs;
#define DEF_CriticalSection_Linux(cs)
#define DEF_AutoLock(cs) AutoLock lock(cs)
#define DEF_InitCs(cs) InitializeCriticalSection(&cs)
#else

// #include <utils/threads.h>
#define DEF_CriticalSection_Win(cs)
#define DEF_CriticalSection_Linux(cs) mutable std::mutex cs;
#define DEF_AutoLock(cs) std::lock_guard<std::mutex> lock(cs)
#define DEF_InitCs(cs)
#endif

template <typename T>
struct NVRAM_INST_T {
  std::mutex lock;
  T* instance;
  NVRAM_INST_T() : instance(nullptr) {}
};

typedef enum {
  NVRAM_BUFFER_GET,
  NVRAM_BUFFER_RELEASE,
} NVRAM_BUFFER_OPERATION;

class NvBufUtil : public INvBufUtil {
 public:
  static NvBufUtil& getInstance();
  static void initSensorInfo(uint32_t sensorIdx, NVRAM_SENSOR_IDX_INFO& input);

  virtual const char* getSensorNameWithSensorIdx(uint32_t sensorIdx);
  virtual MUINT32 getModuleIdWithSensorIdx(uint32_t sensorIdx);
  virtual MINT32 getSensorIdxWithDev(MINT32 sensorDev);
  virtual MINT32 getSensorDevWithIdx(MINT32 sensorIdx);
  virtual MINT32 getSensorIDWithDev(MINT32 sensorDev);
  virtual int getBuf(CAMERA_DATA_TYPE_ENUM nvRamId, int sensorDev, void*& p);
  virtual int getBufAndRead(CAMERA_DATA_TYPE_ENUM nvRamId,
                            int sensorDev,
                            void*& p,
                            int bForceRead = 0);
  virtual int getBufAndReadNoDefault(CAMERA_DATA_TYPE_ENUM nvRamId,
                                     int sensorDev,
                                     void*& p,
                                     int bForceRead = 0);
  virtual int releaseBuf(CAMERA_DATA_TYPE_ENUM nvRamId, int sensorDev);

  virtual int storeSensorModuleID(int sensorDev, MUINT32 moduleId);

  int getSensorIdAndModuleId(MINT32 sensorType,
                             MINT32 sensoridx,
                             MINT32& sensorId,
                             MUINT32& moduleId);

  virtual int write(CAMERA_DATA_TYPE_ENUM nvRamId, int sensorDev);

  // note: please provide memory to call the function.
  // For sync the buf data with NvRam data, the internal buf can't be used in
  // the function.
  virtual int readDefault(CAMERA_DATA_TYPE_ENUM nvRamId,
                          int sensorDev,
                          void* p);
  virtual int readDefault(CAMERA_DATA_TYPE_ENUM nvRamId, int sensorDev);

 private:
  DEF_CriticalSection_Linux(m_cs);
  NvBufUtil();
};

int nvbufUtil_getSensorId(int sensorDev, int& sensorId);

#endif  // AAA_INCLUDE_NVBUF_UTIL_H_
