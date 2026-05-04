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

#ifndef HW_IMGSTREAM_INC_UTILS_SENSOR_IMGSENSORUTIL_H_
#define HW_IMGSTREAM_INC_UTILS_SENSOR_IMGSENSORUTIL_H_

#include <stdint.h>

#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"

enum PD_TYPE { PD_TYPE_L, PD_TYPE_R, PD_TYPE_NUM };

struct point {
  unsigned int x;
  unsigned int y;
  PD_TYPE type;

  point() : x(0), y(0), type(PD_TYPE_NUM) {}

  point(unsigned int _x, unsigned int _y, PD_TYPE _type)
      : x(_x), y(_y), type(_type) {}

  point& operator=(point& _in) {
    x = _in.x;
    y = _in.y;
    type = _in.type;
    return (*this);
  }
  bool operator<=(point& _in) {
    return ((y < _in.y) || (y == _in.y && x < _in.x));
  }
};

struct SensorPDInfo {
  MINT32 mSensorMode;
  std::shared_ptr<mcam::IImageBuffer> mPdBuf;
  int mPdBufFD;
  unsigned int mPdBufSize;

  int raw_width;
  int raw_height;
  SET_PD_BLOCK_INFO_T PDBlockInfo;
};

class ImgSensorUtil {
 protected:
  ImgSensorUtil();
  virtual ~ImgSensorUtil();
  //
 public:
  static ImgSensorUtil* createInstance();
  virtual void destroyInstance(void) = 0;
  virtual bool init() = 0;
  virtual bool uninit() = 0;
  virtual std::shared_ptr<mcam::IImageBuffer> getPDBuf(int SensorDevIdx,
                                                       int SensorMode) = 0;

 private:
  //
 public:
  volatile int mInitCount;
};

class ImgSensorUtilImp : public ImgSensorUtil {
 public:
  ImgSensorUtilImp();
  virtual ~ImgSensorUtilImp();
  //
 public:
  static ImgSensorUtil* getInstance();
  virtual void destroyInstance(void);
  virtual bool init();
  virtual bool uninit();
  virtual std::shared_ptr<mcam::IImageBuffer> getPDBuf(int SensorDevIdx,
                                                       int SensorMode);

 private:
  std::shared_ptr<mcam::IImageBuffer> AllocateBuf(unsigned int bufsize);

  void pd_mergeSort(point* src,
                    unsigned char begin,
                    unsigned char end,
                    point* dst);

  bool transform_pd_pixels_coordinate(int raw_width,
                                      int raw_height,
                                      SET_PD_BLOCK_INFO_T pd_block_info,
                                      int sensor_mode,
                                      point* pd_pixels_coordinate);

  bool generatePDTable(int raw_width,
                       int raw_height,
                       int16_t numblkX,
                       int16_t numblkY,
                       int16_t pitchX,
                       int16_t pitchY,
                       int16_t numPixs,
                       point* sortedPixs,
                       int pd_table_size,
                       char* pdi_table,
                       int* pdo_x_size,
                       int* pdo_y_size);

  bool query_pd_info(int raw_width,
                     int raw_height,
                     int frontal_bin,
                     SET_PD_BLOCK_INFO_T pd_info,
                     int sensor_mode,
                     int pd_table_size,
                     char* pd_table,
                     int* pdo_x_size,
                     int* pdo_y_size);

  std::unordered_map<int, std::list<SensorPDInfo>> mSensorDevPDBufMap;

  mutable std::mutex        mInitLock;
  mutable std::mutex        mSensorDevPDBufMapLock;
};

////////////////////////////////////////////////////////////////////////////////

#endif  // HW_IMGSTREAM_INC_UTILS_SENSOR_IMGSENSORUTIL_H_
