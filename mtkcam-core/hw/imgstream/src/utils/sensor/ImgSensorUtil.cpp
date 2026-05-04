/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "ImgSensorUtil"

#include <list>
#include <memory>
#include <unordered_set>
#include <vector>

#include "ImgS-MyLogs.h"
#include "ImgSensorUtil.h"

DECLARE_LOG_VARIABLES(ImgSensorUtil);

#define LOG_DBG(...) MY_LOGI1(__VA_ARGS__)
#define LOG_INF(...) IMGS_LOGK(__VA_ARGS__)
#define LOG_ERR(...) IMGS_LOGE(__VA_ARGS__)

#define FUNCTION_LOG_START LOG_INF("+");
#define FUNCTION_LOG_END LOG_INF("-");

//-----------------------------------------------------------------------------
ImgSensorUtil* ImgSensorUtil::createInstance() {
  return ImgSensorUtilImp::getInstance();
}

static ImgSensorUtilImp ImgSensorUtilInst;

ImgSensorUtil* ImgSensorUtilImp::getInstance() {
  return &ImgSensorUtilInst;
}

ImgSensorUtil::ImgSensorUtil() : mInitCount(0) {}

ImgSensorUtil::~ImgSensorUtil() {}

ImgSensorUtilImp::ImgSensorUtilImp() {}

ImgSensorUtilImp::~ImgSensorUtilImp() {}

void ImgSensorUtilImp::destroyInstance(void) {}

bool ImgSensorUtilImp::init() {
  FUNCTION_LOG_START;
  unsigned int i, j;
  char const* const szCallerName = "Imgsys";
  NSCam::IHalSensor* pHalSensor = NULL;
  NSCam::SensorStaticInfo sensorStaticInfo;
  NSCam::SensorDynamicInfo sensorDynamicInfo;
  NSCam::IHalSensorList* const pHalSensorList = NSCam::IHalSensorList::get();
  SET_PD_BLOCK_INFO_T PDBlockInfo;
  int pd_capability;
  MUINT32 PDITableMaxSize = 0;
  // int pdo_x_size = 0, pdo_y_size = 0;
  char* pd_table;
  // std::shared_ptr<mcam::IImageBuffer> pImgBuf;
  // SensorPDInfo SensorPdInfo;

  std::lock_guard<std::mutex> _InitLock(mInitLock);
  if (this->mInitCount > 0) {
    mInitCount++;
    LOG_INF("ImgSensorUtil mInitCount(%d)", this->mInitCount);
    return true;
  }

  {
    std::lock_guard<std::mutex> _l(mSensorDevPDBufMapLock);
    pHalSensorList->searchSensors();
    unsigned int const sensorNum = pHalSensorList->queryNumberOfSensors();

    for (i = 0; i < sensorNum; i++) {
      std::list<SensorPDInfo> sensorPdInfo;
      SensorPDInfo PdInfoTmp;
      int32_t PdType;
      auto deviceId = pHalSensorList->sensorIdx2PhyDeviceId(i);
      int SensorDevIdx = pHalSensorList->querySensorDevIdx(deviceId);
      pHalSensorList->querySensorStaticInfo(SensorDevIdx, &sensorStaticInfo);

      pHalSensor = pHalSensorList->createSensor(szCallerName, deviceId);

      PdType = sensorStaticInfo.PDAF_Support;
      if (PdType == PDAF_SUPPORT_CAMSV) {
        PdType = NSCam::Utils::Properties::property_get_int32(
                     "vendor.debug.pdaf.pdtype", PdType);
      }
      if (PdType == PDAF_SUPPORT_RAW) {
        for (j = 0; j < sensorStaticInfo.SensorModeNum; j++) {
          pHalSensor->sendCommand(
              SensorDevIdx, NSCam::SENSOR_CMD_GET_SENSOR_PDAF_CAPACITY,
              (MINTPTR) & (j), (MINTPTR) & (pd_capability), 0);
          if (pd_capability) {
            pHalSensor->sendCommand(
                SensorDevIdx, NSCam::SENSOR_CMD_GET_SENSOR_PDAF_INFO,
                (MINTPTR) & (j), (MINTPTR) & (PdInfoTmp.PDBlockInfo), 0);
            // PDI Table Max size = ((8 + ((i4PitchX / i4SubBlkW) * 2 * 2) ) *
            // ((i4PitchY / i4SubBlkH) * 3)) * i4BlockNumY
            PDITableMaxSize = ((8 + ((PdInfoTmp.PDBlockInfo.i4PitchX /
                                      PdInfoTmp.PDBlockInfo.i4SubBlkW) *
                                    2 * 2)) *
                              ((PdInfoTmp.PDBlockInfo.i4PitchY /
                                PdInfoTmp.PDBlockInfo.i4SubBlkH) *
                                3)) *
                              PdInfoTmp.PDBlockInfo.i4BlockNumY;
            LOG_INF(
                "sensorNum:%d, SensorDevIdx:%d SensorModeNum:%d, "
                "pd_capability:%d, PDITableMaxSize:%d",
                sensorNum, SensorDevIdx, j, pd_capability, PDITableMaxSize);
            if (PDITableMaxSize > 0) {
              PdInfoTmp.mSensorMode = j;
              PdInfoTmp.mPdBuf = NULL;
              PdInfoTmp.mPdBufFD = 0;
              PdInfoTmp.mPdBufSize = PDITableMaxSize;
              PdInfoTmp.raw_width =
                  sensorStaticInfo.mode_stats[j].cropInfo.w2_tg_size;
              PdInfoTmp.raw_height =
                  sensorStaticInfo.mode_stats[j].cropInfo.h2_tg_size;

              sensorPdInfo.push_back(PdInfoTmp);

            } else {
              LOG_ERR(
                  "PDITableMaxSize is small than 0!!, SensorDevIdx:%d, "
                  "SensorMode:%d, PDITableMaxSize:%d",
                  SensorDevIdx, j, PDITableMaxSize);
            }
          }
        }
      }

      //
      if (sensorPdInfo.size() > 0) {
        mSensorDevPDBufMap[SensorDevIdx] = sensorPdInfo;
      }
    }
  }
  mInitCount++;
  LOG_INF("ImgSensorUtil init done!!mInitCount(%d)", this->mInitCount);

  FUNCTION_LOG_END;
  return true;
}

bool ImgSensorUtilImp::uninit() {
  //
  FUNCTION_LOG_START;
  std::lock_guard<std::mutex> _InitLock(mInitLock);
  if (mInitCount > 0) {
    mInitCount--;
    if (mInitCount != 0) {
      goto ImgSensorUtilImp_UNINITEXIT;
    }
    {
      std::lock_guard<std::mutex> _l(mSensorDevPDBufMapLock);
      for (auto in : mSensorDevPDBufMap) {
        for (auto& sensorpdinfo : in.second) {
          if (sensorpdinfo.mPdBuf != NULL) {
            sensorpdinfo.mPdBuf->unlockBuf("ImgStream");
          }
        }
        in.second.clear();
      }
    }
  } else {
    LOG_ERR("ImgSensorUtil init and uninit is not paired!!");
    goto ImgSensorUtilImp_UNINITEXIT;
  }

ImgSensorUtilImp_UNINITEXIT:

  FUNCTION_LOG_END;
  return true;
}

std::shared_ptr<mcam::IImageBuffer> ImgSensorUtilImp::getPDBuf(int SensorDevIdx,
                                                               int SensorMode) {
  std::shared_ptr<mcam::IImageBuffer> pImgBuf = NULL;
  int pdo_x_size = 0, pdo_y_size = 0;
  std::lock_guard<std::mutex> _l(mSensorDevPDBufMapLock);
  auto pSensorDev = mSensorDevPDBufMap.find(SensorDevIdx);
  if (pSensorDev != mSensorDevPDBufMap.end()) {
    for (auto& sensorpdinfo : pSensorDev->second) {
      // sensorpdinfo.mPdBuf->unlockBuf("ImgStream");
      if (sensorpdinfo.mSensorMode == SensorMode) {
        if (sensorpdinfo.mPdBuf == NULL) {
          if (sensorpdinfo.mPdBufSize > 0) {
            pImgBuf = AllocateBuf(sensorpdinfo.mPdBufSize);
            sensorpdinfo.mPdBuf = pImgBuf;
            sensorpdinfo.mPdBufFD = pImgBuf->getFD(0);

            if (query_pd_info(sensorpdinfo.raw_width, sensorpdinfo.raw_height,
                              0, sensorpdinfo.PDBlockInfo,
                              sensorpdinfo.mSensorMode, sensorpdinfo.mPdBufSize,
                              reinterpret_cast<char*>(pImgBuf->getBufVA(0)),
                              &pdo_x_size, &pdo_y_size)) {
              LOG_INF(
                  "query_pd_info successly!!, SensorDevIdx:%d, SensorMode:%d, "
                  "PDITableMaxSize:%d raw_width:%d raw_height:%d",
                  SensorDevIdx, sensorpdinfo.mSensorMode,
                  sensorpdinfo.mPdBufSize, sensorpdinfo.raw_width,
                  sensorpdinfo.raw_height);
              break;

            } else {
              LOG_ERR(
                  "query_pd_info fail!!, SensorDevIdx:%d, SensorMode:%d\n"
                  "PDITableMaxSize:%d raw_width:%d raw_height:%d i4OffsetX:%d "
                  "i4OffsetY:%d i4PitchX:%d i4PitchY:%d\n"
                  "i4PairNum:%d i4SubBlkW:%d i4SubBlkH:%d iMirrorFlip:%d "
                  "i4BlockNumX:%d i4BlockNumY:%d i4LeFirst:%d",
                  SensorDevIdx, sensorpdinfo.mSensorMode,
                  sensorpdinfo.mPdBufSize, sensorpdinfo.raw_width,
                  sensorpdinfo.raw_height, sensorpdinfo.PDBlockInfo.i4OffsetX,
                  sensorpdinfo.PDBlockInfo.i4OffsetY,
                  sensorpdinfo.PDBlockInfo.i4PitchX,
                  sensorpdinfo.PDBlockInfo.i4PitchY,
                  sensorpdinfo.PDBlockInfo.i4PairNum,
                  sensorpdinfo.PDBlockInfo.i4SubBlkW,
                  sensorpdinfo.PDBlockInfo.i4SubBlkH,
                  sensorpdinfo.PDBlockInfo.iMirrorFlip,
                  sensorpdinfo.PDBlockInfo.i4BlockNumX,
                  sensorpdinfo.PDBlockInfo.i4BlockNumY,
                  sensorpdinfo.PDBlockInfo.i4LeFirst);

              int x;
              for (x = 0; x < 16; x = x + 4) {
                LOG_INF(
                    "i4PosL[%d][0]:%d, i4PosL[%d][0]:%d, i4PosL[%d][0]:%d, "
                    "i4PosL[%d][0]:%d\n"
                    "i4PosL[%d][1]:%d, i4PosL[%d][1]:%d, i4PosL[%d][1]:%d, "
                    "i4PosL[%d][1]:%d\n"
                    "i4PosR[%d][0]:%d, i4PosR[%d][0]:%d, i4PosR[%d][0]:%d, "
                    "i4PosR[%d][0]:%d\n"
                    "i4PosR[%d][1]:%d, i4PosR[%d][1]:%d, i4PosR[%d][1]:%d, "
                    "i4PosR[%d][1]:%d",
                    x, sensorpdinfo.PDBlockInfo.i4PosL[x][0], x + 1,
                    sensorpdinfo.PDBlockInfo.i4PosL[x + 1][0], x + 2,
                    sensorpdinfo.PDBlockInfo.i4PosL[x + 2][0], x + 3,
                    sensorpdinfo.PDBlockInfo.i4PosL[x + 3][0], x,
                    sensorpdinfo.PDBlockInfo.i4PosL[x][1], x + 1,
                    sensorpdinfo.PDBlockInfo.i4PosL[x + 1][1], x + 2,
                    sensorpdinfo.PDBlockInfo.i4PosL[x + 2][1], x + 3,
                    sensorpdinfo.PDBlockInfo.i4PosL[x + 3][1], x,
                    sensorpdinfo.PDBlockInfo.i4PosR[x][0], x + 1,
                    sensorpdinfo.PDBlockInfo.i4PosR[x + 1][0], x + 2,
                    sensorpdinfo.PDBlockInfo.i4PosR[x + 2][0], x + 3,
                    sensorpdinfo.PDBlockInfo.i4PosR[x + 3][0], x,
                    sensorpdinfo.PDBlockInfo.i4PosR[x][1], x + 1,
                    sensorpdinfo.PDBlockInfo.i4PosR[x + 1][1], x + 2,
                    sensorpdinfo.PDBlockInfo.i4PosR[x + 2][1], x + 3,
                    sensorpdinfo.PDBlockInfo.i4PosR[x + 3][1]);
              }
              for (x = 0; x < SENSOR_SCENARIO_ID_MAX; x = x + 5) {
                if ((x+1 > SENSOR_SCENARIO_ID_MAX) ||
                    (x+2 > SENSOR_SCENARIO_ID_MAX) ||
                    (x+3 > SENSOR_SCENARIO_ID_MAX) ||
                    (x+4 > SENSOR_SCENARIO_ID_MAX)) {
                  break;
                }
                LOG_INF(
                    "i4Crop[%d][0]:%d, i4Crop[%d][0]:%d, i4Crop[%d][0]:%d, "
                    "i4Crop[%d][0]:%d, i4Crop[%d][0]:%d\n"
                    "i4Crop[%d][1]:%d, i4Crop[%d][1]:%d, i4Crop[%d][1]:%d, "
                    "i4Crop[%d][1]:%d, i4Crop[%d][1]:%d",
                    x, sensorpdinfo.PDBlockInfo.i4Crop[x][0], x + 1,
                    sensorpdinfo.PDBlockInfo.i4Crop[x + 1][0], x + 2,
                    sensorpdinfo.PDBlockInfo.i4Crop[x + 2][0], x + 3,
                    sensorpdinfo.PDBlockInfo.i4Crop[x + 3][0], x + 4,
                    sensorpdinfo.PDBlockInfo.i4Crop[x + 4][0], x,
                    sensorpdinfo.PDBlockInfo.i4Crop[x][1], x + 1,
                    sensorpdinfo.PDBlockInfo.i4Crop[x + 1][1], x + 2,
                    sensorpdinfo.PDBlockInfo.i4Crop[x + 2][1], x + 3,
                    sensorpdinfo.PDBlockInfo.i4Crop[x + 3][1], x + 4,
                    sensorpdinfo.PDBlockInfo.i4Crop[x + 4][1]);
              }
            }

          } else {
            LOG_ERR(
                "PDITableMaxSize is small than 0!!, SensorDevIdx:%d, "
                "SensorMode:%d, PDITableMaxSize:%d",
                SensorDevIdx, sensorpdinfo.mSensorMode,
                sensorpdinfo.mPdBufSize);
          }

        } else {
          pImgBuf = sensorpdinfo.mPdBuf;
        }
      }
    }
  }
  return pImgBuf;
}

std::shared_ptr<mcam::IImageBuffer> ImgSensorUtilImp::AllocateBuf(
    unsigned int bufsize) {
  mcam::IImageBufferAllocator::ImgParam param(NSCam::eImgFmt_BLOB,
                                              NSCam::MSize(bufsize, 1),
    (mcam::eBUFFER_USAGE_SW_MASK | mcam::eBUFFER_USAGE_HW_CAMERA_READ));

  param.nocache = true;
  std::shared_ptr<mcam::IImageBufferHeap> blobHeap =
      mcam::IImageBufferHeapFactory::create("ImgStream", "descbuf", param,
                                            true);
  std::shared_ptr<mcam::IImageBuffer> pImgBuf;

  if (blobHeap != NULL) {
    pImgBuf = blobHeap->createImageBuffer();
    if (pImgBuf != NULL) {
      pImgBuf->lockBuf("ImgStream",
      (mcam::eBUFFER_USAGE_SW_MASK | mcam::eBUFFER_USAGE_SW_MASK));
    } else {
      LOG_ERR("[ERROR]imgBuf allocation fail!!");
      return nullptr;
    }

  } else {
    LOG_ERR("blobHeap is NULL!!");
    return nullptr;
  }
  memset(reinterpret_cast<void*>(pImgBuf->getBufVA(0)), 0x0,
         pImgBuf->getBufSizeInBytes(0));
  LOG_INF("[Video Node Buf Info]fd(0x%x),size(0x%lx),Va(0x%lx)",
          pImgBuf->getFD(0), pImgBuf->getBufSizeInBytes(0),
          pImgBuf->getBufVA(0));

  return pImgBuf;
}

void ImgSensorUtilImp::pd_mergeSort(point* src,
                                    unsigned char begin,
                                    unsigned char end,
                                    point* dst) {
  if (end - begin < 2)
    return;

  unsigned char middle = (begin + end) / 2;

  // recursively sort
  pd_mergeSort(dst, begin, middle, src);
  pd_mergeSort(dst, middle, end, src);

  // merge the resulting
  unsigned char i = begin, j = middle;
  for (unsigned char k = begin; k < end; k++) {
    if (i < middle && (j >= end || src[i] <= src[j])) {
      dst[k] = src[i];
      i = i + 1;
    } else {
      dst[k] = src[j];
      j = j + 1;
    }
  }
}

bool ImgSensorUtilImp::transform_pd_pixels_coordinate(
    int raw_width,
    int raw_height,
    SET_PD_BLOCK_INFO_T pd_block_info,
    int sensor_mode,
    point* pd_pixels_coordinate) {
  int pitch_x = pd_block_info.i4PitchX;
  int pitch_y = pd_block_info.i4PitchY;
  int nblk_x = pd_block_info.i4BlockNumX;
  int nblk_y = pd_block_info.i4BlockNumY;
  int pairNum = pd_block_info.i4PairNum;
  int full_lOffx =
      pd_block_info.i4OffsetX; /* the offset on the left side in full raw */
  int full_lOffy =
      pd_block_info.i4OffsetY; /* the offset on the top side in full raw */

  LOG_DBG(
      "SensorMode(%d), pd block info(Offset:%d,%d Pitch:%d,%d PairNum:%d "
      "SubBlk:%d,%d), block number for current sensor mode(%d,%d), "
      "LeFirst(%d)\n",
      sensor_mode, full_lOffx, full_lOffy, pitch_x, pitch_y, pairNum,
      pd_block_info.i4SubBlkW, pd_block_info.i4SubBlkH, nblk_x, nblk_y,
      pd_block_info.i4LeFirst);

  /*******************************************************************************
   * basic check pd block information.
   *******************************************************************************/
  if ((nblk_x == 0) || (nblk_y == 0) || (pitch_x == 0) || (pitch_y == 0) ||
      (raw_width < (nblk_x * pitch_x)) || (raw_height < (nblk_y * pitch_y))) {
    LOG_ERR("block number is not correct (%d) < (%d * %d) or (%d)<(%d * %d)\n",
            raw_width, nblk_x, pitch_x, raw_height, nblk_y, pitch_y);

    return false;
  }

  /*******************************************************************************
   * Reference crop region and mirrorflip inction to modify PD block
   *information.
   *******************************************************************************/
  // Current image related full size coordinate
  unsigned int crop_idx = sensor_mode;
  if (crop_idx >= SENSOR_SCENARIO_ID_MAX) {
    LOG_ERR("sensor mode is not correct (%d)\n", sensor_mode);
    crop_idx = 0;
  }
  int crop_x = pd_block_info.i4Crop[crop_idx][0];
  int crop_y = pd_block_info.i4Crop[crop_idx][1];

  int raw_lOffx = full_lOffx - crop_x;
  if (crop_x > full_lOffx) {
      double crop_shift_block_x =
          (static_cast<double>(crop_x - full_lOffx) /
           static_cast<double>(pitch_x));
      int shift_block_num = ceil(crop_shift_block_x);
      raw_lOffx = shift_block_num * pitch_x + full_lOffx - crop_x;
      LOG_DBG("crop_x(%d), full_lOffx(%d), shift_block_num(%d), raw_lOffx(%d)",
                  crop_x, full_lOffx, shift_block_num, raw_lOffx);
  }
  int raw_lOffy = full_lOffy - crop_y;
  if (crop_y > full_lOffy) {
      double crop_shift_block_y =
          (static_cast<double>(crop_y - full_lOffy) /
           static_cast<double>(pitch_y));
      int shift_block_num = ceil(crop_shift_block_y);
      raw_lOffy = shift_block_num * pitch_y + full_lOffy - crop_y;
      LOG_DBG("crop_y(%d), full_lOffy(%d), shift_block_num(%d), raw_lOffy(%d)",
                   crop_y, full_lOffy, shift_block_num, raw_lOffy);
  }

  /*******************************************************************************
   * calculate pd pixels' position by orientation and crop information for
   *general separate function
   *******************************************************************************/
  int cur_lOffx = raw_lOffx;
  int cur_lOffy = raw_lOffy;
  int cur_rOffx = raw_width - cur_lOffx - pitch_x * nblk_x;
  int cur_rOffy = raw_height - cur_lOffy - pitch_y * nblk_y;

  LOG_DBG(
      "mirror_flip(%x). block offset for current sensor mode : left side(%d, "
      "%d) right sied(%d, %d) crop(%d, %d)\n",
      pd_block_info.iMirrorFlip, cur_lOffx, cur_lOffy, cur_rOffx, cur_rOffy,
      crop_x, crop_y);

  for (int Pidx = 0, k = 0; Pidx < pairNum; Pidx++, k += 2) {
    int PosL_X = pd_block_info.i4PosL[Pidx][0] - pd_block_info.i4OffsetX;
    int PosL_Y = pd_block_info.i4PosL[Pidx][1] - pd_block_info.i4OffsetY;
    int PosR_X = pd_block_info.i4PosR[Pidx][0] - pd_block_info.i4OffsetX;
    int PosR_Y = pd_block_info.i4PosR[Pidx][1] - pd_block_info.i4OffsetY;

    /* mirror*/
    if (pd_block_info.iMirrorFlip & 0x1) {
      PosL_X = pitch_x - PosL_X - 1 + cur_rOffx;
      PosR_X = pitch_x - PosR_X - 1 + cur_rOffx;
    } else {
      PosL_X += cur_lOffx;
      PosR_X += cur_lOffx;
    }

    /* flip*/
    if (pd_block_info.iMirrorFlip & 0x2) {
      PosL_Y = pitch_y - PosL_Y - 1 + cur_rOffy;
      PosR_Y = pitch_y - PosR_Y - 1 + cur_rOffy;
    } else {
      PosL_Y += cur_lOffy;
      PosR_Y += cur_lOffy;
    }

    /* Final*/
    point LCoordinate(PosL_X, PosL_Y, PD_TYPE_L);
    point RCoordinate(PosR_X, PosR_Y, PD_TYPE_R);

    /* Output*/
    pd_pixels_coordinate[k] = LCoordinate;
    pd_pixels_coordinate[k + 1] = RCoordinate;

    LOG_DBG("PDPos [L][%3d %3d]->[%3d %3d], [R][%3d %3d]->[%3d %3d]\n",
            pd_block_info.i4PosL[Pidx][0], pd_block_info.i4PosL[Pidx][1],
            pd_pixels_coordinate[k].x, pd_pixels_coordinate[k].y,
            pd_block_info.i4PosR[Pidx][0], pd_block_info.i4PosR[Pidx][1],
            pd_pixels_coordinate[k + 1].x, pd_pixels_coordinate[k + 1].y);
  }
  return true;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool ImgSensorUtilImp::generatePDTable(int raw_width,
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
                                       int* pdo_y_size) {
  bool ret = false;

  /*********************
   * calculate table size
   *********************/
  unsigned int tbl_xsz = 0;
  for (unsigned int curIdx = 0, nxtIdx = 0; curIdx < numPixs;) {
    // Define the index range of sorted pixels' array, and y coordinate is the
    // same in this range
    for (nxtIdx = curIdx; nxtIdx < numPixs; nxtIdx++) {
      if (sortedPixs[nxtIdx].y == sortedPixs[curIdx].y)
        continue;
      else
        break;
    }

    LOG_DBG("[%s] curIdx(%3d) nxtIdx(%3d) y_coord(%4d)\n", __FUNCTION__, curIdx,
            nxtIdx, sortedPixs[curIdx].y);

    // for each row
    tbl_xsz += 8;

    // for each PD in the row
    for (unsigned int i = curIdx; i < nxtIdx; i++)
      tbl_xsz += 2;

    // next pitch
    curIdx = nxtIdx;
  }
  tbl_xsz *= numblkY;

  if (pd_table_size < tbl_xsz) {
    LOG_ERR("[%s] the size of pd table is too samll.\n", __FUNCTION__);
    return ret;
  }

  LOG_DBG("[%s] tbl_xsz(0x%x) numblk(%d,%d) pitch_sz(%d,%d)\n", __FUNCTION__,
          tbl_xsz, numblkX, numblkY, pitchX, pitchY);

  uint16_t min_pd_area_x = 0xFFFF;
  uint16_t min_pd_area_y = 0xFFFF;
  uint16_t max_pd_area_x = 0x0;
  uint16_t max_pd_area_y = 0x0;

  /*********************
   * generate table information
   *********************/
  unsigned int pdo_ysz = 0;
  unsigned int max_x_num_per_pitch = 0;
  unsigned int table_index = 0;
  uint16_t* ptrTbl = reinterpret_cast<uint16_t*>(pdi_table);

  bool err = false;
  for (unsigned int it = 0; it < numblkY;
       it++) {  // numbers of repeating PD_BLOCK in vertical direction
    for (unsigned int curIdx = 0, nxtIdx = 0; curIdx < numPixs;) {
      // Define the index range of sorted pixels' array, and y coordinate is the
      // same in this range
      for (nxtIdx = curIdx; nxtIdx < numPixs; nxtIdx++) {
        if (sortedPixs[nxtIdx].y == sortedPixs[curIdx].y)
          continue;
        else
          break;
      }

      // C:  PD table(8: BPC table) XXX:  y coordinate = current_y  XX CX
      uint16_t current_y = sortedPixs[curIdx].y + it * pitchY;
      ptrTbl[table_index++] = 0xC000 | (0x3FFF & current_y);
      pdo_ysz++;

      // 0:  PD table(8: BPC table) XXX:  x coordinate = current_x  XX 0X
      int16_t current_x = sortedPixs[curIdx].x;
      ptrTbl[table_index++] = 0x0000 | (0x3FFF & current_x);

      // 1069 defines the total pixel length between first PD and the last PD.
      // In this case, 1069(HEX) = 4201 pixel width
      uint16_t x_total_distance =
          (numblkX - 1) * pitchX +
          (sortedPixs[nxtIdx - 1].x - sortedPixs[curIdx].x) + 1;
      ptrTbl[table_index++] = 0x0000 | (0x3FFF & x_total_distance);

      // 0001 number of PD types in current line = PNUM(0001) + 1 = 2 PD types
      // (L and R, list in the following lines)
      // from current_idx to index-1 ((index-1)-current_idx+1)  +1 means for the
      // next pitch's first pd; -1: represent 1 for 2 kind of PDs
      uint16_t x_num_per_pitch = nxtIdx - curIdx;
      ptrTbl[table_index++] = 0x0000 | (0x3FFF & (x_num_per_pitch - 1));

      // for each PD
      for (unsigned int i = curIdx; i < nxtIdx; i++) {
        // 4008  P1: distance between the first PD and the next PD pixel   (R:4
        // L:0)
        int dis = (i == nxtIdx - 1)
                      ? (pitchX + sortedPixs[curIdx].x) - sortedPixs[i].x
                      : (sortedPixs[i + 1].x - sortedPixs[i].x);

        ptrTbl[table_index++] = sortedPixs[i].type == PD_TYPE_R
                                    ? 0x4000 | (0x3FFF & dis)
                                    : 0x0000 | (0x3FFF & dis);

        if (dis < 0 || dis > x_total_distance) {
          unsigned int _cur_x = sortedPixs[i].x;
          unsigned int _cur_y = sortedPixs[i].y;
          unsigned int _nxt_x = (i == nxtIdx - 1)
                                    ? pitchX + sortedPixs[curIdx].x
                                    : sortedPixs[i + 1].x;
          unsigned int _nxt_y = (i == nxtIdx - 1)
                                    ? pitchY + sortedPixs[curIdx].y
                                    : sortedPixs[i + 1].y;

          LOG_ERR(
              "[%s] distance between the current PD [%d,%d] and the next PD "
              "pixel [%d,%d] is %d\n",
              __FUNCTION__, _cur_x, _cur_y, _nxt_x, _nxt_y, dis);

          //
          err = true;
          break;
        }
      }

      if (!err) {
        //
        max_x_num_per_pitch = x_num_per_pitch > max_x_num_per_pitch
                                  ? x_num_per_pitch
                                  : max_x_num_per_pitch;

        // Debug information
        min_pd_area_x = (current_x < min_pd_area_x) ? current_x : min_pd_area_x;
        max_pd_area_x =
            (max_pd_area_x < (x_total_distance + sortedPixs[curIdx].x))
                ? x_total_distance + sortedPixs[curIdx].x
                : max_pd_area_x;
        min_pd_area_y = (current_y < min_pd_area_y) ? current_y : min_pd_area_y;
        max_pd_area_y = (max_pd_area_y < current_y) ? current_y : max_pd_area_y;

        //
        curIdx = nxtIdx;
      } else {
        //
        max_x_num_per_pitch = 0;

        //
        min_pd_area_x = 0xFFFF;
        min_pd_area_y = 0xFFFF;
        max_pd_area_x = 0x0;
        max_pd_area_y = 0x0;

        LOG_ERR(
            "[%s] generate pd pixel x interval is fail. Please contact image "
            "kernel driver porting owner for checking pd position setting in "
            "pd block information.\n",
            __FUNCTION__);
        break;
      }
    }

    //
    if (err) {
      LOG_ERR("[%s] generate pd table error.\n", __FUNCTION__);
      break;
    }
  }

  LOG_DBG(
      "[%s] maximum x number per pitch(%d) pd_roi:minX(%d), minY(%d), "
      "maxX(%d), maxY(%d) err(%d)\n",
      __FUNCTION__, max_x_num_per_pitch, min_pd_area_x, min_pd_area_y,
      max_pd_area_x, max_pd_area_y, err);

  /* checking HW constraint : (1) pd pixel can not appear at the first line. (2)
   * pd area should less than image size*/
  if ((!err) && (min_pd_area_x < raw_width) && (min_pd_area_y < raw_height)) {
    if (min_pd_area_y == 0) {
      LOG_ERR(
          "[%s] PD extraction HW constraint: pd pixel can not appear at the "
          "first line in full size. Please request sensor driver porting owner "
          "to modify sensor driver setting.\n",
          __FUNCTION__);
    }

    // maximum pd pixel in a line (numbers of pixel-1)* 2byte/pixel
    unsigned int x_num_per_row = max_x_num_per_pitch * numblkX;
    unsigned int pdo_xsz = x_num_per_row * 2;

    *pdo_x_size = pdo_xsz;
    *pdo_y_size = pdo_ysz;

    //
    ret = true;
  } else {
    LOG_ERR(
        "[%s] Table can not created because of HW constraint: pd area should "
        "less than image size. Please request sensor driver porting owner to "
        "modify sensor driver setting.\n",
        __FUNCTION__);
  }

  return ret;
}

bool ImgSensorUtilImp::query_pd_info(int raw_width,
                                     int raw_height,
                                     int frontal_bin,
                                     SET_PD_BLOCK_INFO_T pd_info,
                                     int sensor_mode,
                                     int pd_table_size,
                                     char* pd_table,
                                     int* pdo_x_size,
                                     int* pdo_y_size) {
  int numPair = pd_info.i4PairNum;
  int numAllPixs = 2 * numPair;

  // allocate resource
  point* allPixs = new point[numAllPixs];
  point* allPixsSorted = new point[numAllPixs];
  memset(allPixs, 0, sizeof(point) * numAllPixs);

  int ret = transform_pd_pixels_coordinate(raw_width, raw_height, pd_info,
                                           sensor_mode, allPixs);

  if (ret) {
    if (frontal_bin) {
      for (int i = 0; i < numAllPixs; i++) {
        int xdis = allPixs[i].x + 1;
        int xgup = xdis >> 2;
        int xoff = xdis - (xgup << 2);
        int _xdis = (xgup << 1) + (xoff ? ((xoff - 1) % 2 + 1) : 0);

        int ydis = allPixs[i].y + 1;
        int ygup = ydis >> 2;
        int yoff = ydis - (ygup << 2);
        int _ydis = (ygup << 1) + (yoff ? ((yoff - 1) % 2 + 1) : 0);

        point binCoordinate(_xdis - 1, _ydis - 1, allPixs[i].type);
        allPixs[i] = binCoordinate;
      }
      raw_width = raw_width >> 1;
      raw_height = raw_height >> 1;
      pd_info.i4PitchX = pd_info.i4PitchX >> 1;
      pd_info.i4PitchY = pd_info.i4PitchY >> 1;
    }

    /* sort pd pixel position from smallest to largest in order to calculate
     * buffer size */
    memcpy(allPixsSorted, allPixs,
           sizeof(point) * numAllPixs);  // initial working buffer
    pd_mergeSort(allPixs, 0, numAllPixs, allPixsSorted);

    ret = generatePDTable(raw_width, raw_height, pd_info.i4BlockNumX,
                          pd_info.i4BlockNumY, pd_info.i4PitchX,
                          pd_info.i4PitchY, numAllPixs, allPixsSorted,
                          pd_table_size, pd_table, pdo_x_size, pdo_y_size);
  }

  // delete resource
  delete[] allPixs;
  delete[] allPixsSorted;

  return ret;
}
