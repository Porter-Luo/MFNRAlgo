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

#define LOG_TAG "LscTbl"

#include <ILscTbl.h>
#include <LscUtil.h>
#include <TransformTableUtil.h>

#include <memory>
#include <mutex>
#include <vector>

#define MAX(a, b) ((a) < (b) ? (b) : (a))
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define ABS(a) ((a) > 0 ? (a) : -(a))

/*******************************************************************************
 * NSIspTuning::ILscTbl::LscTblImp
 *******************************************************************************/
class NSIspTuning::ILscTbl::LscTblImp {
 public:
  explicit LscTblImp(NSIspTuning::ILscTable::TBL_TYPE_T eType);
  LscTblImp(LscTblImp const& other);
  LscTblImp& operator=(LscTblImp const& other);

  LscTblImp(NSIspTuning::ILscTable::TBL_TYPE_T eType,
            int32_t i4W,
            int32_t i4H,
            int32_t i4GridX,
            int32_t i4GridY);
  virtual ~LscTblImp();
  virtual NSIspTuning::ILscTable::TBL_TYPE_T getType() const { return m_eType; }
  virtual NSIspTuning::ILscTable::TBL_BAYER_T getBayer() const {
    return m_eBayer;
  }
  virtual const void* getData() const;
  virtual uint32_t getSize() const;
  virtual const NSIspTuning::ILscTable::Config& getConfig() const {
    return m_rCfg;
  }
  virtual const NSIspTuning::ILscTable::RsvdData& getRsvdData() const {
    return m_rRsvdData;
  }
  virtual void* editData();
  virtual NSIspTuning::ILscTable::RsvdData& editRsvdData() {
    return m_rRsvdData;
  }
  virtual bool setData(const void* src, uint32_t size);
  bool setConfig(int32_t i4W,
                         int32_t i4H,
                         int32_t i4GridX,
                         int32_t i4GridY);
  virtual bool setBayer(NSIspTuning::ILscTable::TBL_BAYER_T bayer);
  virtual void setType(NSIspTuning::ILscTable::TBL_TYPE_T eType);
  virtual bool setRsvdData(const NSIspTuning::ILscTable::RsvdData& rData) {
    m_rRsvdData = rData;
    return true;
  }
  virtual bool dump(const char* filename) const;

 protected:
  NSIspTuning::ILscTable::TBL_TYPE_T m_eType;
  NSIspTuning::ILscTable::TBL_BAYER_T m_eBayer;
  NSIspTuning::ILscTable::Config m_rCfg;
  NSIspTuning::ILscTable::RsvdData m_rRsvdData;
  uint32_t m_u4Size;
  std::unique_ptr<ILscBuf> m_pBuf;
};

NSIspTuning::ILscTbl::LscTblImp::LscTblImp(
    NSIspTuning::ILscTable::TBL_TYPE_T eType)
    : m_eType(eType),
      m_eBayer(NSIspTuning::ILscTable::BAYER_B),
      m_rCfg(),
      m_rRsvdData(),
      m_u4Size(0),
      m_pBuf(nullptr) {
  m_pBuf = std::make_unique<ILscBuf>();
}

NSIspTuning::ILscTbl::LscTblImp::LscTblImp(
    NSIspTuning::ILscTable::TBL_TYPE_T eType,
    int32_t i4W,
    int32_t i4H,
    int32_t i4GridX,
    int32_t i4GridY)
    : m_eType(eType),
      m_eBayer(NSIspTuning::ILscTable::BAYER_B),
      m_rCfg(),
      m_rRsvdData(),
      m_u4Size(0),
      m_pBuf(nullptr) {
  if (!setConfig(i4W, i4H, i4GridX, i4GridY)) {
    LSC_ERR("Force grid as 17x17 due error config");
  }
  m_pBuf = std::make_unique<ILscBuf>();
}

NSIspTuning::ILscTbl::LscTblImp::LscTblImp(
    NSIspTuning::ILscTbl::LscTblImp const& other)
    : m_eType(other.m_eType),
      m_eBayer(other.m_eBayer),
      m_rCfg(other.m_rCfg),
      m_rRsvdData(other.m_rRsvdData),
      m_u4Size(other.m_u4Size),
      m_pBuf(nullptr) {
  m_pBuf = std::make_unique<ILscBuf>();
  m_pBuf->setTable((other.m_pBuf)->getTable(), (other.m_pBuf)->getSize());
}

NSIspTuning::ILscTbl::LscTblImp& NSIspTuning::ILscTbl::LscTblImp::operator=(
    NSIspTuning::ILscTbl::LscTblImp const& other) {
  if (this != &other) {
    m_eType = other.m_eType;
    m_eBayer = other.m_eBayer;
    m_rCfg = other.m_rCfg;
    m_rRsvdData = other.m_rRsvdData;
    m_u4Size = other.m_u4Size;
    m_pBuf->setTable((other.m_pBuf)->getTable(), (other.m_pBuf)->getSize());
  } else {
    LSC_LOG("this(%p) == other(%p)", this, &other);
  }

  return *this;
}

NSIspTuning::ILscTbl::LscTblImp::~LscTblImp() {}

bool NSIspTuning::ILscTbl::LscTblImp::setConfig(int32_t i4W,
                                                int32_t i4H,
                                                int32_t i4GridX,
                                                int32_t i4GridY) {
  bool fgRet = true;

  if (i4GridX > 200 || i4GridX <= 2 || i4GridY > 200 || i4GridY <= 2) {
    LSC_ASSERT(false, "Abnormal grid X(%d) Y(%d)", i4GridX, i4GridY);
    i4GridX = 17;
    i4GridY = 17;
    fgRet = false;
  }

  // set config
  m_rCfg = makeConfig(i4W, i4H, i4GridX, i4GridY);

  uint32_t u4Size = 0;
  switch (m_eType) {
    default:
    case NSIspTuning::ILscTable::HWTBL:
      u4Size = m_rCfg.rCfgBlk.i4BlkX * m_rCfg.rCfgBlk.i4BlkY * 4 * 4 * 8;
      break;
    case NSIspTuning::ILscTable::GAIN_FIXED:
      u4Size = i4GridX * i4GridY * 4 * sizeof(int);
      break;
    case NSIspTuning::ILscTable::GAIN_FLOAT:
      u4Size = i4GridX * i4GridY * 4 * sizeof(float);
      break;
  }

  if (m_u4Size < u4Size) {
    m_u4Size = u4Size;
  }

  return fgRet;
}

bool NSIspTuning::ILscTbl::LscTblImp::setBayer(
    NSIspTuning::ILscTable::TBL_BAYER_T bayer) {
  m_eBayer = bayer;
  return true;
}

void NSIspTuning::ILscTbl::LscTblImp::setType(
    NSIspTuning::ILscTable::TBL_TYPE_T eType) {
  m_eType = eType;
}

bool NSIspTuning::ILscTbl::LscTblImp::setData(const void* src, uint32_t size) {
  if (m_u4Size < size) {
    LSC_ERR(
        "input data size(%d) is larger than this size(%d), please call "
        "setConfig to resize",
        size, m_u4Size);
    return false;
  }

  bool fgRet = m_pBuf->setTable(src, size);
  return fgRet;
}

const void* NSIspTuning::ILscTbl::LscTblImp::getData() const {
  return m_pBuf->getTable();
}

void* NSIspTuning::ILscTbl::LscTblImp::editData() {
  return m_pBuf->editTable();
}

uint32_t NSIspTuning::ILscTbl::LscTblImp::getSize() const {
  return m_u4Size;
}

bool NSIspTuning::ILscTbl::LscTblImp::dump(const char* filename) const {
  uint32_t i = m_u4Size / 4;
  FILE* fpdebug;
  fpdebug = fopen(filename, "w");
  if (fpdebug == nullptr) {
    LSC_LOG("Can't open: %s", filename);
    return false;
  }
  if (m_eType != NSIspTuning::ILscTable::GAIN_FLOAT) {
    const uint32_t* pData = static_cast<const uint32_t*>(getData());
    if (pData == nullptr) {
      LSC_ERR("[%s] getData() return nullptr.", __FUNCTION__);
      LSC_FCLOSE(fpdebug);
      return false;
    }
    int PrintedNum = 0;
    while (i) {
      LSC_FPRINTF(fpdebug, "0x%08x ", *pData++);
      PrintedNum++;
      if (PrintedNum % 8 == 0)
        LSC_FPRINTF(fpdebug, "\n");
      i--;
    }
    LSC_FCLOSE(fpdebug);
  } else {
    const float* pData = static_cast<const float*>(getData());
    if (pData == nullptr) {
      LSC_ERR("[%s] getData() return nullptr.", __FUNCTION__);
      LSC_FCLOSE(fpdebug);
      return false;
    }
    int PrintedNum = 0;
    while (i) {
      LSC_FPRINTF(fpdebug, "%f ", *pData++);
      PrintedNum++;
      if (PrintedNum % 8 == 0)
        LSC_FPRINTF(fpdebug, "\n");
      i--;
    }
    LSC_FCLOSE(fpdebug);
  }
  return true;
}

/*******************************************************************************
 * ILscTbl
 *******************************************************************************/
NSIspTuning::ILscTbl::ILscTbl()
    : m_pImp(std::make_unique<NSIspTuning::ILscTbl::LscTblImp>(
          NSIspTuning::ILscTable::HWTBL)) {}

NSIspTuning::ILscTbl::ILscTbl(NSIspTuning::ILscTable::TBL_TYPE_T eType) {
  m_pImp = std::make_unique<NSIspTuning::ILscTbl::LscTblImp>(eType);
}

NSIspTuning::ILscTbl::ILscTbl(NSIspTuning::ILscTable::TBL_TYPE_T eType,
                              int32_t i4W,
                              int32_t i4H,
                              int32_t i4GridX,
                              int32_t i4GridY) {
  m_pImp = std::make_unique<NSIspTuning::ILscTbl::LscTblImp>(eType, i4W, i4H,
                                                             i4GridX, i4GridY);
}

NSIspTuning::ILscTbl::ILscTbl(ILscTbl const& other) {
  m_pImp = std::make_unique<NSIspTuning::ILscTbl::LscTblImp>(*(other.m_pImp));
}

NSIspTuning::ILscTbl& NSIspTuning::ILscTbl::operator=(ILscTbl const& other) {
  if (this != &other) {
    m_pImp = std::make_unique<NSIspTuning::ILscTbl::LscTblImp>(*(other.m_pImp));
  } else {
    LSC_LOG("this(%p) == other(%p)", this, &other);
  }

  return *this;
}

NSIspTuning::ILscTbl::~ILscTbl() {}

NSIspTuning::ILscTable::TBL_TYPE_T NSIspTuning::ILscTbl::getType() const {
  return m_pImp->getType();
}

NSIspTuning::ILscTable::TBL_BAYER_T NSIspTuning::ILscTbl::getBayer() const {
  return m_pImp->getBayer();
}

const void* NSIspTuning::ILscTbl::getData() const {
  return m_pImp->getData();
}

uint32_t NSIspTuning::ILscTbl::getSize() const {
  return m_pImp->getSize();
}

const NSIspTuning::ILscTable::Config& NSIspTuning::ILscTbl::getConfig() const {
  return m_pImp->getConfig();
}

const NSIspTuning::ILscTable::RsvdData& NSIspTuning::ILscTbl::getRsvdData()
    const {
  return m_pImp->getRsvdData();
}

void* NSIspTuning::ILscTbl::editData() {
  return m_pImp->editData();
}

NSIspTuning::ILscTable::RsvdData& NSIspTuning::ILscTbl::editRsvdData() {
  return m_pImp->editRsvdData();
}

bool NSIspTuning::ILscTbl::setData(const void* src, uint32_t size) {
  return m_pImp->setData(src, size);
}

bool NSIspTuning::ILscTbl::setConfig(
    const NSIspTuning::ILscTable::Config& rCfg) {
  return m_pImp->setConfig(rCfg.i4ImgWd, rCfg.i4ImgHt, rCfg.i4GridX,
                           rCfg.i4GridY);
}

bool NSIspTuning::ILscTbl::setConfig(const ILscTable::ConfigBlk& rCfgBlk) {
  const NSIspTuning::ILscTable::Config cfg = makeConfig(rCfgBlk);
  return m_pImp->setConfig(cfg.i4ImgWd, cfg.i4ImgHt, cfg.i4GridX, cfg.i4GridY);
}

bool NSIspTuning::ILscTbl::setConfig(int32_t i4W,
                                     int32_t i4H,
                                     int32_t i4GridX,
                                     int32_t i4GridY) {
  return m_pImp->setConfig(i4W, i4H, i4GridX, i4GridY);
}

bool NSIspTuning::ILscTbl::setBayer(NSIspTuning::ILscTable::TBL_BAYER_T bayer) {
  return m_pImp->setBayer(bayer);
}

void NSIspTuning::ILscTbl::setType(ILscTable::TBL_TYPE_T eType) {
  m_pImp->setType(eType);
}

bool NSIspTuning::ILscTbl::setRsvdData(
    const NSIspTuning::ILscTable::RsvdData& rData) {
  return m_pImp->setRsvdData(rData);
}

bool NSIspTuning::ILscTbl::dump(const char* filename) const {
  return m_pImp->dump(filename);
}
