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
#define LOG_TAG "LscBufImp"

#include <ILscBuf.h>
#include <LscUtil.h>
#include <imem_3a.h>

#include <memory>
#include <string>
#include <vector>

/*******************************************************************************
 * ILscBuf::LscBufImp
 ******************************************************************************/
class NSIspTuning::ILscBuf::LscBufImp {
 public:
  LscBufImp();
  virtual ~LscBufImp();

  virtual const uint32_t* getTable() const {
    return reinterpret_cast<const uint32_t*>(m_pImgBuf.data());
  }
  virtual uint32_t getSize() const {
    return m_pImgBuf.size() * sizeof(uint32_t);
  }
  virtual bool setTable(const void* data, uint32_t u4Size);
  virtual uint32_t* editTable() {
    allocBuf(512, 16);
    return reinterpret_cast<uint32_t*>(m_pImgBuf.data());
  }

 protected:
  virtual bool allocBuf(uint32_t x_size, uint32_t y_size);
  bool freeBuf();

  std::vector<uint32_t> m_pImgBuf;
};

NSIspTuning::ILscBuf::LscBufImp::LscBufImp() {}

NSIspTuning::ILscBuf::LscBufImp::~LscBufImp() {
  freeBuf();
}

bool NSIspTuning::ILscBuf::LscBufImp::allocBuf(uint32_t x_size,
                                               uint32_t y_size) {
  if (!m_pImgBuf.size()) {
      m_pImgBuf.resize(x_size * y_size, 0);
  }
  return true;
}

bool NSIspTuning::ILscBuf::LscBufImp::freeBuf() {
  m_pImgBuf.clear();
  return true;
}

bool NSIspTuning::ILscBuf::LscBufImp::setTable(const void* data,
                                               uint32_t u4Size) {
  allocBuf(512, 16);
  void* pDest = reinterpret_cast<void*>(m_pImgBuf.data());
  if (data == nullptr || u4Size > getSize()) {
    LSC_ERR("src(%p), dest(%p), size(%d)", data, pDest, u4Size);
    return false;
  }
  ::memcpy(pDest, data, u4Size);
  return true;
}

/*******************************************************************************
 * ILscBuf
 *******************************************************************************/
NSIspTuning::ILscBuf::ILscBuf() {
  m_pImp = std::make_unique<LscBufImp>();
}

NSIspTuning::ILscBuf::~ILscBuf() {}

const uint32_t* NSIspTuning::ILscBuf::getTable() const {
  return m_pImp->getTable();
}

uint32_t* NSIspTuning::ILscBuf::editTable() {
  return m_pImp->editTable();
}

uint32_t NSIspTuning::ILscBuf::getSize() const {
  return m_pImp->getSize();
}

bool NSIspTuning::ILscBuf::setTable(const void* data, uint32_t u4Size) {
  return m_pImp->setTable(data, u4Size);
}
