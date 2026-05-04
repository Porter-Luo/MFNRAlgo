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
#ifndef AAA_LSC_MGR_LSC_UTIL_LSC_TBL_ILSCTBL_H_
#define AAA_LSC_MGR_LSC_UTIL_LSC_TBL_ILSCTBL_H_

#include <aaa_types.h>

#include <memory>
#include <vector>

#include "ILscBuf.h"
#include "lsc/ILscTable.h"

namespace NSIspTuning {
class ILscTbl {
 public:
  ILscTbl();
  explicit ILscTbl(ILscTable::TBL_TYPE_T eType);
  ILscTbl(ILscTable::TBL_TYPE_T eType,
          int32_t i4W,
          int32_t i4H,
          int32_t i4GridX,
          int32_t i4GridY);
  ILscTbl(ILscTbl const& other);
  virtual ILscTbl& operator=(ILscTbl const& other);
  virtual ~ILscTbl();

  virtual ILscTable::TBL_TYPE_T getType() const;
  virtual ILscTable::TBL_BAYER_T getBayer() const;
  virtual const void* getData() const;
  virtual uint32_t getSize() const;
  virtual const ILscTable::Config& getConfig() const;
  virtual const ILscTable::RsvdData& getRsvdData() const;
  virtual void* editData();
  virtual ILscTable::RsvdData& editRsvdData();
  virtual bool setData(const void* src, uint32_t size);
  virtual bool setConfig(const ILscTable::Config& rCfg);
  virtual bool setConfig(const ILscTable::ConfigBlk& rCfgBlk);
  virtual bool setConfig(int32_t i4W,
                         int32_t i4H,
                         int32_t i4GridX,
                         int32_t i4GridY);
  virtual bool setBayer(ILscTable::TBL_BAYER_T bayer);
  virtual bool setRsvdData(const ILscTable::RsvdData& rData);
  virtual void setType(ILscTable::TBL_TYPE_T eType);
  virtual bool dump(const char* filename) const;

  class LscTblImp;

 protected:
  std::unique_ptr<LscTblImp> m_pImp;
};
};  // namespace NSIspTuning

#endif  // AAA_LSC_MGR_LSC_UTIL_LSC_TBL_ILSCTBL_H_
