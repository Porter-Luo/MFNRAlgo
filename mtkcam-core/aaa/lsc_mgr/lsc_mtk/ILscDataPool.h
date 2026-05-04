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
#ifndef AAA_LSC_MGR_LSC_MTK_ILSCDATAPOOL_H_
#define AAA_LSC_MGR_LSC_MTK_ILSCDATAPOOL_H_

#include <memory>
#include <mutex>
#include <string>
#include <array>
#include <shared_mutex>

#include "mtkcam-core/aaa/lsc_mgr/include/LscMgrApiStruct.h"

const uint32_t kCcmMatrixSize = 9;
const uint32_t kGgmLutSize = 256;

struct LscDataSet {
  mutable std::shared_mutex lock;
  /*****************************************************************
   *  Data from external user - Start
   *****************************************************************/
  // LscIspInput: CCM tuning info
  int32_t           ccm_matrix[kCcmMatrixSize];      // size = 3*3
  uint32_t          ccm_acc;

  // LscIspInput: tuning info
  uint32_t          ggm_lut[kGgmLutSize];
  uint32_t          ggm_lut_end_var;
  /*****************************************************************
   *  Data from external user - End
   *****************************************************************/
};

struct LscIspInput {
  int32_t          (&ccm_matrix)[kCcmMatrixSize];      // size = 3*3
  uint32_t         ccm_acc;
  uint32_t         (&ggm_lut)[kGgmLutSize];
  uint32_t         ggm_lut_end_var;
};

class ILscDataPool {
 public:
  virtual ~ILscDataPool() = default;

  virtual void GetLatestInfo(
        std::function<void(const LscDataSet& src)> func) const = 0;
  virtual void SetIspInfo(LscIspInput& input) = 0;
};

#endif  // AAA_LSC_MGR_LSC_MTK_ILSCDATAPOOL_H_
