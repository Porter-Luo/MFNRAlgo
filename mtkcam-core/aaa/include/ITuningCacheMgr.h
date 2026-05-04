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
#ifndef AAA_INCLUDE_ITUNINGCACHEMGR_H_
#define AAA_INCLUDE_ITUNINGCACHEMGR_H_

#include <Local.h>
#include <TuningCacheMgr_platform.h>
#include <aaa_types.h>
#include <camera_custom_nvram.h>

#include <deque>
#include <string>
#include <vector>

/*******************************************************************************
 * Interface of Tuning Cache Manager
 *******************************************************************************/

class ITuningCacheMgr {
 public:
  static ITuningCacheMgr* getInstance(MUINT32 i4SensorIdx, uint64_t user_id);
  virtual bool searchCacheForRead(std::deque<TUNING_CACHE_KEY_T>& key_deque,
                                  TUNING_CACHE_SYSTEM_INFO_T* p_system_info,
                                  TUNING_CACHE_OUT_T* p_output) = 0;

  virtual bool searchCacheForRead(TUNING_CACHE_KEY_ARRAY* key_array,
                                  TUNING_CACHE_SYSTEM_INFO_T* p_system_info,
                                  TUNING_CACHE_OUT_T* p_output);

  virtual void deallocateModuleBuffer() = 0;
  virtual bool config(ModuleInfo _module_info) = 0;
  virtual int getEnum(std::string str) = 0;

 protected:
  virtual ~ITuningCacheMgr() {}
};
#endif  // AAA_INCLUDE_ITUNINGCACHEMGR_H_
