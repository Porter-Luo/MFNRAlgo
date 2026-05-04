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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_BUFFERCACHEHELPER_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_BUFFERCACHEHELPER_H_

#include <memory>
#include <string>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

 /**
  * @brief This class gives hint about what behavior a GImg should do,
  *        such as acquire a new buffer or release the current buffer.
  *        GImg is responsible to update info to the class in opposite.
  */
class CacheHelper {
 public:
  /**
   * @brief Construct a new Cache Helper object
   *
   * @param pUser is for debug
   * @param name is for debug
   */
  explicit CacheHelper(void* pUser, const char *name);
  /**
   * @brief update cache info about total use_count as the reference for
   *        isAllUserDone().
   *
   * @param frameHint represents the first frame r/w the buffer.
   * @param isRepeating is read to judge if CountInfo can be udpated.
   * @param extend means updating total use_count is not end.
   * @param increase is read to extend/stop updating total use_count.
   */
  void updateCacheInfo(size_t cacheId, bool isRepeating, bool extend,
                       bool increase);
  /**
   * @brief check if the buffer is alreay used by all users and can be
   *        released.
   *
   * @param isUser means the caller is a user who really do r/w on the buffer
   *               if true, otherwise the user just make a check w/o r/w.
   * @return true represents the buffer is uesd done, and should be released.
   * @return false represents the buffer is still in using.
   */
  bool isAllUserDone(bool isUser = true);

  size_t getTotalUseCount() const { return mCountInfo.getTotalCount(); }

 private:
  /**
   * @brief update info to the object of the class to eventually
   *        provide total use count of a buffer.
   */
  class CountInfo {
   public:
    CountInfo() : mExtend(0), mTotalCount(0), mFirstExtend(true) {}
    void updateExtend(bool isRepeating, bool increase);
    void updateTotalCount(bool isRepeating);
    size_t getTotalCount() const;
    bool isExtendStop() const;
    std::string toString() const;

   private:
    bool canUpdateExtend(bool isRepeating);
    bool canUpdateTotalCount(bool isRepeating);

   private:
    /**
     * LoopIn/LoopOut do not read/write buffer but extending the timeline
     * of occurpying the buffer by the GImg instance. It will eventually
     * be zero and it represents mTotalCount will NOT be updated anymore.
     *
     * the split from mTotalCount is also made to prevent timing issue
     * from CacheHelper::isUsed()
     */
    int mExtend;
    /**
     * total number of buffer user who really do read/write on the buffer.
     */
    size_t mTotalCount;
    /**
     * @brief mExtend must be set in the first round of loopIn/loopOut.
     *        Use mFirstExtend to make sure mExtend & mTotalCount are updated
     *        in valid way.
     */
    bool mFirstExtend;
  };

 private:
  std::atomic<int> mUseCount;
  CountInfo mCountInfo;
  void* mpGImg;  // for debug only
  const char* mName;  // for debug only
  size_t mCacheId;  // as the first buffer user
};


}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_BUFFERCACHEHELPER_H_
