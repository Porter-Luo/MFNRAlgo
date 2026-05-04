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

#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_UTILS_TUNINGBUFFER_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_UTILS_TUNINGBUFFER_H_
#include <mtkcam-interfaces/isphal/Predefines.h>

#include <isphalimp/utils/BaseObject.h>

#include <errno.h>
#include <cstddef>  // size_t, offsetof
#include <cstdint>  // uint8_t
#include <memory>   // std::unique_ptr

namespace mtk {
namespace isphal {

/**
 * TuningBuffer is a container to store register data, each register costs 4
 * bytes. TuningBuffer provides two ways to manage the data chunk, first one is
 * to create an interanl storage to store the data, another is to accpet an
 * exists buffer address to store the data. Caller has responsibility to make
 * sure the buffer life cycle for the the second way.
 *
 * @note This class is reentrant but not thread safe.
 */
class TuningBuffer : public BaseObject {
  static_assert(sizeof(uint32_t) == 4,
                "uint32_t must be 4 bytes for this module");

 public:
  /**
   * Convert an address offset to index based on 32 bits register.
   *  @param offset   Data offset in bytes.
   *  @return The index based on 32 bits register data.
   */
  static constexpr size_t toIndex(size_t offset) { return offset / 4; }

  /**
   * Convert an 32 bits based index to data offset in bytes.
   *  @param index    The index based on 32 bits register data.
   *  @rerturn Data offset in bytes.
   */
  static constexpr size_t toOffset(size_t index) { return index * 4; }

  /**
   * Convert bytes size to 32 bits register counts.
   *  @param bytes    The data size in bytes.
   *  @return The register counts.
   */
  static constexpr size_t toCount(size_t bytes) { return bytes / 4; }

 public:
  /**
   * Describe how to create a new TuningBuffer.
   *  @kUseCopy: Copy the given data.
   *  @kUseAlais: The new TuningBuffer uses pointer of the given buffer.
   */
  enum OpsFlag {
    kUseCopy = 0,
    kUseAlais,
  };


 public:
  /**
   * Create an empty TuningBuffer.
   */
  TuningBuffer();

  /**
   * Create a TuningBuffer with the internal storage with |count| registers.
   *  @param count    Register counts.
   *  @note Assume |count| is 5, the internal storage costs size 5 * 4 bytes.
   */
  explicit TuningBuffer(size_t count);

  /**
   * Create a TuningBuffer with a given address, caller could decide to clone
   * data from |data_chunk| to an internal storage or just alias the
   * TuningBuffer to the given buffer address.
   *  @param data_chunk   Address to the data chunk.
   *  @param count        Register counts.
   *  @param ops          Copy the data_chunk to the internal storage or not.
   */
  explicit TuningBuffer(uint32_t* data_chunk,
                        size_t count,
                        OpsFlag ops = kUseCopy);

  /**
   * Create a TuningBuffer clone to a given TuningBuffer, including flags.
   *  @param rhs  The TuningBuffer to be cloned from.
   */
  TuningBuffer(const TuningBuffer& rhs);

  /**
   * Create a TuningBffer moved from a given TuningBuffer, including flags.
   * The given TuningBuffer would be an empty TuningBuffer after moved to.
   *  @param rhs  The TuningBuffer instance to be moved from.
   */
  TuningBuffer(TuningBuffer&& rhs);
  virtual ~TuningBuffer();

 public:
  /**
   * Copy a given TuningBuffer, including flags.
   *  @param rhs  A TuningBuffer to be copied from.
   */
  TuningBuffer& operator=(const TuningBuffer& rhs);

  /**
   * Move a given TuningBuffer, including flags. After moved, |rhs| has no
   * internal storage and flags.
   *  @param rhs  A TuningBuffer to be moved from.
   */
  TuningBuffer& operator=(TuningBuffer&& rhs);

  /**
   * Checks the register data is the same (flags won't be checked).
   *  @return true indicates to the same register data.
   */
  bool operator==(const TuningBuffer& rhs) const;

  /**
   * Checks the register data is not the same (flags won't be checked).
   *  @return true indicates to the different register data.
   */
  bool operator!=(const TuningBuffer& rhs) const;

 public:
  /**
   * Checks the TuningBuffer obtained any data.
   *  @return true indicates to yes.
   */
  inline operator bool() const { return m_count > 0; }

 public:
  /**
   * Clear all register data to 0.
   *  @param idx      Start index.
   *  @param count    Register counts, if set to 0, the register in range
   *                  [index, ) will be cleared.
   *  @return 0 indicates to success.
   */
  int clear(size_t idx = 0, size_t count = 0);

  /**
   * Copy the register data from |rhs|, all flags would be cleared. If the
   * register count is different against |rhs|, this function returns -EINVAL.
   *  @param rhs      Another TuningBuffer.
   *  @return 0 indicates to success, otherwise checks error code.
   */
  int copyData(const TuningBuffer& rhs);

  /**
   * Reset TuningBuffer to the size according to the given count of registers.
   *  @param count    Register count.
   */
  void reset(size_t count = 0);

  /**
   * Update vaule to index-th register.
   *  @param index    The index of register.
   *  @param value    32 bits value to be updated.
   *  @note Index doesn't equal to offset of the given register.
   */
  void set(size_t index, uint32_t value);

  /**
   * Update register by a given continus memory chunk.
   *  @param index    The index of register.
   *  @param count    Register counts.
   *  @param data     Data chunk to be read.
   *  @note A register costs 4 bytes.
   */
  void setChunk(size_t index, size_t count, const uint32_t* data);

  /**
   * Get the value of the index-th register.
   *  @param index    The index of register.
   *  @return 32 bits data.
   */
  uint32_t get(size_t index) const;

  /**
   * Copy amount of the register values to |target|.
   *  @param index    The start index of register to be copied.
   *  @param count    Amount of registers to be copied.
   *  @param target   The target memory.
   *  @return 0 indicates to ok, otherwise checks the error code.
   */
  int getChunk(size_t index, size_t count, uint32_t* target) const;

  /**
   * Checks the register data is empty or not, this method equals to
   * TuningBuffer::operator bool().
   *  @return true indicates to an empty TuningBuffer.
   */
  bool isEmpty() const;

  /**
   * Checks if the TuningBuffer has internal storage.
   *  @return true indicates to yes.
   */
  bool hasStorage() const;

  /**
   * Returns the data address for both read and write.
   *  @return The address of tuning buffer.
   */
  uint32_t* getData();

  /**
   * Returns the data address for read-only.
   *  @return The address of tuning buffer.
   */
  const uint32_t* getData() const;

  /**
   * Get the register counts.
   *  @return The register counts.
   */
  size_t getCount() const;

  /**
   * Edit a given register based on the given type of |member|.
   *  @tparam T  This type is underlying to the given argument |member|.
   *  @tparam U  This type is underlying to the given argument |member|.
   *  @param T::*member   The address of the register to edit.
   *  @param index        The register index of the register.
   *  @return The pointer pointed to the given address for editing.
   */
  template <typename T, typename U>
  inline U* editRegister(const U T::*member, size_t index) {
    (void)member;
    return reinterpret_cast<U*>(m_regs + index);
  }

  /**
   * Read a given register based on the given type of |member|.
   *  @tparam T  This type is underlying to the given argument |member|.
   *  @tparam U  This type is underlying to the given argument |member|.
   *  @param T::*member   The address of the register to read.
   *  @param index        The index of the given register.
   *  @return The ponter pointed to the given address for reading.
   */
  template <typename T, typename U>
  inline const U* readRegister(const U T::*member, size_t index) {
    (void)member;
    return reinterpret_cast<const U*>(m_regs + index);
  }

  /**
   * Cast TuningBuffer to the given type T, if the primitive type is not void,
   * this API would check the size of type T, if it exceeds the storage,
   * returns -EINVAL.
   *  @tparam The given type T.
   *  @return 0 indicates to succeed, otherwise checks the error code.
   */
  template <typename T>
  inline int castBufferType() {
    constexpr size_t size = sizeof(T);  // new type size
    if (m_count * 4 < size)
      return -EINVAL;
    return 0;
  }

 private:
  uint32_t* m_regs;  // the pointer to a real register data chunk
  size_t m_count;    // register counts
  std::unique_ptr<uint32_t[]> m_interal_storage;
};

#if defined(EDIT_REGISTER)
#error "EDIT_REGISTER has been defined, maybe something wrong."
#else
/**
 * EDIT_REGISTER is an alias to edit a register from a given TuningBuffer
 * |p_var| much easier. For example, there is a TuningBuffer* p_var, and which
 * encapsule a structure named |dip_a_reg_t|, to edit a filed |FIELD_A| with
 * a type |TypeA|:
 *
 *  EDIT_REGISTER(p_var, TypeA, FIELD_A)->Bits.BIT00 = 1;
 *
 *  @param p_var    TuningBuffer* pointer.
 *  @param type     Base type of the given |member|.
 *  @param member   Member name.
 *  @return The pointer of |member|'s type.
 */
#define EDIT_REGISTER(P_VAR, TYPE, MEMBER)                                 \
  (P_VAR)->editRegister(&TYPE::MEMBER, mtk::isphal::TuningBuffer::toCount( \
                                           offsetof(TYPE, MEMBER)))

#define EDIT_REGISTER_V2(P_VAR, SRC_TYPE, DST_TYPE, STRUCT_DIR, MEMBER) \
  (P_VAR)->editRegister(&DST_TYPE::MEMBER,                              \
                        mtk::isphal::TuningBuffer::toCount(             \
                            offsetof(SRC_TYPE, STRUCT_DIR.MEMBER)))

#endif

#if defined(READ_REGISTER)
#error "READ_REGISTER has been defined, maybe something wrong."
#else
/**
 * READ_REGISTER is an alias to read the register from a given TuningBuffer
 * |p_var| much easier.
 *  @param p_var    TuningBuffer* pointer.
 *  @param type     Base type of the given |member|.
 *  @param member   Member name.
 *  @return The pointer of |member|'s type.
 */
#define READ_REGISTER(P_VAR, TYPE, MEMBER)                                 \
  (P_VAR)->readRegister(&TYPE::MEMBER, mtk::isphal::TuningBuffer::toCount( \
                                           offsetof(TYPE, MEMBER)))
#endif

};  // namespace isphal
};  // namespace mtk

#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_UTILS_TUNINGBUFFER_H_
