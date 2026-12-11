// Copyright 2025 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef EASYNAV_COMMON__CIRCULARBUFFER_HPP_
#define EASYNAV_COMMON__CIRCULARBUFFER_HPP_

#include <vector>
#include <cstddef>
#include <utility>

namespace easynav
{

/// \brief Fixed-size circular buffer, copyable.
///
/// All storage is allocated in the constructor. Push and pop never allocate.
/// Copying the buffer creates a new internal storage and copies the content.
/// Used by one step at a time: what EasyNav keeps between cycles of one stage of a CROM
/// loop, which never runs in two threads at once. No lock.
template<typename T>
class CircularBuffer
{
public:
  /// \brief Construct a buffer with the given capacity.
  explicit CircularBuffer(std::size_t capacity)
  : buffer_(capacity),
    capacity_(capacity),
    head_(0),
    tail_(0),
    size_(0)
  {
  }

  CircularBuffer(const CircularBuffer &) = default;
  CircularBuffer & operator=(const CircularBuffer &) = default;

  /// \brief Move operations are optional. For now we delete them to avoid
  /// surprising semantics.
  CircularBuffer(CircularBuffer &&) = delete;
  CircularBuffer & operator=(CircularBuffer &&) = delete;

  /// \brief Maximum number of elements that can be stored.
  std::size_t capacity() const noexcept
  {
    return capacity_;
  }

  /// \brief Current number of valid elements.
  std::size_t size() const noexcept
  {
    return size_;
  }

  /// \brief True if the buffer is empty.
  bool empty() const noexcept
  {
    return size_ == 0;
  }

  /// \brief True if the buffer is full.
  bool full() const noexcept
  {
    return size_ == capacity_;
  }

  /// \brief Remove all elements, keeping the allocated storage.
  void clear() noexcept
  {
    head_ = 0;
    tail_ = 0;
    size_ = 0;
  }

  /// \brief Push a new element (copy). Overwrites the oldest if the buffer is full.
  void push(const T & value)
  {
    buffer_[head_] = value;
    advance_head_();
  }

  /// \brief Push a new element (move). Overwrites the oldest if the buffer is full.
  void push(T && value)
  {
    buffer_[head_] = std::move(value);
    advance_head_();
  }

  /// \brief Pop the oldest element.
  ///
  /// \param out Destination for the oldest element.
  /// \return False if the buffer is empty.
  bool pop(T & out)
  {
    if (size_ == 0) {
      return false;
    }

    out = buffer_[tail_];
    tail_ = (tail_ + 1) % capacity_;
    --size_;
    return true;
  }

  /// \brief Get a copy of the newest element without removing it.
  ///
  /// \param out Destination for the newest element.
  /// \return False if the buffer is empty.
  bool latest(T & out) const
  {
    if (size_ == 0) {
      return false;
    }

    const std::size_t newest_index =
      (head_ + capacity_ - 1) % capacity_;
    out = buffer_[newest_index];
    return true;
  }

  // DEBUG ONLY: raw access to slots
  struct DebugSlotView
  {
    bool has_value;
    const T & value;
  };

  DebugSlotView raw_slot(std::size_t idx) const
  {
    if (!buffer_[idx].engaged) {
      // dummy static empty
      static T dummy{};
      static const DebugSlotView empty{false, dummy};
      return empty;
    }
    return DebugSlotView{true, buffer_[idx].storage};
  }

private:
  /// \brief Advance head_ and update size_ after a push.
  void advance_head_()
  {
    head_ = (head_ + 1) % capacity_;
    if (size_ < capacity_) {
      ++size_;
    } else {
      // Buffer is full, we overwrite the oldest element.
      tail_ = (tail_ + 1) % capacity_;
    }
  }

  std::vector<T> buffer_;
  std::size_t capacity_;
  std::size_t head_;   // next position to write
  std::size_t tail_;   // next position to read
  std::size_t size_;   // number of valid elements
};

}  // namespace easynav

#endif  // EASYNAV_COMMON__CIRCULARBUFFER_HPP_
