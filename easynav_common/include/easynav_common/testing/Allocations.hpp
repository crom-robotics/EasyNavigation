// Copyright 2026 Intelligent Robotics Lab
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
/// \file
/// \brief Counts the allocations of a thread, for the tests of real-time steps.
///
/// Include it in ONE source of a test program: it takes the place of the allocating functions
/// of the C library in all of it, so that everything is seen (operator new, the aligned
/// memory of Eigen and PCL, the middleware). What CROM allocates inside its own library is
/// counted apart: looking a transform up and telling one do, today, a few times each.

#ifndef EASYNAV_COMMON__TESTING__ALLOCATIONS_HPP_
#define EASYNAV_COMMON__TESTING__ALLOCATIONS_HPP_

#include <dlfcn.h>

#include <cerrno>
#include <cstddef>
#include <cstdlib>
#include <cstring>

namespace easynav
{
namespace testing
{
namespace detail
{
// Of the thread that runs the step: the middleware has threads of its own.
inline thread_local bool counting = false;
inline thread_local std::size_t allocations = 0;
inline thread_local std::size_t crom_allocations = 0;

/// @param caller Who asked for the memory: its return address.
inline void note_allocation(const void * caller)
{
  if (!counting) {return;}
  Dl_info from;
  const bool crom = dladdr(caller, &from) != 0 && from.dli_fname != nullptr &&
    std::strstr(from.dli_fname, "libcrom_c.so") != nullptr;
  ++(crom ? crom_allocations : allocations);
}

template<typename Step>
std::size_t counted(const std::size_t & counter, Step && step)
{
  struct Counting
  {
    bool before {detail::counting};
    Counting() {detail::counting = true;}
    ~Counting() {detail::counting = before;}
  };
  const std::size_t start = counter;
  {
    const Counting counting;
    step();
  }
  return counter - start;
}
}  // namespace detail

/// @brief What `step()` allocates in this thread, but for what CROM does inside its library.
template<typename Step>
std::size_t allocations_of(Step && step)
{
  return detail::counted(detail::allocations, step);
}

/// @brief What CROM allocates inside its library while `step()` runs in this thread.
template<typename Step>
std::size_t crom_allocations_of(Step && step)
{
  return detail::counted(detail::crom_allocations, step);
}

}  // namespace testing
}  // namespace easynav

extern "C"
{
void * __libc_malloc(size_t size);
void * __libc_calloc(size_t count, size_t size);
void * __libc_realloc(void * p, size_t size);
void * __libc_memalign(size_t alignment, size_t size);
void __libc_free(void * p);

void * malloc(size_t size)
{
  easynav::testing::detail::note_allocation(__builtin_return_address(0));
  return __libc_malloc(size);
}

void * calloc(size_t count, size_t size)
{
  easynav::testing::detail::note_allocation(__builtin_return_address(0));
  return __libc_calloc(count, size);
}

void * realloc(void * p, size_t size)
{
  easynav::testing::detail::note_allocation(__builtin_return_address(0));
  return __libc_realloc(p, size);
}

void * memalign(size_t alignment, size_t size)
{
  easynav::testing::detail::note_allocation(__builtin_return_address(0));
  return __libc_memalign(alignment, size);
}

void * aligned_alloc(size_t alignment, size_t size)
{
  easynav::testing::detail::note_allocation(__builtin_return_address(0));
  return __libc_memalign(alignment, size);
}

int posix_memalign(void ** out, size_t alignment, size_t size)
{
  easynav::testing::detail::note_allocation(__builtin_return_address(0));
  void * p = __libc_memalign(alignment, size);
  if (p == nullptr) {return ENOMEM;}
  *out = p;
  return 0;
}

void free(void * p) {__libc_free(p);}
}  // extern "C"

#endif  // EASYNAV_COMMON__TESTING__ALLOCATIONS_HPP_
