// Copyright 2026 Ekumen Inc.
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

#ifndef DETAIL__REGION_CONTEXT_HPP_
#define DETAIL__REGION_CONTEXT_HPP_

#include <cstddef>
#include <memory>

#include "rmw/ret_types.h"
#include "rosidl_runtime_c/message_context.h"
#include "rosidl_runtime_c/message_type_support_struct.h"

namespace rmw_zenoh_cpp
{

class RegionContext final : public std::enable_shared_from_this<RegionContext>
{
public:
  static rmw_ret_t create(
    const rosidl_message_type_support_t * type, const rosidl_runtime_c__message_context_t * context,
    bool writer, std::shared_ptr<RegionContext> & result);

  rmw_ret_t refine(
    const rosidl_runtime_c__message_context_t * context,
    std::shared_ptr<RegionContext> & effective);

  rmw_ret_t validate(const void * view) const;

  const rosidl_message_type_support_t * handle() const
  {
    return constrained_ ? constrained_.get() : base;
  }

  const rosidl_message_type_support_t * const base;
  // Storage for the complete XCDRv1 layout, including encapsulation; zero for unbounded readers.
  const size_t max_size;

private:
  using Constrained = std::unique_ptr<
    rosidl_message_type_support_t, void (*)(rosidl_message_type_support_t *)>;
  RegionContext(
    const rosidl_message_type_support_t * type, size_t size, bool writer, Constrained constrained);

  const bool writer_;
  Constrained constrained_;
};

}  // namespace rmw_zenoh_cpp

#endif  // DETAIL__REGION_CONTEXT_HPP_
