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

#include <gtest/gtest.h>

#include <memory>

#include "detail/region_context.hpp"
#include "rmw/error_handling.h"
#include "rmw/rmw.h"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/msg/views/keyed__region.hpp"
#include "rosidl_typesupport_xcdr_cpp_tests/msg/views/unbounded_message__region.hpp"

using View = rosidl_typesupport_xcdr_cpp_tests::msg::views::RegionUnboundedMessage;
using rmw_zenoh_cpp::RegionContext;

TEST(RegionContext, QueryDistinguishesUnboundedWritersFromReadersAndBadArguments)
{
  auto type = rosidl_typesupport_cpp::get_message_type_support_handle<View>();
  View::Constraints partial;
  partial.name.size = 8;
  rosidl_runtime_c__message_context_t context{{&partial, 0, 0, false}};
  bool available = true;
  EXPECT_EQ(RMW_RET_OK, rmw_region_loan_type_support_available(
      RMW_REGION_LOAN_PUBLISHER, type, &context, nullptr, nullptr, &available));
  EXPECT_FALSE(available);
  EXPECT_EQ(RMW_RET_OK, rmw_region_loan_type_support_available(
      RMW_REGION_LOAN_SUBSCRIPTION, type, &context, nullptr, nullptr, &available));
  EXPECT_TRUE(available);
  EXPECT_EQ(RMW_RET_OK, rmw_region_loan_type_support_available(
      RMW_REGION_LOAN_CLIENT, type, nullptr, type, nullptr, &available));
  EXPECT_FALSE(available);
  EXPECT_EQ(RMW_RET_INVALID_ARGUMENT, rmw_region_loan_type_support_available(
      RMW_REGION_LOAN_SUBSCRIPTION, type, nullptr, type, nullptr, &available));
  rmw_reset_error();
}

TEST(RegionContext, RefinementRetainsOwnedBaselineAndRejectsRelaxedLimits)
{
  auto type = rosidl_typesupport_cpp::get_message_type_support_handle<View>();
  View::Constraints limits;
  limits.name.size = 8;
  limits.data.size = 32;
  rosidl_runtime_c__message_context_t context{{&limits, 0, 0, false}};
  std::shared_ptr<RegionContext> endpoint;
  ASSERT_EQ(RMW_RET_OK, RegionContext::create(type, &context, true, endpoint));
  std::shared_ptr<RegionContext> effective;
  ASSERT_EQ(RMW_RET_OK, endpoint->refine(nullptr, effective));
  EXPECT_EQ(endpoint, effective);
  limits.data.size = 4;
  ASSERT_EQ(RMW_RET_OK, endpoint->refine(&context, effective));
  EXPECT_LT(effective->max_size, endpoint->max_size);
  limits.data.size = 64;
  EXPECT_EQ(RMW_RET_INVALID_ARGUMENT, endpoint->refine(&context, effective));
  rmw_reset_error();
}

TEST(RegionContext, KeyedViewIsUnavailableButMalformedHandleIsAnError)
{
  using Keyed = rosidl_typesupport_xcdr_cpp_tests::msg::views::RegionKeyed;
  auto type = rosidl_typesupport_cpp::get_message_type_support_handle<Keyed>();
  bool available = true;
  ASSERT_EQ(RMW_RET_OK, rmw_region_loan_type_support_available(
      RMW_REGION_LOAN_SUBSCRIPTION, type, nullptr, nullptr, nullptr, &available));
  EXPECT_FALSE(available);
  EXPECT_FALSE(rmw_error_is_set());
  const rosidl_message_type_support_t invalid{};
  EXPECT_EQ(RMW_RET_INVALID_ARGUMENT, rmw_region_loan_type_support_available(
      RMW_REGION_LOAN_SUBSCRIPTION, &invalid, nullptr, nullptr, nullptr, &available));
  EXPECT_TRUE(rmw_error_is_set());
  rmw_reset_error();
}
