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

#include "region_context.hpp"

#include <cstring>
#include <exception>
#include <new>
#include <utility>

#include "rmw/error_handling.h"
#include "rmw/rmw.h"
#include "rosidl_typesupport_c/type_support_map.h"
#include "rosidl_typesupport_xcdr_c/message_type_support.h"
#include "rosidl_typesupport_xcdr_cpp/identifier.hpp"
#include "rosidl_typesupport_xcdr_cpp/message_type_support.hpp"

namespace
{
rmw_ret_t translate_xcdr_exception()
{
  try {
    throw;
  } catch (const std::bad_alloc &) {
    RMW_SET_ERROR_MSG("failed to allocate XCDR region data");
    return RMW_RET_BAD_ALLOC;
  } catch (const std::exception & e) {
    RMW_SET_ERROR_MSG(e.what());
    return RMW_RET_ERROR;
  } catch (...) {
    RMW_SET_ERROR_MSG("unknown exception from XCDR region type support");
    return RMW_RET_ERROR;
  }
}

rmw_ret_t check_arguments(
  const rosidl_message_type_support_t * type, const rosidl_runtime_c__message_context_t * context)
{
  if (!type || !type->typesupport_identifier || !type->data || !type->func) {
    RMW_SET_ERROR_MSG("expected a generated message type support handle");
    return RMW_RET_INVALID_ARGUMENT;
  }
  if (context && context->constraints.strict && !context->constraints.type_specific) {
    RMW_SET_ERROR_MSG("strict region constraints require type-specific constraints");
    return RMW_RET_INVALID_ARGUMENT;
  }
  return RMW_RET_OK;
}

rmw_ret_t resolve_xcdr(const rosidl_message_type_support_t * & type)
{
  const char * id = rosidl_typesupport_xcdr_cpp__identifier;
  if (std::strcmp(type->typesupport_identifier, id) == 0) {
    return RMW_RET_OK;
  }
  if (std::strcmp(type->typesupport_identifier, "rosidl_typesupport_cpp") != 0 &&
    std::strcmp(type->typesupport_identifier, "rosidl_typesupport_c") != 0)
  {
    return RMW_RET_UNSUPPORTED;
  }
  // Distinguish an absent implementation from failure to load an advertised library.
  const auto * map = static_cast<const type_support_map_t *>(type->data);
  for (size_t i = 0; i < map->size; ++i) {
    if (!map->typesupport_identifier || !map->typesupport_identifier[i]) {
      RMW_SET_ERROR_MSG("invalid type support dispatch map");
      return RMW_RET_INVALID_ARGUMENT;
    }
    if (std::strcmp(map->typesupport_identifier[i], id) != 0) {
      continue;
    }
    if (!map->package_name || !map->symbol_name || !map->symbol_name[i] || !map->data) {
      RMW_SET_ERROR_MSG("incomplete XCDR type support dispatch entry");
      return RMW_RET_INVALID_ARGUMENT;
    }
    type = get_message_typesupport_handle(type, id);
    if (!type || !type->typesupport_identifier || std::strcmp(type->typesupport_identifier, id) ||
      !type->data)
    {
      if (!rmw_error_is_set()) {
        RMW_SET_ERROR_MSG("failed to resolve advertised XCDR type support");
      }
      return RMW_RET_ERROR;
    }
    return RMW_RET_OK;
  }
  return RMW_RET_UNSUPPORTED;
}
}  // namespace

namespace rmw_zenoh_cpp
{
RegionContext::RegionContext(
  const rosidl_message_type_support_t * type, size_t size, bool writer, Constrained constrained)
: base(type), max_size(size), writer_(writer), constrained_(std::move(constrained))
{}

rmw_ret_t RegionContext::create(
  const rosidl_message_type_support_t * type, const rosidl_runtime_c__message_context_t * context,
  bool writer, std::shared_ptr<RegionContext> & result)
try
{
  auto ret = check_arguments(type, context);
  if (ret != RMW_RET_OK) {
    return ret;
  }
  ret = resolve_xcdr(type);
  if (ret != RMW_RET_OK) {
    return ret;
  }
  const auto * callbacks = static_cast<const rosidl_message_xcdr_type_support_t *>(type->data);
  if (!callbacks->supports_region_loans) {
    return RMW_RET_UNSUPPORTED;
  }
  if (!callbacks->inner || !callbacks->message_namespace || !callbacks->message_name ||
    !type->get_type_hash_func || !type->get_type_hash_func(type))
  {
    RMW_SET_ERROR_MSG("missing XCDR region state or topic discovery metadata");
    return RMW_RET_ERROR;
  }
  Constrained constrained(
    nullptr, rosidl_typesupport_xcdr_c_destroy_constrained_message_type_support);
  if (context) {
    const auto & constraints = context->constraints;
    if (constraints.max_string_length || constraints.max_total_size) {
      return RMW_RET_UNSUPPORTED;
    }
    if (constraints.type_specific) {
      constrained.reset(
        rosidl_typesupport_xcdr_c_create_constrained_message_type_support(type, &constraints));
      if (!constrained) {
        if (!rmw_error_is_set()) {
          RMW_SET_ERROR_MSG("failed to construct constrained XCDR layout");
        }
        return RMW_RET_ERROR;
      }
    }
  }
  const auto * handle = constrained ? constrained.get() : type;
  bool bounded = false;
  if (rosidl_typesupport_xcdr_cpp::region_layout_is_bounded(handle, &bounded) != RCUTILS_RET_OK) {
    return RMW_RET_ERROR;
  }
  size_t size = 0;
  if (bounded &&
    rosidl_typesupport_xcdr_c_get_expected_size(handle, &size) != RCUTILS_RET_OK)
  {
    return RMW_RET_ERROR;
  }
  if (writer && (!bounded || !size)) {
    return RMW_RET_UNSUPPORTED;
  }
  result.reset(new RegionContext(type, size, writer, std::move(constrained)));
  return RMW_RET_OK;
} catch (...) {
  return translate_xcdr_exception();
}

rmw_ret_t RegionContext::refine(
  const rosidl_runtime_c__message_context_t * context, std::shared_ptr<RegionContext> & effective)
try
{
  if (!context || (!context->constraints.type_specific && !context->constraints.strict &&
    !context->constraints.max_string_length && !context->constraints.max_total_size))
  {
    effective = shared_from_this();
    return RMW_RET_OK;
  }
  auto candidate = *context;
  const auto * baseline = rosidl_typesupport_xcdr_c_get_constraints(handle());
  if (baseline) {
    if (!candidate.constraints.type_specific) {
      candidate.constraints.type_specific = baseline->type_specific;
    }
    candidate.constraints.strict |= baseline->strict;
    if (!rosidl_typesupport_xcdr_c_compare_constraints(
        base, &candidate.constraints, baseline, nullptr, nullptr))
    {
      RMW_SET_ERROR_MSG("loan constraints are looser than the endpoint constraints");
      return RMW_RET_INVALID_ARGUMENT;
    }
  }
  return create(base, &candidate, writer_, effective);
} catch (...) {
  return translate_xcdr_exception();
}

rmw_ret_t RegionContext::validate(const void * view) const
try
{
  if (!view) {
    RMW_SET_ERROR_MSG("region view is null");
    return RMW_RET_INVALID_ARGUMENT;
  }
  const auto * limits = rosidl_typesupport_xcdr_c_get_constraints(handle());
  if (limits && rosidl_typesupport_xcdr_c_validate_message(
      handle(), limits, view, nullptr, nullptr) != RCUTILS_RET_OK)
  {
    if (!rmw_error_is_set()) {
      RMW_SET_ERROR_MSG("region view violates its constraints");
    }
    return RMW_RET_ERROR;
  }
  return RMW_RET_OK;
} catch (...) {
  return translate_xcdr_exception();
}
}  // namespace rmw_zenoh_cpp

extern "C"
rmw_ret_t
rmw_region_loan_type_support_available(
  rmw_region_loan_role_t role, const rosidl_message_type_support_t * first_type,
  const rosidl_runtime_c__message_context_t * first_context,
  const rosidl_message_type_support_t * second_type,
  const rosidl_runtime_c__message_context_t * second_context, bool * available)
{
  if (!available) {
    RMW_SET_ERROR_MSG("available output is null");
    return RMW_RET_INVALID_ARGUMENT;
  }
  const bool topic = role == RMW_REGION_LOAN_PUBLISHER || role == RMW_REGION_LOAN_SUBSCRIPTION;
  if ((!topic && role != RMW_REGION_LOAN_CLIENT && role != RMW_REGION_LOAN_SERVICE) ||
    (topic && (second_type || second_context)))
  {
    RMW_SET_ERROR_MSG("invalid region loan role or arguments");
    return RMW_RET_INVALID_ARGUMENT;
  }
  if (!topic) {
    if (check_arguments(first_type, first_context) != RMW_RET_OK ||
      check_arguments(second_type, second_context) != RMW_RET_OK)
    {
      return RMW_RET_INVALID_ARGUMENT;
    }
    *available = false;
    return RMW_RET_OK;
  }
  std::shared_ptr<rmw_zenoh_cpp::RegionContext> region;
  const auto ret = rmw_zenoh_cpp::RegionContext::create(
    first_type, first_context, role == RMW_REGION_LOAN_PUBLISHER, region);
  if (ret != RMW_RET_OK && ret != RMW_RET_UNSUPPORTED) {
    return ret;
  }
  *available = ret == RMW_RET_OK;
  return RMW_RET_OK;
}
