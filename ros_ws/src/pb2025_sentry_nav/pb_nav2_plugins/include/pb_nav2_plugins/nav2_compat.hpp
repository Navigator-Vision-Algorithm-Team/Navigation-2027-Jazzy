#ifndef PB_NAV2_PLUGINS__NAV2_COMPAT_HPP_
#define PB_NAV2_PLUGINS__NAV2_COMPAT_HPP_

#if __has_include("nav2_ros_common/node_utils.hpp")
#include "nav2_ros_common/node_utils.hpp"
#include "nav2_ros_common/service_client.hpp"
#define PB_NAV2_LYRICAL_API
namespace pb_nav2_compat
{
using nav2::declare_parameter_if_not_declared;
}
#else
#include "nav2_util/node_utils.hpp"
namespace pb_nav2_compat
{
using nav2_util::declare_parameter_if_not_declared;
}
#endif

#endif  // PB_NAV2_PLUGINS__NAV2_COMPAT_HPP_
