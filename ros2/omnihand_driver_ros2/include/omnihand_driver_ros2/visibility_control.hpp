#ifndef OMNIHAND_DRIVER_ROS2__VISIBILITY_CONTROL_HPP_
#define OMNIHAND_DRIVER_ROS2__VISIBILITY_CONTROL_HPP_

#if defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define OMNIHAND_DRIVER_ROS2_EXPORT __attribute__ ((dllexport))
    #define OMNIHAND_DRIVER_ROS2_IMPORT __attribute__ ((dllimport))
  #else
    #define OMNIHAND_DRIVER_ROS2_EXPORT __declspec(dllexport)
    #define OMNIHAND_DRIVER_ROS2_IMPORT __declspec(dllimport)
  #endif
  #ifdef OMNIHAND_DRIVER_ROS2_BUILDING_DLL
    #define OMNIHAND_DRIVER_ROS2_PUBLIC OMNIHAND_DRIVER_ROS2_EXPORT
  #else
    #define OMNIHAND_DRIVER_ROS2_PUBLIC OMNIHAND_DRIVER_ROS2_IMPORT
  #endif
  #define OMNIHAND_DRIVER_ROS2_PUBLIC_TYPE OMNIHAND_DRIVER_ROS2_PUBLIC
  #define OMNIHAND_DRIVER_ROS2_LOCAL
#else
  #define OMNIHAND_DRIVER_ROS2_EXPORT __attribute__ ((visibility("default")))
  #define OMNIHAND_DRIVER_ROS2_IMPORT
  #if __GNUC__ >= 4
    #define OMNIHAND_DRIVER_ROS2_PUBLIC __attribute__ ((visibility("default")))
    #define OMNIHAND_DRIVER_ROS2_LOCAL  __attribute__ ((visibility("hidden")))
  #else
    #define OMNIHAND_DRIVER_ROS2_PUBLIC
    #define OMNIHAND_DRIVER_ROS2_LOCAL
  #endif
  #define OMNIHAND_DRIVER_ROS2_PUBLIC_TYPE
#endif

#endif  // OMNIHAND_DRIVER_ROS2__VISIBILITY_CONTROL_HPP_
