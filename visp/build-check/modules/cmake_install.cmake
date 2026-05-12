# Install script for directory: /home/deepak/visp/modules

# Set the install prefix
if(NOT DEFINED CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX "/usr/local")
endif()
string(REGEX REPLACE "/$" "" CMAKE_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")

# Set the install configuration name.
if(NOT DEFINED CMAKE_INSTALL_CONFIG_NAME)
  if(BUILD_TYPE)
    string(REGEX REPLACE "^[^A-Za-z0-9_]+" ""
           CMAKE_INSTALL_CONFIG_NAME "${BUILD_TYPE}")
  else()
    set(CMAKE_INSTALL_CONFIG_NAME "Release")
  endif()
  message(STATUS "Install configuration: \"${CMAKE_INSTALL_CONFIG_NAME}\"")
endif()

# Set the component getting installed.
if(NOT CMAKE_INSTALL_COMPONENT)
  if(COMPONENT)
    message(STATUS "Install component: \"${COMPONENT}\"")
    set(CMAKE_INSTALL_COMPONENT "${COMPONENT}")
  else()
    set(CMAKE_INSTALL_COMPONENT)
  endif()
endif()

# Install shared libraries without execute permission?
if(NOT DEFINED CMAKE_INSTALL_SO_NO_EXE)
  set(CMAKE_INSTALL_SO_NO_EXE "1")
endif()

# Is this installation the result of a crosscompile?
if(NOT DEFINED CMAKE_CROSSCOMPILING)
  set(CMAKE_CROSSCOMPILING "FALSE")
endif()

# Set default install directory permissions.
if(NOT DEFINED CMAKE_OBJDUMP)
  set(CMAKE_OBJDUMP "/usr/bin/objdump")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for each subdirectory.
  include("/home/deepak/visp/build-check/modules/ar/.ar/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/core/.core/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/detection/.detection/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/gui/.gui/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/imgproc/.imgproc/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/io/.io/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/java/.java/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/python/.python/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/robot/.robot/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/sensor/.sensor/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/blob/.blob/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/dnn/.dnn/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/klt/.klt/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/mbt/.mbt/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/me/.me/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/rbt/.rbt/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/tt/.tt/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/tt_mi/.tt_mi/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/vision/.vision/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/visual_features/.visual_features/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/vs/.vs/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/core/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/dnn_tracker/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/gui/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/imgproc/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/io/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/java_bindings_generator/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/klt/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/me/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/sensor/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/ar/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/blob/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/robot/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/visual_features/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/vs/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/vision/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/detection/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/mbt/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/tt/cmake_install.cmake")
  include("/home/deepak/visp/build-check/modules/tt_mi/cmake_install.cmake")

endif()

