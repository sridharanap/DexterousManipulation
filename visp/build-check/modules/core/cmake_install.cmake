# Install script for directory: /home/deepak/visp/modules/core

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

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3" TYPE FILE FILES "/home/deepak/visp/build-check/include/visp3/visp_core.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "libs" OR NOT CMAKE_INSTALL_COMPONENT)
  foreach(file
      "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/libvisp_core.so.3.7.1"
      "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/libvisp_core.so.3.7"
      )
    if(EXISTS "${file}" AND
       NOT IS_SYMLINK "${file}")
      file(RPATH_CHECK
           FILE "${file}"
           RPATH "/usr/local/lib")
    endif()
  endforeach()
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib" TYPE SHARED_LIBRARY OPTIONAL FILES
    "/home/deepak/visp/build-check/lib/libvisp_core.so.3.7.1"
    "/home/deepak/visp/build-check/lib/libvisp_core.so.3.7"
    )
  foreach(file
      "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/libvisp_core.so.3.7.1"
      "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/libvisp_core.so.3.7"
      )
    if(EXISTS "${file}" AND
       NOT IS_SYMLINK "${file}")
      file(RPATH_CHANGE
           FILE "${file}"
           OLD_RPATH "::::::::::::::"
           NEW_RPATH "/usr/local/lib")
      if(CMAKE_INSTALL_DO_STRIP)
        execute_process(COMMAND "/usr/bin/strip" "${file}")
      endif()
    endif()
  endforeach()
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "libs" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib" TYPE SHARED_LIBRARY OPTIONAL FILES "/home/deepak/visp/build-check/lib/libvisp_core.so")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpArray2D.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpBSpline.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpCPUFeatures.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpCameraParameters.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpCannyEdgeDetection.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpCircle.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpClient.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpColVector.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpColor.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpColorDepthConversion.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpColorGetter.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpColormap.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpConvert.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpCylinder.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpDebug.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpDisplay.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpDisplayException.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpEigenConversion.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpEndian.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpException.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpExponentialMap.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpFeatureDisplay.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpFont.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpForceTwistMatrix.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpForwardProjection.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpFrameGrabber.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpFrameGrabberException.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpGEMM.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpGaussRand.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpGaussianFilter.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpHSV.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpHinkley.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpHistogram.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpHistogramPeak.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpHistogramValey.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpHomogeneousMatrix.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpImage.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpImageCircle.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpImageConvert.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpImageDraw.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpImageException.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpImageFilter.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpImageMorphology.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpImagePoint.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpImageTools.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpImageTools_warp.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpImage_getters.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpImage_lut.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpImage_operators.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpIoException.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpIoTools.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpJsonParsing.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpKalmanFilter.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpLinProg.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpLine.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpLinearKalmanFilterInstantiation.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpList.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMath.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMatrix.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMatrixException.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMeterPixelConversion.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMoment.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMomentAlpha.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMomentArea.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMomentAreaNormalized.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMomentBasic.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMomentCInvariant.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMomentCentered.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMomentCommon.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMomentDatabase.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMomentGravityCenter.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMomentGravityCenterNormalized.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMomentObject.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMouseButton.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMunkres.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpMutex.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpNetwork.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpNoise.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpNullptrEmulated.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpParticleFilter.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpPixelMeterConversion.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpPlane.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpPoint.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpPolygon.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpPolygon3D.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpPoseVector.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpQuadProg.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpQuaternionVector.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpRGBa.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpRGBf.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpRansac.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpRect.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpRectOriented.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpRequest.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpRobust.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpRotationMatrix.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpRotationVector.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpRowVector.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpRxyzVector.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpRzyxVector.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpRzyzVector.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpScale.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpSerial.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpServer.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpSphere.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpStatisticalTestAbstract.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpStatisticalTestEWMA.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpStatisticalTestHinkley.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpStatisticalTestMeanAdjustedCUSUM.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpStatisticalTestShewhart.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpStatisticalTestSigma.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpSubColVector.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpSubMatrix.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpSubRowVector.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpThetaUVector.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpThread.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpTime.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpTracker.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpTrackingException.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpTranslationVector.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpTriangle.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpUDPClient.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpUDPServer.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpUKSigmaDrawerAbstract.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpUKSigmaDrawerMerwe.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpUniRand.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpUnscentedKalman.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpVelocityTwistMatrix.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpXmlParser.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpXmlParserCamera.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpXmlParserHomogeneousMatrix.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/modules/core/include/visp3/core/vpXmlParserRectOriented.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3/core" TYPE FILE OPTIONAL FILES "/home/deepak/visp/build-check/include/visp3/core/vpConfig.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "dev" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/visp3" TYPE FILE OPTIONAL FILES "/home/deepak/visp/build-check/include/visp3/visp_modules.h")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/visp-3.7.1/data/font" TYPE FILE PERMISSIONS OWNER_READ GROUP_READ WORLD_READ OWNER_WRITE FILES "/home/deepak/visp/modules/core/src/image/private/Rubik-Regular.ttf")
endif()

