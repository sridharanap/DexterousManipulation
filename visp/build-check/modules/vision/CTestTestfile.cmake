# CMake generated Testfile for 
# Source directory: /home/deepak/visp/modules/vision
# Build directory: /home/deepak/visp/build-check/modules/vision
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(catchCalibHandEye "catchCalibHandEye" "--no-display")
set_tests_properties(catchCalibHandEye PROPERTIES  _BACKTRACE_TRIPLES "/home/deepak/visp/cmake/VISPModule.cmake;1059;add_test;/home/deepak/visp/modules/vision/CMakeLists.txt;178;vp_add_tests;/home/deepak/visp/modules/vision/CMakeLists.txt;0;")
add_test(testDisplacement "testDisplacement" "-c" "-d")
set_tests_properties(testDisplacement PROPERTIES  _BACKTRACE_TRIPLES "/home/deepak/visp/cmake/VISPModule.cmake;1061;add_test;/home/deepak/visp/modules/vision/CMakeLists.txt;178;vp_add_tests;/home/deepak/visp/modules/vision/CMakeLists.txt;0;")
add_test(testFindMatch "testFindMatch" "-c" "-d")
set_tests_properties(testFindMatch PROPERTIES  _BACKTRACE_TRIPLES "/home/deepak/visp/cmake/VISPModule.cmake;1061;add_test;/home/deepak/visp/modules/vision/CMakeLists.txt;178;vp_add_tests;/home/deepak/visp/modules/vision/CMakeLists.txt;0;")
add_test(testPose "testPose" "-c" "-d")
set_tests_properties(testPose PROPERTIES  _BACKTRACE_TRIPLES "/home/deepak/visp/cmake/VISPModule.cmake;1061;add_test;/home/deepak/visp/modules/vision/CMakeLists.txt;178;vp_add_tests;/home/deepak/visp/modules/vision/CMakeLists.txt;0;")
add_test(testPoseFeatures "testPoseFeatures" "-c" "-d")
set_tests_properties(testPoseFeatures PROPERTIES  _BACKTRACE_TRIPLES "/home/deepak/visp/cmake/VISPModule.cmake;1061;add_test;/home/deepak/visp/modules/vision/CMakeLists.txt;178;vp_add_tests;/home/deepak/visp/modules/vision/CMakeLists.txt;0;")
add_test(testPoseRansac "testPoseRansac" "-c" "-d")
set_tests_properties(testPoseRansac PROPERTIES  _BACKTRACE_TRIPLES "/home/deepak/visp/cmake/VISPModule.cmake;1061;add_test;/home/deepak/visp/modules/vision/CMakeLists.txt;178;vp_add_tests;/home/deepak/visp/modules/vision/CMakeLists.txt;0;")
