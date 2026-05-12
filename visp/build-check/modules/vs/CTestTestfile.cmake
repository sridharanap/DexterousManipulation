# CMake generated Testfile for 
# Source directory: /home/deepak/visp/modules/vs
# Build directory: /home/deepak/visp/build-check/modules/vs
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(catchVisualServoing "catchVisualServoing" "--no-display")
set_tests_properties(catchVisualServoing PROPERTIES  _BACKTRACE_TRIPLES "/home/deepak/visp/cmake/VISPModule.cmake;1059;add_test;/home/deepak/visp/modules/vs/CMakeLists.txt;56;vp_add_tests;/home/deepak/visp/modules/vs/CMakeLists.txt;0;")
add_test(testFeature "testFeature" "-c" "-d")
set_tests_properties(testFeature PROPERTIES  _BACKTRACE_TRIPLES "/home/deepak/visp/cmake/VISPModule.cmake;1061;add_test;/home/deepak/visp/modules/vs/CMakeLists.txt;56;vp_add_tests;/home/deepak/visp/modules/vs/CMakeLists.txt;0;")
add_test(testFeatureMoment "testFeatureMoment" "-c" "-d")
set_tests_properties(testFeatureMoment PROPERTIES  _BACKTRACE_TRIPLES "/home/deepak/visp/cmake/VISPModule.cmake;1061;add_test;/home/deepak/visp/modules/vs/CMakeLists.txt;56;vp_add_tests;/home/deepak/visp/modules/vs/CMakeLists.txt;0;")
add_test(testFeatureSegment "testFeatureSegment" "-c" "-d")
set_tests_properties(testFeatureSegment PROPERTIES  _BACKTRACE_TRIPLES "/home/deepak/visp/cmake/VISPModule.cmake;1061;add_test;/home/deepak/visp/modules/vs/CMakeLists.txt;56;vp_add_tests;/home/deepak/visp/modules/vs/CMakeLists.txt;0;")
