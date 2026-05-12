# CMake generated Testfile for 
# Source directory: /home/deepak/visp/modules/tracker/me
# Build directory: /home/deepak/visp/build-check/modules/me
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(catchJsonMe "catchJsonMe" "--no-display")
set_tests_properties(catchJsonMe PROPERTIES  _BACKTRACE_TRIPLES "/home/deepak/visp/cmake/VISPModule.cmake;1059;add_test;/home/deepak/visp/modules/tracker/me/CMakeLists.txt;59;vp_add_tests;/home/deepak/visp/modules/tracker/me/CMakeLists.txt;0;")
add_test(testNurbs "testNurbs" "-c" "-d")
set_tests_properties(testNurbs PROPERTIES  _BACKTRACE_TRIPLES "/home/deepak/visp/cmake/VISPModule.cmake;1061;add_test;/home/deepak/visp/modules/tracker/me/CMakeLists.txt;59;vp_add_tests;/home/deepak/visp/modules/tracker/me/CMakeLists.txt;0;")
