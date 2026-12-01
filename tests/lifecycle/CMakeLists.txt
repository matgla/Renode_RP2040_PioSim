#
# CMakeLists.txt
#
# Copyright (c) 2024 Mateusz Stadnik <matgla@live.com>
#
# Distributed under the terms of the MIT License.
#

add_executable(lifecycle_test)

target_sources(lifecycle_test PRIVATE test.cpp)
target_link_libraries(lifecycle_test PRIVATE piosim)

add_test(NAME lifecycle_test COMMAND lifecycle_test)
# Windows looks up the piosim DLL on PATH
set_tests_properties(lifecycle_test PROPERTIES
  ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:piosim>")
