#
# CMakeLists.txt
#
# Copyright (c) 2024 Mateusz Stadnik <matgla@live.com>
#
# Distributed under the terms of the MIT License.
#

add_executable(events_test)

target_sources(events_test PRIVATE test.cpp)
target_link_libraries(events_test PRIVATE piosim)

add_test(NAME events_test COMMAND events_test)
# Windows looks up the piosim DLL on PATH
set_tests_properties(events_test PROPERTIES
  ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:piosim>")
