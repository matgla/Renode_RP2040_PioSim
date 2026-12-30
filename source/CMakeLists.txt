#
# CMakeLists.txt
#
# Copyright (c) 2024 Mateusz Stadnik <matgla@live.com>
#
# Distributed under the terms of the MIT License.
#

add_library(piosim SHARED)

target_sources(piosim
  PUBLIC
    opcode.hpp
    pio_renode_glue.hpp
    pio_statemachine.hpp
    pio.hpp
    fifo.hpp
  PRIVATE 
    pio_renode_glue.cpp
    pio_statemachine.cpp
    pio.cpp
)

target_include_directories(piosim 
  PUBLIC 
    ${PROJECT_SOURCE_DIR}
)

if (MINGW)
  # The runtime is linked statically (-static). Its functions must not be exported, a program with its own copy doesn't link then.
  # ALL would exclude also this library, CMake passes its objects in an archive
  target_link_options(piosim PRIVATE "-Wl,--exclude-libs,libgcc.a:libgcc_eh.a:libstdc++.a:libwinpthread.a:libpthread.a")
endif ()
