cmake_minimum_required(VERSION 3.20)
project(vaile-sim VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)

set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_GAMES OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    raylib
    GIT_REPOSITORY https://github.com/raysan5/raylib.git
    GIT_TAG 5.5
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(raylib)

set(MINIAUDIO_PATH "${CMAKE_CURRENT_SOURCE_DIR}/external/miniaudio.h")
if(NOT EXISTS "${MINIAUDIO_PATH}")
    file(MAKE_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/external")
    message(STATUS "Downloading miniaudio.h...")
    file(DOWNLOAD
        "https://raw.githubusercontent.com/mackron/miniaudio/master/miniaudio.h"
        "${MINIAUDIO_PATH}"
        STATUS DOWNLOAD_STATUS
        TLS_VERIFY ON
    )
    list(GET DOWNLOAD_STATUS 0 STATUS_CODE)
    if(NOT STATUS_CODE EQUAL 0)
        message(FATAL_ERROR "Failed to download miniaudio.h: ${DOWNLOAD_STATUS}")
    endif()
endif()

add_executable(vaile-sim WIN32 src/main.cpp)
target_compile_options(vaile-sim PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/O2 /fp:fast>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-O3>
)
target_include_directories(vaile-sim PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_SOURCE_DIR}/external"
)
target_link_libraries(vaile-sim PRIVATE raylib)

if(WIN32)
    target_sources(vaile-sim PRIVATE src/vaile_sim.rc src/win_res.cpp)
    target_link_libraries(vaile-sim PRIVATE winmm ole32 shell32)
    set_target_properties(vaile-sim PROPERTIES LINK_FLAGS "/ENTRY:mainCRTStartup")

    set(VAILE_SIM_EXE_PATH "${CMAKE_CURRENT_BINARY_DIR}/Release/vaile-sim.exe")
    configure_file(
        "${CMAKE_CURRENT_SOURCE_DIR}/tools/installer/installer.rc.in"
        "${CMAKE_CURRENT_BINARY_DIR}/installer.rc"
        @ONLY
    )

    add_executable(installer WIN32
        tools/installer/installer_main.cpp
        tools/installer/win_install.cpp
        "${CMAKE_CURRENT_BINARY_DIR}/installer.rc"
    )
    add_dependencies(installer vaile-sim)
    target_compile_options(installer PRIVATE
        $<$<CXX_COMPILER_ID:MSVC>:/O2>
        $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-O3>
    )
    target_include_directories(installer PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/tools/installer"
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
    )
    target_link_libraries(installer PRIVATE raylib winmm ole32 shell32 uuid)
    set_target_properties(installer PROPERTIES LINK_FLAGS "/ENTRY:mainCRTStartup")
    add_custom_command(TARGET installer POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE:installer>"
            "${CMAKE_CURRENT_SOURCE_DIR}/installer.exe"
    )
endif()
