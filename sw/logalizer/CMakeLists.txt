cmake_minimum_required(VERSION 3.16)
project(PaparazziPlay LANGUAGES CXX)

find_package(Qt6 6.5 QUIET COMPONENTS Core Gui Widgets Xml Network)
if(NOT Qt6_FOUND)
    message(FATAL_ERROR "play needs Qt >= 6.5 (Core, Gui, Widgets, Xml, Network). ${Qt6_NOT_FOUND_MESSAGE}")
endif()

set(PAPARAZZI_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")
# Only fetch IvyQt once we know the installed Qt can build this player.
if(NOT EXISTS "${PAPARAZZI_ROOT}/sw/ext/ivy-qt/CMakeLists.txt")
    execute_process(
        COMMAND git submodule update --init -- sw/ext/ivy-qt
        WORKING_DIRECTORY "${PAPARAZZI_ROOT}"
        RESULT_VARIABLE ivy_result
    )
    if(NOT ivy_result STREQUAL "0")
        message(FATAL_ERROR "Could not initialize IvyQt: ${ivy_result}")
    endif()
endif()
add_subdirectory(../ext/ivy-qt ivyqt EXCLUDE_FROM_ALL)

execute_process(
    COMMAND "${PAPARAZZI_ROOT}/paparazzi_version"
    WORKING_DIRECTORY "${PAPARAZZI_ROOT}"
    RESULT_VARIABLE version_result
    OUTPUT_VARIABLE version_desc
    OUTPUT_STRIP_TRAILING_WHITESPACE
)
if(NOT version_result STREQUAL "0")
    message(FATAL_ERROR "Could not read the Paparazzi version: ${version_result}")
endif()

add_executable(play play.cpp play.qrc)
target_compile_features(play PRIVATE cxx_std_17)
target_compile_definitions(play PRIVATE "GIT_DESC=${version_desc}")
target_link_libraries(play PRIVATE Qt6::Core Qt6::Gui Qt6::Widgets Qt6::Xml Qt6::Network IvyQt)
set_target_properties(play PROPERTIES
    AUTOMOC ON
    AUTORCC ON
    RUNTIME_OUTPUT_DIRECTORY_RELEASE "${CMAKE_CURRENT_BINARY_DIR}/bin"
)
