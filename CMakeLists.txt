cmake_minimum_required(VERSION 3.20)
project(poyasimu_track LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(OPENVR_SDK "" CACHE PATH "Valve OpenVR SDK directory")
find_package(Threads REQUIRED)
find_path(OPENVR_INCLUDE openvr.h HINTS "${OPENVR_SDK}/headers" PATH_SUFFIXES openvr REQUIRED)

if(WIN32)
    find_library(OPENVR_API openvr_api HINTS "${OPENVR_SDK}/lib/win64" REQUIRED)
    find_file(OPENVR_DLL openvr_api.dll HINTS "${OPENVR_SDK}/bin/win64" REQUIRED)
    set(POYA_STEAMVR_ARCH "win64")
else()
    find_library(OPENVR_API openvr_api HINTS "${OPENVR_SDK}/lib/linux64" REQUIRED)
    set(POYA_STEAMVR_ARCH "linux64")
    find_path(OPENXR_INCLUDE openxr/openxr.h)
    find_library(OPENXR_LOADER openxr_loader)
endif()

if(MSVC)
    add_compile_options(/utf-8 /Zc:__cplusplus)
    add_compile_definitions(_CRT_SECURE_NO_WARNINGS NOMINMAX WIN32_LEAN_AND_MEAN)
endif()

add_library(solver STATIC src/solver.cpp)
target_include_directories(solver PUBLIC src)

set(GENERATED_UI_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
set(GENERATED_UI_HEADER "${GENERATED_UI_DIR}/embedded_ui.hpp")
add_custom_command(
    OUTPUT "${GENERATED_UI_HEADER}"
    COMMAND "${CMAKE_COMMAND}"
        "-DINDEX_HTML=${CMAKE_CURRENT_SOURCE_DIR}/ui/index.html"
        "-DSTYLE_CSS=${CMAKE_CURRENT_SOURCE_DIR}/ui/style.css"
        "-DAPP_JS=${CMAKE_CURRENT_SOURCE_DIR}/ui/app.js"
        "-DOUT_FILE=${GENERATED_UI_HEADER}"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_ui.cmake"
    DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/ui/index.html"
        "${CMAKE_CURRENT_SOURCE_DIR}/ui/style.css"
        "${CMAKE_CURRENT_SOURCE_DIR}/ui/app.js"
        "${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_ui.cmake"
    COMMENT "Embedding desktop UI assets"
    VERBATIM
)

add_library(poyasimu_support STATIC
    src/json.cpp
    src/settings.cpp
    src/trigger_cal.cpp
    src/vrchat_log.cpp
    src/osc.cpp
    src/telemetry.cpp
    src/simulator.cpp
    src/ui_server.cpp
    "${GENERATED_UI_HEADER}"
)
target_include_directories(poyasimu_support PUBLIC src PRIVATE "${GENERATED_UI_DIR}")
target_link_libraries(poyasimu_support PUBLIC solver Threads::Threads)
if(WIN32)
    target_link_libraries(poyasimu_support PUBLIC ws2_32 shell32)
endif()

add_executable(poyasimu-track src/app.cpp src/overlay.cpp src/openxr_runtime.cpp)
target_include_directories(poyasimu-track PRIVATE "${OPENVR_INCLUDE}")
target_link_libraries(poyasimu-track PRIVATE poyasimu_support "${OPENVR_API}")
if(NOT WIN32 AND OPENXR_INCLUDE AND OPENXR_LOADER)
    message(STATUS "OpenXR loader found: enabling Monado/WiVRn headless OpenXR + VRChat OSC backend")
    target_compile_definitions(poyasimu-track PRIVATE POYASIMU_HAVE_OPENXR=1)
    target_include_directories(poyasimu-track PRIVATE "${OPENXR_INCLUDE}")
    target_link_libraries(poyasimu-track PRIVATE "${OPENXR_LOADER}")
else()
    message(STATUS "Building OpenVR (SteamVR) backend")
endif()

if(WIN32)
    add_custom_command(TARGET poyasimu-track POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${OPENVR_DLL}" "$<TARGET_FILE_DIR:poyasimu-track>"
        COMMENT "Copying openvr_api.dll next to poyasimu-track.exe"
    )
else()
    set_target_properties(poyasimu-track PROPERTIES INSTALL_RPATH "$ORIGIN/../lib")
endif()

add_library(driver_poyasimu SHARED src/driver.cpp)
target_include_directories(driver_poyasimu PRIVATE "${OPENVR_INCLUDE}")
if(WIN32)
    target_link_libraries(driver_poyasimu PRIVATE ws2_32)
    set_target_properties(driver_poyasimu PROPERTIES
        PREFIX ""
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/steamvr/bin/${POYA_STEAMVR_ARCH}"
        RUNTIME_OUTPUT_DIRECTORY_DEBUG "${CMAKE_BINARY_DIR}/steamvr/bin/${POYA_STEAMVR_ARCH}"
        RUNTIME_OUTPUT_DIRECTORY_RELEASE "${CMAKE_BINARY_DIR}/steamvr/bin/${POYA_STEAMVR_ARCH}"
        RUNTIME_OUTPUT_DIRECTORY_RELWITHDEBINFO "${CMAKE_BINARY_DIR}/steamvr/bin/${POYA_STEAMVR_ARCH}"
        RUNTIME_OUTPUT_DIRECTORY_MINSIZEREL "${CMAKE_BINARY_DIR}/steamvr/bin/${POYA_STEAMVR_ARCH}"
    )
else()
    set_target_properties(driver_poyasimu PROPERTIES
        PREFIX ""
        CXX_VISIBILITY_PRESET hidden
        LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/steamvr/bin/${POYA_STEAMVR_ARCH}"
    )
endif()

configure_file(steamvr/driver.vrdrivermanifest steamvr/driver.vrdrivermanifest COPYONLY)
install(TARGETS poyasimu-track DESTINATION bin)
if(WIN32)
    install(FILES "${OPENVR_DLL}" DESTINATION bin)
    install(TARGETS driver_poyasimu RUNTIME DESTINATION "share/poyasimu-track/steamvr/bin/${POYA_STEAMVR_ARCH}")
else()
    install(FILES "${OPENVR_API}" DESTINATION lib)
    install(TARGETS driver_poyasimu LIBRARY DESTINATION "share/poyasimu-track/steamvr/bin/${POYA_STEAMVR_ARCH}")
endif()
if(EXISTS "${OPENVR_SDK}/LICENSE")
    install(FILES "${OPENVR_SDK}/LICENSE" DESTINATION share/poyasimu-track RENAME OPENVR-LICENSE)
endif()
install(FILES steamvr/driver.vrdrivermanifest DESTINATION share/poyasimu-track/steamvr)

include(CTest)
if(BUILD_TESTING)
    add_executable(pose-replay tests/replay.cpp)
    target_link_libraries(pose-replay PRIVATE solver)
    add_test(NAME pose-replay COMMAND pose-replay)

    add_executable(seated-alignment tests/alignment.cpp)
    target_link_libraries(seated-alignment PRIVATE solver)
    add_test(NAME seated-alignment COMMAND seated-alignment)

    add_executable(overlay-stream tests/overlay.cpp src/overlay.cpp)
    target_include_directories(overlay-stream PRIVATE src)
    if(WIN32)
        target_link_libraries(overlay-stream PRIVATE ws2_32)
    endif()
    add_test(NAME overlay-stream COMMAND overlay-stream)

    add_executable(driver-connection tests/driver.cpp)
    target_include_directories(driver-connection PRIVATE src "${OPENVR_INCLUDE}")
    if(WIN32)
        target_link_libraries(driver-connection PRIVATE ws2_32)
    else()
        target_link_libraries(driver-connection PRIVATE ${CMAKE_DL_LIBS})
    endif()
    add_test(NAME driver-connection COMMAND driver-connection $<TARGET_FILE:driver_poyasimu>)

    add_executable(settings-schema tests/settings.cpp)
    target_link_libraries(settings-schema PRIVATE poyasimu_support)
    add_test(NAME settings-schema COMMAND settings-schema)

    add_executable(simulator-replay tests/simulator.cpp)
    target_link_libraries(simulator-replay PRIVATE poyasimu_support)
    add_test(NAME simulator-replay COMMAND simulator-replay)

    add_executable(telemetry-ui tests/telemetry_ui.cpp)
    target_link_libraries(telemetry-ui PRIVATE poyasimu_support)
    add_test(NAME telemetry-ui COMMAND telemetry-ui)

    add_executable(trigger-calibration tests/trigger_calibration.cpp)
    target_link_libraries(trigger-calibration PRIVATE poyasimu_support)
    add_test(NAME trigger-calibration COMMAND trigger-calibration)

    add_executable(osc-transport tests/osc.cpp)
    target_link_libraries(osc-transport PRIVATE poyasimu_support)
    add_test(NAME osc-transport COMMAND osc-transport)
endif()
