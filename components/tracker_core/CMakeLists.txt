set(CORE_SRCS
    "src/tracker_controller.cpp"
    "src/regulator.cpp"
 
)
if(ESP_PLATFORM)
    idf_component_register(
        SRCS ${CORE_SRCS}
        INCLUDE_DIRS "include"
    )
else()
    add_library(tracker_core STATIC ${CORE_SRCS})
    target_include_directories(tracker_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_compile_features(tracker_core PUBLIC cxx_std_17)
endif()