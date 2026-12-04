add_library(result INTERFACE)
add_library(result::result ALIAS result)

target_compile_features(result INTERFACE cxx_std_23)
target_include_directories(result INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")
