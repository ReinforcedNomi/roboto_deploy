AUX_SOURCE_DIRECTORY(. SOURCE_LIST_UTILS)
add_library(utils
        SHARED
        ${SOURCE_LIST_UTILS}
)
target_include_directories(utils PUBLIC ./ ${CNPY_INCLUDE_DIR})
target_link_libraries(utils PUBLIC ${PUBLIC_DEPENDENCIES})
set_target_properties(utils PROPERTIES
    BUILD_WITH_INSTALL_RPATH TRUE
    INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib"
)
install(TARGETS utils
  LIBRARY DESTINATION lib
)