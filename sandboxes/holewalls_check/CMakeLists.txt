# SlipperSlopper: command-line check of the hole-walls code (not shipped).
add_executable(holewalls_check holewalls_check.cpp)
target_link_libraries(holewalls_check libslic3r)
if (WIN32)
    prusaslicer_copy_dlls(holewalls_check)
endif()
