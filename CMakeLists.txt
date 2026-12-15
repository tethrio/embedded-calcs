cmake_minimum_required(VERSION 3.16)
project(embedded_calcs C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_library(ecalc src/ecalc.c)
target_include_directories(ecalc PUBLIC include)
target_compile_options(ecalc PRIVATE -Wall -Wextra -Werror)
target_link_libraries(ecalc PUBLIC m)

add_executable(ecalc_cli tools/ecalc_cli.c)
set_target_properties(ecalc_cli PROPERTIES OUTPUT_NAME ecalc)
target_compile_options(ecalc_cli PRIVATE -Wall -Wextra -Werror)
target_link_libraries(ecalc_cli PRIVATE ecalc)

enable_testing()
add_executable(test_ecalc tests/test_ecalc.c)
target_compile_options(test_ecalc PRIVATE -Wall -Wextra -Werror)
target_link_libraries(test_ecalc PRIVATE ecalc)
add_test(NAME test_ecalc COMMAND test_ecalc)
