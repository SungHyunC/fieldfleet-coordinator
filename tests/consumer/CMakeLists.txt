cmake_minimum_required(VERSION 3.21)
project(FieldFleetCoordinatorConsumer LANGUAGES CXX)

enable_testing()
add_subdirectory(../.. fieldfleet-coordinator)

if(TARGET fieldfleet_coordinator_tests OR TARGET fieldfleet_coordinator_example)
    message(FATAL_ERROR "The coordinator tests and example must default to off in a parent project")
endif()

add_executable(fieldfleet_coordinator_consumer ../../examples/survey.cpp)
target_link_libraries(fieldfleet_coordinator_consumer PRIVATE fieldfleet::coordinator)
add_test(NAME fieldfleet_coordinator_parent_project COMMAND fieldfleet_coordinator_consumer)
