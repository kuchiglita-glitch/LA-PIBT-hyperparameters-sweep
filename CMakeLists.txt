cmake_minimum_required(VERSION 3.16)
project(la_mapf CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif ()

set(CMAKE_CXX_FLAGS_RELEASE "-O2 -DNDEBUG")
# Debug намеренно держит ASSERT включёнными: в LA ошибку в работе с
# футпринтами проще всего поймать именно внутренними проверками.
set(CMAKE_CXX_FLAGS_DEBUG "-O0 -g -fsanitize=address,undefined")

add_library(la_mapf_core
        utils/assert.cpp
        utils/randomizer.cpp

        environment/action.cpp
        environment/map.cpp
        environment/grid.cpp
        environment/state.cpp
        environment/kinematics.cpp
        environment/collision.cpp
        environment/graph.cpp
        environment/guidance.cpp
        environment/heuristic_matrix.cpp
        environment/robot.cpp
        environment/instance.cpp
        environment/scenario.cpp
        environment/world.cpp

        algorithms/common/operations.cpp
        algorithms/common/reservation.cpp
        algorithms/common/step_context.cpp
        algorithms/common/inherit.cpp
        algorithms/pibt/pibt.cpp
        algorithms/epibt/epibt.cpp
        algorithms/sqm/sqm.cpp
        algorithms/md_pibt/agent_queue.cpp
        algorithms/md_pibt/dependency.cpp
        algorithms/md_pibt/md_pibt.cpp
        algorithms/hetpibt/hetpibt.cpp
        algorithms/pp/pp.cpp

        metrics/base.cpp
        metrics/metrics.cpp

        benchmarks/generator.cpp
        benchmarks/loader.cpp

        runner/config.cpp
        runner/planner_spec.cpp
        runner/registry.cpp
        runner/executor.cpp
        runner/io.cpp
        runner/experiment.cpp
)

target_include_directories(la_mapf_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_options(la_mapf_core PRIVATE -Wall -Wextra -Wno-unused-parameter)

find_package(Threads REQUIRED)
target_link_libraries(la_mapf_core PUBLIC Threads::Threads)

# ---- исполняемые файлы ----
foreach (script_name run_one gen_bench)
    add_executable(${script_name} scripts/${script_name}.cpp)
    target_link_libraries(${script_name} PRIVATE la_mapf_core)
    target_compile_options(${script_name} PRIVATE -Wall -Wextra)
endforeach ()

# ---- тесты ----
enable_testing()

foreach (test_name test_baselines test_boost_order test_collision test_erosion test_guidance test_kinematics test_priority test_smoke test_theory test_three_agents test_two_agents test_wall_push test_yield)
    if (EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tests/${test_name}.cpp)
        add_executable(${test_name} tests/${test_name}.cpp)
        target_link_libraries(${test_name} PRIVATE la_mapf_core)
        # -UNDEBUG, даже в Release: тесты проверяют утверждения через assert(),
        # а под -DNDEBUG assert -- пустое место, и Release-сборка тестов
        # проверяла бы только то, что ничего не падает. Библиотека при этом
        # остаётся собранной с NDEBUG, то есть тестируется та же сборка,
        # которой считают эксперименты.
        target_compile_options(${test_name} PRIVATE -UNDEBUG -Wall -Wextra)
        add_test(NAME ${test_name} COMMAND ${test_name})
    endif ()
endforeach ()
