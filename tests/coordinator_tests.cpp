#include <fieldfleet/coordinator.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace {

namespace ff = fieldfleet::coordinator;

#define EXPECT(condition)                                                                 \
    do {                                                                                  \
        if (!(condition)) {                                                               \
            throw std::runtime_error(std::string("line ") + std::to_string(__LINE__) +      \
                                     ": " #condition);                                    \
        }                                                                                 \
    } while (false)

template <typename Error, typename Function>
bool throws(Function function) {
    try {
        function();
    } catch (const Error&) {
        return true;
    }
    return false;
}

ff::GridSpec survey_grid() {
    return {4, 2, 2.0, {10, 20, 3}, {{1, 0}, {2, 1}}};
}

void expect_coverage(const ff::SurveyCoordinator& survey, std::size_t expected_pending,
                     std::size_t expected_assigned, std::size_t expected_completed) {
    const auto coverage = survey.coverage();
    EXPECT(coverage.pending == expected_pending);
    EXPECT(coverage.assigned == expected_assigned);
    EXPECT(coverage.completed == expected_completed);
    EXPECT(coverage.total() == survey.tasks().size());

    std::vector<int> visits(survey.tasks().size());
    const auto pending = survey.pending_tasks();
    EXPECT(pending.size() == expected_pending && std::is_sorted(pending.begin(), pending.end()));
    for (const auto id : pending) {
        const auto state = survey.task_state(id);
        EXPECT(state.status == ff::TaskStatus::pending && !state.assignee);
        ++visits.at(static_cast<std::size_t>(id));
    }

    std::size_t assigned_count = 0;
    for (ff::DroneId drone = 0; drone < survey.drone_count(); ++drone) {
        const auto assigned = survey.assigned_tasks(drone);
        EXPECT(std::is_sorted(assigned.begin(), assigned.end()));
        EXPECT(survey.is_active(drone) || assigned.empty());
        assigned_count += assigned.size();
        for (const auto id : assigned) {
            const auto state = survey.task_state(id);
            EXPECT(state.status == ff::TaskStatus::assigned && state.assignee == drone);
            ++visits.at(static_cast<std::size_t>(id));
        }
    }
    EXPECT(assigned_count == expected_assigned);

    std::size_t completed_count = 0;
    for (const auto& task : survey.tasks()) {
        const auto state = survey.task_state(task.id);
        if (state.status == ff::TaskStatus::completed) {
            EXPECT(!state.assignee);
            ++completed_count;
            ++visits.at(static_cast<std::size_t>(task.id));
        }
    }
    EXPECT(completed_count == expected_completed);
    EXPECT(std::all_of(visits.begin(), visits.end(), [](int count) { return count == 1; }));
}

void test_grid() {
    auto grid = survey_grid();
    ff::SurveyCoordinator survey(grid, 3);
    EXPECT(survey.drone_count() == 3);
    expect_coverage(survey, 0, 6, 0);
    EXPECT((survey.assigned_tasks(0) == std::vector<ff::TaskId>{0, 3}));
    EXPECT((survey.assigned_tasks(1) == std::vector<ff::TaskId>{1, 4}));
    EXPECT((survey.assigned_tasks(2) == std::vector<ff::TaskId>{2, 5}));

    const std::vector<ff::Cell> expected_cells{{0, 0}, {2, 0}, {3, 0}, {0, 1}, {1, 1}, {3, 1}};
    std::reverse(grid.excluded_cells.begin(), grid.excluded_cells.end());
    grid.excluded_cells.push_back({1, 0});
    ff::SurveyCoordinator reordered(grid, 3);
    EXPECT(reordered.tasks().size() == expected_cells.size());
    for (std::size_t index = 0; index < expected_cells.size(); ++index) {
        const auto id = static_cast<ff::TaskId>(index);
        const auto& task = survey.task(id);
        const auto cell = expected_cells[index];
        EXPECT(&task == &survey.tasks()[index] && task.id == id);
        EXPECT(task.cell.column == cell.column && task.cell.row == cell.row);
        EXPECT(task.center_m.x == 11 + 2 * cell.column);
        EXPECT(task.center_m.y == 21 + 2 * cell.row && task.center_m.z == 3);
        EXPECT(reordered.task(id).cell.column == cell.column && reordered.task(id).cell.row == cell.row);
        EXPECT(reordered.task_state(id).assignee == survey.task_state(id).assignee);
    }

    ff::SurveyCoordinator no_drones(grid, 0);
    expect_coverage(no_drones, 6, 0, 0);
    EXPECT((no_drones.pending_tasks() == std::vector<ff::TaskId>{0, 1, 2, 3, 4, 5}));
    ff::SurveyCoordinator no_tasks({1, 1, 1, {}, {{0, 0}}}, 1);
    expect_coverage(no_tasks, 0, 0, 0);
    EXPECT(no_tasks.fail_drone(0));
    expect_coverage(no_tasks, 0, 0, 0);
}

void test_failures() {
    ff::SurveyCoordinator survey(survey_grid(), 3);
    const auto* stable_task = &survey.task(4);
    EXPECT(survey.complete_task(0, 1) == ff::CompletionResult::stale_assignment);
    EXPECT(survey.complete_task(1, 1) == ff::CompletionResult::completed);
    EXPECT(survey.complete_task(1, 1) == ff::CompletionResult::already_completed);
    expect_coverage(survey, 0, 5, 1);

    EXPECT(survey.fail_drone(1));
    EXPECT(!survey.is_active(1) && !survey.fail_drone(1));
    EXPECT((survey.assigned_tasks(0) == std::vector<ff::TaskId>{0, 3, 4}));
    EXPECT((survey.assigned_tasks(2) == std::vector<ff::TaskId>{2, 5}));
    EXPECT(survey.complete_task(1, 4) == ff::CompletionResult::stale_assignment);
    EXPECT(survey.complete_task(1, 1) == ff::CompletionResult::already_completed);
    expect_coverage(survey, 0, 5, 1);

    EXPECT(survey.fail_drone(0));
    EXPECT(survey.complete_task(0, 4) == ff::CompletionResult::stale_assignment);
    EXPECT((survey.assigned_tasks(2) == std::vector<ff::TaskId>{0, 2, 3, 4, 5}));
    EXPECT(&survey.task(4) == stable_task && stable_task->center_m.x == 13);
    EXPECT(survey.complete_task(2, 4) == ff::CompletionResult::completed);
    expect_coverage(survey, 0, 4, 2);

    EXPECT(survey.fail_drone(2));
    EXPECT(!survey.fail_drone(2) && !survey.fail_drone(0));
    EXPECT((survey.pending_tasks() == std::vector<ff::TaskId>{0, 2, 3, 5}));
    EXPECT(survey.complete_task(2, 5) == ff::CompletionResult::stale_assignment);
    expect_coverage(survey, 4, 0, 2);

    ff::SurveyCoordinator idle_survivor({2, 1, 1, {}, {}}, 4);
    EXPECT(idle_survivor.assigned_tasks(2).empty() && idle_survivor.assigned_tasks(3).empty());
    EXPECT(idle_survivor.fail_drone(0));
    EXPECT((idle_survivor.assigned_tasks(1) == std::vector<ff::TaskId>{1}));
    EXPECT((idle_survivor.assigned_tasks(2) == std::vector<ff::TaskId>{0}));
    EXPECT(idle_survivor.assigned_tasks(3).empty());
    expect_coverage(idle_survivor, 0, 2, 0);
}

void expect_pair(const ff::SeparationPair& pair, ff::DroneId a, ff::DroneId b, double distance) {
    EXPECT(pair.first == a && pair.second == b && pair.distance_m == distance);
}

void test_separation() {
    ff::SurveyCoordinator survey(survey_grid(), 3);
    const std::vector<ff::DronePosition> positions{{2, {0, 0, 5}}, {0, {0, 0, 0}}, {1, {3, 4, 0}}};
    const auto boundary = survey.check_separation(positions, 5);
    EXPECT(boundary.active_drones == 3 && boundary.sampled_active_drones == 3 && boundary.minimum);
    expect_pair(*boundary.minimum, 0, 1, 5);
    EXPECT(boundary.alerts.empty());

    const auto alerts = survey.check_separation(positions, 6);
    EXPECT(alerts.alerts.size() == 2);
    expect_pair(alerts.alerts[0], 0, 1, 5);
    expect_pair(alerts.alerts[1], 0, 2, 5);

    const auto partial = survey.check_separation({{2, {}}}, 5);
    EXPECT(partial.active_drones == 3 && partial.sampled_active_drones == 1);
    EXPECT(!partial.minimum && partial.alerts.empty());
    const auto empty = survey.check_separation({}, 5);
    EXPECT(empty.active_drones == 3 && empty.sampled_active_drones == 0);
    EXPECT(!empty.minimum && empty.alerts.empty());

    EXPECT(survey.fail_drone(0));
    const auto surviving = survey.check_separation(positions, 6);
    EXPECT(surviving.active_drones == 2 && surviving.sampled_active_drones == 2 && surviving.minimum);
    EXPECT(surviving.minimum->first == 1 && surviving.minimum->second == 2);
    EXPECT(std::abs(surviving.minimum->distance_m - std::sqrt(50.0)) < 1e-12);
    EXPECT(surviving.alerts.empty());

    const std::vector<ff::DronePosition> colocated{{1, {}}, {2, {}}, {0, {}}};
    const auto zero_threshold = survey.check_separation(colocated, 0);
    EXPECT(zero_threshold.minimum && zero_threshold.alerts.empty());
    expect_pair(*zero_threshold.minimum, 1, 2, 0);
    const auto positive_threshold = survey.check_separation(colocated, 0.5);
    EXPECT(positive_threshold.alerts.size() == 1);
    expect_pair(positive_threshold.alerts[0], 1, 2, 0);

    const auto large = survey.check_separation({{1, {}}, {2, {3e200, 4e200, 0}}}, 6e200);
    EXPECT(large.minimum && std::abs(large.minimum->distance_m / 5e200 - 1) < 1e-12);
    EXPECT(large.alerts.size() == 1);
    const double maximum = std::numeric_limits<double>::max();
    const auto overflow = survey.check_separation({{1, {-maximum, 0, 0}}, {2, {maximum, 0, 0}}}, maximum);
    EXPECT(overflow.minimum && std::isinf(overflow.minimum->distance_m) && overflow.alerts.empty());

    EXPECT(survey.fail_drone(1) && survey.fail_drone(2));
    const auto all_failed = survey.check_separation(positions, 6);
    EXPECT(all_failed.active_drones == 0 && all_failed.sampled_active_drones == 0);
    EXPECT(!all_failed.minimum && all_failed.alerts.empty());
}

void test_invalid_input() {
    constexpr auto nan = std::numeric_limits<double>::quiet_NaN();
    constexpr auto infinity = std::numeric_limits<double>::infinity();
    constexpr auto max_int = std::numeric_limits<int>::max();
    constexpr auto max_double = std::numeric_limits<double>::max();
    EXPECT(throws<std::invalid_argument>([] { ff::SurveyCoordinator(survey_grid(), -1); }));
    EXPECT(throws<std::invalid_argument>([] { ff::SurveyCoordinator({0, 1, 1, {}, {}}, 1); }));
    EXPECT(throws<std::invalid_argument>([] { ff::SurveyCoordinator({1, -1, 1, {}, {}}, 1); }));
    EXPECT(throws<std::invalid_argument>([&] { ff::SurveyCoordinator({max_int, 2, 1, {}, {}}, 1); }));
    EXPECT(throws<std::invalid_argument>([] { ff::SurveyCoordinator({1, 1, 0, {}, {}}, 1); }));
    EXPECT(throws<std::invalid_argument>([&] { ff::SurveyCoordinator({1, 1, nan, {}, {}}, 1); }));
    EXPECT(throws<std::invalid_argument>([&] {
        ff::SurveyCoordinator({1, 1, 1, {0, 0, infinity}, {}}, 1);
    }));
    EXPECT(throws<std::invalid_argument>([&] {
        ff::SurveyCoordinator({2, 1, max_double, {}, {}}, 1);
    }));
    EXPECT(throws<std::invalid_argument>([] { ff::SurveyCoordinator({4, 1, 1, {1e20, 0, 0}, {}}, 1); }));
    EXPECT(throws<std::invalid_argument>([] { ff::SurveyCoordinator({1, 1, 1, {}, {{-1, 0}}}, 1); }));
    EXPECT(throws<std::invalid_argument>([] { ff::SurveyCoordinator({1, 1, 1, {}, {{0, 1}}}, 1); }));

    ff::SurveyCoordinator survey(survey_grid(), 2);
    EXPECT(throws<std::out_of_range>([&] { survey.task(-1); }));
    EXPECT(throws<std::out_of_range>([&] { survey.task_state(6); }));
    EXPECT(throws<std::out_of_range>([&] { survey.is_active(-1); }));
    EXPECT(throws<std::out_of_range>([&] { survey.assigned_tasks(2); }));
    EXPECT(throws<std::out_of_range>([&] { survey.fail_drone(2); }));
    EXPECT(throws<std::out_of_range>([&] { survey.complete_task(2, 0); }));
    EXPECT(throws<std::out_of_range>([&] { survey.complete_task(0, 6); }));
    EXPECT(throws<std::out_of_range>([&] { survey.check_separation({{2, {}}}, 1); }));
    EXPECT(throws<std::invalid_argument>([&] { survey.check_separation({}, -1); }));
    EXPECT(throws<std::invalid_argument>([&] { survey.check_separation({}, infinity); }));
    EXPECT(throws<std::invalid_argument>([&] { survey.check_separation({}, nan); }));
    EXPECT(throws<std::invalid_argument>([&] { survey.check_separation({{0, {0, infinity, 0}}}, 1); }));
    EXPECT(throws<std::invalid_argument>([&] { survey.check_separation({{0, {}}, {0, {}}}, 1); }));
    expect_coverage(survey, 0, 6, 0);

    EXPECT(survey.fail_drone(0));
    EXPECT(throws<std::invalid_argument>([&] { survey.check_separation({{0, {nan, 0, 0}}}, 1); }));
    EXPECT(throws<std::invalid_argument>([&] { survey.check_separation({{0, {}}, {0, {}}}, 1); }));
    expect_coverage(survey, 0, 6, 0);
}

} // namespace

int main(int argc, char* argv[]) {
    if (argc != 2) {
        std::cerr << "Expected one test suite name\n";
        return 2;
    }
    const std::string_view suite = argv[1];
    try {
        if (suite == "grid") {
            test_grid();
        } else if (suite == "failures") {
            test_failures();
        } else if (suite == "separation") {
            test_separation();
        } else if (suite == "invalid_input") {
            test_invalid_input();
        } else {
            std::cerr << "Unknown test suite: " << suite << '\n';
            return 2;
        }
    } catch (const std::exception& error) {
        std::cerr << suite << ": " << error.what() << '\n';
        return 1;
    }
}
