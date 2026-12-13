#include <fieldfleet/coordinator.hpp>

#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {

namespace ff = fieldfleet::coordinator;

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void show_coverage(const char* label, const ff::SurveyCoordinator& survey) {
    const auto coverage = survey.coverage();
    std::cout << label << "  pending=" << coverage.pending << " assigned=" << coverage.assigned
              << " completed=" << coverage.completed << " total=" << coverage.total() << '\n';

    std::vector<int> visits(survey.tasks().size());
    const auto show_tasks = [&visits](const std::vector<ff::TaskId>& ids) {
        if (ids.empty()) {
            std::cout << " -";
        }
        for (const auto id : ids) {
            std::cout << ' ' << id;
            ++visits.at(static_cast<std::size_t>(id));
        }
        std::cout << '\n';
    };
    for (ff::DroneId drone = 0; drone < survey.drone_count(); ++drone) {
        std::cout << "  d" << drone << (survey.is_active(drone) ? ":" : " (failed):");
        show_tasks(survey.assigned_tasks(drone));
    }
    std::cout << "  pending:";
    show_tasks(survey.pending_tasks());

    std::vector<ff::TaskId> completed;
    for (const auto& task : survey.tasks()) {
        if (survey.task_state(task.id).status == ff::TaskStatus::completed) {
            completed.push_back(task.id);
        }
    }
    std::cout << "  completed:";
    show_tasks(completed);

    require(coverage.total() == visits.size() &&
                std::all_of(visits.begin(), visits.end(), [](int count) { return count == 1; }),
            "every task must appear in exactly one coverage state");
}

void run_survey() {
    ff::SurveyCoordinator survey({4, 2, 2.0, {10, 20, 0}, {{1, 0}, {2, 1}}}, 3);
    const auto& task = survey.task(4);
    std::cout << "Task " << task.id << " center (" << task.center_m.x << ", " << task.center_m.y
              << ", " << task.center_m.z << ") m\n";
    show_coverage("Initial", survey);

    const std::vector<ff::DronePosition> positions{{2, {0, 0, 5}}, {1, {3, 4, 0}}, {0, {0, 0, 0}}};
    const auto boundary = survey.check_separation(positions, 5);
    const auto above_boundary = survey.check_separation(positions, 6);
    require(boundary.minimum && boundary.minimum->first == 0 && boundary.minimum->second == 1 &&
                boundary.minimum->distance_m == 5 && boundary.alerts.empty() &&
                above_boundary.alerts.size() == 2,
            "equal distances must use the lowest ID pair and the threshold must be strict");
    std::cout << "Closest pair d" << boundary.minimum->first << "-d" << boundary.minimum->second
              << ": " << boundary.minimum->distance_m << " m, alerts at 5 m / 6 m: "
              << boundary.alerts.size() << " / " << above_boundary.alerts.size() << '\n';

    require(survey.complete_task(1, 1) == ff::CompletionResult::completed, "completion failed");
    require(survey.fail_drone(1), "first crash should be recorded");
    require(survey.task_state(4).assignee == 0, "equal workloads must favor drone 0");
    require(!survey.fail_drone(1), "a repeat crash should have no effect");
    require(survey.complete_task(1, 1) == ff::CompletionResult::already_completed,
            "completed work should stay completed");
    require(survey.complete_task(1, 4) == ff::CompletionResult::stale_assignment,
            "the former owner cannot complete reassigned work");
    show_coverage("After d1 completes task 1 and crashes", survey);
    std::cout << "Duplicate events ignored and former-owner completion rejected\n";

    const auto colocated = survey.check_separation({{1, {0, 0, 0}}, {0, {0, 0, 0}}, {2, {0, 0, 0}}}, 1);
    require(colocated.minimum && colocated.minimum->first == 0 && colocated.minimum->second == 2 &&
                colocated.alerts.size() == 1 && colocated.minimum->distance_m == 0,
            "only colocated active drones should alert");
    std::cout << "Colocated survivors d0-d2: " << colocated.minimum->distance_m << " m, "
              << colocated.alerts.size() << " alert\n";

    require(survey.fail_drone(0), "second crash should be recorded");
    show_coverage("After d0 crashes", survey);
    const auto lone_survivor = survey.check_separation(positions, 6);
    require(!lone_survivor.minimum && lone_survivor.alerts.empty() &&
                lone_survivor.sampled_active_drones == 1,
            "one active drone cannot form a pair");
    std::cout << "One sampled survivor, no distance pair\n";

    require(survey.fail_drone(2), "last crash should be recorded");
    show_coverage("After d2 crashes", survey);
    require(survey.coverage().pending == 5 && survey.coverage().completed == 1,
            "all unfinished work should be pending without survivors");
}

} // namespace

int main() {
    try {
        run_survey();
    } catch (const std::exception& error) {
        std::cerr << "Survey example failed: " << error.what() << '\n';
        return 1;
    }
}
