#include <memory>
#include <filesystem>
#include <fstream>
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "bt_loop_actions.hpp"

using namespace pddl_lib;


//class UpdatePredicatesImpl : public UpdatePredicates {
//public:
//
//    TRUTH_VALUE at(TRUTH_VALUE val, robot b1, location b2) const override {
//        return val;
//    }
//
//    TRUTH_VALUE connected(TRUTH_VALUE val, location b1, location b2) const override {
//        return val;
//    }
//
//    TRUTH_VALUE visited(TRUTH_VALUE val, location b) const override {
//        return val;
//    }
//
//};

class LoopSeqActions : public pddl_lib::ActionInterface {
public:
    BT::NodeStatus loop_sequence_all_locations_visited(const InstantiatedAction &action) override {
        std::cout << "all_locations_visited" << std::endl;
        return BT::NodeStatus::SUCCESS;
    }

    BT::NodeStatus loop_sequence_move(const InstantiatedAction &action) override {
        std::cout << "Move To Landmark: " << std::endl;

        /// move robot to location
        std::string from_location = action.parameters[1].name;
        std::string to_location = action.parameters[2].name;
        std::cout << "MoveToLandmark: from location = " <<from_location << " to location: " << to_location << std::endl;
        return BT::NodeStatus::SUCCESS;
    }

};

std::optional<std::string> getPlan(const std::string &domain, const std::string &problem) {
    {
        auto tmp_path = std::filesystem::path("/tmp/plan_solver/");
        std::filesystem::create_directory(tmp_path);
        std::ofstream domainFile(tmp_path / "domain.pddl");
        domainFile << domain;
        std::ofstream problemFile(tmp_path / "problem.pddl");
        problemFile << problem;
    }
    std::string cmd = "ros2 run plan_solver_py plan_solver -o /tmp/plan_solver/domain.pddl -f /tmp/plan_solver/problem.pddl > /dev/null";
    std::system(cmd.c_str());

    std::ifstream file("/tmp/plan_solver/bt.xml");
    if (!file) {
        return {};
    }
    std::stringstream ss;
    ss << file.rdbuf();
    return ss.str();
}

std::string get_file_content(const std::string &file_name) {
    std::filesystem::path pkg_dir = ament_index_cpp::get_package_share_directory("loop_plan");
    auto file_path = pkg_dir / "pddl" / file_name;
    std::ifstream f(file_path);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);

    auto &kb = KnowledgeBase::getInstance();

    auto domain_content = get_file_content("loop_sequence_domain.pddl");
    auto problem_content = get_file_content("loop_sequence_problem.pddl");
    pddl_lib::Domain domain = parse_domain(domain_content).value();
    pddl_lib::Problem prob = parse_problem(problem_content).value();

    auto factory = create_tree_factory<LoopSeqActions>();
//    UpdatePredicatesImpl updater;

    while (rclcpp::ok()) {
        std::cout << "=== New Planning Cycle ===" << std::endl;

        // 1. Clear & load KB
        kb.clear();
        kb.load_kb(prob);

        // 2. Update predicates
//        updater.update();
//        std::cout << "[DEBUG] Updater executed." << std::endl;

        // 3. Generate plan → BT config
        std::optional<std::string> config = getPlan(domain.str(), kb.convert_to_problem(domain));

        if (!config.has_value()) {
            std::cerr << "[ERROR] getPlan() returned no plan/config. Skipping this cycle." << std::endl;
            rclcpp::sleep_for(std::chrono::seconds(2));
            continue;
        }

        std::cout << "[DEBUG] Generated BT XML config:\n"
                  << "----------------------------------------\n"
                  << config.value()
                  << "\n----------------------------------------" << std::endl;

        // 4. Create tree
        try {
            auto tree = factory.createTreeFromText(config.value());
            std::cout << "[DEBUG] BT successfully created." << std::endl;

            // 5. Tick tree
            tree.tickRoot();
            std::cout << "[DEBUG] BT tick completed." << std::endl;
        }
        catch (const std::exception& e) {
            std::cerr << "[FATAL] Exception while creating/ticking BT: " << e.what() << std::endl;
        }

        std::cout << "\n\n";
        rclcpp::sleep_for(std::chrono::seconds(2));
    }


//    while (rclcpp::ok()) {
//        kb.clear();
//        kb.load_kb(prob);
//        updater.update();
//        std::optional<std::string> config = getPlan(domain.str(), kb.convert_to_problem(domain));
//        auto tree = factory.createTreeFromText(config.value());
//        tree.tickRoot();
//        std::cout << "\n\n";
//        rclcpp::sleep_for(std::chrono::seconds(2));
//    }

    return 0;
}


