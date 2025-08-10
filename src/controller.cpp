#include <memory>
#include <filesystem>
#include <fstream>
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "bt_loop_actions.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include <mutex>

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

class BTResourceCenter {
public:
    // Public accessor for the singleton
    void initialize(rclcpp::Node::SharedPtr node) {
        node_ = node;
        nav_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(node_, "navigate_to_pose");
        RCLCPP_INFO(node_->get_logger(), "BTResourceCenter initialized");
    }

    static BTResourceCenter& getInstance() {
        static BTResourceCenter instance;
        return instance;
    }

    // Accessor for the shared node
    rclcpp::Node::SharedPtr getNode() {
        return node_;
    }

    // Example: accessor for nav2 action client
    rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr getNavClient() {
        return nav_client_;
    }

    // Optional lock if you need exclusive access
    std::mutex& getMutex() {
        return mtx_;
    }

private:
    // Constructor
    BTResourceCenter()
    {

    }

    // No copying
    BTResourceCenter(const BTResourceCenter&) = delete;
    BTResourceCenter& operator=(const BTResourceCenter&) = delete;

    // Internal state
    rclcpp::Node::SharedPtr node_;
    rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr nav_client_;
    std::mutex mtx_;
};


class LoopSeqActions : public pddl_lib::ActionInterface {
public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    std::map<std::string, std::pair<double,double>> locationMap {
            {"loc1", {0.5, 1.88}},
            {"loc2", {1.83, -0.07}},
            {"loc3", {0.04, -1.98}}
    };


    BT::NodeStatus loop_sequence_all_locations_visited(const InstantiatedAction &action) override {
        std::cout << "all_locations_visited" << std::endl;
        return BT::NodeStatus::SUCCESS;
    }

    BT::NodeStatus loop_sequence_move(const InstantiatedAction &action) override {
        std::cout << "Move To Landmark: " << std::endl;

        /// move robot to location
        std::string from_location = action.parameters[1].name;
        std::string to_location = action.parameters[2].name;
        std::cout << "MoveToLandmark: from location = " << from_location << " to location: " << to_location
                  << std::endl;
        if (locationMap.find(to_location) == locationMap.end()) {
            std::cout << "Location not found.\n";
            return BT::NodeStatus::FAILURE;
        }

        auto [x, y] = locationMap[to_location];
        std::cout << to_location << " coordinates: (" << x << ", " << y << ")\n";

        auto& resources = BTResourceCenter::getInstance();
        auto node = resources.getNode();
        auto nav_client = resources.getNavClient();

        std::lock_guard<std::mutex> lock(resources.getMutex());

        if (!nav_client->wait_for_action_server(std::chrono::seconds(5))) {
            std::cerr << "NavigateToPose action server not available!\n";
            return BT::NodeStatus::FAILURE;
        }

        NavigateToPose::Goal goal;
        goal.pose.header.frame_id = "map";
        goal.pose.header.stamp = node->now();
        goal.pose.pose.orientation.w = 1.0;
        goal.pose.pose.position.x = x;
        goal.pose.pose.position.y = y;
        goal.pose.pose.position.z = 0.0;


        auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
        send_goal_options.result_callback = [](const GoalHandleNav::WrappedResult &result) {
            if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
                std::cout << "Navigation goal succeeded.\n";
            } else {
                std::cout << "Navigation goal failed or was aborted.\n";
            }
        };
        auto goal_handle_future = nav_client->async_send_goal(goal, send_goal_options);

        // Wait synchronously for goal acceptance
        if (rclcpp::spin_until_future_complete(node, goal_handle_future) !=
            rclcpp::FutureReturnCode::SUCCESS) {
            std::cerr << "Send goal call failed.\n";
            return BT::NodeStatus::FAILURE;
        }

        auto goal_handle = goal_handle_future.get();
        if (!goal_handle) {
            std::cerr << "Goal rejected by server.\n";
            return BT::NodeStatus::FAILURE;
        }

        // Wait for result
        auto result_future = nav_client->async_get_result(goal_handle);
        rclcpp::spin_until_future_complete(node, result_future);

        auto wrapped_result = result_future.get();
        if (wrapped_result.code == rclcpp_action::ResultCode::SUCCEEDED) {
            return BT::NodeStatus::SUCCESS;
        } else {
            return BT::NodeStatus::FAILURE;
        }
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

    auto node = std::make_shared<rclcpp::Node>("main_node");
    BTResourceCenter::getInstance().initialize(node);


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

//        std::cout << "[DEBUG] Generated BT XML config:\n"
//                  << "----------------------------------------\n"
//                  << config.value()
//                  << "\n----------------------------------------" << std::endl;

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



    rclcpp::shutdown();
    return 0;
}


