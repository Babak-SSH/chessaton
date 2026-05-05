#include <iostream>
#include <filesystem>
#include <iterator>
#include <memory>
#include <string>
#include <unistd.h>

#include <boost/process.hpp>
#include <boost/process/io.hpp>
#include <boost/process/pipe.hpp>
#include <boost/algorithm/string/join.hpp>

#include <rclcpp/rclcpp.hpp>

#include "chessaton_interfaces/srv/get_best_move.hpp"
#include "chessaton_interfaces/srv/set_state.hpp"


using namespace boost::process;
namespace fs = std::filesystem;

rclcpp::executors::MultiThreadedExecutor* g_executor = nullptr;
ipstream out_pipe;
opstream in_pipe;
std::string engine = "kojiro";

void signal_handler(int /*signal*/) {
    if (g_executor) {
        g_executor->cancel();
    }
}

void set_state(const std::shared_ptr<chessaton_interfaces::srv::SetState::Request> request,
                    std::shared_ptr<chessaton_interfaces::srv::SetState::Response>   response) {
    if(request->active) {
        std::string line;
        in_pipe << "isready" << std::endl;
        std::getline(out_pipe, line);
        RCLCPP_INFO(rclcpp::get_logger(engine), line.c_str());
        response->success = true;
    } else {
        in_pipe << "quit" << std::endl;
        RCLCPP_INFO(rclcpp::get_logger("set_state"), "closing the chess engine.");
        // end program
        g_executor->cancel();
        response->success = true;
    }
}

void get_best_move(const std::shared_ptr<chessaton_interfaces::srv::GetBestMove::Request> request,
                    std::shared_ptr<chessaton_interfaces::srv::GetBestMove::Response>   response) {
    std::string line;
    std::string key = "bestmove ";
    bool end = false;

    in_pipe << "position fen " + request->fen + " moves " +boost::algorithm::join(request->moves, " ") << std::endl;  
    in_pipe << "go depth " + std::to_string(request->depth) << std::endl;

    while (std::getline(out_pipe, line)) {
        RCLCPP_INFO(rclcpp::get_logger(engine), line.c_str());
        if (!line.find("mate 1")) {
            end = true;
        }
        if (!line.find(key)) {
            if (end)
                response->best_move = line.substr(line.find(key)+key.length()) + " end";
            else
                response->best_move = line.substr(line.find(key)+key.length());
            break;
        }
    }
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
       "get_best_move_server",
       rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
    );

    auto node_service = node->create_service<chessaton_interfaces::srv::SetState>("set_state", &set_state);
    auto move_service = node->create_service<chessaton_interfaces::srv::GetBestMove>("get_best_move", &get_best_move);

    std::string filePath = __FILE__;
    std::size_t found = filePath.find_last_of("/");
    std::string dir = filePath.substr(0,found);

    std::string arg1 = (argc > 1) ? argv[1] : "";
    std::string arg2 = (argc > 2) ? argv[2] : "";

    if (arg1 == "--engine") {
        engine = arg2;
    }

    child c(dir+"/engines/" + engine, std_out > out_pipe, std_in < in_pipe);

    rclcpp::executors::MultiThreadedExecutor executor;
    g_executor = &executor;

    executor.add_node(node);

    // Setup signal handlers
    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);

    RCLCPP_INFO(rclcpp::get_logger("chess_engine"), "Chess Engine is ready!");
    RCLCPP_INFO(rclcpp::get_logger("chess_engine"), "Services: /set_state, /get_best_move");

    executor.spin();

    // Close chess engine process
    if (c.running()) {
        c.terminate();
        c.wait();
    }

    // Clean up and Shutdown
    executor.remove_node(node);
    
    g_executor = nullptr;
    
    rclcpp::shutdown();
    
    RCLCPP_INFO(rclcpp::get_logger("chess_engine"), "Shutdown Complete!");
    return 0;
}