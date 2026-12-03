/******************************************************************
node to handle modbus as a server

Features:
- modbus
- xxx

Written by Xinjue Zou, xinjue.zou@outlook.com

Apache License Version 2.0, check LICENSE for more information.
All text above must be included in any redistribution.

Changelog:
2026-04-20: Initial version
2026-xx-xx: xxx
******************************************************************/
#include "whi_modbus_server/modbus_server.h"
#include <rclcpp/rclcpp.hpp>
#include <iostream>
#include <signal.h>
#include <functional>

#define ASYNC 1

// since ctrl-c break cannot trigger descontructor, override the signal interruption
std::function<void(int)> functionWrapper;
void signalHandler(int Signal)
{
	functionWrapper(Signal);
}

int main(int argc, char** argv)
{
	/// node version and copyright announcement
	std::cout << "\nWHI ModBUS server VERSION 00.02.7" << std::endl;
	std::cout << "Copyright © 2026 Wheel Hub Intelligent Co.,Ltd. All rights reserved\n" << std::endl;

	/// ros infrastructure
	rclcpp::init(argc, argv);

	/// node logic
    const std::string nodeName("whi_modbus_server");
	auto instance = std::make_shared<whi_modbus_server::Modbus>(nodeName,
		rclcpp::NodeOptions().allow_undeclared_parameters(true).automatically_declare_parameters_from_overrides(true));

	// override the default ros sigint handler, with this override the shutdown will be gracefull
    // NOTE: this must be set after the NodeHandle is created
	signal(SIGINT, signalHandler);
	functionWrapper = [&](int)
	{
		instance = nullptr;

		// all the default sigint handler does is call shutdown()
		rclcpp::shutdown();
	};

	/// ros spinner
	// NOTE: We run the ROS loop in a separate thread as external calls such as
	// service callbacks to load controllers can block the (main) control loop
#if ASYNC
    auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor->add_node(instance->get_node_base_interface());
    executor->spin();  // blocking until shutdown
#else
    rclcpp::spin(instance->get_node_base_interface());
#endif

	std::cout << nodeName << " exited" << std::endl;

	return 0;
}
