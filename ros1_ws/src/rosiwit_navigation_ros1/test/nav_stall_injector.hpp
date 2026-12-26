#pragma once
// Compiled only into the non-installed rosiwit_navigation_stall_test_node.
#include <atomic>
#include <chrono>
#include <thread>
#include <ros/ros.h>
#include <std_msgs/String.h>

class NavStallInjector
{
public:
  void connect(ros::NodeHandle & control)
  {
    events_ = control.advertise<std_msgs::String>("stall_event", 8);
    requests_ = control.subscribe("stall", 1, &NavStallInjector::request, this);
  }

  void beforeOutput() { consume(Output, "output"); }
  void beforePlan() { consume(Planner, "planner"); }

private:
  enum Point { None, Output, Planner };
  std::atomic<Point> pending_{None};
  ros::Publisher events_;
  ros::Subscriber requests_;

  void notify(const std::string & event)
  {
    std_msgs::String msg;
    msg.data = event;
    events_.publish(msg);
  }

  void request(const std_msgs::String::ConstPtr & msg)
  {
    if (msg->data == "queue") {
      stall("queue");
    } else if (msg->data == "output" || msg->data == "planner") {
      pending_.store(msg->data == "output" ? Output : Planner);
      notify(msg->data + "_armed");
    }
  }

  void consume(Point point, const std::string & name)
  {
    if (pending_.compare_exchange_strong(point, None)) stall(name);
  }

  void stall(const std::string & name)
  {
    notify(name + "_begin");
    std::this_thread::sleep_for(std::chrono::seconds(1));
    notify(name + "_end");
  }
};
