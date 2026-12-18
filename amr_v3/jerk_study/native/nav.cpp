// Isolated, in-process Nav2 plugin adapter. ROS messages never carry real robot commands.
// Distances in m, angles rad, wall time ms. Matrices are row-major with rows increasing north.
#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>
#include <nav2_core/controller.hpp>
#include <nav2_core/global_planner.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <chrono>
#include <array>
#include <cmath>
#include <unistd.h>
namespace py=pybind11;
using Pose=std::array<double,3>;
using Cmd=std::array<double,2>;
using Map=py::array_t<unsigned char,py::array::c_style | py::array::forcecast>;
using GP=nav2_core::GlobalPlanner;
using LC=nav2_core::Controller;
using GC=nav2_core::GoalChecker;
using Clock=std::chrono::steady_clock;
using Stamped=geometry_msgs::msg::PoseStamped;
using namespace std;
void seed_noise(unsigned);

struct FrozenMap : nav2_costmap_2d::Costmap2DROS {
  // No subscriptions or layer threads. Map bytes and map->base_link are supplied by simulator.
  FrozenMap(const string &id, double r,double radius):
    nav2_costmap_2d::Costmap2DROS(id) {
    global_frame_="map"; robot_base_frame_="base_link"; resolution_=r;
    rolling_window_=false; robot_radius_=radius; use_radius_=true; footprint_padding_=0;
    layered_costmap_=std::make_unique<nav2_costmap_2d::LayeredCostmap>(global_frame_,false,false);
    tf_buffer_=std::make_shared<tf2_ros::Buffer>(get_clock());
    // All transforms are inserted synchronously before the non-blocking plugin call.
    tf_buffer_->setUsingDedicatedThread(true);
  }
  void initLayer(double extent,double decay) {
    // The adapter supplies the already inflated master bytes. Expose the metric
    // inflation model to cost critics without applying inflation a second time.
    layered_costmap_->resizeMap(10,10,resolution_,0,0);
    declare_parameter("inflation_layer.inflation_radius",robot_radius_+extent);
    declare_parameter("inflation_layer.cost_scaling_factor",decay);
    auto layer=plugin_loader_.createSharedInstance("nav2_costmap_2d::InflationLayer");
    layered_costmap_->addPlugin(layer);
    callback_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    layer->initialize(layered_costmap_.get(),"inflation_layer",tf_buffer_.get(),
       std::dynamic_pointer_cast<nav2_util::LifecycleNode>(shared_from_this()),callback_group_);
    setRobotFootprint(nav2_costmap_2d::makeFootprintFromRadius(robot_radius_));
  }
  ~FrozenMap() {
    layered_costmap_.reset();
  }
  void update(const Map &m, double x, double y) {
    if (m.ndim()!=2 || !m.size()) throw invalid_argument("empty map");
    auto grid=getCostmap();
    if(grid->getSizeInCellsX()!=m.shape(1)||grid->getSizeInCellsY()!=m.shape(0))
      layered_costmap_->resizeMap(m.shape(1),m.shape(0),resolution_,x,y);
    else if(x!=grid->getOriginX()||y!=grid->getOriginY())
      grid->updateOrigin(x,y);
    // updateOrigin truncates changes in cells, including rounding errors. Align exactly.
    if(abs(grid->getOriginX()-x)>1e-7 || abs(grid->getOriginY()-y)>1e-7)
      layered_costmap_->resizeMap(m.shape(1),m.shape(0),resolution_,x,y);
    memcpy(grid->getCharMap(),m.data(),m.size());
  }
};

struct Host {
  pluginlib::ClassLoader<GP> planners{"nav2_core","nav2_core::GlobalPlanner"};
  pluginlib::ClassLoader<LC> controllers{"nav2_core","nav2_core::Controller"};
  pluginlib::ClassLoader<GC> checkers{"nav2_core","nav2_core::GoalChecker"};
  shared_ptr<FrozenMap> map;
  shared_ptr<nav2_util::LifecycleNode> node;
  shared_ptr<LC> local; shared_ptr<GP> global; shared_ptr<GC> goal;
  string id;
  bool active=false;
  Host(double resolution,double radius,double extent,double decay) {
    if(!rclcpp::ok()) {
      const char *args[]={"lab","--ros-args","--log-level","error","--disable-rosout-logs","--disable-external-lib-logs"};
      rclcpp::init(6,args,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
    }
    static int serial=0; id="amr_lab_"+to_string(getpid())+"_"+to_string(++serial);
    map=std::make_shared<FrozenMap>(id+"_map",resolution,radius);
    map->initLayer(extent,decay);
  }
  ~Host() {try {clear();} catch(...) {}}
  void clear() {
    if(local && active) {local->deactivate();local->cleanup();}
    if(global && active) {global->deactivate();global->cleanup();}
    active=false;
    local.reset(); global.reset(); goal.reset(); node.reset();
  }
  Stamped pose(Pose q) {
    Stamped p; p.header.frame_id="map"; p.header.stamp=node->now();
    p.pose.position.x=q[0]; p.pose.position.y=q[1];
    p.pose.orientation.z=sin(q[2]/2); p.pose.orientation.w=cos(q[2]/2); return p;
  }
  py::dict setup(const string &name, bool controller, const py::dict &params,
                 const Map &m, double x,double y,unsigned seed) {
    clear(); map->update(m,x,y);
    rclcpp::NodeOptions options;
    for(auto item:params) {
      auto key=py::cast<string>(item.first);
      auto p=item.second;
      if(py::isinstance<py::bool_>(p)) options.append_parameter_override(key,py::cast<bool>(p));
      else if(py::isinstance<py::int_>(p)) options.append_parameter_override(key,py::cast<int64_t>(p));
      else if(py::isinstance<py::float_>(p)) options.append_parameter_override(key,py::cast<double>(p));
      else if(py::isinstance<py::str>(p)) options.append_parameter_override(key,py::cast<string>(p));
      else options.append_parameter_override(key,py::cast<vector<string>>(p));
    }
    node=std::make_shared<nav2_util::LifecycleNode>(id,"",options);
    node->declare_parameter("controller_frequency",20.);
    auto tf=map->getTfBuffer();
    if(controller) {
      goal=checkers.createSharedInstance("nav2_controller::SimpleGoalChecker");
      goal->initialize(node,"Goal",map);
      local=controllers.createSharedInstance(name);
      seed_noise(seed);
      local->configure(node,"Lab",tf,map);
      local->activate();
    } else {
      global=planners.createSharedInstance(name);
      global->configure(node,"Lab",tf,map); global->activate();
    }
    active=true;
    py::dict declared;
    for(auto &k:node->list_parameters({},0).names) {
      rclcpp::Parameter param;
      if (node->get_parameter(k,param))
        declared[py::str(k)]=param.value_to_string();
    }
    return declared;
  }
  void update(const Map &m,double x,double y) {map->update(m,x,y);}
  py::tuple plan(Pose s,Pose g) {
    if(!global) throw logic_error("no planner");
    auto start=pose(s),end=pose(g);
    auto before=Clock::now();
    auto p=global->createPlan(start,end);
    double ms=chrono::duration<double,milli>(Clock::now()-before).count();
    vector<Pose> path;
    for(auto &pt:p.poses)
      path.push_back({pt.pose.position.x,pt.pose.position.y,tf2::getYaw(pt.pose.orientation)});
    return py::make_tuple(path,ms);
  }
  void reference(const vector<Pose>& path) {
    if(!local||path.size()<2) throw logic_error("no controller or path");
    nav_msgs::msg::Path msg;
    msg.header.frame_id="map";msg.header.stamp=node->now();
    for(auto q:path) msg.poses.push_back(pose(q));
    goal->reset();local->setPlan(msg);
  }
  py::tuple command(Pose q,Cmd speed) {
    if(!local) throw logic_error("no controller");
    auto p=pose(q);
    geometry_msgs::msg::TransformStamped t;
    t.header=p.header; t.child_frame_id="base_link";
    t.transform.translation.x=q[0];t.transform.translation.y=q[1];
    t.transform.rotation=p.pose.orientation;
    map->getTfBuffer()->setTransform(t,"lab",true);
    geometry_msgs::msg::Twist u;u.linear.x=speed[0];u.angular.z=speed[1];
    auto before=Clock::now();
    auto twist=local->computeVelocityCommands(p,u,goal.get()).twist;
    return py::make_tuple(twist.linear.x,twist.angular.z,
        chrono::duration<double,milli>(Clock::now()-before).count());
  }
};

PYBIND11_MODULE(amr_nav,m) {
  py::class_<Host>(m,"Host")
   .def(py::init<double,double,double,double>())
   .def("setup",&Host::setup).def("plan",&Host::plan).def("reference",&Host::reference)
   .def("command",&Host::command).def("update",&Host::update).def("clear",&Host::clear);
  m.def("shutdown",[](){if(rclcpp::ok()) rclcpp::shutdown();});
}
