#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <thread>
#include <vector>

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>
#include <controller_manager/controller_manager.hpp>
#include <hardware_interface/component_parser.hpp>
#include <hardware_interface/resource_manager.hpp>
#include <hardware_interface/system_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

using namespace std::chrono_literals;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

class SimulatedPositions final : public hardware_interface::SystemInterface
{
public:
  SimulatedPositions(const mjModel & model, mjData & data) : model_(model), data_(data) {}

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override
  {
    if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
      return CallbackReturn::ERROR;
    }
    for (const auto & joint : info.joints) {
      const int id = mj_name2id(&model_, mjOBJ_JOINT, joint.name.c_str());
      if (id < 0 || (model_.jnt_type[id] != mjJNT_HINGE && model_.jnt_type[id] != mjJNT_SLIDE)) {
        return CallbackReturn::ERROR;
      }
      Joint channel{joint.name, model_.jnt_qposadr[id], model_.jnt_dofadr[id]};
      for (const auto & state : joint.state_interfaces) {
        if (state.name == "position" && !state.initial_value.empty()) {
          channel.target = std::stod(state.initial_value);
        }
      }
      data_.qpos[channel.qpos] = channel.target;
      channel.position = channel.target;
      channels_.push_back(channel);
    }
    mj_forward(&model_, &data_);
    return CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override
  {
    std::vector<hardware_interface::StateInterface> result;
    for (auto & channel : channels_) {
      result.emplace_back(channel.name, "position", &channel.position);
      result.emplace_back(channel.name, "velocity", &channel.velocity);
    }
    return result;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override
  {
    std::vector<hardware_interface::CommandInterface> result;
    for (auto & channel : channels_) {
      result.emplace_back(channel.name, "position", &channel.target);
    }
    return result;
  }

  return_type read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    for (auto & channel : channels_) {
      channel.position = data_.qpos[channel.qpos];
      channel.velocity = data_.qvel[channel.dof];
    }
    return return_type::OK;
  }

  return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    for (auto & channel : channels_) {
      if (!std::isfinite(channel.target)) {
        return return_type::ERROR;
      }
      data_.qpos[channel.qpos] = channel.target;
    }
    return return_type::OK;
  }

private:
  struct Joint
  {
    std::string name;
    int qpos;
    int dof;
    double position = 0;
    double velocity = 0;
    double target = 0;
  };
  const mjModel & model_;
  mjData & data_;
  std::vector<Joint> channels_;
};

class SceneView
{
public:
  SceneView(mjModel & model, mjData & data, rclcpp::Node & node, bool headless)
  : model_(model), data_(data)
  {
    if (!glfwInit()) {
      throw std::runtime_error("GLFW initialization failed");
    }
    glfwWindowHint(GLFW_VISIBLE, headless ? GLFW_FALSE : GLFW_TRUE);
    window_ = glfwCreateWindow(1200, 900, "Zekeep Dual Arm", nullptr, nullptr);
    if (!window_) {
      glfwTerminate();
      throw std::runtime_error("Cannot create MuJoCo window");
    }
    glfwMakeContextCurrent(window_);
    glfwSwapInterval(0);
    mjv_defaultFreeCamera(&model_, &view_camera_);
    mjv_defaultCamera(&sensor_camera_);
    mjv_defaultOption(&options_);
    mjv_defaultScene(&scene_);
    mjr_defaultContext(&graphics_);
    mjv_makeScene(&model_, &scene_, 5000);
    mjr_makeContext(&model_, &graphics_, mjFONTSCALE_100);

    camera_id_ = mj_name2id(&model_, mjOBJ_CAMERA, "my_cam");
    if (camera_id_ < 0) {
      throw std::runtime_error("Camera my_cam missing from model");
    }
    sensor_camera_.type = mjCAMERA_FIXED;
    sensor_camera_.fixedcamid = camera_id_;
    width_ = model_.cam_resolution[2 * camera_id_];
    height_ = model_.cam_resolution[2 * camera_id_ + 1];
    rgb_.resize(width_ * height_ * 3);
    depth_.resize(width_ * height_);
    color_pub_ = node.create_publisher<sensor_msgs::msg::Image>("/my_cam/color", 1);
    depth_pub_ = node.create_publisher<sensor_msgs::msg::Image>("/my_cam/depth", 1);
    info_pub_ = node.create_publisher<sensor_msgs::msg::CameraInfo>("/my_cam/camera_info", 1);
    glfwSetWindowUserPointer(window_, this);
    glfwSetCursorPosCallback(window_, [](GLFWwindow * window, double x, double y) {
      auto & self = *static_cast<SceneView *>(glfwGetWindowUserPointer(window));
      self.move_camera(x, y);
    });
    glfwSetMouseButtonCallback(window_, [](GLFWwindow * window, int, int, int) {
      auto & self = *static_cast<SceneView *>(glfwGetWindowUserPointer(window));
      glfwGetCursorPos(window, &self.last_x_, &self.last_y_);
    });
    glfwSetScrollCallback(window_, [](GLFWwindow * window, double, double y) {
      auto & self = *static_cast<SceneView *>(glfwGetWindowUserPointer(window));
      mjv_moveCamera(&self.model_, mjMOUSE_ZOOM, 0, -0.05 * y, &self.scene_, &self.view_camera_);
    });
    glfwSetKeyCallback(window_, [](GLFWwindow * window, int key, int, int action, int) {
      if (key == GLFW_KEY_ESCAPE && action == GLFW_PRESS) {
        glfwSetWindowShouldClose(window, GLFW_TRUE);
      }
    });
  }

  ~SceneView()
  {
    mjr_freeContext(&graphics_);
    mjv_freeScene(&scene_);
    glfwDestroyWindow(window_);
    glfwTerminate();
  }

  bool open() const {return !glfwWindowShouldClose(window_);}
  void draw()
  {
    int width, height;
    glfwGetFramebufferSize(window_, &width, &height);
    mjr_setBuffer(mjFB_WINDOW, &graphics_);
    mjv_updateScene(&model_, &data_, &options_, nullptr, &view_camera_, mjCAT_ALL, &scene_);
    mjr_render({0, 0, width, height}, &scene_, &graphics_);
    glfwSwapBuffers(window_);
    glfwPollEvents();
  }

  void publish_camera(const rclcpp::Time & stamp)
  {
    mjr_setBuffer(mjFB_OFFSCREEN, &graphics_);
    if (graphics_.offWidth < width_ || graphics_.offHeight < height_) {
      mjr_resizeOffscreen(width_, height_, &graphics_);
    }
    mjv_updateScene(&model_, &data_, &options_, nullptr, &sensor_camera_, mjCAT_ALL, &scene_);
    const mjrRect region{0, 0, width_, height_};
    mjr_render(region, &scene_, &graphics_);
    mjr_readPixels(rgb_.data(), depth_.data(), region, &graphics_);

    sensor_msgs::msg::Image color;
    color.header.frame_id = "my_cam_optical_frame";
    color.header.stamp = stamp;
    color.width = width_;
    color.height = height_;
    color.encoding = "rgb8";
    color.step = width_ * 3;
    color.data.resize(height_ * color.step);
    sensor_msgs::msg::Image depth = color;
    depth.encoding = "32FC1";
    depth.step = width_ * sizeof(float);
    depth.data.resize(height_ * depth.step);
    const double near = model_.vis.map.znear * model_.stat.extent;
    const double far = model_.vis.map.zfar * model_.stat.extent;
    for (int row = 0; row < height_; ++row) {
      const int source = (height_ - 1 - row) * width_;
      std::memcpy(color.data.data() + row * color.step, rgb_.data() + source * 3, color.step);
      for (int column = 0; column < width_; ++column) {
        const float raw = depth_[source + column];
        const float meters = near / (1.0 - raw * (1.0 - near / far));
        std::memcpy(depth.data.data() + row * depth.step + column * sizeof(float),
          &meters, sizeof(float));
      }
    }
    sensor_msgs::msg::CameraInfo info;
    info.header = color.header;
    info.width = width_;
    info.height = height_;
    info.distortion_model = "plumb_bob";
    info.d.assign(5, 0);
    const double f = height_ / (2 * std::tan(model_.cam_fovy[camera_id_] * std::acos(-1.0) / 360));
    info.k = {f, 0, width_ / 2.0, 0, f, height_ / 2.0, 0, 0, 1};
    info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    info.p = {f, 0, width_ / 2.0, 0, 0, f, height_ / 2.0, 0, 0, 0, 1, 0};
    color_pub_->publish(color);
    depth_pub_->publish(depth);
    info_pub_->publish(info);
  }

private:
  void move_camera(double x, double y)
  {
    const bool left = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
    const bool right = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
    const bool middle = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
    int width, height;
    glfwGetWindowSize(window_, &width, &height);
    if ((left || right || middle) && height > 0) {
      const auto action = left ? mjMOUSE_ROTATE_V : right ? mjMOUSE_MOVE_V : mjMOUSE_ZOOM;
      mjv_moveCamera(&model_, action, (x - last_x_) / height, (y - last_y_) / height,
        &scene_, &view_camera_);
    }
    last_x_ = x;
    last_y_ = y;
  }

  mjModel & model_;
  mjData & data_;
  GLFWwindow * window_{};
  mjvCamera view_camera_{}, sensor_camera_{};
  mjvOption options_{};
  mjvScene scene_{};
  mjrContext graphics_{};
  int camera_id_{}, width_{}, height_{};
  double last_x_{}, last_y_{};
  std::vector<unsigned char> rgb_;
  std::vector<float> depth_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr color_pub_, depth_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<rclcpp::Node>("zekeep_simulator");
    const auto path = node->declare_parameter<std::string>("model_path", "");
    const auto robot = node->declare_parameter<std::string>("robot_description", "");
    const bool headless = node->declare_parameter<bool>("headless", false);
    char error[1024]{};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
      mj_loadXML(path.c_str(), nullptr, error, sizeof(error)), mj_deleteModel);
    if (!model) throw std::runtime_error(error);
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
    if (!data) throw std::runtime_error("Unable to allocate simulation data");

    auto resources = std::make_unique<hardware_interface::ResourceManager>();
    resources->load_urdf(robot, false, false);
    for (const auto & info : hardware_interface::parse_control_resources_from_urdf(robot)) {
      auto system = std::make_unique<SimulatedPositions>(*model, *data);
      resources->import_component(std::move(system), info);
      rclcpp_lifecycle::State active(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");
      if (resources->set_component_state(info.name, active) != return_type::OK) {
        throw std::runtime_error("Cannot activate simulation hardware");
      }
    }
    auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    auto manager = std::make_shared<controller_manager::ControllerManager>(
      std::move(resources), executor, "controller_manager");
    manager->set_parameter(rclcpp::Parameter("use_sim_time", true));
    executor->add_node(manager);
    executor->add_node(node);
    auto clock = node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
    SceneView view(*model, *data, *node, headless);
    std::thread services([&] {executor->spin();});
    const double control_interval = 1.0 / manager->get_update_rate();
    double last_control = 0, next_image = 0, next_frame = 0;
    auto deadline = std::chrono::steady_clock::now();

    while (rclcpp::ok() && view.open()) {
      const double now = data->time;
      const rclcpp::Time stamp(static_cast<int64_t>(std::llround(now * 1e9)), RCL_ROS_TIME);
      rosgraph_msgs::msg::Clock message;
      message.clock = stamp;
      clock->publish(message);
      const auto period = rclcpp::Duration::from_seconds(now - last_control);
      mj_step1(model.get(), data.get());
      if (now - last_control + 1e-9 >= control_interval) {
        manager->read(stamp, period);
        manager->update(stamp, period);
        last_control = now;
      }
      manager->write(stamp, period);
      mj_step2(model.get(), data.get());
      if (data->time <= now) {
        RCLCPP_ERROR(node->get_logger(), "Simulation time reset");
        break;
      }
      if (now >= next_image) {
        view.publish_camera(stamp);
        next_image = now + 1.0 / 6.0;
      }
      if (now >= next_frame) {
        if (!headless) view.draw();
        next_frame = now + 1.0 / 60.0;
      }
      deadline += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(model->opt.timestep));
      deadline = std::max(deadline, std::chrono::steady_clock::now() - 50ms);
      std::this_thread::sleep_until(deadline);
    }
    executor->cancel();
    services.join();
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
}
