// 本代码的作用是切换到offboard模式执行航迹点任务
#include "rclcpp/rclcpp.hpp"
#include <yaml-cpp/yaml.h>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "mavros_msgs/msg/state.hpp"

#include "mavros_msgs/srv/command_bool.hpp"
#include "mavros_msgs/srv/set_mode.hpp"

#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <Eigen/Geometry>

#include <atomic>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <signal.h>
#include <unistd.h>

#include "execute_task/srv/update_last_waypoint.hpp"

// 参数设置
bool DEBUG{false};
bool START_VINS{false};
bool USE_YAW{false};
double MAX_XYZ_VEL{0.5};  // 最大速度
double MAX_YAW_RATE{0.5}; // 最大角速度
double ARRIVAL_DIST{0.2}; // 到达目标点的距离
double ARRIVAL_YAW{0.1};  // 到达目标点的角度

std::shared_ptr<rclcpp::Node> node;

// 存储航迹点
std::vector<geometry_msgs::msg::PoseStamped> waypoints;
// 监听无人机状态的订阅者
rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub;
// 监听无人机位置的订阅者
rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr local_pos_sub;
// 发布目标点的发布者
rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pub;
// 用于 arm 无人机的服务客户端
rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arming_client;
// 用于设置无人机模式的服务客户端
rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr set_mode_client;
// 用于降落无人机的服务客户端
rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr land_client;

// 当前无人机状态
mavros_msgs::msg::State current_state;
// 当前无人机位置
geometry_msgs::msg::PoseStamped current_pose;

// 全局变量，用于控制用户确认等待
std::atomic<bool> user_confirmed(false);
// 任务继续执行标志or退出标志
bool continue_execution = true;
std::mutex confirm_mutex;
std::condition_variable confirm_cv;
void landVehicle();
void gracefulShutdown(int exit_code);
// Ctrl+C退出时，降落
void sigintHandler(int sig)
{
    (void)sig; // 显式标记参数未使用，消除警告
    RCLCPP_INFO(node->get_logger(), "Interrupt signal received, landing...");
    landVehicle();
    gracefulShutdown(0);
}
// 发布目标点
void sendTarget()
{
    target_pub->publish(current_pose);
}
/**
 * mavros/setpoint_position/local 只会接受pose数据，frame不通过消息frame指定
 * 通过setParam("mav_frame",8)指定控制为BODY_NED 但是此模式不能控制位置
 * 位置控制是NED坐标系
 */
void sendTarget(geometry_msgs::msg::PoseStamped &target)
{
    target.header.stamp = node->get_clock()->now();
    target_pub->publish(target);
}
// 电子围栏设置
std::vector<double> FENCE_ABS{20.1, 20, 33}; // 电子围栏的绝对值
// 计算电子围栏触发情况
bool isFenceTriggered()
{
    return std::abs(current_pose.pose.position.x) > FENCE_ABS[0] ||
           std::abs(current_pose.pose.position.y) > FENCE_ABS[1] ||
           std::abs(current_pose.pose.position.z) > FENCE_ABS[2];
}

void loadWaypoints(const std::string &filepath)
{
    RCLCPP_INFO(node->get_logger(), "=================加载=================");
    YAML::Node config = YAML::LoadFile(filepath);
    if (!config["waypoints"].IsDefined())
    {
        std::cerr << "Waypoints not defined in the YAML file." << std::endl;
        return;
    }
    for (int i = 0; i < 10; i++)
    {
        rclcpp::spin_some(node);                           // ROS2替代ros::spinOnce()，需传入全局节点指针
        rclcpp::sleep_for(std::chrono::milliseconds(100)); // ROS2替代ros::Duration(0.1).sleep()
    }
    RCLCPP_INFO(node->get_logger(), "Current position: x=%f, y=%f, z=%f",
                current_pose.pose.position.x, current_pose.pose.position.y, current_pose.pose.position.z);

    for (const YAML::Node &point : config["waypoints"])
    {
        geometry_msgs::msg::PoseStamped pose;
        double dx = point["x"].as<double>();
        double dy = point["y"].as<double>();
        double dz = point["z"].as<double>();
        double dyaw = point["yaw"].as<double>() * M_PI / 180.0;
        // ROS2需先将msg四元数转换为tf2四元数，再获取偏航角
        tf2::Quaternion q;
        tf2::fromMsg(current_pose.pose.orientation, q); // 将ROS msg四元数转tf2四元数
        double cur_yaw = tf2::getYaw(q);                // ROS2获取偏航角
        pose.pose.orientation = current_pose.pose.orientation;
        if (USE_YAW)
        {
            tf2::Quaternion yaw_q;
            yaw_q.setRPY(0, 0, dyaw + cur_yaw);        // ROS2创建偏航角四元数（roll/pitch=0）
            pose.pose.orientation = tf2::toMsg(yaw_q); // 转换为ROS msg四元数

            RCLCPP_INFO(node->get_logger(), "Use yaw: current=%f, target=%f", cur_yaw, dyaw + cur_yaw);
        }
        if (DEBUG)
        {
            RCLCPP_INFO(node->get_logger(), "相对位置航迹确认: dx=%f, dy=%f, dz=%f, dyaw=%f",
                        dx, dy, dz, USE_YAW ? (dyaw * 180.0 / M_PI) : 0.0);
        }
        // 航机点为相对坐标，需要转换为绝对坐标
        pose.pose.position.x = current_pose.pose.position.x + dx * cos(cur_yaw) - dy * sin(cur_yaw); // 相对起飞点的位姿转绝对(相对上电时的位姿)
        pose.pose.position.y = current_pose.pose.position.y + dx * sin(cur_yaw) + dy * cos(cur_yaw); // 相对起飞点的位姿转绝对(相对上电时的位姿)
        pose.pose.position.z = current_pose.pose.position.z + dz;
        waypoints.push_back(pose);
    }
    RCLCPP_INFO(node->get_logger(), "===============航迹点加载完成===============");
}

void stateCallback(const mavros_msgs::msg::State &msg)
{
    // NOTE 在切换到land模式时，停止任务执行
    if (msg.mode == "AUTO.LAND" && current_state.mode != "AUTO.LAND")
    {
        RCLCPP_INFO(node->get_logger(), "Switched to LAND mode, exiting...");
        gracefulShutdown(0);
        return;
    }
    // 若之前是offboard模式，现在是其他模式，则停止任务执行
    if (current_state.mode == "OFFBOARD" && msg.mode != "OFFBOARD")
    {
        RCLCPP_INFO(node->get_logger(), "Switched out of OFFBOARD mode, exiting...");
        landVehicle(); // 确保 landVehicle() 已适配 ROS2
    }
    current_state = msg; // 直接赋值（引用类型无需解引用）
}

bool updateLastWaypoint(const std::shared_ptr<execute_task::srv::UpdateLastWaypoint::Request> req,
                        std::shared_ptr<execute_task::srv::UpdateLastWaypoint::Response> res)
{
    if (waypoints.empty())
    {
        RCLCPP_WARN(node->get_logger(), "Waypoints vector is empty, cannot update last waypoint.");
        res->success = false;
        return false;
        // waypoints.add(req.new_waypoint);
    }

    // 更新最后一个航迹点
    waypoints.back() = req->new_waypoint;

    double yaw = 0.0;
    if (USE_YAW)
    {
        tf2::Quaternion q;
        tf2::fromMsg(waypoints.back().pose.orientation, q); // 转换msg四元数为tf2四元数
        yaw = tf2::getYaw(q) * 180.0 / M_PI;                // ROS2获取偏航角并转角度
    }

    // 输出最后一个航迹点
    std::cout << "更新最后一个航迹点: \nx=" << waypoints.back().pose.position.x
              << ", \ny=" << waypoints.back().pose.position.y
              << ", \nz=" << waypoints.back().pose.position.z
              << ", \nyaw=" << (USE_YAW ? yaw : 0.0) << std::endl;

    res->success = true;
    return true;
}
void armVehicle()
{
    // 等待连接
    // the setpoint publishing rate MUST be faster than 2Hz
    rclcpp::Rate rate(20.0); // 速率控制用法与ROS1一致
    // wait for FCU connection
    while (rclcpp::ok() && !current_state.connected)
    {
        RCLCPP_INFO_ONCE(node->get_logger(), "Waiting for FCU connection...");
        rclcpp::spin_some(node); // 处理待回调的消息
        rate.sleep();            // ROS2的rclcpp::Rate::sleep()用法与ROS1一致
    }
    RCLCPP_INFO(node->get_logger(), "Connected to FCU");

    // 设置模式和arm
    auto offb_set_mode = std::make_shared<mavros_msgs::srv::SetMode::Request>();
    offb_set_mode->custom_mode = "OFFBOARD"; // ROS1的. → ROS2的->（智能指针访问成员）

    auto arm_cmd = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
    arm_cmd->value = true;

    // 必须先切换到offboard模式，再arm，且是offboard模式的arm
    while (rclcpp::ok())
    {
        if (current_state.mode != "OFFBOARD")
        {
            auto future = set_mode_client->async_send_request(offb_set_mode);
            // 等待服务响应，超时自动返回
            if (rclcpp::spin_until_future_complete(node, future) == rclcpp::FutureReturnCode::SUCCESS &&
                future.get()->mode_sent) // ROS1的response → ROS2的future.get()
            {
                RCLCPP_INFO_ONCE(node->get_logger(), "Offboard enabled");
            }
            else
            {
                RCLCPP_ERROR_ONCE(node->get_logger(), "Failed to set offboard mode");
            }
        }
        else
        {
            if (!current_state.armed)
            {
                auto future = arming_client->async_send_request(arm_cmd);
                if (rclcpp::spin_until_future_complete(node, future) == rclcpp::FutureReturnCode::SUCCESS &&
                    future.get()->success)
                {
                    RCLCPP_INFO_ONCE(node->get_logger(), "Vehicle armed");
                    break; // NOTE 一旦在offboard模式下arm成功，退出循环（逻辑不变）
                }
                else
                {
                    RCLCPP_ERROR_ONCE(node->get_logger(), "Failed to arm vehicle");
                }
            }
            else
            {
                RCLCPP_INFO_ONCE(node->get_logger(), "Vehicle already armed");
                break; // NOTE 一旦在offboard模式下arm成功，退出循环
            }
        }
        sendTarget();
        rclcpp::spin_some(node);
        rate.sleep();
    }
}

void requestUserConfirmation(const geometry_msgs::msg::PoseStamped &target)
{
    // Ctrl+C退出时，降落
    signal(SIGINT, sigintHandler);
    double yaw = 0.0;
    if (USE_YAW)
    {
        // ROS2需先将msg四元数转换为tf2四元数，再获取偏航角
        tf2::Quaternion q;
        tf2::fromMsg(target.pose.orientation, q); // 转换ROS msg四元数→tf2四元数
        yaw = tf2::getYaw(q) * 180.0 / M_PI;      // ROS2获取偏航角并转角度
    }

    std::cout << "下一个lpos: \nx=" << target.pose.position.x
              << ", \ny=" << target.pose.position.y
              << ", \nz=" << target.pose.position.z
              << ", \nyaw=" << (USE_YAW ? yaw : 0.0) // 替换原tf::getYaw的计算结果
              << std::endl;

    std::unique_lock<std::mutex> lock(confirm_mutex);
    std::cout << "是否确认该航迹点？(y/n) default: y" << std::endl;
    std::string input;
    std::getline(std::cin, input);
    // 转换为小写字母
    std::transform(input.begin(), input.end(), input.begin(), ::tolower);
    if (input == "n" || input == "no")
    {
        continue_execution = false;
        std::cout << "Mission aborted." << std::endl;
    }
    else
    {
        continue_execution = true;
        std::cout << "Waypoint confirmed." << std::endl;
    }
    std::cout << "用户确认输入" << std::endl;
    std::cout << std::flush; // 强制刷新
    user_confirmed = true;
    confirm_cv.notify_one(); // 通知主循环
}

int arrive_count = 5; // 到达目标点的计数, 连续5次到达才算到达

// 判断是否到达A类目标点
bool isAtWaypoint(const geometry_msgs::msg::PoseStamped &target)
{
    // 计算当前位置与目标点的距离
    double dx = current_pose.pose.position.x - target.pose.position.x;
    double dy = current_pose.pose.position.y - target.pose.position.y;
    double dz = current_pose.pose.position.z - target.pose.position.z;
    double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
    // 如果距离小于某个阈值，且姿态角度接近，速度接近0，则认为到达目标点
    double yaw, pitch, roll;
    tf2::Quaternion q;
    tf2::fromMsg(current_pose.pose.orientation, q);
    // 步骤2：用tf2::Matrix3x3获取欧拉角（YPR顺序与ROS1的getEulerYPR一致）
    tf2::Matrix3x3 m(q);
    m.getRPY(roll, pitch, yaw); // ROS2的getRPY返回roll/pitch/yaw，与ROS1的getEulerYPR等价

    double dyaw = 0;
    if (USE_YAW)
    {
        tf2::Quaternion q_target;
        tf2::fromMsg(target.pose.orientation, q_target);
        double target_yaw = tf2::getYaw(q_target);

        dyaw = std::abs(yaw - target_yaw);
        if (dyaw > M_PI)
        {
            dyaw = 2 * M_PI - dyaw;
        }
    }
    std::cout << "debug:" << DEBUG << std::endl;
    if (DEBUG)
    {

        // ROS_INFO_STREAM("\rDistance to waypoint: " << distance << ", Yaw difference: " << dyaw);
        // std::cout << "\rDistance to waypoint: " << distance << ", Yaw difference: " << dyaw << std::flush;
        std::cout << "\r空间距离差异(m): \t" << distance << "\t偏航角差异(度): \t" << dyaw * 180.0 / M_PI << std::flush;
        // ROS_INFO("Distance to waypoint: %f", distance);
        // if (USE_YAW)
        //     // ROS_INFO("Yaw difference: %f", dyaw);
    }
    if (distance < ARRIVAL_DIST && (!USE_YAW || dyaw < ARRIVAL_YAW))
    {
        arrive_count--;
        if (arrive_count == 0)
        {
            arrive_count = 5;
            std::cout << std::endl;
            return true;
        }
        else
        {
            return false;
        }
    }
    return false;
    // return distance < ARRIVAL_DIST && (!USE_YAW || dyaw < ARRIVAL_YAW);
}
// 计算B类目标点，计算target与current_pose的距离，根据最大速度限制，计算下一个点的位置并发布
geometry_msgs::msg::PoseStamped calculateNextWaypoint(const geometry_msgs::msg::PoseStamped &target)
{
    geometry_msgs::msg::PoseStamped next_waypoint = target;

    // 计算当前位置与目标点的距离
    double dx = current_pose.pose.position.x - target.pose.position.x;
    double dy = current_pose.pose.position.y - target.pose.position.y;
    double dz = current_pose.pose.position.z - target.pose.position.z;
    double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
    // 计算下一个点的位置
    if (distance > MAX_XYZ_VEL)
    {
        next_waypoint.pose.position.x = current_pose.pose.position.x + MAX_XYZ_VEL * dx / distance;
        next_waypoint.pose.position.y = current_pose.pose.position.y + MAX_XYZ_VEL * dy / distance;
        next_waypoint.pose.position.z = current_pose.pose.position.z + MAX_XYZ_VEL * dz / distance;
    }
    if (USE_YAW)
    { // 计算下一个点的姿态角度
        tf2::Quaternion q_target;
        tf2::fromMsg(target.pose.orientation, q_target);
        double yaw = tf2::getYaw(q_target);

        // 当前偏航角
        tf2::Quaternion q_current;
        tf2::fromMsg(current_pose.pose.orientation, q_current);
        double yaw_current = tf2::getYaw(q_current);

        double dyaw = yaw - yaw_current;
        if (dyaw > M_PI)
        {
            dyaw -= 2 * M_PI;
        }
        else if (dyaw < -M_PI)
        {
            dyaw += 2 * M_PI;
        }
        if (std::abs(dyaw) > MAX_YAW_RATE)
        {
            tf2::Quaternion yaw_q;
            yaw_q.setRPY(0, 0, yaw_current + MAX_YAW_RATE);     // ROS2创建偏航角四元数
            next_waypoint.pose.orientation = tf2::toMsg(yaw_q); // 转换为ROS msg四元数
        }
    }
    next_waypoint.header.stamp = node->get_clock()->now(); // 全局节点指针获取当前时间
    return next_waypoint;
}

void executeTask()
{
    rclcpp::Rate loop_rate(10.0);
    // arm无人机
    armVehicle();
    geometry_msgs::msg::PoseStamped pre_target = current_pose;
    // geometry_msgs::PoseStamped pre_target = waypoints[0];//NOTE 直接起飞到第一个航迹点，第一个确认是假的确认，因为这一句的存在。
    // 进入循环，执行任务
    for (size_t i = 0; rclcpp::ok() && i < waypoints.size(); ++i)
    {
        geometry_msgs::msg::PoseStamped target = waypoints[i];
        // 暂停并请求用户确认
        // 启动一个线程来请求用户确认
        std::thread confirmation_thread(&requestUserConfirmation, target);
        // 发送当前目标点，并在后台持续发送，直到用户确认
        while (!user_confirmed.load())
        {
            // sendTarget(); // 发送此时原地的目标点
            sendTarget(pre_target); // 发送上一个目标点，即原地
            RCLCPP_INFO_ONCE(node->get_logger(), "等待用户确认...");
            std::cout << std::flush; // 强制刷新
            rclcpp::spin_some(node);
            loop_rate.sleep();
        }
        user_confirmed.store(false); // 重置用户确认标志

        // 用户确认后，开始执行任务
        if (!continue_execution)
        {
            RCLCPP_INFO(node->get_logger(), "退出任务...");
            confirmation_thread.join(); // 强制join，回收线程
            landVehicle();
        }
        // 等待用户确认线程完成
        confirmation_thread.join();

        // 判断是否到达目标点A类
        // 计算下一个点B类坐标，发送到制导系统
        while (!isAtWaypoint(target))
        {
            RCLCPP_INFO_ONCE(node->get_logger(), "Moving to next waypoint...");
            // geometry_msgs::PoseStamped next_waypoint = calculateNextWaypoint(target);
            // sendTarget(next_waypoint);XXX
            sendTarget(target);
            rclcpp::spin_some(node);
            loop_rate.sleep();
        }
        RCLCPP_INFO(node->get_logger(), "抵达航迹点: %zu", i);
        // 如果到达，继续下一个点，否则继续当前点
        pre_target = target;
    }
    // 执行完所有航迹点后，降落
    landVehicle();
}

void landVehicle()
{
    // 切换到AUTO.LAND模式
    auto land_set_mode = std::make_shared<mavros_msgs::srv::SetMode::Request>();
    land_set_mode->custom_mode = "AUTO.LAND"; // . → ->（智能指针访问成员）
    int count = 0;

    while (rclcpp::ok())
    {
        if (current_state.mode != "AUTO.LAND")
        {
            auto future = set_mode_client->async_send_request(land_set_mode);
            if (rclcpp::spin_until_future_complete(node, future) == rclcpp::FutureReturnCode::SUCCESS &&
                future.get()->mode_sent)
            {
                RCLCPP_INFO_ONCE(node->get_logger(), "Switched to LAND mode");
                break;
            }
            else
            {
                RCLCPP_ERROR(node->get_logger(), "Failed to set LAND mode");
            }
        }
        rclcpp::spin_some(node);
        if (count++ > 10)
        {
            RCLCPP_ERROR(node->get_logger(), "Failed to switch to LAND mode");
            break;
        }
    }

    // rclcpp::shutdown();
    // exit(0);
}

void lposeCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    current_pose = *msg;
    if (isFenceTriggered())
    {
        RCLCPP_WARN(node->get_logger(), "电子围栏触发，任务失败, landing...");
        landVehicle(); // 调用已适配ROS2的landVehicle
    }
}

/**
 * 执行前的初始化
 * 发送若干位置，vision_pose初始化导航的初始位置
 * 启动导航launch文件，并检查是否成功
 */
void init(std::shared_ptr<rclcpp::Node> node)
{
    // 启动导航launch文件，并检查是否成功

    rclcpp::sleep_for(std::chrono::seconds(1));
    // 检查vins_sim节点是否存在
    if (system("ros2 node list | grep vins_sim") == 0)
    {
        RCLCPP_INFO(node->get_logger(), "Vins node started");
    }
    else
    {
        RCLCPP_ERROR(node->get_logger(), "Vins node not started");
        // rclcpp::shutdown(); // 如需退出可启用
        // exit(0);
    }

    // 发送若干/mavros/vision_pose/pose，初始化视觉导航的初始位置
    auto vins_pub = node->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/mavros/vision_pose/pose",
        1);

    geometry_msgs::msg::PoseStamped vins_pose;
    vins_pose.header.frame_id = "map"; // 坐标系不变
    vins_pose.pose.position.x = 0;
    vins_pose.pose.position.y = 0;
    vins_pose.pose.position.z = current_pose.pose.position.z; // 复用当前高度
    tf2::Quaternion q;
    q.setRPY(0, 0, 90 * M_PI / 180.0);          // 90度转弧度，创建偏航角四元数
    vins_pose.pose.orientation = tf2::toMsg(q); // 转换为ROS2消息四元数

    for (int i = 0; i < 20; i++)
    {
        vins_pose.header.stamp = node->get_clock()->now();
        vins_pub->publish(vins_pose);
        rclcpp::sleep_for(std::chrono::milliseconds(50)); // 20Hz = 50ms/次
    }
}

void gracefulShutdown(int exit_code = 0)
{
    // 1. 首先标记任务停止，防止新的任务循环执行
    continue_execution = false;
    user_confirmed.store(true); // 唤醒可能阻塞的用户确认线程

    // 2. 安全降落无人机（如果未处于降落/已落地状态）
    if (node && current_state.mode != "AUTO.LAND" && current_state.armed)
    {
        RCLCPP_INFO(node->get_logger(), "[Shutdown] Landing vehicle safely...");
        landVehicle();
    }

    // 3. 等待所有后台线程结束（防止僵尸线程）
    static std::mutex thread_mutex;
    std::lock_guard<std::mutex> thread_lock(thread_mutex);
    RCLCPP_INFO(node->get_logger(), "[Shutdown] Waiting for all threads to finish...");

    // 4. 显式释放ROS2资源（订阅者/发布者/服务）
    RCLCPP_INFO(node->get_logger(), "[Shutdown] Releasing ROS2 resources...");
    if (state_sub)
    {
        state_sub.reset(); // 销毁状态订阅者
    }
    if (local_pos_sub)
    {
        local_pos_sub.reset(); // 销毁位置订阅者
    }
    if (target_pub)
    {
        target_pub.reset(); // 销毁目标点发布者
    }
    if (arming_client)
    {
        arming_client.reset(); // 销毁解锁客户端
    }
    if (set_mode_client)
    {
        set_mode_client.reset(); // 销毁模式设置客户端
    }
    if (land_client)
    {
        land_client.reset(); // 销毁降落客户端
    }
    // 销毁更新航迹点服务端
    static rclcpp::Service<execute_task::srv::UpdateLastWaypoint>::SharedPtr service = nullptr;
    if (service)
    {
        service.reset();
    }

    // 5. 清理全局数据结构
    RCLCPP_INFO(node->get_logger(), "[Shutdown] Clearing global data...");
    waypoints.clear();                                // 清空航迹点
    waypoints.shrink_to_fit();                        // 释放vector内存
    current_pose = geometry_msgs::msg::PoseStamped(); // 重置当前位置
    current_state = mavros_msgs::msg::State();        // 重置当前状态
    arrive_count = 5;                                 // 重置到达计数

    // 6. 重置原子变量和标志位
    user_confirmed.store(false);
    continue_execution = true; // 重置执行标志（便于后续复用）

    // 7. 解除SIGINT信号绑定（避免重复触发）
    signal(SIGINT, SIG_DFL);

    // 8. 安全关闭ROS2节点
    if (rclcpp::ok())
    {
        RCLCPP_INFO(node->get_logger(), "[Shutdown] Shutting down ROS2 node...");
        rclcpp::shutdown();
    }

    // 9. 重置全局节点指针
    node.reset();

    RCLCPP_INFO_STREAM(rclcpp::get_logger("shutdown"),
                       "[Shutdown] All resources released, exit with code: " << exit_code);
    exit(exit_code); // 退出进程
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    // Ctrl+C退出时，降落
    signal(SIGINT, sigintHandler);
    node = rclcpp::Node::make_shared("execute_task_node");
    // 中文显示
    std::locale::global(std::locale(""));

    // 先声明参数
    node->declare_parameter("DEBUG", false);
    node->declare_parameter("START_VINS", false);
    node->declare_parameter("USE_YAW", false);
    node->declare_parameter("MAX_XYZ_VEL", 0.5);
    node->declare_parameter("MAX_YAW_RATE", 0.1);
    node->declare_parameter("ARRIVAL_DIST", 0.1);
    node->declare_parameter("ARRIVAL_YAW", 0.05);
    node->declare_parameter("waypoints_filepath", "error_path_not_set");
    node->declare_parameter("FENCE_ABS", std::vector<double>{10.0, 10.0, 5.0});

    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();

    state_sub = node->create_subscription<mavros_msgs::msg::State>(
        "mavros/state",                                  // 话题名与ROS1一致
        10,                                              // 队列大小与ROS1一致
        std::bind(&stateCallback, std::placeholders::_1) // 绑定已适配的回调
    );
    // 订阅本地位置
    local_pos_sub = node->create_subscription<geometry_msgs::msg::PoseStamped>(
        "mavros/local_position/pose",
        qos,
        std::bind(&lposeCallback, std::placeholders::_1));

    target_pub = node->create_publisher<geometry_msgs::msg::PoseStamped>(
        "mavros/setpoint_position/local", 10);
    arming_client = node->create_client<mavros_msgs::srv::CommandBool>("mavros/cmd/arming");
    set_mode_client = node->create_client<mavros_msgs::srv::SetMode>("mavros/set_mode");
    land_client = node->create_client<mavros_msgs::srv::CommandBool>("mavros/cmd/land");
    auto service = node->create_service<execute_task::srv::UpdateLastWaypoint>(
        "update_last_waypoint",
        std::bind(&updateLastWaypoint, std::placeholders::_1, std::placeholders::_2));
    // 从launch文件的参数中加载DEBUG标志
    node->get_parameter_or("DEBUG", DEBUG, false);
    node->get_parameter_or("START_VINS", START_VINS, false);
    node->get_parameter_or("USE_YAW", USE_YAW, false);
    node->get_parameter_or("MAX_XYZ_VEL", MAX_XYZ_VEL, 0.5); // 默认值与原代码一致
    node->get_parameter_or("MAX_YAW_RATE", MAX_YAW_RATE, 0.1);
    node->get_parameter_or("ARRIVAL_DIST", ARRIVAL_DIST, 0.1);
    node->get_parameter_or("ARRIVAL_YAW", ARRIVAL_YAW, 0.05);
    std::string filepath;
    node->get_parameter_or("waypoints_filepath", filepath, std::string("./waypoints.txt"));
    // 获取电子围栏参数（数组）
    node->get_parameter_or("FENCE_ABS", FENCE_ABS, std::vector<double>{10.0, 10.0, 5.0});

    RCLCPP_INFO(node->get_logger(), "实际加载的航迹点路径: [%s]", filepath.c_str());
    RCLCPP_INFO(node->get_logger(), "DEBUG开启状态: [%d]", DEBUG);
    if (DEBUG)
    {
        RCLCPP_INFO(node->get_logger(), "DEBUG mode enabled");
        RCLCPP_INFO(node->get_logger(), "Start VINS: %s", START_VINS ? "true" : "false");
        RCLCPP_INFO(node->get_logger(), "Use yaw: %s", USE_YAW ? "true" : "false");
        RCLCPP_INFO(node->get_logger(), "Max XYZ velocity: %f", MAX_XYZ_VEL);
        RCLCPP_INFO(node->get_logger(), "Max yaw rate: %f", MAX_YAW_RATE);
        RCLCPP_INFO(node->get_logger(), "Arrival dist: %f", ARRIVAL_DIST);
        RCLCPP_INFO(node->get_logger(), "Arrival yaw: %f", ARRIVAL_YAW);
        RCLCPP_INFO(node->get_logger(), "Waypoints file path: %s", filepath.c_str());
        RCLCPP_INFO(node->get_logger(), "Fence: x=%f, y=%f, z=%f", FENCE_ABS[0], FENCE_ABS[1], FENCE_ABS[2]);
    }

    current_state.mode = "AUTO.LAND";

    /**
     * 1.必须先初始化，发送10帧fake vins pose 把飞控的位置来回到0,0,z(激光高度计的高度)；以便后续加载任务的相对坐标
     * 2.加载任务点，任务点为相对坐标，相对于当前位置的坐标，这一步转会为绝对坐标
     * 3.执行任务
     *      - a. 视觉导航程序需要在移动中初始化，初始化后才会持续发送位置信息，因此存在一段真空期：从发送fake位置后到初始化完成之间
     *      - 无人机要移动才能让视觉导航初始化，因此在真空期内，无人机的导航制导不可靠：只有imu和激光高度计
     *      - 真空期不可超过5s，否则会导致控制模式切换至高度模式，无法继续执行任务
     *      - 权宜之计：启动视觉导航程序后直接起飞到第一个航迹点，令视觉导航在移动中初始化
     */
    if (START_VINS)
    {
        init(node); // 传入ROS2节点指针
        RCLCPP_INFO(node->get_logger(), "初始化完成：发送假定初始位置并检查VINS存活");
    }
    loadWaypoints(filepath);
    executeTask();
    gracefulShutdown(0);
    return 0;
}
