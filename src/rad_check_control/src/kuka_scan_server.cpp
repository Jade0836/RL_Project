#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "kdl_parser/kdl_parser.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

#include "rad_check_interfaces/action/scan_request.hpp"

#include "kdl_control.h"
#include "kdl_planner.h"
#include "kdl_robot.h"

using ScanRequest = rad_check_interfaces::action::ScanRequest;
using GoalHandle = rclcpp_action::ServerGoalHandle<ScanRequest>;
using FloatArray = std_msgs::msg::Float64MultiArray;

class KukaScanServer : public rclcpp::Node
{
public:
    KukaScanServer() : Node("kuka_scan_server")
    {
        declare_parameter("Kpp", 100.0);
        declare_parameter("Kdp", 20.0);
        declare_parameter("Kpo", 100.0);
        declare_parameter("Kdo", 20.0);
        declare_parameter("Kpn", 25.0);
        declare_parameter("Kdn", 10.0);
        declare_parameter("Kp_jnt", 64.0);
        declare_parameter("Kd_jnt", 16.0);
        declare_parameter("scan_center_x", -0.55);
        declare_parameter("scan_center_y", 0.0);
        declare_parameter("scan_height", 0.35);
        declare_parameter("scan_radius", 0.12);
        declare_parameter("hotspot_active", false);
        declare_parameter("hotspot_offset_x", 0.06);
        declare_parameter("hotspot_offset_y", -0.04);
        declare_parameter("clearance_threshold", 0.10);
        declare_parameter("cartridge_mass", 0.40);

        kpp_ = get_parameter("Kpp").as_double();
        kdp_ = get_parameter("Kdp").as_double();
        kpo_ = get_parameter("Kpo").as_double();
        kdo_ = get_parameter("Kdo").as_double();
        kpn_ = get_parameter("Kpn").as_double();
        kdn_ = get_parameter("Kdn").as_double();
        kp_jnt_ = get_parameter("Kp_jnt").as_double();
        kd_jnt_ = get_parameter("Kd_jnt").as_double();

        scan_center_ << get_parameter("scan_center_x").as_double(),
                        get_parameter("scan_center_y").as_double(),
                        get_parameter("scan_height").as_double();
        scan_radius_ = get_parameter("scan_radius").as_double();
        hotspot_active_ = get_parameter("hotspot_active").as_bool();
        hotspot_ox_ = get_parameter("hotspot_offset_x").as_double();
        hotspot_oy_ = get_parameter("hotspot_offset_y").as_double();
        clearance_threshold_ = get_parameter("clearance_threshold").as_double();
        cartridge_mass_ = get_parameter("cartridge_mass").as_double();

        p_home_ << scan_center_(0), 0.28, 0.59;
        p_via_ << -1.05, 0.62, 0.48;
        p_cask_ << -0.55, 1.18, 0.28;
        p_scan_start_ << scan_center_(0) - scan_radius_, scan_center_(1), scan_center_(2);
        p_pick_xy_ << scan_center_(0) - 0.165, scan_center_(1);

        q_home_.resize(7);
        q_home_ << M_PI / 2.0, -0.1333, 0.0, -1.5594, 0.0, 1.7155, 0.0;
        q_homing_start_ = Eigen::VectorXd::Zero(7);
        q_homing_target_ = q_home_;
        joint_pos_.assign(7, 0.0);
        joint_vel_.assign(7, 0.0);

        for (int i = 0; i < 7; ++i) {
            joint_index_["joint_a" + std::to_string(i + 1)] = i;
        }

        auto desc_qos = rclcpp::QoS(1).transient_local().reliable();
        desc_sub_ = create_subscription<std_msgs::msg::String>(
            "/robot_description", desc_qos,
            std::bind(&KukaScanServer::descriptionCallback, this, std::placeholders::_1));

        joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10,
            std::bind(&KukaScanServer::jointCallback, this, std::placeholders::_1));

        magnet_state_sub_ = create_subscription<std_msgs::msg::String>(
            "/kuka/magnet/state", 10,
            std::bind(&KukaScanServer::magnetStateCallback, this, std::placeholders::_1));

        cam_sub_ = create_subscription<sensor_msgs::msg::Image>(
            "/kuka/scan_camera/image_raw", 10,
            std::bind(&KukaScanServer::cameraCallback, this, std::placeholders::_1));

        cmd_pub_ = create_publisher<FloatArray>("/effort_controller/commands", 10);
        attach_pub_ = create_publisher<std_msgs::msg::Empty>("/kuka/magnet/attach", 10);
        detach_pub_ = create_publisher<std_msgs::msg::Empty>("/kuka/magnet/detach", 10);
        rad_pub_ = create_publisher<std_msgs::msg::Float32>("/rad_check/radiation_rate", 10);
        err_pub_ = create_publisher<std_msgs::msg::Float32>("/rad_check/ee_error", 10);
        status_pub_ = create_publisher<std_msgs::msg::String>("/rad_check/scan_status", 10);

        action_server_ = rclcpp_action::create_server<ScanRequest>(
            this, "/rad_check/scan",
            std::bind(&KukaScanServer::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
            std::bind(&KukaScanServer::handleCancel, this, std::placeholders::_1),
            std::bind(&KukaScanServer::handleAccepted, this, std::placeholders::_1));

        RCLCPP_INFO(get_logger(), "KUKA scan server ready (hotspot_active=%s, threshold=%.2f uSv/h)",
                    hotspot_active_ ? "true" : "false", clearance_threshold_);
    }

private:
    enum class State {
        HOMING,
        IDLE,
        PICK_APPROACH,
        PICK_ALIGN,
        PICK_DESCEND,
        PICK_GRASP,
        PICK_LIFT,
        PLACE_SWING,
        PLACE_APPROACH,
        PLACE_DESCEND,
        PLACE_RELEASE,
        PLACE_RETREAT,
        RETURN_SWING,
        SCAN_APPROACH,
        SCANNING,
        RETURNING
    };

    void startSegment(State next_state,
                      const Eigen::Vector3d &p_from,
                      const Eigen::Vector3d &p_to,
                      double yaw_from,
                      double yaw_to,
                      double duration)
    {
        seg_p_start_ = p_from;
        seg_p_end_ = p_to;
        seg_yaw_start_ = yaw_from;
        seg_yaw_end_ = yaw_to;
        seg_duration_ = duration;
        linear_planner_ = KDLPlanner(duration, 0.5, p_from, p_to);
        phase_t_ = 0.0;
        magnet_triggered_ = false;
        state_ = next_state;
    }

    std::string stateName(State st) const
    {
        switch (st) {
            case State::HOMING: return "HOMING";
            case State::IDLE: return "IDLE";
            case State::PICK_APPROACH: return "PICK_APPROACH";
            case State::PICK_ALIGN: return "PICK_ALIGN";
            case State::PICK_DESCEND: return "PICK_DESCEND";
            case State::PICK_GRASP: return "PICK_GRASP";
            case State::PICK_LIFT: return "PICK_LIFT";
            case State::PLACE_SWING: return "PLACE_SWING";
            case State::PLACE_APPROACH: return "PLACE_APPROACH";
            case State::PLACE_DESCEND: return "PLACE_DESCEND";
            case State::PLACE_RELEASE: return "PLACE_RELEASE";
            case State::PLACE_RETREAT: return "PLACE_RETREAT";
            case State::RETURN_SWING: return "RETURN_SWING";
            case State::SCAN_APPROACH: return "SCAN_APPROACH";
            case State::SCANNING: return "SCANNING";
            case State::RETURNING: return "RETURNING";
        }
        return "IDLE";
    }

    bool effortControllerReady() const
    {
        auto subs = get_subscriptions_info_by_topic("/effort_controller/commands");
        for (const auto &info : subs) {
            if (info.node_name() == "effort_controller") {
                return true;
            }
        }
        return false;
    }

    void magnetStateCallback(const std_msgs::msg::String::SharedPtr msg)
    {
        magnet_attached_ = (msg->data == "attached");
        if (msg->data == "detached") {
            magnet_seen_detached_ = true;
        } else if (magnet_attached_ && !want_attached_) {
            detach_pub_->publish(std_msgs::msg::Empty{});
        }
    }

    Eigen::Vector2d clampPickXY(double tx, double ty) const
    {
        tx = std::clamp(tx, scan_center_(0) - 0.30, scan_center_(0) + 0.18);
        ty = std::clamp(ty, scan_center_(1) - 0.15, scan_center_(1) + 0.18);
        double dx = tx - (-0.55);
        double dy = ty - 0.62;
        double r = std::hypot(dx, dy);
        constexpr double max_pick_reach = 0.765;
        if (r > max_pick_reach) {
            double scale = max_pick_reach / r;
            tx = -0.55 + dx * scale;
            ty = 0.62 + dy * scale;
        }
        return Eigen::Vector2d(tx, ty);
    }

    void cameraCallback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        if (state_ != State::PICK_ALIGN) {
            return;
        }
        const int w = static_cast<int>(msg->width);
        const int h = static_cast<int>(msg->height);
        if (w <= 0 || h <= 0) {
            return;
        }
        const bool is_rgb = (msg->encoding == "rgb8");
        const bool is_bgr = (msg->encoding == "bgr8");
        if (!is_rgb && !is_bgr) {
            return;
        }
        if (msg->step < static_cast<uint32_t>(w * 3) ||
            msg->data.size() < static_cast<size_t>(h) * msg->step) {
            return;
        }

        ++cam_seq_;
        const int total = w * h;
        std::vector<uint8_t> mask(static_cast<size_t>(total), 0);

        for (int v = 0; v < h; ++v) {
            const uint8_t *row = msg->data.data() + static_cast<size_t>(v) * msg->step;
            for (int u = 0; u < w; ++u) {
                const uint8_t *px = row + u * 3;
                int r = is_rgb ? static_cast<int>(px[0]) : static_cast<int>(px[2]);
                int g = static_cast<int>(px[1]);
                int b = is_rgb ? static_cast<int>(px[2]) : static_cast<int>(px[0]);
                if (r >= 208 && g >= 214 && b >= 220 &&
                    b >= r + 4 && (b - r) <= 28 && g >= r + 2) {
                    mask[static_cast<size_t>(v * w + u)] = 1;
                }
            }
        }

        std::vector<uint8_t> visited(static_cast<size_t>(total), 0);
        std::vector<int> queue;
        queue.reserve(2048);

        int best_count = 0;
        int best_u_min = w;
        int best_u_max = -1;
        int best_v_min = h;
        int best_v_max = -1;

        const int du4[4] = {-1, 1, 0, 0};
        const int dv4[4] = {0, 0, -1, 1};

        for (int idx = 0; idx < total; ++idx) {
            if (!mask[static_cast<size_t>(idx)] || visited[static_cast<size_t>(idx)]) {
                continue;
            }
            queue.clear();
            queue.push_back(idx);
            visited[static_cast<size_t>(idx)] = 1;
            int u_min = w;
            int u_max = -1;
            int v_min = h;
            int v_max = -1;
            size_t head = 0;
            while (head < queue.size()) {
                int cur = queue[head++];
                int cv = cur / w;
                int cu = cur - cv * w;
                if (cu < u_min) u_min = cu;
                if (cu > u_max) u_max = cu;
                if (cv < v_min) v_min = cv;
                if (cv > v_max) v_max = cv;
                for (int k = 0; k < 4; ++k) {
                    int nu = cu + du4[k];
                    int nv = cv + dv4[k];
                    if (nu >= 0 && nu < w && nv >= 0 && nv < h) {
                        int nidx = nv * w + nu;
                        if (mask[static_cast<size_t>(nidx)] && !visited[static_cast<size_t>(nidx)]) {
                            visited[static_cast<size_t>(nidx)] = 1;
                            queue.push_back(nidx);
                        }
                    }
                }
            }
            int cnt = static_cast<int>(queue.size());
            if (cnt > best_count) {
                best_count = cnt;
                best_u_min = u_min;
                best_u_max = u_max;
                best_v_min = v_min;
                best_v_max = v_max;
            }
        }

        int du = best_u_max - best_u_min;
        int dv = best_v_max - best_v_min;
        bool clipped = (best_u_min <= 2 || best_u_max >= w - 3 ||
                        best_v_min <= 2 || best_v_max >= h - 3);
        bool full_ok = (best_count >= 120 && du >= 18 && dv >= 18);
        bool edge_ok = (clipped && best_count >= 40 &&
                        std::max(du, dv) >= 14 && std::min(du, dv) >= 4);

        if (full_ok || edge_ok) {
            cam_u_ = 0.5 * static_cast<double>(best_u_min + best_u_max);
            cam_v_ = 0.5 * static_cast<double>(best_v_min + best_v_max);
            cam_w_ = w;
            cam_h_ = h;
            cam_clipped_ = clipped;
            cam_target_valid_ = true;
        } else {
            cam_target_valid_ = false;
        }
    }

    bool projectPixelToWorldXY(double u, double v, int w, int h,
                               double z_plane, Eigen::Vector2d &xy_out) const
    {
        if (!robot_ || w <= 0 || h <= 0) {
            return false;
        }
        KDL::Frame f_ee = robot_->getEEFrame();
        KDL::Frame f_tip_cam(KDL::Rotation::RotY(-1.72), KDL::Vector(0.036, 0.0, -0.032));
        KDL::Frame f_w_cam = f_ee * f_tip_cam;

        double f = (0.5 * static_cast<double>(w)) / std::tan(0.85 * 0.5);
        double cx = 0.5 * static_cast<double>(w - 1);
        double cy = 0.5 * static_cast<double>(h - 1);
        KDL::Vector ray_cam(1.0, -(u - cx) / f, -(v - cy) / f);
        KDL::Vector ray_w = f_w_cam.M * ray_cam;

        if (ray_w.z() >= -0.1) {
            return false;
        }
        double t = (z_plane - f_w_cam.p.z()) / ray_w.z();
        if (t <= 0.05 || t > 1.5) {
            return false;
        }
        KDL::Vector hit = f_w_cam.p + t * ray_w;
        xy_out = clampPickXY(hit.x(), hit.y());
        return true;
    }

    void descriptionCallback(const std_msgs::msg::String::SharedPtr msg)
    {
        if (robot_) {
            return;
        }
        KDL::Tree tree;
        if (!kdl_parser::treeFromString(msg->data, tree)) {
            RCLCPP_ERROR(get_logger(), "Failed to parse KDL tree from /robot_description");
            return;
        }
        robot_ = std::make_shared<KDLRobot>(tree);
        robot_->addEE(KDL::Frame::Identity());
        controller_ = std::make_shared<KDLController>(*robot_);
        RCLCPP_INFO(get_logger(), "KDL robot model initialized (%u joints)", robot_->getNrJnts());
    }

    void jointCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        bool matched = false;
        for (size_t i = 0; i < msg->name.size(); ++i) {
            auto it = joint_index_.find(msg->name[i]);
            if (it != joint_index_.end()) {
                int idx = it->second;
                if (i < msg->position.size()) joint_pos_[idx] = msg->position[i];
                if (i < msg->velocity.size()) joint_vel_[idx] = msg->velocity[i];
                matched = true;
            }
        }
        if (!matched) {
            return;
        }
        sim_time_ = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        joint_state_ready_ = true;
        controlStep();
    }

    rclcpp_action::GoalResponse handleGoal(
        const rclcpp_action::GoalUUID &,
        std::shared_ptr<const ScanRequest::Goal>)
    {
        if (!robot_ || !joint_state_ready_ || state_ != State::IDLE) {
            return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandle>)
    {
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void handleAccepted(const std::shared_ptr<GoalHandle> goal_handle)
    {
        active_goal_ = goal_handle;
        auto goal = goal_handle->get_goal();
        has_sample_ = goal->has_sample;

        if (std::abs(goal->tray_x) < 1e-3f && std::abs(goal->tray_y) < 1e-3f) {
            p_pick_xy_ << scan_center_(0) - 0.165, scan_center_(1);
        } else {
            p_pick_xy_ = clampPickXY(static_cast<double>(goal->tray_x),
                                     static_cast<double>(goal->tray_y));
        }
        p_pick_nominal_ = p_pick_xy_;

        peak_dose_ = 0.0;
        current_dose_ = 0.0;
        payload_mass_ = 0.0;
        want_attached_ = false;
        feedback_counter_ = 0;
        align_iter_ = 0;
        align_search_idx_ = 0;
        align_found_ = false;
        align_fallback_move_ = false;
        align_moving_ = false;
        align_wait_t_ = 0.0;
        cam_target_valid_ = false;

        Eigen::Vector3d cur_p = toEigen(robot_->getEEFrame().p);
        if (has_sample_) {
            Eigen::Vector3d p_pick_above(p_pick_xy_(0), p_pick_xy_(1), 0.38);
            startSegment(State::PICK_APPROACH, cur_p, p_pick_above, yaw_home_, yaw_home_, 2.2);
            RCLCPP_INFO(get_logger(), "Starting pick-and-place + scan (tray=(%.3f, %.3f))",
                        p_pick_xy_(0), p_pick_xy_(1));
        } else {
            startSegment(State::SCAN_APPROACH, cur_p, p_scan_start_, yaw_home_, yaw_scan_, 2.8);
            RCLCPP_INFO(get_logger(), "Starting re-scan (no sample recovery)");
        }
    }

    void controlStep()
    {
        if (!robot_ || !joint_state_ready_) {
            return;
        }

        robot_->update(joint_pos_, joint_vel_);

        if (magnet_attached_ && !want_attached_) {
            detach_pub_->publish(std_msgs::msg::Empty{});
        }

        if (!homing_started_) {
            if (!effortControllerReady()) {
                return;
            }
            detach_pub_->publish(std_msgs::msg::Empty{});
            q_homing_start_ = robot_->getJntValues();
            if (std::abs(q_homing_start_(0) - q_home_(0)) > 0.35 &&
                std::abs(q_homing_start_(1)) > 0.45) {
                homing_lift_stage_ = true;
                q_homing_target_ = Eigen::VectorXd::Zero(7);
                q_homing_target_(0) = q_homing_start_(0);
            } else {
                homing_lift_stage_ = false;
                q_homing_target_ = q_home_;
            }
            double max_dq = (q_homing_target_ - q_homing_start_).cwiseAbs().maxCoeff();
            t_homing_active_ = std::max(t_homing_, 2.2 * max_dq);
            homing_planner_ = KDLPlanner(t_homing_active_, 0.5, Eigen::Vector3d::Zero(), Eigen::Vector3d::Ones());
            last_sim_time_ = sim_time_;
            phase_t_ = 0.0;
            homing_wait_t_ = 0.0;
            homing_started_ = true;
            state_ = State::HOMING;
            RCLCPP_INFO(get_logger(),
                        "Starting HOMING from q=[%.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f] (T=%.2fs, lift=%s)",
                        q_homing_start_(0), q_homing_start_(1), q_homing_start_(2), q_homing_start_(3),
                        q_homing_start_(4), q_homing_start_(5), q_homing_start_(6),
                        t_homing_active_, homing_lift_stage_ ? "true" : "false");
        }

        double dt = sim_time_ - last_sim_time_;
        if (dt < 0.0 || dt > 0.1) {
            dt = 0.0;
        }
        last_sim_time_ = sim_time_;

        if (active_goal_ && active_goal_->is_canceling()) {
            want_attached_ = false;
            if (payload_mass_ > 0.0 || magnet_attached_) {
                detach_pub_->publish(std_msgs::msg::Empty{});
                payload_mass_ = 0.0;
            }
            auto res = std::make_shared<ScanRequest::Result>();
            res->cleared = false;
            res->peak_dose = static_cast<float>(peak_dose_);
            res->message = "Scan canceled";
            active_goal_->canceled(res);
            active_goal_.reset();

            Eigen::Vector3d cur_p = toEigen(robot_->getEEFrame().p);
            if (state_ == State::PLACE_DESCEND || state_ == State::PLACE_RELEASE) {
                Eigen::Vector3d p_cask_retreat(p_cask_(0), p_cask_(1), 0.45);
                startSegment(State::PLACE_RETREAT, cur_p, p_cask_retreat, cur_yaw_, yaw_cask_, 1.5);
            } else if (state_ == State::PLACE_APPROACH || state_ == State::PLACE_RETREAT ||
                       state_ == State::RETURN_SWING ||
                       (state_ == State::PLACE_SWING && cur_p(1) > 0.50)) {
                startSegment(State::RETURN_SWING, cur_p, p_via_, cur_yaw_, yaw_via_, 2.2);
            } else if (state_ == State::PICK_DESCEND || state_ == State::PICK_GRASP) {
                Eigen::Vector3d p_safe(cur_p(0), cur_p(1), 0.38);
                startSegment(State::PICK_LIFT, cur_p, p_safe, cur_yaw_, yaw_home_, 1.2);
            } else {
                startSegment(State::RETURNING, cur_p, p_home_, cur_yaw_, yaw_home_, 2.5);
            }
        }

        Eigen::VectorXd tau;
        double ee_err_mm = 0.0;
        float progress = 0.0f;

        if (state_ == State::HOMING) {
            double s = 0.0, s_dot = 0.0, s_ddot = 0.0;
            if (!magnet_seen_detached_ && homing_wait_t_ < 2.0) {
                homing_wait_t_ += dt;
            } else {
                phase_t_ += dt;
                if (phase_t_ < t_homing_active_) {
                    homing_planner_.cubic_polynomial(phase_t_, s, s_dot, s_ddot);
                } else {
                    s = 1.0;
                }
            }

            Eigen::VectorXd dq_span = q_homing_target_ - q_homing_start_;
            KDL::JntArray qd(7), dqd(7), ddqd(7);
            qd.data = q_homing_start_ + s * dq_span;
            dqd.data = s_dot * dq_span;
            ddqd.data = s_ddot * dq_span;

            tau = controller_->idCntr(qd, dqd, ddqd, kp_jnt_, kd_jnt_);

            double q_err = (q_homing_target_ - robot_->getJntValues()).norm();
            double dq_norm = robot_->getJntVelocities().norm();
            if (phase_t_ >= t_homing_active_ && q_err < 0.06 && dq_norm < 0.06) {
                if (homing_lift_stage_) {
                    homing_lift_stage_ = false;
                    q_homing_start_ = robot_->getJntValues();
                    q_homing_target_ = q_home_;
                    double max_dq = (q_homing_target_ - q_homing_start_).cwiseAbs().maxCoeff();
                    t_homing_active_ = std::max(t_homing_, 2.2 * max_dq);
                    homing_planner_ = KDLPlanner(t_homing_active_, 0.5, Eigen::Vector3d::Zero(), Eigen::Vector3d::Ones());
                    phase_t_ = 0.0;
                } else {
                    p_home_ = toEigen(robot_->getEEFrame().p);
                    cur_yaw_ = yaw_home_;
                    state_ = State::IDLE;
                    RCLCPP_INFO(get_logger(), "KUKA ready at HOME (p=(%.3f, %.3f, %.3f), q_err=%.4f)",
                                p_home_(0), p_home_(1), p_home_(2), q_err);
                }
            }
        } else {
            Eigen::Vector3d p_des = p_home_;
            Eigen::Vector3d v_des = Eigen::Vector3d::Zero();
            Eigen::Vector3d a_des = Eigen::Vector3d::Zero();
            double yaw_des = yaw_home_;
            double yaw_dot = 0.0;
            double yaw_ddot = 0.0;

            if (state_ == State::IDLE) {
                p_des = p_home_;
                yaw_des = yaw_home_;
                current_dose_ = 0.0;
            } else if (state_ == State::SCANNING) {
                phase_t_ += dt;
                double t = std::min(phase_t_, t_scan_);
                double s = 0.0, s_dot = 0.0, s_ddot = 0.0;
                circle_planner_.cubic_polynomial(t, s, s_dot, s_ddot);

                double angle = M_PI + 2.0 * M_PI * s;
                double omega = 2.0 * M_PI * s_dot;
                double alpha = 2.0 * M_PI * s_ddot;
                double ca = std::cos(angle);
                double sa = std::sin(angle);

                p_des << scan_center_(0) + scan_radius_ * ca,
                         scan_center_(1) + scan_radius_ * sa,
                         scan_center_(2);
                v_des << -scan_radius_ * omega * sa,
                          scan_radius_ * omega * ca,
                          0.0;
                a_des << -scan_radius_ * (alpha * sa + omega * omega * ca),
                          scan_radius_ * (alpha * ca - omega * omega * sa),
                          0.0;
                yaw_des = yaw_scan_;

                Eigen::Vector3d cur_p = toEigen(robot_->getEEFrame().p);
                Eigen::Vector3d p_hot(scan_center_(0) + hotspot_ox_,
                                      scan_center_(1) + hotspot_oy_,
                                      0.18);
                double d = (cur_p - p_hot).norm();
                double bg = 0.025 + 0.010 * std::sin(7.0 * phase_t_) * std::cos(11.0 * phase_t_);
                double source = 0.0;
                if (hotspot_active_) {
                    double scale = has_sample_ ? 1.0 : 0.02;
                    source = scale * (0.018 / (d * d + 0.0025));
                }
                current_dose_ = std::max(0.0, bg + source);
                peak_dose_ = std::max(peak_dose_, current_dose_);

                double frac = t / t_scan_;
                progress = has_sample_ ? static_cast<float>(66.0 + 26.0 * frac)
                                       : static_cast<float>(20.0 + 65.0 * frac);

                if (phase_t_ >= t_scan_) {
                    startSegment(State::RETURNING, p_scan_start_, p_home_, yaw_scan_, yaw_home_, 2.5);
                }
            } else {
                phase_t_ += dt;
                double t = std::min(phase_t_, seg_duration_);
                double s = 0.0, s_dot = 0.0, s_ddot = 0.0;
                linear_planner_.cubic_polynomial(t, s, s_dot, s_ddot);

                trajectory_point pt = linear_planner_.linear_traj_cubic(t);
                p_des = pt.pos;
                v_des = pt.vel;
                a_des = pt.acc;

                double dyaw = seg_yaw_end_ - seg_yaw_start_;
                yaw_des = seg_yaw_start_ + s * dyaw;
                yaw_dot = s_dot * dyaw;
                yaw_ddot = s_ddot * dyaw;
                cur_yaw_ = yaw_des;
                current_dose_ = 0.0;

                double frac = t / seg_duration_;
                Eigen::Vector3d p_pick_above(p_pick_xy_(0), p_pick_xy_(1), 0.38);
                Eigen::Vector3d p_pick_grasp(p_pick_xy_(0), p_pick_xy_(1), 0.130);
                Eigen::Vector3d p_pick_lift(p_pick_xy_(0), p_pick_xy_(1), 0.38);
                Eigen::Vector3d p_cask_above(p_cask_(0), p_cask_(1), 0.42);
                Eigen::Vector3d p_cask_retreat(p_cask_(0), p_cask_(1), 0.45);

                if (state_ == State::PICK_APPROACH) {
                    progress = static_cast<float>(8.0 * frac);
                    if (phase_t_ >= seg_duration_) {
                        align_iter_ = 0;
                        align_search_idx_ = 0;
                        align_found_ = false;
                        align_fallback_move_ = false;
                        align_moving_ = false;
                        align_wait_t_ = 0.0;
                        align_settle_seq_ = cam_seq_;
                        cam_target_valid_ = false;
                        startSegment(State::PICK_ALIGN, p_pick_above, p_pick_above, yaw_home_, yaw_home_, 0.35);
                    }
                } else if (state_ == State::PICK_ALIGN) {
                    progress = 9.0f;
                    if (align_moving_) {
                        if (phase_t_ >= seg_duration_) {
                            align_moving_ = false;
                            if (align_fallback_move_) {
                                align_fallback_move_ = false;
                                RCLCPP_WARN(get_logger(),
                                            "Visual pick alignment timeout: descending at (%.4f, %.4f)",
                                            p_pick_xy_(0), p_pick_xy_(1));
                                startSegment(State::PICK_DESCEND, p_pick_above, p_pick_grasp, yaw_home_, yaw_home_, 1.8);
                            } else {
                                align_wait_t_ = 0.0;
                                align_settle_seq_ = cam_seq_;
                                cam_target_valid_ = false;
                                startSegment(State::PICK_ALIGN, p_pick_above, p_pick_above, yaw_home_, yaw_home_, 0.35);
                            }
                        }
                    } else {
                        align_wait_t_ += dt;
                        bool settled = (align_wait_t_ >= 0.25) &&
                                       (robot_->getEEVelocity().vel.Norm() < 0.01 || align_wait_t_ >= 0.40);
                        if (!settled) {
                            align_settle_seq_ = cam_seq_;
                            cam_target_valid_ = false;
                        } else if (cam_target_valid_ && cam_seq_ > align_settle_seq_) {
                            Eigen::Vector2d est_xy;
                            if (projectPixelToWorldXY(cam_u_, cam_v_, cam_w_, cam_h_, 0.161, est_xy)) {
                                align_found_ = true;
                                double err = (est_xy - p_pick_xy_).norm();
                                if ((!cam_clipped_ && err <= 0.0015) || align_iter_ >= 5) {
                                    if (err <= 0.004) {
                                        p_pick_xy_ = est_xy;
                                    }
                                    Eigen::Vector3d p_desc_target(p_pick_xy_(0), p_pick_xy_(1), 0.130);
                                    RCLCPP_INFO(get_logger(),
                                                "Visual pick aligned: target=(%.4f, %.4f), residual=%.1f mm (iter=%d)",
                                                p_pick_xy_(0), p_pick_xy_(1), err * 1000.0, align_iter_);
                                    startSegment(State::PICK_DESCEND, seg_p_end_, p_desc_target, yaw_home_, yaw_home_, 1.8);
                                } else {
                                    Eigen::Vector3d p_from = seg_p_end_;
                                    p_pick_xy_ = est_xy;
                                    Eigen::Vector3d p_to(p_pick_xy_(0), p_pick_xy_(1), 0.38);
                                    double move_t = std::clamp(err / 0.08, 0.35, 1.2);
                                    ++align_iter_;
                                    RCLCPP_INFO(get_logger(),
                                                "Visual pick shift #%d -> (%.4f, %.4f) (err=%.1f mm%s)",
                                                align_iter_, p_pick_xy_(0), p_pick_xy_(1),
                                                err * 1000.0, cam_clipped_ ? ", clipped" : "");
                                    startSegment(State::PICK_ALIGN, p_from, p_to, yaw_home_, yaw_home_, move_t);
                                    align_moving_ = true;
                                }
                            } else {
                                align_settle_seq_ = cam_seq_;
                                cam_target_valid_ = false;
                            }
                        } else if (!align_found_ && align_wait_t_ >= 0.55 && align_search_idx_ < 4) {
                            static const double search_dx[4] = {0.0, 0.0, 0.09, -0.09};
                            static const double search_dy[4] = {0.08, -0.08, 0.0, 0.0};
                            Eigen::Vector3d p_from = seg_p_end_;
                            p_pick_xy_ = clampPickXY(p_pick_nominal_(0) + search_dx[align_search_idx_],
                                                     p_pick_nominal_(1) + search_dy[align_search_idx_]);
                            Eigen::Vector3d p_to(p_pick_xy_(0), p_pick_xy_(1), 0.38);
                            double dist = (p_to - p_from).norm();
                            double move_t = std::clamp(dist / 0.09, 0.45, 1.4);
                            ++align_search_idx_;
                            RCLCPP_INFO(get_logger(),
                                        "Visual pick search #%d -> (%.4f, %.4f)",
                                        align_search_idx_, p_pick_xy_(0), p_pick_xy_(1));
                            startSegment(State::PICK_ALIGN, p_from, p_to, yaw_home_, yaw_home_, move_t);
                            align_moving_ = true;
                        } else if ((!align_found_ && align_wait_t_ >= 0.55 && align_search_idx_ >= 4) ||
                                   align_wait_t_ >= 1.2) {
                            if ((p_pick_xy_ - p_pick_nominal_).norm() > 0.005) {
                                Eigen::Vector3d p_from = seg_p_end_;
                                p_pick_xy_ = p_pick_nominal_;
                                Eigen::Vector3d p_to(p_pick_xy_(0), p_pick_xy_(1), 0.38);
                                double move_t = std::clamp((p_to - p_from).norm() / 0.10, 0.45, 1.4);
                                align_fallback_move_ = true;
                                startSegment(State::PICK_ALIGN, p_from, p_to, yaw_home_, yaw_home_, move_t);
                                align_moving_ = true;
                            } else {
                                RCLCPP_WARN(get_logger(),
                                            "Visual pick alignment timeout: descending at (%.4f, %.4f)",
                                            p_pick_xy_(0), p_pick_xy_(1));
                                startSegment(State::PICK_DESCEND, seg_p_end_, p_pick_grasp, yaw_home_, yaw_home_, 1.8);
                            }
                        }
                    }
                } else if (state_ == State::PICK_DESCEND) {
                    progress = static_cast<float>(10.0 + 8.0 * frac);
                    if (phase_t_ >= seg_duration_) {
                        startSegment(State::PICK_GRASP, p_pick_grasp, p_pick_grasp, yaw_home_, yaw_home_, 0.45);
                    }
                } else if (state_ == State::PICK_GRASP) {
                    progress = static_cast<float>(18.0 + 2.0 * frac);
                    if (phase_t_ >= 0.15 && !magnet_triggered_) {
                        want_attached_ = true;
                        attach_pub_->publish(std_msgs::msg::Empty{});
                        magnet_triggered_ = true;
                    }
                    if (want_attached_ && magnet_attached_ && payload_mass_ <= 0.0) {
                        payload_mass_ = cartridge_mass_;
                        RCLCPP_INFO(get_logger(), "Cartridge grasped (payload compensation=%.2f kg)", payload_mass_);
                    }
                    if (phase_t_ >= seg_duration_ && (magnet_attached_ || phase_t_ >= 1.0)) {
                        if (payload_mass_ <= 0.0) {
                            payload_mass_ = cartridge_mass_;
                        }
                        startSegment(State::PICK_LIFT, p_pick_grasp, p_pick_lift, yaw_home_, yaw_home_, 1.8);
                    }
                } else if (state_ == State::PICK_LIFT) {
                    progress = static_cast<float>(20.0 + 8.0 * frac);
                    if (phase_t_ >= seg_duration_) {
                        if (!active_goal_) {
                            startSegment(State::RETURNING, seg_p_end_, p_home_, yaw_home_, yaw_home_, 2.0);
                        } else {
                            startSegment(State::PLACE_SWING, p_pick_lift, p_via_, yaw_home_, yaw_via_, 2.2);
                        }
                    }
                } else if (state_ == State::PLACE_SWING) {
                    progress = static_cast<float>(28.0 + 8.0 * frac);
                    if (phase_t_ >= seg_duration_) {
                        startSegment(State::PLACE_APPROACH, p_via_, p_cask_above, yaw_via_, yaw_cask_, 2.2);
                    }
                } else if (state_ == State::PLACE_APPROACH) {
                    progress = static_cast<float>(36.0 + 8.0 * frac);
                    if (phase_t_ >= seg_duration_) {
                        startSegment(State::PLACE_DESCEND, p_cask_above, p_cask_, yaw_cask_, yaw_cask_, 1.5);
                    }
                } else if (state_ == State::PLACE_DESCEND) {
                    progress = static_cast<float>(44.0 + 4.0 * frac);
                    if (phase_t_ >= seg_duration_) {
                        startSegment(State::PLACE_RELEASE, p_cask_, p_cask_, yaw_cask_, yaw_cask_, 0.50);
                    }
                } else if (state_ == State::PLACE_RELEASE) {
                    progress = static_cast<float>(48.0 + 2.0 * frac);
                    if (phase_t_ >= 0.15 && !magnet_triggered_) {
                        want_attached_ = false;
                        detach_pub_->publish(std_msgs::msg::Empty{});
                        payload_mass_ = 0.0;
                        magnet_triggered_ = true;
                        RCLCPP_INFO(get_logger(), "Cartridge deposited in shielded_cask");
                    }
                    if (phase_t_ >= seg_duration_) {
                        startSegment(State::PLACE_RETREAT, p_cask_, p_cask_retreat, yaw_cask_, yaw_cask_, 1.5);
                    }
                } else if (state_ == State::PLACE_RETREAT) {
                    progress = static_cast<float>(50.0 + 4.0 * frac);
                    if (phase_t_ >= seg_duration_) {
                        startSegment(State::RETURN_SWING, p_cask_retreat, p_via_, yaw_cask_, yaw_via_, 2.2);
                    }
                } else if (state_ == State::RETURN_SWING) {
                    progress = static_cast<float>(54.0 + 6.0 * frac);
                    if (phase_t_ >= seg_duration_) {
                        if (!active_goal_) {
                            startSegment(State::RETURNING, p_via_, p_home_, yaw_via_, yaw_home_, 2.2);
                        } else {
                            startSegment(State::SCAN_APPROACH, p_via_, p_scan_start_, yaw_via_, yaw_scan_, 2.8);
                        }
                    }
                } else if (state_ == State::SCAN_APPROACH) {
                    progress = has_sample_ ? static_cast<float>(60.0 + 6.0 * frac)
                                           : static_cast<float>(20.0 * frac);
                    if (phase_t_ >= seg_duration_) {
                        circle_planner_ = KDLPlanner(t_scan_, p_scan_start_, scan_radius_, 0.5);
                        phase_t_ = 0.0;
                        state_ = State::SCANNING;
                        RCLCPP_INFO(get_logger(), "Starting 10s circular radiological scan");
                    }
                } else if (state_ == State::RETURNING) {
                    progress = has_sample_ ? static_cast<float>(92.0 + 8.0 * frac)
                                           : static_cast<float>(85.0 + 15.0 * frac);
                    if (phase_t_ >= seg_duration_) {
                        if (active_goal_) {
                            auto result = std::make_shared<ScanRequest::Result>();
                            result->cleared = (peak_dose_ < clearance_threshold_);
                            result->peak_dose = static_cast<float>(peak_dose_);
                            std::ostringstream oss;
                            oss << std::fixed << std::setprecision(3);
                            if (result->cleared) {
                                oss << "CLEARED: peak " << peak_dose_ << " uSv/h < "
                                    << clearance_threshold_ << " uSv/h";
                            } else {
                                oss << "CONTAMINATED: peak " << peak_dose_ << " uSv/h >= "
                                    << clearance_threshold_ << " uSv/h (decon required)";
                            }
                            result->message = oss.str();
                            active_goal_->succeed(result);
                            active_goal_.reset();
                            RCLCPP_INFO(get_logger(), "Scan finished: %s", result->message.c_str());
                        }
                        state_ = State::IDLE;
                    }
                }
            }

            KDL::Rotation r_des = KDL::Rotation::RotZ(yaw_des) * KDL::Rotation::RotY(M_PI);
            KDL::Frame des_frame(r_des, toKDL(p_des));
            KDL::Twist des_vel(toKDL(v_des), KDL::Vector(0.0, 0.0, yaw_dot));
            KDL::Twist des_acc(toKDL(a_des), KDL::Vector(0.0, 0.0, yaw_ddot));

            tau = controller_->idCntr(
                des_frame, des_vel, des_acc, q_home_,
                kpp_, kpo_, kdp_, kdo_, kpn_, kdn_, payload_mass_);

            ee_err_mm = (p_des - toEigen(robot_->getEEFrame().p)).norm() * 1000.0;
        }

        FloatArray cmd;
        cmd.data.assign(tau.data(), tau.data() + tau.size());
        cmd_pub_->publish(cmd);

        if (++feedback_counter_ % 25 == 0) {
            std_msgs::msg::Float32 rad_msg;
            rad_msg.data = static_cast<float>(current_dose_);
            rad_pub_->publish(rad_msg);

            std_msgs::msg::Float32 err_msg;
            err_msg.data = static_cast<float>(ee_err_mm);
            err_pub_->publish(err_msg);

            std::string phase = stateName(state_);
            std::ostringstream st_ss;
            st_ss << phase << "|" << std::fixed << std::setprecision(3)
                  << current_dose_ << "|" << peak_dose_ << "|"
                  << static_cast<int>(progress);
            std_msgs::msg::String st_msg;
            st_msg.data = st_ss.str();
            status_pub_->publish(st_msg);

            if (active_goal_) {
                auto fb = std::make_shared<ScanRequest::Feedback>();
                fb->progress = progress;
                fb->phase = phase;
                fb->max_joint_torque = static_cast<float>(tau.cwiseAbs().maxCoeff());
                fb->radiation_rate = static_cast<float>(current_dose_);
                active_goal_->publish_feedback(fb);
            }
        }
    }

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr desc_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr magnet_state_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr cam_sub_;
    rclcpp::Publisher<FloatArray>::SharedPtr cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr attach_pub_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr detach_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr rad_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr err_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp_action::Server<ScanRequest>::SharedPtr action_server_;

    std::shared_ptr<KDLRobot> robot_;
    std::shared_ptr<KDLController> controller_;
    KDLPlanner homing_planner_;
    KDLPlanner linear_planner_;
    KDLPlanner circle_planner_;

    std::unordered_map<std::string, int> joint_index_;
    std::vector<double> joint_pos_;
    std::vector<double> joint_vel_;
    Eigen::VectorXd q_home_;
    Eigen::VectorXd q_homing_start_;
    Eigen::VectorXd q_homing_target_;

    Eigen::Vector3d scan_center_;
    Eigen::Vector3d p_home_;
    Eigen::Vector3d p_via_;
    Eigen::Vector3d p_cask_;
    Eigen::Vector3d p_scan_start_;
    Eigen::Vector2d p_pick_xy_;
    Eigen::Vector2d p_pick_nominal_;
    Eigen::Vector3d seg_p_start_;
    Eigen::Vector3d seg_p_end_;

    double yaw_home_{-M_PI / 2.0};
    double yaw_via_{-M_PI};
    double yaw_cask_{-1.5 * M_PI};
    double yaw_scan_{-M_PI / 2.0};
    double cur_yaw_{-M_PI / 2.0};
    double seg_yaw_start_{-M_PI / 2.0};
    double seg_yaw_end_{-M_PI / 2.0};
    double seg_duration_{2.0};

    double scan_radius_{0.12};
    double kpp_, kdp_, kpo_, kdo_, kpn_, kdn_, kp_jnt_, kd_jnt_;
    double t_homing_{2.5};
    double t_homing_active_{2.5};
    double t_scan_{10.0};
    double phase_t_{0.0};
    double homing_wait_t_{0.0};
    double sim_time_{0.0};
    double last_sim_time_{0.0};
    int feedback_counter_{0};
    bool joint_state_ready_{false};
    bool homing_started_{false};
    bool homing_lift_stage_{false};
    bool magnet_attached_{false};
    bool magnet_seen_detached_{false};
    bool want_attached_{false};
    bool has_sample_{true};
    bool magnet_triggered_{false};
    bool hotspot_active_{false};
    double hotspot_ox_{0.06};
    double hotspot_oy_{-0.04};
    double clearance_threshold_{0.10};
    double cartridge_mass_{0.40};
    double payload_mass_{0.0};
    double current_dose_{0.0};
    double peak_dose_{0.0};
    int align_iter_{0};
    int align_search_idx_{0};
    bool align_found_{false};
    bool align_fallback_move_{false};
    bool align_moving_{false};
    double align_wait_t_{0.0};
    uint64_t cam_seq_{0};
    uint64_t align_settle_seq_{0};
    bool cam_target_valid_{false};
    bool cam_clipped_{false};
    double cam_u_{0.0};
    double cam_v_{0.0};
    int cam_w_{0};
    int cam_h_{0};

    State state_{State::HOMING};
    std::shared_ptr<GoalHandle> active_goal_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<KukaScanServer>());
    rclcpp::shutdown();
    return 0;
}
