#include <algorithm>
#include <filesystem>
#include <mutex>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

#include <pcl_conversions/pcl_conversions.h>
#include <yaml-cpp/yaml.h>

#include "localizers/commons.h"
#include "localizers/icp_localizer.h"
bool filterPoint(const pcl::PointXYZI &point);
struct NodeConfig
{
    std::string cloud_topic = "/fastlio2/body_cloud";
    std::string odom_topic = "/Odometry";
    std::string map_frame = "map";
    std::string body_frame = "body";
    std::string relocalized_odom_topic = "/relocalized_odom";

    std::string pcd_path = "";
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double yaw = 0.0;
    double pitch = 0.0;
    double roll = 0.0;
    int relocalize_times = 5;
};

struct NodeState
{
    std::mutex message_mutex;
    std::mutex relocalize_mutex;

    bool message_received = false;
    bool map_loaded = false;
    bool has_fixed_offset = false;
    bool has_last_odom = false;
    int success_count = 0;

    CloudType::Ptr last_cloud = std::make_shared<CloudType>();
    M3D last_r = M3D::Identity();
    V3D last_t = V3D::Zero();

    M3D map_local_r = M3D::Identity();
    V3D map_local_t = V3D::Zero();
    std::vector<Eigen::Quaterniond, Eigen::aligned_allocator<Eigen::Quaterniond>> map_local_q_samples;
    std::vector<V3D, Eigen::aligned_allocator<V3D>> map_local_t_samples;

    nav_msgs::msg::Odometry last_odom;
};

class LocalizerNode : public rclcpp::Node
{
public:
    LocalizerNode() : Node("localizer_node")
    {
        RCLCPP_INFO(this->get_logger(), "Localizer Node Started");
        loadParameters();

        rclcpp::QoS qos(10);
        m_cloud_sub.subscribe(this, m_config.cloud_topic, qos.get_rmw_qos_profile());
        m_odom_sync_sub.subscribe(this, m_config.odom_topic, qos.get_rmw_qos_profile());

        m_odom_raw_sub = this->create_subscription<nav_msgs::msg::Odometry>(
            m_config.odom_topic,
            qos,
            std::bind(&LocalizerNode::odomCB, this, std::placeholders::_1));

        m_sync = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
            SyncPolicy(10),
            m_cloud_sub,
            m_odom_sync_sub);
        m_sync->setAgePenalty(0.1);
        m_sync->registerCallback(std::bind(&LocalizerNode::syncCB, this, std::placeholders::_1, std::placeholders::_2));

        m_localizer = std::make_shared<ICPLocalizer>(m_localizer_config);
        tryLoadMapFromConfig();

        m_map_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("map_cloud", 10);
        m_filtered_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("filtered_body_cloud", 10);
        m_relocalized_odom_pub = this->create_publisher<nav_msgs::msg::Odometry>(m_config.relocalized_odom_topic, 20);
    }

private:
    using SyncPolicy = message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>;

    void loadParameters()
    {
        this->declare_parameter("config_path", "");
        std::string config_path;
        this->get_parameter<std::string>("config_path", config_path);

        YAML::Node config = YAML::LoadFile(config_path);
        if (!config)
        {
            RCLCPP_WARN(this->get_logger(), "FAIL TO LOAD YAML FILE!");
            return;
        }
        RCLCPP_INFO(this->get_logger(), "LOAD FROM YAML CONFIG PATH: %s", config_path.c_str());

        m_config.cloud_topic = config["cloud_topic"].as<std::string>();
        m_config.odom_topic = config["odom_topic"].as<std::string>();
        m_config.map_frame = config["map_frame"].as<std::string>();
        if (config["body_frame"])
        {
            m_config.body_frame = config["body_frame"].as<std::string>();
        }
        else if (config["local_frame"])
        {
            m_config.body_frame = config["local_frame"].as<std::string>();
        }
        if (config["relocalized_odom_topic"])
        {
            m_config.relocalized_odom_topic = config["relocalized_odom_topic"].as<std::string>();
        }

        if (config["pcd_path"])
        {
            m_config.pcd_path = config["pcd_path"].as<std::string>();
        }
        if (config["x"])
        {
            m_config.x = config["x"].as<double>();
        }
        if (config["y"])
        {
            m_config.y = config["y"].as<double>();
        }
        if (config["z"])
        {
            m_config.z = config["z"].as<double>();
        }
        if (config["yaw"])
        {
            m_config.yaw = config["yaw"].as<double>();
        }
        if (config["pitch"])
        {
            m_config.pitch = config["pitch"].as<double>();
        }
        if (config["roll"])
        {
            m_config.roll = config["roll"].as<double>();
        }
        if (config["relocalize_times"])
        {
            m_config.relocalize_times = std::max(1, config["relocalize_times"].as<int>());
        }

        m_localizer_config.rough_scan_resolution = config["rough_scan_resolution"].as<double>();
        m_localizer_config.rough_map_resolution = config["rough_map_resolution"].as<double>();
        m_localizer_config.rough_max_iteration = config["rough_max_iteration"].as<int>();
        m_localizer_config.rough_score_thresh = config["rough_score_thresh"].as<double>();

        m_localizer_config.refine_scan_resolution = config["refine_scan_resolution"].as<double>();
        m_localizer_config.refine_map_resolution = config["refine_map_resolution"].as<double>();
        m_localizer_config.refine_max_iteration = config["refine_max_iteration"].as<int>();
        m_localizer_config.refine_score_thresh = config["refine_score_thresh"].as<double>();

        updateConfigMapBodyTransform();
    }

    void tryLoadMapFromConfig()
    {
        if (m_config.pcd_path.empty())
        {
            RCLCPP_ERROR(this->get_logger(), "pcd_path is empty in localizer.yaml");
            return;
        }

        if (!std::filesystem::exists(m_config.pcd_path))
        {
            RCLCPP_ERROR(this->get_logger(), "pcd file not found: %s", m_config.pcd_path.c_str());
            return;
        }

        const bool loaded = m_localizer->loadMap(m_config.pcd_path);
        {
            std::lock_guard<std::mutex> lock(m_state.relocalize_mutex);
            m_state.map_loaded = loaded;
        }

        if (loaded)
        {
            RCLCPP_INFO(this->get_logger(), "Map loaded for startup relocalization: %s", m_config.pcd_path.c_str());
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "load map failed: %s", m_config.pcd_path.c_str());
        }
    }

    void syncCB(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud_msg,
                const nav_msgs::msg::Odometry::ConstSharedPtr &odom_msg)
    {
        Eigen::Quaterniond q_local(odom_msg->pose.pose.orientation.w,
                                   odom_msg->pose.pose.orientation.x,
                                   odom_msg->pose.pose.orientation.y,
                                   odom_msg->pose.pose.orientation.z);
        if (q_local.norm() < 1e-9)
        {
            q_local = Eigen::Quaterniond::Identity();
        }
        else
        {
            q_local.normalize();
        }

        const M3D local_r = q_local.toRotationMatrix();
        const V3D local_t(odom_msg->pose.pose.position.x,
                          odom_msg->pose.pose.position.y,
                          odom_msg->pose.pose.position.z);

        CloudType::Ptr temp_cloud = std::make_shared<CloudType>();
        pcl::fromROSMsg(*cloud_msg, *temp_cloud);

        CloudType::Ptr filtered_cloud = std::make_shared<CloudType>();
        filtered_cloud->reserve(temp_cloud->size());
        for (const auto &point : *temp_cloud)
        {
            if (filterPoint(point))
            {
                filtered_cloud->push_back(point);
            }
        }

        sensor_msgs::msg::PointCloud2 filtered_msg;
        pcl::toROSMsg(*filtered_cloud, filtered_msg);
        filtered_msg.header = cloud_msg->header;
        filtered_msg.header.stamp = this->now();
        m_filtered_cloud_pub->publish(filtered_msg);

        {
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            *m_state.last_cloud = *filtered_cloud;
            m_state.last_r = local_r;
            m_state.last_t = local_t;
            m_state.last_odom = *odom_msg;
            m_state.has_last_odom = true;
            m_state.message_received = true;
        }

        tryStartupRelocalization(filtered_cloud, local_r, local_t, odom_msg->header.stamp);
    }

    void odomCB(const nav_msgs::msg::Odometry::ConstSharedPtr &odom_msg)
    {
        {
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            m_state.last_odom = *odom_msg;
            m_state.has_last_odom = true;
        }

        nav_msgs::msg::Odometry relocalized_odom;
        if (!buildRelocalizedOdom(*odom_msg, relocalized_odom))
        {
            return;
        }
        m_relocalized_odom_pub->publish(relocalized_odom);
    }

    void tryStartupRelocalization(const CloudType::Ptr &cloud_snapshot,
                                  const M3D &local_r,
                                  const V3D &local_t,
                                  const builtin_interfaces::msg::Time &stamp)
    {
        {
            std::lock_guard<std::mutex> lock(m_state.relocalize_mutex);
            if (!m_state.map_loaded || m_state.has_fixed_offset || m_state.success_count >= m_config.relocalize_times)
            {
                return;
            }
        }

        if (cloud_snapshot->empty())
        {
            return;
        }

        M4F initial_guess = buildInitialGuess();
        m_localizer->setInput(cloud_snapshot);
        const bool aligned = m_localizer->align(initial_guess);
        if (!aligned)
        {
            RCLCPP_WARN(this->get_logger(), "Startup relocalization failed, waiting next synchronized frame.");
            return;
        }

        const M3D map_body_r = initial_guess.block<3, 3>(0, 0).cast<double>();
        const V3D map_body_t = initial_guess.block<3, 1>(0, 3).cast<double>();
        const M3D map_local_r = map_body_r * local_r.transpose();
        const V3D map_local_t = map_body_t - map_local_r * local_t;

        bool fixed_now = false;
        int current_count = 0;
        {
            std::lock_guard<std::mutex> lock(m_state.relocalize_mutex);
            if (m_state.has_fixed_offset)
            {
                return;
            }

            m_state.map_local_q_samples.emplace_back(map_local_r);
            m_state.map_local_t_samples.push_back(map_local_t);
            m_state.success_count = static_cast<int>(m_state.map_local_t_samples.size());
            current_count = m_state.success_count;

            if (m_state.success_count >= m_config.relocalize_times)
            {
                V3D avg_t = V3D::Zero();
                for (const auto &sample_t : m_state.map_local_t_samples)
                {
                    avg_t += sample_t;
                }
                avg_t /= static_cast<double>(m_state.map_local_t_samples.size());

                const Eigen::Quaterniond avg_q = averageQuaternion(m_state.map_local_q_samples);

                m_state.map_local_r = avg_q.toRotationMatrix();
                m_state.map_local_t = avg_t;
                m_state.has_fixed_offset = true;
                fixed_now = true;
            }
        }

        RCLCPP_INFO(this->get_logger(),
                    "Startup relocalization %d/%d succeeded.",
                    current_count,
                    m_config.relocalize_times);

        if (!fixed_now)
        {
            return;
        }

        RCLCPP_INFO(this->get_logger(), "map<-local offset fixed by averaging %d relocalization results.", m_config.relocalize_times);

        nav_msgs::msg::Odometry odom_snapshot;
        bool has_odom_snapshot = false;
        {
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            if (m_state.has_last_odom)
            {
                odom_snapshot = m_state.last_odom;
                has_odom_snapshot = true;
            }
        }

        if (has_odom_snapshot)
        {
            nav_msgs::msg::Odometry relocalized_odom;
            if (buildRelocalizedOdom(odom_snapshot, relocalized_odom))
            {
                m_relocalized_odom_pub->publish(relocalized_odom);
                publishMapCloud(relocalized_odom.header.stamp);
                return;
            }
        }
        publishMapCloud(stamp);
    }

    bool buildRelocalizedOdom(const nav_msgs::msg::Odometry &src, nav_msgs::msg::Odometry &dst)
    {
        M3D map_local_r;
        V3D map_local_t;
        {
            std::lock_guard<std::mutex> lock(m_state.relocalize_mutex);
            if (!m_state.has_fixed_offset)
            {
                return false;
            }
            map_local_r = m_state.map_local_r;
            map_local_t = m_state.map_local_t;
        }

        Eigen::Quaterniond q_local(src.pose.pose.orientation.w,
                                   src.pose.pose.orientation.x,
                                   src.pose.pose.orientation.y,
                                   src.pose.pose.orientation.z);
        if (q_local.norm() < 1e-9)
        {
            q_local = Eigen::Quaterniond::Identity();
        }
        else
        {
            q_local.normalize();
        }

        const M3D local_body_r = q_local.toRotationMatrix();
        const V3D local_body_t(src.pose.pose.position.x,
                               src.pose.pose.position.y,
                               src.pose.pose.position.z);

        const M3D map_body_r = map_local_r * local_body_r;
        const V3D map_body_t = map_local_r * local_body_t + map_local_t;

        dst = src;
        dst.header.frame_id = m_config.map_frame;
        dst.child_frame_id = src.child_frame_id.empty() ? m_config.body_frame : src.child_frame_id;

        Eigen::Quaterniond q_map_body(map_body_r);
        q_map_body.normalize();
        dst.pose.pose.position.x = map_body_t.x();
        dst.pose.pose.position.y = map_body_t.y();
        dst.pose.pose.position.z = map_body_t.z();
        dst.pose.pose.orientation.x = q_map_body.x();
        dst.pose.pose.orientation.y = q_map_body.y();
        dst.pose.pose.orientation.z = q_map_body.z();
        dst.pose.pose.orientation.w = q_map_body.w();

        return true;
    }

    void publishMapCloud(const builtin_interfaces::msg::Time &time)
    {
        if (m_map_cloud_pub->get_subscription_count() < 1)
        {
            return;
        }

        CloudType::Ptr map_cloud = m_localizer->refineMap();
        if (map_cloud->empty())
        {
            return;
        }

        sensor_msgs::msg::PointCloud2 map_cloud_msg;
        pcl::toROSMsg(*map_cloud, map_cloud_msg);
        map_cloud_msg.header.frame_id = m_config.map_frame;
        map_cloud_msg.header.stamp = time;
        m_map_cloud_pub->publish(map_cloud_msg);
    }

    void updateConfigMapBodyTransform()
    {
        const Eigen::AngleAxisd yaw_angle(m_config.yaw, Eigen::Vector3d::UnitZ());
        const Eigen::AngleAxisd roll_angle(m_config.roll, Eigen::Vector3d::UnitX());
        const Eigen::AngleAxisd pitch_angle(m_config.pitch, Eigen::Vector3d::UnitY());
        m_cfg_map_body_r = (yaw_angle * roll_angle * pitch_angle).toRotationMatrix();
        m_cfg_map_body_t = V3D(m_config.x, m_config.y, m_config.z);
    }

    M4F buildInitialGuess() const
    {
        M4F initial_guess = M4F::Identity();
        initial_guess.block<3, 3>(0, 0) = m_cfg_map_body_r.cast<float>();
        initial_guess.block<3, 1>(0, 3) = m_cfg_map_body_t.cast<float>();
        return initial_guess;
    }

    Eigen::Quaterniond averageQuaternion(const std::vector<Eigen::Quaterniond, Eigen::aligned_allocator<Eigen::Quaterniond>> &samples) const
    {
        if (samples.empty())
        {
            return Eigen::Quaterniond::Identity();
        }

        Eigen::Quaterniond ref = samples.front();
        if (ref.norm() < 1e-9)
        {
            ref = Eigen::Quaterniond::Identity();
        }
        else
        {
            ref.normalize();
        }

        Eigen::Vector4d accum(0.0, 0.0, 0.0, 0.0);
        for (auto q : samples)
        {
            if (q.norm() < 1e-9)
            {
                continue;
            }
            q.normalize();
            if (ref.dot(q) < 0.0)
            {
                q.coeffs() *= -1.0;
            }
            accum += Eigen::Vector4d(q.w(), q.x(), q.y(), q.z());
        }

        if (accum.norm() < 1e-9)
        {
            return ref;
        }

        accum.normalize();
        return Eigen::Quaterniond(accum(0), accum(1), accum(2), accum(3));
    }

    bool filterPoint(const pcl::PointXYZI &point) const
    {
        const Eigen::Vector3d p_body(point.x, point.y, point.z);

        // Point coordinates in map frame.
        const Eigen::Vector3d p_map = m_cfg_map_body_r * p_body + m_cfg_map_body_t;
        if(p_map.x()>0&&p_map.x()<1.2&&p_map.y()>0&&p_map.y()<1.2&&p_map.z()>0&&p_map.z()<0.4)
        return true;
        if(p_map.x()>0&&p_map.x()<1.2&&p_map.y()>1.2&&p_map.y()<2.4&&p_map.z()>0&&p_map.z()<0.2)
        return true;
        if(p_map.x()>0&&p_map.x()<1.2&&p_map.y()>2.4&&p_map.y()<3.6&&p_map.z()>0&&p_map.z()<0.4)
        return true;
        if(p_map.x()>1.2&&p_map.x()<2.4&&p_map.y()>0&&p_map.y()<1.2&&p_map.z()>0&&p_map.z()<0.6)
        return true;
        if(p_map.x()>1.2&&p_map.x()<2.4&&p_map.y()>1.2&&p_map.y()<2.4&&p_map.z()>0&&p_map.z()<0.4)
        return true;
        if(p_map.x()>1.2&&p_map.x()<2.4&&p_map.y()>2.4&&p_map.y()<3.6&&p_map.z()>0&&p_map.z()<0.2)
        return true;
        if(p_map.x()>2.4&&p_map.x()<3.6&&p_map.y()>0&&p_map.y()<1.2&&p_map.z()>0&&p_map.z()<0.4)
        return true;
        if(p_map.x()>2.4&&p_map.x()<3.6&&p_map.y()>1.2&&p_map.y()<2.4&&p_map.z()>0&&p_map.z()<0.6)
        return true;
        if(p_map.x()>2.4&&p_map.x()<3.6&&p_map.y()>2.4&&p_map.y()<3.6&&p_map.z()>0&&p_map.z()<0.4)
        return true;
        if(p_map.x()>3.6&&p_map.x()<4.8&&p_map.y()>0&&p_map.y()<1.2&&p_map.z()>0&&p_map.z()<0.2)
        return true;
        if(p_map.x()>3.6&&p_map.x()<4.8&&p_map.y()>1.2&&p_map.y()<2.4&&p_map.z()>0&&p_map.z()<0.4)
        return true;
        if(p_map.x()>3.6&&p_map.x()<4.8&&p_map.y()>2.4&&p_map.y()<3.6&&p_map.z()>0&&p_map.z()<0.2)
        return true;
        return false;
    }

    NodeConfig m_config;
    NodeState m_state;
    M3D m_cfg_map_body_r = M3D::Identity();
    V3D m_cfg_map_body_t = V3D::Zero();

    ICPConfig m_localizer_config;
    std::shared_ptr<ICPLocalizer> m_localizer;

    message_filters::Subscriber<sensor_msgs::msg::PointCloud2> m_cloud_sub;
    message_filters::Subscriber<nav_msgs::msg::Odometry> m_odom_sync_sub;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_odom_raw_sub;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> m_sync;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_map_cloud_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_filtered_cloud_pub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr m_relocalized_odom_pub;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LocalizerNode>());
    rclcpp::shutdown();
    return 0;
}

