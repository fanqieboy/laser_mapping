#include "laser_mapping/imu_process.h"
#include "laser_mapping/pre_process.h"
#include "ikd-Tree/ikd_Tree.h"

#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <pcl/filters/voxel_grid.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>

// #define NUM_MATCH_POINTS 5
#define CUBE_SIZE_LENGTH 1000.0f
#define MAPPING_DET_RANGE 100.0f
#define MOVE_THRESHOLD 1.5f
#define MAP_FILTER_SIZE 0.5f


namespace {

shared_ptr<PreProcess> p_pre(new PreProcess());
shared_ptr<ImuProcess> p_imu(new ImuProcess());

PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI());
PointCloudXYZI::Ptr normal_vector(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr laser_cloud_origan(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr corr_normal_vector(new PointCloudXYZI(100000, 1));

PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI());

pcl::VoxelGrid<PointType> down_size_filter_surf;

MeasureGroup measures;
esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
state_ikfom point_state;
vect3 lidar_pos;
KD_TREE<PointType> ikd_tree;

nav_msgs::msg::Path path;
geometry_msgs::msg::Quaternion geo_quat;

mutex mutex_buf;
std::deque<double> time_buf;
std::deque<PointCloudXYZI::Ptr> lidar_buf;
std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_buf;

std::vector<PointVector> nearest_points;
std::vector<BoxPointType> cube_need_removed;
BoxPointType local_map_points;

uint32_t scan_cnt = 0;
uint32_t feats_down_size = 0;
uint32_t feats_effect_num = 0;

bool point_selected_surf[100000];
bool is_first_lidar = false, is_lidar_pushed = false, is_first_scan = true, is_ekf_init = false, is_map_init = false;
double last_lidar_stamp = 0, last_imu_stamp = 0;
double lidar_end_time = 0, lidar_mean_scantime = 0;
double first_lidar_time = 0;

}


void sigHandler(int sig)
{
    std::cout << "Catch sig " << sig << std::endl;
    rclcpp::shutdown();
}

void pointBodyToWorld(const PointType &in, PointType &out)
{
    Eigen::Vector3d p_body(in.x, in.y, in.z);
    Eigen::Vector3d p_global(
        point_state.rot * 
        (point_state.offset_R_L_I * p_body + point_state.offset_T_L_I) + 
        point_state.pos
    );

    out.x = p_global(0);
    out.y = p_global(1);
    out.z = p_global(2);
    out.intensity = in.intensity;
}

void pointBodyToImu(const PointType &in, PointType &out)
{
    Eigen::Vector3d p_body(in.x, in.y, in.z);
    Eigen::Vector3d p_global(point_state.offset_R_L_I * p_body + point_state.offset_T_L_I);

    out.x = p_global(0);
    out.y = p_global(1);
    out.z = p_global(2);
    out.intensity = in.intensity;
}

void publishFrameWorld(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub)
{
    uint32_t size = feats_down_body->points.size();
    PointCloudXYZI::Ptr laser_cloud_body(feats_down_body);
    PointCloudXYZI::Ptr laser_cloud_world(new PointCloudXYZI(size, 1));

    for (uint32_t i = 0; i < size; ++i) {
        pointBodyToWorld(laser_cloud_body->points[i], laser_cloud_world->points[i]);
    }

    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*laser_cloud_world, msg);
    msg.header.stamp = get_ros_time(lidar_end_time);
    msg.header.frame_id = "camera_init";
    pub->publish(msg);
}

void publishFrameBody(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub)
{
    uint32_t size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laser_cloud_body(new PointCloudXYZI(size, 1));

    for (uint32_t i = 0; i < size; ++i) {
        pointBodyToImu(feats_undistort->points[i], laser_cloud_body->points[i]);
    }

    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*laser_cloud_body, msg);
    msg.header.stamp = get_ros_time(lidar_end_time);
    msg.header.frame_id = "body";
    pub->publish(msg);
}

void publishEffectWorld(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub)
{
    ;
}

void publishMap(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub)
{
    uint32_t size = feats_down_body->points.size();
    PointCloudXYZI::Ptr laser_cloud_body(feats_down_body);
    PointCloudXYZI::Ptr laser_cloud_world(new PointCloudXYZI(size, 1));

    for (uint32_t i = 0; i < size; ++i) {
        pointBodyToWorld(laser_cloud_body->points[i], laser_cloud_world->points[i]);
    }

    *pcl_wait_pub += *laser_cloud_world;

    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*pcl_wait_pub, msg);
    msg.header.stamp = get_ros_time(lidar_end_time);
    msg.header.frame_id = "camera_init";
    pub->publish(msg);
}

void publishOdometry(
    const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub, 
    std::unique_ptr<tf2_ros::TransformBroadcaster> &tf_br
)
{
    ;
}

template<typename T>
void setPoseStamp(T &out)
{
    out.pose.position.x = point_state.pos(0);
    out.pose.position.y = point_state.pos(1);
    out.pose.position.z = point_state.pos(2);
    out.pose.orientation.x = geo_quat.x;
    out.pose.orientation.y = geo_quat.y;
    out.pose.orientation.z = geo_quat.z;
    out.pose.orientation.w = geo_quat.w;
}

void publishPath(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub)
{
    geometry_msgs::msg::PoseStamped body_pose_msg;
    
    setPoseStamp(body_pose_msg);
    body_pose_msg.header.stamp = get_ros_time(lidar_end_time);
    body_pose_msg.header.frame_id = "camera_init";

    static int jjj = 0;
    jjj++;
    if (jjj % 10 == 0) {
        path.poses.push_back(body_pose_msg);
        pub->publish(path);
    }
}

void pclCustomCallback(const livox_ros_driver2::msg::CustomMsg::UniquePtr msg)
{
    double cur_time = msg->timebase / double(1000000000);

    mutex_buf.lock();

    if (is_first_lidar) {
        is_first_lidar = false;
    }
    else {
        if (cur_time < last_lidar_stamp) {
            std::cerr << "lidar loop back, clear buffer" << std::endl;
            lidar_buf.clear();
        }
    }

    last_lidar_stamp = cur_time;

    PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    lidar_buf.push_back(ptr);
    time_buf.push_back(last_lidar_stamp);

    mutex_buf.unlock();
}

void imuCallback(const sensor_msgs::msg::Imu::UniquePtr msg_in)
{
    sensor_msgs::msg::Imu::SharedPtr msg(new sensor_msgs::msg::Imu(*msg_in));

    double cur_time = rclcpp::Time(msg->header.stamp).seconds();

    mutex_buf.lock();

    if (cur_time < last_imu_stamp) {
        std::cerr << "lidar loop back, clear buffer" << std::endl;
        imu_buf.clear();
    }

    last_imu_stamp = cur_time;

    imu_buf.push_back(msg);

    mutex_buf.unlock();
}

bool syncPackages(MeasureGroup &meas)
{
    if (lidar_buf.empty() || imu_buf.empty()) return false;

    if (!is_lidar_pushed) {
        meas.lidar = lidar_buf.front();
        meas.lidar_beg_time = time_buf.front();
        if (meas.lidar->points.size() <= 1) {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
            std::cerr << "Too few input point cloud" << std::endl;
        }
        else if (meas.lidar->points.back().curvature / double(1000) < 0.5 * lidar_mean_scantime) {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
        }
        else {
            scan_cnt++;
            lidar_end_time = meas.lidar_beg_time + meas.lidar->points.back().curvature / double(1000);
            lidar_mean_scantime += 
                (meas.lidar->points.back().curvature / double(1000) - lidar_mean_scantime) / scan_cnt;
        }

        meas.lidar_end_time = lidar_end_time;
        is_lidar_pushed = true;
    }

    if (last_imu_stamp < lidar_end_time) return false;

    double imu_time = rclcpp::Time(imu_buf.front()->header.stamp).seconds();
    meas.imu.clear();
    while ((!imu_buf.empty()) && (imu_time < lidar_end_time)) {
        imu_time = rclcpp::Time(imu_buf.front()->header.stamp).seconds();
        if (imu_time > lidar_end_time) break;

        meas.imu.push_back(imu_buf.front());
        imu_buf.pop_front();
    }

    lidar_buf.pop_front();
    time_buf.pop_front();
    is_lidar_pushed = false;

    return true;
}

void laserMapFovSegment()
{
    cube_need_removed.clear();

    Eigen::Vector3d lidar_pos = lidar_pos;
    if (!is_map_init) {
        for (int i = 0; i < 3; ++i) {
            local_map_points.vertex_min[i] = lidar_pos(i) - CUBE_SIZE_LENGTH / 2.0;
            local_map_points.vertex_max[i] = lidar_pos(i) + CUBE_SIZE_LENGTH / 2.0;
        }

        is_map_init = true;
        return;
    }

    float dist_to_map_edge[3][2];
    bool is_need_move = false;
    for (int i = 0; i < 3; ++i) {
        dist_to_map_edge[i][0] = std::fabs(lidar_pos[i] - local_map_points.vertex_min[i]);
        dist_to_map_edge[i][1] = std::fabs(lidar_pos[i] - local_map_points.vertex_max[i]);

        if (dist_to_map_edge[i][0] <= MOVE_THRESHOLD * MAPPING_DET_RANGE ||
            dist_to_map_edge[i][1] <= MOVE_THRESHOLD * MAPPING_DET_RANGE) {
            is_need_move = true;
        }
    }

    if (!is_need_move) return;

    BoxPointType local_map_points_new, need_removed_points;
    local_map_points_new = local_map_points;
    need_removed_points = local_map_points;

    float move_dist = max(
        (CUBE_SIZE_LENGTH - 2.0 * MOVE_THRESHOLD * MAPPING_DET_RANGE) * 0.5 * 0.9, 
        double(MAPPING_DET_RANGE * (MOVE_THRESHOLD - 1))
    );

    for (int i = 0; i < 3; ++i) {
        if (dist_to_map_edge[i][0] <= MOVE_THRESHOLD * MAPPING_DET_RANGE) {
            local_map_points_new.vertex_min[i] -= move_dist;
            local_map_points_new.vertex_max[i] -= move_dist;
            need_removed_points.vertex_min[i] = local_map_points.vertex_max[i] - move_dist;
            cube_need_removed.push_back(need_removed_points);
        }
        else if (dist_to_map_edge[i][1] <= MOVE_THRESHOLD * MAPPING_DET_RANGE) {
            local_map_points_new.vertex_min[i] += move_dist;
            local_map_points_new.vertex_max[i] += move_dist;
            need_removed_points.vertex_max[i] = local_map_points.vertex_min[i] + move_dist;
            cube_need_removed.push_back(need_removed_points);
        }
    }

    local_map_points = local_map_points_new;

    {
        PointVector history_points;
        ikd_tree.acquire_removed_points(history_points);
    }

    if (cube_need_removed.size() > 0) ikd_tree.Delete_Point_Boxes(cube_need_removed);
}

void mapIncremental()
{
    PointVector point_to_add, point_no_need_downsample;
    point_to_add.reserve(feats_down_size);
    point_no_need_downsample.reserve(feats_down_size);

    for (uint32_t i = 0; i < feats_down_size; ++i) {
        pointBodyToWorld(feats_down_body->points[i], feats_down_world->points[i]);

        if (!nearest_points[i].empty() && is_ekf_init) {
            const PointVector &near_points = nearest_points[i];
            bool is_need_add = true;
            PointType downsample_result, mid_point;
            mid_point.x = std::floor(feats_down_world->points[i].x / MAP_FILTER_SIZE) * MAP_FILTER_SIZE + 0.5 * MAP_FILTER_SIZE;
            mid_point.y = std::floor(feats_down_world->points[i].y / MAP_FILTER_SIZE) * MAP_FILTER_SIZE + 0.5 * MAP_FILTER_SIZE;
            mid_point.z = std::floor(feats_down_world->points[i].z / MAP_FILTER_SIZE) * MAP_FILTER_SIZE + 0.5 * MAP_FILTER_SIZE;
            float dist = calc_dist(feats_down_world->points[i], mid_point);

            if (std::fabs(near_points[0].x - mid_point.x) > 0.5 * MAP_FILTER_SIZE &&
                std::fabs(near_points[0].y - mid_point.y) > 0.5 * MAP_FILTER_SIZE &&
                std::fabs(near_points[0].z - mid_point.z) > 0.5 * MAP_FILTER_SIZE) {
                point_no_need_downsample.push_back(feats_down_world->points[i]);
                continue;
            }

            if (near_points.size() >= NUM_MATCH_POINTS) {
                for (int j = 0; j < NUM_MATCH_POINTS; ++j) {
                    if (calc_dist(near_points[j], mid_point) < dist) {
                        is_need_add = false;
                        break;
                    }
                }
            }

            if (is_need_add) {
                point_to_add.push_back(feats_down_world->points[i]);
            }
        }
        else {
            point_to_add.push_back(feats_down_world->points[i]);
        }
    }

    ikd_tree.Add_Points(point_to_add, true);
    ikd_tree.Add_Points(point_no_need_downsample, false);
}

void h_share_model(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
{
    laser_cloud_origan->clear(); 
    corr_normal_vector->clear(); 

    for (uint32_t i = 0; i < feats_down_size; ++i) {
        PointType &point_body = feats_down_body->points[i]; 
        PointType &point_world = feats_down_world->points[i]; 

        Eigen::Vector3d p_body(point_body.x, point_body.y, point_body.z);
        Eigen::Vector3d p_global(s.rot * (s.offset_R_L_I * p_body + s.offset_T_L_I) + s.pos);
        point_world.x = p_global(0);
        point_world.y = p_global(1);
        point_world.z = p_global(2);
        point_world.intensity = point_body.intensity;

        std::vector<float> point_search_dist(NUM_MATCH_POINTS);
        auto &near_points = nearest_points[i];

        if (ekfom_data.converge) {
            ikd_tree.Nearest_Search(point_world, NUM_MATCH_POINTS, near_points, point_search_dist);
            point_selected_surf[i] = near_points.size() < NUM_MATCH_POINTS ? 
                                     false : point_search_dist[NUM_MATCH_POINTS - 1] > 5 ? 
                                     false : true;
        }

        if (!point_selected_surf[i]) continue;

        Eigen::Matrix<float, 4, 1> p_abcd;
        point_selected_surf[i] = false;
        if (esti_plane(p_abcd, near_points, 0.1f)) {
            float pd2 = p_abcd(0) * point_world.x + 
                        p_abcd(1) * point_world.y + 
                        p_abcd(2) * point_world.z + 
                        p_abcd(3);
            float s = 1 - 0.9 * std::fabs(pd2) / std::sqrt(p_body.norm());

            if (s > 0.9) {
                point_selected_surf[i] = true;
                normal_vector->points[i].x = p_abcd(0);
                normal_vector->points[i].y = p_abcd(1);
                normal_vector->points[i].z = p_abcd(2);
                normal_vector->points[i].intensity = pd2;
            }
        }
    }

    feats_effect_num = 0;
    for (uint32_t i = 0; i < feats_down_size; i++) {
        if (point_selected_surf[i]) {
            laser_cloud_origan->points[feats_effect_num] = feats_down_body->points[i];
            corr_normal_vector->points[feats_effect_num] = normal_vector->points[i];
            feats_effect_num++;
        }
    }

    if (feats_effect_num < 1) {
        ekfom_data.valid = false;
        std::cerr << "No Effective Points!" << std::endl;
        return;
    }

    ekfom_data.h_x = Eigen::MatrixXd::Zero(feats_effect_num, 12);
    ekfom_data.h.resize(feats_effect_num);

    for (uint32_t i = 0; i < feats_effect_num; ++i) {
        const PointType &p = laser_cloud_origan->points[i];
        Eigen::Vector3d point_this_be(p.x, p.y, p.z);
        Eigen::Matrix3d point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);

        Eigen::Vector3d point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        Eigen::Matrix3d point_crossmat;
        point_crossmat << SKEW_SYM_MATRX(point_this);

        const PointType &p_norm = corr_normal_vector->points[i];
        Eigen::Vector3d norm_vec(p_norm.x, p_norm.y, p_norm.z);

        Eigen::Vector3d c(s.rot.conjugate() * norm_vec);
        Eigen::Vector3d a(point_crossmat * c);
        Eigen::Vector3d b(point_be_crossmat * s.offset_R_L_I.conjugate() * c);

        ekfom_data.h_x.block<1, 12>(i, 0) << p_norm.x, p_norm.y, p_norm.z, VEC_FROM_ARRAY(a), VEC_FROM_ARRAY(b), VEC_FROM_ARRAY(c);
        ekfom_data.h(i) = -p_norm.intensity;
    }
}


class LaserMappingNode : public rclcpp::Node
{
public:
    LaserMappingNode(const std::string &node_name)
        : Node(node_name)
    {
        path.header.stamp = this->get_clock()->now();
        path.header.frame_id = "camera_init";
        
        down_size_filter_surf.setLeafSize(MAP_FILTER_SIZE, MAP_FILTER_SIZE, MAP_FILTER_SIZE);

        memset(point_selected_surf, true, sizeof(point_selected_surf));

        p_imu->setExtrinsic(Eigen::Vector3d(0.0189, 0.02464, -0.0565), Eigen::Matrix3d::Identity());
        p_imu->setGyrCov(Eigen::Vector3d(0.1, 0.1, 0.1));
        p_imu->setAccCov(Eigen::Vector3d(0.1, 0.1, 0.1));
        p_imu->setGyrBiasCov(Eigen::Vector3d(0.0001, 0.0001, 0.0001));
        p_imu->setAccBiasCov(Eigen::Vector3d(0.0001, 0.0001, 0.0001));

        std::fill(epsi, epsi + 23, 0.001);
        kf.init_dyn_share(get_f, df_dx, df_dw, h_share_model, 3, epsi);

        pub_laser_cloud_world_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/cloud_registered",
            20
        );

        pub_laser_cloud_body_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/cloud_registered_body",
            20
        );

        pub_laser_cloud_map_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/laser_map",
            20
        );

        pub_path_ = this->create_publisher<nav_msgs::msg::Path>(
            "/path",
            20
        );

        sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/livox/imu", 
            10, 
            imuCallback
        );
        sub_pcl_custom_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
            "/livox/lidar", 
            20, 
            pclCustomCallback
        );

        auto period_ms = std::chrono::milliseconds(static_cast<int64_t>(1000.0 / 100.0));
        timer_ = rclcpp::create_timer(
            this, 
            this->get_clock(),
            period_ms,
            std::bind(&LaserMappingNode::timerCallback, this)
        );

        auto map_period_ms = std::chrono::milliseconds(static_cast<int64_t>(1000.0));
        map_pub_timer_ = rclcpp::create_timer(
            this,
            this->get_clock(),
            map_period_ms,
            std::bind(&LaserMappingNode::mapPubCallback, this)
        );

        RCLCPP_INFO(this->get_logger(), "Node init finished");
    }
    ~LaserMappingNode()
    {
    }

private:
    void timerCallback()
    {
        if (syncPackages(measures)) {
            if (is_first_scan) {
                first_lidar_time = measures.lidar_beg_time;
                is_first_scan = false;
                return;
            }

            p_imu->process(measures, kf, feats_undistort);
            point_state = kf.get_x();
            std::cout << point_state.pos << std::endl;
            lidar_pos = point_state.pos + point_state.rot * point_state.offset_T_L_I;

            if (feats_undistort->empty() || (feats_undistort == NULL)) {
                RCLCPP_WARN(this->get_logger(), "No point, skip this scan");
                return;
            }

            is_ekf_init = (measures.lidar_beg_time - first_lidar_time) < 0.1 ? false : true;

            laserMapFovSegment();

            down_size_filter_surf.setInputCloud(feats_undistort);
            down_size_filter_surf.filter(*feats_down_body);
            feats_down_size = feats_down_body->points.size();

            if (ikd_tree.Root_Node == nullptr) {
                RCLCPP_INFO(this->get_logger(), "Initialize the map kdtree");
                if (feats_down_size > 5) {
                    ikd_tree.set_downsample_param(MAP_FILTER_SIZE);
                    feats_down_world->resize(feats_down_size);
                    for (uint32_t i = 0; i < feats_down_size; ++i) {
                        pointBodyToWorld(feats_down_body->points[i], feats_down_world->points[i]);
                    }
                    ikd_tree.Build(feats_down_world->points);
                }
                return;
            }

            if (feats_down_size < 5) {
                RCLCPP_WARN(this->get_logger(), "No point, skip this scan");
                return;
            }

            normal_vector->resize(feats_down_size);
            feats_down_world->resize(feats_down_size);
            nearest_points.resize(feats_down_size);

            double solve_h_time = 0;
            kf.update_iterated_dyn_share_modified(0.001, solve_h_time);
            point_state = kf.get_x();
            lidar_pos = point_state.pos + point_state.rot * point_state.offset_T_L_I;
            geo_quat.x = point_state.rot.coeffs()[0];
            geo_quat.y = point_state.rot.coeffs()[1];
            geo_quat.z = point_state.rot.coeffs()[2];
            geo_quat.w = point_state.rot.coeffs()[3];

            mapIncremental();

            publishPath(pub_path_);
            publishFrameWorld(pub_laser_cloud_world_);//publish downsample pointcloud
            // publishFrameBody(pub_laser_cloud_body_);//publish undistort pointcloud
        }
    }

    void mapPubCallback()
    {
        publishMap(pub_laser_cloud_map_);
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_world_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_body_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_map_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl_pc2_;
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_pcl_custom_;

    rclcpp::TimerBase::SharedPtr timer_, map_pub_timer_;

    double epsi[23] = {0.01};
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    signal(SIGINT, sigHandler);

    rclcpp::spin(std::make_shared<LaserMappingNode>("laser_mapping_node"));

    if (rclcpp::ok())
        rclcpp::shutdown();

    return 0;
}