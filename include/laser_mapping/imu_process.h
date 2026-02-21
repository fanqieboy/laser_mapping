#ifndef IMU_PROCESS_H
#define IMU_PROCESS_H

#include <Eigen/Eigen>
#include <pcl_conversions/pcl_conversions.h>
#include <geometry_msgs/msg/vector3.hpp>

#include "common_lib.h"
#include "use-ikfom.hpp"


class ImuProcess
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    ImuProcess();
    ~ImuProcess();

    void setExtrinsic(const Eigen::Vector3d &imu_t, const Eigen::Matrix3d &imu_r);
    void setGyrCov(const Eigen::Vector3d &cov_gyr);
    void setAccCov(const Eigen::Vector3d &cov_acc);
    void setGyrBiasCov(const Eigen::Vector3d &cov_bias_gyr);
    void setAccBiasCov(const Eigen::Vector3d &cov_bias_acc);

    void process(
        const MeasureGroup &meas, 
        esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state, 
        PointCloudXYZI::Ptr pcl_un
    );

private:
    void reset();
    void imuInit(
        const MeasureGroup &meas, 
        esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state, 
        int &N
    );
    void undistortPcl(
        const MeasureGroup &meas,
        esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state,
        PointCloudXYZI &pcl_in_out
    );

    Eigen::Matrix<double, 12, 12> Q;
    bool is_first_frame_;
    bool is_need_init_;
    int init_iter_num_;
    double last_lidar_end_time_;

    Eigen::Matrix3d lidar_R_wrt_imu_;
    Eigen::Vector3d lidar_T_wrt_imu_;
    Eigen::Vector3d last_acc_, last_gyr_;
    Eigen::Vector3d mean_acc_, mean_gyr_;
    Eigen::Vector3d cov_acc_, cov_gyr_;
    Eigen::Vector3d cov_acc_scale_, cov_gyr_scale_;
    Eigen::Vector3d cov_bias_acc_, cov_bias_gyr_;

    sensor_msgs::msg::Imu::ConstSharedPtr last_imu_;
    std::vector<laser_mapping::msg::Pose6D> imu_pose_;
};

#endif
