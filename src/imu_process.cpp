#include "laser_mapping/imu_process.h"

#define MAX_INIT_COUNT (10)

bool time_list(PointType &x, PointType &y) {return (x.curvature < y.curvature);}

ImuProcess::ImuProcess()
    : is_first_frame_(true)
    , is_need_init_(true)
    , init_iter_num_(1)
    , last_lidar_end_time_(0.0)
{
    Q = process_noise_cov();

    cov_acc_ = Eigen::Vector3d(0.1, 0.1, 0.1);
    cov_gyr_ = Eigen::Vector3d(0.1, 0.1, 0.1);
    cov_bias_acc_ = Eigen::Vector3d(0.0001, 0.0001, 0.0001);
    cov_bias_gyr_ = Eigen::Vector3d(0.0001, 0.0001, 0.0001);
    mean_acc_ = Eigen::Vector3d(0, 0, -1);
    mean_gyr_ = Eigen::Vector3d(0, 0, 0);
    last_gyr_ = Eigen::Vector3d(0, 0, 0);

    lidar_T_wrt_imu_ = Eigen::Vector3d(0, 0, 0);
    lidar_R_wrt_imu_ = Eigen::Matrix3d::Identity();

    last_imu_.reset(new sensor_msgs::msg::Imu());
}

ImuProcess::~ImuProcess()
{
}

void ImuProcess::setExtrinsic(const Eigen::Vector3d &imu_t, const Eigen::Matrix3d &imu_r)
{
    lidar_T_wrt_imu_ = imu_t;
    lidar_R_wrt_imu_ = imu_r;
}

void ImuProcess::setGyrCov(const Eigen::Vector3d &cov_gyro)
{
    cov_gyr_scale_ = cov_gyro;
}

void ImuProcess::setAccCov(const Eigen::Vector3d &cov_acc)
{
    cov_acc_scale_ = cov_acc;
}

void ImuProcess::setGyrBiasCov(const Eigen::Vector3d &bias)
{
    cov_bias_gyr_ = bias;
}

void ImuProcess::setAccBiasCov(const Eigen::Vector3d &bias)
{
    cov_bias_acc_ = bias;
}

void ImuProcess::reset()
{
    mean_acc_ = Eigen::Vector3d(0, 0, -1.0);
    mean_gyr_ = Eigen::Vector3d(0, 0, 0);
    last_gyr_ = Eigen::Vector3d(0, 0, 0);

    is_need_init_ = true;
    init_iter_num_ = 1;

    imu_pose_.clear();
    last_imu_.reset(new sensor_msgs::msg::Imu());
}

void ImuProcess::imuInit(const MeasureGroup &meas, esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state, int &N)
{
    Eigen::Vector3d cur_acc, cur_gyr;

    if (is_first_frame_) {
        is_first_frame_ = false;
        N = 1;
        reset();

        const auto &imu_acc = meas.imu.front()->linear_acceleration;
        const auto &imu_gyr = meas.imu.front()->angular_velocity;

        mean_acc_ << imu_acc.x, imu_acc.y, imu_acc.z;
        mean_gyr_ << imu_gyr.x, imu_gyr.y, imu_gyr.z;
    }

    for (const auto &imu : meas.imu) {
        const auto &imu_acc = imu->linear_acceleration;
        const auto &imu_gyr = imu->angular_velocity;
        cur_acc << imu_acc.x, imu_acc.y, imu_acc.z;
        cur_gyr << imu_gyr.x, imu_gyr.y, imu_gyr.z;

        mean_acc_ += (cur_acc - mean_acc_) / N;
        mean_gyr_ += (cur_gyr - mean_gyr_) / N;

        N++;
    }

    state_ikfom init_x = kf_state.get_x();
    init_x.grav = S2(-mean_acc_ / mean_acc_.norm() * G_m_s2);
    init_x.bg = mean_gyr_;
    init_x.offset_T_L_I = lidar_T_wrt_imu_;
    init_x.offset_R_L_I = lidar_R_wrt_imu_;
    kf_state.change_x(init_x);

    esekfom::esekf<state_ikfom, 12, input_ikfom>::cov init_p = kf_state.get_P();
    init_p.setIdentity();
    init_p(6, 6) = init_p(7, 7) = init_p(8, 8) = 0.00001;
    init_p(9, 9) = init_p(10, 10) = init_p(11, 11) = 0.00001;
    init_p(15, 15) = init_p(16, 16) = init_p(17, 17) = 0.0001;
    init_p(18, 18) = init_p(19, 19) = init_p(20, 20) = 0.001;
    init_p(21, 21) = init_p(22, 22) = 0.00001;
    kf_state.change_P(init_p);

    last_imu_ = meas.imu.back();
}
uint16_t undistort_cnt = 0;
void ImuProcess::undistortPcl(
    const MeasureGroup &meas,
    esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state,
    PointCloudXYZI &pcl_out
)
{
    undistort_cnt++;
    std::cout << undistort_cnt << "----imu undistort----" << std::endl;

    auto v_imu = meas.imu;
    v_imu.push_front(last_imu_);

    // const double &imu_beg_time = rclcpp::Time(v_imu.front()->header.stamp).seconds();
    const double &imu_end_time = rclcpp::Time(v_imu.back()->header.stamp).seconds();
    const double &pcl_beg_time = meas.lidar_beg_time;
    const double &pcl_end_time = meas.lidar_end_time;

    // std::cout << std::fixed << std::setprecision(6) << imu_end_time << " ";
    // std::cout << std::fixed << std::setprecision(6) << pcl_beg_time << " ";
    // std::cout << std::fixed << std::setprecision(6) << pcl_end_time << std::endl;

    pcl_out = *(meas.lidar);
    sort(pcl_out.points.begin(), pcl_out.points.end(), time_list);

    state_ikfom imu_state = kf_state.get_x();
    imu_pose_.clear();
    imu_pose_.push_back(set_pose6d(0.0, last_acc_, last_gyr_, imu_state.vel, imu_state.pos, imu_state.rot.toRotationMatrix()));

    Eigen::Vector3d avr_gyr, avr_acc, imu_acc, imu_gyr, imu_pos;
    Eigen::Matrix3d imu_rot;

    double dt = 0;
    input_ikfom in;

    for (auto it_imu = v_imu.begin(); it_imu < (v_imu.end() - 1); it_imu++) {
        auto &&head = *(it_imu);
        auto &&tail = *(it_imu + 1);

        double tail_stamp = rclcpp::Time(tail->header.stamp).seconds();
        double head_stamp = rclcpp::Time(head->header.stamp).seconds();

        if (tail_stamp < last_lidar_end_time_) continue;

        avr_gyr << 0.5 * (head->angular_velocity.x + tail->angular_velocity.x),
                   0.5 * (head->angular_velocity.y + tail->angular_velocity.y),
                   0.5 * (head->angular_velocity.z + tail->angular_velocity.z);
        avr_acc << 0.5 * (head->linear_acceleration.x + tail->linear_acceleration.x),
                   0.5 * (head->linear_acceleration.y + tail->linear_acceleration.y),
                   0.5 * (head->linear_acceleration.z + tail->linear_acceleration.z);

        avr_acc = avr_acc * G_m_s2 / mean_acc_.norm();

        if (head_stamp < last_lidar_end_time_) {
            dt = tail_stamp - last_lidar_end_time_;
        }
        else {
            dt = tail_stamp - head_stamp;
        }

        in.acc = avr_acc;
        in.gyro = avr_gyr;
        kf_state.predict(dt, Q, in);

        imu_state = kf_state.get_x();
        last_gyr_ = avr_gyr - imu_state.bg;
        last_acc_  = imu_state.rot * (avr_acc - imu_state.ba);

        for(int i = 0; i < 3; i++) {
            last_acc_[i] += imu_state.grav[i];
        }

        double &&offset_time = tail_stamp - pcl_beg_time;
        imu_pose_.push_back(set_pose6d(offset_time, last_acc_, last_gyr_, imu_state.vel, imu_state.pos, imu_state.rot.toRotationMatrix()));
    }

    dt = (pcl_end_time >= imu_end_time) ? (pcl_end_time - imu_end_time) : (imu_end_time - pcl_end_time);
    kf_state.predict(dt, Q, in);

    imu_state = kf_state.get_x();
    last_imu_ = meas.imu.back();
    last_lidar_end_time_ = pcl_end_time;

    if (pcl_out.points.begin() == pcl_out.points.end()) return;

    auto it_pcl = pcl_out.points.end() - 1;
    for (auto it_pose = imu_pose_.end() - 1; it_pose != imu_pose_.begin(); it_pose--) {
        auto head = it_pose - 1;
        auto tail = it_pose;

        imu_rot << MAT_FROM_ARRAY(head->rot);
        imu_gyr << VEC_FROM_ARRAY(head->vel);
        imu_pos << VEC_FROM_ARRAY(head->pos);
        imu_acc << VEC_FROM_ARRAY(tail->acc);
        avr_gyr << VEC_FROM_ARRAY(tail->gyr);

        for(; it_pcl->curvature / double(1000) >= head->offset_time; it_pcl --) {
            dt = it_pcl->curvature / double(1000) - head->offset_time;

            Eigen::Matrix3d R_i(imu_rot * Exp(avr_gyr, dt));
            Eigen::Vector3d P_i(it_pcl->x, it_pcl->y, it_pcl->z);
            Eigen::Vector3d T_ei(imu_pos + imu_gyr * dt + 0.5 * imu_acc * dt * dt - imu_state.pos);
            Eigen::Vector3d P_compensate = 
                imu_state.offset_R_L_I.conjugate() * 
                (imu_state.rot.conjugate() * 
                (R_i * (imu_state.offset_R_L_I * P_i + imu_state.offset_T_L_I) + T_ei) - 
                imu_state.offset_T_L_I);

            it_pcl->x = P_compensate(0);
            it_pcl->y = P_compensate(1);
            it_pcl->z = P_compensate(2);

            if (it_pcl == pcl_out.points.begin()) break;
        }
    }
}

void ImuProcess::process(
    const MeasureGroup &meas, 
    esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state, 
    PointCloudXYZI::Ptr pcl_un
)
{
    if(meas.imu.empty()) return;
    assert(meas.lidar != nullptr);

    if (is_need_init_) {
        imuInit(meas, kf_state, init_iter_num_);

        if (init_iter_num_ > MAX_INIT_COUNT) {
            is_need_init_ = false;

            cov_acc_ = cov_acc_scale_;
            cov_gyr_ = cov_gyr_scale_;

            Q.block<3, 3>(0, 0).diagonal() = cov_gyr_;
            Q.block<3, 3>(3, 3).diagonal() = cov_acc_;
            Q.block<3, 3>(6, 6).diagonal() = cov_bias_gyr_;
            Q.block<3, 3>(9, 9).diagonal() = cov_bias_acc_;

            std::cout << "IMU Initial Done" << std::endl;
        }

        return;
    }

    undistortPcl(meas, kf_state, *pcl_un);
}