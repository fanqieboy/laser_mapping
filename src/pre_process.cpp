#include "laser_mapping/pre_process.h"


PreProcess::PreProcess()
    : point_filter_num_(3)
    , blind_(0.1)
{
}

PreProcess::~PreProcess()
{
}

void PreProcess::process(const livox_ros_driver2::msg::CustomMsg::UniquePtr &msg, PointCloudXYZI::Ptr& pcl_out)
{
    customMsgHandler(msg);
    *pcl_out = pl_surf_;
}

void PreProcess::process(const sensor_msgs::msg::PointCloud2::UniquePtr &msg, PointCloudXYZI::Ptr& pcl_out)
{
    pointCloud2Handler(msg);
    *pcl_out = pl_surf_;
}

void PreProcess::customMsgHandler(const livox_ros_driver2::msg::CustomMsg::UniquePtr &msg)
{
    pl_surf_.clear();
    pl_corn_.clear();
    pl_full_.clear();

    uint32_t point_size = msg->point_num;

    pl_corn_.reserve(point_size);
    pl_surf_.reserve(point_size);
    pl_full_.reserve(point_size);

    uint16_t valid_num = 0;

    for (uint32_t i = 1; i < point_size; ++i) {
        valid_num++;
        
        pl_full_[i].x = msg->points[i].x;
        pl_full_[i].y = msg->points[i].y;
        pl_full_[i].z = msg->points[i].z;
        pl_full_[i].intensity = msg->points[i].reflectivity;
        pl_full_[i].curvature = msg->points[i].offset_time / float(1000000);
        
        if (valid_num % point_filter_num_ == 0) {
            if (((std::abs(pl_full_[i].x - pl_full_[i - 1].x) > 1e-7)
                || (std::abs(pl_full_[i].y - pl_full_[i - 1].y) > 1e-7)
                || (std::abs(pl_full_[i].z - pl_full_[i - 1].z) > 1e-7))
                && (pl_full_[i].x * pl_full_[i].x + pl_full_[i].y * pl_full_[i].y + pl_full_[i].z * pl_full_[i].z > 
                (blind_ * blind_))) {
                pl_surf_.push_back(pl_full_[i]);
            }
        }
    }
}

void PreProcess::pointCloud2Handler(const sensor_msgs::msg::PointCloud2::UniquePtr &msg)
{
    pl_surf_.clear();
    pl_corn_.clear();
    pl_full_.clear();
}
