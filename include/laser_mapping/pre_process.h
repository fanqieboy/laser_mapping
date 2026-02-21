#ifndef PRE_PROCESS_H
#define PRE_PROCESS_H

#include <rclcpp/rclcpp.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>


typedef pcl::PointXYZINormal PointType;
typedef pcl::PointCloud<PointType> PointCloudXYZI;

namespace livox_ros {
typedef struct {
    float x;            /**< X axis, Unit:m */
    float y;            /**< Y axis, Unit:m */
    float z;            /**< Z axis, Unit:m */
    float reflectivity; /**< Reflectivity   */
    uint8_t tag;        /**< Livox point tag   */
    uint8_t line;       /**< Laser line id     */
} LivoxPoint;
}
POINT_CLOUD_REGISTER_POINT_STRUCT(livox_ros::LivoxPoint,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (float, reflectivity, reflectivity)
    (uint8_t, tag, tag)
    (uint8_t, line, line)
)

class PreProcess
{
public:

    PreProcess();
    ~PreProcess();

    void process(const livox_ros_driver2::msg::CustomMsg::UniquePtr &msg, PointCloudXYZI::Ptr &pcl_out);
    void process(const sensor_msgs::msg::PointCloud2::UniquePtr &msg, PointCloudXYZI::Ptr &pcl_out);

private:
    void customMsgHandler(const livox_ros_driver2::msg::CustomMsg::UniquePtr &msg);
    void pointCloud2Handler(const sensor_msgs::msg::PointCloud2::UniquePtr &msg);

    PointCloudXYZI pl_full_, pl_corn_, pl_surf_;
    uint32_t point_filter_num_;
    double blind_;
};

#endif
