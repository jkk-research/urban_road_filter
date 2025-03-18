#pragma once

// Standard includes.
#include <vector>
#include <memory>
#include <functional>
#include <string>

// ROS 2 includes.
#include "rclcpp/rclcpp.hpp"

// Visualization markers.
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

// PCL includes.
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/conditional_removal.h>
#include <pcl/common/common.h>
#include <pcl_ros/transforms.hpp>

// ramer-douglas-peucker includes using Boost.Geometry.
#include <boost/geometry.hpp>
#include <boost/geometry/geometries/linestring.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/assign.hpp>
#include <boost/shared_ptr.hpp>

using namespace boost::assign;

typedef boost::geometry::model::d2::point_xy<float> xy;

struct Point2D {
    pcl::PointXYZI p;
    float d;
    float alpha;
    short isCurbPoint;
};

struct Point3D : public Point2D {
    float newY;
};

struct polar {
    int id;     // Original ID of point (from input cloud)
    float r;    // Radial coordinate
    float fi;   // Angular coordinate (ccw angle from x-axis)
};

struct box {
    std::vector<polar> p; // Points within the beam's area
    bool yx;              // Aligns more with y-axis than x-axis
    float o, d;           // Internal parameters (trigonometry)
};

namespace params {
    extern std::string fixedFrame;       // Fixed Frame
    extern std::string topicName;        // Subscribed topic
    extern bool x_zero_method, z_zero_method, star_shaped_method; // Detection methods
    extern bool blind_spots;             // Blind-spot correction flag
    extern float interval;               // Vertical angular resolution interval
    extern std::string cloud_topic;      // Cloud topic
    extern std::string world_frame;      // World frame
    extern double voxel_leaf_size;       // Voxel leaf size
    extern double x_filter_min;          // X filter min
    extern double x_filter_max;          // X filter max
    extern double y_filter_min;          // Y filter min
    extern double y_filter_max;          // Y filter max
    extern double z_filter_min;          // Z filter min
    extern double z_filter_max;          // Z filter max
    extern int plane_max_iterations;     // Plane max iterations
    extern double plane_distance_threshold; // Plane distance threshold
    extern double cluster_tolerance;     // Cluster tolerance
    extern int cluster_min_size;         // Cluster min size
    extern int cluster_max_size;         // Cluster max size

    extern float beamZone;               // Width of the beam zone
    extern float angleFilter1;           // Angle filter 1
    extern float angleFilter2;           // Angle filter 2
    extern float angleFilter3;           // Angle filter 3
    extern float min_X, max_X, min_Y, max_Y, min_Z, max_Z; // Area dimensions
    extern float kdev_param;             // Kdev parameter
    extern float kdist_param;            // Kdist parameter
    extern bool starbeam_filter;         // Starbeam filter toggle
    extern int dmin_param;               // Dmin parameter
    extern bool polysimp_allow;          // Polygon simplification allow
    extern bool zavg_allow;              // Z average allow
    extern float polysimp;               // Polygon simplification factor
    extern float polyz;                  // Manual Z coordinate for polygon
    extern float curbHeight;             // Curb height
    extern int curbPoints;               // Curb points
    extern float kdev_param;             // Kdev parameter
    extern float kdist_param;            // Kdist parameter
    extern int dmin_param;               // Dmin parameter
    extern int xDirection;             // X direction
};

template <typename PointT>
class FilteringCondition : public pcl::ConditionBase<PointT> {
public:
    using Ptr = std::shared_ptr<FilteringCondition<PointT>>;
    using ConstPtr = std::shared_ptr<const FilteringCondition<PointT>>;
    using FunctorT = std::function<bool(const PointT&)>;

    explicit FilteringCondition(FunctorT evaluator)
      : pcl::ConditionBase<PointT>(), evaluator_(std::move(evaluator))
    {}

    bool evaluate(const PointT &point) const override {
        return evaluator_(point);
    }

private:
    FunctorT evaluator_;
};

class Detector {
public:
    explicit Detector(const rclcpp::Node::SharedPtr & node);

    int partition(std::vector<std::vector<Point3D>>& array3D, int arc, int low, int high);
    void quickSort(std::vector<std::vector<Point3D>>& array3D, int arc, int low, int high);
    void filtered(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void starShapedSearch(std::vector<Point2D>& array2D);
    void beam_init();
    void xZeroMethod(std::vector<std::vector<Point3D>>& array3D, int index, int* indexArray);
    void zZeroMethod(std::vector<std::vector<Point3D>>& array3D, int index, int* indexArray);
    void blindSpots(std::vector<std::vector<Point3D>>& array3D, int index, int* indexArray, float* maxDistance);

private:
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_road;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_high;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_box;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_pobroad;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_marker;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub;

    boost::geometry::model::linestring<xy> line;
    boost::geometry::model::linestring<xy> simplified;

    std::vector<box> beams = std::vector<box>(360); // Beams
    std::vector<box *> beamp = std::vector<box *>(361); // Pointers to the beams (+1 -> 0 AND 360)
    float Kfi; // Internal parameter for assigning points to their corresponding sectors
};
