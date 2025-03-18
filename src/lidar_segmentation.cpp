#include "urban_road_filter/data_structures.hpp"

// Global variables.
const int channels = 64;         // The number of channels of the LIDAR.
std::string params::fixedFrame;  // Fixed Frame.
std::string params::topicName =  "/lexus3/os_left/points";  // Subscribed topic.
bool params::x_zero_method, params::z_zero_method,
    params::star_shaped_method;  // Methods of roadside detection.
float params::interval;          // Acceptable interval for the LIDAR's vertical angular resolution.
float params::min_X, params::max_X, params::min_Y, params::max_Y, params::min_Z,
    params::max_Z;  // Dimensions of detection area.

bool params::polysimp_allow = true;  // Enable polygon simplification.
bool params::zavg_allow = true;      // Enable usage of average 'z' value as polygon height.
float params::polysimp = 0.5;        // Coefficient of polygon simplification (ramer-douglas-peucker).
float params::polyz = -1.5;          // Manually set z-coordinate (output polygon).


int ghostcount = 0;  // Counter variable helping to remove obsolete markers (ghosts).

void marker_init(visualization_msgs::msg::Marker& m)
{
  m.pose.position.x = 0.0;
  m.pose.position.y = 0.0;
  m.pose.position.z = 0.0;

  m.pose.orientation.x = 0.0;
  m.pose.orientation.y = 0.0;
  m.pose.orientation.z = 0.0;
  m.pose.orientation.w = 1.0;

  m.scale.x = 0.5;
  m.scale.y = 0.5;
  m.scale.z = 0.5;
}

inline std_msgs::msg::ColorRGBA setcolor(float r, float g, float b, float a)
{
  std_msgs::msg::ColorRGBA c;
  c.r = r;
  c.g = g;
  c.b = b;
  c.a = a;
  return c;
}

Detector::Detector(const rclcpp::Node::SharedPtr& node)
{
  // Set QoS settings TODO: fix this or make it parameterizable
  rclcpp::QoS qos_settings1 = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();
  // Reliability: BEST_EFFORT
  // History (Depth): KEEP_LAST (5)
  // Durability: VOLATILE
  
  // Subscribing to the given topic
  sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      params::topicName, qos_settings1, std::bind(&Detector::filtered, this, std::placeholders::_1));

  // Publishing filtered points
  pub_road = node->create_publisher<sensor_msgs::msg::PointCloud2>("road", 1);
  pub_high = node->create_publisher<sensor_msgs::msg::PointCloud2>("curb", 1);
  pub_box = node->create_publisher<sensor_msgs::msg::PointCloud2>("roi", 1);  // ROI - region of interest
  pub_pobroad = node->create_publisher<sensor_msgs::msg::PointCloud2>("road_probably", 1);
  pub_marker = node->create_publisher<visualization_msgs::msg::MarkerArray>("road_marker", 1);

  // callback_handle_ = this->add_on_set_parameters_callback(std::bind(&ParameterManager::parametersCallback, this, std::placeholders::_1));

  // Detector::beam_init();

  RCLCPP_INFO(node->get_logger(), "Ready");
}

/*FUNCTIONS*/

/*recursive, quick sorting function (1/2)*/
int Detector::partition(std::vector<std::vector<Point3D>>& array3D, int arc, int low, int high)
{
  float pivot = array3D[arc][high].alpha;
  int i = (low - 1);
  for (int j = low; j <= high - 1; j++)
  {
    if (array3D[arc][j].alpha < pivot)
    {
      i++;
      std::swap(array3D[arc][i], array3D[arc][j]);
    }
  }
  std::swap(array3D[arc][i + 1], array3D[arc][high]);
  return (i + 1);
}

void Detector::quickSort(std::vector<std::vector<Point3D>>& array3D, int arc, int low, int high)
{
  if (low < high)
  {
    int pi = partition(array3D, arc, low, high);
    quickSort(array3D, arc, low, pi - 1);
    quickSort(array3D, arc, pi + 1, high);
  }
}

void Detector::filtered(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  // RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "Received point cloud message frame id: ");// msg->header.frame_id.c_str());
  pcl::PointCloud<pcl::PointXYZI> cloud;
  pcl::fromROSMsg(*msg, cloud);
  int i, j;

  pcl::PointXYZI pt;  // Temporary variable for storing a point
  auto cloud_filtered_Box =
      std::make_shared<pcl::PointCloud<pcl::PointXYZI>>(cloud);  // All points in the detection area
  pcl::PointCloud<pcl::PointXYZI> cloud_filtered_Road;           // Filtered points (driveable road)
  pcl::PointCloud<pcl::PointXYZI> cloud_filtered_ProbablyRoad;   // Filtered points (non-driveable road)
  pcl::PointCloud<pcl::PointXYZI> cloud_filtered_High;           // Filtered points (high objects)

  auto filterCondition = std::make_shared<FilteringCondition<pcl::PointXYZI>>([=](const pcl::PointXYZI& point) {
    return point.x >= params::min_X && point.x <= params::max_X && point.y >= params::min_Y &&
           point.y <= params::max_Y && point.z >= params::min_Z && point.z <= params::max_Z &&
           point.x + point.y + point.z != 0;
  });
  pcl::ConditionalRemoval<pcl::PointXYZI> condition_removal;
  condition_removal.setCondition(filterCondition);
  condition_removal.setInputCloud(cloud_filtered_Box);
  condition_removal.filter(*cloud_filtered_Box);

  /*number of points in the detection area*/
  size_t piece = cloud_filtered_Box->points.size();

  /*A minimum of 30 points are requested in the detection area to avoid errors.
  Also, there is not much point in evaluating less data than that.*/
  if (piece < 30)
  {
    return;
  }

  std::vector<Point2D> array2D(piece);

  /*variable for storing the input for trigonometric functions*/
  float bracket;

  /*A 1D array containing the various angular resolutions.
  This equals to the number of LiDAR channels.
  It is important to fill it with 0 values.*/
  float angle[channels] = { 0 };

  /*This helps to fill the 1D array containing the angular resolutions.*/
  int index = 0;

  /*whether the given angle corresponds to a new arc*/
  int newCircle;

  /*filling the 2D array*/
  for (size_t i = 0; i < piece; i++)
  {
    /*--- filling the first 4 columns ---*/
    array2D[i].p = cloud_filtered_Box->points[i];
    array2D[i].d = sqrt(pow(array2D[i].p.x, 2) + pow(array2D[i].p.y, 2) + pow(array2D[i].p.z, 2));

    /*--- filling the 5. column ---*/
    bracket = abs(array2D[i].p.z) / array2D[i].d;

    /*required because of rounding errors*/
    if (bracket < -1)
      bracket = -1;
    else if (bracket > 1)
      bracket = 1;

    /*calculation and conversion to degrees*/
    if (array2D[i].p.z < 0)
    {
      array2D[i].alpha = acos(bracket) * 180 / M_PI;
    }
    else
    {
      array2D[i].alpha = (asin(bracket) * 180 / M_PI) + 90;
    }

    /*setting the index*/
    /*Our basic assumption is that the angle corresponds to a new circle/arc.*/
    newCircle = 1;

    /*If this value has already occured (within the specified interval), then this is not a new arc.
    Which means that "newCircle = 0", we can exit the loop, no further processing required.*/
    for (int j = 0; j < channels; j++)
    {
      if (angle[j] == 0)
        break;

      if (abs(angle[j] - array2D[i].alpha) <= params::interval)
      {
        newCircle = 0;
        break;
      }
    }

    /*If no such value is registered in the array, then it's a new circle/arc.*/
    if (newCircle == 1)
    {
      /*We cannot allow the program to halt with a segmentation fault error.
      If for any reason there would come to be more than 64 arcs/circles, an error would occur.*/
      if (index < channels)
      {
        angle[index] = array2D[i].alpha;
        index++;
      }
    }
  }
  /*calling starShapedSearch algorithm*/
  if (params::star_shaped_method)
    Detector::starShapedSearch(array2D);

  /*Sorting the angular resolutions by ascending order...
  The smallest will be the first arc, etc..*/
  std::sort(angle, angle + index);

  std::vector<std::vector<Point3D>> array3D(channels, std::vector<Point3D>(piece));

  /*This is required to set up the row indices of
  the groups ("channels") containing the arcs.
  It is important to fill it with 0 values.*/
  int indexArray[channels] = { 0 };

  /*A 1D array. The values of points that have the greatest distance from the origo.*/
  float maxDistance[channels] = { 0 };

  /*variable helping to handle errors caused by wrong number of channels.*/
  int results;

  /*filling the 3D array*/
  for (size_t i = 0; i < piece; i++)
  {
    results = 0;

    /*selecting the desired arc*/
    for (j = 0; j < index; j++)
    {
      if (abs(angle[j] - array2D[i].alpha) <= params::interval)
      {
        results = 1;
        break;
      }
    }

    if (results == 1)
    {
      /*assigning values from the 2D array*/
      array3D[j][indexArray[j]].p = array2D[i].p;

      /*the known "high" points*/
      if (params::star_shaped_method)
        array3D[j][indexArray[j]].isCurbPoint = array2D[i].isCurbPoint;

      /*The only difference here is that the distance is calculated in 2D - with no regard to the 'z' value.*/
      array3D[j][indexArray[j]].d = sqrt(pow(array2D[i].p.x, 2) + pow(array2D[i].p.y, 2));

      /*filling the 5. column with the angular position of points, in degrees.*/
      bracket = (abs(array3D[j][indexArray[j]].p.x)) / (array3D[j][indexArray[j]].d);
      if (bracket < -1)
        bracket = -1;
      else if (bracket > 1)
        bracket = 1;

      if (array3D[j][indexArray[j]].p.x >= 0 && array3D[j][indexArray[j]].p.y <= 0)
      {
        array3D[j][indexArray[j]].alpha = asin(bracket) * 180 / M_PI;
      }
      else if (array3D[j][indexArray[j]].p.x >= 0 && array3D[j][indexArray[j]].p.y > 0)
      {
        array3D[j][indexArray[j]].alpha = 180 - (asin(bracket) * 180 / M_PI);
      }
      else if (array3D[j][indexArray[j]].p.x < 0 && array3D[j][indexArray[j]].p.y >= 0)
      {
        array3D[j][indexArray[j]].alpha = 180 + (asin(bracket) * 180 / M_PI);
      }
      else
      {
        array3D[j][indexArray[j]].alpha = 360 - (asin(bracket) * 180 / M_PI);
      }

      if (array3D[j][indexArray[j]].d > maxDistance[j])
      {
        maxDistance[j] = array3D[j][indexArray[j]].d;
      }

      indexArray[j]++;
    }
  }

  if (params::x_zero_method)
    Detector::xZeroMethod(array3D, index, indexArray);
  if (params::z_zero_method)
    Detector::zZeroMethod(array3D, index, indexArray);
  float d;

  /*-- step 2.: filtering road points --*/
  /*ordering the elements of the array by angle on every arc*/
  for (i = 0; i < index; i++)
  {
    quickSort(array3D, i, 0, indexArray[i] - 1);
  }
  /*blindspot detection*/
  Detector::blindSpots(array3D, index, indexArray, maxDistance);
  // Publish the filtered point clouds.
  sensor_msgs::msg::PointCloud2 output;
  pcl::toROSMsg(cloud_filtered_Road, output);
  pub_road->publish(output);

  pcl::toROSMsg(cloud_filtered_ProbablyRoad, output);
  pub_pobroad->publish(output);

  pcl::toROSMsg(cloud_filtered_High, output);
  pub_high->publish(output);

  pcl::toROSMsg(*cloud_filtered_Box, output);
  pub_box->publish(output);
}