// spatial_sim.cpp
// Written Ian Rankin Febuary 2026.
//
// Implementation file of the spatial sim file.
// A modification of stageros that adds support for a generic spatial field that
// can be used for things like salinity, temperature, or chemical concentration.

#include "spatial_sim.h"

#include "math.h"

int8_t value_to_occupancy(double value)
{
    // Convert a double value to an int8_t occupancy value in the range [0, 100]
    // You can adjust this function based on the expected range of your spatial field values
    
    double min_v = 0.0;
    double max_v = 15.0;

    double v = (value - min_v) / (max_v - min_v);
    if (v < 0.0)
        v = 0.0;
    else if (v > 1.0)
        v = 1.0;

    return (int8_t) (v * 100);
}


SpatialField::SpatialField(){}
SpatialField::~SpatialField(){}


// get_grid
// This function generates a grid of points within the specified bounds and resolution.
// Used for visualizing the spatial field in rviz.
// @param x_min: minimum x coordinate of the grid
// @param x_max: maximum x coordinate of the grid
// @param y_min: minimum y coordinate of the grid
// @param y_max: maximum y coordinate of the grid
// @param resolution: distance between adjacent grid points
//
// @return: a GridCells message containing the grid points
nav_msgs::msg::OccupancyGrid SpatialField::get_grid(double x_min, double x_max, double y_min, double y_max, double resolution, rclcpp::Time timestamp)
{
    nav_msgs::msg::OccupancyGrid grid;
    grid.header.stamp = timestamp;
    grid.header.frame_id = "map"; // You can change this to the appropriate frame for your application
    grid.info.resolution = resolution;
    grid.info.width = static_cast<uint32_t>(x_max - x_min);
    grid.info.height = static_cast<uint32_t>(y_max - y_min);
    grid.info.origin.position.x = x_min;
    grid.info.origin.position.y = y_min;
    grid.info.origin.position.z = 0.0;
    
    // setup default quaternion for the grid origin
    grid.info.origin.orientation.x = 0.0;
    grid.info.origin.orientation.y = 0.0;
    grid.info.origin.orientation.z = 0.0;
    grid.info.origin.orientation.w = 1.0;

    // fill in the grid data with the values from the spatial field
    grid.data.resize(grid.info.width * grid.info.height);
    for (uint32_t y = 0; y < grid.info.height; ++y)
    {
        for (uint32_t x = 0; x < grid.info.width; ++x)
        {
            nav_msgs::msg::Odometry pose;
            pose.pose.pose.position.x = x_min + x * resolution;
            pose.pose.pose.position.y = y_min + y * resolution;
            pose.pose.pose.position.z = 0.0;
            pose.header.stamp = timestamp;

            double value = get_value(pose);

            grid.data[y * grid.info.width + x] = value_to_occupancy(value);
        } // end x for
    } // end y for

    return grid;
}






// ConstantField implementation
ConstantField::ConstantField(double value) : m_value(value) {}
double ConstantField::get_value(nav_msgs::msg::Odometry pose)
{
    return m_value;
}




// SinusoidalField implementation
SinusoidalField::SinusoidalField(double A, double f, double c) : m_A(A), m_f(f), m_c(c) {}

double SinusoidalField::get_value(nav_msgs::msg::Odometry pose)
{
    double x = pose.pose.pose.position.x;
    double y = pose.pose.pose.position.y;
    return m_c + m_A * sin(m_f * x * 2 * M_PI) * sin(m_f * y * 2 * M_PI);
}


// SinusoidalTemporalField implementation
SinusoidalTemporalField::SinusoidalTemporalField(
        double A, 
        double f, 
        double temporal_A, 
        double temporal_f, 
        double c) : 
    m_A(A), m_f(f), m_temporal_A(temporal_A), m_temporal_f(temporal_f), m_c(c) {}

double SinusoidalTemporalField::get_value(nav_msgs::msg::Odometry pose)
{
    double x = pose.pose.pose.position.x;
    double y = pose.pose.pose.position.y;
    double t = pose.header.stamp.sec + pose.header.stamp.nanosec * 1e-9;
    
    return m_c + m_A * 
            sin(m_f * x * 2 * M_PI + m_temporal_f * t * 2 * M_PI) * 
            sin(m_f * y * 2 * M_PI + m_temporal_f * t * 2 * M_PI);
}
