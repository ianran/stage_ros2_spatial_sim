// spatial_sim.h
// Written Ian Rankin Febuary 2026.
//
// A modification of stageros that adds support for a generic spatial field that
// can be used for things like salinity, temperature, or chemical concentration.


#ifndef SPATIAL_SIM_H
#define SPATIAL_SIM_H


#include <vector>

// roscpp
#include "rclcpp/rclcpp.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>


int8_t value_to_occupancy(double value);


// A base virtual class for the spatial field.  
//Users can inherit from this class and implement the getValue function to create their own spatial fields.
class SpatialField
{
public:
    // Constructor of the spatial field
    SpatialField();
    ~SpatialField();

    // A function that returns the value of the field at a given location and time
    virtual double get_value(nav_msgs::msg::Odometry pose) = 0;

    nav_msgs::msg::OccupancyGrid get_grid(double x_min, double x_max, double y_min, double y_max, double resolution, rclcpp::Time timestamp);


};


class ConstantField : public SpatialField
{
public:
    // Constructor of the constant field, takes a single value that will be returned for any input
    ConstantField(double value);


    // @override
    // getValue function that returns the constant value of the field regardless of the input pose
    double get_value(nav_msgs::msg::Odometry pose);

private:
    double m_value; // The constant value of the field
};


class SinusoidalField : public SpatialField
{
public:
    // Constructor of the sinusoidal field, takes parameters that define the amplitude and frequency of the sinusoidal variation
    SinusoidalField(double A = 5.0, double f = 0.05, double c = 8.0);

    // @override
    // getValue function that returns the constant value of the field regardless of the input pose
    double get_value(nav_msgs::msg::Odometry pose);
    
private:
    double m_A; // Amplitude of the sinusoidal variation
    double m_f; // Frequency of the sinusoidal variation
    double m_c; // A constant offset to ensure the field values are positive
};


class SinusoidalTemporalField : public SpatialField
{
public:
    // Constructor of the sinusoidal field, takes parameters that define the amplitude and frequency of the sinusoidal variation
    // default values will have a period of 20 meters and 1 hour.
    SinusoidalTemporalField(double A = 5.0, double f = 0.05, double temporal_A = 2.0, double temporal_f = 0.000277, double c = 8.0);
    // @override
    // getValue function that returns the constant value of the field regardless of the input pose
    double get_value(nav_msgs::msg::Odometry pose);
    
private:
    double m_A; // Amplitude of the sinusoidal variation
    double m_f; // Frequency of the sinusoidal variation
    double m_temporal_A; // Amplitude of the temporal variation
    double m_temporal_f; // Frequency of the temporal variation
    double m_c; // A constant offset to ensure the field values are positive
};

#endif // SPATIAL_SIM_H
