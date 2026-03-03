// spatial_sim_test.cpp
// Written Ian Rankin Febuary 2026.
//
//


#include <gtest/gtest.h>
#include "spatial_sim.h"



TEST(ConstantField, TestGetValue)
{
    ConstantField field(4.0);

    nav_msgs::msg::Odometry pose;
    pose.pose.pose.position.x = 0.0;
    pose.pose.pose.position.y = 0.0;
    pose.pose.pose.position.z = 0.0;
    pose.pose.pose.orientation.x = 0.0;
    pose.pose.pose.orientation.y = 0.0;
    pose.pose.pose.orientation.z = 0.0;
    pose.pose.pose.orientation.w = 1.0;

    // set time for the odometry pose
    pose.header.stamp = rclcpp::Time(0, 0);

    ASSERT_EQ(4.0, field.get_value(pose));

    pose.pose.pose.position.x = 425.0;
    ASSERT_EQ(4.0, field.get_value(pose));
}

TEST(SpatialField, TestGetGrid)
{
    ConstantField field(4.0);

    nav_msgs::msg::OccupancyGrid grid = field.get_grid(-10.0, 10.0, -10.0, 10.0, 1.0, rclcpp::Time(0, 0));

    ASSERT_EQ(20, grid.info.width);
    ASSERT_EQ(20, grid.info.height);
    ASSERT_EQ(-10.0, grid.info.origin.position.x);
    ASSERT_EQ(-10.0, grid.info.origin.position.y);
    ASSERT_EQ(1.0, grid.info.resolution);

    for (size_t i = 0; i < grid.data.size(); ++i)
    {
        ASSERT_EQ(value_to_occupancy(4.0), grid.data[i]);
    }
}


TEST(SinusoidalField, TestGetValue)
{
    SinusoidalField field(4.0, 0.05, 8.0);

    nav_msgs::msg::Odometry pose;
    pose.pose.pose.position.x = 0.0;
    pose.pose.pose.position.y = 0.0;
    pose.pose.pose.position.z = 0.0;
    pose.pose.pose.orientation.x = 0.0;
    pose.pose.pose.orientation.y = 0.0;
    pose.pose.pose.orientation.z = 0.0;
    pose.pose.pose.orientation.w = 1.0;

    // set time for the odometry pose
    pose.header.stamp = rclcpp::Time(0, 0);

    ASSERT_EQ(8.0, field.get_value(pose));

    pose.pose.pose.position.x = 425.42;
    pose.pose.pose.position.y = 24.42;
    ASSERT_NE(8.0, field.get_value(pose));
}


TEST(SinusoidalTemporalField, TestGetValue)
{
    SinusoidalTemporalField field(4.0, 0.05, 1.0, 0.1, 8.0);

    nav_msgs::msg::Odometry pose;
    pose.pose.pose.position.x = 5.2;
    pose.pose.pose.position.y = 1.3;
    pose.pose.pose.position.z = 0.0;
    pose.pose.pose.orientation.x = 0.0;
    pose.pose.pose.orientation.y = 0.0;
    pose.pose.pose.orientation.z = 0.0;
    pose.pose.pose.orientation.w = 1.0;

    // set time for the odometry pose
    pose.header.stamp = rclcpp::Time(0, 0);


    double v1 = field.get_value(pose);

    pose.header.stamp = rclcpp::Time(2.6, 0);
    double v2 = field.get_value(pose);

    ASSERT_NE(v1, v2);
}



// Entry point to run the tests.
int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
