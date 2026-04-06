#include "nrs_callback.h"
#include "nrs_visualization.h"

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <fstream>
#include <iostream>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("nrs_combined_node");

    // ----------------------------
    // Parameters
    // ----------------------------
    node->declare_parameter<std::string>(
        "mesh_file_path",
        "/home/jun/nrs_ws/src/nrs_path2/mesh/workpiece_8.stl");

    node->declare_parameter<std::string>(
        "geodesic_waypoints_file_path",
        "/home/jun/nrs_ws/src/nrs_path2/data/geodesic_waypoints.txt");

    node->declare_parameter<std::string>(
        "interpolated_waypoints_file_path",
        "/home/jun/nrs_ws/src/rtde_handarm2/data/hand_g_recording.txt");

    node->declare_parameter<double>("desired_interval", 0.0004);
    node->declare_parameter<double>("fx", 0.0);
    node->declare_parameter<double>("fy", 0.0);
    node->declare_parameter<double>("fz", 10.0);

    nrs_callback callback_handler(node);

    callback_handler.mesh_file_path =
        node->get_parameter("mesh_file_path").as_string();
    callback_handler.geodesic_waypoints_file_path =
        node->get_parameter("geodesic_waypoints_file_path").as_string();
    callback_handler.interpolated_waypoints_file_path =
        node->get_parameter("interpolated_waypoints_file_path").as_string();
    callback_handler.desired_interval =
        node->get_parameter("desired_interval").as_double();
    callback_handler.fx =
        node->get_parameter("fx").as_double();
    callback_handler.fy =
        node->get_parameter("fy").as_double();
    callback_handler.fz =
        node->get_parameter("fz").as_double();

    callback_handler.geodesic_waypoints_pub =
        node->create_publisher<nrs_path2::msg::Waypoints>("geodesic_path", 10);

    callback_handler.interpolated_waypoints_pub =
        node->create_publisher<nrs_path2::msg::Waypoints>("interpolated_waypoints", 10);

    // ----------------------------
    // Load mesh once
    // ----------------------------
    Triangle_mesh tmesh;
    std::ifstream input(callback_handler.mesh_file_path, std::ios::binary);
    if (!input)
    {
        RCLCPP_ERROR(node->get_logger(), "Failed to open mesh file: %s",
                     callback_handler.mesh_file_path.c_str());
        return -1;
    }

    if (!callback_handler.n_geodesic.load_stl_file(input, tmesh))
    {
        RCLCPP_ERROR(node->get_logger(), "Failed to load mesh file: %s",
                     callback_handler.mesh_file_path.c_str());
        return -1;
    }

    // ----------------------------
    // Register services (ONLY HERE)
    // ----------------------------

    callback_handler.spline_service =
        node->create_service<std_srvs::srv::Empty>(
            "spline",
            std::bind(&nrs_callback::splinePathServiceCallback, &callback_handler,
                      std::placeholders::_1, std::placeholders::_2));

    callback_handler.straight_service =
        node->create_service<std_srvs::srv::Empty>(
            "straight",
            std::bind(&nrs_callback::straightPathServiceCallback, &callback_handler,
                      std::placeholders::_1, std::placeholders::_2));

    callback_handler.interpolation_service =
        node->create_service<std_srvs::srv::Empty>(
            "interpolation",
            std::bind(&nrs_callback::PathInterpolationCallback, &callback_handler,
                      std::placeholders::_1, std::placeholders::_2));

    callback_handler.path_delete_service =
        node->create_service<std_srvs::srv::Empty>(
            "delete",
            std::bind(&nrs_callback::pathDeleteCallback, &callback_handler,
                      std::placeholders::_1, std::placeholders::_2));
                  
    // ----------------------------
    // Subscriptions
    // ----------------------------
    auto sub_clicked = node->create_subscription<geometry_msgs::msg::PointStamped>(
        "/clicked_point", 10,
        [&callback_handler, &tmesh](const geometry_msgs::msg::PointStamped::SharedPtr msg)
        {
            RCLCPP_INFO(rclcpp::get_logger("clicked_point"), "Clicked point received");

            Kernel::Point_3 clicked_point(msg->point.x, msg->point.y, msg->point.z);
            face_descriptor face;
            Surface_mesh_shortest_path::Barycentric_coordinates location;

            if (!callback_handler.n_geodesic.locate_face_and_point(clicked_point, face, location, tmesh))
            {
                RCLCPP_ERROR(rclcpp::get_logger("clicked_point"),
                             "Failed to locate clicked point on mesh.");
                return;
            }

            Kernel::Point_3 v1, v2, v3;
            int i = 0;
            for (auto v : vertices_around_face(tmesh.halfedge(face), tmesh))
            {
                if (i == 0) v1 = tmesh.point(v);
                else if (i == 1) v2 = tmesh.point(v);
                else if (i == 2) v3 = tmesh.point(v);
                ++i;
            }

            Kernel::Point_3 projected_point =
                CGAL::barycenter(v1, location[0], v2, location[1], v3, location[2]);

            Eigen::Vector3d projected_point_eigen(
                projected_point.x(), projected_point.y(), projected_point.z());

            callback_handler.selected_points.push_back(projected_point_eigen);

            RCLCPP_INFO(rclcpp::get_logger("clicked_point"),
                        "selected_points size = %zu",
                        callback_handler.selected_points.size());
        });

    auto sub_geodesic_path = node->create_subscription<nrs_path2::msg::Waypoints>(
        "/geodesic_path", 10,
        [&callback_handler](const nrs_path2::msg::Waypoints::SharedPtr msg)
        {
            // 누적 append 대신 overwrite
            callback_handler.geodesic_path = *msg;
            RCLCPP_INFO(rclcpp::get_logger("geodesic_path"),
                        "geodesic_path updated: %zu waypoints",
                        callback_handler.geodesic_path.waypoints.size());
        });

    // ----------------------------
    // Visualization
    // ----------------------------
    nrs_visualization visualizer;
    visualizer.node_ = node;

    auto vis_waypoints_sub = node->create_subscription<nrs_path2::msg::Waypoints>(
        "interpolated_waypoints", 10,
        std::bind(static_cast<void (nrs_visualization::*)(nrs_path2::msg::Waypoints::SharedPtr)>
            (&nrs_visualization::waypointsCallback), &visualizer, std::placeholders::_1));

    auto vis_clicked_point_sub = node->create_subscription<geometry_msgs::msg::PointStamped>(
        "/clicked_point", 10,
        std::bind(static_cast<void (nrs_visualization::*)(geometry_msgs::msg::PointStamped::SharedPtr)>
            (&nrs_visualization::visualizeClickedPoint), &visualizer, std::placeholders::_1));

    RCLCPP_INFO(node->get_logger(),
                "Combined nrs node started. Generation, interpolation and visualization functionalities are active.");

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
