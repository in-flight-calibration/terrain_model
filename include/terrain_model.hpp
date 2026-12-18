#pragma once

#include <terrain_loader.hpp>

#include <ifc_tools/common/performance_monitor.hpp>
#include <ifc_tools/processing/terrain_grid.hpp>

#include <ifc_msgs/msg/stream_telemetry.hpp>
#include <ifc_msgs/msg/terrain.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace terrain_model
{

class TerrainModel : public rclcpp::Node
{
public:
    TerrainModel()
        : rclcpp::Node("terrain_model"),
          _terrain_loader(
              TerrainLoaderLoaderParameters {
                  static_cast<int>(declare_parameter<int>("terrain_model.resolution_m", 10)),
                  static_cast<int>(declare_parameter<int>("terrain_model.half_size_m", 5000)),
                  static_cast<int>(declare_parameter<int>("terrain_model.hysteresis_m", 100)),
                  declare_parameter<std::string>("terrain_model.dtm_directory", "src/terrain_model/dtm")}),
          _performance_monitor(std::make_shared<ifc_tools::PerformanceMonitor>("terrain_model"))
    {
        _debug = declare_parameter<bool>("terrain_model.debug", false);

        _publisher = create_publisher<ifc_msgs::msg::Terrain>(
            declare_parameter<std::string>("terrain_model.topic", "/terrain_model/terrain"),
            rclcpp::QoS(1).transient_local().reliable());

        _subscription = create_subscription<ifc_msgs::msg::StreamTelemetry>(
            declare_parameter<std::string>("stream_telemetry.topic", "/stream_telemetry/stream_telemetry"),
            rclcpp::QoS(1),
            [this](const ifc_msgs::msg::StreamTelemetry& message) { update(message); });

        const std::string performance_topic = declare_parameter<std::string>("terrain_model.performance_topic", "/terrain_model/performance");

        if (!performance_topic.empty())
        {
            _performance_monitor->setTopic(performance_topic);
        }
    }

    std::vector<rclcpp::Node::SharedPtr> children() const
    {
        return {_performance_monitor};
    }

private:
    TerrainLoader _terrain_loader;
    std::shared_ptr<ifc_tools::PerformanceMonitor> _performance_monitor;

    bool _debug = false;

    rclcpp::Publisher<ifc_msgs::msg::Terrain>::SharedPtr _publisher;
    rclcpp::Subscription<ifc_msgs::msg::StreamTelemetry>::SharedPtr _subscription;

    void update(const ifc_msgs::msg::StreamTelemetry& message)
    {
        const ifc_msgs::msg::AutopilotTelemetry& telemetry = message.autopilot_telemetry;
        const ifc_msgs::msg::AutopilotLocalPosition& lp = telemetry.local_position;

        if (message.stream_info.reset)
        {
            _terrain_loader.reset();
            return;
        }

        if (telemetry.image_timestamp.sec == 0 && telemetry.image_timestamp.nanosec == 0)
        {
            return;
        }

        if (!std::isfinite(lp.position[0]) || !std::isfinite(lp.position[1]) || !std::isfinite(lp.position[2])
            || !std::isfinite(lp.ref_lat) || !std::isfinite(lp.ref_lon) || !std::isfinite(lp.ref_alt))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no terrain: local position or origin not finite");
            return;
        }

        try
        {
            const auto start = std::chrono::steady_clock::now();
            const ifc_tools::TerrainOrigin origin(lp.ref_lat, lp.ref_lon, lp.ref_alt);
            _performance_monitor->start();
            const bool updated = _terrain_loader.update(origin, lp.position[0], lp.position[1]);
            _performance_monitor->stop();

            if (!updated)
            {
                if (!_terrain_loader.hasTerrainGrid())
                {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no terrain: no DTM tiles (x: %.0f, y: %.0f, lat: %.6f, lon: %.6f)",
                        lp.position[0], lp.position[1], lp.ref_lat, lp.ref_lon);
                }

                return;
            }

            const ifc_tools::TerrainGrid& grid = _terrain_loader.getTerrainGrid();
            publish(grid);

            if (_debug)
            {
                const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start);
                RCLCPP_INFO(get_logger(), "terrain x %.0f:%.0f:%.0f y %.0f:%.0f:%.0f published in %lld ms", grid.x().start(), grid.x().step(), grid.x().stop(), grid.y().start(), grid.y().step(), grid.y().stop(), static_cast<long long>(elapsed.count()));
            }
        }
        catch (const std::invalid_argument& error)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no terrain: %s", error.what());
        }
    }

    void publish(const ifc_tools::TerrainGrid& grid)
    {
        ifc_msgs::msg::Terrain message;
        message.header.stamp = now();
        message.ref_lat = grid.origin().ref_lat();
        message.ref_lon = grid.origin().ref_lon();
        message.ref_alt = grid.origin().ref_alt();
        message.x = {grid.x().start(), grid.x().step(), grid.x().stop()};
        message.y = {grid.y().start(), grid.y().step(), grid.y().stop()};
        message.z = grid.toVector();
        _publisher->publish(message);
    }
};

}
