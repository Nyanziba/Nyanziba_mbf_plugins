// Copyright 2026 Nyanziba
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.


#pragma once

#include <rclcpp/rclcpp.hpp>
#include <texnitis_navigation_interfaces/msg/terrain_grid.hpp>

#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <unordered_map>

namespace texnitis::mbf_common {

class TerrainMapProvider {
   public:
    using Message    = texnitis_navigation_interfaces::msg::TerrainGrid;
    using MessagePtr = std::shared_ptr<const Message>;
    [[nodiscard]] static std::shared_ptr<TerrainMapProvider> get (const rclcpp::Node::SharedPtr &node);
    void                                                     subscribe (const std::string &topic, size_t qos_depth = 1);
    [[nodiscard]] MessagePtr                                 latest (const std::string &topic) const;

   private:
    explicit TerrainMapProvider (rclcpp::Node::SharedPtr node) : node_ (std::move (node)) {}
    struct Entry {
        rclcpp::Subscription<Message>::SharedPtr sub;
        MessagePtr                               latest;
    };
    rclcpp::Node::SharedPtr                node_;
    mutable std::shared_mutex              mutex_;
    std::unordered_map<std::string, Entry> entries_;
};

}  // namespace texnitis::mbf_common
